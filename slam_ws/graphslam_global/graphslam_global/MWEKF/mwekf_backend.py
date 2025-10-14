# Ros Imports 
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Header, Bool
from eufs_msgs.msg import WheelSpeedsStamped, CarState, ConeArrayWithCovariance, ConeWithCovariance
from geometry_msgs.msg import Quaternion, Vector3, PoseStamped, Pose, Point, Point32
from sensor_msgs.msg import PointCloud, Imu
from feb_msgs.msg import State, FebPath, Map, Cones, ConesCartesian

# Python Libraries
import numpy as np
from time import perf_counter

from .GraphSLAMSolve import GraphSLAMSolve
from all_settings.all_settings import GraphSLAMSolverSettings as solver_settings
from all_settings.all_settings import GraphSLAMSettings as settings
from all_settings.all_settings import MPCSettings as mpc_settings
from ..utility_functions import compute_timediff, quat_to_euler, compute_delta_velocity, cartesian_to_polar

class MWEKF_Backend():
    """
    Moving Window Extended Kalman Filter backend for high-frequency state estimation.

    Implements EKF component of Late Stage Fusion SLAM, providing continuous state estimates
    at sensor rates by fusing camera (30Hz), LiDAR (10Hz), IMU (100+Hz), and wheel speeds.

    **State Vector:** :math:`[x, y, v, \\theta, l_{1,x}, l_{1,y}, \\ldots, l_{n,x}, l_{n,y}]^T`

    Vehicle state (x, y, v, θ) plus moving window of cone positions.

    **Dynamics Model:** Bicycle model with MPC control inputs (acceleration, steering)

    **Measurement Types:**

    - 0/1: Camera/LiDAR cone observations → vehicle frame
    - 2: IMU heading → θ
    - 3: Wheel speeds → v
    - 4: SLAM position → (x, y)
    - 5: SLAM cone map → full landmark corrections

    **Measurement Noise (R):**

    Camera: 1.8, LiDAR: 1.6, IMU: 2.0, Wheels: 0.5, SLAM pos: 0.25, SLAM cones: 0.01

    **Key Methods:**

    - ``g(state, u, dt)``: Propagate state with bicycle dynamics
    - ``update(measurement, type)``: Single measurement EKF update
    - ``update_cones(measurement, type)``: Batch cone observations EKF update
    - ``add_cones(cones)``: Expand moving window with new landmarks
    - ``get_cones(indices)``: Retrieve landmark positions

    **Attributes:**

        state (np.ndarray): Augmented state vector (4+2n) x 1
        P (np.ndarray): Vehicle covariance (4 x 4)
        P_cones (np.ndarray): Extended covariance (4+2n x 4+2n)
        cones (np.ndarray): Landmark map (n x 3: [x, y, color])
        last_u (np.ndarray): Control input [accel, steering, timestamp]
        Q (np.ndarray): Process noise (4 x 4), cones assumed static
    """
    def __init__(self, SLAM, x0):
        self.SLAM = SLAM
        self.state = x0[:, np.newaxis]
        self.start_time = perf_counter()
        self.last_called_time = perf_counter()
        # Dynamics Model
        self.num_cones = 0
        self.n = 4 # num state

        self.Q = np.eye(self.n) * 0.3
        self.P = np.eye(self.n)
        self.C = None
        self.P_cones = None
        self.R_lidar = np.eye(1) * 1.6
        self.R_camera = np.eye(1) * 1.8
        self.R_imu = np.eye(1) * 2
        self.R_wheelspeeds = np.eye(1) * 0.5
        self.R_SLAM = np.eye(2) * 0.25

        self.l_f = mpc_settings.L_F
        self.l_r = mpc_settings.L_R

        # Last control input NOTE: last element is time it was recieved at!!!
        self.last_u = np.array([0., 0., perf_counter()])


        # n x 3 array of [x, y, color]
        self.cones = None
        self.current_cones_message = None
        self.P_cones = None
    #################
    # Different Measurement Models 
    #################

    def h_cones(self, state):
        """
        Calculates the expected position of the cones, based on the position of the car
        Args: 
        state - state vec
        Cones not spotted should not be included in H
        Returns: 2n x 1 array of cones
        """
        cones = self.current_cones_message # n x 4 of global index, x, y, color
        cones_to_grab = []
        for idx in self.current_cones_message[:, 0]:
            cones_to_grab.append(self.cones[int(idx), 0:2])
        
        cones_to_grab = np.array(cones_to_grab)
        # translate them into the local frame of the car
        x, y, = state[0:2]
        heading = state[3]

        
        translated = cones_to_grab - np.array([x, y]).flatten()

        # Rotate to local frame using inverse rotation
        c, s = np.cos(-heading), np.sin(-heading)
        rot_matrix = np.array([[c, -s], [s, c]])
        rotated = translated @ rot_matrix.T

        return rotated


    def jac_cones(self, state, cones):
        """
        Computes the Jacobian of cone measurements (in the car frame) w.r.t. the full state.
        
        Inputs:
            - state: (4,) array with [x, y, velocity, heading]
            - cones: (n, 4) array with cone info (idx, x, y color)
        
        Returns:
            - H: (2n, 4 + 2n) Jacobian matrix
        """
        x, y, v, theta = state
        cos_theta = np.cos(theta)
        sin_theta = np.sin(theta)

        # Grab only x, y positions of cones
        cones_organized = cones[:, 1:3]  # shape (n, 2)
        num_cones = cones_organized.shape[0]

        # Augment the state vector
        cone_flat = cones_organized.flatten()  # shape (2n,)
        full_state = np.concatenate([state.flatten(), cone_flat])  # shape (4 + 2n,)

        H = np.zeros((2 * num_cones, 4 + 2 * num_cones))  # Jacobian
        for i in range(num_cones):
            cone_x = cones_organized[i, 0]
            cone_y = cones_organized[i, 1]

            dx = cone_x - x
            dy = cone_y - y

            row = 2 * i
            col_x = 4 + 2 * i
            col_y = 5 + 2 * i

            # ∂h/∂x
            H[row, 0] = -cos_theta
            H[row + 1, 0] = sin_theta

            # ∂h/∂y
            H[row, 1] = -sin_theta
            H[row + 1, 1] = -cos_theta

            # ∂h/∂theta
            H[row, 3] = (-sin_theta * dx) + (cos_theta * dy)
            H[row + 1, 3] = (-cos_theta * dx) - (sin_theta * dy)

            # ∂h/∂cone_x
            H[row, col_x] = cos_theta
            H[row + 1, col_x] = -sin_theta

            # ∂h/∂cone_y
            H[row, col_y] = sin_theta
            H[row + 1, col_y] = cos_theta

        return H


    def jac_imu(self, state):
        """
        Just taking in Yaw of IMU, so is just [0 0 0 1 0 0 0 ....]
        """
        jac = np.zeros((1, len(state)))
        jac[0, 3] = 1
        return jac

    def h_imu(self, state):
        return np.array([state[3]])

    def h_wheelspeeds(self, state):
        return np.array([state[2]])

    def h_SLAM(self, state):
        return state[0:2]

    def h_SLAMCones(self, state):
        return self.cones[:, 0:2]

    def jac_wheelspeeds(self, state):
        """
        Just taking in velocity, so is just [0 0 1 0 0 0 ....]
        """
        jac = np.zeros((1, len(state)))
        jac[0, 2] = 1
        return jac

    def jac_SLAM(self, state):
        jac = np.zeros((2, len(state)))
        jac[0, 0] = 1
        jac[1, 1] = 2
        return jac

    def jac_SLAMCones(self, state, measurement):
        """
        SLAM Cones gives the full cone map, which SHOULD be the same as the MWEKF map
        So we just take the cones from the state. Easy peasy
        """
        # Sanity check that both are the FULL map
        assert len(measurement) == len(self.cones)

        jac_pose = np.zeros((2 * len(measurement), 4))
        jac_cones = np.eye(len(measurement) * 2)
        jac = np.hstack([jac_pose, jac_cones])
        return jac

    def approximate_measurement(self, state, measurement, measurement_type):
        if measurement_type == 0 or measurement_type == 1:
            jac = self.jac_cones(state, measurement)
        elif measurement_type == 2:
            jac = self.jac_imu(state)
        elif measurement_type == 3:
            jac = self.jac_wheelspeeds(state)
        elif measurement_type == 4:
            jac = self.jac_SLAM(state)
        elif measurement_type == 5:
            jac = self.jac_SLAMCones(state, measurement)
        else:
            jac = None
        return jac
    ###############
    # State Estimation based on Dynamics
    # Might add multiple state estimation steps based on dynamics before doing update, to fully utilize MPC speed
    ################
    def g(self, state, u, dt, l_r=mpc_settings.L_R, l_f=mpc_settings.L_F):
        """
        Get next state using MPC dynamics model
        state: [x, y, v, phi, ...]
        u: [a, psi] - acceleration and steering angle
        """
        state = state.flatten()
        x, y, v, phi = state[0], state[1], state[2], state[3]
        a, psi = u[0], u[1]

        beta = np.arctan((l_r * np.tan(psi)) / (l_f + l_r))

        dx = v * np.cos(phi + beta)
        dy = v * np.sin(phi + beta)
        dv = a
        dphi = (v / l_r) * np.sin(beta)
        
        # Copy last state, to keep all cones the same
        state_next = state.copy()
        state_next[0] = x + dx * dt
        state_next[1]= y + dy * dt
        state_next[2] = v + dv * dt
        state_next[3] = phi + dphi * dt
        
        return state_next[:, np.newaxis]


    def approximate_A(self, state, u):
        x, y, v, theta = state
        a, delta = u  # acceleration and steering angle
        
        # The Jacobian terms based on the linearized model
        A = np.zeros((4, 4))

        # Update A matrix according to the linearized model
        A[0, 2] = -v * np.sin(theta)  # ∂(dot_x)/∂theta
        A[0, 3] = np.cos(theta)  # ∂(dot_x)/∂v
        A[1, 2] = v * np.cos(theta)  # ∂(dot_y)/∂theta
        A[1, 3] = np.sin(theta)  # ∂(dot_y)/∂v
        A[2, 3] = np.tan(delta) / (self.l_f + self.l_r)  # ∂(dot_θ)/∂v
        A[3, 3] = 0  # ∂(dot_v)/∂v, since dot_v = a and no dependence on state variables

        return A
    
    def approximate_A_2(self, state, u):
        x, y, v, theta = state
        a, delta = u  # acceleration and steering angle
        
        A = np.zeros((4, 4))
        
        # ∂(dot_x)/∂theta = -v * sin(theta)
        A[0, 2] = -v * np.sin(theta)  
        # ∂(dot_x)/∂v = cos(theta)
        A[0, 3] = np.cos(theta)  
        
        # ∂(dot_y)/∂theta = v * cos(theta)
        A[1, 2] = v * np.cos(theta)  
        # ∂(dot_y)/∂v = sin(theta)
        A[1, 3] = np.sin(theta)  
        
        # ∂(dot_theta)/∂v = tan(delta) / (l_f + l_r)
        A[2, 3] = np.tan(delta) / (self.l_f + self.l_r)  
        
        # ∂(dot_v)/∂v = 0 (since dot_v = a, no state dependence)
        A[3, 3] = 0  
    
        return A

    def update(self, measurement, measurement_type):
        """
        Updates EKF, based on measurement
        Measurement Types: 
        0 = cones_camera - Nx2 Array of [x y]
        1 = cones_lidar - Nx2 Array of [x y]
        2 = IMU - idk yet
        3 = Wheelspeeds - velocity measurement ? 
        4 = SLAM state array of [x y]
        5 = SLAM cones
        """
        time = perf_counter()
        dt = time - self.last_u[2]
        self.last_u[2] = perf_counter()
        x_next = self.g(self.state, self.last_u[0:2], dt)
        A = self.approximate_A(self.state, u=self.last_u[0:2])
        #A = self.compute_A_fd(self.state, self.last_u[0:2], self.last_u[2])
        P = A @ self.P @ A.T + self.Q
        # Take jacobian of whichever measurement we're using
        C = self.approximate_measurement(x_next, measurement, measurement_type)
        # Get R based on whichever measurement we're using
        R = self.choose_R(measurement_type)
        K = P @ C.T @ np.linalg.inv(C @ P @ C.T + R)
        h = self.choose_h(measurement_type)
        x_new = x_next + K @ (measurement.reshape(-1, 1) - h(x_next).reshape(-1, 1))
        x_diff = x_new[0] - self.state[0]
        self.P = (np.eye(self.n) - K @ C) @ P
        self.state = x_new

    def update_cones(self, measurement, measurement_type):
        """
        Updates EKF with cones measurements
        0 = cones_camera
        1 = cones_lidar
        5 = SLAM cones
        """
        self.num_cones_in_measurement = len(measurement[:, 0])
        self.current_cones_message = measurement
        time = perf_counter()
        dt = time - self.last_u[2]
        self.last_u[2] = perf_counter()
        x_next = self.g(self.state, self.last_u[0:2], dt)

        # Create A as MPC linearization, along with 0's to represent lack of cones movement in global map
        A = self.approximate_A_2(self.state, u=self.last_u[0:2])
        
        A_cones = np.zeros((2 * self.num_cones_in_measurement, 2 * self.num_cones_in_measurement))

        A_extended = np.block([
            [A, np.zeros((4, 2 * self.num_cones_in_measurement))],
            [np.zeros((2 * self.num_cones_in_measurement, 4)), A_cones]
        ])       

        Q = self.get_Q_cones()
        P_extended = self.construct_P_extended(measurement)
        P = A_extended @ P_extended @ A_extended.T + Q

        C = self.approximate_measurement(x_next, measurement, measurement_type)
        R = self.choose_R(measurement_type)
        K = P @ C.T @ np.linalg.inv(C @ P @ C.T + R)

        h = self.choose_h(measurement_type)
        x_diff = measurement[:, 1:3].reshape(-1, 1) - h(x_next).reshape(-1, 1)
        x_adding =  K @ (measurement[:, 1:3].reshape(-1, 1) - h(x_next).reshape(-1, 1))
        x_new = x_adding[0:4, :] + x_next

        cone_corrections = x_adding[4:].reshape(-1, 2)

        # Only add cone corrections to the cones in the measurement 
        cones_new = self.get_cones(indices=measurement[:, 0].astype(int))[:, 0:2] + cone_corrections
        #P_updated = (np.eye(4 + len(measurement[:, 0])) - K @ C) @ P
        #P_indices_to_update = measurement[:, 0]

        #self.P[P_indices_to_update, :] = P_updated
        #self.P = (np.eye(self.n) - K @ C) @ P
        
        self.state = x_new 
        self.cones[measurement[:, 0].astype(int), 0:2] = cones_new
        self.update_P(measurement, K, C, P)

    def get_Q_cones(self):
        return np.eye(4 + 2 * self.num_cones_in_measurement)

    def choose_R(self, measurement_type):
        if measurement_type == 0:
            return np.eye(2 * self.num_cones_in_measurement)* 0.3
        if measurement_type == 1:
            return np.eye(2 * self.num_cones_in_measurement) * 0.3
        if measurement_type == 2:
            return self.R_imu
        if measurement_type == 3:
            return self.R_wheelspeeds
        if measurement_type == 4:
            return self.R_SLAM
        if measurement_type == 5:
            return np.eye(2 * len(self.cones)) * 0.01

    def choose_h(self, measurement_type):
        if measurement_type == 0:
            return self.h_cones
        if measurement_type == 1:
            return self.h_cones
        if measurement_type == 2:
            return self.h_imu
        if measurement_type == 3:
            return self.h_wheelspeeds
        if measurement_type == 4:
            return self.h_SLAM
        if measurement_type == 5:
            return self.h_SLAMCones

    def add_cones(self, cones):
        """
        Add cones to MWEKF window.
        cones: list of elements (x, y, color)
        """
        if self.cones is None:
            self.cones = cones
            self.P_cones = np.eye(4 + 2 * len(cones))
            return

        num_old_cones = len(self.cones)
        num_new_cones = len(cones)

        self.cones = np.vstack([self.cones, cones])

        old_size = self.P_cones.shape[0]
        new_size = old_size + 2 * num_new_cones

        print("NUM OLD CONES: ", num_old_cones)
        print("NUM NEW CONES: ", num_new_cones)
        print("OLD SIZE: ", old_size)
        print("NEW SIZE: ", new_size)

        self.P_cones = np.block([
            [self.P_cones,                       np.zeros((old_size, 2 * num_new_cones))],
            [np.zeros((2 * num_new_cones, old_size)), np.eye(2 * num_new_cones)]
        ])
        
        print("P CONES SHAPE NOW: ", self.P_cones.shape)

        assert self.P_cones.shape[0] == 4 + 2 * len(self.cones)
        assert self.P_cones.shape[1] == 4 + 2 * len(self.cones)

    def get_cones(self, indices=None):
        """
        Returns the cones to add to SLAM Graph
        n x 3 array of n cones, x, y, color
        """
        if indices is None:
            return self.cones
        else:
            return self.cones[indices]
        
    def update_P(self, measurement, K, C, P):
        """
        Updates P matrix, but only the cones we actually got measurements for 
        """
        P_updated = (np.eye(P.shape[0]) - K @ C) @ P

        # Vehicle covariance
        self.P = P_updated[0:4, 0:4]

        # Update only the relevant cone blocks
        indices = measurement[:, 0].astype(int)
        
        for i, idx in enumerate(indices):
            self.P_cones[4+idx, 4+idx] = P_updated[4+i, 4+i]
            self.P_cones[5+idx, 5+idx] = P_updated[5+i, 5+i]

    def construct_P_extended(self, measurement):
        """
        Constructs the extended covariance matrix P_extended, 
        for the cones we actually received in a measurement
        """
        indices = measurement[:, 0].astype(int)  # cone indices
        num_cones = len(indices)
        P_extended = np.eye(4 + 2 * num_cones)
        P_extended[:4, :4] = self.P
        for i, idx in enumerate(indices): 
            xpart =  self.P_cones[4+idx, 4+idx]
            ypart = self.P_cones[5+idx, 5+idx]
            P_extended[4+i, 4+i] = xpart
            P_extended[5+i, 5+i] = ypart

        return P_extended