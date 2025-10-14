import numpy as np
from .GraphSLAMSolve import GraphSLAMSolve
from all_settings.all_settings import GraphSLAMSettings as settings
from all_settings.all_settings import GraphSLAMSolverSettings as solver_settings
from time import perf_counter
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Header, Bool, Float64MultiArray
from sensor_msgs.msg import Imu
from eufs_msgs.msg import WheelSpeedsStamped
from eufs_msgs.msg import CarState
from geometry_msgs.msg import Quaternion, Vector3, PoseStamped, Pose, Point, Point32
from sensor_msgs.msg import PointCloud, PointCloud2
from visualization_msgs.msg import Marker
from .utility_functions import compute_timediff, quat_to_euler, compute_delta_velocity, cartesian_to_polar, adjust_cone_poses_to_previous_pose, segments_intersect

#from .SLAMBypass.ground_truth_publisher import Ground_Truth_Publisher

from feb_msgs.msg import State, FebPath, Map, Cones, ConesCartesian
from eufs_msgs.msg import ConeArrayWithCovariance, ConeWithCovariance


class GraphSLAM_Global(Node):
    """
    Early Stage Fusion GraphSLAM implementation for autonomous vehicle localization and mapping.

    This ROS2 node implements GraphSLAM (Graph-based Simultaneous Localization and Mapping)
    using pre-fused cone observations from the perception module. The system estimates vehicle
    pose and builds a cone map through factor graph optimization.

    **Architecture:**

    - Receives fused cone observations from perception module
    - Integrates IMU data for orientation and optionally acceleration
    - Integrates wheel speed encoders for velocity estimation
    - Performs data association between observations and landmarks
    - Solves sparse optimization problem to estimate vehicle trajectory and cone map
    - Publishes vehicle state and cone maps for path planning

    **Subscribed Topics:**

    - ``/fusion/cones`` or ``/perception_cones`` (ConeArrayWithCovariance or ConesCartesian): Fused cone observations
    - ``/imu`` (sensor_msgs/Imu): IMU measurements for orientation
    - ``/odometry/wheelspeeds`` (Float64MultiArray): Wheel speed measurements (if enabled)
    - ``/ground_truth/cones``, ``/ground_truth/wheel_speeds``, ``/ground_truth/state``: Simulator ground truth (if in sim mode)

    **Published Topics:**

    - ``/slam/state`` (feb_msgs/State): Vehicle state (x, y, velocity, heading, lap_count)
    - ``/slam/map/global`` (feb_msgs/Map): Complete cone map (after first lap)
    - ``/slam/map/local`` (feb_msgs/Map): Local subset of cones near vehicle
    - ``/slam/conemap`` (sensor_msgs/PointCloud): Cone map visualization (if publish_to_rviz=True)
    - ``/slam/pose`` (geometry_msgs/PoseStamped): Vehicle pose for RViz (if publish_to_rviz=True)
    - ``/slam/guessed_positions`` (sensor_msgs/PointCloud): Historical poses (if publish_to_rviz=True)
    - ``/end_race`` (std_msgs/Bool): Race completion signal
    - ``/lap_start`` (visualization_msgs/Marker): Orange cone gate visualization

    **Key Features:**

    - **GraphSLAM Backend**: Factor graph optimization using sparse linear algebra
    - **Data Association**: Nearest-neighbor matching with optional ICP refinement
    - **Lap Detection**: Automatic lap counting via orange cone gate detection
    - **Coordinate Transforms**: Sensor-to-vehicle frame transformations (LiDAR offset: -0.9652m)
    - **State Propagation**: Dead reckoning between SLAM updates using IMU and wheel speeds
    - **Latency Compensation**: Adjusts cone observations to historical vehicle poses

    **Configuration:**

    All settings are loaded from ``all_settings.GraphSLAMSettings`` and
    ``all_settings.GraphSLAMSolverSettings``. See configuration documentation for parameters.

    **Update Strategy:**

    The SLAM graph is updated when either condition is met:

    - **Time-based** (if ``solve_by_time=True``): ``time.time() - last_update > solve_frequency``
    - **Distance-based** (if ``solve_by_time=False``): ``||pos - last_pos|| > solve_distance``

    **State Estimation:**

    Between SLAM updates, vehicle state is propagated using:

    - **Heading**: From IMU orientation (quaternion → Euler angles)
    - **Velocity**: From wheel encoders or IMU acceleration integration
    - **Position**: Dead reckoning: ``dx = velocity * dt * [cos(heading), sin(heading)]``

    **Coordinate Frames:**

    - **Sensor Frame**: LiDAR/Camera coordinate system
    - **Vehicle Frame**: Center of Gravity (CoG) of vehicle
    - **Map Frame**: Global SLAM coordinate system

    **Lap Detection:**

    The system detects lap completion by:

    1. Identifying large orange cones (color code 0)
    2. Computing vertical gate boundaries when sufficient cones detected
    3. Monitoring vehicle trajectory for gate crossing via line segment intersection
    4. Incrementing lap counter with cooldown (20-30 seconds minimum between laps)

    After the first lap, the system publishes the complete global map.

    **Example Usage:**

    .. code-block:: python

        rclpy.init()
        slam_node = GraphSLAM_Global()
        rclpy.spin(slam_node)
        slam_node.destroy_node()
        rclpy.shutdown()

    **Performance:**

    - Typical graph solve time: ~630 microseconds
    - Update frequency: Configurable (default 10 Hz time-based or 0.5m distance-based)
    - State propagation: IMU callback rate (typically 100+ Hz)

    **Attributes:**

        slam (GraphSLAMSolve): Core GraphSLAM optimization backend
        currentstate (State): Current vehicle state estimate
        global_map (Map): Complete cone map (published after lap 1)
        local_map (Map): Local cone map near vehicle
        last_slam_update (np.ndarray): Position of last SLAM update [x, y]
        last_n_poses (np.ndarray): Historical poses for latency compensation (N x 3: [timestamp, x, y])
        lap_counter (int): Number of completed laps
        orange_y_bounds (list): Vertical bounds of orange cone gate [min_y, max_y]
        finished_first_lap (bool): Whether first lap has been completed

    **Notes:**

    - LiDAR-to-CoG forward offset: -0.9652m (configured in coordinate transform)
    - Blue cones: color code 2 (converted from 3 in perception output)
    - Yellow cones: color code 1
    - Large orange cones: color code 0
    - Supports both physical car and EUFS simulator modes
    """
    def __init__(self):
        print("SLAM INIT")
        # ROS2 INTEGRATIONS
        super().__init__('graphslam_global_node')
        
        self.slam = GraphSLAMSolve(**solver_settings)
        self.publish_to_rviz = settings.publish_to_rviz
        self.local_radius = settings.local_radius
        self.local_vision_delta = settings.local_vision_delta
        self.solve_by_time = settings.solve_by_time
        self.using_wheelspeeds = settings.using_wheelspeeds
        self.imu_direction = settings.forward_imu_direction
        if self.solve_by_time: 
            self.solve_frequency = settings.solve_frequency
        else:
            self.solve_distance = settings.solve_distance

        # Simulator Specific Settings
        self.using_simulator = settings.using_simulator
        if (self.using_simulator):
            self.using_ground_truth_cones = settings.using_ground_truth_cones
            self.using_ground_truth_wheelspeeds = settings.using_ground_truth_wheelspeeds
            self.using_ground_truth_state = settings.bypass_SLAM
        self.using_ground_truth_state = False
        self.statetimestamp = 0.0
        self.currentstate = State()
        self.currentstate.x = 0.0 
        self.currentstate.y = 0.0
        self.currentstate.velocity = 0.0
        self.currentstate.heading = 0.0
        self.currentstate.lap_count = 0
        self.global_map = Map()
        self.local_map = Map()
        self.time = time.time()
        self.calibrated = [False, False]
        self.start_time = self.time
        self.initial_wheelspeeds = None
        self.dist_traveled_wheelspeed = 0
        # how far into periphery of robot heading on each side to include local cones (robot has tunnel vision if this is small) (radians)
        # for handling new messages during the solve step
        self.finished_first_lap = False
        self.last_slam_update = np.array([np.Inf, np.Inf])
        self.lap_start_time = time.perf_counter()
        self.last_n_poses = None # n x 3 array of [timestamp, x, y]

        # SUBSCRIBERS

        # SIMULATOR SPECIFIC SUBSCRIBERS 
        if (self.using_simulator):
            if (self.using_ground_truth_cones):
                self.cones_sub = self.create_subscription(ConeArrayWithCovariance, '/ground_truth/cones', self.cones_callback, 1)
            else: 
                self.cones_sub = self.create_subscription(ConeArrayWithCovariance, '/fusion/cones', self.cones_callback, 1)   
            if (self.using_wheelspeeds):
                if (self.using_ground_truth_wheelspeeds):
                    self.wheelspeeds_sub = self.create_subscription(WheelSpeedsStamped, '/ground_truth/wheel_speeds', self.wheelspeed_sub_sim, 1)
                else: 
                    self.wheelspeeds_sub = self.create_subscription(WheelSpeedsStamped, '/ros_can/wheel_speeds', 1)
            
            self.state_subby = self.create_subscription(CarState, '/ground_truth/state', self.state_sub, 1,)
        else: 
            print('hit here')
            self.cones_sub = self.create_subscription(ConesCartesian, '/perception_cones', self.cones_callback, 1)
            if (self.using_wheelspeeds):
                self.wheelspeeds = self.create_subscription(Float64MultiArray, '/odometry/wheelspeeds', self.wheelspeed_sub, 1)

        # IMU subscriber the same for both car and sim
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 1)

        # PUBLISHERS
        # Publish the current vehicle's state: X, Y, Velo, Theta
        self.state_pub = self.create_publisher(State, '/slam/state', 1)

        # Publish the current map (GLOBAL_NODE, so this will send the whole map)
        self.global_map_pub = self.create_publisher(Map, '/slam/map/global', 1)
        self.start_global_map_sub = self.create_subscription(Float64, '/slam/start/globalmap', self.start_global_map_callback, 1)
        self.local_map_pub = self.create_publisher(Map, '/slam/map/local', 1)

        if (self.publish_to_rviz):
            ##These are for Visuals in the SIM 
            self.cones_vis_pub = self.create_publisher(PointCloud, '/slam/conemap', 1)
            self.positionguess = self.create_publisher(PointCloud, '/slam/guessed_positions', 1)
            self.pose_pub = self.create_publisher(PoseStamped, '/slam/pose', 1)
            self.vizpath_pub = self.create_publisher(Marker, "/lap_start", 1)
            self.get_logger().info('Successfully Initialized GraphSLAM')

        self.orange_y_bounds = []
        self.lap_counter = 0
        self.end_race_pub = self.create_publisher(Bool, '/end_race', 1)

    def state_sub(self, state: CarState):
        """ This is a callback function for the SIMULATORS ground truth carstate. 
            Currently being used to get the cars position so we can calculate the cones R, theta properly.
        """
        if self.using_ground_truth_state: 
            self.currenstate.x = state.pose.pose.position.x
            self.currentstate.y = state.pose.pose.position.y
            self.currentstate.heading = quat_to_euler(state.pose.pose.orientation)
            self.currentstate.velocity = np.sqrt(state.twist.twist.linear.x**2 + state.twist.twist.linear.y**2)
        return

    def wheelspeed_sub_sim(self, msg: WheelSpeedsStamped):
        if self.calibrated[0] is False:
            self.calibrated[0] = True
            return
        self.currentstate.velocity = ((msg.speeds.lb_speed + msg.speeds.rb_speed)/2)*np.pi*0.505/60

    def wheelspeed_sub(self, msg: Float64MultiArray): 
        if self.calibrated[0] is False:
            self.initial_wheelspeeds = msg.data
            self.last_wheelspeed = time.perf_counter()
            self.calibrated[0] = True
            return
        circumf = 0.4064 * np.pi
        ticks_per_rotation = 80
        delta_time = time.perf_counter() - self.last_wheelspeed
        delta_ticks = np.average([msg.data[0] - self.initial_wheelspeeds[0], msg.data[1] - self.initial_wheelspeeds[1]])
        self.initial_wheelspeeds[0] = msg.data[0]
        self.initial_wheelspeeds[1] = msg.data[1]
        dx = circumf * delta_ticks / ticks_per_rotation
        self.currentstate.velocity = dx / delta_time
        self.dist_traveled_wheelspeed += dx
        self.last_wheelspeed = time.perf_counter()
    def update_state(self, dx: np.array, yaw: float, velocity: float) -> None:
        """
        Function that updates the State.msg variables after a new state has been produced
        Inputs: 
        - dx: change in position [delta_x, delta_y]
        - yaw: new heading (theta)
        - velocity
        Outputs: None
        """
        # All carstates should be float #'s 
        self.currentstate.x += dx[0]
        self.currentstate.y += dx[1]
        self.currentstate.velocity = velocity
        self.currentstate.heading = yaw
        self.currentstate.header.stamp = self.get_clock().now().to_msg()

        if len(self.orange_y_bounds) > 0:
            curr_pose_x = self.last_n_poses[0, 1]
            curr_pose_y = self.last_n_poses[0, 2]
            last_pose_x = self.last_n_poses[-1, 1]
            last_pose_y = self.last_n_poses[-1, 2]

            car_prev = (last_pose_x, last_pose_y)
            car_curr = (curr_pose_x, curr_pose_y)

            gate_left = (self.orange_x_pos, self.orange_y_bounds[0])
            gate_right = (self.orange_x_pos, self.orange_y_bounds[1])

            if segments_intersect(car_prev, car_curr, gate_left, gate_right):
                    # It should take at least 30 seconds to finish a lap
                if np.abs(time.perf_counter() - self.lap_start_time > 20):
                    self.lap_start_time = time.perf_counter()
                    self.lap_counter += 1

            if self.lap_counter > 0:
                self.local_map.header.stamp = self.get_clock().now().to_msg()
                map_msg = Map()
                left = np.array(self.slam.get_cones(1))
                right = np.array(self.slam.get_cones(2))
                map_msg.left_cones_x = left[:, 0].flatten().tolist()
                map_msg.left_cones_y = left[:, 1].flatten().tolist()
                map_msg.right_cones_x = right[:, 0].flatten().tolist()
                map_msg.right_cones_y = right[:, 1].flatten().tolist()
                self.global_map_pub.publish(map_msg)
                self.finished = True
            if self.lap_counter > settings.NUM_LAPS:
                msg = Bool()
                msg.data = True
                self.end_race_pub.publish(msg)

                        # Publish the orange gate as a line strip
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "LAP LINE"
            marker.id = 0
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.2  # Line width

            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.5
            marker.color.b = 0.0

            pt1 = Point()
            pt1.x = self.orange_x_pos
            pt1.y = self.orange_y_bounds[0]
            pt1.z = 0.0

            pt2 = Point()
            pt2.x = self.orange_x_pos
            pt2.y = self.orange_y_bounds[1]
            pt2.z = 0.0

            marker.points = [pt1, pt2]

            self.vizpath_pub.publish(marker)

        self.currentstate.lap_count = self.lap_counter
    def imu_callback(self, imu: Imu) -> None:
        """
        Function that takes in IMU messages and processes GraphSLAM based upon 
        Input: imu (Imu_msg)
        - geometry_msgs/Quarternion orientation
        - float64[9] orientation_covariance
        - geometry_msgs/Vector3 angular_velocity
        - float64[9] angular_velocity_covariance
        - geometry_msgs/Vector3 linear_acceleration
        - float64[9] linear_acceleration_covariance
        """
        if self.calibrated[1] is False:
            self.initial_imu = np.radians(imu.orientation.x)
            self.calibrated[1] = True
            return
        if self.using_ground_truth_state or self.calibrated[0] is False:
            return
        # process time
        dt = compute_timediff(self, imu.header)
        if (dt > 1):
            return
        
        if self.using_simulator:
            self.currentstate.heading = quat_to_euler(imu.orientation)
        else:
            self.currentstate.heading = -1 * (np.radians(imu.orientation.x) - self.initial_imu)
        if (self.using_wheelspeeds == False): 
            delta_velocity = compute_delta_velocity(imu.linear_acceleration, dt, self.imu_direction)
            velocity = self.currentstate.velocity + delta_velocity
            self.currentstate.velocity = velocity
            dx = self.currentstate.velocity * dt * np.array([math.cos(self.currentstate.heading), math.sin(self.currentstate.heading)])
        else: 
            dx = self.dist_traveled_wheelspeed * np.array([math.cos(self.currentstate.heading), math.sin(self.currentstate.heading)])
            self.dist_traveled_wheelspeed = 0


        self.update_state(dx, self.currentstate.heading, self.currentstate.velocity)

        self.state_pub.publish(self.currentstate)


        # Keep track of last published poses
        now = self.get_clock().now().seconds_nanoseconds()
        timestamp = now[0] + now[1] * 1e-9 

        if self.last_n_poses is None:
            self.last_n_poses = np.array([timestamp, self.currentstate.x, self.currentstate.y])
        else:
            self.last_n_poses = np.vstack([self.last_n_poses, np.array([timestamp, self.currentstate.x, self.currentstate.y])])

        if self.publish_to_rviz: 
            ## Show the estimated Pose on the Sim        
            pose_msg = PoseStamped()
    
            pose_msg.pose.position.x = self.currentstate.x
            pose_msg.pose.position.y = self.currentstate.y
            pose_msg.pose.position.z = 0*self.currentstate.velocity
            pose_msg.pose.orientation.w = np.cos(self.currentstate.heading/2)
            pose_msg.pose.orientation.x = 0.0
            pose_msg.pose.orientation.y = 0.0
            pose_msg.pose.orientation.z = np.sin(self.currentstate.heading/2)
    
            pose_msg.header.frame_id = "map"
            pose_msg.header.stamp = self.get_clock().now().to_msg()

            self.pose_pub.publish(pose_msg)



    def cones_callback(self, cones) -> None:
        """
        Function that takes the list of cones, updates and solves the graph
    
        """

        distance_solve_condition = np.linalg.norm(self.last_slam_update-np.array([self.currentstate.x, self.currentstate.y])) > settings.solve_distance
        time_solve_condition = time.time() - self.time > settings.solve_frequency
        # Check depending on if ready to solve based on whether you're solving by time or by condition
        ready_to_solve = (self.solve_by_time and time_solve_condition) or (not self.solve_by_time and distance_solve_condition)

        if ready_to_solve: 
            if self.using_simulator: 
                cone_matrix = [[], [], []]
                for cone in cones.blue_cones:
                    r, theta = cartesian_to_polar([0.0, 0.0], (cone.point.x, cone.point.y))
                    cone_matrix[0].append(r)
                    cone_matrix[1].append(theta)
                    cone_matrix[2].append(2)
                for cone in cones.yellow_cones:
                    r, theta = cartesian_to_polar([0.0, 0.0], (cone.point.x, cone.point.y))
                    cone_matrix[0].append(r)
                    cone_matrix[1].append(theta)
                    cone_matrix[2].append(1)
 

                cone_matrix = np.array(cone_matrix).T
                cone_dx = cone_matrix[:,0] * np.cos(cone_matrix[:,1]+self.currentstate.heading) # r * cos(theta) element wise
                cone_dy = cone_matrix[:,0] * np.sin(cone_matrix[:,1]+self.currentstate.heading) # r * sin(theta) element_wise
                cartesian_cones = np.vstack((cone_dx, cone_dy, cone_matrix[:,2])).T # n x 3 array of n cones and dx, dy, color   -- input for update_graph
                new_cones = cartesian_cones

            else: 
                # Convert cone lists to (N, 3) matrix: each row is [x, y, color]
                # NOTE: Blue is 3, yellow is 1 in cones.color, switching blue to 2
                # Blue = 2
                # Yellow = 1
                # Big orange = 0
                if len(cones.x) == 0:
                    return
                mapped_colors = np.where(cones.color == 3, 2, cones.color)
                cone_matrix = np.array([cones.x, cones.y, mapped_colors]).T
                # 2D rotation matrix using car's heading
                R = np.array([
                    [np.cos(self.currentstate.heading), -np.sin(self.currentstate.heading)],
                    [np.sin(self.currentstate.heading),  np.cos(self.currentstate.heading)]
                ])

                # Translation from LiDAR to CoG (forward offset of LiDAR)
                T = np.array([-0.9652, 0]) 
                cone_positions = cone_matrix[:, :2].T
                # Rotate and translate
                cones_local = (R @ cone_positions).T + T

                cone_colors = cone_matrix[:, 2:]
                cartesian_cones = np.hstack([cones_local, cone_colors])

                cones_timestamp = cones.header.stamp.sec + cones.header.stamp.nanosec * 1e-9
                # Acknolwedges the fact that the cones message is based on a PREVIOUS pose
                arr = adjust_cone_poses_to_previous_pose(self.last_n_poses, cartesian_cones, cones_timestamp)
                if arr == None:
                    return
                new_cones = arr[0]
                idx_to_remove = arr[1]

                # Remove poses from before that idx
                self.last_n_poses = self.last_n_poses[idx_to_remove:, :]

           # last_slam_update initialized to infinity, so set current state x,y to 0 in the case. otherwise, update graph with relative position from last update graph
            self.slam.update_graph(
                np.array([self.currentstate.x, self.currentstate.y])-self.last_slam_update if self.last_slam_update[0]<999999999.0 else np.array([0.0, 0.0]), 
                                   new_cones[:, :2], 
                                   new_cones[:, 2].flatten())
            self.last_slam_update = np.array([self.currentstate.x, self.currentstate.y])
            self.time = time.time()
            self.slam.solve_graph()

        else:
            return
    
        if len(self.orange_y_bounds)==0:
            orange_cones = np.array(self.slam.get_cones(0)) # Big orange cones
            if (len(orange_cones.flatten())>2) and ((max_y:=np.max(orange_cones[:, 1])) - (min_y:=np.min(orange_cones[:, 1])) > 2):
                self.orange_y_bounds = [min_y, max_y]
                self.orange_x_pos = np.average(orange_cones[:, 0])
        else:
            print("ORANGE BOUNDS: ", self.orange_y_bounds)
        
        x_guess, lm_guess = self.slam.xhat, np.hstack((self.slam.lhat, self.slam.color[:, np.newaxis]))
        # Publish Running Estimate of Car Positions & Cone Positions in respective messages: positionguess & cone_vis_pub

        pos = np.array(x_guess[-1]).flatten()
        self.currentstate.x = pos[0]
        self.currentstate.y = pos[1]

        # Keep track of last published poses
        if not self.using_simulator:
            now = self.get_clock().now().seconds_nanoseconds()
            timestamp = now[0] + now[1] * 1e-9 
            self.last_n_poses = np.vstack([self.last_n_poses, np.array([timestamp, self.currentstate.x, self.currentstate.y])])

        #x and lm guess come out as lists, so change to numpy arrays
        x_guess = np.array(x_guess)
        lm_guess = np.array(lm_guess)
        
        if self.using_simulator:
            left_cones = lm_guess[np.round(lm_guess[:,2]) == 2][:,:2] # blue
            right_cones = lm_guess[np.round(lm_guess[:,2]) == 1][:,:2] # yellow

        else:
            left_cones = lm_guess[np.round(lm_guess[:,2]) == 3][:,:2] # blue
            right_cones = lm_guess[np.round(lm_guess[:,2]) == 1][:,:2] # yellow

        #filter local conesfor sim & publihs in local_map_pub

        #local_left, local_right = self.localCones(self.local_radius, left_cones, right_cones)

        if self.finished_first_lap == True:
            self.global_map.left_cones_x = np.array(left_cones)[:, 0].tolist()
            self.global_map.left_cones_y = np.array(left_cones)[:, 1].tolist()
            self.global_map.right_cones_x = np.array(right_cones)[:, 0].tolist()
            self.global_map.right_cones_y = np.array(right_cones)[:, 1].tolist()
            self.global_map_pub.publish(self.global_map)
        else:
            local_left = left_cones
            local_right = right_cones
            if (len(np.array(local_left)) == 0 or len(np.array(local_right)) == 0):
                return
            #update map message with new map data 

            self.local_map.left_cones_x = np.array(local_left)[:,0].tolist()
            self.local_map.left_cones_y = np.array(local_left)[:,1].tolist()
            self.local_map.right_cones_x = np.array(local_right)[:,0].tolist()
            self.local_map.right_cones_y = np.array(local_right)[:,1].tolist()

            #update message header
            #self.local_map.header.seq = self.seq
            self.local_map.header.stamp = self.get_clock().now().to_msg()
            self.local_map.header.frame_id = "map"
            self.local_map_pub.publish(self.local_map)

        if self.publish_to_rviz:
            # Publish SLAM Position visual
            position_guess = PointCloud()
            positions = []
            for pos in x_guess: 
                positions.append(Point32())
                positions[-1].x = pos[0]
                positions[-1].y = pos[1]
                positions[-1].z = 0.0
            position_guess.points = positions
            position_guess.header.frame_id = "map"
            position_guess.header.stamp = self.get_clock().now().to_msg()
            self.positionguess.publish(position_guess)   

            cones_msg = PointCloud()
            cones_to_send = []
            for cone in lm_guess: 
                cones_to_send.append(Point32())
                cones_to_send[-1].x = cone[0]
                cones_to_send[-1].y = cone[1]
                cones_to_send[-1].z = 0.0
            cones_msg.points = cones_to_send
            cones_msg.header.frame_id = "map"
            cones_msg.header.stamp = self.get_clock().now().to_msg()
            self.cones_vis_pub.publish(cones_msg)


    # publishes all cones within given radius
    def localCones(self, radius, left, right):
        """
        Find cones within a given radius around the car's current position.

        Parameters:
            radius (float): The radius within which to search for cones.
            left (list): List of left cones.
            right (list): List of right cones.

        Returns:
            tuple: A tuple containing lists of left and right cones found within the radius.
        """
        left = np.array(left)
        right = np.array(right)
        curpos = np.array([self.currentstate.x, self.currentstate.y])
        heading = self.currentstate.heading

        ret_localcones_left = []
        ret_localcones_right = []

        # Cones within radius
        close_left = left[((left - curpos) ** 2).sum(axis=1) < radius * radius]
        close_right = right[((right - curpos) ** 2).sum(axis=1) < radius * radius]


        # Concatenate close_left and close_right
        close = np.concatenate((close_left, close_right), axis=0)
        left_len = len(close_left)

        # Calculate delta vectors
        # take positions of the cones relative to the car - and then rotates it by heading to get true location
        delta_vecs = close - curpos
        delta_vecs = (np.array([[np.cos(-heading), -np.sin(-heading)],
                                 [np.sin(-heading), np.cos(-heading)]])@(delta_vecs.T)).T

        #take cones in front of the car
        mask = delta_vecs[:, 0]>0

        to_plot = close[mask]
        if self.publish_to_rviz:
            cones_msg = PointCloud()
            cones_to_send = []
            for cone in to_plot: 
                cones_to_send.append(Point32())
                cones_to_send[-1].x = cone[0]
                cones_to_send[-1].y = cone[1]
                cones_to_send[-1].z = 0.0
            cones_msg.points = cones_to_send
            cones_msg.header.frame_id = "map"
            cones_msg.header.stamp = self.get_clock().now().to_msg()
            self.cones_vis_pub.publish(cones_msg)



        return close[:left_len][mask[:left_len]], close[left_len:][mask[left_len:]]
    
    def start_global_map_callback(self, msg: Float64):
        self.finished_first_lap = True
