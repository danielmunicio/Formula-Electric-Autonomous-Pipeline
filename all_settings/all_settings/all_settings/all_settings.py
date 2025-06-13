from .Settings import Settings
from casadi import Function
import numpy as np
from numpy import pi
from typing import Union, Dict

class GlobalOptSettings(metaclass=Settings):
    """settings for CompiledGlobalOpt. All in one place, so it's always synced."""
    N: int = 100
    solver: str = 'ipopt'
    car_params: dict = {'l_r': 1.58/2, 'l_f':1.58/2, 'm': 1.}
    # car_params: dict = {'l_r': 1.53/2, 'l_f': 1.53/2, 'm': 1.}
    bbox: dict = {'l': 2.7+0.5, 'w': 1.6+0.5}
    DF_MAX: float  =  0.5
    ACC_MIN: float = -4.5
    ACC_MAX_FN: Union[float, Function] = 2.5
    DF_DOT_MAX: float =  1.0
    V_MIN: float = 0.0
    V_MAX: float = 8.0
    FRIC_MAX = 7.0 # float or function
    write_to_file = True
    N_CONES_PER_POINT: int = 4


class LocalOptSettings(metaclass=Settings):
    """settings for LocalOpt. All in one place, so it's always synced."""
    N: int = 10 # for testing, input 10 pairs of cones to test
    solver: str = 'ipopt'
    solver_opts: Dict = {
        # set linear solver
        'ipopt.linear_solver': 'ma57',
        # expand MX expressions to SX
        'expand': True,
        # make ipopt shut up
        'ipopt.print_level': 0,
        'ipopt.sb': 'yes',
        'ipopt.ma57_automatic_scaling': 'no',
        'print_time': 0,
    }
    # car_params: dict[str:float] = {'l_r': 1.4987, 'l_f':1.5213, 'm': 1.}1.201
    # car_params: dict = {'l_r': 0.79+0.6, 'l_f':0.79-0.6, 'm': 1.}
    car_params: dict = {'l_r': 1.58/2, 'l_f': 1.58/2, 'm': 1.}
    bbox: dict = {'l': 2.7, 'w': 1.6}
    DF_MAX: float  =  0.5
    ACC_MIN: float = -4.5
    ACC_MAX_FN: Union[float, Function] = 2.5
    DF_DOT_MAX: float =  1.0
    V_MIN: float = 0.0
    V_MAX: float = 10.0
    FRIC_MAX: Union[float, Function] = 7.0
    write_to_file = False
    save_to_gif = False
    use_history = False
    filtering_method = 0
    distance_cone_order: bool = True

class FATROPSolver(metaclass=Settings):
    name = 'fatrop'
    opts = {'structure_detection': 'auto', 'expand': False, 'debug': False, 'fatrop.print_level': -1, 'print_time': False} # 'equality' key must be passed by user!
class IPOPTSolver(metaclass=Settings):
    name = 'ipopt'
    opts = {'expand': False, 'ipopt.linear_solver': 'MA27', 'print_time': False, 'ipopt.print_level': 0} # 'equality' key must be passed by user!

class RK4Solver(metaclass=Settings):
    n=1
    method='rk4'

class MidpointSolver(metaclass=Settings):
    n=3
    method='midpoint'

class MPCSettings(metaclass=Settings):
    """settings for CompiledGlobalOpt. All in one place, so it's always synced."""
    N: int = 10
    DT: float = 0.1
    L_F: float = 1.58/2#0.79+0.6
    L_R: float = 1.58/2#
    V_MIN: float = 0.0
    V_MAX: float = 10.0
    A_MIN: float = -5.0
    A_MAX: float = 3.0
    DF_MIN: float = -0.6
    DF_MAX: float = 0.6
    A_DOT_MIN: float = -10.0
    A_DOT_MAX: float = 10.0
    DF_DOT_MIN: float = -0.5
    DF_DOT_MAX: float = 0.5
    Q: list = [5., 5., 3., 0., 0.]
    R: list = [0., 0.]
    P: list = [5., 5., 100., 0.3, 0.1]
    RUNTIME_FREQUENCY: float = 100
    nlpsolver = FATROPSolver
    ivpsolver = RK4Solver
    PUBLISH: bool = True
    USE_WARMSTARTING: bool = False

class GraphSLAMSolverSettings(metaclass=Settings):
    x0: np.ndarray = np.array([0.0, 0.0])
    # initial_rows: int = int(1e4)
    # initial_cols: int = int(1e4)
    # local_radius: int = int(1e5)
    dclip: dict = {1: 0.5, 2: 0.5, 3: 10.0} # keys are color values
    max_landmark_distance: float = 1.0
    dx_weight: float = 1.0
    z_weight: float = 1.0

class GraphSLAMSettings(metaclass=Settings):
    publish_to_rviz: bool = True
    local_radius: int = int(20)
    local_vision_delta: float = pi / 2 # how far into periphery of robot heading on each side to include local cones (robot has tunnel vision if this is small) (radians)
    solve_by_time: bool = True # Solve based on distance traveled otherwise
    solve_frequency: float = 0.1 # Time in seconds between solves
    solve_distance: float = 1.0 # Distance in meters between solves
    using_wheelspeeds: bool = True

    # Simulator Based Settings
    using_simulator: bool = False
    # Whether or not to use ground truth (perfectly accurate) measurements or not
    using_ground_truth_cones: bool = True
    using_ground_truth_wheelspeeds: bool = True # Whether or not to use the perfect wheel speeds
    bypass_SLAM: bool= False # Bypasses SLAM Entirely, publishes ground truth position
    instant_global_map: bool = False # Whether or not to instantly publish the global map
    # Hardware Based Settings
    forward_imu_direction: str = 'x' # Which direction is forward for the IMU. Can  be 'x', 'y', or 'z'
    NUM_LAPS: int = 3

    # Whether or not we are using MWEKF Implementation
    using_mwekf: bool = False

class MWEKFSettings(metaclass=Settings):
    max_landmark_distance_camera: float = 1.4
    max_landmark_distance_lidar: float = 1.1
    pass

class SimulatorPerceptionSettings(metaclass=Settings):
    camera_noise_std: float = 0.15
    lidar_noise_std: float = 0.10

    # Delay for Camera and LiDAR BETWEEN measurement and send
    camera_delay_mean: float = 0.01
    camera_delay_std: float = 1e-5

    lidar_delay_mean: float = 0.01
    lidar_delay_std: float = 1e-5

    # Publishing Rate for Sensor
    camera_hz: int = 25
    lidar_hz: int = 10

class GraphSLAMRSSolverSettings(metaclass=Settings):
    x0: tuple[float, float] = (0.0, 0.0)
    max_landmark_distance: float = 1.0
    dx_weight: float = 1.0
    z_weight: float = 1.0
    dclip: dict = {1: 0.5, 2: 0.5, 3: 10.0} # keys are color values
    max_icp_steps: int = 0 # only used when data_association_strategy=1
    max_newton_steps: int = 0
    data_association_strategy: int = 0 # can be 1 (true ICP) or 0 (global optimization thing)


class MPC2Settings(metaclass=Settings):
    """settings for CompiledGlobalOpt. All in one place, so it's always synced."""
    N: int = 10
    DT: float = 0.1
    L_F: float = 0.76
    L_R: float = 0.76
    V_MIN: float = 0.0
    V_MAX: float = 15.0
    A_MIN: float = -3.0
    A_MAX: float = 2.0
    DF_MIN: float = -0.6
    DF_MAX: float = 0.6
    A_DOT_MIN: float = -5.0
    A_DOT_MAX: float = 5.0
    DF_DOT_MIN: float = -0.5
    DF_DOT_MAX: float =  0.5
    # Q: list[float] = [1., 1., 10., 0.1]
    Q: list = [5., 5., 0., 0., 0.]
    R: list = [10., 100.]
    # R: list[float] = [0., 0.]
    # F: list = [0., 0., 0., 0.]
    TRACK_SLACK_WEIGHT: float = 5e5
    use_rk_dynamics: bool = False
    solver: str = 'ipopt'
    PUBLISH: bool = False
class CANSettings(metaclass=Settings):
    interface: str = 'socketcan'
    channel: str = 'can0'
    bitrate: int = 1000000

class SteeringSettings(metaclass=Settings):
    CAN_SETTINGS: Settings = CANSettings
    MOTOR_TO_WHEELS_RATIO: float = 1.0 # amount motor spins/amount wheels turn
    MAX_MOTOR_POS: float = 1.35 # positive radians, furthest distance from zero (max travel/2)
    MAX_MOTOR_SPEED: float = 50.0 # positive, radians/second
    MAX_MOTOR_ACC: float = 1000.0 # positive, radians/second/second
    MOTOR_TICKS_PER_RAD: float = 18000/pi # ticks of motor encoder per radian of motor turn

class BBWSerialSettings(metaclass=Settings):
    port: str = '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_75033303634351C041A1-if00'
    baudrate: int = 115200
    timeout: float = 0.05

class BrakingSettings(metaclass=Settings):
    SERIAL_SETTINGS: Settings = BBWSerialSettings
    VOLTS_PER_PSI: float = 0.0271494 # computed using linear regression on desmos with like 3 datapoints
    VOLTS_FOR_ZERO_PSI: float = 0.962366 # same regression ^
    VMAX: float = 4.7 # max voltage the arduino can output (at PWM duty cycle 255)


class LiDAROnlySettings(metaclass=Settings):
    # Ground Filtering
    #ground_plane_coefficients: list = [-0.055, -0.003, 0.998, 0.591]

    #ground_plane_coefficients: list = [-0.3, 0.0, 1.0, 0.76]
    #ground_plane_coefficients: list = [-0.183, 0.006, 0.983, 0.717]
    ground_plane_coefficients: list = [-0.203, -0.006, 0.979, 0.718]
    ground_filter_threshold: float = 0.02
    ground_filter_top_threshold: float = 5
    max_distance: float = 10

    # DB Scan
    eps: float = 0.1
    min_samples: float = 30
    using_cuML: bool = True

    # Cone Dimensions Requirements
    # List of [min_size, max_size]
    x_size: list = [0.1, 0.25]
    y_size: list = [0.05, 0.15]
    z_size: list = [0.1, 0.3]

    # Cone Position Algorithm
    # Can do 'median' or 'mean
    method: str = 'median'

    # Visual Settings:
    publish_ground_filtered_pointcloud: bool = True
    publish_perception_viz: bool = True

class CameraOnlySettings(metaclass=Settings):
    publish_visual: bool = True
    yolo_minimum_confidence: float = 0.7

    # Camera setup settings
    dual_camera: bool = True
    logitech_camera: bool = False
    realsense_camera: bool = False

class EarlyStageFusionSettings(metaclass=Settings):
    yolo_min_confidence: float = 0.65

    # left_R = np.array([
    #     [ 0.50879621, -0.86062246, -0.0213399],
    #     [-0.07164532, -0.01762809, -0.99727438],
    #     [ 0.85790055,  0.50893833, -0.07062868]
    # ])

    # left_T = np.array([[-0.04072098,  0.10118145,  0.1653256]])

    #### SECOND BEST ONES #####

    # left_R = np.array([
    #     [0.47477, -0.88011, -0.00074807],
    #     [-0.016503, -0.0080525, -0.99983],
    #     [0.87995, 0.4747, -0.018347]
    # ], dtype=np.float64)

    # left_T = np.array([[0.00073046, 0.061704, -0.068566]])
    # left_R = np.array([
    # [0.75323,   -0.65709,  -0.029639],
    # [0.094177,   0.15233,  -0.98383],
    # [0.65098,    0.73826,   0.17663]
    # ])

    # left_T = np.array([[-0.041268, 0.0093009, -0.17723]])


    #### ON CAR MATRICES ###
    left_R = np.array([
        [0.45048, -0.89243,  0.025364],
        [0.064041, 0.003964, -0.99794],
        [0.89049,  0.45118,  0.058938]
    ], dtype=np.float64)

    left_T = np.array([[0.025914, 0.028735, -0.077769]])

    # right_R = np.array([
    #     [-0.47551459, -0.87947306, -0.02032288],
    #     [-0.00589935,  0.0262893,  -0.99963697],
    #     [ 0.87968805, -0.47522207, -0.01768927]
    # ])

    # right_T = np.array([[0.00818112, 0.05266245, -0.06000377]])

    #### ON CAR RIGHT MATRIX

    # right_R = np.array([
    #     [-0.45749,  -0.88859,  -0.033204],
    #     [ 0.059433,  0.0067007, -0.99821],
    #     [ 0.88723,  -0.45865,   0.049746]
    # ], dtype=np.float64)

    # right_T = np.array([[0.0026371, 0.055766, -0.060027]])

    ### BETTER ON CAR
    right_R = np.array([
    [-0.45721, -0.8885,  -0.039111],
    [ 0.061315, 0.01238, -0.99804],
    [ 0.88724, -0.45872, 0.048818]
], dtype=np.float64).reshape(3, 3)

    right_T = np.array([[0.0017525, 0.059468, -0.06065]], dtype=np.float64)


    # This is the intrinisc matrix if you do 480, 640
    # left_intrinsic = np.array([
    #     605.9237060546875, 0.0, 322.1908264160156,
    #     0.0, 605.859619140625, 244.85720825195312,
    #     0.0, 0.0, 1.0
    # ], dtype=np.float64).reshape(3, 3)

    # left_intrinsic = np.array([
        # 908.8855590820312, 0.0, 643.2861938476562,
        # 0.0, 908.7894287109375, 367.28582763671875,
        # 0.0, 0.0, 1.0
    # ], dtype=np.float64).reshape(3, 3)

    left_intrinsic = np.array([
        908.8855590820312, 0.0, 625.7138061523438,
        0.0, 908.7894287109375, 351.71417236328125,
        0.0, 0.0, 1.0
    ], dtype=np.float64).reshape(3, 3)

    right_intrinsic = np.array([
        607.3717041015625, 0.0, 321.06414794921875,
        0.0, 607.5971069335938, 239.82249450683594,
        0.0, 0.0, 1.0
    ], dtype=np.float64).reshape(3, 3)

    # maximum time difference allowed between lidar pointcloud message sand camera image message
    max_dt: float = 0.12


class ConeOrderingSettings(metaclass=Settings):
    N = LocalOptSettings.N
    MAX_SAME_COLOR_DIST = 6 # less than 2x track min width, greater than cone spacing along track
    MAX_DIST_TO_POINT = 7 # less than
    MAX_TOTAL_LENGTH = 15
    MAKE_DEBUG_PLOTS = True
    ELIMINATE_SAME_COLOR_CONES_DIST = 1.0 # can be up to 3 bc that's track width and track width is closest opposite color cones will ever get
