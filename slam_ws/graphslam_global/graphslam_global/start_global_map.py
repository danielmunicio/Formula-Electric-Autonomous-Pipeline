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
from sensor_msgs.msg import PointCloud
from .utility_functions import compute_timediff, quat_to_euler, compute_delta_velocity, cartesian_to_polar, adjust_cone_poses_to_previous_pose
#from .SLAMBypass.ground_truth_publisher import Ground_Truth_Publisher

from feb_msgs.msg import State, FebPath, Map, Cones, ConesCartesian


class PublishGlobalPath(Node):
    def __init__(self):
        # ROS2 INTEGRATIONS
        super().__init__('publish_global_path')
        self.start_global_map_pub = self.create_publisher(Float64, '/slam/start/globalmap', 1)

        self.create_timer(1, self.publish_bonk)


    def publish_bonk(self):
        msg = Float64()
        msg.data = 5.0
        self.start_global_map_pub.publish(msg)



def main():
    rclpy.init()
    global_path_node = PublishGlobalPath()
    rclpy.spin(global_path_node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()