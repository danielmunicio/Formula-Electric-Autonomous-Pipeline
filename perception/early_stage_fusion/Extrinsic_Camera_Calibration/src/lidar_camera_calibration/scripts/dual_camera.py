import os
import sys
# External modules
import cv2
import numpy as np
from time import perf_counter
# ROS 2 modules
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from cv_bridge import CvBridge, CvBridgeError
import ros2_numpy
import image_geometry
from .file_operations import FileOperations
from .model_operations import ModelOperations
from feb_msgs.msg import Cones, ConesCartesian
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Quaternion, Vector3, PoseStamped, Pose, Point, Point32
import tf2_ros
import tf2_geometry_msgs
from .visual_debugging import publish_perception_visual
from all_settings.all_settings import EarlyStageFusionSettings as settings


# Global variables
FIRST_TIME = True
CV_BRIDGE = CvBridge()
CAMERA_MODEL = image_geometry.PinholeCameraModel()

# Global paths
PKG_PATH = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
CALIB_PATH = 'calibration_data/lidar_camera_calibration'
UTILITIES_PATH = '/home/daniel/feb-system-integration/sensor_fusion/Extrinsic_Camera_Calibration/src/lidar_camera_calibration/utilities'


class RealsenseCameraOnly(Node):
    def __init__(self):
        super().__init__('sensor_fusion_node')

        realsense_left_camera_topic = '/camera/realsense_imu/color/image_raw'
        realsense_right_camera_topic = '/camera/realsense2/color/image_raw'
        lidar_topic = 'rslidar_points'

        self.image_sub_realsense_left = self.create_subscription(Image, realsense_left_camera_topic, self.realsense_left_callback, qos_profile_sensor_data)
        self.image_sub_realsense_right = self.create_subscription(Image, realsense_right_camera_topic, self.realsense_right_callback, qos_profile_sensor_data)
        self.velodyne_sub = self.create_subscription(PointCloud2, lidar_topic, self.lidar_callback, qos_profile_sensor_data)

        self.cones_cartesian_pub = self.create_publisher(ConesCartesian, '/perception_cones', 1)
        self.perception_visual_pub = self.create_publisher(PointCloud, '/perception_cones_viz', 1)

        self.camera_info_msg = None
        self.realsense_left_image_msg = None
        self.realsense_right_image_msg = None

        self.classesToActual = {0: 0, 1: 1, 2: 7, 3: 8, 4: 9}
        self.yolo_class_to_feb_class = {8: 2, 1: 1, 0: 0, 7: 0, 9: 0}

        self.model_operator = ModelOperations(UTILITIES_PATH)
        self.setup()
        self.bridge = CvBridge
        self.get_logger().info('Successfully Initialized Early State Fusion')

    def realsense_left_callback(self, msg):
        self.realsense_left_image_msg = msg

    def realsense_right_callback(self, msg):
        self.realsense_right_image_msg = msg

    def lidar_callback(self, msg):
        self.lidar_msg = msg
        if self.realsense_left_image_msg is not None and self.realsense_right_image_msg is not None:
            self.process()

    def setup(self):
        self.get_logger().info('Setting up camera model')
        camera_info_msg = CameraInfo()
        camera_info_msg.header.frame_id = 'camera_frame'
        camera_info_msg.distortion_model = 'plumb_bob'
        h, w, d, k, p = FileOperations.get_intrinsic_parameters(UTILITIES_PATH, realsenseCamera=True)
        camera_info_msg.height = int(h)
        camera_info_msg.width = int(w)
        camera_info_msg.d = d
        camera_info_msg.k = k
        camera_info_msg.p = p
        CAMERA_MODEL.fromCameraInfo(camera_info_msg)
        self.left_R, self.left_T = settings.left_R, settings.left_T
        self.right_R, self.right_T = settings.right_R, settings.right_R


    def process(self):

        # Processing Images 
        # -----------------------------------------------------------------------------
        h, w, _, camera_matrix, _ = FileOperations.get_intrinsic_parameters(UTILITIES_PATH, realsenseCamera=True)
        h, w = 480, 640
        camera_matrix = np.array(camera_matrix, dtype=np.float64).reshape(3, 3)
        inv_camera_matrix = np.linalg.inv(camera_matrix)
        # Flip left image over
        left_img = CV_BRIDGE.imgmsg_to_cv2(self.realsense_left_image_msg, 'bgr8')
        left_img = cv2.flip(left_img, -1)
        right_img = CV_BRIDGE.imgmsg_to_cv2(self.realsense_right_image_msg, 'bgr8')
        # ------------------------------------------------------------------------------

        # Processing PointCloud 
        # ------------------------------------------------------------------------------
        points3D = ros2_numpy.point_cloud2.point_cloud2_to_array(self.lidar_msg)['xyz'].astype(np.float64)
        points3D_homogeneous = np.hstack((points3D[:, :3], np.ones((points3D.shape[0], 1))))
        left_points2D, left_points3D = self.process_pointcloud(points3D, points3D_homogeneous, camera_matrix, left=True, h=h, w=w)
        right_points2D, right_points3D = self.process_pointcloud(points3D, points3D_homogeneous, camera_matrix, left=True, h=h, w=w)
        
        # ------------------------------------------------------------------------------

        cones_msg = ConesCartesian()

        # Do Left Image
        segmentation_outputs, classes, conf = self.model_operator.predict(left_img)
        x, y, color = self.get_distances(segmentation_outputs, classes, conf, h, w, left_points2D, left_points3D)
        cones_msg.x = x
        cones_msg.y = y
        cones_msg.color = color
        
        # Now do Right Image
        segmentation_outputs, classes, conf = self.model_operator.predict(right_img)
        x, y, color = self.get_distances(segmentation_outputs, classes, conf, h, w, right_points2D, right_points3D)
        cones_msg.x += x
        cones_msg.y +=  y
        cones_msg.color += color

        self.cones_cartesian_pub.publish(cones_msg)

    def process_pointcloud(self, points, points_homog, camera_matrix, left, h, w):
        """
        Takes pointcloud and rotates it and translates it to fit either the left or right camera
        Args:
        points: 3D points array
        points_homog, 3D homogenous points
        left: bool of True if left, False if right
        h, w: height and width of camera frame in pixels
        camera_matrix: Intrinsic Camera Matrix
        """
        if left:
            R = self.left_R
            T = self.left_T
        else:
            R = self.right_R
            T = self.right_T

        RT = np.hstack((R, T.T))
        P = camera_matrix @ RT
        points2D_homogeneous = P @ points.T
        points2D = (points2D_homogeneous[:2, :] / points2D_homogeneous[2, :]).T
        inrange = np.where((points2D[:, 0] >= 0) &
                            (points2D[:, 1] >= 0) &
                            (points2D[:, 0] < h - 1) &
                            (points2D[:, 1] < w - 1))
        points2D = points2D[inrange[0]].round().astype('int')
        points3D = points3D[inrange[0]]

        return points2D, points3D
    
    def get_distances(self, segmentation_outputs, classes, conf, h, w, points2D, points3D):
        # Array of x y cone
        x = []
        y = []
        color = []

        for idx, segmentation_output in enumerate(segmentation_outputs):
            if conf[idx] > settings.yolo_min_confidence:
                mask = np.zeros((h, w), dtype=np.uint8)
                if len(segmentation_output) != 0:
                    vertices = np.array(segmentation_output, np.int32)
                    centroid = np.average(vertices, axis=0)
                    vertices = np.array([centroid + 0.9 * (v-centroid) for v in vertices], np.int32)
                    cv2.fillPoly(mask, [vertices], 1)
                    x_coords = points2D[:, 0]
                    y_coords = points2D[:, 1]
                    in_polygon = mask[y_coords, x_coords] == 1
                    points_in_polygon = points3D[in_polygon]

                    if len(points_in_polygon > 0):
                        x_pos = np.median(points_in_polygon[:, 0])
                        y_pos = np.median(points_in_polygon[:, 1])
                        color_cone = classes[idx]
                        x.append(x_pos)
                        y.append(y_pos)
                        color.append(color_cone)
        chosen_classes = [self.yolo_class_to_feb_class[self.classesToActual[int(color[i])]] for i in range(len(color))]

        return x, y, color
    

