#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Built-in modules
import os
import sys
import threading
import multiprocessing
import ast
import time 
# External modules
import cv2
import numpy as np
import matplotlib.pyplot as plt

# ROS 2 modules
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from cv_bridge import CvBridge, CvBridgeError
import tf2_ros
from transforms3d.euler import mat2euler
import ros2_numpy
import image_geometry
from file_operations import FileOperations
from model_operations import ModelOperations
from feb_msgs.msg import Cones
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Quaternion, Vector3, PoseStamped, Pose, Point, Point32

from all_settings.all_settings import EarlyStageFusionSettings as settings

# Global variables
OUSTER_LIDAR = False
PAUSE = False
FIRST_TIME = True
KEY_LOCK = threading.Lock()
TF_BUFFER = None
TF_LISTENER = None
CV_BRIDGE = CvBridge()
CAMERA_MODEL = image_geometry.PinholeCameraModel()

# Global paths
PKG_PATH = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
CALIB_PATH = 'calibration_data/lidar_camera_calibration'
UTILITIES_PATH = '/home/daniel/feb-system-integration/sensor_fusion/Extrinsic_Camera_Calibration/src/lidar_camera_calibration/utilities'
# UTILITIES_PATH = os.path.join(PKG_PATH, 'utilities')

def handle_keyboard():
    global KEY_LOCK, PAUSE
    input('Press [ENTER] to pause and pick points\n')
    with KEY_LOCK: PAUSE = True

def start_keyboard_handler():
    keyboard_t = threading.Thread(target=handle_keyboard)
    keyboard_t.daemon = True
    keyboard_t.start()

class CalibrateNode(Node):
    def __init__(self, camera_info, image_color, velodyne_points, calibrate_mode=True, camera_lidar=None, project_mode=False, display_projection = True, realsense = False, combined = False):
        super().__init__('calibrate_camera_lidar')
        logitech_camera_topic = '/camera/realsense_imu/color/image_raw'
        realsense_camera_topic = '/camera/realsense2/color/image_raw'
        self.project_mode = project_mode
        self.camera_lidar = camera_lidar
        self.info_sub = self.create_subscription(CameraInfo, camera_info, self.camera_info_callback, qos_profile_sensor_data)
        if True:
            self.image_sub_logitech = self.create_subscription(Image, logitech_camera_topic, self.logitech_callback, qos_profile_sensor_data)
            self.image_sub_realsense = self.create_subscription(Image, realsense_camera_topic, self.realsense_callback, qos_profile_sensor_data)
        else:
            self.image_sub = self.create_subscription(Image, image_color, self.image_callback, qos_profile_sensor_data)
        self.velodyne_sub = self.create_subscription(PointCloud2, velodyne_points, self.velodyne_callback, qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, camera_lidar, 5) if camera_lidar else None
        self.perception_pub = self.create_publisher(Cones, '/perception_cones', 1)
        self.perception_visual_pub = self.create_publisher(PointCloud, '/perception_cones_viz', 1)
        self.camera_info_msg = None
        self.image_msg = None
        self.realsense_image_msg = None
        self.logitech_image_time_recieved = None
        self.lidar_time_recieved = None
        self.file = open("time_gaps.txt", "a")
        self.logitech_time_gap_array = []
        self.logitech_image_msg = None
        self.velodyne_msg = None
        self.calibrate_mode = False
        self.display_projection = display_projection
        self.realsense = realsense
        self.combined = combined
        print('initialized')

    def camera_info_callback(self, msg):
        #self.camera_info_msg = msg
        self.process(False)

    def realsense_callback(self, msg):
        self.realsense_image_msg = msg
        self.realsense_image_time_recieved = time.perf_counter()
        self.process(True)

    def logitech_callback(self, msg):
        self.logitech_image_msg = msg
        self.logitech_image_time_recieved = time.perf_counter()
        self.process(False) 

    # def image_callback(self, msg):
    #     self.image_msg = msg
    #     self.process(False)

    def velodyne_callback(self, msg):
        self.velodyne_msg = msg
        self.lidar_time_recieved = time.perf_counter()

    def process(self, is_realsense):
        print('hit process')
        global FIRST_TIME, PAUSE, TF_BUFFER, TF_LISTENER, CAMERA_MODEL
        #print("image: ", self.image_msg)
        #print("other image: ", self.realsense_image_msg)
        #print("velo: ", self.velodyne_msg)
        self.camera_info_msg = CameraInfo()
        if ((self.logitech_image_msg or self.realsense_image_msg) and self.velodyne_msg):
            print('hit here')
            if FIRST_TIME:
                FIRST_TIME = False
                # Setup camera model
                self.get_logger().info('Setting up camera model')
                camera_info_msg = CameraInfo()
                camera_info_msg.header.frame_id = 'camera_frame'
                camera_info_msg.distortion_model = 'plumb_bob'
                h, w, d, k, p = FileOperations.get_intrinsic_parameters(UTILITIES_PATH, self.realsense)
                camera_info_msg.height = int(h)
                camera_info_msg.width = int(w)
                camera_info_msg.d = d
                camera_info_msg.k = k
                camera_info_msg.p = p
                self.camera_info_msg = camera_info_msg
                CAMERA_MODEL.fromCameraInfo(self.camera_info_msg)
                self.get_logger().info('Setting up static transform listener')
                TF_BUFFER = tf2_ros.Buffer()
                TF_LISTENER = tf2_ros.TransformListener(TF_BUFFER, self)
                #self.R, self.T = FileOperations.get_extrinsic_parameters(UTILITIES_PATH)
            if self.calibrate_mode:
                print('why')
                Calibrate.calibrate()
            else:
                # Create GUI processes
                print('else')
                now = self.get_clock().now().seconds_nanoseconds()[0]
                img_p = multiprocessing.Process(target=SelectPoints.extract_points_2D, args=[self.logitech_image_msg, now])
                img_p.start()
                img_p.join()

class SelectPoints:
    def handle_keyboard():
        global KEY_LOCK, PAUSE
        input('Press [ENTER] to pause and pick points\n')
        with KEY_LOCK: PAUSE = True

    def start_keyboard_handler():
        keyboard_t = threading.Thread(target=handle_keyboard)
        keyboard_t.daemon = True
        keyboard_t.start()

    def extract_points_2D(img_msg, now, rectify=False):
        # Read image using CV bridge
        try:
            img = CV_BRIDGE.imgmsg_to_cv2(img_msg, 'bgr8')
        except CvBridgeError as e: 
            print(e)
            return

        #img = cv2.rotate(img, cv2.ROTATE_180)
        img = cv2.flip(img, -1)
        # Rectify image
        #if rectify: CAMERA_MODEL.rectifyImage(img, img)
        disp = cv2.cvtColor(img.copy(), cv2.COLOR_BGR2RGB)

        # Setup matplotlib GUI
        fig = plt.figure()
        ax = fig.add_subplot(111)
        ax.set_title('Select 2D Image Points - %d' % now)
        ax.set_axis_off()
        ax.imshow(disp)

        # Pick points
        picked, picked_full_list = [], []
        def onclick(event):
            x = event.xdata
            y = event.ydata
            if (x is None) or (y is None): return

            # Display the picked point
            picked.append((x, y))
            picked_full_list.append((x, y))
            print('IMG:', str(picked[-1]))

            if len(picked) > 1:
                # Draw the line
                temp = np.array(picked)
                ax.plot(temp[:, 0], temp[:, 1])
                ax.figure.canvas.draw_idle()

                # Reset list for future pick events
                del picked[0]

        print(picked)
        fig.canvas.mpl_connect('button_press_event', onclick)
        plt.show()
        file_path = os.path.join(UTILITIES_PATH, "coordinates_2d.txt")
        print(picked_full_list)
        with open (file_path, 'r') as file:
            file_content = file.read()
            coordinates_list = ast.literal_eval(file_content)
        coordinates_list.extend(picked_full_list)
        with open(file_path, 'w') as file:
            file.write(str(coordinates_list))

class Calibrate:
    def is_cone(point, low_thresh, high_thresh):
        demean = point - np.array([20.41653, 0.3955821, 0.62746])
        plane_distance = np.dot(demean, np.array([0.06533439, 0.0051022, -0.99785038]))
        return high_thresh > plane_distance > low_thresh

    def calibrate():
        points2D = FileOperations.get_camera_extrinsic_calibration_data(UTILITIES_PATH)
        points3D = FileOperations.get_lidar_extrinsic_calibration_data(UTILITIES_PATH)
        print("points2d length: ", points2D.shape[0])
        print('points3d length: ', points3D.shape[0])
        assert points2D.shape[0] == points3D.shape[0], "Number of 2D and 3D points must be the same"
        assert points2D.shape[0] >= 4, "At least 4 points are required"
        assert points2D.shape[1] == 2, "points2D should be of shape (N, 2)"
        assert points3D.shape[1] == 3, "points3D should be of shape (N, 3)"
        # Obtain camera matrix and distortion coefficients
        #camera_matrix = CAMERA_MODEL.intrinsicMatrix()
        #dist_coeffs = CAMERA_MODEL.distortionCoeffs()
        camera_matrix = settings.left_intrinsic
        dist_coeffs = np.array([0., 0., 0., 0., 0.])
        # Ensure camera matrix is a valid 3x3 matrix
        camera_matrix = np.array(camera_matrix, dtype=np.float64).reshape(3, 3)
        dist_coeffs = np.array(dist_coeffs, dtype=np.float64).reshape(-1, 5)
        print(dist_coeffs)
        print(camera_matrix)
        # Estimate extrinsics
        success, rotation_vector, translation_vector, inliers = cv2.solvePnPRansac(
            points3D, points2D, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE, reprojectionError=70.0, confidence=0.99)
        
        if not success:
            print('Initial estimation unsuccessful, skipping refinement')
            return
        
        # Compute re-projection error
        points2D_reproj = cv2.projectPoints(points3D, rotation_vector, translation_vector, camera_matrix, dist_coeffs)[0].squeeze(1)
        assert points2D_reproj.shape == points2D.shape
        error = (points2D_reproj - points2D)[inliers]  # Compute error only over inliers
        error = np.reshape(error, (error.shape[0], 2))
        rmse = np.sqrt(np.mean(error[:, 0] ** 2 + error[:, 1] ** 2))
        print('Re-projection error before LM refinement (RMSE) in px:', str(rmse))
        
        # Refine estimate using LM
        if hasattr(cv2, 'solvePnPRefineLM') and len(inliers) >= 3:
            rotation_vector, translation_vector = cv2.solvePnPRefineLM(
                points3D[inliers], points2D[inliers], camera_matrix, dist_coeffs, rotation_vector, translation_vector)
            points2D_reproj = cv2.projectPoints(points3D, rotation_vector, translation_vector, camera_matrix, dist_coeffs)[0].squeeze(1)
            assert points2D_reproj.shape == points2D.shape
            error = (points2D_reproj - points2D)[inliers]  # Compute error only over inliers
            error = np.reshape(error, (error.shape[0], 2))
            rmse = np.sqrt(np.mean(error[:, 0] ** 2 + error[:, 1] ** 2))
            print('Re-projection error after LM refinement (RMSE) in px:', str(rmse))
        else:
            print('Skipping LM refinement')

        # Convert rotation vector to matrix
        rotation_matrix = cv2.Rodrigues(rotation_vector)[0]
        
        # Save extrinsics
        CUR_PATH = '/home/daniel/Formula_Electric_Berkeley/feb-system-integration/perception/fusion_utils/Extrinsic_Camera_Calibration/src/lidar_camera_calibration/utilities/realsense_new_extrinsics.npz'
        np.savez(CUR_PATH, R=rotation_matrix, T=translation_vector.T)

        print('Rotation Matrix:', rotation_matrix)
        print('Translation Offsets:', translation_vector.T)

def main(args=None):
    rclpy.init(args=args)
    #realsense camera 1 is the new one (to the left angled) (currently will be called logitech in code), realsense camera 2 is the old one (to the right)
    # Default values
    camera_info = '/camera/realsense_imu/color/camera_info'
    image_color = '/camera/realsense_imu/color/image_color'
    velodyne_points = '/rslidar_points'
    camera_lidar = '/sensors/camera/camera_lidar'
    calibrate_mode = False
    project_mode = True
    display_projection = False
    realsense = False
    combined = False
    
    print(sys.argv)
    if len(sys.argv) == 1:
        pass  # Use the default values set above
    elif sys.argv[1] == '--select-points':
        project_mode = False
    elif sys.argv[1] == '--select-points-realsense':
        camera_info = '/camera/camera2/color/camera_info'  # Ignore this one
        image_color = '/camera/camera2/color/image_raw'
        realsense = True
        project_mode = False
    elif sys.argv[1] == '--calibration':
        calibrate_mode = True
    elif sys.argv[1] == '--calibration-realsense':
        camera_info = '/camera/camera2/color/camera_info'  # Ignore this one
        image_color = '/camera/camera2/color/image_raw'
        calibrate_mode = True
        realsense = True


    # Initialize the node with the (now guaranteed) variables
    node = CalibrateNode(camera_info, image_color, velodyne_points, calibrate_mode, camera_lidar, project_mode, display_projection, realsense, combined)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
