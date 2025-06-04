# External modules
import os
import sys
import cv2
import numpy as np
from time import perf_counter

# ROS 2 modules
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointCloud
from cv_bridge import CvBridge, CvBridgeError
from transforms3d.euler import mat2euler
from .file_operations import FileOperations
from .model_operations import ModelOperations
from feb_msgs.msg import Cones, ConesCartesian
from geometry_msgs.msg import Quaternion, Vector3, PoseStamped, Pose, Point, Point32
import tf2_ros
import tf2_geometry_msgs
import ros2_numpy
import image_geometry

from .visual_debugging import publish_perception_visual
from all_settings.all_settings import CameraOnlySettings as settings
from all_settings.all_settings import EarlyStageFusionSettings as intrinsics
import matplotlib.pyplot as plt

# Global variables
FIRST_TIME = True
CV_BRIDGE = CvBridge()
CAMERA_MODEL = image_geometry.PinholeCameraModel()

# Global paths


class DualCamera(Node):
    def __init__(self):
        super().__init__('sensor_fusion_node')

        realsense_left_camera_topic = '/camera/realsense_imu/color/image_raw'
        realsense_depth_left_camera_topic = '/camera/realsense_imu/aligned_depth_to_color/image_raw'

        realsense_right_camera_topic = '/camera/realsense2/color/image_raw'
        realsense_depth_right_camera_topic = '/camera/realsense2/aligned_depth_to_color/image_raw'


        self.image_sub_realsense_left = self.create_subscription(Image, realsense_left_camera_topic, self.realsense_left_callback, qos_profile_sensor_data)
        self.depth_sub_realsense_left = self.create_subscription(Image, realsense_depth_left_camera_topic, self.realsense_left_depth_callback, qos_profile_sensor_data)

        self.image_sub_realsense_right = self.create_subscription(Image, realsense_right_camera_topic, self.realsense_right_callback, qos_profile_sensor_data)
        self.depth_sub_realsense_right = self.create_subscription(Image, realsense_depth_right_camera_topic, self.realsense_right_depth_callback, qos_profile_sensor_data)

        self.cones_cartesian_pub = self.create_publisher(ConesCartesian, '/perception_cones', 1)
        self.left_cones_pub = self.create_publisher(ConesCartesian, '/realsense/d435i/cones', 1)
        self.right_cones_pub = self.create_publisher(ConesCartesian, '/realsense/d435/cones', 1)
        self.perception_visual_pub = self.create_publisher(PointCloud, '/perception_cones_viz', 1)

        self.camera_info_msg = None
        self.image_msg = None
        self.realsense_left_image_msg = None
        self.realsense_left_depth_msg = None

        self.realsense_right_image_msg = None
        self.realsense_right_depth_msg = None

        self.model_operator = ModelOperations()
        self.bridge = CvBridge
        self.get_logger().info('Successfully Initialized Dual Realsense Camera-Only')

    def realsense_right_callback(self, msg):
        self.realsense_right_image_msg = msg
        if self.realsense_right_depth_msg is not None:
            self.process(left=False)

    def realsense_right_depth_callback(self, msg):
        self.realsense_right_depth_msg = msg
        if self.realsense_right_image_msg is not None:
            self.process(left=False)

    def realsense_left_callback(self, msg):
        self.realsense_left_image_msg = msg
        if self.realsense_left_depth_msg is not None:
            self.process(left=True)

    def realsense_left_depth_callback(self, msg):
        self.realsense_left_depth_msg = msg
        if self.realsense_left_image_msg is not None:
            self.process(left=True)


    def process(self, left: bool):
        h, w = 480, 640

        if left: 
            camera_matrix = intrinsics.left_intrinsic
            img = CV_BRIDGE.imgmsg_to_cv2(self.realsense_left_image_msg, 'bgr8')
            img = cv2.flip(img, -1)
            depth_image = ros2_numpy.numpify(self.realsense_left_depth_msg)
            depth_image = cv2.flip(depth_image, -1)

        else:
            camera_matrix = intrinsics.right_intrinsic
            img = CV_BRIDGE.imgmsg_to_cv2(self.realsense_right_image_msg, 'bgr8')
            depth_image = ros2_numpy.numpify(self.realsense_right_depth_msg)
            self.display_depth(depth_image)

        #camera_matrix = np.array(camera_matrix, dtype=np.float64).reshape(3, 3)
        inv_camera_matrix = np.linalg.inv(camera_matrix)
        segmentation_outputs, classes, conf = self.model_operator.predict(img)
        print("dividing by 1000")
        depth_image = depth_image.astype(np.float32) / 1000.0  # realsense depth is annoyingly mm

        start_time = perf_counter()
        cones_msg = ConesCartesian()
        

        classesToActual = {0: 0, 1: 1, 2: 7, 3: 8, 4: 9}
        yolo_class_to_feb_class = {8: 2, 1: 1, 0: 0, 7: 0, 9: 0}

        for idx, segmentation_output in enumerate(segmentation_outputs):
            if conf[idx] > settings.yolo_minimum_confidence:
                mask = np.zeros((h, w), dtype=np.uint8)
                if len(segmentation_output) != 0:
                    segmentation_output = np.array([segmentation_output]).reshape((-1, 1, 2))

                    cv2.fillPoly(mask, [segmentation_output], 1)
                    self.visualize_depth_overlay(img, depth_image, mask)
                    in_segmentation = np.where(mask == 1)
                    depths = depth_image[in_segmentation]
                    print("DEPTHS: ", depths)
                    pixels = np.vstack((in_segmentation[1], in_segmentation[0], np.ones_like(in_segmentation[1])))
                    camera_coords = (inv_camera_matrix @ pixels) * depths
                    cone_position = np.median(camera_coords, axis=1)
                    cone_pos = np.array([cone_position[2], cone_position[0]])

                    cones_msg.x.append(cone_pos[0])
                    cones_msg.y.append(cone_pos[1])
                    cones_msg.color.append(yolo_class_to_feb_class[classesToActual[classes[idx]]])
                    cones_msg.header.stamp = self.get_clock().now().to_msg()
                    end_time = perf_counter()
                    cones_msg.eval_time = end_time - start_time
                    # Z attribute not part of cones message 
                    #cones_msg.z.append(cone_position[2])

        mask_conf = [idx for idx, con in enumerate(conf) if con > settings.yolo_minimum_confidence]
        chosen_classes = []
        if len(cones_msg.x) != 0:
            if left:
                self.left_cones_pub.publish(cones_msg)
            else:
                self.right_cones_pub.publish(cones_msg)
            if settings.publish_visual:
                publish_perception_visual(self, cones_msg.x, cones_msg.y, cones_msg.color)



    def visualize_depth_overlay(self, img, depth_image, mask):
        in_segmentation = np.where(mask == 1)

        # Skip if there's nothing in the mask
        if in_segmentation[0].size == 0:
            return

        overlay_img = img.copy()

        # Normalize depth to 0–1 for modulation
        valid_depths = depth_image[in_segmentation]
        min_d = np.percentile(valid_depths, 1)
        max_d = np.percentile(valid_depths, 99)
        norm_depth = np.clip((depth_image - min_d) / (max_d - min_d), 0, 1)

        # Create green color mask
        mask_color = np.zeros_like(img)
        green_intensity = (norm_depth * 255).astype(np.uint8)
        mask_color[in_segmentation[0], in_segmentation[1], 1] = green_intensity[in_segmentation]

        # Overlay green mask on original image
        overlay_img = cv2.addWeighted(overlay_img, 0.7, mask_color, 0.3, 0)

        # Show in OpenCV
        cv2.imshow("Depth Overlay", overlay_img)
        cv2.waitKey(1)

        # ---------- Matplotlib Hover View ----------
        # Convert from mm to meters if needed
        depth_image = depth_image.astype(np.float32)

        fig, ax = plt.subplots()
        depth_display = np.ma.masked_where(mask == 0, depth_image)
        im = ax.imshow(depth_display, cmap='jet')
        plt.colorbar(im, ax=ax)
        ax.set_title("Hover to view depth in meters")

        def on_hover(event):
            if event.inaxes == ax and event.xdata and event.ydata:
                x, y = int(event.xdata), int(event.ydata)
                if 0 <= y < depth_image.shape[0] and 0 <= x < depth_image.shape[1]:
                    depth = depth_image[y, x]
                    print(f"Hover at ({x}, {y}) — Depth: {depth:.3f} m")

        fig.canvas.mpl_connect("motion_notify_event", on_hover)
        plt.show()

    def display_depth(self, depth_image):
        """
        Display a raw depth image with hover-to-inspect values in meters.
        
        Args:
            depth_image (np.ndarray): Depth image in mm or meters.
        """

        # Convert from mm to meters if needed

        depth_image = depth_image.astype(np.float32)
        print("Converted depth image from mm to meters.")

        fig, ax = plt.subplots()
        im = ax.imshow(depth_image, cmap='jet')
        plt.colorbar(im, ax=ax)
        ax.set_title("Raw Depth Image (Hover to Inspect Values)")

        def on_hover(event):
            if event.inaxes == ax and event.xdata and event.ydata:
                x, y = int(event.xdata), int(event.ydata)
                if 0 <= y < depth_image.shape[0] and 0 <= x < depth_image.shape[1]:
                    depth = depth_image[y, x]
                    print(f"Hover at ({x}, {y}) — Depth: {depth:.3f} m")

        fig.canvas.mpl_connect("motion_notify_event", on_hover)
        plt.show()