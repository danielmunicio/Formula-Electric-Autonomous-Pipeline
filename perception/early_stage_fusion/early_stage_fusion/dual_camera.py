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
from feb_msgs.msg import Cones, ConesCartesian
from sensor_msgs.msg import PointCloud, PointCloud2
from geometry_msgs.msg import Quaternion, Vector3, PoseStamped, Pose, Point, Point32

from all_settings.all_settings import EarlyStageFusionSettings as settings
from all_settings.all_settings import LiDAROnlySettings as lidar_settings
from .model_operations import ModelOperations
from .visual_debugging import publish_perception_visual

# Global paths

UTILITIES_PATH = '/home/daniel/feb-system-integration/sensor_fusion/Extrinsic_Camera_Calibration/src/lidar_camera_calibration/utilities'


class EarlyStageFusionNode(Node):
    """ROS2 node for early stage fusion of camera and LiDAR data.

    Combines YOLO-based cone detection from dual cameras with LiDAR point clouds
    to provide accurate 3D cone localization. Projects LiDAR points onto camera
    frames and extracts depth from segmentation masks.
    """

    def __init__(self):
        super().__init__('sensor_fusion_node')

        realsense_left_camera_topic = '/camera/realsense_imu/color/image_raw'
        realsense_right_camera_topic = '/camera/realsense2/color/image_raw'
        lidar_topic = 'rslidar_points'
        #lidar_topic = '/filtered_points'
        # Subscribers
        self.image_sub_realsense_left = self.create_subscription(Image, realsense_left_camera_topic, self.realsense_left_callback, qos_profile_sensor_data)
        self.image_sub_realsense_right = self.create_subscription(Image, realsense_right_camera_topic, self.realsense_right_callback, qos_profile_sensor_data)
        self.velodyne_sub = self.create_subscription(PointCloud2, lidar_topic, self.lidar_callback, qos_profile_sensor_data)

        # Publishers
        self.cones_cartesian_pub = self.create_publisher(ConesCartesian, '/perception_cones', 1)
        self.perception_visual_pub = self.create_publisher(PointCloud2, '/perception_cones_viz', 1)
        self.yolo_model_pub_left = self.create_publisher(Image, '/yolo_pub_1', 1)
        self.yolo_model_pub_right = self.create_publisher(Image, '/yolo_pub_2', 1)


        # Initialize msg variables
        self.camera_info_msg = None
        self.realsense_left_image_msg = None
        self.realsense_right_image_msg = None
        self.lidar_msg = None

        self.classesToActual = {0: 0, 1: 1, 2: 7, 3: 8, 4: 9}
        self.yolo_class_to_feb_class = {8: 2, 1: 1, 0: 0, 7: 0, 9: 0}

        self.model_operator = ModelOperations(UTILITIES_PATH)
        self.bridge = CvBridge()

        self.left_R, self.left_T = settings.left_R, settings.left_T
        self.right_R, self.right_T = settings.right_R, settings.right_T

        self.get_logger().info('Successfully Initialized Early State Fusion')

        self.last_left_time = None
        self.last_right_time = None
        self.last_lidar_time = None

        # Ground plane coefficients
        self.a, self.b, self.c, self.d = lidar_settings.ground_plane_coefficients
        self.plane_normal = np.sqrt(self.a**2 + self.b**2 + self.c**2)

    def realsense_left_callback(self, msg):
        """Callback for left camera images. Triggers processing if synchronized with LiDAR."""
        self.realsense_left_image_msg = msg
        self.last_left_time = perf_counter()
        if self.realsense_right_image_msg is not None and self.lidar_msg is not None and self.last_lidar_time is not None:
            if np.abs(self.last_left_time - self.last_lidar_time) < settings.max_dt: 
                self.process(left=True)

    def realsense_right_callback(self, msg):
        """Callback for right camera images. Triggers processing if synchronized with LiDAR."""
        self.realsense_right_image_msg = msg
        self.last_right_time = perf_counter()
        if self.realsense_left_image_msg is not None and self.lidar_msg is not None and self.last_lidar_time is not None:
            if np.abs(self.last_lidar_time - self.last_right_time) < settings.max_dt:
                self.process(left=False)
       
    def lidar_callback(self, msg):
        """Callback for LiDAR point clouds. Triggers processing if synchronized with cameras."""
        self.recieved_header = msg.header
        self.lidar_msg = msg
        if self.realsense_left_image_msg is not None and self.realsense_right_image_msg is not None and self.last_lidar_time is not None:
            if np.abs(self.last_lidar_time - self.last_right_time) < settings.max_dt:
                self.process(left=False)
            if np.abs(self.last_lidar_time - self.last_left_time) < settings.max_dt:
                self.recieved_header = msg.header
                self.process(left=True)
            
        self.last_lidar_time = perf_counter()


    def process(self, left):
        """Process camera and LiDAR data to detect and localize cones.

        Args:
            left: True to process left camera, False for right camera
        """
        if left:
            h, w = 720, 1280
        else:
            h, w = 480, 640

        # Processing Images 
        # -----------------------------------------------------------------------------
        if left:
            left_camera_matrix = settings.left_intrinsic

            # Flip left image over
            left_img = self.bridge.imgmsg_to_cv2(self.realsense_left_image_msg, 'bgr8')
            left_img = cv2.flip(left_img, -1)
            #left_img = cv2.rotate(left_img, cv2.ROTATE_180)

        else: 
            right_img = self.bridge.imgmsg_to_cv2(self.realsense_right_image_msg, 'bgr8')
            right_camera_matrix = settings.right_intrinsic
        # ------------------------------------------------------------------------------

        # Processing PointCloud 
        # ------------------------------------------------------------------------------
        points3D = ros2_numpy.point_cloud2.point_cloud2_to_array(self.lidar_msg)['xyz'].astype(np.float64)
        points3D = points3D[~np.isnan(points3D).any(axis=1)]
        points3D = self.filter_points_by_plane_and_distance(points3D)

        points3D_homogeneous = np.hstack((points3D[:, :3], np.ones((points3D.shape[0], 1))))

        if left: 
            left_points2D, left_points3D = self.process_pointcloud(points3D, points3D_homogeneous, left_camera_matrix, left=True, h=h, w=w)
        else:
            right_points2D, right_points3D = self.process_pointcloud(points3D, points3D_homogeneous, right_camera_matrix, left=False, h=h, w=w)
        
        # ------------------------------------------------------------------------------

        # Get Distances
        # --------------------------------------------------------------------------------
        cones_msg = ConesCartesian()
        cones_x = []
        cones_y = []
        cones_color = []

        if left:
            segmentation_outputs, classes, conf, annotated_img = self.model_operator.predict(left_img)
            self.yolo_model_pub_left.publish(CvBridge().cv2_to_imgmsg(annotated_img, encoding="bgr8"))
            #x, y, color = self.get_distances_debug(segmentation_outputs, classes, conf, h, w, left_points2D, left_points3D, left_img)
            #print("classes: ", classes)
            x, y, color = self.get_distances(segmentation_outputs, classes, conf, h, w, left_points2D, left_points3D)
            cones_x += x
            cones_y += y
            cones_color += color
        else:
            # Now do Right Image
            segmentation_outputs, classes, conf, annotated_img = self.model_operator.predict(right_img)
            self.yolo_model_pub_right.publish(CvBridge().cv2_to_imgmsg(annotated_img, encoding="bgr8"))
            # self.yolo_model_pub_right.publish(annotated_img)
            #x, y, color = self.get_distances_debug(segmentation_outputs, classes, conf, h, w, right_points2D, right_points3D, right_img)
            x, y, color = self.get_distances(segmentation_outputs, classes, conf, h, w, right_points2D, right_points3D)
            cones_x += x
            cones_y +=  y
            cones_color += color
        cones_msg.header = self.recieved_header
        cones_msg.x = cones_x
        cones_msg.y = cones_y
        cones_msg.color = cones_color
        end_time = perf_counter()
        self.cones_cartesian_pub.publish(cones_msg)
        publish_perception_visual(self, cones_msg.x, cones_msg.y, cones_msg.color)

        # ----------------------------------------------------------------------------------

    def process_pointcloud(self, points3D, points3D_homog, camera_matrix, left, h, w):
        """Project 3D LiDAR points onto 2D camera image plane.

        Args:
            points3D: Nx3 array of LiDAR points
            points3D_homog: Nx4 homogeneous coordinates of LiDAR points
            camera_matrix: 3x3 camera intrinsic matrix
            left: True for left camera, False for right
            h: Image height in pixels
            w: Image width in pixels

        Returns:
            tuple: (points2D, points3D) - 2D pixel coordinates and corresponding 3D points
        """
        if left:
            R = self.left_R
            T = self.left_T
        else:
            R = self.right_R
            T = self.right_T

        RT = np.hstack((R, T.T))
        P = camera_matrix @ RT
        points2D_homogeneous = P @ points3D_homog.T
        points2D = (points2D_homogeneous[:2, :] / points2D_homogeneous[2, :]).T
        inrange = np.where((points2D[:, 0] >= 0) &
                        (points2D[:, 1] >= 0) &
                        (points2D[:, 0] < w - 1) &
                        (points2D[:, 1] < h - 1))

        points2D = points2D[inrange[0]].round().astype('int')
        points3D = points3D[inrange[0]]

        return points2D, points3D

    def get_distances(self, segmentation_outputs, classes, conf, h, w, points2D, points3D):
        """Extract 3D cone positions from YOLO segmentation masks and projected LiDAR points.

        Args:
            segmentation_outputs: List of segmentation polygons from YOLO
            classes: List of class IDs for each detection
            conf: List of confidence scores for each detection
            h: Image height in pixels
            w: Image width in pixels
            points2D: Nx2 array of projected LiDAR points in image coordinates
            points3D: Nx3 array of corresponding 3D LiDAR points

        Returns:
            tuple: (x, y, color) - Lists of cone x positions, y positions, and color classes
        """
        # Array of x y cone
        x = []
        y = []
        color = []
        prev_centroids_added = []
        for idx, segmentation_output in enumerate(segmentation_outputs):
            if conf[idx] > settings.yolo_min_confidence:
                mask = np.zeros((h, w), dtype=np.uint8)
                if len(segmentation_output) != 0:
                    vertices = np.array(segmentation_output, np.int32)
                    centroid = np.average(vertices, axis=0)
                    vertices = np.array([centroid + 0.9 * (v-centroid) for v in vertices], np.int32)
                    vertices = np.array([centroid + 0.5 * (v - centroid) for v in vertices], np.int32)

                    cv2.fillPoly(mask, [vertices], 1)
                    x_coords =  points2D[:, 0]
                    y_coords = points2D[:, 1]
                    in_polygon = mask[y_coords, x_coords] == 1
                    points_in_polygon = points3D[in_polygon]
                    print("Points in polygon: ", points_in_polygon)
                    if len(points_in_polygon > 10):
                        if True:#np.std(points_in_polygon[:, 0]) < 0.9 or np.std(points_in_polygon[:, 1] < 0.9):
                            print("X STD: ", np.std(points_in_polygon[:, 0]))
                            print("Y STD: ", np.std(points_in_polygon[:, 1]))
                            x_pos = np.median(points_in_polygon[:, 0])
                            y_pos = np.median(points_in_polygon[:, 1])
                            color_cone = classes[idx]
                            if (x_pos < 60 and y_pos < 60):
                                indices_remove = []
                                for prev_centroid_idx, prev_centroid in enumerate(prev_centroids_added):
                                    print("Centroids", np.linalg.norm(prev_centroid - centroid))
                                    if np.linalg.norm(prev_centroid - centroid) < 200:
                                        indices_remove.append(prev_centroid_idx)
                                if len(indices_remove) == 0:
                                    x.append(float(x_pos))
                                    y.append(float(y_pos))
                                    color.append(int(color_cone))
                                    prev_centroids_added.append(centroid)
                                else:
                                    for idx_remove in reversed(indices_remove):
                                        print(idx_remove, len(color), len(x), len(y))
                                        color.pop(idx_remove)
                                        x.pop(idx_remove)
                                        y.pop(idx_remove)
                                        prev_centroids_added.pop(idx_remove)

                            

        chosen_classes = [self.yolo_class_to_feb_class[self.classesToActual[int(color[i])]] for i in range(len(color))]

        return x, y, color
    

    def get_distances_debug(self, segmentation_outputs, classes, conf, h, w, points2D, points3D, image):
        """Debug version of get_distances with interactive visualization.

        Displays segmentation polygons, projected points, and matched points for each detection.
        Press any key to advance through detections.

        Args:
            segmentation_outputs: List of segmentation polygons from YOLO
            classes: List of class IDs for each detection
            conf: List of confidence scores for each detection
            h: Image height in pixels
            w: Image width in pixels
            points2D: Nx2 array of projected LiDAR points in image coordinates
            points3D: Nx3 array of corresponding 3D LiDAR points
            image: BGR image for visualization

        Returns:
            tuple: (x, y, color) - Lists of cone x positions, y positions, and color classes
        """
        x = []
        y = []
        color = []

        for idx, segmentation_output in enumerate(segmentation_outputs):
            if conf[idx] > settings.yolo_min_confidence:
                mask = np.zeros((h, w), dtype=np.uint8)
                vis_image = image.copy()

                if len(segmentation_output) != 0:
                    # Reshape and scale polygon
                    vertices = np.array(segmentation_output, np.int32)
                    centroid = np.average(vertices, axis=0)
                    vertices = np.array([centroid + 0.9 * (v - centroid) for v in vertices], np.int32)

                    # Draw polygon outline
                    cv2.polylines(vis_image, [vertices], isClosed=True, color=(255, 0, 0), thickness=2)
                    cv2.fillPoly(mask, [vertices.reshape(-1, 2)], 1)

                    # Get 2D points
                    x_coords = points2D[:, 0].astype(int)
                    y_coords = points2D[:, 1].astype(int)

                    # Ensure indices are within bounds
                    x_coords = np.clip(x_coords, 0, w - 1)
                    y_coords = np.clip(y_coords, 0, h - 1)

                    # Find which 2D points are inside the polygon
                    in_polygon = mask[y_coords, x_coords] == 1
                    points_in_polygon = points3D[in_polygon]
                    matched_points2D = points2D[in_polygon]

                    # Draw the entire 2D pointcloud in green for sanity check
                    for pt in points2D:
                        cv2.circle(vis_image, (int(pt[0]), int(pt[1])), radius=2, color=(0, 255, 0), thickness=-1)

                    # Optionally: Draw matched points differently (for clarity)
                    for pt in matched_points2D:
                        cv2.circle(vis_image, (int(pt[0]), int(pt[1])), radius=3, color=(0, 0, 255), thickness=-1)

                    # Optionally: Draw the centroid
                    centroid_int = tuple(np.round(centroid).astype(int))
                    cv2.circle(vis_image, centroid_int, 5, (0, 0, 255), -1)  # red dot

                    # Show one image at a time
                    cv2.imshow(f"Segmentation {idx}", vis_image)
                    print(f"[INFO] Showing segmentation {idx} (class {classes[idx]}, confidence {conf[idx]:.2f})")
                    cv2.waitKey(0)
                    cv2.destroyAllWindows()

                    if len(points_in_polygon) > 0:
                        x_pos = np.median(points_in_polygon[:, 0])
                        y_pos = np.median(points_in_polygon[:, 1])
                        color_cone = classes[idx]
                        x.append(float(x_pos))
                        y.append(float(y_pos))
                        color.append(int(color_cone))
                        print("X: ", x_pos)
                        print("Y: ", y_pos)

        chosen_classes = [self.yolo_class_to_feb_class[self.classesToActual[int(color[i])]] for i in range(len(color))]

        return x, y, color

    def filter_points_by_plane_and_distance(self, points, threshold=0.02, top_threshold=5, max_distance=20.0):
        """Filter LiDAR points by ground plane distance and range from sensor.

        Removes ground points and distant points using vectorized operations.

        Args:
            points: Nx3 array of 3D points
            threshold: Minimum distance from ground plane (meters)
            top_threshold: Maximum distance from ground plane (meters)
            max_distance: Maximum distance from sensor origin (meters)

        Returns:
            Filtered Nx3 array of points
        """
        # Plane equation: ax + by + cz + d = 0
        xyz = points[:, :3]  # Shape (N, 3)
        x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]

        distance_to_plane = (self.a * x + self.b * y + self.c * z + self.d) / self.plane_normal

        distance_from_origin = np.sqrt(x**2 + y**2 + z**2)

        mask = (threshold < distance_to_plane) & (distance_to_plane < top_threshold) & (distance_from_origin <= max_distance)

        return points[mask]

def main(args=None):
    """Launch the early stage fusion node."""
    rclpy.init(args=args)
    node = EarlyStageFusionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

