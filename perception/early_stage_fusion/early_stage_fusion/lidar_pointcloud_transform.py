import rclpy
from rclpy.node import Node

from sensor_msgs.msg import PointCloud2, PointField, Image
from std_msgs.msg import Header
from feb_msgs.msg import State

import numpy as np
import cv2
from cv_bridge import CvBridge
import sensor_msgs_py.point_cloud2 as pc2


class PointCloudToMapTransformer(Node):
    def __init__(self):
        super().__init__('pointcloud_to_map_transformer')

        # === Subscriptions ===
        self.state_sub = self.create_subscription(
            State,
            '/slam/state',
            self.state_callback,
            10)

        self.cloud_sub = self.create_subscription(
            PointCloud2,
            '/rslidar_points',
            self.cloud_callback,
            10)

        self.image_sub = self.create_subscription(
            Image,
            '/camera/realsense_imu/color/image_raw',
            self.image_callback,
            10)

        # === Publishers ===
        self.cloud_pub = self.create_publisher(
            PointCloud2,
            '/car_frame_lidar',
            10)

        self.image_pub = self.create_publisher(
            Image,
            '/camera/rotated_image',
            10)

        self.latest_state = None
        self.bridge = CvBridge()

    def state_callback(self, msg):
        self.latest_state = msg

    def cloud_callback(self, msg):
        if self.latest_state is None:
            self.get_logger().warn("No /slam/state message received yet.")
            return

        # === Extract car pose (in map frame) ===
        x = self.latest_state.x
        y = self.latest_state.y
        heading = self.latest_state.heading  # radians

        # === Build transformation from car frame to map frame ===
        cos_h = np.cos(heading)
        sin_h = np.sin(heading)

        T_car_to_map = np.identity(4)
        T_car_to_map[:3, :3] = [
            [cos_h, -sin_h, 0],
            [sin_h,  cos_h, 0],
            [0,        0,   1]
        ]
        T_car_to_map[:3, 3] = [x, y, 0]

        # === Read LiDAR points (in car frame) ===
        points = list(pc2.read_points(msg, field_names=('x', 'y', 'z', 'intensity'), skip_nans=True))

        # === Transform each point into map frame ===
        transformed_points = []
        for pt in points:
            p = np.array([pt[0], pt[1], pt[2], 1.0])  # point in car frame
            p_map = T_car_to_map @ p  # point in map frame
            transformed_points.append((p_map[0], p_map[1], p_map[2], pt[3]))

        # === Build PointCloud2 message ===
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'map'

        cloud_out = pc2.create_cloud(header, fields, transformed_points)
        self.cloud_pub.publish(cloud_out)

    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV image
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            # Flip the image vertically and horizontally
            flipped = cv2.flip(cv_image, -1)

            # Convert back to ROS Image
            flipped_msg = self.bridge.cv2_to_imgmsg(flipped, encoding='bgr8')
            flipped_msg.header.stamp = self.get_clock().now().to_msg()
            flipped_msg.header.frame_id = msg.header.frame_id  # Keep same frame_id

            self.image_pub.publish(flipped_msg)

        except Exception as e:
            self.get_logger().error(f"Failed to process image: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudToMapTransformer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
