import rclpy 
from rclpy.node import Node
from geometry_msgs.msg import Point32
from sensor_msgs.msg import PointCloud2
import struct
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from builtin_interfaces.msg import Time

def rgb_to_float(r, g, b):
    """Pack 3 RGB bytes into a single float32 as expected by RViz2 (little-endian)."""
    rgb_int = (r << 16) | (g << 8) | b  # Big-endian RGB (R in highest byte)
    return struct.unpack('f', struct.pack('I', rgb_int))[0]


def publish_perception_visual(self, x_coordinates, y_coordinates, chosen_classes):
    header = Header()
    header.stamp = self.get_clock().now().to_msg()
    header.frame_id = "map"

    points = []
    for x, y, color_value in zip(x_coordinates, y_coordinates, chosen_classes):
        print("COLOR VALUE: ", color_value)
        if color_value == 3:
            # blue: RGB = (0, 0, 255)
            rgb_float = rgb_to_float(0, 200, 255)
        elif color_value == 1:
            # yellow: RGB = (255, 255, 0)
            rgb_float = rgb_to_float(255, 255, 0)
        else:
            rgb_float = rgb_to_float(255, 255, 255)  # white
        points.append([x, y, 0.0, rgb_float])


    cloud_msg = point_cloud2.create_cloud(
        header,
        fields=[
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ],
        points=points
    )

    self.perception_visual_pub.publish(cloud_msg)
