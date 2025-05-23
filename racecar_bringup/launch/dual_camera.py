from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Path to the RViz config for RSLiDAR
    rviz_config = os.path.join(
        get_package_share_directory('rslidar_sdk'),
        'rviz',
        'rviz2.rviz'
    )

    return LaunchDescription([
        # RSLiDAR SDK node
        Node(
            namespace='rslidar_sdk',
            package='rslidar_sdk',
            executable='rslidar_sdk_node',
            output='screen'
        ),

        # RViz2 node with RSLiDAR config
        Node(
            namespace='rviz2',
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config]
        ),

        # RealSense IMU camera node (D435i)
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense_imu',
            namespace='camera',
            parameters=[{
                'enable_color': True,
                'enable_depth': True,
                'enable_gyro': True,
                'enable_accel': True,
                'enable_infra': False,
                'align_depth.enable': True,
                'gyro_fps': 200,
                'accel_fps': 200,
                'color_width': 640,
                'color_height': 480,
                'color_fps': 30,
                'depth_width': 640,
                'depth_height': 480,
                'depth_fps': 30,
                'serial_no': '344422072170',
            }]
        ),

        # RealSense RGBD camera node
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense2',
            namespace='camera',
            parameters=[{
                'enable_color': True,
                'enable_depth': True,
                'enable_infra': False,
                'align_depth.enable': True,
                'serial_no': '042222071145',
            }]
        ),
    ])
