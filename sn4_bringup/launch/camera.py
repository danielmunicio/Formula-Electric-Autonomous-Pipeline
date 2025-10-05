from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Launch file for dual RealSense camera setup.

    Launches two Intel RealSense depth cameras:
    - D435i (left camera, with IMU): Serial 344422072170
    - D435 (right camera): Serial 042222071145

    Both cameras provide RGB and aligned depth images for cone detection.
    """
    return LaunchDescription([
        # RealSense D435i (left camera with IMU)
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense_imu',
            namespace='camera',
            parameters=[{
                'enable_color': True,
                'enable_depth': True,
                'align_depth.enable': True,
                'depth_module.profile': '1280x720x30',
                'rgb_camera.profile': '1280x720x30',
                'serial_no': '344422072170',
                'initial_reset': True  # Optional: resets hardware config on startup
            }]
        ),

        # RealSense D435 (right camera)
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
