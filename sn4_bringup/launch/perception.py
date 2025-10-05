from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    """
    Master perception launch file.

    Launches both camera and LiDAR perception subsystems:
    - camera.py: Dual RealSense camera setup
    - lidar.py: RSLiDAR sensor
    """
    # Get the launch directory
    launch_dir = os.path.join(get_package_share_directory('sn4_bringup'), 'launch')

    # Include camera launch file
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'camera.py'))
    )

    # Include LiDAR launch file
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'lidar.py'))
    )

    return LaunchDescription([
        camera_launch,
        lidar_launch,
    ])
