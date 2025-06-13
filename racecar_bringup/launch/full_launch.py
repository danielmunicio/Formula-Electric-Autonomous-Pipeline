from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    launch_dir = os.path.join(
        get_package_share_directory('racecar_bringup'), 'launch'
    )

    microcontroller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'microcontroller.py'))
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'perception.py'))
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'localization.py'))
    )

    pnc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'pnc.py'))
    )

    return LaunchDescription([
        microcontroller_launch,
        perception_launch,
        localization_launch,
        pnc_launch
    ])
