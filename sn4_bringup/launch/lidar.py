from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    """
    Launch file for RSLiDAR sensor.

    Launches the RSLiDAR SDK node for point cloud acquisition and processing.
    Optional RViz2 visualization is commented out by default.
    """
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

        # RViz2 node with RSLiDAR config (optional - uncomment to enable)
        # Node(
        #     namespace='rviz2',
        #     package='rviz2',
        #     executable='rviz2',
        #     arguments=['-d', rviz_config]
        # ),
    ])
