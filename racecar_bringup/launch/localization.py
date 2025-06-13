from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ld = LaunchDescription()

    graphslam_node = Node(
        package = "graphslam_global",
        executable = "graphslam_global"
    )

    ld.add_action(graphslam_node)

    return ld
