from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ld = LaunchDescription()

    graphslam_node = Node(
        package = "graphslam_global",
        executable = "graphslam_global"
    )

    perception_node = Node(
        package = 'early_stage_fusion',
        executable = 'dual_realsense'
    )
    ld.add_action(graphslam_node)
    ld.add_action(perception_node)

    return ld
