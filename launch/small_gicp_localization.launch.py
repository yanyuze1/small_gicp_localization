from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    ld = LaunchDescription()

    config_file = PathJoinSubstitution(
        [FindPackageShare("small_gicp_localization"), "config", "localization_params.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("small_gicp_localization"), "rviz2", "localization.rviz"]
    )

    localization_node = Node(
        package="small_gicp_localization",
        executable="small_gicp_localization_node",
        name="small_gicp_localization_node",
        parameters=[config_file],
        output="screen"
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config], 
        output="screen"
    )

    ld.add_action(localization_node)
    ld.add_action(rviz_node)
    return ld
