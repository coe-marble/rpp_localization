from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "namespace", default_value="",
            description="ROS namespace for the node and shared rpp_layout topic.",
        ),
        Node(
            package="rpp_localization",
            executable="estimator_script_node",
            name="estimator_script",
            namespace=LaunchConfiguration("namespace"),
            output="screen",
            parameters=[str(Path(get_package_share_directory("rpp_localization")) / "params" / "estimator.yaml")],
        ),
    ])
