import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("data_cam"), "config", "params.yaml"
    )
    return LaunchDescription(
        [
            Node(
                package="data_cam",
                executable="data_cam_node",
                name="data_cam",
                parameters=[config],
            )
        ]
    )
