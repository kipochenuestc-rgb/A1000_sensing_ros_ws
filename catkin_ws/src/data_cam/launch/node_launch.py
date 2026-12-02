import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def node_parameters(path, node_name):
    """Load legacy root-scoped YAML without depending on the runtime namespace."""
    import yaml
    with open(path) as stream:
        data = yaml.safe_load(stream) or {}
    for selector in ('/' + node_name, '/sensing/' + node_name, '/**'):
        if selector in data:
            return data[selector]['ros__parameters']
    raise ValueError('No matching parameter selector for ' + node_name + ' in ' + str(path))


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
                parameters=[node_parameters(config, 'data_cam')],
            )
        ]
    )
