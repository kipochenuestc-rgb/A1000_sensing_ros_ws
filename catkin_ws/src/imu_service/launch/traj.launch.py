import os.path
from yaml import load
try:
    from yaml import CLoader as Loader, CDumper as Dumper
except ImportError:
    from yaml import Loader, Dumper

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

from launch_ros.actions import Node, SetUseSimTime


def generate_launch_description():
    package_path = get_package_share_directory('himu_service')
    default_config_path = os.path.join(package_path, 'imuconfig', 'imu_params.yaml')

    print("config path: ", default_config_path)
    default_rviz_config_path = os.path.join(
        package_path, 'rviz_cfg', 'odom.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    with open(default_config_path, 'r') as f:
        odom_config = load(f, Loader)

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )

    himu_service_test = Node(
        package='himu_service',
        name='himu_service',
        executable='himu_service_test',
        parameters=[config_path],
        # prefix=['xterm -e gdb -ex run --args'],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        condition=IfCondition(rviz_use)
    )

    ld = LaunchDescription()
    if odom_config['/himu_service']['ros__parameters']['enable_vis'] == True and odom_config['/himu_service']['ros__parameters']['mode'] == "online":
        ld.add_action(declare_rviz_cmd)
        ld.add_action(declare_rviz_config_path_cmd)
        ld.add_action(rviz_node)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)

    ld.add_action(himu_service_test)

    return ld
