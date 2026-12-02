import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

from launch_ros.actions import Node, SetUseSimTime
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_path = get_package_share_directory('himu_service')
    default_config_path = os.path.join("/starj_conf/yaml/",'imuconfig', 'dev_params.yaml')
    dimu_config_path = os.path.join(package_path, 'imuconfig', 'imu_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    imu_config_path = LaunchConfiguration('imu_config_path')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='device Yaml config file path'
    )
    declare_imu_config_path_cmd = DeclareLaunchArgument(
        'imu_config_path', default_value=dimu_config_path,
        description='imu Yaml config file path'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )

    declare_external_ntrip_cmd = DeclareLaunchArgument(
        'external_ntrip', default_value='false',
        description='Use external GGA/RTCM ROS interfaces instead of the built-in Qianxun SDK'
    )
    declare_tell_time_timeout_cmd = DeclareLaunchArgument(
        'tell_time_timeout', default_value='90',
        description='Vendor receiver time-setting timeout; use 0 to disable for external capture'
    )

    himu_service = Node(
        package='himu_service',
        name='himu_service',
        executable='himu_service',
        parameters=[config_path,
                    {'use_sim_time': use_sim_time,
                     'external_ntrip': ParameterValue(LaunchConfiguration('external_ntrip'), value_type=bool),
                     'tell_time_timeout': ParameterValue(LaunchConfiguration('tell_time_timeout'), value_type=int)},
                    imu_config_path],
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
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_imu_config_path_cmd)
    ld.add_action(declare_rviz_cmd)

    ld.add_action(declare_external_ntrip_cmd)
    ld.add_action(declare_tell_time_timeout_cmd)
    ld.add_action(himu_service)
    # ld.add_action(rviz_node)

    return ld
