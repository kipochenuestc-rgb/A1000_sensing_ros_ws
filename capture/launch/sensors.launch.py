from pathlib import Path
import json
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, EmitEvent, GroupAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import SetRemap, PushRosNamespace

def sensor_remap_actions(root):
    remaps = json.loads((root/'capture/config/topic_remappings.json').read_text())
    return [PushRosNamespace('sensing'), *[SetRemap(src=old, dst=new) for old, new in remaps.items()]]

def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    include = lambda p: PythonLaunchDescriptionSource(str(p))
    lidar = Path(get_package_share_directory('lidar_service_4lidars')) / 'lidar_service_s47.py'
    camera = Path(get_package_share_directory('data_cam')) / 'launch/node_launch.py'
    imu = Path(get_package_share_directory('himu_service')) / 'launch/himu.launch.py'
    # Any driver/client/helper exit closes the group; do not silently leave partial acquisition running.
    shutdown = RegisterEventHandler(OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason='capture child exited'))]))
    return LaunchDescription([
        GroupAction([
            *sensor_remap_actions(root),
            shutdown,
            IncludeLaunchDescription(include(lidar)),
            IncludeLaunchDescription(include(camera)),
            IncludeLaunchDescription(include(imu), launch_arguments={'external_ntrip':'true', 'tell_time_timeout':'0'}.items()),
            ExecuteProcess(cmd=['bash', str(root/'ntrip_client/start_ntrip.sh')], output='screen'),
            ExecuteProcess(cmd=['/usr/bin/python3', '-u', '-B', str(root/'capture/src/tf_publisher.py')], output='screen'),
        ]),
    ])
