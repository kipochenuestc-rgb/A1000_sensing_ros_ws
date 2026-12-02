from launch import LaunchDescription  
from launch_ros.actions import Node
from launch.actions import SetEnvironmentVariable
import os
  
def generate_launch_description():
    # 获取包的安装路径
    package_dir = os.path.join(os.environ.get('AMENT_PREFIX_PATH', '').split(':')[0], 'lib', 'lidar_service_4lidars')
    
    return LaunchDescription([
        # 设置库路径环境变量
        SetEnvironmentVariable(
            name='LD_LIBRARY_PATH',
            value=package_dir + ':' + os.environ.get('LD_LIBRARY_PATH', '')
        ), 
        Node(  
            package='lidar_service_4lidars',  
            executable='lidar_service_4lidars',  
            name='lidar_service_4lidars',  
            output='screen',  
            parameters=[  
                {"port1": 9191}, 
                {"port2": 9192}, 
                {"port3": 9193}, 
                {"port4": 9194}, 
                {"config_port": 8081},
                {"calibration_file": "install/lidar_service_4lidars/lib/lidar_service_4lidars/calibration_S47.csv"},  
                {"parameter_config": "install/lidar_service_4lidars/share/lidar_service_4lidars/parameter_config.json"},
                {"diagnostics_list": "install/lidar_service_4lidars/share/lidar_service_4lidars/diagnostics_list.json"},
                {"pixel_row": 168},  
                {"pixel_col": 256},  
                {"tof_factor": 32.0},  
                {"tof_sub_factor": 1.0},  
                {"packets_num": 448},  
                {"echo_mode": 1},  
                {"min_x": 0.0},  
                {"tf_mode": True},
                {"config_packet_length": 256},
                {"diagnostics_packet_length": 10},
                {"precision_mode_index": 28},
                {"sample_mode_index": 56},
                {"safety_status_index": 22},
                {"point_num_in_packet_length_defined": 96},
                {"precision_mode_defined": 0},
                {"if_use_config_packets": False},
                {"if_use_merged_topic_name": True},
                {"topic_name_merged": "point_cloud_hasco_4lidars"},
                {"topic_name_lidar1": "point_cloud_hasco1"},
                {"topic_name_lidar2": "point_cloud_hasco2"},
                {"topic_name_lidar3": "point_cloud_hasco3"},
                {"topic_name_lidar4": "point_cloud_hasco4"},
                {"topic_name_lidar_diagnostics": "lidar_diagnostics_hasco"},
                {"pixel_col_upper": 255},
                {"pixel_col_lower": 0},
                {"if_multi": True},
                {"if_use_algo": False},
            ]  
        )  
    ])
