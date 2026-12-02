# Integrated himu_odom


source extra_install/setup.bash
sh ./hrelease_sdk/install.sh
colcon_arm build --packages-select himu_service

reset;colcon build --packages-select himu_service
source ./install/setup.bash

ros2 launch himu_service himu.launch.py
ros2 launch himu_service traj.launch.py 