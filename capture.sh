#!/bin/bash
set -e
TASK_CAPTURE_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$TASK_CAPTURE_ROOT/catkin_ws/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
export FASTRTPS_DEFAULT_PROFILES_FILE="$TASK_CAPTURE_ROOT/capture/config/fastdds.xml"
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
export LD_LIBRARY_PATH="$TASK_CAPTURE_ROOT/catkin_ws/install/lidar_service_4lidars/lib/lidar_service_4lidars:${LD_LIBRARY_PATH:-}"
export ROS_LOG_DIR="$TASK_CAPTURE_ROOT/capture/logs"
mkdir -p "$ROS_LOG_DIR"
cd "$TASK_CAPTURE_ROOT/catkin_ws"
exec /usr/bin/python3 -u -B "$TASK_CAPTURE_ROOT/capture/src/control.py" "$@"
