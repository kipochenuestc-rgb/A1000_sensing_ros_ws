#!/usr/bin/env bash
# Native workspace client: default ROS domain 0, caller may select another domain.
TASK_NTRIP_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$TASK_NTRIP_ROOT/ros_logs}" PYTHONDONTWRITEBYTECODE=1
mkdir -p "$ROS_LOG_DIR"
