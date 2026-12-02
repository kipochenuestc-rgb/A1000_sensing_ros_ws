#!/usr/bin/env bash
# 安装后在域控运行：采样 GGA、客户端及串口写入状态，不额外连接移动账号。
set -e
TASK_NTRIP_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$TASK_NTRIP_ROOT/env.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/hasco_gnss_logs}"
mkdir -p "$ROS_LOG_DIR"
exec /usr/bin/python3 -B "$TASK_NTRIP_ROOT/board_ntrip_runtime.py" check "$@"
