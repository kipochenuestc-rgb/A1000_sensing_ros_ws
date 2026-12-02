#!/usr/bin/env bash
# 安装后在域控运行：只启动网络客户端，GGA 由现有新版 IMU 驱动提供。
set -e
TASK_NTRIP_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ! -f "$TASK_NTRIP_ROOT/private/ntrip_cmcc.json" ]]; then
  echo "缺少域控私有账号配置，请先在电脑执行 deploy_board_ntrip.py。" >&2
  exit 2
fi
source "$TASK_NTRIP_ROOT/env.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/hasco_gnss_logs}"
mkdir -p "$ROS_LOG_DIR"
echo "启动域控 NTRIP 客户端；请确认电脑端客户端已停止。"
exec flock --nonblock --no-fork --conflict-exit-code 73 "$TASK_NTRIP_ROOT/ntrip.lock" \
  /usr/bin/python3 -u -B "$TASK_NTRIP_ROOT/ros2_ntrip_client.py" run \
  --config "$TASK_NTRIP_ROOT/private/ntrip_cmcc.json"
