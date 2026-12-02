#!/usr/bin/env bash
# 安装后在域控运行：仅停止本目录的网络客户端，保留 IMU、其他采集和 SSH。
set -e
TASK_NTRIP_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec /usr/bin/python3 -B "$TASK_NTRIP_ROOT/board_ntrip_runtime.py" stop
