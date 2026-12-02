# A1000_sensing_ros_ws

黑芝麻 A1000 域控上的 ROS 2 Humble 传感器工作区。相机、四路激光雷达和惯导节点发布 ROS 话题，采集程序将配置中的话题写入 MCAP，供离线检查与回放。

## 从哪里开始

- 查找点云、图像和定位话题，见[传感器与话题](docs/sensors.md)。
- 查找最近一次录制并核对消息数，见[录制结果检查](docs/recordings.md)。

## 工作区目录

| 路径 | 内容 |
| --- | --- |
| `catkin_ws/src/` | 相机、激光雷达和惯导 ROS 2 包 |
| `catkin_ws/install/` | 域控的已安装包和环境脚本 |
| `capture/` | 节点启动文件、录制程序和采集配置 |
| `calibration/` | 标定文件 |
| `ntrip_client/` | GNSS 差分数据客户端 |

在域控的 `/userdata/hasco` 下运行 `bash capture.sh status` 可查看服务状态。入口脚本会加载 ROS 2 Humble 和本工作区的环境。