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

## 基本使用

进入项目根目录后执行：

```bash
bash capture.sh start          # 启动传感器
bash capture.sh check          # 检查数据
bash capture.sh record-start   # 开始录包
bash capture.sh record-stop    # 停止录包
bash capture.sh record-status  # 查看最近一次录制结果
bash capture.sh stop           # 停止服务
```

传感器节点和数据话题使用 `/sensing` 前缀；`/tf`、`/tf_static` 和坐标系名称保持不变。
