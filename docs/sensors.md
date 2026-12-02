# 传感器与话题

当前采集配置列出以下七个话题。表中的“必需”对应配置文件的 `required` 列表。[话题配置](../capture/config/topics.json)

| 数据 | 话题 | ROS 消息类型 | 必需 |
| --- | --- | --- | --- |
| 四路雷达点云 | `/sensing/point_cloud_hasco_4lidars` | `sensor_msgs/msg/PointCloud2` | 是 |
| 相机图像 | `/sensing/Data_Cam_Global` | `sensor_msgs/msg/Image` | 是 |
| 惯性测量 | `/sensing/Data_IMU` | `sensor_msgs/msg/Imu` | 是 |
| 里程计 | `/sensing/odom` | `nav_msgs/msg/Odometry` | 是 |
| 静态坐标变换 | `/tf_static` | `tf2_msgs/msg/TFMessage` | 是 |
| 动态坐标变换 | `/tf` | `tf2_msgs/msg/TFMessage` | 否 |
| GNSS 定位 | `/sensing/gnss/fix_fixed` | `sensor_msgs/msg/NavSatFix` | 否 |

在工作区根目录运行 `bash capture.sh nodes` 查看节点。需要核对发布端和录制端配置时，从[节点启动文件](../capture/launch/sensors.launch.py)查看节点参数，从[录制 QoS 配置](../capture/config/qos.yaml)查看话题订阅策略。

话题改名由统一启动文件应用，映射表见 `capture/config/topic_remappings.json`。消息内的坐标系名称保持不变，`/tf`、`/tf_static`、`/clock` 保留标准名称。仓库外底盘节点若提供里程，需在其启动入口把 `/odom` 映射到 `/sensing/odom`；不要只修改录包订阅。域控1无硬件验证步骤见项目 README。
