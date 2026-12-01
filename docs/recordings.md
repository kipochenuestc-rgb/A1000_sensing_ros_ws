# 录制结果检查

默认录制目录为 `/mnt/media/sda1/hasco_bag`，可在[采集配置](../capture/config/config.json)的 `record_root` 字段中核对。完成一次录制后，在产生这次录制的域控上运行以下命令。

```bash
cd /userdata/hasco
bash capture.sh record-status
session=$(cat capture/runtime/latest_session.txt)
source /opt/ros/humble/setup.bash
ros2 bag info "$session/bag"
```

`latest_session.txt` 保存最近一次会话的路径。`ros2 bag info` 需要本机安装 rosbag2 的 MCAP 存储插件。先看录制时长，再按话题核对消息数。例如，要确认一次采集同时包含点云和相机数据，应检查两个话题的消息数是否都大于零。

| 会话内的文件 | 用途 |
| --- | --- |
| `status.json` | 查看会话状态。出现 `finished_with_warnings` 时，继续检查告警和消息数 |
| `bag/metadata.yaml` | 查看各话题的消息数及数据文件列表 |
| `bag/*.mcap` | 实际写入的消息数据，较长的录制可能包含多个分片 |
| `receiver_stats.json` | 查看接收、写入及队列丢弃统计，定位消息数差异 |