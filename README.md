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
## `/sensing/` 话题前缀与无硬件验证

本改动通过启动 remapping 为雷达、相机、IMU/GNSS 和采集里程数据增加 `/sensing/` 前缀，不修改厂家驱动C++实现、标定、设备参数、消息内容或 `frame_id`。统一映射在 `capture/config/topic_remappings.json`；录包话题和必需话题在 `capture/config/topics.json`，QoS 在 `capture/config/qos.yaml`。三份配置修改时应保持一致。

`/tf`、`/tf_static`、`/clock`、`/rosout`、`/parameter_events` 保留 ROS 标准名称。例：`/Data_IMU` 改为 `/sensing/Data_IMU`，其 `Imu_qx` 坐标系不变。NTRIP 的 GGA/RTCM/固定解/状态发布订阅一起改名，不能只修改固定解话题。直接运行驱动包自己的旧 launch 文件仍使用旧名称；通过本项目 `capture/launch/sensors.launch.py` 启动才应用统一 remapping。

### 在域控1验证域控2配置

域控1在此仅作为 ROS 运行和编译设备，不要把它的台架标定、账号、IMU参数复制进仓库。以下测试不加载实物驱动、不打开串口、不连接 NTRIP 服务器、不启动底盘或感知模型。测试复用正式启动文件的 remapping 动作，将模拟发布者的旧话题改为新话题，并验证实际 C++ 录包后端的成组选帧、写入和读回。

先在 A1000 域控构建修改后的录包后端（单进程编译）：

```bash
cd /userdata/A1000_sensing_ros_ws
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B capture/async_recorder/scripts/build_async_recorder.py
```

再运行隔离测试；不要通过默认域0的旧采集入口启动：

```bash
cd /userdata/A1000_sensing_ros_ws
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=149 ROS_LOCALHOST_ONLY=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B capture/tests/verify_sensing_prefix.py --seconds 15 --output /tmp/sensing-prefix-verification.json
```

测试应正常退出并输出 JSON：全部映射后的传感器话题出现、旧名称没有泄漏、`/tf` 和 `/tf_static` 保留；7个录包话题非空；`all_accepted_written=true`；队列/DDS丢失为0；原始点云、图像和坐标名保持不变。实际网络连接由测试替身禁止，此验证不等于 RTK 固定解、传感器标定或实机采集验收。临时模拟 Bag 自动清理，仅保留指定的 JSON 报告。

### 回到域控2实机验收

1. 先停止原采集服务，避免端口和串口冲突。
2. 构建/安装域控2实际使用的驱动和录包后端，核对私有 NTRIP 配置及共享锁有效。
3. 本仓库的录包里程是 `/sensing/odom`。真实 `/odom` 若由仓库外的底盘节点发布，必须在那个发布者的启动配置中增加 `/odom:=/sensing/odom` remapping；本仓库无法替未启动的外部发布者改名。`/Chassis_Can_Data` 等底盘输入不因传感器输出改名而自动变化。
4. 按原方式启动 `bash capture.sh start`，执行 `bash capture.sh check --seconds 10`；检查传感器话题前缀和 TF。
5. 录制短包并核对消息数、成组统计及读回内容。RViz、SDK输入、定位等订阅方切换到新话题。

新前缀不会改变已有 Bag。回放旧包需要相同的播放 remapping，不能直接用新话题列表读取旧名称。

### 提交方式

在能访问 GitHub 的电脑端提交源码和配置。板端重新编译产生的可执行文件、`build.json`、编译缓存和测试日志不属于本次源码提交；域控2部署时按上面的命令重新构建。私有账号配置不提交。提交前检查 `git diff`，确认 `calibration/` 和驱动参数 YAML 没有设备参数变化；本次 `catkin_ws/` 的改动仅为命名空间兼容的 Python 启动文件及依赖声明。

### 节点名称与停止输出

统一采集入口也将驱动放入 `/sensing` 命名空间。正常传感器节点为 `/sensing/data_cam`、`/sensing/lidar_service_4lidars`、`/sensing/himu_service`、`/sensing/hasco_native_tf`、`/sensing/hasco_ntrip_client`。Python 辅助节点显式使用该命名空间；话题、`frame_id` 和 TF 标准名按上文约定处理。

相机、IMU的旧参数 YAML 以 `/data_cam`、`/himu_service` 为选择器，直接改节点命名空间会导致参数匹配失败。更新后的启动文件读取对应节点的原参数字典再交给节点，参数值和原始 YAML 不变，外部 `/starj_conf` 配置也不改写。仓库同时更新已安装的 Python 启动文件，域控部署时可重新构建以保持 source/install 一致。

`start` 只启动传感器，不录包。`record-start` 才开始录包。`stop` 现在仅报告本次停止的服务及当前是否有录包，不再自动打印历史会话；最近一次录制详情由 `record-status` 查询。仓库自带的 `runtime/latest_session.txt` 可能指向历史会话，不能据此判断当前正在录制。
