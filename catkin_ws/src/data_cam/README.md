# data_cam
摄像头读取与图像流发布节点

## 构建
```bash
docker run --rm \
    -v $(pwd):/root/ros_ws \
    --workdir=/root/ros_ws/ \
    192.168.1.110/perception/ros-cross-build:humble \
    colcon build --cmake-force-configure --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=/toolchain.cmake --packages-up-to data_cam
```

## 打包
获取版本号
```bash
export DATA_CAM_VERSION=$(grep -oP '(?<=<version>).*?(?=</version>)' install/data_cam/share/data_cam/package.xml)
```
打包压缩包
```bash
tar -czvf data_cam_${DATA_CAM_VERSION}.tar.gz install/data_cam
```

## 运行

```bash
ros2 launch data_cam node_launch.py
```