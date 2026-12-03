# RealSense 工作空间

双腕 D405 使用 RealSense ROS 驱动 `4.56.4` 和 RealSense SDK `2.56.4`。此目录集中保存驱动归档 `realsense-ros-4.56.4.tar.gz`、同名 `.sha256` 校验文件、解压后的 `src/` 和 colcon 产物。这些文件由 Git 忽略，整个工作空间通过独立流程部署。

## 部署归档

首次部署时，从本地仓库根目录将归档和校验文件上传到机器人宿主机。以下使用有线地址，无线连接时改用 `agi@192.168.31.149`。

```bash
ssh agi@10.0.1.41 'mkdir -p /home/agi/aimdk-fsc/realsense_ws'
scp realsense_ws/realsense-ros-4.56.4.tar.gz{,.sha256} \
  agi@10.0.1.41:/home/agi/aimdk-fsc/realsense_ws/
```

若机器人上的归档和校验文件仍存放在 `docker/vendor/`，请在下次工作区推送前移到 `realsense_ws/`。工作区推送的 `--delete` 会将远端旧目录列入待删除项。已安装的驱动可继续使用。

## 恢复源码与构建

在机器人 Humble 开发容器内执行。项目挂载使宿主机上的 `realsense_ws/` 在容器中同路径可见。构建需要 RealSense SDK `2.56.4` 开发文件及 `libeigen3-dev` 等驱动依赖。

首次恢复源码时，校验通过后解压到 `src/`。已有同版本源码时可直接构建。

```bash
cd /home/agi/aimdk-fsc/realsense_ws
mkdir -p src
sha256sum --strict -c realsense-ros-4.56.4.tar.gz.sha256 &&
  tar -xzf realsense-ros-4.56.4.tar.gz -C src
```

```bash
cd /home/agi/aimdk-fsc/realsense_ws
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths src --packages-select realsense2_camera_msgs realsense2_camera \
  --executor sequential --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

启动腕部相机或采集相机话题的终端需加载 `/home/agi/aimdk-fsc/realsense_ws/install/local_setup.bash`。 [相机启动与单帧检查](../overlay/src/functions/README.md#左右腕部-d405-与单帧图像) · [采集选流](../overlay/src/data_collection/README.md#统一启动与来源选择)
