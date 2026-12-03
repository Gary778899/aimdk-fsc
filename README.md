# AimDK FSC

智元 X2 Ultra 科研工作区，用于数据采集、PICO 遥操、上肢控制和算法实机验证。日常在本地编辑并做静态检查，随后同步到机器人，在 ROS 2 Humble 开发容器内构建和验证。 [目录与开发约定](AGENTS.md) · [开发计划](docs/dev_plan.md) · [测试待办](docs/to-do-list.md)

## 项目工作流程

### 1. 本地修改与代码同步

在 VS Code 运行任务 **机器人：文件管理**，或在本地仓库根目录执行 `python3 scripts/robot_tasks.py`。先选有线 `agi@10.0.1.41` 或无线 `agi@192.168.31.149`，再选任务和范围。核对预览后输入 `y` 执行。 [文件管理脚本](scripts/robot_tasks.py)

选择 **推送 → 工作区**，将 `overlay/src/` 同步到机器人 `/home/agi/aimdk-fsc/src/`，并同步 `scripts/`、`docker/` 和 `deploy/deploy_real/` 到项目下的同名目录。预览包含远端待删除项。排除规则保护数据、日志和构建产物。RealSense 工作空间单独部署。

推送目标目录缺失时，确认后由脚本创建并传输。

### 2. 容器内构建与验证

在机器人宿主机启动或复用开发容器，再进入容器。容器内应能访问同路径挂载的 `/home/agi/aimdk` 和 `/home/agi/aimdk-fsc`。首次创建需要脚本指定的镜像，已有容器沿用创建时的挂载。 [容器启动脚本](docker/run.sh)

```bash
bash /home/agi/aimdk-fsc/docker/run.sh
podman exec -it aimdk-dev-fsc bash
```

在容器内构建自研包。默认构建全部四个自研包，可在命令末尾指定包名。首次部署遥操可执行 `bash scripts/build_overlay.sh remote_control aimdk_functions`。 [构建脚本](scripts/build_overlay.sh) · [采集包依赖](overlay/src/data_collection/README.md#构建前准备依赖)

```bash
cd /home/agi/aimdk-fsc
bash scripts/build_overlay.sh
```

已有 Python 模块可在首次 `--symlink-install` 构建后同步并重启对应进程。C++ 代码、命令入口、依赖或安装资源有变更时，重新构建对应包。默认使用 `/home/agi/aimdk/install`。使用自定义 SDK 安装目录时，构建通过 `AIMDK_UNDERLAY_INSTALL` 指定，运行终端加载同一目录的 `setup.bash`。

每个运行终端加载安装环境。可用 `ros2 pkg prefix aimdk_functions` 核对当前加载的 overlay。

```bash
cd /home/agi/aimdk-fsc
source /home/agi/aimdk/install/setup.bash
source install/local_setup.bash
```

| 要执行的任务 | 操作说明 |
| --- | --- |
| 选择采集来源、录制并读回 MCAP | [数据采集](overlay/src/data_collection/README.md#常用采集流程) |
| 检查 PICO 输入、独立录制 XR | [遥操输入](overlay/src/remote_control/README.md#常用命令) |
| 运行上肢控制、PICO 双臂遥操或轨迹回放 | [上肢控制](overlay/src/functions/README.md#上肢实验常用命令) · [轨迹回放](overlay/src/functions/README.md#双臂轨迹导出与回放) |
| 将示教、XR 和机器人数据归入同一次试次 | [单次示教录制与读回](overlay/src/data_collection/README.md#单次示教录制与读回) |
| 运行诊断和实验工具 | [实验工具](overlay/src/test/README.md) |
| 配置 PC2 推理环境、验证站立控制与 MOB | [实机部署](deploy/README.md) |

### 3. 下载数据并保存日志

结束实验并停止录制，确认会话已写盘，再在本地进入 **机器人：文件管理 → 下载**。

- **仅数据**先填远端 `data/` 下的相对目录，例如 `teleop`，再填完整试次目录名 `YYYYMMDD_HHMMSS[_序号]`。在试次提示处输入 `all` 或回车可下载该目录，在首次目录提示处输入 `all` 可下载整个 `data/`。下载保留相对路径。按试次编号下载时，脚本依据已有清单检查采集是否收尾。 [下载脚本](scripts/download_collection.sh)
- **仅日志**将项目 `log/` 下载到本地 `log/`。**全部下载**同时下载项目日志和整个 `data/`。

下载后核对本地试次目录、读回结果和相关日志，保留同一次实验的完整记录。

## 首次部署

### 厂商 SDK

机器人 `/home/agi/aimdk` 需要已有适配当前 Humble 容器的 `install/setup.bash`。若需要首次构建，在未加载旧 overlay 的机器人容器终端执行。

```bash
cd /home/agi/aimdk
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select aimdk_msgs ruckig examples py_examples robotop
```

### RealSense 工作空间

腕部相机驱动的归档、校验文件和构建产物统一放在 `realsense_ws/`。 [驱动部署与构建](realsense_ws/README.md) · [相机启动与单帧检查](overlay/src/functions/README.md#左右腕部-d405-与单帧图像)
