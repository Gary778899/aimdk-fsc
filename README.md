# AimDK FSC

## 工作区分层

本地使用一个 Git 仓库，厂商 SDK、自研 overlay 和 RealSense 驱动分别使用独立工作空间：

```text
underlay/
  src/aimdk_msgs、ruckig、examples、py_examples、robotop
  version、topics_and_services、run_docs.sh、docs/cn/
  extra/       # 强化学习参考工程及补充模型，忽略Git、不同步、不构建
overlay/
  src/functions、remote_control、test、data_collection、locomotion_wrapper
realsense_ws/
  src/realsense-ros-4.56.4/  # RealSense 驱动独立工作空间
scripts/       # 构建入口及本地远程清理工具
docker/        # 容器镜像定义及启动脚本
docs/          # 自研规划与实验记录
data/、log/、exports/
```

机器人端沿用 `/home/agi/aimdk` 作为固定厂商 underlay，
`/home/agi/aimdk-fsc` 存放自研 overlay、容器脚本和采集数据，路径不增加上述本地目录层级。
本地 `underlay/` 仅保留 SDK 副本供查阅，不参与日常同步。
其中 `extra/` 保留 `COLCON_IGNORE`，当前厂商包和自研包均不以它作为构建或运行依赖。
固定 SDK 和本地副本应保持版本对应，升级 SDK 时重新核对并构建 underlay。
`locomotion_wrapper` 保留在本地 overlay 中，本轮不推送、不构建。
`realsense_ws` 在本地与机器人端均保持同名目录；第三方源码从
`docker/vendor/realsense-ros-4.56.4.tar.gz` 恢复，不纳入 Git，构建和安装产物也不纳入 Git。
与固定 underlay 一样，RealSense 工作空间不参与日常同步和清理。

## 项目工作流程

### 1. 本地修改与代码同步

在本地 VS Code 运行 **机器人：文件管理**，或在项目根目录运行 `python3 scripts/robot_tasks.py`。
在终端先选有线 `agi@10.0.1.41` 或无线 `agi@192.168.31.149`，再选任务类别和范围。
预览成功后输入 `y` 执行，直接回车返回类别菜单。

修改代码并完成静态检查后，选择 **推送 → 工作区**。预览列出待同步与待删除内容。
工作区和轨迹推送都会先检查远端目标目录。目录缺失时，核对预览后确认创建并推送。
同一次推送的目录检查、预览和传输共用一条 SSH 连接，使用密码登录时在连接建立时输入一次。
远端项目目录为 `/home/agi/aimdk-fsc/`，连接地址在 [robot_tasks.py](scripts/robot_tasks.py) 中维护。

工作区推送使用 rsync `--relative` 的 `/./` 分界，将本地 `overlay/src/` 映射到
机器人 `aimdk-fsc/src/`，将根目录 `scripts/`、`docker/`、`deploy/deploy_real/` 映射到同名路径。
实机部署文件统一放入 `deploy/deploy_real/`，各级 Markdown 文件由 `*.md` 排除规则过滤。 [实机部署资产](deploy/README.md#实机只读推理资产)
沿用 `--delete`，只清理上述目标目录中本地已不存在且未被排除规则保护的内容。
排除 `docker/vendor/`、数据、日志、构建产物和 `src/locomotion_wrapper/` 等，
不使用 `--delete-excluded`。受保护的旧安装产物不会因推送自动清理。

### 2. 容器内构建与验证

机器人宿主机的项目目录为 `/home/agi/aimdk-fsc`，通过目录绑定挂载至容器内同一路径；
固定厂商目录 `/home/agi/aimdk` 也需在容器中同路径可见。
`docker/run.sh` 包含这两处挂载；数据目录 `/home/agi/aimdk-fsc/data` 复用项目挂载。
已有容器是否具备挂载以实际创建配置为准，修改脚本不会更新已有容器的挂载。
在宿主机执行 `bash /home/agi/aimdk-fsc/docker/run.sh` 可复用或创建容器。
在机器人 Humble 容器内构建、运行和测试依赖 ROS 2、SDK 或硬件的代码。

首次分层由用户停止自研程序、下载数据和日志，并清空机器人 `aimdk-fsc` 内容后再推送，
避免旧混合工作区的安装结果残留；保留 `/home/agi/aimdk`。
若固定 underlay 尚未构建，在未加载旧 FSC 安装环境的新容器终端执行一次：

```bash
cd /home/agi/aimdk
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select aimdk_msgs ruckig examples py_examples robotop
```

已有与当前 Humble 容器匹配的安装结果时可复用，无需重复构建。
上面的命令使用默认 `install/`；若已有安装目录名称不同，须核实并使用实际目录。
underlay 固定后，在另一个未加载旧 overlay 的容器终端构建自研包：

```bash
cd /home/agi/aimdk-fsc
bash scripts/build_overlay.sh
```

默认只构建 `aimdk_test`、`remote_control`、`aimdk_functions`、`data_collection`，也可只构建指定包：

```bash
bash scripts/build_overlay.sh aimdk_functions
```

首次使用遥操入口时同时构建依赖：`bash scripts/build_overlay.sh remote_control aimdk_functions`。
XR输入、会话与坐标映射见[遥操输入包说明](overlay/src/remote_control/README.md)。

入口 [build_overlay.sh](scripts/build_overlay.sh) 默认加载
`/home/agi/aimdk/install/setup.bash`；通过环境变量 `AIMDK_UNDERLAY_INSTALL` 可指定其他安装目录。
它使用 `--base-paths src --packages-select`，不递归构建厂商包，不接受 locomotion 或其他包名。
默认启用 `--symlink-install`。首次构建成功后，修改 `aimdk_test`、`remote_control`、`aimdk_functions`
已有 Python 模块，只需推送工作区并重启对应命令；运行中的进程需先退出再同步。
新增、删除模块，修改 `setup.py`、命令入口、依赖或安装资源，以及修改 C++ 代码后，重新构建对应包。
切换安装方式后须完成一次构建；若提示旧安装文件与符号链接冲突，清理报错包对应的
`build/<包名>`、`install/<包名>` 后重建，保留源码、数据和日志。
采集器 SDK 版本从 underlay 安装目录同级 `version` 读取，可用 `AIMDK_SDK_VERSION_FILE`
指定真实版本文件；缺失时记录 `unknown`，不使用本地副本冒充机器人 SDK 版本。
脚本不自动安装依赖或构建 underlay，自研包可按实际依赖就绪情况分别构建。

每个运行终端加载厂商和自研安装环境，再执行所需命令：

```bash
source /home/agi/aimdk/install/setup.bash
source /home/agi/aimdk-fsc/install/local_setup.bash
ros2 pkg prefix aimdk_msgs
ros2 pkg prefix aimdk_functions
ros2 run aimdk_functions upper_body_control --help
```

两项 prefix 应分别指向固定 underlay 和 FSC overlay 的安装目录。
自定义 underlay 安装路径也需用于运行终端。构建脚本在子进程中加载环境，不会修改调用终端。
工作区依赖链及 `setup`／`local_setup` 语义见
[colcon 官方说明](https://colcon.readthedocs.io/en/released/user/using-multiple-workspaces.html)。

本地布局下，构建脚本可识别 `overlay/src/` 并定位自研工作区；
本地电脑仍仅用于编辑和静态检查，不执行依赖机器人环境的构建。

首次部署 RealSense 驱动时，先单独上传归档到机器人项目的 `docker/vendor/`，
再在机器人开发容器内恢复源码：

```bash
cd /home/agi/aimdk-fsc
mkdir -p realsense_ws/src
tar -xzf docker/vendor/realsense-ros-4.56.4.tar.gz -C realsense_ws/src
```

RealSense 驱动在开发容器内单独构建；后续驱动源码或依赖变更时重新构建：

```bash
source /opt/ros/humble/setup.bash
cd /home/agi/aimdk-fsc/realsense_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --base-paths src \
  --packages-select realsense2_camera_msgs realsense2_camera \
  --executor sequential --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

当前已验证的 SDK 为 RealSense `2.56.4`；构建需其开发文件及 `libeigen3-dev` 等驱动依赖。
运行相机的终端再加载 `/home/agi/aimdk-fsc/realsense_ws/install/local_setup.bash`。
左右 D405 的序列号绑定、统一启动和单帧 PNG 保存步骤见
[功能包相机说明](overlay/src/functions/README.md#左右腕部-d405-与单帧图像)。
图像默认写入项目 `data/images/`，通过文件管理入口选择 **下载 → 仅数据**，依次输入 `images` 和 `all` 下载。

根据容器内构建和实机测试结果在本地继续修改，再次同步并验证。
进入容器的常用命令见下文；如容器名称或配置变更，先核对实际环境。

### 3. 下载数据并保存日志

停止实验、自研节点和采集，等待录制与日志写盘。在 **机器人：文件管理 → 下载** 中选择范围：

- **仅日志**将机器人 `/home/agi/aimdk-fsc/log/` 下载到本地 `log/`。目录缺失时跳过。
- **仅数据**先输入机器人 `/home/agi/aimdk-fsc/data/` 下的文件夹，如 `whole_body_imu`、`teleop` 或 `experiments/<任务>`。每级名称可用英文字母、数字、下划线和连字符。输入 `all` 下载整个 `data/`，目录缺失时跳过。
  选定文件夹后，输入 `YYYYMMDD_HHMMSS[_序号]` 下载一次采集，或输入 `all` 或直接回车下载该文件夹。下载保留 `data/` 下的相对路径。
  按编号下载会检查试次清单的 `capture.state` 为 `finished`。没有试次清单时，若存在 `session.json` 则检查其 `closed` 为 `true`。两者均缺失时照常下载，成功后在终端提示已跳过采集收尾检查。 [单次示教录制与读回](overlay/src/data_collection/README.md#单次示教录制与读回)
- **全部下载**下载项目日志和整个数据目录。终端分别显示结果，任一项失败时任务返回失败。

同一次下载的目录检查、试次收尾检查、预览和传输共用一条 SSH 连接，使用密码登录时在连接建立时输入一次。
下载预览列出拟新增或更新的文件，确认后创建所需本地目录。下载使用 `--checksum`
比较内容并更新同路径文件，保留机器人源文件及本地独有文件。每次采集使用独立会话目录名，避免覆盖历史数据。
下载结束后核对会话文件和日志。

向机器人上传轨迹时，在文件管理入口选择 **推送 → 轨迹**，将本地 `data/trajectories/` 传到远端同名目录。
本地源目录须已存在。推送使用 `--checksum` 比较内容并更新同路径文件，保留远端独有文件。
使用中的轨迹应在回放结束后更新。

### 4. 清理机器人工作内容

停止实验、采集和使用相关目录的自研节点，并下载和核对所需数据及日志后，在
**机器人：文件管理 → 清理** 中选择 **数据和日志** 或 **全量清理**。核对预览中的待删除子项后确认执行。

脚本默认通过 SSH 在机器人宿主机清空 `/home/agi/aimdk-fsc` 下的
`data/` 和 `log/`，包括隐藏文件，保留目录本身及权限；
目标目录不存在时提示并跳过。默认清理保留源码、构建和安装产物。
添加 `--all` 时清空 `/home/agi/aimdk-fsc` 中除 `realsense_ws/` 外的内容，
包括 overlay 的源码、构建、安装产物及 `docker/vendor` 归档；保留项目根目录。
两种清理模式均保留完整的 `realsense_ws/`，包括其源码、构建、安装产物和日志。
绑定挂载使清理结果同时反映到容器内，无需进入、停止或删除容器。

下载与清理独立运行；脚本不检查下载结果、不停止节点、不自动使用 sudo。
权限不足、连接中断或子挂载点等错误可能导致部分删除，须检查输出，不能视为清理成功。

### 5. 下次使用

保留现有容器及挂载配置时，默认清理后可继续使用现有代码和构建产物。
如果使用了 `--all`，下次重新同步后运行 `bash scripts/build_overlay.sh` 构建自研包，
再加载所用工作空间的安装环境运行。
固定 underlay 和 `realsense_ws` 保留，均无需因清理而重新构建；
通常无需重新构建镜像或重新创建容器。

## 常用命令

### 进入开发容器

在机器人宿主机执行；当前记录的容器名为 `aimdk-dev-fsc`。

```bash
podman exec -it aimdk-dev-fsc bash
```

### 预览机器人目录清理

在本地项目根目录执行，仅列出待清理内容。清理脚本默认连接有线地址，
无线连接在各清理命令后添加 `--host agi@192.168.31.149`：

```bash
python3 scripts/robot_cleanup.py
python3 scripts/robot_cleanup.py --host agi@192.168.31.149
```

### 执行机器人目录清理

停止实验和采集、下载并核对数据及日志后，在本地项目根目录执行。

```bash
python3 scripts/robot_cleanup.py --execute
```

如需同时清理项目源码和构建产物（保留 `realsense_ws/`），先预览全部范围，再执行：

```bash
python3 scripts/robot_cleanup.py --all
python3 scripts/robot_cleanup.py --all --execute
```
