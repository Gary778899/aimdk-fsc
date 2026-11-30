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

在本地工作区修改代码、完成必要的静态检查后，在 VS Code 中依次运行：

1. `机器人：预览同步`：使用 rsync 的 `--dry-run` 查看待同步与待删除内容。
2. `机器人：推送工作区`：确认预览后，实际推送代码。

所有机器人任务启动时选择 SSH 连接，默认有线 `agi@10.0.1.41`，无线为
`agi@192.168.31.149`；预览和实际推送应选择同一地址。
远端项目目录统一为 `/home/agi/aimdk-fsc/`，连接选项与参数见
[.vscode/tasks.json](.vscode/tasks.json) 的 `inputs` 和各任务定义。
两个任务使用 rsync `--relative` 的 `/./` 分界，将本地 `overlay/src/` 映射到
机器人 `aimdk-fsc/src/`，将根目录 `scripts/`、`docker/` 映射到同名目录。
只有这三个目录参与同步；厂商副本、`realsense_ws/`、本地研究文档和数据不会被推送。
沿用 `--delete`，只清理上述目标目录中本地已不存在且未被排除规则保护的内容。
保留现有数据、日志、构建产物等排除规则，以及对 `src/locomotion_wrapper/` 的排除，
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

首次部署 RealSense 驱动时，在机器人开发容器内从已同步的归档恢复源码：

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
图像默认写入项目 `data/images/`，复用“机器人：下载采集数据”任务下载。

根据容器内构建和实机测试结果在本地继续修改，再次同步并验证。
进入容器的常用命令见下文；如容器名称或配置变更，先核对实际环境。

### 3. 下载数据并保存日志

完整遥操试次保存在机器人 `/home/agi/aimdk-fsc/data/teleop/<试次编号>/`。
运行“机器人：下载采集数据”时填入试次编号 `YYYYMMDD_HHMMSS[_序号]`，一次将已收尾的
MCAP、`manifest.json`、XR 和控制日志下载到本地 `data/teleop/<试次编号>/`。
历史 `data/experiments/<任务>/<会话>/` 仍可输入 `<任务>/<会话>` 下载，任务名可用英文字母、数字、下划线或连字符。
输入 `all` 下载全部数据。 [单次示教录制与读回](overlay/src/data_collection/README.md#单次示教录制与读回)

轨迹上传使用 VS Code 任务`机器人：推送轨迹`，将本地`data/trajectories/`内的内容
推送到所选连接的`/home/agi/aimdk-fsc/data/trajectories/`，自动创建远端目录。
任务使用`--checksum`比较内容，同路径内容不同时覆盖远端文件，保留远端独有文件；
本地源目录须已存在。轨迹上传独立于源码同步，使用中的轨迹应在回放结束后更新。

1. 停止实验、自研节点和采集，等待录制文件关闭。
2. 在本地 VS Code 按需运行 `机器人：下载采集数据` 和 `机器人：下载日志`；清理前应完成所需数据及日志的下载。
3. 确认各任务正常结束，核对本地会话文件和日志，必要时读回数据。

`机器人：下载采集数据` 将所选连接的 `/home/agi/aimdk-fsc/data/` 内的内容按相对路径单向下载到
当前项目根目录的 `data/`，本地目录不存在时会创建。选择 `all` 时，如果机器人端 data 目录不存在，任务提示无数据并正常结束。
`机器人：下载日志` 将所选连接的 `/home/agi/aimdk-fsc/log/` 和
`/home/agi/aimdk-fsc/realsense_ws/log/` 内的全部内容单向下载到本地同名相对路径，
包括双臂控制 JSONL 日志及两个工作空间的构建、调试和验证日志。
下载前应等待相关程序退出、日志写盘；不存在的日志目录跳过。

两个下载任务均不删除机器人源文件或本地独有文件；使用 `--checksum` 比较已有文件内容，
同路径内容不同时更新本地文件。每次采集应使用不同的会话目录名，避免覆盖历史数据。
两个任务独立运行，均不会自动触发清理。

### 4. 清理机器人工作内容

停止实验、采集和使用相关目录的自研节点，并下载和核对所需数据及日志后，
在本地 VS Code 运行 `机器人：预览全量清理`。核对预览后运行 `机器人：执行全量清理`。
两个任务选择同一 SSH 地址，无线连接选择 `agi@192.168.31.149`。
仅清理数据和日志时，使用下文的清理命令。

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

连接地址变更时，更新 `.vscode/tasks.json` 的 `inputs`；清理脚本通过 `--host` 指定地址。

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
