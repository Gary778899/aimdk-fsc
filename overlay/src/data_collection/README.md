# data_collection 使用说明

版本 `0.3.0`，适用于机器人 Ubuntu 22.04／ROS 2 Humble、AimDK 1.1 和 X2 Ultra。当前版本已完成机器人容器验收。 [采集实测记录](../../../docs/dev_plan.md#数据采集与示教闭环)

## 常用采集流程

在机器人 Humble 容器的终端 A 和 B 分别加载环境。 [项目构建与运行环境](../../../README.md#2-容器内构建与验证)

```bash
cd /home/agi/aimdk-fsc
source /home/agi/aimdk/install/setup.bash
source /home/agi/aimdk-fsc/install/local_setup.bash
```

| 目的 | 操作入口 | 主要产物 |
| --- | --- | --- |
| 只采机器人数据 | [启动选流](#统一启动与来源选择) → [手动起停和读回](#手动起停与读回) | MCAP、`session.json` |
| 单独验收 PICO 输入 | [独立 PICO 输入采集](../remote_control/README.md#独立-pico-输入采集) | 原始 XR MCAP、`xr.jsonl`、对账报告，可在无夹爪时使用 |
| 录制完整的遥操试次 | [`python3 scripts/record_trial.py record`](../remote_control/README.md#完整遥操试次录制) | MCAP、XR 与控制日志、`manifest.json`、读回报告 |

### 统一启动与来源选择

终端 A 启动采集器并保持运行。以下为全身反馈、HAL 指令和 IMU 的无图像录制。

```bash
ros2 launch data_collection data_collection.launch.py \
  profile:=whole_body_imu
```

用 `profile` 选择预设，或用逗号分隔的 `streams` 覆盖预设。只选预计有数据的来源，任一已选话题零样本都会影响完整性。以下只采双臂反馈与左腕彩色图像，在终端 A 加载 RealSense 环境后启动。 [预设配置](config/collection_profiles.json) · [RealSense 部署与构建](../../../realsense_ws/README.md)

```bash
source /home/agi/aimdk-fsc/realsense_ws/install/local_setup.bash
ros2 launch data_collection data_collection.launch.py \
  streams:=arms,wrist_left_rgb
```

| `profile` | 采集内容 |
| --- | --- |
| `upper_body`（默认） | 双臂、夹爪反馈及胸部、骨盆 IMU |
| `whole_body_imu` | 头部、双臂、腰、双腿、夹爪反馈及对应 HAL 指令，另含胸部和骨盆 IMU |
| `teleop` | `whole_body_imu` 加 PICO 原始回调 `xr_raw` |
| `whole_body_commands` | 头部、双臂、腰、双腿、夹爪的 HAL 指令 |
| `manipulation` | 双臂、夹爪反馈、HAL 手臂指令、头部 RGBD、双腕 RGB |
| `camera_check` | 头部 RGBD、双腕 RGB |
| `full-no-cam` | 全身关节及夹爪反馈、对应 HAL 指令、胸部和骨盆 IMU |
| `full` | `full-no-cam` 加头部及双腕 RGBD |

图像自动附带内参。入口默认只启动选中的腕部驱动，已有驱动时加 `start_wrist_cameras:=false`。更换来源时先 STOP，再关闭终端 A 的 launch 并按新参数启动。保持同一选流时可连续录制多次。全部来源 ID 见[功能与数据范围](#功能与数据范围)。

### 手动起停与读回

终端 B 在采集器就绪后开始录制。收到 START 的 `ACK` 后执行本轮实验，其间用 STATUS 查看各来源是否收到数据及队列丢弃数。

```bash
ros2 run data_collection collection_control START
ros2 run data_collection collection_control STATUS
```

结束时先停止录制。

```bash
ros2 run data_collection collection_control STOP
```

收到 `ACK` 后，从 STATUS 取实际会话路径并读回。STOP 超时时按[会话控制与状态](#会话控制与状态)确认关闭后再读回。

```bash
SESSION=$(ros2 run data_collection collection_control STATUS | python3 -c 'import json, sys; print(json.load(sys.stdin)["session_dir"])')
ros2 run data_collection inspect_collection "$SESSION" --verify-mcap
```

确认 `session.json` 中 `complete=true`，各选中话题均有样本、`submitted=written`、`dropped=0`，并核对 MCAP 读回结果。

## 功能与数据范围

按配置只读订阅关节反馈、HAL 指令、IMU、相机等来源，按各路接收频率将完整消息保存到 MCAP，跨来源配对留给离线分析。选中 `xr_raw` 时，同一会话也保存 XR 发布端提供的原始回调。采集器通过 ZeroMQ 处理 START／STOP／STATUS，记录逐流计数与丢弃，并提供通用 MCAP 读回。XR 协议和输入质量由 `remote_control` 解释。

来源目录为 [x2_sources.json](config/x2_sources.json)，包含消息类型、QoS 和图像关联内参：

| 来源 ID | 话题 | 类型 |
| --- | --- | --- |
| `xr_raw` | `/remote_control/xr/raw` | `std_msgs/msg/String` |
| `arms` | `/aima/hal/joint/arm/state` | `aimdk_msgs/msg/JointStateArray` |
| `hands` | `/aima/hal/joint/hand/state` | `aimdk_msgs/msg/HandStateArray` |
| `head_joints` | `/aima/hal/joint/head/state` | `aimdk_msgs/msg/JointStateArray` |
| `waist` | `/aima/hal/joint/waist/state` | `aimdk_msgs/msg/JointStateArray` |
| `legs` | `/aima/hal/joint/leg/state` | `aimdk_msgs/msg/JointStateArray` |
| `arm_commands` | `/aima/hal/joint/arm/command` | `aimdk_msgs/msg/JointCommandArray` |
| `head_commands` | `/aima/hal/joint/head/command` | `aimdk_msgs/msg/JointCommandArray` |
| `waist_commands` | `/aima/hal/joint/waist/command` | `aimdk_msgs/msg/JointCommandArray` |
| `leg_commands` | `/aima/hal/joint/leg/command` | `aimdk_msgs/msg/JointCommandArray` |
| `hand_commands` | `/aima/hal/joint/hand/command` | `aimdk_msgs/msg/HandCommandArray` |
| `imu_chest` | `/aima/hal/imu/chest/state` | `sensor_msgs/msg/Imu` |
| `imu_pelvis` | `/aima/hal/imu/torso/state` | `sensor_msgs/msg/Imu` |
| `head_rgb`、`head_depth` | `/aima/hal/sensor/rgbd_head_front/rgb_image`、`depth_image` | `sensor_msgs/msg/Image` |
| `wrist_left_rgb`、`wrist_left_depth` | `/wrist/left/color/image_rect_raw`、`/wrist/left/depth/image_rect_raw` | `sensor_msgs/msg/Image` |
| `wrist_right_rgb`、`wrist_right_depth` | `/wrist/right/color/image_rect_raw`、`/wrist/right/depth/image_rect_raw` | `sensor_msgs/msg/Image` |

头部、手臂、腰部和双腿指令沿用 SDK [motocontrol 示例](../../../underlay/src/py_examples/py_examples/motocontrol.py)，
保存完整 `JointCommandArray`，包含各关节的名称、position、velocity、effort、stiffness 和 damping。
夹爪指令依据 SDK [hand_control 示例](../../../underlay/src/py_examples/py_examples/hand_control.py)及
[HandCommandArray](../../../underlay/src/aimdk_msgs/interface/robot/hal/msg/HandCommandArray.msg)，
保留左右夹爪类型及各自指令数组中的全部字段。所有指令来源的 QoS 为 best_effort／volatile、depth=100，
保留 `header.stamp`、`meas_stamp` 和 `sequence`，复用现有原始消息写入与收尾计数。

骨盆 IMU 沿用现有[上肢反馈订阅](../functions/aimdk_functions/upper_body_ros.py)中的话题映射：
SDK 将 `/aima/hal/imu/torso/state` 标注为腰部 IMU，项目将其作为 pelvis IMU 使用，
现有实机记录的 `frame_id` 为 `base_link`。采集保留原始 `header`、姿态、角速度、线加速度及协方差，不转换坐标系。

每路图像自动附带 `<来源ID>_info`，类型为 `sensor_msgs/msg/CameraInfo`。头部对应 `rgb_camera_info`／`depth_camera_info`，腕部对应 `color/camera_info`／`depth/camera_info`。RGB 与深度可分别选择。扩展同类型来源时修改目录与预设；新增消息结构时补充显式类型适配。

关节来源依据 SDK [motocontrol 示例](../../../underlay/src/py_examples/py_examples/motocontrol.py)与[关节接口定义](../../../underlay/src/aimdk_msgs/interface/robot/hal/msg/JointStateArray.msg)。头部相机、IMU 与 HAL 接口依据 SDK 官方示例及消息定义；腕部设备绑定与话题沿用[相机使用说明](../functions/README.md#左右腕部-d405-与单帧图像)。原始关节数组顺序、名称、单位、错误和所有源时间字段保持原样；分析端按名称映射关节。

## 启动参数参考

数据根目录位于 `/home/agi/aimdk-fsc/data` 或其子目录，由项目目录挂载持久化并受同步 `/data/` 排除规则保护。腕部设备序列号、命名空间及图像参数复用[腕部相机配置](../functions/README.md#左右腕部-d405-与单帧图像)，来源话题需与该配置一致。头部 RGBD、关节和 IMU 复用机器人已有发布者。

| 参数 | 默认值／用途 |
| --- | --- |
| `data_root` | 持久化根目录，默认 `/home/agi/aimdk-fsc/data`。可填绝对路径或该默认目录下的相对路径，启动时显示解析后的绝对路径。 |
| `profile`／`streams` | `upper_body`／空；非空 streams 覆盖预设 |
| `mapping_file` | 安装后的 `config/x2_sources.json` 来源目录 |
| `profiles_file` | 安装后的 `config/collection_profiles.json` |
| `start_wrist_cameras` | `true`；只启动选中的腕部设备，false 复用已运行驱动 |
| `mcap_storage_config` | 安装后的 `config/mcap_storage.yaml` |
| `queue_capacity` | `512` 条，满时丢弃新消息并按话题计数 |
| `zmq_bind_address`／`zmq_port` | `127.0.0.1`／`5555` |
| `robot_model`／`firmware` | `x2-ultra`／`unknown`，保存实际环境信息 |

## 会话控制与状态

START／STOP 成功返回 ACK，失败返回 ERROR。录制中重复 START 保持原会话；正常停止后重复 STOP 幂等。START 的 ACK 表示存储初始化完成，需查看 STATUS 确认各来源实际有数据。STOP 关闭接收门、排空队列、关闭 MCAP 并保存摘要后返回；节点继续等待下一次 START。

采集结束时，launch 终端摘要显示保存路径、采集时长（`HH:MM:SS`）和结果。时长从接收门打开计至关闭，结果采用下文的 `complete`。

STATUS 包含 `recording_enabled`、会话目录、队列条数／序列化消息字节数及峰值。`raw` 按话题包含 submitted／written／dropped、接收字节数、首末接收时间、首末源时间、实际接收频率和最近消息描述；在线状态额外提供单调接收年龄。图像描述保存分辨率、编码、步长和大小端标记。字节统计仅计序列化消息，不包含队列对象、DDS 缓冲和压缩器内存；队列容量仍按条数限制。

源时间为零、重复、回退，以及 SDK 测量时间／序号异常均计数。保留源时间，不替换为本机时间；单调时钟仅用于接收频率与年龄。MCAP 的消息记录时间使用回调入口 ROS 接收时间，原消息保存其源时间。这些时间不构成硬件同步证明，跨设备配对在离线分析中完成。

`complete` 表示正常关闭且无存储错误；`data_complete` 还要求每个选中话题至少成功写入一条消息且无队列丢弃。时间异常计数另行评估；该标记不包含字段有效性、同步精度或样本数量验收。未选来源不计为缺流。

控制客户端默认连接 `tcp://127.0.0.1:5555`，超时 5000 ms，可用 `--endpoint`／`--timeout-ms` 调整。STOP 超时后继续查询 STATUS，确认 `recording_enabled=false`、`closed=true`、`queue_pending=0`。Python 客户端需使用可导入 `zmq` 的解释器。

## 存储与读回

每次 START 按开始记录时的北京时间创建 `YYYYMMDD_HHMMSS/`，如 `20261117_143025/`。同目录重名时追加 `_1`、`_2` 等递增序号；历史目录名保留。

| 文件 | 内容 |
| --- | --- |
| `raw/*.mcap`、`raw/metadata.yaml` | 所选话题的完整 ROS 消息及 rosbag2 元数据 |
| `session.json` | schema_version=2，生效来源配置、环境、计数及收尾结果 |
| `mcap_storage.yaml` | 本次会话实际使用的容器压缩配置快照 |

MCAP 默认使用 Zstd／Fast 分块无损压缩，图像保留原始编码。 [存储配置](config/mcap_storage.yaml)

[手动起停与读回](#手动起停与读回)使用 `inspect_collection --verify-mcap`。工具遍历 MCAP、反序列化所有消息，核对话题、类型及逐话题写入数，检查图像尺寸、步长与数据长度，并报告源时间重复和回退。退出码 0 表示当前会话完整性规则通过，1 表示不完整，2 表示读取、结构或摘要不一致。仍需抽查图像内容、关节名称和实际数据意义。

不带 `--verify-mcap` 时仅用标准库检查摘要，新会话不读 MCAP，报告 `raw_mcap_verified=false`；可在本地使用。历史 schema_version=1 会话继续按原规则读取 `frames.jsonl`；历史原始 MCAP 也可在 ROS 环境使用上述读回选项。旧 `record_raw_mcap` 启动参数已移除，新录制始终保存 MCAP。
