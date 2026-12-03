# remote_control

## 常用命令

| 我要做什么 | 命令入口 | 完成标志 |
| --- | --- | --- |
| [检查 PICO 输入](#常驻输入测试) | `ros2 run remote_control xr_watch` | 有完整双手帧，位姿和按键随操作更新 |
| [定时录制 XR JSONL](#固定时长录制与发布) | `ros2 run remote_control xr_record`，完整参数见流程 | 生成 JSONL，`xr_stats` 可读回并统计 |
| [同时录制 PICO 的 MCAP 和 JSONL](#独立-pico-输入采集) | 终端 A 选 `streams:=xr_raw`，终端 B 运行 `xr_record --publish-xr-raw` | `record_trial.py verify` 通过，MCAP 与同次 JSONL 对账一致 |
| [录制完整遥操试次](#完整遥操试次录制) | `python3 scripts/record_trial.py record`，默认只读 | 同一试次目录内保存 MCAP、XR 和控制日志，可读回、标注和下载 |

独立执行双臂遥操的操作步骤见功能包。 [独立 PICO 遥操](../functions/README.md#独立-pico-遥操)

## 操作准备

在机器人 Humble 容器内操作，每个运行终端加载同一套工作区环境。首次部署或安装内容变更时按根目录流程构建。 [容器内构建与验证](../../../README.md#2-容器内构建与验证)

```bash
cd /home/agi/aimdk-fsc
source /home/agi/aimdk/install/setup.bash
source install/local_setup.bash
```

### PICO 与 XR Service

在 PICO 打开 XRoboToolkit，连接机器人当前的局域网 IP，开启 **Controller** 和 **Send**。做机器人遥操时也开启 **Head**，供按下 Grip 时标定前向。以下示例使用 `TestDevice`，实际设备标识以 SDK 回调为准。 [输入配置](SDK_INTERFACE.md#输入配置)

`xr_watch` 会自动启动或复用 XR Service。直接运行 `xr_record` 或启动机器人遥操前，先确认服务监听。

```bash
ss -ltn 'sport = :60061'
```

端口未监听时启动服务，再确认输出有 `LISTEN`。

```bash
(cd /opt/apps/roboticsservice && bash ./runService.sh)
ss -ltn 'sport = :60061'
```

## 常驻输入测试

完成 [PICO 连接](#pico-与-xr-service) 后运行。命令使用机器人上的默认输入配置和 ARM64 动态库。

```bash
ros2 run remote_control xr_watch
```

分别移动左右手柄并按 Grip、Trigger，确认 `window_frames` 持续大于 0、位姿和按键随操作更新。关闭 Send 后应看到窗口帧数归零。

按 Ctrl-C 结束并排空回调，命令返回 `130`。JSONL 默认写到 `/home/agi/aimdk-fsc/log/`，以北京时间命名。用终端打印的实际路径[读回日志](#日志读回与统计)。 [监听参数与状态字段](SDK_INTERFACE.md#监听参数与状态)

## 固定时长录制与发布

确认 [XR Service 和 PICO](#pico-与-xr-service) 就绪后，在同一终端录制 30 秒。`--output` 指定的新文件须尚未存在。

```bash
XR_LOG="/home/agi/aimdk-fsc/log/xr_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S).jsonl"
ros2 run remote_control xr_record \
  --device-id TestDevice \
  --input-config /home/agi/aimdk-fsc/src/remote_control/config/input.json \
  --sdk-library /opt/apps/roboticsservice/SDK/arm64/libPXREARobotSDK.so \
  --output "$XR_LOG" --duration 30
```

时长从 SDK 启动后计算，窗口内没有目标设备的完整双手帧时返回 `1`。省略 `--duration` 可持续录到 Ctrl-C。需要同时写入 MCAP 时按[独立 PICO 输入采集](#独立-pico-输入采集)操作。

### 日志读回与统计

录制结束后在同一终端读回。检查 `xr_watch` 的日志时，把 `XR_LOG` 设为监听终端打印的实际路径。

```bash
ros2 run remote_control xr_stats "$XR_LOG"
```

先看 `input_frame_count` 和 `exit_reasons`，再用 `recording_complete` 判断录制是否完整。`xr_stats` 返回 `0` 表示读回完成。 [日志字段与统计细节](SDK_INTERFACE.md#命令与日志)

## 独立 PICO 输入采集

用 `remote_control` 与 `data_collection` 同时保存原始回调的 MCAP 和 XR JSONL，无夹爪也可以录制。终端 A、B 均加载工作区环境。

**1. 终端 A 启动采集器。** 若已有采集器，先结束旧会话并关闭原 launch。 [采集起停](../data_collection/README.md#手动起停与读回)

```bash
ros2 launch data_collection data_collection.launch.py \
  data_root:=xr_baseline streams:=xr_raw
```

**2. 终端 B 开始采集，再录制 PICO。** 确认 [XR Service 和 PICO](#pico-与-xr-service) 就绪，发送 START。

```bash
ros2 run data_collection collection_control START
```

收到 `ACK` 后，取活动会话路径并录制 30 秒。

```bash
SESSION=$(ros2 run data_collection collection_control STATUS | python3 -c 'import json, sys; print(json.load(sys.stdin)["session_dir"])')
ros2 run remote_control xr_record --publish-xr-raw \
  --device-id TestDevice \
  --input-config /home/agi/aimdk-fsc/src/remote_control/config/input.json \
  --sdk-library /opt/apps/roboticsservice/SDK/arm64/libPXREARobotSDK.so \
  --output "$SESSION/xr.jsonl" --duration 30
```

**3. 终端 B 停止采集并读回。** 等 `xr_record` 完成退出时的回调排空并返回后，再发送 STOP。

```bash
ros2 run data_collection collection_control STOP
```

收到 `ACK` 后读回。STOP 超时时先确认会话关闭。 [会话控制与状态](../data_collection/README.md#会话控制与状态)

```bash
python3 scripts/record_trial.py verify "$SESSION"
```

在 `readback.json` 中核对完整双手帧及对账结果。默认使用会话内的 `xr.jsonl`，日志另存时给 `verify` 加 `--xr-jsonl` 并指定同次日志的实际路径。下载时填 `xr_baseline` 和本次会话编号。 [XR 对账](#xr-对账与时间配对) · [文件下载](../../../README.md#3-下载数据并保存日志)

## 完整遥操试次录制

需要 `remote_control`、`aimdk_functions` 和 `data_collection`。终端 A、B 均加载工作区环境。

### 1. 终端 A 启动采集器

```bash
ros2 launch data_collection data_collection.launch.py \
  data_root:=teleop profile:=teleop
```

终端 A 保持运行。自定义 `streams` 时须选 `xr_raw`。无夹爪且未发布夹爪指令时可省去 `hand_commands`，`hands` 按手部状态的发布情况选择。 [采集来源与预设](../data_collection/README.md#统一启动与来源选择)

### 2. 终端 B 启动试次

确认 [PICO 和 XR Service](#pico-与-xr-service) 就绪，开启 **Head、Controller 和 Send**，松开两侧 Grip。只读和执行均需要新鲜的机器人反馈和 HAL 双臂位置命令。试次脚本负责 START、遥操启动和 STOP。

**只读**。在工作区根目录运行以下命令，记录输入、反馈与 IK 结果。

```bash
python3 scripts/record_trial.py record
```

**实际执行**。先确认动作空间，结束其他上肢发布进程，并按模式控制步骤确认 `UPPERBODY_REMOTE_SPLIT`／`RUNNING`，再运行以下命令。 [URS 模式控制](../functions/README.md#urs-模式控制)

```bash
python3 scripts/record_trial.py record --execute
```

按终端提示填写试次条件。重复编号须为正整数，双侧均未安装夹爪时在夹爪提示输入 `n`。交互输入 `home` 或 `default` 会使用 `src/remote_control/config/home.json` 回位，须显式使用 `--execute`，双臂到位后才开始录制。按回车采用当前起始姿态。 [Home 回位](../functions/README.md#home位置录制与回位)

看到首次 Grip 提示后，按住对应侧 Grip 接管。启用夹爪控制时用 Trigger 操作该侧夹爪。 [Grip 与执行行为](../functions/README.md#遥操持续执行)

### 3. 终端 B 结束并确认收尾

按 Ctrl-C 后等脚本返回。脚本先等遥操日志收尾，再发 STOP。Ctrl-C 返回 `130`，实际收尾结果见 `manifest.json` 的 `capture.state`。终端 A 可继续等待下一轮。

执行试次结束后可按模式控制步骤恢复 SD，并查询 `STAND_DEFAULT`／`RUNNING`。如需在 URS 下回位，先完成回位。 [URS 模式控制](../functions/README.md#urs-模式控制)

### 4. 读回、标注与下载

在终端 B 输入刚打印的会话绝对路径，读回同次 MCAP 和 XR。

```bash
read -r -p '粘贴本次会话目录的绝对路径: ' SESSION
python3 scripts/record_trial.py verify "$SESSION"
```

确认 `readback.json` 的采集完整性、MCAP 读回和 XR 对账结果。只读试次若缺少选中的 HAL 指令流，报告会显示采集不完整。需要配对实际命令与观测时，继续[导出时间配对](#xr-对账与时间配对)。

按实际结果选择 `success`、`failure` 或 `aborted`，可用 `--stage` 补充任务阶段。未标注的试次为 `unlabeled`，现场备注可写入 `notes.md`。

```bash
python3 scripts/record_trial.py label "$SESSION" --outcome success --reason '双臂示教完成，夹爪按计划开合'
```

取北京时间命名的试次编号。在本地 VS Code 运行 **机器人：文件管理 → 下载 → 仅数据**，填入 `teleop` 和该编号，确认预览后核对本地 `data/teleop/<试次编号>/`。 [文件下载](../../../README.md#3-下载数据并保存日志)

```bash
printf '%s\n' "${SESSION##*/}"
```

### 试次可选设置

- 交互输入的实验协议、组别、重复编号、起始条件、工具与负载、补偿及夹爪状态保存到 `manifest.json`。补偿默认关闭，组别默认随补偿设置取 `compensation-off` 或 `compensation-on`。
- 非交互时用 `python3 scripts/record_trial.py record --conditions "$CONDITIONS"`，其中 `CONDITIONS` 是试次条件 JSON 路径。此时 `initial_condition` 只用于记录，双侧无夹爪时将 `claws_installed` 设为布尔值 `false`。
- 录制入口使用上面的默认设备、ARM64 动态库和输入配置，以及同目录下的 `mapping.json`。把需要覆盖的遥操选项放在 `--` 后，例如 `--device-id`。透传的 `--load-description` 或补偿选项须与已填写的条件一致。
- 试次目录还包含 `session.json`、`raw/`、`mcap_storage.yaml`、`xr.jsonl`、`control/` 和 `console.txt`。

## XR 对账与时间配对

独立 PICO 和完整示教均用 `record_trial.py verify` 生成 `readback.json`。先看 `data_complete`、`raw_mcap_verified` 和 `xr_readback`。退出码 `0` 表示核验通过，`1` 表示数据或 XR 质量不足，`2` 表示结构、读回或协议错误。 [XR 对账细节](SDK_INTERFACE.md#原始-ros-话题与对账)

对实际发过控制命令的会话，用同一 Humble 环境导出配对索引。双侧无夹爪且会话未采 `hands` 时，仅指定已采的 `arms`。

```bash
python3 scripts/align_trial.py "$SESSION" --stream arms --stream hands
```

`alignment.jsonl` 按实际发送的目标关联 XR 输入并保留控制所用反馈。其他观测各取命令 ROS 时戳之前最近的 MCAP 接收样本，输出索引、时间差和缺样状态。`--max-age-ms` 可把超龄样本记为缺样。会话摘要记录接收门开关附近的系统、ROS 和单调时钟采样。该配对基于机器人侧接收时间，跨设备时钟偏差和硬件同步另行测量。

## 接口

`remote_control` 负责 XR 接入、输入映射与日志，映射核心可离线复用。`aimdk_functions` 负责机器人 FK／IK 与执行，`data_collection` 订阅可选的原始 XR 话题并写入 MCAP。 [遥操持续执行](../functions/README.md#遥操持续执行)

- `frames.py`：不可变`Pose`、`Controller`、`XRFrame`、`TCPGoal`、`TargetFrame`；提供`to_dict/from_dict`。
- `geometry.py`：四元数顺序显式指定为`xyzw`或`wxyz`，转换后存储旋转矩阵；位置单位m。
- SDK原始回调、输入配置、录制与统计命令见[SDK接口说明](SDK_INTERFACE.md)。
- `mapping.py`：`MappingConfig.load(path)`加载配置；`Session.propose(frame, robot_tcp_poses, hand_openings)`生成双侧候选。
- `Proposal.report`保存每侧Grip事件、输入／TCP增量与参考位姿；`Session.describe()`返回已提交参考及输入消费状态，供失败前后对照。
- 双侧IK成功后预检`Session.validate_commit(proposal)`，再统一提交IK和`Session.commit(proposal)`；失败调用`reject(proposal)`。
- 执行侧接受过渡目标时使用`Session.commit(proposal, accepted_target=过渡目标)`，仅更新保持位姿与夹爪开度，Grip参考延续本帧候选。恢复与失败处理策略见[功能包说明](../functions/README.md#ik无解保持与恢复)。
- 执行侧取消尚未完成的关节推进时，在候选已提交或拒绝后调用`Session.hold(当前发布理想位姿, 开度)`更新保持值；Grip参考延续。发布侧行为见[渐进规则](../functions/README.md#发布侧关节渐进靠近)。
- 每侧Grip上升沿使用调用方传入的机器人TCP建立参考；连续映射使用原参考，Grip松开保持已提交目标。
  X2的首次HAL命令参考、同会话理想目标参考及中断恢复见[功能包说明](../functions/README.md#现场只读ik与统计)。
- 断链、已报告的跟踪失效、设备／参考空间变化或源时间回退清除参考；先观察Grip松开，再重新按下接管。

`XRFrame.seq`为适配接收序号；`source_time_ns`保留源时间，`received_monotonic_s`为本机接收时间。
`tracking_valid=None`表示未提供，按显式`unknown_tracking`策略处理。
`reference_space_id=None`表示未提供参考空间标识；设备接入时核对重定位事件来源。

## 映射配置

首轮只读联调使用[config/mapping.json](config/mapping.json)，随现有同步任务推送，
机器人源码路径为`/home/agi/aimdk-fsc/src/remote_control/config/mapping.json`，用`--mapping-config`指定。
配置采用[XRoboToolkit示例的坐标转换矩阵](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python/blob/main/xrobotoolkit_teleop/utils/geometry.py)、
1.0位移倍率、相对姿态、0.9 Grip阈值、Trigger控制夹爪和允许未知跟踪状态。
现场夹爪配置为`gripper_mode=trigger`、`trigger_openings=[1.0, 0.0]`：按住Grip后，
普通位姿帧将Trigger从0到1线性映射为夹爪开度从1到0；松开Grip保持最后已接受开度。
Grip边沿帧保持开度，随后首个普通帧开始应用Trigger目标。
现场配置使用`reference_mode=grip_head_yaw`：每侧Grip按下时，从同帧头显姿态提取水平朝向，
将该朝向固定为本侧本次Grip的前方；手柄相对平移与旋转均按此方向映射到机器人。
头部俯仰、横滚和平移不参与方向标定；保持Grip期间转头不改变目标，松开保持目标，重按重新标定。
左右侧独立保存朝向；参考与映射候选联合提交，拒绝候选时保留上一已接受参考。
设固定轴转换为`B`、Grip时转换后的头显水平旋转为`Rz`，本次有效映射为`A=Rz.T @ B`；
平移为`scale * A @ (p-p0)`，相对旋转为`A @ (R @ R0.T) @ A.T`，再作用于机器人Grip参考。
须在XRoboToolkit同时开启Head和Controller tracking；该模式收到缺少Head的完整帧时明确报错。
初次标定时头显前向的水平投影须非零；实际轴向及旋转方向待现场核对。
`reference_mode=world`保留固定空间方向，缺省字段时使用此模式，供历史日志和既有配置回放。
`setup.py`同时将该文件安装到`share/remote_control/config/`。
其他配置可复制`config/mapping.example.json`填写；模板中的未填写null占位值不能直接用于接入。

| 字段 | 定义 |
| --- | --- |
| `basis` | 输入坐标至机器人基坐标的3×3正交矩阵，允许反射 |
| `reference_mode` | `grip_head_yaw`在每侧Grip建立参考时固定头显水平朝向；`world`使用固定`basis`，缺省为`world` |
| `translation_scale` | 大于0的位移比例 |
| `rotation_mode` | `relative`映射姿态增量；`fixed`保持接管时TCP姿态 |
| `grip_threshold` | `(0,1]`，Grip大于等于该值时按下 |
| `gripper_mode` | `hold`保留开度；`trigger`按扳机线性映射 |
| `trigger_openings` | trigger模式为扳机0、1对应的两项开度；hold模式为null |
| `unknown_tracking` | `reject`拒绝未知有效性；`allow`允许记录和只读映射未知有效性输入 |
| `base_frame` | 输出TCP目标父坐标系；X2适配使用`torso_link` |

SDK解码的四元数顺序与输入单位在输入配置中填写；本配置的`translation_scale`只表示操作者位移倍率。
映射公式为`p_target = p_robot_ref + scale · B · (p_xr - p_xr_ref)`；
姿态增量为`R_target = B · R_xr · R_xr_refᵀ · Bᵀ · R_robot_ref`。

`Session.observe_input(frame)`可由独立接收会话逐帧校验连接、时间、跟踪及参考空间。
`Session.propose(..., hold_motion=True)`只更新Grip参考或保持状态，位姿与夹爪保持已接受值。
现场20Hz选帧及边沿调度由[功能包](../functions/README.md#现场只读ik与统计)定义。

## 验证

按根目录流程在机器人容器构建后运行：

```bash
python3 -m unittest discover -s src/remote_control/test
```

覆盖坐标反射、Grip重接管、拒绝回滚、跟踪／连接失效、源时间回退、夹爪保持及帧读回。
输入字段和轴向见 [XR SDK 接入接口](SDK_INTERFACE.md#输入配置)和[映射配置](#映射配置)。实测帧率见[开发总计划](../../../docs/dev_plan.md#数据采集与示教闭环)，输入和容器周期复验见[测试待办](../../../docs/to-do-list.md#当前版本测试待办)。
