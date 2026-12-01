# X2 Ultra 站立与双臂力矩部署包

适用基线为原厂 `lx2501_3_t2d5`。CPGTeleCon 每 10 ms 计算双腿 12 轴和腰 pitch/roll 的位置目标。PC2 入口支持只读推理和显式使能的工装 HAL 控制，腰 yaw 与配置接管的其他关节保持接管姿态。 [实机工装控制](#实机工装控制)

隔离仿真节点另有每 2 ms 更新的双臂 Pinocchio 重力前馈和软件 PD 力矩控制。 [浮动基座站立与双臂力矩实验](experiments/mc_stand/x2-hal-stand-arm-torque.md)

右臂 MOB-Net 的采集、MCAP 回放和算法自检通过工作区推送同步到 PC2。 [板端自检、录制与离线复算](deploy_real/x2_mob_net/README.md#建议的实机测试顺序)

## 实机只读推理资产

工作区推送将 `deploy/deploy_real/` 映射到 PC2 的 `/home/agi/aimdk-fsc/deploy/deploy_real/`。阶段五目前打包了 `cpgtelecon/rl/` 中的原厂 YAML、`cpgtelecon/rl_models/` 中的原始 ONNX、按关节名保存的 `arm_reference.yaml` 和来源清单 `manifest.yaml`。YAML 与 ONNX 延续原厂资产的本地管理方式。其他工作区可按来源清单复制同版本文件，并用 `SHA256SUMS` 核对。

```bash
cd /home/agi/aimdk-fsc
bash scripts/setup_cpgtelecon_runtime.sh
```

脚本使用 ARM64 Humble 容器的 `/usr/bin/python3`，将 CPU ONNX Runtime、NumPy、PyYAML 及依赖安装到工作区的 `build/cpgtelecon-python/`。核验会检查依赖加载位置、部署清单和 ROS 消息序列化，并用原厂 ONNX 计算两拍，确认 14 轴输出有限。`download` 将 wheel 缓存到 `build/cpgtelecon-wheelhouse/`，`install` 从缓存离线安装并核验，`check` 复检已有环境。 [板端脚本](../scripts/setup_cpgtelecon_runtime.sh) · [阶段五验收条件](../docs/dev_mob-net.md)

运行板端脚本前，在当前 Bash 加载 Humble、AimDK 和工作区 Python 依赖，再进入部署目录。 [新终端配置](../docs/dev_plan.md#pc2-容器-python-环境)

```bash
source /home/agi/aimdk-fsc/scripts/aimdk_python_env.sh
cd /home/agi/aimdk-fsc/deploy/deploy_real
```

### 隔离 DDS 合成输入验收

两个终端都按上文加载环境。选取与实机 DDS 域不同、专用于测试的非零域。以下以 `89` 为例。先在终端 A 启动只读推理，再在终端 B 启动合成反馈。

```bash
# 终端 A
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89 /usr/bin/python3 cpgtelecon/infer_stand.py \
  --seconds 30 --output /tmp/stand-synthetic.jsonl

# 终端 B
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89 /usr/bin/python3 cpgtelecon/publish_test_feedback.py --seconds 5
```

推理日志使用新文件名。检查四路源时间持续推进、首个有效推理标记 `warmup=true`、后续有效推理包含 14 个有限目标角。发现和收尾阶段的空拍也写入日志。

### 实机只读推理及分析

在加载板端实际 DDS 配置的终端中运行，原厂 MC 保持控制。记录保存在工作区 `data/stand_inference/`，和原始 MCAP 一起下载便于按源时间对账。

```bash
# PC2，当前目录为 deploy/deploy_real/
TRIAL="/home/agi/aimdk-fsc/data/stand_inference/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
/usr/bin/python3 cpgtelecon/infer_stand.py --seconds 20 --output "$TRIAL/inference.jsonl"
```

需要同期原厂命令时，在第二个板端终端设置同一个 `TRIAL`，先启动被动录制，再运行推理。推理结束后停止录包并保留原始 MCAP。

```bash
ros2 bag record --storage mcap -o "$TRIAL/raw" \
  /aima/hal/joint/arm/state /aima/hal/joint/arm/command \
  /aima/hal/joint/leg/command /aima/hal/joint/waist/command
```

```bash
# 工作站，从仓库根目录运行。TRIAL 是下载后的本地试次目录。
python3 deploy/experiments/mc_stand/analyze_stand.py "$TRIAL/inference.jsonl" \
  --urdf underlay/extra/X2_URDF-v1.3.0/x2_ultra.urdf --output "$TRIAL/stand_report.json"
python3 deploy/experiments/x2_mob_net/compare_hal_effort.py "$TRIAL/raw" \
  --output "$TRIAL/effort_report.json"
```

`analyze_stand.py` 可加 `--bag "$TRIAL/raw"` 对照原厂腿腰命令，默认只匹配相同源时间，`--bag-window-ns` 可指定配对容差。读 MCAP 时加载与录制消息兼容的 ROS 2 和 AimDK 环境。`compare_hal_effort.py` 默认做同源时间逐帧对账，`--offset-ns` 写入已核对的状态源时间减命令源时间，`--window-ns` 设置匹配容差。报告保留原始 `effort` 含义待确认的状态。

## 实机工装控制

`cpgtelecon/control_stand.py` 随工作区推送到 PC2，使用上文的 Humble、AimDK 和 Python 环境。默认只读演练。加入 `--execute` 后，脚本先查询系统模式。当前模式不是 `Develop_MC` 时，在终端输入 `y` 确认工装已承重并授权切换，脚本调用 `ros2 run py_examples migrate_system_state Develop_MC`。拒绝或切换失败时退出。脚本确认 `Develop_MC / IN_READY`、命令订阅端匹配、各组发布端独占及策略首拍有效后，才开始发布。

试次 YAML 的 `groups` 以关节组和关节名逐级索引。必须包含完整的 `leg` 和 `waist`，可配置完整的 `arm`、`head`。配置组必须与工装流程中实际交给脚本的组一致。每轴填写实测或已确认的正 `stop_damping`（N·m·s/rad）。非策略轴另填 `hold_stiffness`（N·m/rad）及 `hold_damping`（N·m·s/rad），可用 `hold_position_rad` 指定过渡后的保持角，省略时保持接管实测角。14 个策略轴的正常增益来自策略 YAML。随包 `hal_control.yaml` 覆盖腿、腰、臂和头，臂与头的保持角和增益来自原厂站立命令。 [HAL 控制配置](deploy_real/cpgtelecon/hal_control.yaml) · [真机控制入口](deploy_real/cpgtelecon/control_stand.py)

首拍使用接管时的实测角。策略轴向最新策略目标插值，指定保持角的关节向配置角插值，两者共用三次 S 曲线。`--blend-seconds` 指定名义过渡时长，默认 1 秒。每接受一个新目标，插值按接受间隔推进，单次最多推进 10 ms。过渡中缺少新目标时沿用上次插值后的指令，暂停推进进度。

```bash
TRIAL="/home/agi/aimdk-fsc/data/stand_inference/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
/usr/bin/python3 cpgtelecon/control_stand.py \
  --output "$TRIAL/control.jsonl" --control-config "$CONTROL_YAML" \
  --max-receive-age-ms "$RECEIVE_AGE_MS" --max-source-skew-ms "$SOURCE_SKEW_MS" \
  --seconds "$RUN_SECONDS" --blend-seconds 1.0
```

工装承重、独立保护和交还流程就绪后，用新试次目录并加 `--execute` 运行。省略 `--seconds` 时持续执行策略。实机接管后，`Ctrl+C`、`SIGTERM` 或试次到期会停止更新策略目标并持续发布阻尼。

需要在 `Ctrl+C` 时自动结束同期录制时，先用 `data_collection` 开始录制，再在控制终端获取实际会话目录。 [采集起停与读回](../overlay/src/data_collection/README.md#手动起停与读回)

```bash
source /home/agi/aimdk-fsc/install/local_setup.bash
SESSION=$(ros2 run data_collection collection_control STATUS | /usr/bin/python3 -c 'import json, sys; print(json.load(sys.stdin)["session_dir"])')
```

在实机控制命令中加入 `--execute --collection-session "$SESSION"`。接管后按 `Ctrl+C`，脚本锁存并发布阻尼，再在后台查询默认采集端点。`recording_enabled` 为 `true` 且 `session_dir` 与绑定路径一致时，脚本发送一次 `STOP`。终端与控制 JSONL 记录停止、跳过或失败。省略 `--collection-session` 时跳过采集查询和停止。

腿、腰、臂的发布目标频率为 500 Hz，头部为 100 Hz。策略输入暂未推进或时序条件未满足时跳过本拍，发布端沿用上一帧目标。距上次接受有效目标达到 100 ms 或出现明确反馈故障时锁存阻尼，首拍覆盖仍持有的全部关节组。按工装流程确认控制权已交还后，在另一终端执行阻尼提示中的 `kill -USR1 <PID>`。

反馈执行器在独立线程持续处理回调，HAL 发布线程读取最新快照。静止站立试次可加 `--imu-hold-ms 100` 验证短时复用，默认 `0` 关闭。仅骨盆 IMU 停帧或过龄、腿腰臂三路仍推进且满足新鲜度与对齐条件时，策略沿用最近一次源时间推进的有效 IMU 姿态和角速度继续组帧。重复回调或新策略结果均不刷新 IMU 样本年龄。IMU 有效推进帧恢复后按正常四路校验组帧。IMU 样本年龄达到复用上限时锁存 `imu_hold_timeout`，策略输出的 100 ms 超时继续独立检查。

只读对照使用相同采集配置和不同会话，先以默认值运行，再加 `--imu-hold-ms 100`。通过接受记录中的 `imu_held`、`imu_age_ms` 和原始 `source_stamp_ns` 核对哪些新目标用了旧 IMU，再对照 MCAP 与每拍 `imu_latest_age_ms`。

验收时同期录制接管组的 HAL 命令、关节反馈与骨盆 IMU。用 `hal_tick` 的 `last_accepted_ns`、逐组 `published` 时刻和 `sequence` 对照 MCAP。每次接受目标时记录策略位置 `target_rad`、插值后的 `hal_target_rad` 及非策略轴指令 `hal_hold_target_rad`。保持拍通过相同的 `last_accepted_ns` 对应上次指令。核对首拍 HAL 目标与起始角一致、保持拍的 `blend_progress` 恒定，进度达到 1 后各轴指令符合策略目标或配置的保持角。再触发人工中断和单次推理暂停，验收小于 100 ms 的保持后恢复及达到 100 ms 后持续阻尼。核对实际发布间隔及关节响应。100 ms 为首次工装试验参数，闭环站立可容忍的空档时长待实测。

```bash
# 分开试次。PID 从启动日志获取。
kill -INT "$CONTROL_PID"
kill -STOP "$POLICY_PID" && sleep 0.04 && kill -CONT "$POLICY_PID"
kill -STOP "$POLICY_PID" && sleep 0.371 && kill -CONT "$POLICY_PID"
```

上述暂停时间用于注入空档。实际保持时长由两次新目标的接受时刻决定，含反馈对齐、推理恢复与发布调度。

## 完整控制器目录结构

```text
deploy/
├── README.md
├── SHA256SUMS
├── deploy_real/cpgtelecon/cpgtelecon.py  # 共用策略实现
├── experiments/mc_stand/
│   ├── x2_hal_stand/              # ament_python 包，入口实现在 stand_node.py
│   ├── cpgtelecon.py              # 兼容完整控制器的原导入路径
│   ├── arm_torque.py              # 双臂保持力矩和 Pinocchio 重力补偿
│   └── random_arm_motion.py       # 当前节点导入的仿真随机动作模块
├── mc/bin/mc_param/src/
│   ├── robot/lx2501_3_t2d5/
│   │   ├── classic/
│   │   │   ├── animation_player.yaml
│   │   │   ├── idle.yaml
│   │   │   └── only_head.yaml
│   │   ├── rl/cpgtelecon_config.yaml
│   │   └── rl_models/cpgtelecon_v3_fix.onnx
│   └── urdf/x2_31dof_hand.urdf
└── sim_mujoco/configuration/robot/lx2501_3_t2d5/model_info/
    ├── default.yaml
    └── x2.xml
```

完整控制器以保持上述布局的目录作为 `--workspace`。三个 `classic` 文件分别提供双臂保持、准备姿态和头部保持参数。ONNX 是单文件，输入为 `1×850`，输出为 `1×14`。`default.yaml` 和 `x2.xml` 给当前节点提供 HAL 分组、位置范围和仿真电机限幅。`x2_31dof_hand.urdf` 用于建立浮动基座重力模型。后续验证完整控制器时，将所需文件按该相对布局准备到 `deploy_real/` 下的独立目录。

原厂模型和配置沿用工作区的本地管理方式，通过文件复制传输。复制后在包根目录执行 `sha256sum -c SHA256SUMS`，校验清单覆盖全部控制源码和资产。

## 建议部署顺序

### 1. 在 PC2 准备运行环境并构建

在 X2 Ultra 开发计算单元 PC2 的开发环境中操作，使用和目标固件匹配的 AimDK 与 ROS 2 Humble。仓库交付版为 `aimdk v1.1.0-gfaf4c94`，上板时以目标固件提供的消息 ABI 为准。依赖包括 `colcon`、`rclpy`、`aimdk_msgs`、`sensor_msgs`、PyYAML、NumPy、CPU ONNX Runtime 和 Pinocchio。 [AgiBot 机载计算单元](https://x2-aimdk.agibot.com/en/latest/about_agibot_X2/onboard_computer.html)

仿真验证环境的版本为 NumPy `2.2.6`、`onnxruntime 1.22.1`、`pin 3.8.0`、`cmeel-urdfdom 4.0.1`、`cmeel-tinyxml2 10.0.0`。按板端架构和 Python ABI 选择兼容的安装包，将 Python 动力学依赖装入独立环境，并用 ROS 节点对应的 Python 验证导入。 [仓库依赖配置](../docker/Dockerfile#L51)

在复制后的包根目录执行。将 SDK 路径替换为板端现有安装路径。

```bash
sha256sum -c SHA256SUMS
source /opt/ros/humble/setup.bash
source /path/to/aimdk/install/local_setup.bash
colcon build --base-paths experiments/mc_stand/x2_hal_stand
source install/local_setup.bash
```

### 2. 离线加载模型，再只读核对 HAL

原厂 MC 保持控制权。先在同一终端执行以下离线冒烟检查。它用合成状态计算两拍命令，全程在进程内完成。

```bash
python3 - <<'PY'
from argparse import Namespace
from pathlib import Path

import numpy as np
from x2_hal_stand.stand_node import Snapshot, StandController

args = Namespace(
    workspace=Path.cwd(), gravity=True, prepare=0.5, torque=0.0,
    start=3.0, duration=2.0, ramp=0.5, random_seed=None,
)
controller = StandController(args)
names = [name for group in controller.names.values() for name in group]
position = dict.fromkeys(names, 0.0)
velocity = dict.fromkeys(names, 0.0)
snapshot = Snapshot(position, velocity, [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0.0)
controller.step(snapshot, 0.0)
commands, diagnostics = controller.step(snapshot, args.prepare + 0.2)
assert diagnostics[1] and len(commands) == 31
assert np.isfinite(list(commands.values())).all()
print("ONNX、Pinocchio 和 31 轴命令计算通过")
PY
```

随后使用板端实际 ROS 域和 DDS 配置。用 `ros2 topic info --verbose` 查看腿、腰、头、双臂的 `/aima/hal/joint/<组>/{state,command}` 及 `/aima/hal/imu/torso/state`，录制一段原厂站立。核对端点、QoS、关节名称和顺序、头部有效轴、IMU 坐标、源时间戳及各组反馈延迟。历史真机记录的读回结果可作对照。 [关节接口](https://x2-aimdk.agibot.com/en/latest/Interface/control_mod/joint_control.html) · [IMU 接口](https://x2-aimdk.agibot.com/en/latest/Interface/hal/sensor.html) · [历史录制读回](experiments/x2_mob_net/README.md#本次打包验证)

### 3. 核对真机入口和交接逻辑

按目标机型核对关节限位、首拍目标和实际负载。先以只读方式测量调度间隔与尾延迟，再按实机工装流程确认接管和交还操作。 [实机工装控制](#实机工装控制)

#### 隔离仿真的异常阻尼

`x2_hal_stand stand` 启动前读取 `--damping-config` 和 `--policy-timeout-ms`。YAML 顶层键为 `damping_nm_s_per_rad`，其值为 HAL 四组共 31 轴的关节名与正阻尼系数映射，单位 N·m·s/rad。超时以本机单调时钟计算，从开始请求首个策略目标或最近一次采用有效目标计时，须大于策略周期。将本次 YAML 和超时值与 CSV、MCAP 一起归档。

```bash
# 加载仿真 ROS / AimDK 及已构建的 x2_hal_stand 环境后运行。
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89 ros2 run x2_hal_stand stand \
  --workspace "$SIM_WORKSPACE" --output "$TRIAL/commands.csv" \
  --damping-config "$DAMPING_YAML" --policy-timeout-ms "$POLICY_TIMEOUT_MS"
```

ONNX 工作线程每次最多处理一项推理，HAL 发布线程轮询结果。接管后收到 `SIGINT`、`SIGTERM`，或遇到反馈、控制计算异常和策略输出超时，发布线程锁存阻尼。切换首拍覆盖仍由本节点独占发布的各组。后续按腿、腰、臂 500 Hz 和头部 100 Hz 继续发送。关节命令的位置、速度、刚度和前馈力矩均为零，阻尼使用各轴配置值。锁存后停止请求和采用策略目标。确认仿真已结束后，执行日志中的 `kill -USR1 <PID>` 结束阻尼发布。正常完成 `--seconds` 的试次按原流程退出。 [控制节点](experiments/mc_stand/x2_hal_stand/x2_hal_stand/stand_node.py)

在仿真域录制腿、腰、头、臂各组的 `/aima/hal/joint/<组>/{command,state}`。人工中断试次在策略稳定运行后对启动日志中的 PID 执行 `kill -INT <PID>`。输出中断试次在独立仿真启动脚本中给 `StandController.infer` 的一次稳态调用加延时，延时超过配置超时并在调用返回时记日志。两次试验均用 CSV 的 `sequence`、`published_groups` 和 `damping_reason` 对照 MCAP 的 `header.sequence`。核对各组最后一帧运行命令、首帧阻尼的时延和字段、后续发布间隔，以及推理返回后的阻尼序列。关节速度从状态消息读回，双臂使用 `torque` 模式时需对照仿真侧的 `qfrc_actuator` 确认阻尼字段的实际效果。

### 4. 在工装上验证力矩与控制权

在工装和独立急停就绪后，按目标固件的官方流程由原厂 MC 交出控制权。固件支持 `Develop_MC` 时，通过 `GetSystemState` 确认当前模式为 `Develop_MC`、状态为 `IN_READY`，再确认各命令组的唯一控制源。先做单轴小幅双向试验，验证 `stiffness=damping=0` 时 `effort` 的方向、单位、限幅和底层补偿语义。对照请求力矩、关节响应与可用的驱动器反馈，再扩至双臂保持，并演练失联和控制权交还。 [AimDK 运控开发模式](https://x2-aimdk.agibot.com/en/latest/Interface/system_state/index.html)

首次接管试验由工装承接机体重量，先按目标固件与工装实测确定各轴纯阻尼值及交还步骤。分别触发人工中断和单次推理超时，按隔离仿真的对账方法检查切换时延及恢复后是否保持阻尼，并对照关节速度与实物响应。发布进程崩溃或 HAL 链路中断由独立保护承担。SDK 的 HAL 接口在停发后没有自动失效保护。 [SDK 关节命令语义](../underlay/docs/cn/_build/html/zh-cn/dev/Interface/control_mod/joint_control.html#id5)

### 5. 验收零速站立，再加入上肢扰动

在防跌保护下验证 CPGTeleCon 零速站立和双臂保持，再逐步加入右肘扰动与实际末端负载。`--torque 0` 仅关闭右肘附加脉冲，双臂仍执行软件 PD 和已启用的重力补偿。每次记录骨盆倾角、腿腰跟踪、双臂请求和反馈力矩、饱和与周期。试验结束后按板端流程交还原厂 MC，确认恢复正常控制。
