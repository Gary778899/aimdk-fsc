# X2 Ultra 实机部署与数据分析

适用基线为原厂 `lx2501_3_t2d5`。CPGTeleCon 每 10 ms 计算双腿 12 轴和腰 pitch/roll 的位置目标。PC2 入口支持只读推理和显式使能的工装 HAL 控制，腰 yaw 与配置接管的其他关节保持接管姿态。 [实机工装控制](#实机工装控制)

| 目录 | 用途 |
| --- | --- |
| `deploy_real/cpgtelecon/` | PC2 站立推理、工装控制、策略和配置。 |
| `deploy_real/x2_mob_net/` | PC2 采集、短录读回和实时 MOB，本机复用同一套 MCAP 与 MOB 代码。 [录制、读回与复算](deploy_real/x2_mob_net/README.md#实机录制与复算) |
| `analysis/` | 本机分析已下载的推理日志和 MCAP。 [实采分析命令](#实机只读推理及分析) |

## 实机只读推理资产

工作区推送将 `deploy/deploy_real/` 映射到 PC2 的 `/home/agi/aimdk-fsc/deploy/deploy_real/`。`cpgtelecon/rl/` 和 `cpgtelecon/rl_models/` 分别存放原厂 YAML 和 ONNX，两者保持策略配置要求的相对路径。YAML 与 ONNX 在本地管理，可按 `cpgtelecon/manifest.yaml` 从原厂交付包补齐。每个部署目录各有一份 `SHA256SUMS`，在对应目录执行 `sha256sum --strict -c SHA256SUMS` 核对。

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
# 本机，从仓库根目录运行。TRIAL 是下载后的本地试次目录。
python3 deploy/analysis/analyze_stand.py "$TRIAL/inference.jsonl" \
  --urdf overlay/src/functions/aimdk_functions/upper_body_kinematics/assets/x2_ultra_v1_3_0.urdf \
  --output "$TRIAL/stand_report.json"
python3 deploy/analysis/compare_hal_effort.py "$TRIAL/raw" \
  --output "$TRIAL/effort_report.json"
```

`analyze_stand.py` 可加 `--bag "$TRIAL/raw"` 对照原厂腿腰命令，默认只匹配相同源时间，`--bag-window-ns` 可指定配对容差。读 MCAP 时加载与录制消息兼容的 ROS 2 和 AimDK 环境。`compare_hal_effort.py` 默认做同源时间逐帧对账，`--offset-ns` 写入已核对的状态源时间减命令源时间，`--window-ns` 设置匹配容差。报告保留原始 `effort` 含义待确认的状态。

## 实机工装控制

`cpgtelecon/control_stand.py` 随工作区推送到 PC2，使用上文的 Humble、AimDK 和 Python 环境。默认只读演练。加入 `--execute` 后，脚本先查询系统模式。当前模式不是 `Develop_MC` 时，在终端输入 `y` 确认工装已承重并授权切换，脚本调用 `ros2 run py_examples migrate_system_state Develop_MC`。拒绝或切换失败时退出。脚本确认 `Develop_MC / IN_READY`、命令订阅端匹配、各组发布端独占及策略首拍有效后，才开始发布。

试次 YAML 的 `groups` 以关节组和关节名逐级索引。必须包含完整的 `leg` 和 `waist`，可配置完整的 `arm`、`head`。配置组必须与工装流程中实际交给脚本的组一致。每轴填写实测或已确认的正 `stop_damping`（N·m·s/rad）。非策略轴另填 `hold_stiffness`（N·m/rad）及 `hold_damping`（N·m·s/rad），可用 `hold_position_rad` 指定过渡后的保持角，省略时保持接管实测角。14 个策略轴的正常增益来自策略 YAML。随包 `hal_control.yaml` 覆盖腿、腰、臂和头，臂与头的保持角和增益来自原厂站立命令。 [HAL 控制配置](deploy_real/cpgtelecon/hal_control.yaml) · [真机控制入口](deploy_real/cpgtelecon/control_stand.py)

首拍使用接管时的实测角。策略轴向最新策略目标插值，指定保持角的关节向配置角插值，两者共用三次 S 曲线。`--blend-seconds` 指定名义过渡时长，默认 1 秒。每接受一个新目标，插值按接受间隔推进，单次最多推进 10 ms。过渡中缺少新目标时沿用上次插值后的指令，暂停推进进度。

```bash
TRIAL="stand_inference/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
/usr/bin/python3 cpgtelecon/control_stand.py --output "$TRIAL/control.jsonl" --seconds 5
```

控制日志的相对路径以 `/home/agi/aimdk-fsc/data/` 为根，也可填写绝对路径。默认使用脚本旁的 `hal_control.yaml`，接收年龄上限 15 ms、源时间跨度上限 15 ms、IMU 复用上限 100 ms、插值名义时长 1 秒。可分别通过 `--control-config`、`--max-receive-age-ms`、`--max-source-skew-ms`、`--imu-hold-ms` 和 `--blend-seconds` 覆盖。

工装承重、独立保护和交还流程就绪后，在采集终端启动以下来源。 [采集起停与读回](../overlay/src/data_collection/README.md#手动起停与读回)

```bash
source /home/agi/aimdk-fsc/install/local_setup.bash
ros2 launch data_collection data_collection.launch.py data_root:=stand_inference \
  streams:=head_joints,arms,waist,legs,head_commands,arm_commands,waist_commands,leg_commands,imu_pelvis
```

在控制终端加载同一 overlay，并从部署目录开始录制和接管。

```bash
source /home/agi/aimdk-fsc/install/local_setup.bash
cd /home/agi/aimdk-fsc/deploy/deploy_real
ros2 run data_collection collection_control START &&
  /usr/bin/python3 cpgtelecon/control_stand.py --execute --collection-root stand_inference
```

`--collection-root` 使用默认采集端点的 STATUS，要求正在录制的会话是指定采集根目录的直接子目录，且已创建 `raw/`。脚本打印实际日志路径，在同次会话中创建 `control.jsonl`。省略 `--seconds` 时持续执行策略。实机接管后，`Ctrl+C`、`SIGTERM` 或试次到期会停止更新策略目标并持续发布阻尼。完成控制权交还后，按采集说明执行 STOP 和读回。

可另加 `--collection-session` 指定在 `Ctrl+C` 后自动停止的会话，填 STATUS 返回的路径或数据根目录下的相对路径。脚本锁存并发布阻尼后，在后台查询默认采集端点，确认正在录制且路径与指定会话一致时发送 STOP。终端与控制 JSONL 记录停止、跳过或失败。

腿、腰、臂的发布目标频率为 500 Hz，头部为 100 Hz。策略输入暂未推进或时序条件未满足时跳过本拍，发布端沿用上一帧目标。距上次接受有效目标达到 100 ms 或出现明确反馈故障时锁存阻尼，首拍覆盖仍持有的全部关节组。按工装流程确认控制权已交还后，在另一终端执行阻尼提示中的 `kill -USR1 <PID>`。

反馈执行器在独立线程持续处理回调，HAL 发布线程读取最新快照。静止站立试次默认允许短时复用，设置 `--imu-hold-ms 0` 可关闭。仅骨盆 IMU 停帧或过龄、腿腰臂三路仍推进且满足新鲜度与对齐条件时，策略沿用最近一次源时间推进的有效 IMU 姿态和角速度继续组帧。重复回调或新策略结果均不刷新 IMU 样本年龄。IMU 有效推进帧恢复后按正常四路校验组帧。IMU 样本年龄达到复用上限时锁存 `imu_hold_timeout`，策略输出的 100 ms 超时继续独立检查。

只读对照使用相同采集配置和不同会话，先以 `--imu-hold-ms 0` 运行，再使用默认值。通过接受记录中的 `imu_held`、`imu_age_ms` 和原始 `source_stamp_ns` 核对哪些新目标用了旧 IMU，再对照 MCAP 与每拍 `imu_latest_age_ms`。

验收时同期录制接管组的 HAL 命令、关节反馈与骨盆 IMU。用 `hal_tick` 的 `last_accepted_ns`、逐组 `published` 时刻和 `sequence` 对照 MCAP。每次接受目标时记录策略位置 `target_rad`、插值后的 `hal_target_rad` 及非策略轴指令 `hal_hold_target_rad`。保持拍通过相同的 `last_accepted_ns` 对应上次指令。核对首拍 HAL 目标与起始角一致、保持拍的 `blend_progress` 恒定，进度达到 1 后各轴指令符合策略目标或配置的保持角。再触发人工中断和单次推理暂停，验收小于 100 ms 的保持后恢复及达到 100 ms 后持续阻尼。核对实际发布间隔及关节响应。100 ms 为首次工装试验参数，闭环站立可容忍的空档时长待实测。

```bash
# 分开试次。PID 从启动日志获取。
kill -INT "$CONTROL_PID"
kill -STOP "$POLICY_PID" && sleep 0.04 && kill -CONT "$POLICY_PID"
kill -STOP "$POLICY_PID" && sleep 0.371 && kill -CONT "$POLICY_PID"
```

上述暂停时间用于注入空档。实际保持时长由两次新目标的接受时刻决定，含反馈对齐、推理恢复与发布调度。
