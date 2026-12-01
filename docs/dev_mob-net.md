# X2 Ultra 站立控制与右臂 MOB-Net 实机部署计划

2026-12-01。目标机器为 X2 Ultra，参考模型为 URDF v1.3.0。工作站为 AMD64，PC2 为 ARM64，板端使用 ROS 2 Humble 开发容器和目标固件配套的 AimDK。阶段五已完成 CPGTeleCon 实机站立验收。阶段六在已验收工况下建立右臂七轴外力矩基线并采集训练数据。阶段七在工作站训练 GRU，再部署到 PC2 评价补偿效果。 [项目开发总计划](dev_plan.md)

## 交付包评估

| 入口 | 当前可验证的内容 | 实机部署缺口 |
| --- | --- | --- |
| `infer_stand.py`、`publish_test_feedback.py` | PC2 隔离 DDS 合成测试和实机只读推理已验证，输出 14 轴策略目标 | 实机基线见阶段五。 [板端操作](../deploy/README.md#实机只读推理资产) |
| `control_stand.py` | 已完成实机接管、零速站立、上半身手推扰动和阻尼交还 | 实测 HAL 发布频率低于设计节拍。 [实机工装控制](../deploy/README.md#实机工装控制) |
| `analyze_stand.py`、`compare_hal_effort.py` | 已完成首个实机试次的逐轴限位、原厂命令对照和 `effort` 对账 | `effort` 的物理来源与传动侧待核实。 [分析命令](../deploy/README.md#实机只读推理及分析) |
| `x2_hal_stand` | `stand` 是完整 31 轴控制器的隔离仿真入口，可运行双臂软件 PD 和 Pinocchio 重力前馈 | 含重力前馈的完整控制器需独立实测。 [仿真控制节点](../deploy/experiments/mc_stand/x2_hal_stand/x2_hal_stand/stand_node.py) |
| `record.py`、`inspect_bag.py`、`hal_replay.py`、`stand_mob.py` | 可被动录制 HAL 和 IMU，按手臂反馈的源时间和关节名对齐。已用实机归档离线生成右臂七轴 MOB，并支持固定工具惯量配置 | PC2 自检、录制读回和带实物装配记录的正式基线待验收。 [录制与复算说明](../deploy/deploy_real/x2_mob_net/README.md) |
| `selfcheck.py`、`observer.py`、`live_mob.py` | 随包 64 帧仿真样例可核对动力学、MOB 与两份仿真权重。PC2 七轴实时显示和施力响应已通过实机定性验证 | 同次在线 CSV 与 MCAP 回放的逐帧对账待验收。GRU 实机数据训练与在线补偿待开展。 [实时显示](../deploy/deploy_real/x2_mob_net/README.md#pc2-实时显示原始-mob) · [数值自检](../deploy/deploy_real/x2_mob_net/selfcheck.py) |

本地已核对阶段五源码、SDK 接口及 SHA-256 清单。历史挥手包已读回 233,206 条消息，试次记录的 SDK 为 `v0.0.0-g14fe2e8`，本地 underlay 为 `v1.1.0-gfaf4c94`。外力矩估计精度待验证。 [打包验证记录](../deploy/deploy_real/x2_mob_net/README.md#本次打包验证) · [历史试次](../data/wave_baseline/20261120_142431/session.json) · [本地 SDK 版本](../underlay/version)

## 阶段五　实机站立控制（已完成验收）

2026-12-01 在工装条件下完成从只读推理、显式接管、零速站立与上半身手推扰动，到阻尼和人工交还的验收。基线采用 `lx2501_3_t2d5` 的 CPGTeleCon 策略，腿和腰 pitch/roll 共 14 轴使用策略目标，腰 yaw、双臂和头部按试次配置保持。 [策略与资产清单](../deploy/deploy_real/cpgtelecon/manifest.yaml) · [工装流程与配置](../deploy/README.md#实机工装控制)

PC2 Humble 开发容器实测为 `aarch64`（ARM64），`/usr/bin/python3` 为 CPython `3.10.12`。已从本地 wheel 离线安装 ONNX Runtime `1.22.1`（`cp310`、`aarch64`）、NumPy `1.26.4` 和 PyYAML `6.0.2`，通过 `PYTHONPATH` 从工作区 `build/cpgtelecon-python/` 加载。板端日志显示 7 项 SHA-256 校验以及 `JointStateArray` 和 `Imu` 序列化均通过。原厂 CPGTeleCon 模型通过 `CPUExecutionProvider` 连续计算两拍，每拍 14 轴目标角均为有限值。 [安装与核验脚本](../scripts/setup_cpgtelecon_runtime.sh) · [终端环境配置](../deploy/README.md#实机只读推理资产)

策略从腿、腰、臂 HAL 反馈按名称取 23 轴位置和速度，配对骨盆 IMU 姿态与角速度，以 100 Hz 为目标叠加 10 帧 85 维观测。只读入口记录观测与目标角。带力入口在 `Develop_MC / IN_READY` 下取得有效首拍和四组 HAL 发布权，从实测角插值至策略和保持目标。到期或收到终止信号后锁存阻尼，按工装流程确认交还后退出。 [策略观测与预热](../deploy/deploy_real/cpgtelecon/cpgtelecon.py#L99) · [实机入口](../deploy/deploy_real/cpgtelecon/control_stand.py)

### 2026-12-01 验收记录

- **只读链路。** 隔离 DDS 下以 200 Hz 提供 5 秒合成反馈，获得 493 拍有限输出。原厂 MC 控制下的实机试次 `20261201_103821` 在 20 秒内获得 1,807 拍有效输出，七路 MCAP 读回 137,704 条消息，队列零丢弃。用腿、腰反馈源时间在 ±2 ms 内匹配原厂命令，最大配对时差约 0.65 ms，稳态各轴平均有符号角差的绝对值均小于 0.00027 rad。该早期试次的最长目标空档为 371 ms，恢复首拍四路源时间跨度约 374 ms。后续 `20261201_131111` 在 `Develop_MC` 下的五秒只读演练录得 501 帧，最长间隔 14.81 ms。 [早期实机报告](../exports/stand_inference/20261201_103821/stand_report.json) · [原厂命令对照](../exports/stand_inference/20261201_103821/stand_report_mc_window_2ms.json) · [空档对照](../exports/stand_inference/20261201_103821/timing_crosscheck.json) · [接管前只读日志](../data/stand_inference/20261201_131111/control-dry-run.jsonl)
- **带力接管与退出。** `20261201_131440` 验证五秒到期后四组发布阻尼，检测到其他发布者后让出四组，并收到人工交还确认。该次现场恢复原厂模式后，MC 动作模式为 `PASSIVE_DEFAULT`。后续 `20261201_133445` 无固定时长运行 65.50 秒，现场多次手推上半身时保持站立。收到 `SIGINT` 后转入阻尼，再由操作者确认退出。 [固定时长试次](../data/stand_inference/20261201_131440/control-dry-run.jsonl) · [持续控制试次](../data/stand_inference/20261201_133445/control-dry-run.jsonl)
- **同次命令与反馈对账。** `20261201_134436` 实机策略段持续 59.22 秒，接受 5,911 个目标（99.81 Hz），最长间隔 36.45 ms，低于 100 ms 的策略超时窗口。10 次结果因输入过龄被跳过，IMU 复用 1 次。四组关节命令、四组反馈及骨盆 IMU 共 9 路读回 306,908 条消息，队列零丢弃。策略使用的腿、腰、臂及骨盆 IMU 源时间戳均在同次 MCAP 找到。55,389 条 HAL 命令按组、序号和源时间戳逐条匹配，各轴位置、速度、前馈力矩、刚度和阻尼一致。收到 `SIGINT` 后四组发出纯阻尼，约 6.91 秒后收到交还确认。控制停止后约 29 秒仅录到反馈，该次原厂 MC 恢复状态以现场查询为准。 [采集会话](../data/stand_inference/20261201_134436/session.json) · [控制日志](../data/stand_inference/20261201_134436/control.jsonl) · [逐轴与时序报告](../exports/stand_inference/20261201_134436/analysis.json)
- **站立响应与接管瞬态。** `20261201_134436` 插值结束后，骨盆俯仰实测 0.62° 至 5.33°、横滚 −1.03° 至 +0.64°。末段俯仰约 3.88°，接近首次明显摆动前的 3.86°。接管前悬吊时的腰 pitch 实测为 +0.349 rad，首帧命令沿用该角度。插值期目标最低 −0.606 rad，实测最低 −0.063 rad。125 帧腰 pitch 命令超出 URDF 参考范围 ±0.314 rad，均出现在 1.08 秒插值期。 [骨盆 IMU 与右踝响应](../exports/stand_inference/20261201_134436/policy_motion_and_imu.png) · [腰 pitch 接管曲线](../exports/stand_inference/20261201_134436/waist_pitch_takeover.png)

**发布节拍实测。** `20261201_134436` 策略段腿、腰、臂各组为 241.4 Hz，头部为 48.3 Hz。阻尼段分别为 436.0 Hz 和 87.2 Hz。设计发布节拍为 500 Hz 和 100 Hz。 [逐组发布间隔](../exports/stand_inference/20261201_134436/analysis.json)

## 阶段六　建立实机 MOB 基线并采集 GRU 数据

首版使用阶段五已验收的 CPGTeleCon 零速站立与双臂保持工况，从静止、右臂无接触的时段离线复算右臂七轴 MOB。依据控制日志和反馈标注接管插值完成后的静止窗口，排除悬吊、明显摆动、手推及阻尼交还时段。本地复算采用全程站立、无外扰的 `20261201_143822`。正式基线试次需记录实物装配和稳站窗口。 [试次归档](../data/stand_inference/20261201_143822/session.json)

### 静止站立基线的输入约定

- **驱动力矩。** 将 `/aima/hal/joint/arm/state` 中右臂七轴的 `effort` 按关节名作为驱动力矩输入，单位为 N·m。首版工作假设是该字段为实测电流换算到关节侧的驱动力矩。驱动器输出的关节侧目标力矩也是可能的来源，首版假设两者在本机静止保持工况中的差异较小。原厂 MC 试次未找到命令与反馈的精确源时间配对，按两路唯一 `header.sequence` 探索性匹配的 17,864 对中各轴均无完全相等样本。试次清单记录力矩来源假设，实际字段来源及差异仍待厂商确认或独立加载复核。 [精确对账](../exports/stand_inference/20261201_103821/effort_report.json) · [序号对照](../exports/stand_inference/20261201_103821/timing_crosscheck.json) · [AimDK HAL 关节接口](../underlay/docs/cn/_build/html/zh-cn/dev/Interface/control_mod/joint_control.html#rosmsg-jointstate)
- **骨盆平移。** 静止窗口内令骨盆世界系线速度为 `[0, 0, 0] m/s`，`qpos` 的骨盆位置分量固定取模型初始位置。骨盆姿态、局部角速度及各关节位置和速度保留实测值。将零线速度近似和有效时间窗口记录到基线清单。 [MOB 动力学输入](../deploy/deploy_real/x2_mob_net/dynamics.py#L36)
- **骨盆 IMU。** 使用 `/aima/hal/imu/torso/state`。沿用 `aimdk_functions` 的姿态约定，归一化 ROS `xyzw` 四元数，按骨盆到世界的旋转解释，重排为 `wxyz` 后直接填入 MOB 根姿态。三轴腰角按模型顺序填入关节状态。首版以原始 `angular_velocity` 作为骨盆局部角速度，原始 `linear_acceleration` 作为 IMU 安装点的局部比力。按话题区分胸部与胯部 IMU。SDK 中 IMU 的 `header.stamp` 表示机器人收到数据的时刻，相对 HAL 的时延随试次记录和复核。 [补偿姿态解码](../overlay/src/functions/aimdk_functions/upper_body_compensation.py#L30) · [重力投影](../overlay/src/functions/aimdk_functions/upper_body_compensation.py#L64) · [AimDK IMU 字段](../underlay/docs/cn/_build/html/zh-cn/dev/Interface/hal/sensor.html#imu)

  从 `20261201_134436` 读回 53,850 帧原始 IMU。在插值结束至阻尼前、角速度模不超过 `0.02 rad/s` 的 15,087 帧中，转到世界系的比力与 `[0, 0, 9.81] m/s²` 的差值范数中位数为 `0.022 m/s²`。在插值结束至阻尼前的窗口，三轴陀螺与相邻姿态推算出的局部角速度相关系数约为 `0.83 / 0.97 / 0.99`。 [原始 MCAP](../data/stand_inference/20261201_134436/raw/raw_0.mcap)
- **腕端模型。** 使用随包浮动基座 MJCF。其左右 `wrist_roll_link` 的质量分别为 `0.303040 kg` 和 `0.303847 kg`，质心和惯量张量与 `aimdk_functions` 使用的 v1.3.0 URDF 对应，覆盖原厂腕部本体。裸腕沿用该模型。夹爪、相机、支架和常驻工具按本次实际装配，在对应连杆下添加固定惯性体，记录安装位姿、质量、质心及质心惯量张量，保留 `38/37` 维状态。单独施加的对照载荷记录为外载。 [MOB 模型](../deploy/deploy_real/x2_mob_net/models/x2_dynamics.xml#L88) · [v1.3.0 URDF](../overlay/src/functions/aimdk_functions/upper_body_kinematics/assets/x2_ultra_v1_3_0.urdf#L658)

### 实施顺序与验收

1. **验证录制与读回。** 在 PC2 的 `deploy/deploy_real/x2_mob_net/` 校验 `SHA256SUMS.pc2` 并运行 `selfcheck.py`，核对 64 帧、两个连续段及各项最大绝对差。将 `record.py --output` 指向 `/home/agi/aimdk-fsc/data/mob_net/<北京时间试次编号>/`，保存 `raw/`、`session.json` 和质量报告。试次标注控制模式、有效时间窗口、接触工况、工具与负载、固件和 SDK 版本。确认 `status=finalized` 后用现有文件管理任务下载。选“仅数据”，文件夹填 `mob_net/<试次编号>`，试次选 `all`。用 `inspect_bag.py` 核对消息数和解码错误，用 `hal_replay.py` 查看组内间隔、样本年龄和连续段。`complete_state_rows` 统计四组关节状态，另外核对骨盆 IMU 和稳站窗口覆盖。 [板端自检与录制](../deploy/deploy_real/x2_mob_net/README.md#建议的实机测试顺序) · [下载逻辑](../scripts/download_collection.sh)
2. **复算静止站立 MOB。** 以手臂反馈时间戳为锚点，按名称将四组反馈的 31 个关节填入模型顺序，按上述输入约定组成 `qpos[38]` 和 `qvel[37]`。用 `Dynamics.terms()` 计算右臂七轴动力学量，配对同帧七轴驱动力矩，以相邻有效帧的实测时间间隔更新 `MomentumObserver`。按关节和 IMU 共同覆盖确定连续段，段首重置并标记。保存逐帧时间戳、段号、驱动力矩、动力学量及 MOB 残差，同时保存模型和配置指纹。从归档 MCAP 可重复生成七轴结果，并逐轴报告静止无接触段的偏置、RMS 和有效时长。 [动力学实现](../deploy/deploy_real/x2_mob_net/dynamics.py#L36) · [观测器实现](../deploy/deploy_real/x2_mob_net/observer.py#L9)
3. **扩展采集与训练样本。** 静止基线通过后，接入并验证骨盆线速度来源，再采集可重复的右臂无接触运动。基座状态可来自实机状态估计，或在足底持续贴地、无滑移的窗口利用腿部运动学和骨盆角速度估计，并用左右脚结果或外部测量交叉验证。另录独立加载与卸载试次，在同姿态下对照 HAL 反馈、命令和已知载荷，复核符号、幅值变化和重复性。有同步独立六轴 F/T 时，将参考力与力矩投影到七轴做定量验收。无接触连续段导出 32 维特征和同帧七轴 MOB 残差标签，保留特征顺序、有效样本和连续段索引，按完整试次或采集批次划分训练、验证和测试集。SDK 标称臂反馈为 500 Hz，随包仿真 GRU 的训练周期为 1 ms。实机训练与推理节拍以实测源时间间隔及缺步分布为依据。分别报告静止和运动无接触段的七轴偏置、RMS 与有效时长。 [模型与特征定义](../deploy/deploy_real/x2_mob_net/models/manifest.json) · [分工况实机评价](../deploy/deploy_real/x2_mob_net/README.md#5-用独立试次标定再评价实机误差)

### 2026-12-01 离线复算验收

在 AMD64 工作站用 MuJoCo 3.3.7 复算 `20261201_143822`，9 路共 301,591 条消息全部解码，与 bag 元数据一致。依据控制日志和实测反馈，稳态窗口取接管插值完成后 3 秒至第一条阻尼臂命令前。四组关节反馈与骨盆 IMU 共同配对 33,863 帧，形成一个 67.657 秒的连续段。臂源时间间隔中位数为 2.000 ms，骨盆 IMU 最大配对年龄为 2.074 ms。相同输入复算两次，逐帧 CSV 字节一致。 [读回质量报告](../exports/mob_net/20261201_143822/quality.json) · [独立对账](../exports/mob_net/20261201_143822/verification.json)

该次按随包裸腕惯量和 HAL `effort` 工作假设复算，右肩 pitch 残差偏置为 −1.127 N·m、RMS 为 1.128 N·m，逐轴结果见报告。正式基线以现场实物装配为准。PC2 自检、录制读回和正式试次见当前测试待办。 [七轴复算报告](../exports/mob_net/20261201_143822/summary.json) · [板端待办](to-do-list.md#mob-静止基线)

### 2026-12-01 PC2 在线原始 MOB 定性验证

操作者反馈，裸腕工况下终端正常显示右臂七轴实时力矩残差，对右臂施加外力时，残差响应基本符合现场预期。在线显示与施力响应的定性验证通过。同次在线 CSV 与 MCAP 归档对账、已知载荷对照及 GRU 训练数据交付待完成。 [剩余验收项](to-do-list.md#mob-静止基线)

## 阶段七　工作站训练、PC2 部署与对比

1. **在工作站训练并冻结模型。** 使用阶段六的无接触实机数据，仅用训练集计算归一化参数，按验证集选模。导出含显式隐状态的单步 ONNX，随权重保存训练数据划分、模型指纹、采样周期、特征顺序、观测器增益、归一化和断段重置规则。保留一条独立实机试次的逐帧参考输出。
2. **先回放，再在线只读推理。** 在 PC2 使用同一试次和冻结模型，逐帧与工作站核对 MOB 残差、GRU 预测均值、段首重置及补偿结果。再接入实机状态，以同一帧同时记录原始 MOB 残差和补偿估计 `MOB 残差 − GRU 预测均值`，记录源时间、计算耗时与缺帧。用同次 MCAP 回放核对板端在线结果。
3. **固定对照条件。** 在留出的静止、运动和独立加载试次上，使用同一姿态与工具配置、同一时段及同一参考，对比原始 MOB 与实机训练的 MOB-Net。无接触段逐轴报告偏置和 RMS。加载、保持及卸载段使用独立六轴 F/T，统一时钟、坐标系、作用点及符号，用对应雅可比将外力投影为右臂七轴参考力矩，报告逐轴 RMSE、响应延迟及匹配 MOB 带宽后的误差。

**验收产物。** 冻结模型与训练清单、工作站和 PC2 同帧复算报告、在线记录及分工况的七轴对比表。数值一致性、板端运行节拍和外力矩估计误差分别给出结果；各轴在静止或运动中出现的改善与退化均保留。 [随包观测器与部署评估依据](../deploy/deploy_real/x2_mob_net/README.md#5-用独立试次标定再评价实机误差)
