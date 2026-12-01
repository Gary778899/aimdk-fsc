# X2 Ultra 站立控制与右臂 MOB-Net 实机部署计划

2026-12-01。目标机器为 X2 Ultra，参考模型为 URDF v1.3.0。工作站为 AMD64，PC2 为 ARM64，板端使用 ROS 2 Humble 开发容器和目标固件配套的 AimDK。阶段五已完成 CPGTeleCon 实机站立验收。阶段六在已验收工况下建立右臂七轴外力矩基线并采集训练数据。阶段七在工作站训练 GRU，再部署到 PC2 评价补偿效果。 [项目开发总计划](dev_plan.md)

## 交付包评估

| 入口 | 当前可验证的内容 | 实机部署缺口 |
| --- | --- | --- |
| `infer_stand.py`、`publish_test_feedback.py` | PC2 隔离 DDS 合成测试和实机只读推理已验证，输出 14 轴策略目标 | 实机基线见阶段五。 [板端操作](../deploy/README.md#实机只读推理资产) |
| `control_stand.py` | 已完成实机接管、零速站立、上半身手推扰动和阻尼交还 | 实测 HAL 发布频率低于设计节拍。 [实机工装控制](../deploy/README.md#实机工装控制) |
| `analyze_stand.py`、`compare_hal_effort.py` | 已完成首个实机试次的逐轴限位、原厂命令对照和 `effort` 对账 | `effort` 的物理来源与传动侧待核实。 [分析命令](../deploy/README.md#实机只读推理及分析) |
| `x2_hal_stand` | `stand` 是完整 31 轴控制器的隔离仿真入口，可运行双臂软件 PD 和 Pinocchio 重力前馈 | 含重力前馈的完整控制器需独立实测。 [仿真控制节点](../deploy/experiments/mc_stand/x2_hal_stand/x2_hal_stand/stand_node.py) |
| `record.py`、`inspect_bag.py`、`hal_replay.py` | 可在原厂 MC 控制下被动录制 HAL 和 IMU，以手臂反馈的源时间为锚点，按关节名生成对齐表与连续段报告 | 对齐表还需接入浮动基座状态、标定后的驱动力矩和工具模型，才能计算实机 MOB。额外录入的基座与六轴力/力矩（F/T）话题需单独解码和配对。 [录制与读回说明](../deploy/experiments/x2_mob_net/README.md) |
| `selfcheck.py`、`observer.py` | 随包 64 帧仿真样例分为两个连续段，可逐帧核对动力学项、MOB、GRU 状态重置及两份仿真权重的输出 | 自检可独立在 PC2 完成。实机样本生成、工作站实机数据训练和板端在线观测入口仍需实现。 [数值自检](../deploy/experiments/x2_mob_net/selfcheck.py) · [七轴观测器与推理](../deploy/experiments/x2_mob_net/observer.py) |

本地已核对阶段五源码、SDK 接口及 SHA-256 清单。历史挥手包已读回 233,206 条消息，试次记录的 SDK 为 `v0.0.0-g14fe2e8`，本地 underlay 为 `v1.1.0-gfaf4c94`。外力矩估计精度待验证。 [打包验证记录](../deploy/experiments/x2_mob_net/README.md#本次打包验证) · [历史试次](../data/wave_baseline/20261120_142431/session.json) · [本地 SDK 版本](../underlay/version)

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

阶段五已留存原厂 MC 下的 `effort` 对账。双臂命令与反馈没有找到精确源时间配对。按两路唯一的 `header.sequence` 探索性匹配得到 17,864 对帧，各轴字段无完全相等样本。AimDK 将命令与反馈的 `effort` 均标为 N·m。驱动力矩标定需核对同周期关系，以及反馈对应控制器目标力矩、目标 `Iq` 换算或实测 `Iq` 换算，确认符号、延迟和传动侧。 [精确对账](../exports/stand_inference/20261201_103821/effort_report.json) · [序号对照](../exports/stand_inference/20261201_103821/timing_crosscheck.json) · [AimDK HAL 关节接口](../underlay/docs/cn/_build/html/zh-cn/dev/Interface/control_mod/joint_control.html#rosmsg-jointstate)

1. **验证录制与读回。** 在 `experiments/x2_mob_net/` 校验子清单并运行 `python3 selfcheck.py`，核对 64 帧、两个连续段及各项最大绝对差。正式采集前固定可重复的站立与双臂保持工况。采用 CPGTeleCon 时，以阶段五已验收的工况为基线。各试次标注控制模式、静止或运动、接触工况、工具与负载、固件和 SDK 版本。 [自检、录制与回放命令](../deploy/experiments/x2_mob_net/README.md#建议的实机测试顺序)
2. **保存并审查每条试次。** 将 `record.py --output` 指向 `/home/agi/aimdk-fsc/data/mob_net/<北京时间试次编号>/`，保留 `raw/`、`session.json` 和质量报告。用现有文件管理任务下载时，选“仅数据”，文件夹填 `mob_net/<试次编号>`，试次选 `all`；录制器的收尾字段是 `status=finalized`，按编号下载的旧会话检查读取 `closed`。用 `inspect_bag.py` 核对各所需话题消息数、解码错误与元数据计数，用 `hal_replay.py` 查看组内间隔、样本年龄及连续段。`complete_state_rows` 只计四组关节状态，骨盆 IMU、基座估计和外部参考的覆盖应分别核对。 [下载逻辑](../scripts/download_collection.sh) · [质量报告](../deploy/experiments/x2_mob_net/inspect_bag.py) · [时间对齐](../deploy/experiments/x2_mob_net/hal_replay.py)
3. **标定并生成七轴基线。** 根据阶段五的 `effort` 核对结果确定驱动力矩来源，在已知载荷下比较同姿态加载前后的 HAL 反馈、命令和关节响应。确定基座速度来源、坐标系、骨盆 IMU 外参、工具惯量和各来源时钟关系。将对齐的全身状态转换成模型顺序的 38 维 `qpos`、37 维 `qvel`，配对右臂七轴实际驱动力矩，计算 MOB 残差。随包 GRU 的训练周期为 1 ms，SDK 标称手臂反馈为 500 Hz；根据实测源时间间隔确定实机训练与推理节拍，记录缺步分段与重置规则。 [动力学输入](../deploy/experiments/x2_mob_net/dynamics.py) · [模型与特征定义](../deploy/experiments/x2_mob_net/models/manifest.json)
4. **按试次组织数据。** 分别采集静止无接触、可重复的右臂无接触运动、独立加载与卸载。无接触连续段生成逐帧训练样本：输入为右臂和腰的角度与速度、骨盆姿态、角速度和比力共 32 维，标签为同帧七轴 MOB 残差。保留原始包、动作与载荷标注、连续段索引、特征顺序及模型和配置版本。按完整试次或采集批次划分训练、验证和测试集，独立加载试次留作对照。

**验收产物。** 从归档 MCAP 可重复生成七轴 MOB 基线、训练样本及试次划分清单。分别给出静止和运动无接触段的各轴偏置、RMS 和有效时长。若阶段六尚无同步的独立 F/T 参考，载荷试次可用于检查响应方向和重复性，绝对误差的定量验收留到具备参考数据后。

## 阶段七　工作站训练、PC2 部署与对比

1. **在工作站训练并冻结模型。** 使用阶段六的无接触实机数据，仅用训练集计算归一化参数，按验证集选模。导出含显式隐状态的单步 ONNX，随权重保存训练数据划分、模型指纹、采样周期、特征顺序、观测器增益、归一化和断段重置规则。保留一条独立实机试次的逐帧参考输出。
2. **先回放，再在线只读推理。** 在 PC2 使用同一试次和冻结模型，逐帧与工作站核对 MOB 残差、GRU 预测均值、段首重置及补偿结果。再接入实机状态，以同一帧同时记录原始 MOB 残差和补偿估计 `MOB 残差 − GRU 预测均值`，记录源时间、计算耗时与缺帧。用同次 MCAP 回放核对板端在线结果。
3. **固定对照条件。** 在留出的静止、运动和独立加载试次上，使用同一姿态与工具配置、同一时段及同一参考，对比原始 MOB 与实机训练的 MOB-Net。无接触段逐轴报告偏置和 RMS。加载、保持及卸载段使用独立六轴 F/T，统一时钟、坐标系、作用点及符号，用对应雅可比将外力投影为右臂七轴参考力矩，报告逐轴 RMSE、响应延迟及匹配 MOB 带宽后的误差。

**验收产物。** 冻结模型与训练清单、工作站和 PC2 同帧复算报告、在线记录及分工况的七轴对比表。数值一致性、板端运行节拍和外力矩估计误差分别给出结果；各轴在静止或运动中出现的改善与退化均保留。 [随包观测器与部署评估依据](../deploy/experiments/x2_mob_net/README.md#4-用独立试次标定再评价实机误差)
