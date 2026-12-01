# X2 Ultra 站立控制与右臂 MOB-Net 实机部署计划

2026-12-01。目标环境为 X2 Ultra、URDF v1.3.0、PC2 开发容器、ROS 2 Humble 和目标固件配套的 AimDK。阶段五建立可重复的站立与双臂保持工况，阶段六在该工况下建立右臂七轴外力矩基线并采集训练数据，阶段七在工作站训练 GRU，再部署到 PC2 评价补偿效果。 [项目开发总计划](dev_plan.md)

## 交付包评估

| 入口 | 当前可验证的内容 | 实机部署缺口 |
| --- | --- | --- |
| `x2_hal_stand` | CPGTeleCon 为双腿 12 轴和腰 pitch/roll 生成位置目标。腰 yaw 与头部保持位置，双臂 14 轴执行软件 PD，可启用 Pinocchio 重力前馈。离线示例用合成状态计算两拍、检查 31 轴输出 | ROS 入口要求隔离仿真域，就绪后开始发命令。反馈中断或到期时退出，尚缺实机显式使能、单轴台架入口和控制权交还。 [控制节点](../deploy/experiments/mc_stand/x2_hal_stand/x2_hal_stand/stand_node.py) |
| `record.py`、`inspect_bag.py`、`hal_replay.py` | 可在原厂 MC 控制下被动录制 HAL 和 IMU，以手臂反馈的源时间为锚点，按关节名生成对齐表与连续段报告 | 对齐表还需接入浮动基座状态、标定后的驱动力矩和工具模型，才能计算实机 MOB。额外录入的基座与六轴力/力矩（F/T）话题需单独解码和配对。 [录制与读回说明](../deploy/experiments/x2_mob_net/README.md) |
| `selfcheck.py`、`observer.py` | 随包 64 帧仿真样例分为两个连续段，可逐帧核对动力学项、MOB、GRU 状态重置及两份仿真权重的输出 | 自检可独立在 PC2 完成。实机样本生成、工作站实机数据训练和板端在线观测入口仍需实现。 [数值自检](../deploy/experiments/x2_mob_net/selfcheck.py) · [七轴观测器与推理](../deploy/experiments/x2_mob_net/observer.py) |

本次在本地核对了源码、SDK 接口和资源清单。两份 SHA-256 清单的 33 项和 15 项分别通过校验。开发机记录显示历史挥手包可读回 233,206 条消息；该试次记录的 SDK 为 `v0.0.0-g14fe2e8`，本地 underlay 为 `v1.1.0-gfaf4c94`。目标 PC2 的构建、消息 ABI、实机控制和估计精度均待验证。 [打包验证记录](../deploy/experiments/x2_mob_net/README.md#本次打包验证) · [历史试次](../data/wave_baseline/20261120_142431/session.json) · [本地 SDK 版本](../underlay/version)

## 阶段五　建立实机站立控制

1. **复制与离线构建。** 将完整 `deploy/` 复制到 PC2 开发容器可见的持久化目录，保留 `mc/`、`sim_mujoco/` 和 `experiments/` 的相对位置。现有工作区推送任务只传 `overlay/src/`、`scripts/` 和 `docker/`。在板端副本根目录校验 SHA-256，加载 Humble 和 `/home/agi/aimdk/install/setup.bash`，按站立包 README 的独立 colcon 命令构建。用运行节点的 Python 执行两拍离线示例，确认 ONNX 和 Pinocchio 均加载、策略执行且 31 轴输出有限。 [推送入口](../scripts/robot_tasks.py) · [构建与离线示例](../deploy/README.md#建议部署顺序)
2. **核对实机输入与模型。** 保持原厂 MC 控制，在实际 DDS 域核对腿、腰、头、臂四组 HAL 端点、QoS、关节顺序、头部有效轴及骨盆 IMU 坐标和源时间。按实物核对限位、力矩限幅和末端负载。随包 XML 的右腕 pitch 范围为 ±0.558 rad，项目 v1.3.0 参考 URDF 为 ±0.5236 rad；当前双臂输出还按仿真电机的 `ctrlrange` 裁剪。 [随包模型](../deploy/sim_mujoco/configuration/robot/lx2501_3_t2d5/model_info/x2.xml) · [v1.3.0 参考模型](../underlay/extra/X2_URDF-v1.3.0/x2_ultra.urdf)
3. **实现只算不发与显式接管。** 复用现有从首帧实测姿态插值到准备姿态的逻辑，把首拍策略历史预热移到使能之前。用实机反馈测量腿、腰、臂命令目标 500 Hz、头部命令和策略目标 100 Hz 的实际间隔及尾延迟。现有独占检查同时要求唯一发布者和恰好一个匹配订阅者；录包器订阅命令后可能导致无法就绪或运行中退出。真机入口应核实唯一控制源与实际 HAL 接收端，同时容许只读订阅。验收时分别在录包已启动及运行中加入录包两种情况下观察控制周期和端点。 [节点就绪与发布逻辑](../deploy/experiments/mc_stand/x2_hal_stand/x2_hal_stand/stand_node.py) · [策略预热](../deploy/experiments/mc_stand/cpgtelecon.py)
4. **先在工装上验证交接与单轴力矩，再验证站立。** 工装和独立急停就绪后，按目标固件支持的流程交出原厂 MC 控制权。支持 `Develop_MC` 的固件通过 `GetSystemState` 确认目标模式及 `IN_READY`。先验证单轴小幅双向力矩的方向、单位与响应，再验证双臂保持和防跌条件下的零速站立。分别演练正常交还、反馈中断、进程失去响应和链路中断；HAL 命令停发后没有自动失效保护。`--torque 0` 只关闭右肘附加脉冲，双臂软件 PD 仍参与保持。 [SDK 模式迁移](../underlay/docs/cn/_build/html/zh-cn/dev/Interface/system_state/index.html) · [HAL 接口](../underlay/docs/cn/_build/html/zh-cn/dev/Interface/control_mod/joint_control.html)

**验收产物。** 保存一次从接管、零速站立与双臂保持到恢复原厂控制的完整记录，以及工装上的异常退出验证记录。记录实际模式、骨盆倾角、腿腰目标与反馈、双臂请求与反馈力矩、饱和和实际控制周期。阶段六采用该次验收确定的姿态、工具和控制配置。

## 阶段六　建立实机 MOB 基线并采集 GRU 数据

1. **验证录制与读回。** 在 `experiments/x2_mob_net/` 校验子清单并运行 `python3 selfcheck.py`，核对 64 帧、两个连续段及各项最大绝对差。该自检和原厂 MC 下的被动试录可提前用于验证环境。正式试次按阶段五通过的 RL 站立配置录制，分别标注控制模式、静止或运动、接触工况、工具与负载、固件和 SDK 版本。 [自检、录制与回放命令](../deploy/experiments/x2_mob_net/README.md#建议的实机测试顺序)
2. **保存并审查每条试次。** 将 `record.py --output` 指向 `/home/agi/aimdk-fsc/data/mob_net/<北京时间试次编号>/`，保留 `raw/`、`session.json` 和质量报告。用现有文件管理任务下载时，选“仅数据”，文件夹填 `mob_net/<试次编号>`，试次选 `all`；录制器的收尾字段是 `status=finalized`，按编号下载的旧会话检查读取 `closed`。用 `inspect_bag.py` 核对各所需话题消息数、解码错误与元数据计数，用 `hal_replay.py` 查看组内间隔、样本年龄及连续段。`complete_state_rows` 只计四组关节状态，骨盆 IMU、基座估计和外部参考的覆盖应分别核对。 [下载逻辑](../scripts/download_collection.sh) · [质量报告](../deploy/experiments/x2_mob_net/inspect_bag.py) · [时间对齐](../deploy/experiments/x2_mob_net/hal_replay.py)
3. **标定并生成七轴基线。** 在已知载荷下比较同姿态加载前后的 HAL 反馈、命令和关节响应，核实反馈 `effort` 的物理来源、单位、符号和延迟。确定基座速度来源、坐标系、骨盆 IMU 外参、工具惯量和各来源时钟关系。将对齐的全身状态转换成模型顺序的 38 维 `qpos`、37 维 `qvel`，配对右臂七轴实际驱动力矩，计算 MOB 残差。随包 GRU 的训练周期为 1 ms，SDK 标称手臂反馈为 500 Hz；根据实测源时间间隔确定实机训练与推理节拍，记录缺步分段与重置规则。 [动力学输入](../deploy/experiments/x2_mob_net/dynamics.py) · [模型与特征定义](../deploy/experiments/x2_mob_net/models/manifest.json)
4. **按试次组织数据。** 分别采集静止无接触、可重复的右臂无接触运动、独立加载与卸载。无接触连续段生成逐帧训练样本：输入为右臂和腰的角度与速度、骨盆姿态、角速度和比力共 32 维，标签为同帧七轴 MOB 残差。保留原始包、动作与载荷标注、连续段索引、特征顺序及模型和配置版本。按完整试次或采集批次划分训练、验证和测试集，独立加载试次留作对照。

**验收产物。** 从归档 MCAP 可重复生成七轴 MOB 基线、训练样本及试次划分清单。分别给出静止和运动无接触段的各轴偏置、RMS 和有效时长。若阶段六尚无同步的独立 F/T 参考，载荷试次可用于检查响应方向和重复性，绝对误差的定量验收留到具备参考数据后。

## 阶段七　工作站训练、PC2 部署与对比

1. **在工作站训练并冻结模型。** 使用阶段六的无接触实机数据，仅用训练集计算归一化参数，按验证集选模。导出含显式隐状态的单步 ONNX，随权重保存训练数据划分、模型指纹、采样周期、特征顺序、观测器增益、归一化和断段重置规则。保留一条独立实机试次的逐帧参考输出。
2. **先回放，再在线只读推理。** 在 PC2 使用同一试次和冻结模型，逐帧与工作站核对 MOB 残差、GRU 预测均值、段首重置及补偿结果。再接入实机状态，以同一帧同时记录原始 MOB 残差和补偿估计 `MOB 残差 − GRU 预测均值`，记录源时间、计算耗时与缺帧。用同次 MCAP 回放核对板端在线结果。
3. **固定对照条件。** 在留出的静止、运动和独立加载试次上，使用同一姿态与工具配置、同一时段及同一参考，对比原始 MOB 与实机训练的 MOB-Net。无接触段逐轴报告偏置和 RMS。加载、保持及卸载段使用独立六轴 F/T，统一时钟、坐标系、作用点及符号，用对应雅可比将外力投影为右臂七轴参考力矩，报告逐轴 RMSE、响应延迟及匹配 MOB 带宽后的误差。

**验收产物。** 冻结模型与训练清单、工作站和 PC2 同帧复算报告、在线记录及分工况的七轴对比表。数值一致性、板端运行节拍和外力矩估计误差分别给出结果；各轴在静止或运动中出现的改善与退化均保留。 [随包观测器与部署评估依据](../deploy/experiments/x2_mob_net/README.md#4-用独立试次标定再评价实机误差)
