# GR00T-WholeBodyControl：PICO 遥操作技术分析

- **分析日期**：2026-11-30
- **项目**：[NVlabs/GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl)
- **关注内容**：TCP 映射、逆运动学、轨迹插值、重力补偿及 X2 迁移方案
- **分析范围**：基于前次对官方文档及 `main` 分支源码的阅读结果提炼；未运行项目、未锁定 commit，未全面审计 C++ 部署端。

## 1. 核心结论

GR00T-WholeBodyControl 包含两种全身控制技术路线：

- **GEAR-SONIC**：将人体骨骼运动或 VR 三点位姿编码为统一运动潜变量，结合机器人本体状态，通过学习式全身控制策略生成关节位置指令。主要依靠策略处理运动重定向及动态平衡，而非传统在线双臂 IK。
- **Decoupled WBC**：上肢采用 TCP 映射与 Pink/Pinocchio 微分 IK，下肢采用独立 RL 策略，关节空间插值连接目标生成和底层 PD 控制。

对于 X2 的精密接触操作、数据采集及末端六维力估测实验，**优先参考 Decoupled WBC 的控制架构，并复用 SONIC 的 FK 标定与时间戳重采样方法**。完整迁移 SONIC 涉及本体适配和策略训练，暂不宜作为接触状态估测研究的前置条件。

## 2. 遥操作架构

### GEAR-SONIC

```text
PICO 头显 / 手柄 / 足部追踪器（全身骨骼模式）
    ↓
XRoboToolkit SDK / 支持的遥操作输入后端
    ↓
人体骨骼数据 → 坐标转换 → SMPL 表征 → 时间戳重采样
    ↓
ZMQ → Motion Encoder → 64 维 Latent Token
    ↓
Motion Decoder ← 机器人本体状态（IMU、q、dq 等）
    ↓
全身目标关节位置 → 关节 PD 控制 → G1
```

支持 POSE（人体骨骼跟踪）、PLANNER（运动规划）、PLANNER_FROZEN_UPPER（固定上肢参考）及 VR_3PT（双腕和颈部参考）等模式。VR_3PT 与传统末端位姿遥操作最接近，但最终仍由学习式策略执行。

### Decoupled WBC

```text
PICO 手柄位姿 → PicoStreamer → WristsPreProcessor
    ↓
双臂末端目标位姿 → Pink + Pinocchio + QP
    ↓
目标关节位置 → InterpolationPolicy → 关节 PD
    ↓
上肢控制 + 独立下肢 RL 策略 → G1
```

## 3. TCP 映射与标定

### 3.1 SONIC：骨盆参考系 + FK 标定

VR_3PT 从人体骨骼中提取骨盆、左右手腕和颈部位姿。通过固定坐标变换及各骨骼局部旋转偏置，将数据统一转换至机器人约定的坐标表示，再计算骨盆局部坐标系下的手腕位姿：

$$
{}^{P}p_W=R_P^T(p_W-p_P),\qquad {}^{P}R_W=R_P^T R_W
$$

初始标定采用人体参考姿态与机器人 FK 结果；再次接管时，可基于机器人实测关节角重新标定腕部，减小目标跳变。令 $C$ 为初始颈部姿态的逆旋转，$p_{H,0}$、$R_{H,0}$ 为标定时刻人体腕部位姿，$p_{R,0}$、$R_{R,0}$ 为机器人参考腕部位姿，则前次分析所归纳的映射形式为：

$$
p_{R,d}(t)=p_{R,0}+C[p_H(t)-p_{H,0}]
$$

$$
B_R=R_{R,0}(CR_{H,0})^{-1},\qquad R_{R,d}(t)=B_RCR_H(t)
$$

特点：以人体运动增量驱动机器人参考腕部，避免直接跟踪 VR 世界坐标中的绝对位姿；所查三点映射路径未发现显式臂长缩放系数。

### 3.2 Decoupled WBC：相对 SE(3) 映射

由手柄初始位姿与当前位姿计算相对变换，并通过固定坐标变换 $A$ 对齐人机末端坐标表示：

$$
\Delta T_H=T_{H,0}^{-1}T_H(t),\qquad \Delta T_E=A^{-1}\Delta T_H A
$$

对平移分量应用 `motion_scale` 后得到 $\Delta T_E'$，进而生成目标：

$$
T_{E,d}=T_{E,0}\Delta T_E'
$$

该式为前次分析对映射过程的概括；移植时应按实际代码确认坐标变换方向、左右乘约定和标定参考系。

**X2 迁移注意事项**：Wrist Frame 不一定等于实际工具 TCP，应通过固定外参 ${}^{W}T_{TCP}$ 转换；同时明确目标是在胸部/基座坐标系还是世界坐标系下定义。相对基座映射不能自动消除基座运动导致的世界系 TCP 漂移。

## 4. IK 解算

### SONIC

Motion Encoder 将运动参考转换为潜变量 $z_t$，Decoder 结合本体观测 $o_t$ 输出动作 $a_t$：

$$
z_t=E_m(r_t),\qquad a_t=D(z_t,o_t)
$$

主要通过学习策略处理全身动作跟踪、冗余自由度和动态平衡。仍包含用于标定的 FK、肘腕旋转分解及局部运动学映射，但不以传统在线双臂六维 IK 为主要控制路径。

### Decoupled WBC

采用 Pink + Pinocchio 的微分 IK，以 `FrameTask` 跟踪双臂末端位姿，以 `WeightedPostureTask` 约束关节偏好姿态，并优先使用 `quadprog` 求解 QP。其目标函数可示意为：

$$
\min_{\dot q}\ \sum_{i\in\{L,R\}}\|J_i\dot q-v_i^*\|_{W_i}^2
+\|\dot q-\dot q_{posture}^*\|_{W_P}^2+\lambda\|\dot q\|^2
$$

求得关节速度后，通过运动学积分更新目标关节位置，并处理关节限位。对普通转动关节可表示为 $q_{k+1}=q_k+\dot q_k\Delta t$。

前次源码分析记录的默认参数：

| 参数 | 数值 |
| --- | ---: |
| IK 积分步长 | 0.05 s |
| 每帧 IK 迭代次数 | 3 |
| 手部位置 / 姿态 Cost | 8.0 / 2.0 |
| 手部 LM Damping | 3.0 |
| Posture Cost / LM Damping | 0.01 / 1.0 |

关节偏好权重示例：腰 Pitch/Roll 为 10，肩 Pitch/Roll 为 4/3，肘 Pitch 为 3，肩 Yaw 与腕 Yaw 为 0.1。这些参数体现了对末端位置跟踪和合理冗余姿态的偏好，但不代表严格的任务优先级。

**局限性**：所查主路径未发现显式碰撞距离约束或可操作度最大化任务，不能保证避免自碰撞、肘翻转及奇异点。X2 应根据自身 URDF、限位及工作空间重新配置，而非照搬 G1 权重。

## 5. 轨迹平滑与插值

| 模块 | SONIC | Decoupled WBC |
| --- | --- | --- |
| 插值空间 | 人体骨骼位置和旋转 | 关节位置 |
| 方法 | Linear + NLERP | 分段线性插值（`interp1d`） |
| 时间处理 | 基于设备时间戳重采样 | 基于单调时钟在线更新轨迹 |
| 变化率限制 | 主要依赖策略及底层限制 | 显式最大变化率限制 |
| 高阶连续性 | 未确认独立高阶轨迹模块 | 不保证速度、加速度连续性 |

SONIC 使用线性位置插值及归一化四元数线性插值（NLERP）。插值前根据四元数内积调整符号，避免双覆盖导致的旋转跳变。前次分析记录 Pose Streamer 及策略推理约为 50 Hz，Planner Streamer 为 20 Hz。参考前瞻窗口不能直接等同于端到端延迟。

Decoupled WBC 将低频 IK 与高频控制分离（前次分析记录约 20 Hz / 50 Hz）。根据关节最大变化率延长轨迹时间：

$$
\Delta t=\max\left(\Delta t_{requested},\max_i\frac{|q_{i,d}-q_{i,0}|}{v_{\max}}\right)
$$

**线性插值不等于动力学平滑**：不能保证速度、加速度连续或 Jerk 有界。X2 可在 IK 与关节控制之间引入 Ruckig，进行带速度、加速度及 Jerk 限制的在线轨迹生成，并测试平滑性与跟踪延迟之间的权衡。

## 6. 重力补偿与关节控制

### SONIC

策略动作经过缩放后形成目标关节位置：

$$
q_d=q_{default}+s_a\odot a_t
$$

底层通过 PD 控制产生力矩。RL 策略可以学习调整位置参考以适应重力和动力学扰动，但这不等同于显式模型重力前馈。

### Decoupled WBC

配置中存在 `enable_gravity_compensation`（默认 `False`）和 `gravity_compensation_joints`，但前次检查的 `G1Env.queue_action()` 路径发送目标关节位置时，将 `body_dq` 和 `body_tau` 置零。因此，**不能仅凭配置项认定该遥操作路径已经实现或启用了重力前馈**。其他分支、底层固件行为和 C++ 部署端尚未全面核查。

### X2 建议（非原项目实现）

在 SDK 支持相应控制接口的前提下，使用关节 PD + 显式模型重力补偿：

$$
\tau_{cmd}=K_p(q_d-q)+K_d(\dot q_d-\dot q)+g(q,R_B)
$$

- Fixed-base 上肢模型：利用 IMU 姿态更新模型坐标系中的重力向量，${}^{B}g=R_{WB}^{T}{}^{W}g$。
- Floating-base 全身模型：将基座实际姿态写入广义坐标，保持世界系重力方向不变。
- 两种方案不可重复转换重力方向；需标定胸部 IMU 与模型根坐标系外参。
- 若仅开放位置控制，可在已知底层 PD 参数及控制律的准静态条件下，尝试 $q_{cmd}=q_d+K_p^{-1}\tau_g$；该方案不等同于真实力矩前馈，须验证限幅、跟踪精度及稳定性。

## 7. X2 推荐实现路线

```mermaid
flowchart TD
    A[PICO / XRoboToolkit] --> B[时间戳对齐与位姿预处理]
    B --> C[FK 标定与相对 TCP 映射]
    C --> D[Pink + Pinocchio IK]
    D --> E[Ruckig 在线轨迹生成]
    E --> F[上肢 PD + 重力前馈]
    G[下肢抗扰动站立 RL] --> H[X2]
    F --> H
    H --> I[关节状态 / IMU / FK / 力矩]
    I --> C
    I --> F
    I --> G
```

| 模块 | 建议初始频率 |
| --- | ---: |
| PICO 采集 | 设备原生频率 |
| TCP 映射 / IK | 50–100 Hz |
| 轨迹生成 / 重力补偿 / 上肢控制 | 200–500 Hz |
| 下肢 RL | 50 Hz |
| 数据采集 | 30–50 Hz |

以上为建议设计目标，并非原项目实测值；应根据 X2 SDK 支持的控制周期、通信延迟及算力进行调整。

实施优先级：

1. **运动学基线**：统一坐标系、工具 TCP 外参、FK 动态标定和 Pink IK；先验证固定基座仿真中的映射正确性与末端误差。
2. **跟踪性能**：加入在线轨迹生成、限幅和显式重力补偿，对比原始位置控制、插值控制及补偿控制。
3. **全身协同**：接入下肢抗上肢扰动站立策略；逐步引入基座姿态变化和接触外力。
4. **科研实验接口**：同步记录 $q,\dot q,\tau$、IMU、目标及实际 TCP 位姿、时间戳；建立末端六维力间接估测、接触状态估计和主动探索实验所需的数据基础。

建议评价指标：TCP 位置/姿态 RMSE、关节跟踪 RMSE、峰值速度/加速度/Jerk、端到端延迟、基座姿态偏差、接触扰动下的恢复性能。重力补偿和轨迹平滑应分别做消融实验，避免混淆跟踪误差改善的来源。

## 8. 关键源码索引

以下链接沿用前次分析的 `main` 分支路径，未进行本次独立复核；后续复现建议固定 commit。

| 优先级 | 文件 | 用途 |
| --- | --- | --- |
| 高 | [pico_manager_thread_server.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/gear_sonic/scripts/pico_manager_thread_server.py) | SONIC 三点映射、FK 标定、时间戳重采样、NLERP |
| 高 | [wrists.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/teleop/pre_processor/wrists/wrists.py) | 相对位姿映射、运动缩放 |
| 高 | [body_ik_solver.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/teleop/solver/body/body_ik_solver.py) | Pink IK、QP 及姿态约束 |
| 高 | [interpolation_policy.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/policy/interpolation_policy.py) | 在线插值与变化率限制 |
| 中 | [body_ik_solver_settings.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/teleop/solver/body/body_ik_solver_settings.py) | IK 参数、关节权重 |
| 中 | [pico_streamer.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/teleop/streamers/pico_streamer.py) | PICO 数据接口 |
| 中 | [g1_env.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/envs/g1/g1_env.py) | 底层动作发送、前馈力矩核查 |
| 中 | [configs.py](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/decoupled_wbc/control/main/teleop/configs/configs.py) | 控制器及重力补偿配置 |

补充文档：[VR Whole-body Teleoperation](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/main/docs/source/tutorials/vr_wholebody_teleop.md) · [Training on New Embodiments](https://nvlabs.github.io/GR00T-WholeBodyControl/user_guide/new_embodiments.html) · [SONIC Model Card](https://nvlabs.github.io/GR00T-WholeBodyControl/model_card.html)

## 9. 科研价值与边界

项目最值得借鉴的是分层架构、标定机制和异频控制，而非必须复刻全部算法。解耦式控制便于显式引入动力学前馈、阻抗控制、末端力估测以及实验变量控制；SONIC 则适合后续探索复杂全身移动操作及大规模数据采集。

当前应将遥操作视为接触操作研究的实验基础设施，优先实现可重复、可量化的稳定跟踪与数据采集闭环。本文是前次分析的技术摘要，不是运行验证报告；具体源码行为、频率和控制性能仍需以固定版本及仿真/实机测试为准。
