# X2 浮动基座站立与双臂力矩控制

适用 `lx2501_3_t2d5`、原厂 MuJoCo 3.3.7 和 `x2-sim` 内的 ROS 2 Humble / Fast DDS。已验证从原厂零位起步、浮动基座稳站和右肘平滑加力。实机 HAL 验证待开展。

## 控制分工与链路

```text
原厂 MuJoCo → AimDK HAL 关节状态 + 骨盆 IMU → 同一份状态快照
    ├─ CPGTeleCon runner → 双腿和腰 pitch/roll 位置目标
    └─ 双臂 runner → Pinocchio 重力前馈 + 软件 PD + 单轴附加力矩
        ↓
统一组装腿、腰、头、双臂 HAL 命令 → 原厂 MuJoCo → 下一拍反馈
```

- **下身平衡。** CPGTeleCon 读取骨盆 IMU、腿腰和双臂部分关节的反馈，以及双臂各四轴的位置参考。每拍 85 维，按时间顺序串联 10 帧，输入原厂 `cpgtelecon_v3_fix.onnx`。策略每 10 ms 更新双腿 12 轴和腰 pitch/roll 的目标角。节点补齐腰 yaw 和头部保持命令，并向仿真下发目标位置、刚度和阻尼。本阶段使用静止 CPG 相位和零速度指令。原厂策略参数见 `cpgtelecon_config.yaml`。 [原厂资产目录](../../README.md#目录结构)
- **双臂力矩。** 按全身 URDF、实测关节角和骨盆朝向计算双臂 14 轴的广义重力项。每个控制拍将重力项、软件侧姿态保持力矩和选定关节的附加力矩相加。附加力矩沿原厂切换使用的三次曲线 `s²(3−2s)` 加载与卸载。合成力矩写入 `JointCommand.effort`，双臂消息中的刚度和阻尼均为零。临时仿真配置给双臂设 `torque`，腿、腰和头部使用 `position`。
- **双 runner 协调。** 一个 ROS 节点收取 `/aima/hal/joint/{leg,waist,arm,head}/state` 和 `/aima/hal/imu/torso/state`，按关节名组装状态，检查反馈新鲜度和各组时间差。节点每 2 ms 计算双臂力矩并发布腿、腰、臂命令，每五拍更新一次站立策略并发布头部命令。策略两拍之间沿用最新目标。四组命令均由该节点发布，消息类型为 `aimdk_msgs/msg/JointCommandArray`，话题为 `/aima/hal/joint/<部位>/command`。

## 启动与验证

联调脚本启动原厂 MuJoCo，暂停物理步进并恢复原厂零位。ROS 节点收到完整反馈并发布首批命令后释放仿真，约 0.5 s 内进入准备姿态，再用 0.2 s 混合切入策略。右肘试验以策略接管时刻为起点。

以下为原试次在 `x2-sim` 容器内执行的命令。脚本使用原仿真工作区并打开原厂 MuJoCo 窗口。部署包的构建和离线验证命令见部署说明。 [部署说明](../../README.md#建议部署顺序)

```bash
cd /workspace
ROS_DOMAIN_ID=89 bash experiments/mc_stand/run_hal_stand.sh \
  "experiments/mc_stand/local_artifacts/hal_stand_view_$(date +%Y%m%d_%H%M%S)" \
  --gravity --torque 10 --start 3 --duration 4 --ramp 0.5 --seconds 12
```

以策略接管为零点，右肘在 3–3.5 s 加力、3.5–6.5 s 保持、6.5–7 s 卸载。`--duration` 包含两侧渐变。零附加力矩对照使用 `--torque 0` 和新输出目录。

在上述 12 s 容器试验中，右肘从约 −68.8° 伸展到 −57.3°，策略接管 1 s 后的统计窗口内 10,500 帧均为双脚支撑，骨盆最大倾角约 4.08°。原厂 GUI 退出时出现已独立复现的 OpenGL 段错误，试次记录完整。原仿真工作区的记录位于 `experiments/mc_stand/local_artifacts/hal_stand_visible_elbow_check_01/`，GUI 退出复现日志位于同一 `local_artifacts/` 下的 `gui_shutdown_native_01/sim.log`。

## `experiments/mc_stand` 脚本结构

带链接的文件随部署包提供。其余文件名用于查阅原仿真工作区。

| 脚本或包 | 功能 |
|---|---|
| [cpgtelecon.py](cpgtelecon.py) | 组帧、关节速度滤波、历史预热、ONNX 推理和腿腰目标映射。 |
| [arm_torque.py](arm_torque.py) | 软件侧双臂保持、Pinocchio 重力前馈和单轴力矩渐变。 |
| [x2_hal_stand/](x2_hal_stand/) | `ament_python` 包。其 `stand_node.py` 集中处理反馈、准备姿态、runner 调度和 HAL 命令。 |
| `run_hal_stand.sh` | 容器联调入口，负责配置、构建、启动原厂仿真和 ROS 节点、编排采样及退出。 |
| `prepare_hal_stand_sim.py`、`stand_start.cpp` | 生成浮动基座和双臂力矩模式的试次配置。预加载模块负责首次步进前的零位复位与释放。 |
| `run_stand.py` | 独立 MuJoCo 步进对照，直接向仿真电机写入力矩，支持 `--viewer`。 |
| `record_hal_effort.py`、`review_hal_stand.py` | 记录积分前的物理步与接收时钟，对照 ROS 命令与 `qfrc_actuator`，统计足底支撑和骨盆姿态。 |
| `x2_hal_effort_probe/`、`prepare_hal_effort_sim.py`、`check_hal_effort.py` | 固定骨盆的单轴 HAL 对照，验证仿真 `position` / `torque` 模式下右肘 `effort` 的执行与限幅。 |
| `record_bag.sh` | 原厂 MC 静止站立的 ROS bag 录制入口，流程见原工作区的 `x2-mc-stand-recording.md`。 |

ROS 联调输出位于 `local_artifacts/<试次>/`，`commands.csv` 记录控制阶段、右肘附加力矩和合成力矩，`native/` 保存 1 ms 物理步及采样时钟。`qfrc_actuator` 用于判断执行器实际施加的力矩，附加力矩字段用于标记试验输入。
