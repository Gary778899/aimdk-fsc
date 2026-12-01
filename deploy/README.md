# X2 Ultra 站立与双臂力矩部署包

适用基线为原厂 `lx2501_3_t2d5`。CPGTeleCon 每 10 ms 计算双腿 12 轴和腰 pitch/roll 的位置目标，腰 yaw 与头部做位置保持。双臂 14 轴每 2 ms 计算 Pinocchio 重力前馈和软件 PD 力矩，同一节点统一发布各组 HAL 命令。

本包用于在 PC2 上构建和离线验证，以及准备真机适配。随包节点仍使用仿真启动和退出逻辑。带电接管前需完成下文的真机适配和台架验证。仿真验证记录见仓库的[浮动基座站立与双臂力矩实验](../docs/x2-hal-stand-arm-torque.md)。

右臂 MOB-Net 的板端只读采集、MCAP 回放和算法自检使用独立目录，可单独复制到 PC2。[采集与自检说明](experiments/x2_mob_net/README.md)

## 目录结构

```text
deploy/
├── README.md
├── SHA256SUMS
├── experiments/mc_stand/
│   ├── x2_hal_stand/              # ament_python 包，入口实现在 stand_node.py
│   ├── cpgtelecon.py              # 观测堆叠、ONNX 推理和动作映射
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

复制整个 `deploy/`，保持以上相对路径。该目录就是节点的 `--workspace` 路径。三个 `classic` 文件分别提供双臂保持、准备姿态和头部保持参数。ONNX 是单文件，输入为 `1×850`，输出为 `1×14`。`default.yaml` 和 `x2.xml` 给当前节点提供 HAL 分组、位置范围和仿真电机限幅。`x2_31dof_hand.urdf` 用于建立浮动基座重力模型。板端流程使用固定双臂参考姿态，MuJoCo 场景和网格留在仿真工作区。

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

随后使用板端实际 ROS 域和 DDS 配置。用 `ros2 topic info --verbose` 查看腿、腰、头、双臂的 `/aima/hal/joint/<组>/{state,command}` 及 `/aima/hal/imu/torso/state`，录制一段原厂站立。核对端点、QoS、关节名称和顺序、头部有效轴、IMU 坐标、源时间戳及各组反馈延迟。仓库的历史真机录制可作对照。 [关节接口](https://x2-aimdk.agibot.com/en/latest/Interface/control_mod/joint_control.html) · [IMU 接口](https://x2-aimdk.agibot.com/en/latest/Interface/hal/sensor.html) · [历史录制说明](../data/20261120_142431/restored_aimdk/README.md)

### 3. 补齐真机入口和交接逻辑

按目标机型配置关节限位、力矩限幅和腕部实际负载惯量。增加显式使能，从实测姿态平滑接管，提前完成策略历史预热。在只计算模式下测量腿、腰、臂 500 Hz、头部 100 Hz 和策略 100 Hz 的调度间隔与尾延迟。

分别验证正常退出、反馈超时、进程卡死和链路中断时的受控退出或独立保护。随包入口要求隔离仿真 DDS 域，收到反馈即开始发送，试次到期或异常退出时直接销毁 ROS 节点。真机 HAL 关节命令接口没有停发后的自动清零或失效保护。 [控制节点](experiments/mc_stand/x2_hal_stand/x2_hal_stand/stand_node.py) · [AimDK 关节控制](https://x2-aimdk.agibot.com/en/latest/Interface/control_mod/joint_control.html)

### 4. 在工装上验证力矩与控制权

在工装和独立急停就绪后，按目标固件的官方流程由原厂 MC 交出控制权。固件支持 `Develop_MC` 时，通过 `GetSystemState` 确认当前模式为 `Develop_MC`、状态为 `IN_READY`，再确认各命令组的唯一控制源。先做单轴小幅双向试验，验证 `stiffness=damping=0` 时 `effort` 的方向、单位、限幅和底层补偿语义。对照请求力矩、关节响应与可用的驱动器反馈，再扩至双臂保持，并演练失联和控制权交还。 [AimDK 运控开发模式](https://x2-aimdk.agibot.com/en/latest/Interface/system_state/index.html)

### 5. 验收零速站立，再加入上肢扰动

在防跌保护下验证 CPGTeleCon 零速站立和双臂保持，再逐步加入右肘扰动与实际末端负载。`--torque 0` 仅关闭右肘附加脉冲，双臂仍执行软件 PD 和已启用的重力补偿。每次记录骨盆倾角、腿腰跟踪、双臂请求和反馈力矩、饱和与周期。试验结束后按板端流程交还原厂 MC，确认恢复正常控制。
