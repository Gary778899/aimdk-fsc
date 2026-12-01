# 项目开发总计划

更新于 2026-12-01。开发目标环境为 X2 Ultra、URDF v1.3.0、SDK 1.1、ROS 2 Humble 和 PICO 4 Ultra。本文维护开发阶段与实测依据，测试安排见待办，实际操作见对应包 README。证据链接指向本地下载的产物。 [测试待办](to-do-list.md#当前版本测试待办) · [开发约定](../AGENTS.md) · [同步、构建与下载](../README.md)

## 开发阶段

| 阶段 | 当前状态 | 阶段交付 |
| --- | --- | --- |
| 一：项目框架 | 工作区、同步和构建入口已建立。2026-11-20 的 Humble 日志显示四个自研包均构建成功 | 明确每次实验实际加载的构建产物、源码和版本 |
| 二：数据采集 | 选择性 MCAP、独立 XR 发布及单次示教管理已实现。全身采集和独立 XR 各有实测基线 | 可读回、可对账、可整次下载的示教会话 |
| 三：上半身遥操 | 双臂 PICO 遥操有既有执行记录。已发送轨迹可离线导出和读回 | 双臂与夹爪遥操、轨迹回放及跟随误差基线 |
| 四：遥操性能优化 | 已拟定本科生单臂仿真实验任务，教学模型与样例待准备 | 可复现的关节轨迹插值与 IK 对照结果，供导师集成后实机评估。 [任务目标与初版里程碑](dev_assignment.md) |
| 五：实机站立控制 | 2026-12-01 已完成工装实机验收，覆盖零速站立、双臂保持、手推扰动和阻尼交还 | 试次 `20261201_134436` 带力运行 59.22 秒，55,389 条 HAL 命令与 MCAP 逐条对账一致。 [阶段五验收记录](dev_mob-net.md#2026-12-01-验收记录) |
| 六：实机 MOB 基线与训练数据 | 部分验收。工作站已从 `20261201_143822` 复算右臂七轴 MOB，稳态连续 67.657 秒。PC2 已通过实时显示与施力响应的实机定性验证。 [离线复算验收](dev_mob-net.md#2026-12-01-离线复算验收) · [PC2 定性验证](dev_mob-net.md#2026-12-01-pc2-在线原始-mob-定性验证) | 建立带实物装配记录的正式 MOB 基线，交付无接触 GRU 训练数据及独立对照试次 |
| 七：MOB-Net 训练与实机对比 | 随包已有仿真权重；使用阶段六实机数据的工作站训练、板端部署与评价待开展 | 在 PC2 只读运行工作站训练的 GRU，对同一实机输入比较原始 MOB 和 MOB-Net 补偿结果 |

阶段五至七可以与阶段四的遥操优化并行。该方向内部按五 → 六 → 七推进，阶段五验收站立工况，阶段六提供基线与实机数据，阶段七使用冻结模型完成对比。 [部署评估与分阶段验收](dev_mob-net.md)

日常同步排除 `.git`。

## PC2 容器 Python 环境

2026-12-01 在 PC2 的 ARM64 Humble 容器中，`py_examples get_mc_action` 导入 `aimdk_msgs` 时命中了 `/usr/local/lib/python3.10/dist-packages/` 中的 NumPy 1.26.4。该安装缺少 `numpy.libs/`，C 扩展加载 OpenBLAS 失败。采用工作区依赖配置的站立终端能够运行 `py_examples`。现场全局 pip 重装遇到只读目标路径，回滚后 `dpkg -V python3-numpy` 报告系统 NumPy 1.21.5 文件缺失。同版本 apt 重装在解包时也失败，系统包恢复待验证。

环境脚本使用 CPGTeleCon 已装入 `build/cpgtelecon-python/` 的依赖。目录缺失时，在板端从 wheel 缓存执行 `bash /home/agi/aimdk-fsc/scripts/setup_cpgtelecon_runtime.sh install`。 [依赖安装与部署用法](../deploy/README.md#实机只读推理资产)

通过 **推送 → 工作区** 同步脚本后，在容器 Bash 中执行 `source /home/agi/aimdk-fsc/scripts/aimdk_python_env.sh`，为当前终端加载 Humble、AimDK 和工作区依赖。要让当前用户的新 Bash 终端自动加载，将同一行加入 `~/.bashrc` 一次。 [环境入口](../scripts/aimdk_python_env.sh)

```bash
printf '\nsource /home/agi/aimdk-fsc/scripts/aimdk_python_env.sh\n' >> ~/.bashrc
```

加载后沿用 `ros2 run <包名> <可执行名> [参数...]`。例如查询当前运控模式：

```bash
ros2 run py_examples get_mc_action
```

运行自研包时，在上述环境后执行 `source /home/agi/aimdk-fsc/install/local_setup.bash`。已有自研包构建产物时，可将这行也加入 `~/.bashrc`，放在环境脚本之后。站立推理脚本和 SDK 示例可共用同一终端环境。新入口已通过本地 Bash 语法检查，PC2 调用待验证。 [自研包构建与环境](../README.md#2-容器内构建与验证)

## 数据采集与示教闭环

| 已有证据 | 支持的结论 |
| --- | --- |
| 11 月 20 日无相机、未装夹爪的 `full-no-cam` 挥手会话录制约 51.8 秒，写入 233,206 条，队列零丢弃，MCAP 读回通过。唯一零写入话题为夹爪指令，夹爪状态 10,333 条均为 `NONE` 和空数组 | 当次已发布的全身流能够写入和读回，夹爪指令缺失使 `data_complete=false`。 [会话摘要](../data/wave_baseline/20261120_142431/session.json) · [读回报告](../data/wave_baseline/20261120_142431/readback.json) |
| 11 月 20 日 PICO 独立日志正常录得 5,352 完整帧，约 90 Hz，其中 700 帧双手位置同时归零。三份录制共 6,607 帧，左右 Grip／Trigger 的原始和解析值逐帧一致。两侧 Trigger 和左 Grip 达到 1.0，右 Grip 最高约 0.38 | SDK 到 JSONL 已有实测基线。 [60 秒日志](../log/xr_baseline_20261120_143728.jsonl) · [Grip 复验一](../log/xr_grip_check_20261120_144210.jsonl) · [Grip 复验二](../log/xr_grip_check_220261120_144511.jsonl) |
| 双腕 D405 彩色单帧已保存并下载。11 月 12 日历史 `full` 录制可读回 | 当次队列丢弃 9,466 条，占提交量 16.41%，涉及图像和关节等多类流。 [左右腕单帧](../data/images/20261112T121446840617Z/) · [历史全量分析](../exports/collection_pair_20261112/report.md) |

### 试次记录与动作定义

- 每次遥操尝试在机器人 `/home/agi/aimdk-fsc/data/teleop/<试次编号>/` 下归档。用 `manifest.json` 记录方案版本、组别、重复编号、初始姿态、工件／夹具布置、工具与负载、补偿开关、任务阶段和结果。用 `session.json`、MCAP、XR 和控制日志保留生效配置与原始证据。插孔试次另记录孔轴、配合间隙、初始偏差和成功判据。 [单次示教录制与读回](../overlay/src/data_collection/README.md#单次示教录制与读回)
- 首版示教动作从控制日志的 `command_published` 取实际发出的具名关节与夹爪目标，同时保留理想 IK 目标和对应 HAL 指令供分析。用 `align_trial.py` 保留实际采用的反馈快照、其他观测的配对时间差和缺样。跨来源配对使用机器人侧接收时间，跨设备时钟偏差和硬件同步单独测量。 [会话读回与时间配对](../overlay/src/data_collection/README.md#xr-对账与时间配对)

## 上半身遥操

通过原生上肢接口保留下半身原厂运控。由 `remote_control` 处理 XR 输入、映射与会话，由 `aimdk_functions` 完成双臂 IK 和发布。PICO 使用 `torso_link` 下的名义 `gripper` 工具变换。模型来源、关节范围、实际参数与操作入口统一引用包说明。 [现场遥操](../overlay/src/functions/README.md#现场只读ik与统计) · [模型比对](archive/x2_urdf_v1_3_comparison.md)

已有小幅双臂 TCP、夹爪动作及连续 IK 记录。早期零增量测试曾出现双臂启动下沉。当前调度每秒最多选取 20 帧最新普通位姿，Grip 边沿保序，发布目标节拍为 50 Hz。旧 FIFO 版本曾在约 75 Hz 输入下仅消费约 25 Hz，积压后触发 0.5 秒输入时限。 [启动保持调查](archive/upper_body_startup_hold_investigation_20261030.md) · [调度调查记录](archive/teleop_ik_optimization.md)

轨迹回放重发控制日志中的实际目标，额外位置补偿关闭。实现采用 50 Hz 零阶保持，支持显式起点过渡和原轨迹倍速。 [轨迹导出与回放](../overlay/src/functions/README.md#双臂轨迹导出与回放)

### 跟随误差实验

- **比较口径。** 同一名义模型和工具下，分别记录请求 TCP、已接受 IK 候选、发布侧渐进理想目标、实际发送目标和实际使用的反馈。名义 TCP 有符号位置误差分解为 IK、渐进、补偿和反馈跟踪四项，历史无渐进日志的对应项为零。分别报告有符号 XYZ、位置模长 RMSE、姿态最短旋转角和分轴关节误差。保持段核对理想关节目标确实恒定，结合 `joint_approach_paused` 及 `execution_target_held` 区分 Grip 松开、局部 IK 无解和恢复阶段。
- **时间口径。** 用输入序号关联接受目标，用反馈序号关联并去重实际使用的反馈。发布前的反馈快照与本次发送目标之差用于描述当时的跟随误差。动态分析使用实际发布单调时间和反馈接收时间，分开记录源时间及接收年龄。

| 实验 | 已有结果 |
| --- | --- |
| A：离线误差分解 | 2026-11-05 已分析一份实际开启补偿的右臂日志。14 轴反馈相对发送目标最大关节误差 9.78°，右臂同模型 IK 最大位置残差约 0.000026 mm。反馈相对理想 TCP 的名义位置 RMSE 全程 14.67 mm，首条发布 5 秒后 10.71 mm。 [全程分析](../exports/tracking_20261105_185655/A_full/summary.json) · [5 秒后结果](../exports/tracking_20261105_185655/A_right_after5s/summary.json) |
| C：无补偿静态偏差 | 右臂空载会话 `430c6486` 固定理想目标约 12.24 秒，末 5 秒名义位置 RMSE 为 45.05 mm。窗口内 HAL 命令与实际发送目标逐轴一致，腰反馈基本稳定，偏差在静态段持续。 [静态窗口报告](../exports/tracking_20261105_right_review/430c6486_static_last5s/summary.json) |
| D：补偿开关对比 | 探索性开／关对比的末 5 秒位置 RMSE 分别为 5.67–8.54 mm／22.53 mm。名义保持目标相差约 123–145 mm，严格配对收益尚未确定。 [保持段对比](../exports/tracking_20261105_comp_comparison/holding_comparison.json) |

[补测安排](to-do-list.md#跟随误差补测) · [完整实验原案](archive/teleop_tracking_error_experiments.md) · [历史逐会话分析](archive/teleop_tracking_error_analysis.md)

## 历史资料

早期设计、逐步实施和阶段汇总可用于追溯决策。 [采集器设计](archive/dev_data_collection_design.md) · [遥操原规划](archive/dev_teleop.md) · [上肢适配](archive/dev_teleop_part1.md) · [PICO 实施](archive/dev_teleop_part2.md) · [阶段汇总](archive/summary.md)
