# X2 Ultra 右臂 MOB-Net 采集与离线自检包

适用机型为 X2 Ultra（`lx2501_3_t2d5`）。PC2 被动录制 HAL 与 IMU。工作站使用同次控制日志选择稳站无接触窗口，再从 MCAP 复算右臂七轴 MOB。随包仿真样例用于核对数值后端和观测器。

## 目录与环境

| 路径 | 用途 |
| --- | --- |
| `record.py` | 调用板端 rosbag2，保存原始消息和试次说明。 |
| `inspect_bag.py`、`hal_replay.py` | 读回 MCAP，核对单话题数据质量，以及各话题相对双臂反馈的时间关系。 |
| `stand_mob.py` | 按实机源时间和 31 轴实测反馈复算稳站七轴 MOB。 |
| `live_mob.py` | 在 PC2 只读显示右臂七轴原始 MOB 残差，可同时保存逐帧 CSV。 |
| `dynamics.py`、`models/x2_dynamics.xml` | 仿真名义浮动基座模型，计算右臂对应的广义动量、动力学偏置及质量矩阵变化项。 |
| `models/hal_joints.json` | 从交付模型提取的 HAL 分组与关节名，用于读回时按名称映射。 |
| `observer.py` | 七轴 MOB 更新、32 维特征构造和带隐状态的 ONNX 推理。 |
| `models/{preset_nll,mixed_mse}.{pt,onnx}` | 两份冻结的原始 PyTorch 检查点及对应的单步 ONNX。 |
| `models/manifest.json` | 模型来源与指纹、归一化、网络尺寸、关节和特征顺序、训练周期与样例来源。 |
| `selfcheck.py`、`examples/wave.npz` | 64 帧仿真右臂挥手回放，包含原始状态及原厂动力学和 PyTorch 参考输出。 |
| `SHA256SUMS`、`SHA256SUMS.pc2` | 分别核对完整副本和 PC2 推送文件。 |

工作区推送同步 `deploy/deploy_real/x2_mob_net/`，旧工作站路径 `deploy/experiments/x2_mob_net/` 指向同一份源码。复制完整目录时运行下面的校验命令。

```bash
sha256sum -c SHA256SUMS
```

录制使用 PC2 已安装的 ROS 2 Humble、rosbag2、MCAP 存储插件和与目标固件匹配的 AimDK 消息。录包终端先加载 ROS 和板端 AimDK 的 setup 脚本，沿用本机 ROS 域和 DDS 配置。算法自检使用 Python、NumPy、MuJoCo Python 与 ONNX Runtime 的 CPU provider，可以在另一 Python 环境运行。参考引擎为 MuJoCo 3.3.7。精简 MJCF 保留原厂场景编译后的惯性、关节和转子惯量，其中骨盆惯性取自原厂编译模型；运行时无需网格和原厂可执行程序。随包 ONNX 使用 opset 17；自检直接加载 ONNX，PT 文件用于追溯和开发机复核。

## MOB 和 MOB-Net 如何给出七轴力矩

**动力学。** 每帧输入 38 维 `qpos`、37 维 `qvel`。浮动基座位置在世界系，姿态四元数为 `wxyz`，自由关节线速度在世界系、角速度在基座系。后面按模型顺序排列 31 个关节。以全身状态求质量矩阵 M、动量 p = Mv 和偏置 b（原厂 `qfrc_bias`，含重力和速度项）。沿当前广义速度向前、向后各积分 10 µs，计算质量矩阵的中心差分并乘当前速度，得到 d = Ṁv。计算后抽取右臂七行，保留基座与其他关节运动的耦合。模型顺序及右臂映射见 `models/manifest.json`。

**观测器。** 设 τ 为该时刻右臂实际驱动力矩。上一帧的已知动量变化率为 u = τ − b + d。相邻帧间隔为 Δt，通过下式更新七轴残差 r，单位为 N·m。试次起点或缺步后将 r 清零，并以当前帧初始化下一步所需的 p 和 u。

```text
e = (p[k] - p[k-1]) / Δt - u[k-1]
α = 1 - exp(-100 × Δt)
r[k] = r[k-1] + α × (e - r[k-1])
```

**学习补偿。** 以无外力、无右臂接触的仿真试次训练 GRU，标签为七轴 MOB 残差。每帧 32 个特征按以下顺序拼接：右臂七轴和腰 yaw/pitch/roll 的角度 10 项（rad）、对应速度 10 项（rad/s）、骨盆 IMU 到世界旋转矩阵的前两列 6 项（逐列展开）、局部角速度 3 项（rad/s）、局部比力 3 项（m/s²）。角度及速度取实测状态。用训练集统计量归一化后输入单步 GRU，显式传递 200 维隐状态，同 MOB 一起重置。均值 μ 反归一化到 N·m，最终估计为 `r − μ`。

| 冻结权重 | 阶段二用途 | 在本包中的用途 |
| --- | --- | --- |
| `preset_nll` | 原厂预设动作，高斯负对数似然训练，曾在原厂仿真逐帧运行 | 复核均值及方差，方差单位为 (N·m)²，碰撞判据仍需标定。 |
| `mixed_mse` | 随机右臂与稳站混合数据，按均值误差训练 | 比较均值补偿；该目标未训练方差精度。 |

两份权重均对应浮动基座、1 ms 采样和 100 s⁻¹ 观测器增益。阶段二混合均值模型在随机受载轴上将同带宽 RMSE 从 0.2878 降到 0.1127 N·m，而默认稳站零载七轴 RMS 从 0.0021 升至 0.0408 N·m。实机评价需分别保留运动和静止试次。

## 建议的实机测试顺序

### 1. PC2 自检

通过项目文件管理的 **推送 → 工作区** 同步。在 PC2 的 ARM64 Humble 开发容器复用阶段五安装的 NumPy、ONNX Runtime 和 PyYAML。准备实际 DDS 配置，在后续运行录制或控制的每个终端执行这段环境设置。 [CPGTeleCon 依赖配置](../../README.md#实机只读推理资产)

```bash
ROOT=/home/agi/aimdk-fsc
source /opt/ros/humble/setup.bash
source /home/agi/aimdk/install/setup.bash
export PYTHONPATH="$ROOT/build/cpgtelecon-python${PYTHONPATH:+:$PYTHONPATH}"
REAL="$ROOT/deploy/deploy_real"
PKG="$REAL/x2_mob_net"
```

首次自检在工作区的独立 Python 环境中安装 MuJoCo。`pip download` 需要能访问软件包源。可将同架构、同 Python ABI 下载的 wheel 缓存复制到 `build/mob-net-wheelhouse/` 后执行离线安装行。 [MuJoCo ARM64 CPython 3.10 wheel](https://pypi.org/project/mujoco/3.3.7/#files)

```bash
(cd "$PKG" && sha256sum --strict -c SHA256SUMS.pc2)

/usr/bin/python3 -m venv --system-site-packages --without-pip "$ROOT/build/mob-net-venv"
MOB_PYTHON="$ROOT/build/mob-net-venv/bin/python"
WHEEL_DIR="$ROOT/build/mob-net-wheelhouse"
/usr/bin/python3 -m pip download --only-binary=:all: --dest "$WHEEL_DIR" 'mujoco==3.3.7' 'numpy==1.26.4'
"$MOB_PYTHON" -m pip install --no-index --find-links "$WHEEL_DIR" 'mujoco==3.3.7' 'numpy==1.26.4'
"$MOB_PYTHON" "$PKG/selfcheck.py"
```

自检应输出 64 帧、两个连续段，以及动力学、MOB、两份仿真权重和最终力矩的逐项最大绝对差。裸腕模型下的板端数值验收使用该入口。

### 2. PC2 被动短录

终端 A 加载步骤 1 中的 ROS、AimDK 和板端 DDS 环境。在原厂 MC 稳定控制时短录 5 秒。记录器独立于 CPGTeleCon，默认订阅四组 HAL 状态和命令、torso/chest IMU 与 MC 通用状态。可重复使用 `--topic` 加入已确认的话题，通过 `--qos-overrides` 保存并使用现场 QoS YAML。

```bash
SDK_VERSION="$(cat /home/agi/aimdk/version)"
read -r -p "本机实测固件版本（无法读取时填 unknown）：" FIRMWARE
SHORT="$ROOT/data/mob_net/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
/usr/bin/python3 "$PKG/record.py" --output "$SHORT" --label mc_passive_check \
  --duration 5 --sdk-version "$SDK_VERSION" --firmware "$FIRMWARE" --notes '原厂 MC 被动短录'
```

读回原始数据。短录通过条件为 `status=finalized`、`required_topics_with_no_messages` 和 `metadata_count_mismatches` 为空，且下面五个话题的 `decode_error_count` 均为 0。以上条件满足后再开始正式试次。正式试次还需逐组核对控制命令覆盖。

```bash
grep '"status": "finalized"' "$SHORT/session.json"
/usr/bin/python3 "$PKG/inspect_bag.py" "$SHORT" --output "$SHORT/quality.json" \
  --require-topic /aima/hal/joint/arm/state --require-topic /aima/hal/joint/leg/state \
  --require-topic /aima/hal/joint/waist/state --require-topic /aima/hal/joint/head/state \
  --require-topic /aima/hal/imu/torso/state
```

### 3. 同次录制 CPGTeleCon 稳站与控制日志

沿用阶段五的实机工装、独立保护和控制权交还流程。试次包含接管、稳站无外扰与右臂无接触时段、以及交还。实物装配需要逐侧记录夹爪、相机、支架和常驻工具以及单独施加的载荷。试次归档使用记录器的 `session.json`，有测量文件时将其和装配说明一并归档。 [实机工装控制](../../README.md#实机工装控制)

终端 A 沿用短录已设置的 `SDK_VERSION` 和 `FIRMWARE`。打印本次 `TRIAL` 的确切路径给终端 B。记录器创建新目录，若同秒已有试次则追加 `_1`、`_2` 等未占用序号。先等录制启动，再接管。

```bash
TRIAL="$ROOT/data/mob_net/$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
TRIAL_BASE="$TRIAL"
suffix=1
while [[ -e "$TRIAL" ]]; do
  TRIAL="${TRIAL_BASE}_$suffix"
  suffix=$((suffix + 1))
done
printf '%s\n' "$TRIAL"
read -r -p "填写本次双腕实物装配、外载和无接触工况：" ASSEMBLY_NOTES
/usr/bin/python3 "$PKG/record.py" --output "$TRIAL" --label cpgtelecon_stand \
  --sdk-version "$SDK_VERSION" --firmware "$FIRMWARE" --notes "$ASSEMBLY_NOTES"
```

终端 B 执行步骤 1 的环境设置，使用终端 A 打印的同一目录。下例沿用已验收试次的 15 ms 接收年龄、15 ms 源时间跨度和 100 ms IMU 短时复用配置。在现场工装流程授权后执行。

```bash
read -r -p "粘贴终端 A 打印的 TRIAL 路径：" TRIAL
/usr/bin/python3 "$REAL/cpgtelecon/control_stand.py" --execute \
  --output "$TRIAL/control.jsonl" --control-config "$REAL/cpgtelecon/hal_control.yaml" \
  --max-receive-age-ms 15 --max-source-skew-ms 15 --imu-hold-ms 100 --blend-seconds 1.0
```

稳站采集结束后，先在终端 B 按 Ctrl+C 请求停止策略，按已验收流程完成控制权交还并确认退出。随后在终端 A 按 Ctrl+C 停止录制。确认 `test -s "$TRIAL/control.jsonl"` 成功，`grep '"status": "finalized"' "$TRIAL/session.json"` 显示已收尾。若有实测固定工具参数，保存为试次中的 `tools.json`。可另存详细实物清单为 `assembly.json`。

用 VS Code 文件管理任务选 **下载 → 仅数据**，文件夹填 `mob_net/<完整试次编号>`（含后缀），随后选 `all` 下载该目录。本地会保留 `data/mob_net/<完整试次编号>/`。

### PC2 实时显示原始 MOB

完成步骤 1 的依赖安装后，按步骤 3 启动录制和 CPGTeleCon。进入稳站后，在第三个终端加载同一 ROS、AimDK 和 DDS 环境并启动 `live_mob.py`。该入口只读取四组 HAL 关节反馈和骨盆 IMU。先观察右臂无接触时的偏置与波动。独立加载试次保持同一姿态和腕端装配，记录加载前、加载保持和卸载后的时段、作用点和方向。 [实机工装控制](../../README.md#实机工装控制)

裸腕运行以下命令。安装固定附件时，用 `--tools /path/to/tools.json` 替换 `--bare-wrist`，参数格式见工作站复算一节。

```bash
ROOT=/home/agi/aimdk-fsc
source /opt/ros/humble/setup.bash
source /home/agi/aimdk/install/setup.bash
export PYTHONPATH="$ROOT/build/cpgtelecon-python${PYTHONPATH:+:$PYTHONPATH}"
"$ROOT/build/mob-net-venv/bin/python" "$ROOT/deploy/deploy_real/x2_mob_net/live_mob.py" --bare-wrist
```

保留同次在线结果时，在终端 A 创建试次目录后，给命令加 `--output "$TRIAL/mob-live.csv"`，`TRIAL` 使用终端 A 打印的绝对路径。CSV 与离线 `mob.csv` 共用列名，按 `arm_source_ns` 对照配对时刻、段首标记和七轴残差。两端以同一段首对齐观测器状态。在线等待其他流的源时间达到臂锚点，默认最多 15 ms，超过等待时间时按当前已到达的样本配对。终端默认 10 Hz 刷新，按肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 pitch、腕 roll 的顺序显示 N·m。配对缺失、段首初始化和停流时显示对应状态。按 `Ctrl+C` 结束显示。

### 4. 工作站读回并复算

在与原包类型兼容的 ROS 和 AimDK 环境运行默认解码入口。如果 MCAP 带有 ROS 消息定义，工作站可用 `--reader embedded` 通过 `mcap` 与 `rosbags` 解码。读取本包的 JSON/YAML 使用 PyYAML，复算需要 MuJoCo 和 NumPy。使用独立 Python 环境可安装与已核对版本一致的离线依赖。

```bash
python3 -m pip install 'mcap==1.6.0' 'rosbags==0.11.11' 'mujoco==3.3.7' numpy PyYAML
```

从仓库根目录执行。用同次 `control.jsonl` 中 `hal_tick` 的 `published.arm.stamp_ns` 标注候选窗口。起点选 `blend_progress=1` 且实际反馈进入稳站后的时刻，终点取现场中断、外扰或首个阻尼命令之前。结合实测关节和 IMU 变化核实该段，并记录窗口依据。输入单位为臂反馈 `header.stamp` 的整数纳秒，范围左含右开。

```bash
PKG=deploy/deploy_real/x2_mob_net
TRIAL=data/stand_inference/20261201_143822
OUT="$(mktemp -d /tmp/x2-mob-143822-XXXXXX)"
python3 "$PKG/inspect_bag.py" "$TRIAL" --reader embedded --output "$OUT/mob-quality.json" \
  --require-topic /aima/hal/joint/arm/state --require-topic /aima/hal/joint/leg/state \
  --require-topic /aima/hal/joint/waist/state --require-topic /aima/hal/joint/head/state \
  --require-topic /aima/hal/imu/torso/state
python3 "$PKG/hal_replay.py" "$TRIAL/raw" --reader embedded --out "$OUT/mob-alignment"
python3 "$PKG/stand_mob.py" "$TRIAL" --reader embedded --out "$OUT/mob-stand" \
  --window-start-ns 1796107108583733717 --window-end-ns 1796107176244105779 \
  --window-note '全程站立无外扰，依据同次控制日志和反馈，取插值完成后 3 秒至第一拍阻尼臂命令前' \
  --bare-wrist
```

该试次现场确认全程站立无外扰，离线采用裸腕惯量假设做诊断。示例将复跑结果写到新建的临时目录。正式试次使用本次有效窗口及实物工具参数。 [历史试算报告](../../../exports/mob_net/20261201_143822/summary.json)

配对取各流不晚于锚点的最近源时间，超过默认 15 ms 的样本记为缺失。任一必需流出现无效帧、源时间回退或重复、或间隔超过默认 10 ms 时分段，段首 MOB 归零。两项阈值在回放时可调整。接收时间与源时间的差还含时钟偏差。

`mob.csv` 保存臂反馈源时间、各组和 IMU 配对时间、段号、实际步长、配对缺失、原始右臂 `effort`、名义动量、动力学偏置、Ṁv 和七轴残差。`summary.json` 保存流覆盖、有效时长、各轴按有效时间加权的偏置和 RMS，附归档、模型及参数的 SHA-256。`model.xml` 是本次所用的模型。HAL `effort` 暂按关节侧驱动力矩 N·m 处理，观察结果用于后续标定。

**固定工具输入。** 用 `--tools "$TRIAL/tools.json"` 替换 `--bare-wrist`。JSON 顶层 `attachments` 为固定工具数组。每项字段如下，可将实测组合惯量作为一个固定体。各工具使用唯一名称，父体为 MJCF 中的连杆或此前定义的工具。MuJoCo 用输入的质心惯量编译固定体，状态维度保持 38/37。

| 字段 | 含义 |
| --- | --- |
| `name`、`parent_body` | 唯一 MJCF 工具体名和父体名，例如父体 `right_wrist_roll_link`。 |
| `position_m`、`quaternion_wxyz` | 工具坐标系相对父体的安装位置（3 项）与单位转动四元数（4 项，工具到父体）。 |
| `mass_kg`、`com_m` | 工具质量和工具坐标系内的质心（3 项）。 |
| `inertia_kg_m2` | 工具坐标轴表达的质心惯量，顺序 `Ixx, Iyy, Izz, Ixy, Ixz, Iyz`。 |

### 5. 用独立试次标定，再评价实机误差

1. **确认输入。** 在已知方向、作用点和载荷下做同姿态保持、加载和卸载。比较同一轴的反馈 effort、命令 effort、PD 增益与参考力矩变化，确认驱动反馈的单位、正负号及延迟。静止及腰部运动时分别核对两路 IMU 的物理安装位置、轴向、四元数顺序和比力；记录可用基座估计的参考点、坐标系和时间。记录实际工具及 F/T 的质量、质心、外参和零点。
2. **建立实机 MOB 基线。** 完成上述标定后，将同步的全身状态和已核实的右臂驱动力矩接入观测器，并核对名义模型的工具惯量。用实测节拍和缺帧分布确定连续采样段。稳站、运动以及加载试次分别报告七轴偏置、RMSE 和响应延迟。
3. **训练并验证实机 GRU。** 以实机无接触连续段的 MOB 残差为标签，按完整试次或独立采集批次划分训练、验证和测试集。仅训练集用于归一化，按验证集选模。保持训练与推理节拍一致，保存基座模型、观测器参数和采样周期。以独立六轴 F/T 做加载、保持和卸载对照：统一两端时钟、坐标系、力矩参考点和作用方向，以同一作用点的雅可比将 F/T 投影到七轴；同时报告原始与同 MOB 带宽的误差。最后用同一实机记录逐帧核对在线与离线输出。

## 本次打包验证

- **算法。** 在开发机将包独立复制后，以 CPU ONNX Runtime 1.24.4、MuJoCo Python 4.0.1 回放 64 个运动帧，与原厂 MuJoCo 3.3.7 和 PyTorch 的逐帧参考比较。MOB 残差最大绝对差为 1.64×10⁻¹¹ N·m，预设 NLL 与混合 MSE 的补偿力矩最大差分别为 4.17×10⁻⁷ 和 8.64×10⁻⁷ N·m。两个片段的段首均清空观测器和网络状态。
- **读回。** 在开发机 ROS 2 Kilted 环境读回 `20261120_142431` 实机记录，233,206 条均解码成功，逐话题计数与 bag 元数据一致。默认配对参数下，25,077 个双臂锚点有 25,076 行具备四组关节状态，分为 18 段。历史记录缺少基座里程计和独立 F/T。
- **录制。** 在隔离的本机 ROS 域录制并读回 84 条合成 IMU 消息。目标 PC2、Humble、板端消息 ABI 和真实传感器仍需按上述顺序验证。
