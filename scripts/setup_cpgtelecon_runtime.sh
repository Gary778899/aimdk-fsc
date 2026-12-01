#!/usr/bin/env bash
# 在 PC2 的 ARM64 Humble 容器内准备并核验 CPGTeleCon 的 CPU 推理环境。
set -eo pipefail

case "${1:-setup}" in
    -h|--help)
        echo '用法：bash scripts/setup_cpgtelecon_runtime.sh [setup|download|install|check]'
        echo 'setup（默认）下载 wheel、从缓存安装并检查。download 只下载。'
        echo 'install 从已有 wheel 离线安装并检查。check 复检已有环境。'
        echo '使用容器 /usr/bin/python3，依赖安装到 build/cpgtelecon-python/。'
        echo 'wheel 缓存在 build/cpgtelecon-wheelhouse/。'
        exit 0 ;;
    setup|download|install|check) mode="${1:-setup}" ;;
    *) echo '参数无效，见 --help。' >&2; exit 2 ;;
esac
if [[ $# -gt 1 ]]; then
    echo '请提供一个操作，见 --help。' >&2
    exit 2
fi

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
deploy_root="$project_root/deploy/deploy_real"
container_python=/usr/bin/python3
wheel_dir="$project_root/build/cpgtelecon-wheelhouse"
package_dir="$project_root/build/cpgtelecon-python"
underlay_install="${AIMDK_UNDERLAY_INSTALL:-/home/agi/aimdk/install}"
requirements=("onnxruntime==1.22.1" "numpy==1.26.4" "PyYAML==6.0.2")

"$container_python" - <<'PY'
import platform
import sys

if platform.machine() != "aarch64" or sys.implementation.name != "cpython" or sys.version_info[:2] != (3, 10):
    raise SystemExit(f"需要 PC2 ARM64 Humble 容器的 CPython 3.10，当前为 {platform.machine()} {sys.version.split()[0]}")
print(f"容器 Python {sys.version.split()[0]}，架构 {platform.machine()}", flush=True)
PY

if [[ "$mode" == setup || "$mode" == download ]]; then
    mkdir -p -- "$wheel_dir"
    "$container_python" -m pip --disable-pip-version-check download --only-binary=:all: \
        --dest "$wheel_dir" "${requirements[@]}"
    printf 'wheel 缓存 %s\n' "$wheel_dir"
fi
if [[ "$mode" == download ]]; then
    exit 0
fi

if [[ "$mode" == setup || "$mode" == install ]]; then
    # 将完整依赖写入工作区，复用容器的解释器和 ROS 安装。
    "$container_python" -m pip --disable-pip-version-check install --ignore-installed --upgrade \
        --target "$package_dir" --no-index --find-links "$wheel_dir" \
        --only-binary=:all: "${requirements[@]}"
fi
if [[ ! -d "$package_dir" ]]; then
    echo '未找到工作区推理依赖，请先运行 setup 或 install。' >&2
    exit 1
fi

if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
    echo '请在 Humble 容器终端核验。' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source "$underlay_install/setup.bash"
export PYTHONPATH="$package_dir${PYTHONPATH:+:$PYTHONPATH}"
(cd -- "$deploy_root" && sha256sum --strict -c SHA256SUMS)

"$container_python" - "$deploy_root/cpgtelecon" "$package_dir" <<'PY'
from pathlib import Path
import sys

from aimdk_msgs.msg import JointCommandArray, JointStateArray
from aimdk_msgs.srv import GetSystemState
import numpy as np
import onnxruntime as ort
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
import yaml

assets = Path(sys.argv[1])
package_dir = Path(sys.argv[2]).resolve()
for module in (ort, np, yaml):
    if not Path(module.__file__).resolve().is_relative_to(package_dir):
        raise SystemExit(f"{module.__name__} 从 {module.__file__} 导入，预期目录为 {package_dir}")

sys.path.insert(0, str(assets))
from cpgtelecon import CPGTeleCon
from infer_stand import load_arm_reference

serialize_message(JointStateArray())
serialize_message(JointCommandArray())
serialize_message(GetSystemState.Request())
serialize_message(Imu())
print("AimDK HAL 反馈、关节命令、系统状态请求及 Imu 序列化通过")

policy = CPGTeleCon(assets / "rl/cpgtelecon_config.yaml")
arm_reference = load_arm_reference(assets / "arm_reference.yaml", policy.joint_names[-8:])
if policy.session.get_providers() != ["CPUExecutionProvider"] or policy.history.shape != (10, 85):
    raise SystemExit("策略应使用 CPUExecutionProvider 和 10×85 观测栈")
velocity = np.zeros_like(policy.q0)
for _ in range(2):
    target = policy.step(policy.q0, velocity, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), arm_reference)
    if any(value.shape != (14,) or not np.isfinite(value).all() for value in (policy.raw_action, target)):
        raise SystemExit("原始动作或目标角须为 14 个有限值")

print(f"通过 | ONNX Runtime {ort.__version__} | NumPy {np.__version__} | PyYAML {yaml.__version__}")
print(f"CPUExecutionProvider 已运行原厂策略，连续两拍 14 轴目标角有限 | Python {sys.executable}")
PY

printf '加载 Humble 和 AimDK 后，在推理终端执行：\nexport PYTHONPATH=%q${PYTHONPATH:+:$PYTHONPATH}\n' "$package_dir"
