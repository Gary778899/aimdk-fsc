#!/usr/bin/env bash
# 在 Humble 容器中 source 本文件以配置当前 Bash 的环境。

# 在当前 Bash 中加载 Humble、AimDK 和工作区 Python 依赖，加载失败时返回非零。
load_aimdk_python_env() {
    local project_root package_dir underlay_install
    project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)" || return
    package_dir="$project_root/build/cpgtelecon-python"
    underlay_install="${AIMDK_UNDERLAY_INSTALL:-/home/agi/aimdk/install}"

    if [[ ! -d "$package_dir" ]]; then
        printf '未找到工作区 Python 依赖目录 %s，请运行 bash %q install 或 setup。\n' \
            "$package_dir" "$project_root/scripts/setup_cpgtelecon_runtime.sh" >&2
        return 1
    fi
    if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
        printf '当前 ROS 发行版为 %s，请在 Humble 容器终端加载。\n' "$ROS_DISTRO" >&2
        return 1
    fi

    source /opt/ros/humble/setup.bash || return
    source "$underlay_install/setup.bash" || return
    export PYTHONPATH="$package_dir${PYTHONPATH:+:$PYTHONPATH}"
}

load_aimdk_python_env
