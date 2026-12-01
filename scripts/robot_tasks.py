#!/usr/bin/env python3
"""在本地终端预览并执行机器人文件下载、推送和清理。"""

import os
import shlex
import subprocess
import sys
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory


SCRIPTS = Path(__file__).resolve().parent
WORKSPACE = SCRIPTS.parent
REMOTE_ROOT = "/home/agi/aimdk-fsc"
CONNECTIONS = {
    "有线（agi@10.0.1.41）": "agi@10.0.1.41",
    "无线（agi@192.168.31.149）": "agi@192.168.31.149",
}
WORKSPACE_EXCLUDES = (
    ".git/",
    ".vscode/",
    ".agents/",
    ".codex/",
    ".aws/",
    "build/",
    "install/",
    "exports/",
    "/data/",
    "/docker/vendor/",
    "/realsense_ws/",
    "log/",
    "/docs/",
    ".venv/",
    "build-humble/",
    "install-humble/",
    "log-humble/",
    ".venv-humble/",
    "prebuilt_*/",
    "__pycache__/",
    "*.pyc",
    "*.md",
    ".pytest_cache/",
    "/src/locomotion_wrapper/",
)


def choose(title, options, back="返回"):
    """显示标题、选项及返回标签。返回所选文本，输入 0 或回车时返回 None。"""
    print(f"\n{title}")
    choices = {str(index): option for index, option in enumerate(options, 1)}
    for number, option in choices.items():
        print(f"  {number}. {option}")
    print(f"  0. {back}")

    while True:
        answer = input(f"请选择 [0-{len(choices)}]：").strip()
        if answer in ("", "0"):
            return None
        if answer in choices:
            return choices[answer]
        print("请输入菜单中的编号。")


def confirm(prompt):
    """显示执行提示，输入 y 或 yes 时返回 True。"""
    return input(f"{prompt} [y/n]：").strip().lower() in ("y", "yes")


def remote_directory_exists(host, path, *, ssh_options=()):
    """在主机上用指定 SSH 选项检查目录。存在返回 True，缺失返回 False，其他错误抛出子进程异常。"""
    quoted_path = shlex.quote(path)
    command = (
        f"if [ -d {quoted_path} ]; then exit 0; "
        f"elif [ -e {quoted_path} ] || [ -L {quoted_path} ]; then "
        f"printf '路径不是目录：%s\\n' {quoted_path} >&2; exit 1; "
        "else exit 3; fi"
    )
    result = subprocess.run(["ssh", *ssh_options, "-n", "--", host, command])
    if result.returncode == 3:
        return False
    result.check_returncode()
    return True


def run_rsync(args, *, preview):
    """按给定路径和选项预览或执行 rsync，失败时抛出子进程异常。"""
    mode = "--dry-run" if preview else "--info=progress2"
    command = ["rsync", "-az", "--itemize-changes", "--human-readable", mode, *args]
    subprocess.run(command, check=True)


def run_downloads(host, scope, folder, trial, *, control_path, preview):
    """通过指定 SSH 控制套接字预览或下载日志和数据。

    folder 为空时选整个 data，trial 为编号或 all。返回首个失败退出码，成功返回 0。
    """
    ssh_options = ssh_reuse_options(control_path)
    remote_shell = shlex.join(["ssh", *ssh_options])
    phases = {"仅日志": ("日志",), "仅数据": ("数据",), "全部下载": ("日志", "数据")}
    operation = "预览" if preview else "下载"
    status = 0
    for section in phases[scope]:
        print(f"\n{section}{operation}", flush=True)
        try:
            if section == "日志":
                if not remote_directory_exists(host, f"{REMOTE_ROOT}/log", ssh_options=ssh_options):
                    print("无日志可下载，机器人 log 目录不存在。")
                    continue
                print(f"{host}:{REMOTE_ROOT}/log/ → {WORKSPACE}/log/", flush=True)
                run_rsync(
                    [
                        "-e", remote_shell, "--checksum", "--relative", "--ignore-missing-args", "--",
                        f"{host}:{REMOTE_ROOT}/./log/", f"{WORKSPACE}/",
                    ],
                    preview=preview,
                )
            else:
                args = [
                    "bash", str(SCRIPTS / "download_collection.sh"),
                    str(WORKSPACE / "data"), host, trial,
                ]
                if folder:
                    args.extend(("--folder", folder))
                if preview:
                    args.append("--dry-run")
                subprocess.run(
                    args, check=True, env={**os.environ, "AIMDK_SSH_CONTROL_PATH": control_path},
                )
        except subprocess.CalledProcessError as error:
            print(f"{section}{operation}失败，退出码 {error.returncode}。", file=sys.stderr)
            status = status or error.returncode
        except OSError as error:
            print(f"{section}{operation}失败：{error}", file=sys.stderr)
            status = status or 1
        else:
            print(f"{section}{operation}完成。")
    return status


def download(host, scope):
    """在所选主机上预览并确认下载。返回退出码，取消时返回 None。"""
    folder = ""
    trial = "all"
    if scope == "仅数据":
        folder = input(
            "输入 data 下的文件夹名称（如 whole_body_imu、teleop、experiments/任务名）"
            " [all 下载全部数据，0 或回车返回]："
        ).strip()
        if folder in ("", "0"):
            return None
        if folder == "all":
            folder = ""
        else:
            trial = input(
                "输入试次编号 YYYYMMDD_HHMMSS[_序号] [all 或回车下载此文件夹，0 取消]："
            ).strip() or "all"
            if trial == "0":
                return None

    with shared_ssh(host) as control_path:
        status = run_downloads(host, scope, folder, trial, control_path=control_path, preview=True)
        if status:
            return status
        if confirm("是否下载？"):
            return run_downloads(host, scope, folder, trial, control_path=control_path, preview=False)
    return None


def ssh_reuse_options(control_path):
    """返回复用指定控制套接字的 SSH 选项，连接不可用时禁止交互式认证。"""
    return ["-S", control_path, "-o", "ControlMaster=no", "-o", "BatchMode=yes"]


@contextmanager
def shared_ssh(host):
    """为所选主机建立文件传输用的 SSH 主连接，提供控制套接字路径并在退出时关闭连接。

    主连接建立失败时抛出子进程异常。
    """
    # Unix socket 路径有长度限制，使用短路径。
    with TemporaryDirectory(prefix="aimdk-ssh-", dir="/tmp") as directory:
        socket = str(Path(directory) / "control")
        subprocess.run(
            ["ssh", "-S", socket, "-o", "ControlPersist=no", "-MNf", "--", host],
            check=True,
        )
        try:
            yield socket
        finally:
            subprocess.run(
                ["ssh", "-S", socket, "-O", "exit", "--", host],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )


def push(host, scope):
    """检查所选推送目标，预览后确认建目录和推送。返回退出码，取消时返回 None。"""
    if scope == "工作区":
        target = REMOTE_ROOT
        options = ["--relative", "--delete", *(f"--exclude={pattern}" for pattern in WORKSPACE_EXCLUDES)]
        sources = [
            f"{WORKSPACE}/overlay/./src/",
            f"{WORKSPACE}/./scripts/",
            f"{WORKSPACE}/./docker/",
            f"{WORKSPACE}/./deploy/deploy_real/",
        ]
    else:
        target = f"{REMOTE_ROOT}/data/trajectories"
        options = ["--checksum"]
        sources = [f"{WORKSPACE}/data/trajectories/"]

    with shared_ssh(host) as control_path:
        ssh_options = ssh_reuse_options(control_path)
        exists = remote_directory_exists(host, target, ssh_options=ssh_options)
        remote_shell = shlex.join(["ssh", *ssh_options])
        args = ["-e", remote_shell, *options, "--", *sources, f"{host}:{target}/"]
        print(f"\n推送预览（只读）    目标 {host}:{target}/", flush=True)
        if not exists:
            print("目标目录不存在，预览按空目录显示。", flush=True)
        run_rsync(args, preview=True)

        prompt = "是否推送？" if exists else "是否创建该目录并推送？"
        if not confirm(prompt):
            return None
        if not exists:
            subprocess.run(
                ["ssh", *ssh_options, "-n", "--", host, f"mkdir -p -- {shlex.quote(target)}"],
                check=True,
            )
        run_rsync(args, preview=False)
    print("推送完成。")
    return 0


def cleanup(host, scope):
    """在所选主机上预览清理范围，确认后执行。成功返回 0，取消时返回 None。"""
    args = [sys.executable, str(SCRIPTS / "robot_cleanup.py"), "--host", host]
    if scope == "全量清理":
        args.append("--all")

    print(f"\n清理预览    {host}:{REMOTE_ROOT}/    {scope}", flush=True)
    subprocess.run(args, check=True)
    print("执行前请停止实验与采集，并核对所需数据和日志的本地备份。")
    if not confirm(f"是否在 {host} 执行{scope}？"):
        return None
    subprocess.run([*args, "--execute"], check=True)
    print("清理完成。")
    return 0


def main():
    """依次选择连接、任务和范围，执行后返回任务退出码。"""
    operations = {
        "下载": (download, ("仅日志", "仅数据", "全部下载")),
        "推送": (push, ("工作区", "轨迹")),
        "清理": (cleanup, ("数据和日志", "全量清理")),
    }
    try:
        while connection := choose("选择机器人连接", CONNECTIONS, back="退出"):
            host = CONNECTIONS[connection]
            while operation := choose(f"选择任务    {connection}", operations):
                handler, scopes = operations[operation]
                scope = choose(f"选择{operation}范围", scopes)
                if scope is not None:
                    status = handler(host, scope)
                    if status is not None:
                        return status
    except EOFError:
        return 0
    except KeyboardInterrupt:
        print("\n已中断。", file=sys.stderr)
        return 130
    except subprocess.CalledProcessError as error:
        print(f"操作失败，退出码 {error.returncode}。", file=sys.stderr)
        return error.returncode
    except OSError as error:
        print(f"操作失败：{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
