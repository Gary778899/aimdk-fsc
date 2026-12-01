#!/usr/bin/env python3
"""使用板端现有 ROS 2 环境被动录制 X2 MOB-Net 实验所需话题。"""

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path


DEFAULT_TOPICS = (
    "/aima/hal/joint/arm/state",
    "/aima/hal/joint/waist/state",
    "/aima/hal/joint/leg/state",
    "/aima/hal/joint/head/state",
    "/aima/hal/joint/arm/command",
    "/aima/hal/joint/waist/command",
    "/aima/hal/joint/leg/command",
    "/aima/hal/joint/head/command",
    "/aima/hal/imu/torso/state",
    "/aima/hal/imu/chest/state",
    "/aima/mc/common/state",
)


def save_session(output, session):
    """将会话字典写入 output 下的 session.json，原子替换上一次状态。"""
    temp = output / "session.json.tmp"
    temp.write_text(json.dumps(session, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(output / "session.json")


def record(args):
    """在 args.output 下启动 MCAP 录制，收尾后保存会话状态并返回退出码。"""
    output = args.output.resolve()
    output.mkdir(parents=True)
    raw = output / "raw"
    topics = list(dict.fromkeys((*DEFAULT_TOPICS, *args.topic)))
    command = ["ros2", "bag", "record", "--storage", "mcap", "-o", str(raw)]
    if args.qos_overrides is not None:
        qos_path = output / "qos_overrides.yaml"
        shutil.copyfile(args.qos_overrides, qos_path)
        command.extend(["--qos-profile-overrides-path", str(qos_path)])
    # Humble 的 rosbag2 支持位置参数，Kilted 也可解析该格式。
    command.extend(topics)

    session = {
        "schema_version": 1,
        "label": args.label,
        "robot_model": args.robot_model,
        "firmware": args.firmware,
        "sdk_version": args.sdk_version,
        "notes": args.notes,
        "storage_format": "mcap",
        "bag": "raw",
        "topics": topics,
        "recorder_command": command,
        "ros_environment": {
            name: os.environ.get(name)
            for name in ("ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY",
                         "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS")
        },
        "requested_duration_s": args.duration,
        "started_system_time_ns": time.time_ns(),
        "status": "recording",
    }
    save_session(output, session)
    print(f"录制会话 {output}，按 Ctrl+C 结束并写入 MCAP 元数据。", flush=True)

    stop_reason = None
    process = None

    def stop(signum, _frame):
        """接收结束信号 signum，通知独立进程组中的录包进程写完数据。"""
        nonlocal stop_reason
        if stop_reason is None:
            stop_reason = signal.Signals(signum).name
            if process is not None:
                process.send_signal(signal.SIGINT)

    previous_handlers = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    returncode = None
    error = None
    try:
        process = subprocess.Popen(command, start_new_session=True)
        if stop_reason is not None:
            process.send_signal(signal.SIGINT)
        try:
            returncode = process.wait(timeout=args.duration)
        except subprocess.TimeoutExpired:
            stop_reason = stop_reason or "duration"
            process.send_signal(signal.SIGINT)
            returncode = process.wait()
    except OSError as exc:
        error = str(exc)
    finally:
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)

    has_metadata = (raw / "metadata.yaml").is_file()
    finalized = has_metadata and (
        returncode == 0 or (stop_reason is not None and returncode in {-signal.SIGINT, 130})
    )
    session.update(
        status="finalized" if finalized else "failed",
        ended_system_time_ns=time.time_ns(),
        recorder_returncode=returncode,
        stop_reason=stop_reason,
        bag_metadata_present=has_metadata,
        error=error,
    )
    save_session(output, session)
    if not finalized:
        print(f"录制未正常收尾，请检查 {output / 'session.json'}。{error or ''}", file=sys.stderr)
    return 0 if finalized else 1


def main():
    """校验录制参数、继承调用终端的 ROS 环境并返回进程退出码。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", "-o", type=Path, required=True, help="新试次目录")
    parser.add_argument("--label", required=True, help="工况或试次标签")
    parser.add_argument("--robot-model", default="x2-ultra", help="实机型号")
    parser.add_argument("--firmware", help="实机固件版本")
    parser.add_argument("--sdk-version", help="板端 AimDK 版本")
    parser.add_argument("--notes", help="运动、载荷、F/T 参考点等现场记录")
    parser.add_argument("--topic", action="append", default=[], help="附加的绝对话题名，可重复")
    parser.add_argument("--qos-overrides", type=Path, help="rosbag2 QoS 覆盖 YAML")
    parser.add_argument("--duration", type=float, help="自启动录包进程起的墙钟秒数")
    args = parser.parse_args()
    if any(not name.startswith("/") or name == "/" for name in args.topic):
        parser.error("--topic 需要绝对 ROS 话题名")
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration 需要正的有限秒数")
    if args.qos_overrides is not None and not args.qos_overrides.is_file():
        parser.error("QoS 覆盖文件不存在")
    try:
        return record(args)
    except OSError as exc:
        parser.exit(1, f"无法创建或写入录制会话：{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
