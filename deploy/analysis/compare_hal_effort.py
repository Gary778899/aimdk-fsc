#!/usr/bin/env python3
"""按关节名和源时间对照 MCAP 中的 HAL 手臂反馈与命令 effort 原始字段。"""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy_real" / "x2_mob_net"))
from inspect_bag import Timeline, locate, to_ns


@dataclass
class JointSamples:
    """索引单轴原始值，保留重复源时间及无效字段计数。"""

    values: dict = field(default_factory=dict)
    duplicates: set = field(default_factory=set)
    counts: Counter = field(default_factory=Counter)

    def add(self, stamp, value):
        """记录源时间 stamp 和原始字段 value，标记不可唯一配对的时间。"""
        self.counts["observations"] += 1
        self.counts["nonfinite_values"] += not math.isfinite(value)
        if stamp <= 0:
            self.counts["nonpositive_source_stamps"] += 1
            return
        if stamp in self.values:
            self.duplicates.add(stamp)
            self.counts["duplicate_observations"] += 1
        else:
            self.values[stamp] = value

    def usable(self):
        """返回源时间为正、键唯一且字段有限的样本映射。"""
        return {
            stamp: value for stamp, value in self.values.items()
            if stamp not in self.duplicates and math.isfinite(value)
        }

    def report(self, usable):
        """返回观测计数与覆盖范围，usable 为可配对样本映射。"""
        return {
            "observations": self.counts["observations"],
            "nonpositive_source_stamps": self.counts["nonpositive_source_stamps"],
            "nonfinite_values": self.counts["nonfinite_values"],
            "duplicate_observations": self.counts["duplicate_observations"],
            "duplicate_source_stamps": len(self.duplicates),
            "usable_samples": len(usable),
            "first_usable_source_ns": min(usable, default=None),
            "last_usable_source_ns": max(usable, default=None),
        }


@dataclass
class JointStream:
    """累计一个 HAL 话题的消息时序及按名索引的关节字段。"""

    registered: bool = False
    joints: dict = field(default_factory=dict)
    source: Timeline = field(default_factory=Timeline)
    receive: Timeline = field(default_factory=Timeline)
    counts: Counter = field(default_factory=Counter)

    def add(self, message, receive_ns, field_name):
        """记录消息中名为 field_name 的原始关节字段和 bag 时间 receive_ns。"""
        stamp = to_ns(message.header.stamp)
        self.receive.add(receive_ns)
        self.counts["nonpositive_source_messages"] += stamp <= 0
        if stamp > 0:
            self.source.add(stamp)
        names = [joint.name for joint in message.joints if joint.name]
        self.counts["duplicate_joint_name_messages"] += len(set(names)) != len(names)
        for joint in message.joints:
            if joint.name:
                self.joints.setdefault(joint.name, JointSamples()).add(stamp, getattr(joint, field_name))
            else:
                self.counts["unnamed_joint_observations"] += 1

    def report(self):
        """返回话题覆盖、源时间和 bag 接收时间统计。"""
        return {
            "registered": self.registered,
            "message_count": self.receive.count,
            "nonpositive_source_messages": self.counts["nonpositive_source_messages"],
            "duplicate_joint_name_messages": self.counts["duplicate_joint_name_messages"],
            "unnamed_joint_observations": self.counts["unnamed_joint_observations"],
            "positive_header_stamp": self.source.report(),
            "bag_receive_time": self.receive.report(),
        }


def read_joint_streams(source, roles, field_name):
    """只读扫描 source 的 roles 话题，提取 field_name 并返回 bag 路径和各话题数据。

    roles 将完整话题名映射到 state 或 command。遇到消息类型不匹配时抛出 ValueError。
    """
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    bag, _, _, _ = locate(source)
    streams = {topic: JointStream() for topic in roles}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    try:
        message_types = {}
        for item in reader.get_all_topics_and_types():
            if item.name not in roles:
                continue
            kind = "JointStateArray" if roles[item.name] == "state" else "JointCommandArray"
            expected = f"aimdk_msgs/msg/{kind}"
            if item.type != expected:
                raise ValueError(f"{item.name} 消息类型为 {item.type}，期望 {expected}")
            message_types[item.name] = get_message(item.type)
            streams[item.name].registered = True
        if message_types:
            reader.set_filter(StorageFilter(topics=list(message_types)))
            while reader.has_next():
                topic, data, receive_ns = reader.read_next()
                message = deserialize_message(data, message_types[topic])
                streams[topic].add(message, receive_ns, field_name)
    finally:
        if hasattr(reader, "close"):
            reader.close()
    return bag, streams


def nearest_stamp(stamps, reference_ns, window_ns):
    """在有序 stamps 内查找窗口中的唯一最近时间，返回时间和窗口内候选数。

    window_ns 为 None 时查看整个范围。未命中或最近时间等距时，时间返回 None。
    """
    start = bisect_left(stamps, reference_ns - window_ns) if window_ns is not None else 0
    stop = bisect_right(stamps, reference_ns + window_ns, lo=start) if window_ns is not None else len(stamps)
    if start == stop:
        return None, 0
    split = bisect_left(stamps, reference_ns, lo=start, hi=stop)
    if split == start:
        return stamps[split], stop - start
    if split == stop:
        return stamps[split - 1], stop - start
    left, right = stamps[split - 1], stamps[split]
    before, after = reference_ns - left, right - reference_ns
    if before == after:
        return None, stop - start
    return (left if before < after else right), stop - start


def series(values):
    """返回数值序列的样本数、范围、均值及最大绝对值，空序列用 null 表示。"""
    return {
        "count": len(values),
        "min": min(values, default=None),
        "max": max(values, default=None),
        "mean": math.fsum(values) / len(values) if values else None,
        "max_abs": max(map(abs, values), default=None),
    }


def nearest_timing(state, command):
    """查看最近命令源时间的方向和距离，仅用于检查时基和选择显式偏移。"""
    stamps = sorted(command)
    deltas = []
    ties = outside = 0
    for state_ns in state:
        nearest, _ = nearest_stamp(stamps, state_ns, None)
        if stamps:
            outside += not (stamps[0] <= state_ns <= stamps[-1])
            if nearest is None:
                ties += 1
            else:
                deltas.append(state_ns - nearest)
    return {
        "state_samples": len(state),
        "command_samples": len(command),
        "state_outside_command_source_extent": outside,
        "equidistant_state_samples": ties,
        "state_minus_nearest_command_source_ns": {
            **series(deltas),
            "median": median(deltas) if deltas else None,
        },
    }


def pair_effort(state, command, offset_ns, window_ns):
    """以 state 为锚对照 command，应用指定偏移和窗口并汇总样本差。

    两侧数据以正源时间为键。多个状态共享同一命令候选时，剔除冲突的配对。
    """
    command_stamps = sorted(command) if window_ns else ()
    proposals = defaultdict(list)
    counts = Counter()
    for state_ns in state:
        reference_ns = state_ns - offset_ns
        if window_ns:
            command_ns, candidates = nearest_stamp(command_stamps, reference_ns, window_ns)
        else:
            command_ns = reference_ns if reference_ns in command else None
            candidates = int(command_ns is not None)
        counts["state_with_multiple_candidates"] += candidates > 1
        if command_ns is None:
            counts["state_with_equidistant_candidates" if candidates else "state_without_candidate"] += 1
        else:
            proposals[command_ns].append(state_ns)

    source_deltas, effort_deltas = [], []
    paired_state, paired_command = [], []
    for command_ns, proposed_state in proposals.items():
        if len(proposed_state) > 1:
            counts["state_with_command_conflict"] += len(proposed_state)
            continue
        state_ns = proposed_state[0]
        source_deltas.append(state_ns - command_ns)
        paired_state.append(state[state_ns])
        paired_command.append(command[command_ns])
        effort_deltas.append(state[state_ns] - command[command_ns])

    matched = len(source_deltas)
    return {
        "matched_samples": matched,
        "state_coverage": matched / len(state) if state else None,
        "command_coverage": matched / len(command) if command else None,
        "state_without_candidate": counts["state_without_candidate"],
        "state_with_multiple_candidates": counts["state_with_multiple_candidates"],
        "state_with_equidistant_candidates": counts["state_with_equidistant_candidates"],
        "state_with_command_conflict": counts["state_with_command_conflict"],
        "state_minus_command_source_ns": series(source_deltas),
        "state_minus_offset_minus_command_source_ns": series([delta - offset_ns for delta in source_deltas]),
        "state_effort_nm": series(paired_state),
        "command_effort_nm": series(paired_command),
        "state_minus_command_effort_nm": series(effort_deltas),
        "effort_exactly_equal_count": sum(delta == 0.0 for delta in effort_deltas),
    }


def compare(source, offset_ns, window_ns):
    """读取 source 中的两路手臂数据，返回精确对账及可选偏移对照报告。"""
    state_topic, command_topic = (f"/aima/hal/joint/arm/{role}" for role in ("state", "command"))
    bag, streams = read_joint_streams(source, {state_topic: "state", command_topic: "command"}, "effort")
    state_joints, command_joints = streams[state_topic].joints, streams[command_topic].joints
    joints = {}
    for name in sorted(state_joints.keys() | command_joints.keys()):
        state_samples = state_joints.get(name, JointSamples())
        command_samples = command_joints.get(name, JointSamples())
        state, command = state_samples.usable(), command_samples.usable()
        result = {
            "state": state_samples.report(state),
            "command": command_samples.report(command),
            "exact": pair_effort(state, command, 0, 0),
            "nearest_source_timing_diagnostic": nearest_timing(state, command),
        }
        if offset_ns or window_ns:
            result["offset_window"] = pair_effort(state, command, offset_ns, window_ns)
        joints[name] = result
    return {
        "schema_version": 1,
        "bag": str(bag),
        "source_time_basis": "header.stamp_ns",
        "offset_definition": "state_source_ns - command_source_ns",
        "field_unit": "N·m",
        "feedback_effort_origin": "unconfirmed",
        "matching": {
            "exact": {"offset_ns": 0, "window_ns": 0},
            "offset_window": {"offset_ns": offset_ns, "window_ns": window_ns} if offset_ns or window_ns else None,
        },
        "topics": {topic: stream.report() for topic, stream in streams.items()},
        "joints": joints,
    }


def main():
    """解析 MCAP 路径和可选纳秒偏移，写入新 JSON 文件并返回退出码。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="MCAP 文件、bag 目录或采集会话目录")
    parser.add_argument("--output", required=True, type=Path, help="新报告 JSON 路径")
    parser.add_argument("--offset-ns", type=int, default=0, help="期望的状态源时间减命令源时间，单位 ns")
    parser.add_argument("--window-ns", type=int, default=0, help="允许偏离指定偏移的最大绝对时间，单位 ns")
    args = parser.parse_args()
    if args.window_ns < 0:
        parser.error("--window-ns 须为非负整数")
    try:
        report = compare(args.bag.resolve(), args.offset_ns, args.window_ns)
        content = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as file:
            file.write(content)
    except (ImportError, OSError, ValueError, RuntimeError, KeyError) as error:
        parser.exit(1, f"HAL effort 对账失败：{error}\n")
    matched = sum(joint["exact"]["matched_samples"] for joint in report["joints"].values())
    print(f"精确配对 {matched} 个关节样本，报告位于 {args.output}")
    return 0 if matched or any(
        joint.get("offset_window", {}).get("matched_samples") for joint in report["joints"].values()
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())
