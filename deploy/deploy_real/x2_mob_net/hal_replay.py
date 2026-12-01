#!/usr/bin/env python3
"""从 X2 HAL 原始 MCAP 导出源时间对齐的状态、指令和时序报告。"""

from __future__ import annotations

import argparse
import csv
import json
import math
from bisect import bisect_right
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from statistics import median


GROUPS = ("arm", "leg", "waist", "head")
REQUIRED = tuple(f"{group}_state" for group in GROUPS)
CONFIG = Path(__file__).resolve().parent / "models" / "hal_joints.json"
TIMING_FIELDS = ("source_ns", "receive_ns", "age_ns", "meas_ns", "sequence", "frame_id")
JOINT_FIELDS = {
    "JointStateArray": ("position", "velocity", "effort", "error_code"),
    "JointCommandArray": ("position", "velocity", "effort", "stiffness", "damping"),
}
IMU_FIELDS = (("orientation", "xyzw"), ("angular_velocity", "xyz"), ("linear_acceleration", "xyz"))


@dataclass(frozen=True)
class Frame:
    """保存帧的时间、原始字段和连续性编号。"""

    receive_ns: int
    meas_ns: int | None
    sequence: int | None
    frame_id: str
    continuity: int
    values: tuple[float | int, ...]


@dataclass
class Stream:
    """保存一组话题的声明、源时间数组、数据和异常计数。"""

    topic: str
    message_type: str
    columns: tuple[str, ...]
    names: tuple[str, ...] = ()
    registered: bool = False
    times: list[int] = field(default_factory=list)
    frames: list[Frame] = field(default_factory=list)
    counts: Counter = field(default_factory=Counter)
    continuity: int = 0
    last_seen_source_ns: int = 0


def stream_specs(config):
    """读取交付模型的 HAL 分组，返回带列顺序和 ROS 类型的流声明。"""
    mapping = json.loads(config.read_text(encoding="utf-8"))["groups"]
    streams = {}
    for group in GROUPS:
        names = tuple(mapping[group])
        for role, kind in (("state", "JointStateArray"), ("command", "JointCommandArray")):
            fields = tuple(f"{name}_{key}" for name in names for key in JOINT_FIELDS[kind])
            if role == "state":
                fields = ("domain_error_state", *fields)
            streams[f"{group}_{role}"] = Stream(f"/aima/hal/joint/{group}/{role}",
                                                f"aimdk_msgs/msg/{kind}", fields, names)
    for part in ("chest", "torso"):
        fields = tuple(f"{key}_{axis}" for key, axes in IMU_FIELDS for axis in axes)
        streams[f"imu_{part}"] = Stream(f"/aima/hal/imu/{part}/state", "sensor_msgs/msg/Imu", fields)
    return streams


def stamp_ns(stamp):
    """将 ROS 时间转换为整数纳秒。"""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def frame_values(stream, message):
    """按声明列提取原始值，关节名称或数量不符时返回空值。"""
    if not stream.names:
        return tuple(getattr(getattr(message, key), axis) for key, axes in IMU_FIELDS for axis in axes)
    joints = {joint.name: joint for joint in message.joints}
    if len(message.joints) != len(stream.names) or set(joints) != set(stream.names):
        return None
    kind = stream.message_type.rsplit("/", 1)[-1]
    values = tuple(getattr(joints[name], key) for name in stream.names for key in JOINT_FIELDS[kind])
    if kind == "JointStateArray":
        return (message.state.value, *values)
    return values


def read_frame(stream, message, receive_ns, max_gap_ns):
    """检查源时间和数值，保留合格帧，并在时序或字段断点处分段。"""
    stream.counts["read"] += 1
    header = message.header
    source_ns = stamp_ns(header.stamp)
    if source_ns <= 0:
        stream.counts["nonpositive_source_stamp"] += 1
    elif source_ns <= stream.last_seen_source_ns:
        error = "duplicate_source_stamp" if source_ns == stream.last_seen_source_ns else "backward_source_stamp"
        stream.counts[error] += 1
    else:
        stream.last_seen_source_ns = source_ns
        values = frame_values(stream, message)
        if values is None:
            error = "unexpected_joint_names"
        elif not all(math.isfinite(value) for value in values):
            error = "nonfinite_payload"
        elif stream.message_type == "sensor_msgs/msg/Imu" and not any(values[:4]):
            error = "zero_orientation_quaternion"
        else:
            sequence = getattr(header, "sequence", None)
            meas_ns = stamp_ns(header.meas_stamp) if stream.names else None
            if stream.times and source_ns - stream.times[-1] > max_gap_ns:
                stream.continuity += 1
            stream.times.append(source_ns)
            stream.frames.append(Frame(receive_ns, meas_ns, sequence, header.frame_id, stream.continuity, values))
            return
        stream.counts[error] += 1
    stream.continuity += 1


def read_mcap(source, streams, max_gap_ns, *, reader="ros"):
    """使用指定 reader 解码选定话题并填充各组数据，返回 MCAP 中其他话题名。"""
    if reader == "embedded":
        return read_embedded_mcap(source, streams, max_gap_ns)

    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(source), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    metadata = {item.name: item for item in reader.get_all_topics_and_types()}
    selected = {}
    for stream in streams.values():
        if stream.topic in metadata:
            item = metadata[stream.topic]
            if item.type != stream.message_type:
                raise ValueError(f"{stream.topic} 消息类型为 {item.type}，期望 {stream.message_type}")
            stream.registered = True
            selected[stream.topic] = (stream, get_message(item.type))
    if selected:
        reader.set_filter(StorageFilter(topics=list(selected)))
        while reader.has_next():
            topic, data, receive_ns = reader.read_next()
            stream, message_class = selected[topic]
            read_frame(stream, deserialize_message(data, message_class), receive_ns, max_gap_ns)
    return sorted(metadata.keys() - selected.keys())


def read_embedded_mcap(source, streams, max_gap_ns):
    """按嵌入的 ROS 2 消息定义读取选定话题，保留解码异常和断点。"""
    from embedded_mcap import iter_messages

    selected = {stream.topic: stream for stream in streams.values()}
    ignored = set()
    for topic, kind, receive_ns, message, error in iter_messages(source, selected):
        stream = selected.get(topic)
        if stream is None:
            ignored.add(topic)
            continue
        stream.registered = True
        if kind and kind != stream.message_type:
            raise ValueError(f"{topic} 消息类型为 {kind}，期望 {stream.message_type}")
        if error is not None:
            stream.counts.update(("read", "decode_error"))
            stream.continuity += 1
            continue
        read_frame(stream, message, receive_ns, max_gap_ns)
    return sorted(ignored)


def stream_summary(stream, max_gap_ns):
    """统计可用源时间、时间缺口和原始序号变化，返回单话题报告。"""
    times = stream.times
    gaps = [end - start for start, end in zip(times, times[1:])]
    cadence = median(gaps) if gaps else None
    sequence_steps = Counter(
        (second.sequence - first.sequence) % (2**32)
        for first, second in zip(stream.frames, stream.frames[1:])
        if first.sequence is not None
    )
    return {
        "topic": stream.topic,
        "message_type": stream.message_type,
        "registered": stream.registered,
        "joint_names": list(stream.names),
        "read_frames": stream.counts["read"],
        "usable_frames": len(times),
        "unusable_frames_by_reason": {key: count for key, count in stream.counts.items() if key != "read"},
        "first_source_ns": times[0] if times else None,
        "last_source_ns": times[-1] if times else None,
        "median_interval_ns": cadence,
        "max_interval_ns": max(gaps, default=None),
        "intervals_over_1_5_median": sum(gap > 1.5 * cadence for gap in gaps),
        "intervals_over_max_gap": sum(gap > max_gap_ns for gap in gaps),
        "sequence_step_counts": {str(step): count for step, count in sorted(sequence_steps.items())},
        "nonzero_meas_stamp_frames": sum(bool(frame.meas_ns) for frame in stream.frames),
    }


def match_frame(stream, source_ns, max_age_ns):
    """用源时间选择最近的不晚于锚点的帧，返回 CSV 字段及连续性编号。"""
    index = bisect_right(stream.times, source_ns) - 1
    if index < 0:
        return (None,) * (len(TIMING_FIELDS) + len(stream.columns)), None
    matched_ns = stream.times[index]
    frame = stream.frames[index]
    age_ns = source_ns - matched_ns
    timing = (matched_ns, frame.receive_ns, age_ns, frame.meas_ns, frame.sequence, frame.frame_id)
    if age_ns > max_age_ns:
        return timing + (None,) * len(stream.columns), None
    return (*timing, *frame.values), frame.continuity


def export_alignment(path, streams, max_age_ns):
    """以臂反馈为锚点导出匹配行，返回完整状态片段和配对统计。"""
    selected = {key: stream for key, stream in streams.items() if key in REQUIRED or stream.registered}
    columns = [f"{key}_{name}" for key, stream in selected.items() for name in (*TIMING_FIELDS, *stream.columns)]
    pairs = {key: {"matched": 0, "stale": 0, "no_prior_frame": 0,
                   "max_prior_age_ns": None, "max_matched_age_ns": None,
                   "matched_receive_after_reference": 0} for key in selected}
    segments = []
    previous = None
    with path.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("segment_id", "missing_or_stale_state", *columns))
        anchor = streams["arm_state"]
        for source_ns, anchor_frame in zip(anchor.times, anchor.frames, strict=True):
            row, missing, continuity = [], [], []
            for key, stream in selected.items():
                fields, stream_continuity = match_frame(stream, source_ns, max_age_ns)
                row.extend(fields)
                _, receive_ns, age, *_ = fields
                stats = pairs[key]
                if age is None:
                    stats["no_prior_frame"] += 1
                else:
                    stats["max_prior_age_ns"] = max(age, stats["max_prior_age_ns"] or 0)
                    if stream_continuity is None:
                        stats["stale"] += 1
                    else:
                        stats["matched"] += 1
                        stats["max_matched_age_ns"] = max(age, stats["max_matched_age_ns"] or 0)
                        stats["matched_receive_after_reference"] += receive_ns > anchor_frame.receive_ns
                if key in REQUIRED:
                    continuity.append(stream_continuity)
                    if stream_continuity is None:
                        missing.append(key)
            if missing:
                previous = None
                writer.writerow((None, ",".join(missing), *row))
                continue
            if previous != continuity:
                segments.append({"id": len(segments), "start_source_ns": source_ns, "frames": 0})
            previous = continuity
            segment = segments[-1]
            segment["end_source_ns"] = source_ns
            segment["frames"] += 1
            writer.writerow((segment["id"], "", *row))
    return segments, pairs


def replay(source, output, joint_config, max_age_ns, max_gap_ns, *, reader="ros"):
    """用指定 reader 生成对齐 CSV 和时序报告，保留原始 MCAP 和录制目录。"""
    if output.exists() or (source.is_dir() and output.is_relative_to(source)):
        raise ValueError("输出须为录制目录之外的新目录")
    streams = stream_specs(joint_config)
    ignored = read_mcap(source, streams, max_gap_ns, reader=reader)
    output.mkdir(parents=True)
    segments, pairs = export_alignment(output / "aligned.csv", streams, max_age_ns)
    report = {
        "source": str(source),
        "joint_config": str(joint_config),
        "reference_topic": streams["arm_state"].topic,
        "time_basis": "header.stamp",
        "pairing_method": "latest_source_stamp_at_or_before_reference",
        "source_stamp_policy": "positive_and_strictly_increasing_in_bag_order_per_topic",
        "complete_state_streams": list(REQUIRED),
        "max_pairing_age_ns": max_age_ns,
        "max_continuous_source_gap_ns": max_gap_ns,
        "feedback_effort": "uncalibrated_raw_hal_feedback",
        "command_effort": "raw_hal_command_field",
        "ignored_topics": ignored,
        "streams": {key: stream_summary(stream, max_gap_ns) for key, stream in streams.items()},
        "pairs": pairs,
        "aligned_rows": len(streams["arm_state"].times),
        "complete_state_rows": sum(segment["frames"] for segment in segments),
        "continuous_state_segments": segments,
    }
    (output / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


def main():
    """解析输入、输出和时间阈值，运行只读回放并打印完整行数。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mcap", type=Path, help="原始 MCAP 文件或 rosbag2 目录")
    parser.add_argument("--out", required=True, type=Path, help="录制目录之外的新输出目录")
    parser.add_argument("--joint-config", type=Path, default=CONFIG, help="交付模型 HAL 关节分组配置")
    parser.add_argument("--max-age-ms", type=float, default=15, help="配对允许的最大源时间差，默认 15 ms")
    parser.add_argument("--max-gap-ms", type=float, default=10, help="连续片段允许的最大组内间隔，默认 10 ms")
    parser.add_argument("--reader", choices=("ros", "embedded"), default="ros",
                        help="使用已安装 ROS 消息或 MCAP 内嵌定义解码")
    args = parser.parse_args()
    thresholds = (args.max_age_ms * 1e6, args.max_gap_ms * 1e6)
    if any(not math.isfinite(value) or value < 1 for value in thresholds):
        parser.error("时间阈值须至少为 1 ns，且为有限数")
    max_age_ns, max_gap_ns = map(round, thresholds)
    try:
        report = replay(args.mcap.resolve(), args.out.resolve(), args.joint_config.resolve(),
                        max_age_ns, max_gap_ns, reader=args.reader)
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(f"对齐 {report['aligned_rows']} 行，完整关节状态 {report['complete_state_rows']} 行，输出到 {args.out}")


if __name__ == "__main__":
    main()
