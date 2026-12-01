#!/usr/bin/env python3
"""离线读取 X2 MCAP，检查话题覆盖、接收/源时间与关节、IMU、F/T 数据。"""

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Timeline:
    """累计单种时间戳的覆盖、间隔和顺序统计，时间原值为 ns。"""

    count: int = 0
    zero: int = 0
    first: int | None = None
    last: int | None = None
    equal: int = 0
    backward: int = 0
    max_gap_ns: int = 0

    def add(self, ns, ignore_zero=False):
        """累计 ns 及相邻间隔，按 ignore_zero 选择是否把零值纳入间隔。"""
        self.zero += ns == 0
        if ignore_zero and ns == 0:
            return
        if self.last is None:
            self.first = ns
        else:
            gap = ns - self.last
            self.equal += gap == 0
            self.backward += gap < 0
            self.max_gap_ns = max(self.max_gap_ns, gap)
        self.last = ns
        self.count += 1

    def report(self):
        """返回有效时间点的首尾、平均采样率及顺序异常计数。"""
        span_ns = self.last - self.first if self.count else 0
        return {
            "count": self.count,
            "zero_count": self.zero,
            "first_ns": self.first,
            "last_ns": self.last,
            "mean_rate_hz": (self.count - 1) * 1e9 / span_ns if span_ns > 0 else None,
            "equal_adjacent_count": self.equal,
            "backward_adjacent_count": self.backward,
            "max_gap_ns": self.max_gap_ns if self.count > 1 else None,
        }


def to_ns(stamp):
    """将 ROS Time stamp 转换为整数纳秒。"""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def vector3(vector):
    """从 ROS Vector3 提取 x、y、z。"""
    return vector.x, vector.y, vector.z


class TopicStats:
    """保留每条话题的接收时序、源时序和已知类型的内容统计。"""

    def __init__(self, message_type):
        """按 ROS 完整消息类型名 message_type 初始化空计数和范围。"""
        self.message_type = message_type
        self.receive = Timeline()
        self.source = Timeline()
        self.measurement = Timeline()
        self.frames = set()
        self.decoded = 0
        self.decode_errors = 0
        self.decode_error = None
        self.offset_count = 0
        self.offset_sum = 0
        self.offset_min = None
        self.offset_max = None
        self.joints = None
        self.joint_order_changes = 0
        self.joint_set_changes = 0
        self.duplicate_joint_names = 0
        self.empty_joint_messages = 0
        self.joint_ranges = {}
        self.nonfinite_messages = 0
        self.orientation_norm_min = None
        self.orientation_norm_max = None

    def add_message(self, message, receive_ns):
        """累计解码后的字段统计，receive_ns 用于计算接收和源时间差。"""
        self.decoded += 1
        header = getattr(message, "header", None)
        stamp = getattr(header, "stamp", None)
        if stamp is not None:
            source_ns = to_ns(stamp)
            self.source.add(source_ns, ignore_zero=True)
            if source_ns != 0:
                offset = receive_ns - source_ns
                self.offset_count += 1
                self.offset_sum += offset
                self.offset_min = offset if self.offset_min is None else min(self.offset_min, offset)
                self.offset_max = offset if self.offset_max is None else max(self.offset_max, offset)
        if hasattr(header, "meas_stamp"):
            self.measurement.add(to_ns(header.meas_stamp), ignore_zero=True)
        if hasattr(header, "frame_id"):
            self.frames.add(header.frame_id)

        if self.message_type in {"aimdk_msgs/msg/JointStateArray", "aimdk_msgs/msg/JointCommandArray"}:
            self.add_joints(message.joints)
        elif self.message_type == "sensor_msgs/msg/Imu":
            orientation = (*vector3(message.orientation), message.orientation.w)
            fields = (*orientation, *vector3(message.angular_velocity), *vector3(message.linear_acceleration))
            self.nonfinite_messages += not all(map(math.isfinite, fields))
            norm = math.hypot(*orientation)
            if math.isfinite(norm):
                self.orientation_norm_min = norm if self.orientation_norm_min is None else min(
                    self.orientation_norm_min, norm
                )
                self.orientation_norm_max = norm if self.orientation_norm_max is None else max(
                    self.orientation_norm_max, norm
                )
        elif self.message_type in {"geometry_msgs/msg/Wrench", "geometry_msgs/msg/WrenchStamped"}:
            wrench = getattr(message, "wrench", message)
            fields = (*vector3(wrench.force), *vector3(wrench.torque))
            self.nonfinite_messages += not all(map(math.isfinite, fields))

    def add_joints(self, joints):
        """累计关节数组 joints 的名称变化和反馈/命令数值范围。"""
        names = tuple(joint.name for joint in joints)
        self.duplicate_joint_names += len(set(names)) != len(names)
        self.empty_joint_messages += not names
        if self.joints is None:
            self.joints = names
        elif names != self.joints:
            self.joint_order_changes += 1
            self.joint_set_changes += set(names) != set(self.joints)
        fields = ("position", "velocity", "effort")
        if self.message_type == "aimdk_msgs/msg/JointCommandArray":
            fields += ("stiffness", "damping")
        nonfinite = False
        for joint in joints:
            ranges = self.joint_ranges.setdefault(joint.name, {})
            for field in fields:
                value = getattr(joint, field)
                if math.isfinite(value):
                    bounds = ranges.setdefault(field, [value, value])
                    bounds[0] = min(bounds[0], value)
                    bounds[1] = max(bounds[1], value)
                else:
                    nonfinite = True
        self.nonfinite_messages += nonfinite

    def report(self):
        """返回可写入 JSON 的话题报告，保留未提供的时间和解码错误。"""
        return {
            "message_type": self.message_type,
            "message_count": self.receive.count,
            "decoded_count": self.decoded,
            "decode_error_count": self.decode_errors,
            "first_decode_error": self.decode_error,
            "receive_time": self.receive.report(),
            "header_stamp": self.source.report(),
            "header_meas_stamp": self.measurement.report(),
            "receive_minus_header_stamp_ns": {
                "count": self.offset_count,
                "min": self.offset_min,
                "max": self.offset_max,
                "mean": self.offset_sum / self.offset_count if self.offset_count else None,
            },
            "frame_ids": sorted(self.frames),
            "nonfinite_message_count": self.nonfinite_messages,
            "first_joint_order": self.joints,
            "changed_joint_order_message_count": self.joint_order_changes,
            "changed_joint_set_message_count": self.joint_set_changes,
            "duplicate_joint_names_message_count": self.duplicate_joint_names,
            "empty_joint_message_count": self.empty_joint_messages,
            "joint_ranges": self.joint_ranges,
            "orientation_norm_range": [self.orientation_norm_min, self.orientation_norm_max],
        }


def locate(source):
    """返回 source 对应的 MCAP 路径、rosbag2 声明计数、会话信息和计划话题。"""
    import yaml

    bag = source
    metadata = None
    if source.is_dir():
        if not (bag / "metadata.yaml").is_file():
            bag = source / "raw"
        metadata_path = bag / "metadata.yaml"
        if not metadata_path.is_file():
            raise ValueError(f"找不到 rosbag2 metadata.yaml：{source}")
        metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))["rosbag2_bagfile_information"]
        if metadata["storage_identifier"] != "mcap":
            raise ValueError(f"此检查入口需要 MCAP：{bag}")
    elif not source.is_file() or source.suffix != ".mcap":
        raise ValueError(f"输入需要 MCAP 文件、bag 目录或会话目录：{source}")

    session_path = bag.parent / "session.json" if bag.is_dir() else bag.parent.parent / "session.json"
    session = json.loads(session_path.read_text(encoding="utf-8")) if session_path.is_file() else {}
    expected = session.get("topics")
    if expected is None:
        expected = [stream["topic"] for stream in session.get("mapping", {}).get("streams", [])]
    return bag, metadata, session_path if session else None, sorted(set(expected))


def scan_ros(bag, stats):
    """用 ROS 消息类型解码 bag，将计数、时间和解码错误写入 stats。"""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    message_classes = {}
    try:
        for item in reader.get_all_topics_and_types():
            if item.name not in stats:
                stats[item.name] = TopicStats(item.type)
        while reader.has_next():
            topic, data, receive_ns = reader.read_next()
            stream = stats[topic]
            stream.receive.add(receive_ns)
            if stream.message_type not in message_classes:
                try:
                    message_classes[stream.message_type] = (get_message(stream.message_type), None)
                except (ImportError, AttributeError, ValueError) as exc:
                    message_classes[stream.message_type] = (None, str(exc))
            message_class, error = message_classes[stream.message_type]
            if message_class is None:
                stream.decode_errors += 1
                stream.decode_error = error
                continue
            try:
                message = deserialize_message(data, message_class)
            except Exception as exc:
                stream.decode_errors += 1
                if stream.decode_error is None:
                    stream.decode_error = str(exc)
                continue
            stream.add_message(message, receive_ns)
    finally:
        if hasattr(reader, "close"):
            reader.close()


def scan_embedded(bag, stats):
    """按 MCAP 内嵌定义解码 bag，将计数、时间和解码错误写入 stats。"""
    from embedded_mcap import iter_messages

    for topic, kind, receive_ns, message, error in iter_messages(bag):
        if topic not in stats:
            stats[topic] = TopicStats(kind)
        stream = stats[topic]
        stream.receive.add(receive_ns)
        if error is not None:
            stream.decode_errors += 1
            if stream.decode_error is None:
                stream.decode_error = error
        else:
            stream.add_message(message, receive_ns)


def inspect(source, required, *, reader="ros"):
    """用指定 reader 顺序扫描 source，返回含 required 话题覆盖情况的质量报告。"""
    bag, metadata, session_path, expected = locate(source)
    declared = {} if metadata is None else {
        item["topic_metadata"]["name"]: (item["topic_metadata"]["type"], item["message_count"])
        for item in metadata["topics_with_message_count"]
    }
    stats = {name: TopicStats(kind) for name, (kind, _) in declared.items()}
    scan = scan_embedded if reader == "embedded" else scan_ros
    scan(bag, stats)

    topics = {name: stream.report() for name, stream in sorted(stats.items())}
    populated = {name for name, stream in stats.items() if stream.receive.count}
    message_count = sum(stream.receive.count for stream in stats.values())
    mismatches = {} if metadata is None else {
        name: {"declared": declared.get(name, (None, 0))[1], "observed": stream.receive.count}
        for name, stream in stats.items()
        if declared.get(name, (None, 0))[1] != stream.receive.count
    }
    return {
        "schema_version": 1,
        "bag": str(bag),
        "session_file": str(session_path) if session_path else None,
        "message_count": message_count,
        "metadata_message_count": metadata["message_count"] if metadata is not None else None,
        "metadata_count_mismatches": mismatches,
        "recording_topics_with_no_messages": sorted(set(expected) - populated),
        "required_topics_with_no_messages": sorted(set(required) - populated),
        "topics": topics,
    }


def main():
    """解析输入路径和要求话题，写入 JSON 后根据读回覆盖与计数返回退出码。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="会话目录、bag 目录或独立的 .mcap 文件")
    parser.add_argument("--output", "-o", type=Path, help="新报告 JSON 路径，默认打印到终端")
    parser.add_argument("--require-topic", action="append", default=[], help="要求至少一条原始消息，可重复")
    parser.add_argument("--reader", choices=("ros", "embedded"), default="ros",
                        help="使用已安装 ROS 消息或 MCAP 内嵌定义解码")
    args = parser.parse_args()
    try:
        report = inspect(args.source.resolve(), args.require_topic, reader=args.reader)
        content = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        if args.output is None:
            print(content, end="")
        else:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x", encoding="utf-8") as file:
                file.write(content)
            print(f"已检查 {report['message_count']} 条消息，报告位于 {args.output}")
    except (ImportError, OSError, ValueError, RuntimeError, KeyError) as exc:
        parser.exit(1, f"MCAP 检查失败：{exc}\n")
    declared_count = report["metadata_message_count"]
    failed = (
        not report["message_count"]
        or report["required_topics_with_no_messages"]
        or report["metadata_count_mismatches"]
        or (declared_count is not None and declared_count != report["message_count"])
    )
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
