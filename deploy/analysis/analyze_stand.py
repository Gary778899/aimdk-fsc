#!/usr/bin/env python3
"""离线分析 CPGTeleCon 只读推理日志，并可对照同次试验的原厂 HAL 命令。"""

import argparse
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


GROUPS = ("leg", "waist", "arm", "imu")
PHASES = ("warmup", "steady")


@dataclass
class Statistics:
    """以固定空间累计连续量的样本数、均值、极值和标准差。"""

    count: int = 0
    minimum: float = math.inf
    maximum: float = -math.inf
    mean: float = 0.0
    squared_deviations: float = 0.0

    def add(self, value):
        """将有限数值 value 加入统计。"""
        self.count += 1
        self.minimum = min(self.minimum, value)
        self.maximum = max(self.maximum, value)
        delta = value - self.mean
        self.mean += delta / self.count
        self.squared_deviations += delta * (value - self.mean)

    def report(self):
        """返回数值分布，空统计的范围、均值及标准差为 null。"""
        return {
            "count": self.count,
            "min": self.minimum if self.count else None,
            "max": self.maximum if self.count else None,
            "mean": self.mean if self.count else None,
            "stddev": math.sqrt(max(0.0, self.squared_deviations / self.count)) if self.count else None,
            "max_abs": max(abs(self.minimum), abs(self.maximum)) if self.count else None,
        }


def finite_number(value):
    """判断日志值 value 是否为有限 JSON 数值。"""
    return type(value) in (int, float) and math.isfinite(value)


def joint_names(metadata, key, length):
    """读取 metadata 的 key 关节顺序，长度或名称无效时抛出 ValueError。"""
    names = metadata[key]
    if not isinstance(names, list) or len(names) != length or not all(
        isinstance(name, str) and name for name in names
    ) or len(set(names)) != length:
        raise ValueError(f"{key} 须包含 {length} 个唯一关节名")
    return names


def joint_limits(path, names):
    """读取 URDF 中 names 的位置限位及文件 SHA-256，缺失或无效时说明关节名。"""
    content = path.read_bytes()
    robot = ET.fromstring(content)
    limits = {}
    for joint in robot.findall("joint"):
        name = joint.get("name")
        if name not in names:
            continue
        limit = joint.find("limit")
        if joint.get("type") != "revolute" or limit is None or not {"lower", "upper"} <= limit.attrib.keys():
            raise ValueError(f"URDF 缺少 {name} 的旋转关节位置限位")
        lower, upper = float(limit.attrib["lower"]), float(limit.attrib["upper"])
        if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
            raise ValueError(f"URDF 关节 {name} 的位置限位无效")
        limits[name] = (lower, upper)
    missing = set(names) - limits.keys()
    if missing:
        raise ValueError(f"URDF 缺少关节 {', '.join(sorted(missing))}")
    return limits, hashlib.sha256(content).hexdigest()


def validate_inference(record):
    """检查一条 inference 记录的向量、时间戳与预热标记，格式错误时抛出 ValueError。"""
    for key, size in (
        ("position_rad", 23), ("velocity_rad_s", 23), ("quaternion_wxyz", 4),
        ("gyro_rad_s", 3), ("raw_action", 14), ("clipped_action", 14), ("target_rad", 14),
    ):
        values = record[key]
        if not isinstance(values, list) or len(values) != size or not all(map(finite_number, values)):
            raise ValueError(f"{key} 须包含 {size} 个有限数值")
    if type(record["warmup"]) is not bool:
        raise ValueError("warmup 须为布尔值")
    if not finite_number(record["inference_ms"]) or record["inference_ms"] < 0:
        raise ValueError("inference_ms 须为非负有限数值")
    for group in GROUPS:
        if type(record["source_stamp_ns"][group]) is not int:
            raise ValueError(f"{group} 源时间须为整数纳秒")
        if not finite_number(record["receive_age_ms"][group]):
            raise ValueError(f"{group} 接收年龄须为有限数值")


class OutputJoint:
    """累计单轴推理角度、限位、裁剪及最大变化现场。"""

    def __init__(self, limits):
        """用 limits 的下限和上限初始化单轴统计。"""
        self.lower, self.upper = limits
        self.observed = Statistics()
        self.target = Statistics()
        self.bias = Statistics()
        self.step = Statistics()
        self.raw = Statistics()
        self.clipped = Statistics()
        self.clip_delta = Statistics()
        self.counts = Counter()
        self.max_bias = None
        self.max_step = None

    def add(self, record, previous, skipped, input_index, output_index):
        """累计 record 单轴结果，按索引取值，previous 和 skipped 描述前一成功拍及间隔。"""
        q = record["position_rad"][input_index]
        target = record["target_rad"][output_index]
        raw = record["raw_action"][output_index]
        clipped = record["clipped_action"][output_index]
        bias = target - q
        self.observed.add(q)
        self.target.add(target)
        self.bias.add(bias)
        self.raw.add(raw)
        self.clipped.add(clipped)
        self.clip_delta.add(clipped - raw)
        self.counts["clipped"] += clipped != raw
        self.counts["observed_below_limit"] += q < self.lower
        self.counts["observed_above_limit"] += q > self.upper
        self.counts["target_below_limit"] += target < self.lower
        self.counts["target_above_limit"] += target > self.upper
        if self.max_bias is None or abs(bias) > abs(self.max_bias["delta_rad"]):
            self.max_bias = self.context(record, input_index, output_index, bias)
        if previous is not None:
            step = target - previous["target_rad"][output_index]
            self.step.add(step)
            if self.max_step is None or abs(step) > abs(self.max_step["delta_rad"]):
                self.max_step = self.context(record, input_index, output_index, step)
                self.max_step.update({
                    "previous_tick_monotonic_ns": previous["tick_monotonic_ns"],
                    "previous_target_rad": previous["target_rad"][output_index],
                    "previous_warmup": previous["warmup"],
                    "elapsed_ms": (record["tick_monotonic_ns"] - previous["tick_monotonic_ns"]) / 1e6,
                    "intervening_skip_records": skipped,
                })

    @staticmethod
    def context(record, input_index, output_index, delta):
        """保存最大偏差或变化发生时的轴位置、速度、动作、源时间及预热标记。"""
        return {
            "tick_monotonic_ns": record["tick_monotonic_ns"],
            "warmup": record["warmup"],
            "source_stamp_ns": record["source_stamp_ns"],
            "receive_age_ms": record["receive_age_ms"],
            "quaternion_wxyz": record["quaternion_wxyz"],
            "gyro_rad_s": record["gyro_rad_s"],
            "observed_rad": record["position_rad"][input_index],
            "observed_velocity_rad_s": record["velocity_rad_s"][input_index],
            "raw_action": record["raw_action"][output_index],
            "clipped_action": record["clipped_action"][output_index],
            "target_rad": record["target_rad"][output_index],
            "delta_rad": delta,
        }

    def report(self):
        """返回单轴目标、实测、偏差、逐拍变化、动作裁剪及限位统计。"""
        return {
            "urdf_limit_rad": [self.lower, self.upper],
            "observed_position_rad": self.observed.report(),
            "target_rad": self.target.report(),
            "target_minus_observed_rad": self.bias.report(),
            "max_absolute_bias_sample": self.max_bias,
            "successive_target_step_rad": self.step.report(),
            "max_absolute_step_sample": self.max_step,
            "raw_action": self.raw.report(),
            "clipped_action": self.clipped.report(),
            "clipped_minus_raw_action": self.clip_delta.report(),
            "clipped_count": self.counts["clipped"],
            "observed_below_limit": self.counts["observed_below_limit"],
            "observed_above_limit": self.counts["observed_above_limit"],
            "target_below_limit": self.counts["target_below_limit"],
            "target_above_limit": self.counts["target_above_limit"],
        }


class Phase:
    """累计一类推理样本的关节输出、输入、耗时和时序。"""

    def __init__(self, inputs, outputs, limits):
        """按 inputs 与 outputs 配置报告关节，limits 提供输出轴的参考限位。"""
        self.inputs = inputs
        self.outputs = outputs
        self.input_index = {name: index for index, name in enumerate(inputs)}
        self.positions = {name: Statistics() for name in inputs}
        self.velocities = {name: Statistics() for name in inputs}
        self.joints = {name: OutputJoint(limits[name]) for name in outputs}
        self.inference_ms = Statistics()
        self.intervals_ms = Statistics()
        self.receive_age = {group: Statistics() for group in GROUPS}
        self.source_steps = {group: Statistics() for group in GROUPS}
        self.nonpositive_source = Counter()
        self.repeated_source = Counter()
        self.backward_source = Counter()
        self.previous = None

    def add(self, record, previous_success, skipped):
        """记录当前成功拍，previous_success 和 skipped 用于比较连续成功目标。"""
        self.inference_ms.add(record["inference_ms"])
        if self.previous is not None:
            self.intervals_ms.add((record["tick_monotonic_ns"] - self.previous["tick_monotonic_ns"]) / 1e6)
        for group in GROUPS:
            self.receive_age[group].add(record["receive_age_ms"][group])
            stamp = record["source_stamp_ns"][group]
            self.nonpositive_source[group] += stamp <= 0
            if self.previous is not None:
                previous_stamp = self.previous["source_stamp_ns"][group]
                if stamp > 0 and previous_stamp > 0:
                    step = stamp - previous_stamp
                    self.source_steps[group].add(step / 1e6)
                    self.repeated_source[group] += step == 0
                    self.backward_source[group] += step < 0
        for index, name in enumerate(self.inputs):
            self.positions[name].add(record["position_rad"][index])
            self.velocities[name].add(record["velocity_rad_s"][index])
        for index, name in enumerate(self.outputs):
            self.joints[name].add(record, previous_success, skipped, self.input_index[name], index)
        self.previous = record

    def report(self):
        """返回同阶段输入、输出、成功拍间隔和各组源时间推进情况。"""
        return {
            "inference_count": self.inference_ms.count,
            "inference_ms": self.inference_ms.report(),
            "successful_inference_intervals_ms": self.intervals_ms.report(),
            "sources": {
                group: {
                    "receive_age_ms": self.receive_age[group].report(),
                    "source_stamp_step_ms": self.source_steps[group].report(),
                    "nonpositive_source_count": self.nonpositive_source[group],
                    "repeated_source_count": self.repeated_source[group],
                    "backward_source_count": self.backward_source[group],
                }
                for group in GROUPS
            },
            "inputs": {
                name: {
                    "position_rad": self.positions[name].report(),
                    "velocity_rad_s": self.velocities[name].report(),
                }
                for name in self.inputs
            },
            "outputs": {name: joint.report() for name, joint in self.joints.items()},
        }


class BagComparison:
    """按输出轴所属反馈组的源时间，累计同次试验的原厂命令对照。"""

    def __init__(self, bag, outputs, window_ns):
        """从 bag 解码原厂腿腰命令，outputs 指定对照轴，window_ns 指定最大源时间差。"""
        mob_tools = Path(__file__).resolve().parents[1] / "deploy_real" / "x2_mob_net"
        sys.path.insert(0, str(mob_tools))
        from compare_hal_effort import JointSamples, nearest_stamp, read_joint_streams
        from hal_replay import CONFIG

        self.nearest_stamp = nearest_stamp
        self.window_ns = window_ns
        self.topics = {group: f"/aima/hal/joint/{group}/command" for group in ("leg", "waist")}
        configured = json.loads(CONFIG.read_text(encoding="utf-8"))["groups"]
        group_by_name = {name: group for group in self.topics for name in configured[group]}
        if missing := set(outputs) - group_by_name.keys():
            raise ValueError(f"未找到输出关节的 HAL 腿腰分组：{', '.join(sorted(missing))}")
        self.groups = {name: group_by_name[name] for name in outputs}
        self.bag, self.streams = read_joint_streams(bag, dict.fromkeys(self.topics.values(), "command"), "position")
        self.commands = {}
        self.stamps = {}
        self.coverage = {}
        self.stats = {phase: {} for phase in PHASES}
        for name, group in self.groups.items():
            samples = self.streams[self.topics[group]].joints.get(name, JointSamples())
            values = samples.usable()
            self.commands[name] = values
            self.stamps[name] = sorted(values) if window_ns else ()
            self.coverage[name] = samples.report(values)
            for phase in PHASES:
                self.stats[phase][name] = {
                    "counts": Counter(),
                    "command_position_rad": Statistics(),
                    "target_minus_command_rad": Statistics(),
                    "feedback_minus_command_source_ns": Statistics(),
                }

    def add(self, record, phase):
        """为 record 的每个目标轴寻找唯一命令并累计时间差及目标偏差。"""
        for index, (name, group) in enumerate(self.groups.items()):
            reference = record["source_stamp_ns"][group]
            stats = self.stats[phase][name]
            counts = stats["counts"]
            counts["inference_samples"] += 1
            if reference <= 0:
                counts["nonpositive_feedback_source_samples"] += 1
                continue
            values = self.commands[name]
            if self.window_ns:
                stamp, candidates = self.nearest_stamp(self.stamps[name], reference, self.window_ns)
                counts["multiple_command_candidates"] += candidates > 1
                counts["equidistant_command_candidates"] += candidates > 0 and stamp is None
            else:
                stamp = reference if reference in values else None
            if stamp is None:
                counts["unmatched_samples"] += 1
                continue
            command = values[stamp]
            counts["matched_samples"] += 1
            counts["exact_matches"] += stamp == reference
            stats["command_position_rad"].add(command)
            stats["target_minus_command_rad"].add(record["target_rad"][index] - command)
            stats["feedback_minus_command_source_ns"].add(reference - stamp)

    def report(self):
        """返回每阶段逐轴配对覆盖和来源时序，列出 bag 中的命令样本覆盖。"""
        phases = {}
        for phase, joints in self.stats.items():
            phases[phase] = {}
            for name, stats in joints.items():
                counts = stats["counts"]
                total = counts["inference_samples"]
                phases[phase][name] = {
                    "inference_samples": total,
                    "matched_samples": counts["matched_samples"],
                    "coverage": counts["matched_samples"] / total if total else None,
                    "exact_matches": counts["exact_matches"],
                    "unmatched_samples": counts["unmatched_samples"],
                    "nonpositive_feedback_source_samples": counts["nonpositive_feedback_source_samples"],
                    "multiple_command_candidates": counts["multiple_command_candidates"],
                    "equidistant_command_candidates": counts["equidistant_command_candidates"],
                    **{key: stat.report() for key, stat in stats.items() if key != "counts"},
                }
        return {
            "bag": str(self.bag),
            "feedback_time_basis": "source_stamp_ns.leg / source_stamp_ns.waist",
            "command_time_basis": "header.stamp_ns",
            "pairing": "unique_nearest_command_per_inference_tick",
            "max_absolute_source_difference_ns": self.window_ns,
            "command_topics": {topic: stream.report() for topic, stream in self.streams.items()},
            "command_samples_by_joint": self.coverage,
            "phases": phases,
        }


def analyze(source, urdf, bag, bag_window_ns):
    """分析 source 日志，按 urdf 限位核对目标，可用 bag 和窗口对照原厂命令。"""
    with source.open(encoding="utf-8") as file:
        metadata = json.loads(file.readline())
        if not isinstance(metadata, dict) or metadata.get("record_type") != "metadata" or metadata.get("schema_version") != 1:
            raise ValueError("首行须为 schema_version=1 的 metadata 记录")
        inputs = joint_names(metadata, "input_joints", 23)
        outputs = joint_names(metadata, "output_joints", 14)
        if not set(outputs) <= set(inputs):
            raise ValueError("输出关节须出现在输入关节中")
        period_s = metadata["policy_period_s"]
        if not finite_number(period_s) or period_s <= 0:
            raise ValueError("policy_period_s 须为正有限数值")
        limits, digest = joint_limits(urdf, outputs)
        phases = {phase: Phase(inputs, outputs, limits) for phase in PHASES}
        comparison = BagComparison(bag, outputs, bag_window_ns) if bag else None
        skips = Counter()
        source_issues = {group: Counter() for group in GROUPS}
        imu_frame_ids = Counter()
        timing_fields = {
            key: Statistics() for key in ("source_skew_ms", "receive_skew_ms", "schedule_lag_ms")
        }
        tick_intervals = Statistics()
        success_intervals = Statistics()
        missed_ticks = missed_tick_records = skipped_since_success = 0
        first_tick = last_tick = previous_success = None
        for line_number, line in enumerate(file, start=2):
            try:
                record = json.loads(line)
                kind = record["record_type"]
                tick = record["tick_monotonic_ns"]
                if type(tick) is not int or tick < 0:
                    raise ValueError("tick_monotonic_ns 须为非负整数")
                if last_tick is None:
                    first_tick = tick
                else:
                    tick_intervals.add((tick - last_tick) / 1e6)
                for key, stats in timing_fields.items():
                    value = record.get(key)
                    if finite_number(value):
                        stats.add(value)
                missed = record.get("missed_schedule_ticks")
                if type(missed) is int and missed >= 0:
                    missed_tick_records += 1
                    missed_ticks += missed
                frame_id = record.get("imu_frame_id")
                if isinstance(frame_id, str):
                    imu_frame_ids[frame_id] += 1
                if kind == "skip":
                    reason = record["reason"]
                    if not isinstance(reason, str) or not reason:
                        raise ValueError("跳帧须记录 reason")
                    skips[reason] += 1
                    skipped_since_success += 1
                    for group, issue in record.get("source_issues", {}).items():
                        if group in source_issues and isinstance(issue, str):
                            source_issues[group][issue] += 1
                elif kind == "inference":
                    validate_inference(record)
                    phase = "warmup" if record["warmup"] else "steady"
                    phases[phase].add(record, previous_success, skipped_since_success)
                    if comparison is not None:
                        comparison.add(record, phase)
                    if previous_success is not None:
                        success_intervals.add((tick - previous_success["tick_monotonic_ns"]) / 1e6)
                    previous_success = record
                    skipped_since_success = 0
                else:
                    raise ValueError(f"未知记录类型 {kind!r}")
                last_tick = tick
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(f"{source}:{line_number} {error}") from error
    return {
        "schema_version": 1,
        "inference_jsonl": str(source),
        "metadata": metadata,
        "urdf": str(urdf),
        "urdf_sha256": digest,
        "timing": {
            "first_tick_monotonic_ns": first_tick,
            "last_tick_monotonic_ns": last_tick,
            "tick_interval_ms": tick_intervals.report(),
            "successful_inference_interval_ms": success_intervals.report(),
            "nominal_policy_period_ms": period_s * 1000,
            "records_with_missed_schedule_ticks_field": missed_tick_records,
            "missed_schedule_ticks": missed_ticks if missed_tick_records else None,
            **{key: stats.report() for key, stats in timing_fields.items()},
        },
        "inference_count": sum(phase.inference_ms.count for phase in phases.values()),
        "skip_count": sum(skips.values()),
        "skip_reasons": dict(skips),
        "skip_source_issues": source_issues,
        "imu_frame_id_record_counts": imu_frame_ids,
        "phases": {phase: stats.report() for phase, stats in phases.items()},
        "original_mc_command_comparison": comparison.report() if comparison is not None else None,
    }


def main():
    """解析输入、URDF 和可选 MCAP 路径，写入新 JSON 报告并返回退出码。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inference_jsonl", type=Path, help="只读站立推理入口生成的 JSONL")
    parser.add_argument("--urdf", required=True, type=Path, help="实机参考 URDF")
    parser.add_argument("--output", required=True, type=Path, help="新报告 JSON 路径")
    parser.add_argument("--bag", type=Path, help="同次试验的 MCAP 文件、bag 目录或采集会话目录")
    parser.add_argument("--bag-window-ns", type=int, default=0, help="原厂对照的最大绝对源时间差，默认精确匹配")
    args = parser.parse_args()
    if args.bag_window_ns < 0 or (args.bag_window_ns and not args.bag):
        parser.error("--bag-window-ns 须为非负整数，并与 --bag 搭配使用")
    try:
        report = analyze(args.inference_jsonl, args.urdf, args.bag, args.bag_window_ns)
        content = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as file:
            file.write(content)
    except (ET.ParseError, ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"站立推理日志分析失败：{error}\n")
    print(f"有效推理 {report['inference_count']} 拍，跳过 {report['skip_count']} 拍，报告位于 {args.output}")
    return 0 if report["inference_count"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
