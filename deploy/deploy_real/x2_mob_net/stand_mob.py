#!/usr/bin/env python3
"""从 X2 Ultra 静止无接触站立的 MCAP 复算右臂七轴原始 MOB。"""

import argparse
import csv
import hashlib
import json
import math
import xml.etree.ElementTree as ET
from bisect import bisect_left
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from dynamics import MODEL, NQ, NV, RIGHT_ARM, Dynamics
from hal_replay import CONFIG, REQUIRED, TIMING_FIELDS, match_frame, read_mcap, stream_specs, stream_summary
from inspect_bag import locate
from observer import MomentumObserver


INPUTS = (*REQUIRED, "imu_torso")
TERMS = ("effort_nm", "momentum_nm_s", "bias_nm", "mdot_v_nm", "residual_nm")


def file_fingerprint(path):
    """分块读取文件，返回路径和 SHA-256 指纹。"""
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for block in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": str(path), "sha256": digest.hexdigest()}


def vector_attribute(values, size):
    """将指定维数的有限向量转换为 MJCF 数值属性，维数或数值错误时抛出 ValueError。"""
    if len(values) != size or not all(map(math.isfinite, values)):
        raise ValueError(f"MJCF 数值属性需要 {size} 项有限数值")
    return " ".join(map(str, values))


def model_with_tools(tools_file):
    """按实物配置向随包模型添加固定惯性体，返回运行所用 MJCF 文本和工具参数。"""
    text = MODEL.read_text(encoding="utf-8")
    if tools_file is None:
        return text, []

    tools = json.loads(tools_file.read_text(encoding="utf-8"))["attachments"]
    if not isinstance(tools, list) or not tools:
        raise ValueError("attachments 需要至少一个实测固定工具，裸腕请选择 --bare-wrist")
    root = ET.fromstring(text)
    bodies = {body.attrib["name"]: body for body in root.findall(".//body")}
    for tool in tools:
        name, parent = tool["name"], tool["parent_body"]
        if not name or name in bodies or parent not in bodies:
            raise ValueError(f"工具名称重复或上级连杆不存在：{name} / {parent}")
        mass = tool["mass_kg"]
        quaternion = tool["quaternion_wxyz"]
        if not math.isfinite(mass) or mass <= 0 or not math.isclose(math.hypot(*quaternion), 1, abs_tol=1e-6):
            raise ValueError(f"{name} 需要正质量和单位安装四元数")
        body = ET.SubElement(bodies[parent], "body", name=name,
                             pos=vector_attribute(tool["position_m"], 3),
                             quat=vector_attribute(quaternion, 4))
        # fullinertia 以工具局部坐标表达质心处的完整惯量。
        ET.SubElement(body, "inertial", mass=str(mass),
                      pos=vector_attribute(tool["com_m"], 3),
                      fullinertia=vector_attribute(tool["inertia_kg_m2"], 6))
        bodies[name] = body
    return ET.tostring(root, encoding="unicode"), tools


def joint_columns(streams, dynamics):
    """按 MJCF 关节名映射四组对齐字段，返回位置、速度及右臂 effort 的列索引。"""
    names = [name for key in REQUIRED for name in streams[key].names]
    if len(names) != NQ - 7 or set(names) != set(dynamics.joint_names):
        raise ValueError("四组 HAL 配置须共同覆盖模型的 31 个关节")
    columns = {column: (key, index)
               for key in REQUIRED
               for index, column in enumerate(streams[key].columns, len(TIMING_FIELDS))}
    return tuple(tuple(columns[f"{name}_{field}"] for name in order)
                 for field, order in (("position", dynamics.joint_names), ("velocity", dynamics.joint_names),
                                      ("effort", RIGHT_ARM)))


@dataclass(frozen=True)
class MobSample:
    """一拍臂锚点的配对、分段和七轴数据；缺失时只记录已有的输入。"""

    source_ns: int
    receive_ns: int
    matches: tuple
    effort: tuple
    segment_id: int | None
    reason: str | None
    dt_ns: int | None = None
    missing: tuple = ()
    terms: tuple = ()

    def csv_row(self):
        """返回与离线 MOB CSV 表头一致的行，包含未配对锚点。"""
        reset = None if self.dt_ns is None else int(self.dt_ns == 0)
        return (self.source_ns, self.receive_ns, self.segment_id, reset, self.reason, self.dt_ns,
                *self.matches, *self.effort, *(value for term in self.terms for value in term))


def mob_csv_header():
    """返回在线与离线共用的时间、状态和七轴列名。"""
    return ("arm_source_ns", "arm_receive_ns", "segment_id", "reset", "reason", "dt_ns",
            *(f"{key}_{field}" for key in INPUTS if key != "arm_state"
              for field in ("source_ns", "receive_ns", "age_ns")),
            *(f"{joint}_{term}" for term in TERMS for joint in RIGHT_ARM))


class StandMob:
    """共享的稳站 MOB，按严格递增的臂源时间消费 HAL 与骨盆 IMU。"""

    def __init__(self, streams, dynamics, max_age_ns, gain):
        """绑定输入缓存、动力学、配对年龄上限（ns）和观测器增益（s⁻¹）。"""
        if (dynamics.model.nq, dynamics.model.nv) != (NQ, NV):
            raise ValueError("固定工具模型须保留 38/37 维状态")
        self.streams = streams
        self.dynamics = dynamics
        self.max_age_ns = max_age_ns
        self.q_columns, self.v_columns, self.effort_columns = joint_columns(streams, dynamics)
        self.qpos = dynamics.model.qpos0.copy()
        self.qvel = np.zeros(NV)
        self.observer = MomentumObserver(gain)
        self.segment_id = -1
        self.segment_start_ns = None
        self.previous_source_ns = None
        self.continuity = None
        self.reset_reason = "window_start"

    def step(self, source_ns):
        """配对一拍臂源时间（ns），完成缺帧分段并返回原始 MOB 样本。"""
        fields, continuity = {}, {}
        for key, stream in self.streams.items():
            fields[key], continuity[key] = match_frame(stream, source_ns, self.max_age_ns)
        receive_ns = fields["arm_state"][1]
        matches = tuple(value for key in INPUTS if key != "arm_state" for value in fields[key][:3])
        effort = tuple(fields[key][index] for key, index in self.effort_columns)
        missing = tuple(key for key in INPUTS if continuity[key] is None)
        if missing:
            self.continuity = None
            self.reset_reason = "after_unmatched_frame"
            return MobSample(source_ns, receive_ns, matches, effort, None,
                             "unmatched:" + ",".join(missing), missing=missing)

        reason = self.reset_reason
        if self.continuity is not None:
            changed = [key for key in INPUTS if continuity[key] != self.continuity[key]]
            reason = "stream_break:" + ",".join(changed) if changed else None
        reset = reason is not None
        if reset:
            self.segment_id += 1
            self.segment_start_ns = source_ns
        dt_ns = 0 if reset else source_ns - self.previous_source_ns

        imu = fields["imu_torso"][len(TIMING_FIELDS):]
        x, y, z, w = imu[:4]
        self.qpos[3:7] = np.asarray((w, x, y, z)) / math.hypot(x, y, z, w)
        self.qpos[7:] = [fields[key][index] for key, index in self.q_columns]
        self.qvel[3:6] = imu[4:7]
        self.qvel[6:] = [fields[key][index] for key, index in self.v_columns]
        p, bias, mdot_v = self.dynamics.terms(self.qpos, self.qvel)
        time_s = (source_ns - self.segment_start_ns) * 1e-9
        residual = self.observer.step(time_s, p, bias, mdot_v, np.asarray(effort), reset)
        self.continuity = continuity
        self.previous_source_ns = source_ns
        self.reset_reason = None
        return MobSample(source_ns, receive_ns, matches, effort, self.segment_id, reason, dt_ns,
                         terms=(p, bias, mdot_v, residual))


def evaluate(path, streams, dynamics, settings):
    """以臂反馈源时间为锚点生成逐帧结果和时间加权七轴统计，段首只初始化。"""
    start_ns, end_ns = settings["window_source_ns"]
    mob = StandMob(streams, dynamics, settings["max_pairing_age_ns"], settings["gain_s_inv"])
    anchor = streams["arm_state"]
    start, stop = bisect_left(anchor.times, start_ns), bisect_left(anchor.times, end_ns)
    segments, skipped = [], Counter()
    effective_ns = 0
    integrated = np.zeros((2, len(RIGHT_ARM)))
    with path.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(mob_csv_header())
        for source_ns in anchor.times[start:stop]:
            sample = mob.step(source_ns)
            writer.writerow(sample.csv_row())
            if sample.missing:
                skipped.update(sample.missing)
                continue

            dt_ns = sample.dt_ns
            if dt_ns == 0:
                segments.append({"segment_id": sample.segment_id, "start_source_ns": source_ns,
                                 "reset_reason": sample.reason, "frames": 0, "effective_duration_ns": 0})
            segment = segments[-1]
            residual = sample.terms[-1]

            effective_ns += dt_ns
            integrated[0] += residual * dt_ns
            integrated[1] += residual**2 * dt_ns
            segment["effective_duration_ns"] += dt_ns
            segment["end_source_ns"] = source_ns
            segment["frames"] += 1

    rows = sum(segment["frames"] for segment in segments)
    return {
        "anchor_rows_in_window": stop - start,
        "paired_rows": rows,
        "residual_update_rows": rows - len(segments),
        "skipped_anchor_rows": stop - start - rows,
        "missing_or_stale_by_stream": dict(skipped),
        "segments": segments,
        "effective_duration_ns": effective_ns,
        "statistics": [
            {"joint": joint, "bias_nm": float(integrated[0, i] / effective_ns) if effective_ns else None,
             "rms_nm": float(math.sqrt(integrated[1, i] / effective_ns)) if effective_ns else None}
            for i, joint in enumerate(RIGHT_ARM)
        ],
    }


def run(args):
    """读取 MCAP 和运行配置，返回包含源、模型与分析参数指纹的基线报告。"""
    bag, metadata, session, _ = locate(args.source.resolve())
    output = args.out.resolve()
    if session is not None:
        trial = session.parent
    else:
        trial = bag if bag.is_dir() else bag.parent
    if output.exists() or output.is_relative_to(trial):
        raise ValueError("输出须为源试次或 MCAP 所在目录之外的新目录")
    assembly = args.assembly
    if assembly is None and (trial / "assembly.json").is_file():
        assembly = trial / "assembly.json"
    control = trial / "control.jsonl"
    source_files = ([bag / name for name in metadata["relative_file_paths"]] if metadata else [bag])
    if metadata is not None:
        source_files.append(bag / "metadata.yaml")
    source_files.extend(path for path in (session, control if control.is_file() else None, assembly)
                        if path is not None)

    model_xml, tools = model_with_tools(args.tools)
    dynamics = Dynamics(model_xml)
    config = args.joint_config.resolve()
    specs = stream_specs(config)
    streams = {key: specs[key] for key in INPUTS}
    max_gap_ns = round(args.max_gap_ms * 1e6)
    read_mcap(bag, streams, max_gap_ns, reader=args.reader)
    settings = {
        "window_source_ns": [args.window_start_ns, args.window_end_ns],
        "window_bounds": "start_inclusive_end_exclusive",
        "window_note": args.window_note,
        "max_pairing_age_ns": round(args.max_age_ms * 1e6),
        "max_continuous_source_gap_ns": max_gap_ns,
        "gain_s_inv": args.gain,
        "pairing_method": "latest_source_stamp_at_or_before_arm_state",
        "mcap_reader": args.reader,
        "root_position_world_m": dynamics.model.qpos0[:3].tolist(),
        "root_linear_velocity_world_m_s": [0, 0, 0],
        "root_orientation": "torso_imu_xyzw_normalized_to_wxyz_pelvis_to_world",
        "root_angular_velocity": "raw_torso_imu_gyro_pelvis_local",
        "effort_input": "raw_right_arm_hal_state_effort_assumed_joint_side_drive_torque_nm_uncalibrated",
        "tool_model": "supplied_fixed_inertials" if args.tools else "bare_wrist_diagnostic_assumption",
        "attachments": tools,
    }
    output.mkdir(parents=True)
    model_path = output / "model.xml"
    model_path.write_text(model_xml, encoding="utf-8")
    report = {
        "schema_version": 1,
        "source": str(bag),
        "source_files": [file_fingerprint(path) for path in source_files],
        "joint_config": file_fingerprint(config),
        "base_model": file_fingerprint(MODEL),
        "model_used": file_fingerprint(model_path),
        "tool_config": file_fingerprint(args.tools.resolve()) if args.tools else None,
        "runtime": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "settings": settings,
        "settings_sha256": hashlib.sha256(json.dumps(settings, sort_keys=True).encode()).hexdigest(),
        "model_joint_order": list(dynamics.joint_names),
        "right_arm_order": list(RIGHT_ARM),
        "summary_weighting": "current_residual_weighted_by_elapsed_dt_excluding_segment_starts",
        "streams": {key: stream_summary(stream, max_gap_ns) for key, stream in streams.items()},
        **evaluate(output / "mob.csv", streams, dynamics, settings),
    }
    (output / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                                        encoding="utf-8")
    return report


def main():
    """校验试次路径、有效窗口和模型选择，执行离线 MOB 并返回状态。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="试次、rosbag2 目录或 MCAP 文件")
    parser.add_argument("--out", type=Path, required=True, help="试次之外的新输出目录")
    parser.add_argument("--window-start-ns", type=int, required=True, help="纳入的起始臂反馈源时间（ns）")
    parser.add_argument("--window-end-ns", type=int, required=True, help="排除的末端臂反馈源时间（ns）")
    parser.add_argument("--window-note", required=True, help="稳站无接触窗口选择依据")
    parser.add_argument("--joint-config", type=Path, default=CONFIG, help="HAL 关节分组 JSON")
    parser.add_argument("--max-age-ms", type=float, default=15, help="最大配对年龄（ms）")
    parser.add_argument("--max-gap-ms", type=float, default=10, help="最大连续源时间间隔（ms）")
    parser.add_argument("--reader", choices=("ros", "embedded"), default="ros",
                        help="使用 ROS 消息安装或 MCAP 内嵌 ROS 消息定义")
    parser.add_argument("--gain", type=float, default=100, help="MOB 增益（s⁻¹）")
    parser.add_argument("--assembly", type=Path, help="实物装配记录，默认读取试次中的 assembly.json")
    tool = parser.add_mutually_exclusive_group(required=True)
    tool.add_argument("--bare-wrist", action="store_true", help="使用随包裸腕模型作诊断")
    tool.add_argument("--tools", type=Path, help="实物固定工具的 MJCF 安装与惯性参数 JSON")
    args = parser.parse_args()
    if not (0 < args.window_start_ns < args.window_end_ns) or not args.window_note.strip():
        parser.error("稳站窗口需要正且递增的时间边界及选择依据")
    if any(not math.isfinite(value * 1e6) or value < 1e-6 for value in (args.max_age_ms, args.max_gap_ms)):
        parser.error("时间阈值须为至少 1 ns 的有限数")
    if not math.isfinite(args.gain) or args.gain <= 0:
        parser.error("增益须为正的有限数")
    try:
        report = run(args)
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"MOB 复算失败：{exc}\n")
    print(f"配对 {report['paired_rows']} 帧，更新 {report['residual_update_rows']} 帧，"
          f"有效时长 {report['effective_duration_ns'] * 1e-9:.3f} s，输出到 {args.out}")
    return 0 if report["residual_update_rows"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
