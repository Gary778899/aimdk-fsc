"""订阅 X2 Ultra HAL 反馈并记录 CPGTeleCon 站立策略的只读推理。"""

import argparse
from collections import namedtuple
from functools import partial
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

from aimdk_msgs.msg import JointStateArray
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
import yaml

from cpgtelecon import CPGTeleCon


ASSET_DIR = Path(__file__).resolve().parent
TOPICS = {
    "leg": "/aima/hal/joint/leg/state",
    "waist": "/aima/hal/joint/waist/state",
    "arm": "/aima/hal/joint/arm/state",
    "imu": "/aima/hal/imu/torso/state",
}
POLICY_PERIOD_S = 0.01
NS_PER_SECOND = 1_000_000_000
NS_PER_MS = 1_000_000
Feedback = namedtuple("Feedback", "values stamp_ns receive_ns issue frame_id")


class InferenceNode(Node):
    """汇集策略所需的 23 轴状态和一组骨盆 IMU。"""

    def __init__(self, joint_names, *, node_name="cpgtelecon_infer_stand", extra_joints=None):
        """订阅策略反馈，控制入口可为已接管组补充完整关节名。"""
        super().__init__(node_name, enable_rosout=False, start_parameter_services=False)
        self.policy_joints = {
            "leg": joint_names[:12],
            "waist": joint_names[12:15],
            "arm": joint_names[15:],
        }
        self.group_joints = self.policy_joints | (extra_joints or {})
        self.feedback = {}
        self.newest_stamp_ns = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for group in self.group_joints:
            self.create_subscription(JointStateArray, f"/aima/hal/joint/{group}/state",
                                     partial(self.on_joints, group), qos)
        self.create_subscription(Imu, TOPICS["imu"], self.on_imu, qos)

    def on_joints(self, group, message):
        """按来源部位和策略关节名解码位置、速度，标记缺项、重名或非有限值。"""
        receive_ns = time.monotonic_ns()
        names = self.group_joints[group]
        values = {joint.name: (joint.position, joint.velocity)
                  for joint in message.joints if joint.name in names}
        issue = None
        if len(values) != len(names):
            issue = "missing_joint"
        elif sum(joint.name in names for joint in message.joints) != len(names):
            issue = "duplicate_joint"
        elif not np.isfinite(list(values.values())).all():
            issue = "nonfinite_joint_feedback"
        self.store(group, values, message.header, receive_ns, issue)

    def on_imu(self, message):
        """解码骨盆到世界的 wxyz 四元数和骨盆系角速度，沿用仿真姿态校验。"""
        receive_ns = time.monotonic_ns()
        q, w = message.orientation, message.angular_velocity
        quaternion = [q.w, q.x, q.y, q.z]
        gyro = [w.x, w.y, w.z]
        issue = None
        if not np.isfinite(quaternion + gyro).all():
            issue = "nonfinite_imu_feedback"
        elif not 0.9 <= np.linalg.norm(quaternion) <= 1.1:
            issue = "invalid_imu_quaternion"
        self.store("imu", (quaternion, gyro), message.header, receive_ns, issue)

    def store(self, source, values, header, receive_ns, issue):
        """保存最新回调状态，标记无效或回退的源时间并保留有效源时间上界。"""
        stamp = header.stamp
        stamp_ns = stamp.sec * NS_PER_SECOND + stamp.nanosec
        previous_ns = self.newest_stamp_ns.get(source)
        if stamp_ns <= 0:
            issue = "nonpositive_source_stamp"
        elif issue is None and previous_ns is not None and stamp_ns < previous_ns:
            issue = "source_stamp_regressed"
        if issue is None:
            self.newest_stamp_ns[source] = stamp_ns
        self.feedback[source] = Feedback(values, stamp_ns, receive_ns, issue, header.frame_id)


def arguments():
    """读取日志路径、采样时长和可选的资产路径及时序门槛。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="新建的推理日志 JSONL")
    parser.add_argument("--seconds", type=float, default=10.0, help="采样时长（秒，默认 10）")
    parser.add_argument("--config", type=Path, default=ASSET_DIR / "rl/cpgtelecon_config.yaml",
                        help="策略 YAML 路径")
    parser.add_argument("--model", type=Path, help="覆盖策略 YAML 指定的 ONNX 路径")
    parser.add_argument("--arm-reference", type=Path, default=ASSET_DIR / "arm_reference.yaml",
                        help="固定手臂参考 YAML 路径")
    parser.add_argument("--max-receive-age-ms", type=float,
                        help="任一路反馈允许的最大本机接收年龄（ms）")
    parser.add_argument("--max-source-skew-ms", type=float,
                        help="四路反馈源时间允许的最大跨度（ms，适用于同一源时基）")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0.0:
        parser.error("--seconds 必须为有限正数")
    for option, value in (("--max-receive-age-ms", args.max_receive_age_ms),
                          ("--max-source-skew-ms", args.max_source_skew_ms)):
        if value is not None and (not math.isfinite(value) or value < 0.0):
            parser.error(f"{option} 必须为有限非负数")
    return args


def load_arm_reference(path, arm_joints):
    """按策略手臂关节名读取 rad 参考值，遇到缺项或非有限值时抛出异常。"""
    data = yaml.safe_load(path.read_text(encoding="utf-8"))["position_rad"]
    reference = np.asarray([data[name] for name in arm_joints], dtype=np.float32)
    if reference.shape != (len(arm_joints),) or not np.isfinite(reference).all():
        raise ValueError("每个手臂参考角必须为一个有限标量")
    return reference


def asset_provenance(path):
    """返回资产的绝对路径和原始文件 SHA-256。"""
    return {"path": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def metadata(args, policy, arm_reference):
    """构造 JSONL 首行，保存策略顺序、固定参考值、资产身份和采样环境。"""
    return {
        "record_type": "metadata",
        "schema_version": 1,
        "input_joints": policy.joint_names,
        "output_joints": policy.action_names,
        "policy_period_s": policy.dt,
        "frame_stack": policy.frame_stack,
        "observation_width": policy.obs_count,
        "run_seconds": args.seconds,
        "max_receive_age_ms": args.max_receive_age_ms,
        "max_source_skew_ms": args.max_source_skew_ms,
        "arm_reference_rad": dict(zip(policy.joint_names[-8:], arm_reference.tolist(), strict=True)),
        "assets": {
            "config": asset_provenance(args.config),
            "model": asset_provenance(policy.model_path),
            "arm_reference": asset_provenance(args.arm_reference),
        },
        "topics": TOPICS,
        "qos": {"reliability": "best_effort", "depth": 1},
        "source_stamp_field": "header.stamp",
        "receive_clock": "time.monotonic_ns",
        "imu_expected_convention": {
            "quaternion_wxyz": "骨盆到世界的姿态",
            "gyro_rad_s": "骨盆坐标系角速度",
        },
        "dds_environment": {key: os.environ.get(key) for key in (
            "ROS_DISTRO", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION",
        )},
    }


def write_record(stream, record):
    """写出一行标准 JSON 并立即刷新，以供中断后读回。"""
    stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
    stream.flush()


def observation_tick(feedback, joint_names, last_used_ns, tick_ns, args, *, held_imu=None, imu_hold_ms=0.0):
    """从反馈快照组帧，允许控制入口在仅 IMU 停滞时限内沿用有效样本。"""
    source_stamps = {source: sample.stamp_ns for source, sample in feedback.items() if source in TOPICS}
    receive_ns = {source: sample.receive_ns for source, sample in feedback.items() if source in TOPICS}
    receive_ages = {source: (tick_ns - stamp) / NS_PER_MS for source, stamp in receive_ns.items()}
    source_skew = None
    receive_skew = None
    if len(source_stamps) == len(TOPICS):
        source_skew = (max(source_stamps.values()) - min(source_stamps.values())) / NS_PER_MS
        receive_skew = (max(receive_ns.values()) - min(receive_ns.values())) / NS_PER_MS
    imu = feedback.get("imu")
    record = {
        "record_type": "skip", "tick_monotonic_ns": tick_ns,
        "source_stamp_ns": source_stamps, "receive_age_ms": receive_ages,
        "source_skew_ms": source_skew, "receive_skew_ms": receive_skew,
        "imu_frame_id": imu.frame_id if imu is not None else None,
    }

    issues = {}
    for source in TOPICS:
        sample = feedback.get(source)
        if sample is None:
            issues[source] = "missing_feedback"
        elif sample.issue is not None:
            issues[source] = sample.issue
        elif source in last_used_ns and sample.stamp_ns <= last_used_ns[source]:
            issues[source] = "source_stamp_not_advanced"
        elif args.max_receive_age_ms is not None and receive_ages[source] > args.max_receive_age_ms:
            issues[source] = "receive_age_exceeded"
    reuse_imu = (
        held_imu is not None
        and issues.get("imu") in ("source_stamp_not_advanced", "receive_age_exceeded")
        and len(issues) == 1
        and (tick_ns - held_imu.receive_ns) / NS_PER_MS < imu_hold_ms
    )
    if issues and not reuse_imu:
        return dict(record, reason=next(iter(issues.values())), source_issues=issues)
    input_skew = source_skew
    if reuse_imu:
        imu = held_imu
        joint_stamps = [source_stamps[name] for name in TOPICS if name != "imu"]
        input_skew = (max(joint_stamps) - min(joint_stamps)) / NS_PER_MS
        source_stamps["imu"] = imu.stamp_ns
        receive_ns["imu"] = imu.receive_ns
        receive_ages["imu"] = (tick_ns - imu.receive_ns) / NS_PER_MS
        record.update(
            imu_frame_id=imu.frame_id,
            source_skew_ms=(max(source_stamps.values()) - min(source_stamps.values())) / NS_PER_MS,
            receive_skew_ms=(max(receive_ns.values()) - min(receive_ns.values())) / NS_PER_MS,
            imu_held=True, joint_source_skew_ms=input_skew,
        )
    if args.max_source_skew_ms is not None and input_skew > args.max_source_skew_ms:
        return dict(record, reason="source_skew_exceeded")

    joints = {}
    for source in ("leg", "waist", "arm"):
        joints.update(feedback[source].values)
    position, velocity = zip(*(joints[name] for name in joint_names))
    quaternion, gyro = imu.values
    return dict(record, record_type="observation", position_rad=position, velocity_rad_s=velocity,
                quaternion_wxyz=quaternion, gyro_rad_s=gyro)


def infer_observation(policy, arm_reference, record):
    """以有效观测推进策略，返回推理结果，动作无效时重置策略并标记跳过。"""
    warmup = not policy.warmed_up
    started_ns = time.monotonic_ns()
    target = policy.step(record["position_rad"], record["velocity_rad_s"],
                         record["gyro_rad_s"], record["quaternion_wxyz"], arm_reference)
    inference_ms = (time.monotonic_ns() - started_ns) / NS_PER_MS
    actions = (policy.raw_action, policy.action, target)
    if any(values.shape != (len(policy.action_names),) for values in actions):
        policy.reset()
        return dict(record, record_type="skip", reason="invalid_output_shape",
                    inference_ms=inference_ms, warmup=warmup)
    if any(not np.isfinite(values).all() for values in actions):
        policy.reset()
        return dict(record, record_type="skip", reason="nonfinite_output",
                    inference_ms=inference_ms, warmup=warmup)
    return dict(
        record, record_type="inference", warmup=warmup, inference_ms=inference_ms,
        raw_action=actions[0].tolist(), clipped_action=actions[1].tolist(), target_rad=target.tolist(),
    )


def infer_tick(node, policy, arm_reference, last_used_ns, tick_ns, args):
    """核对单拍输入是否推进，返回可序列化的推理或跳过记录。"""
    record = observation_tick(node.feedback, policy.joint_names, last_used_ns, tick_ns, args)
    if record["record_type"] == "skip":
        return record
    last_used_ns.update(record["source_stamp_ns"])
    return infer_observation(policy, arm_reference, record)


def record_inference(executor, node, policy, arm_reference, stream, args):
    """按固定单调时钟网格处理策略拍，跳过错过的周期并返回成功写入的推理数。"""
    period_ns = round(policy.dt * NS_PER_SECOND)
    started_ns = time.monotonic_ns()
    next_tick_ns = started_ns + period_ns
    last_used_ns = {}
    missed_ticks = 0
    inference_count = 0
    while rclpy.ok():
        now_ns = time.monotonic_ns()
        remaining_s = args.seconds - (now_ns - started_ns) / NS_PER_SECOND
        if remaining_s <= 0.0:
            break
        if now_ns < next_tick_ns:
            until_tick_s = (next_tick_ns - now_ns) / NS_PER_SECOND
            executor.spin_once(timeout_sec=min(until_tick_s, remaining_s))
            continue
        # 只处理当前网格拍，合并此前已过期的拍次。
        dispatch_missed = (now_ns - next_tick_ns) // period_ns
        next_tick_ns += dispatch_missed * period_ns
        record = infer_tick(node, policy, arm_reference, last_used_ns, now_ns, args)
        record["schedule_lag_ms"] = (now_ns - next_tick_ns) / NS_PER_MS
        record["missed_schedule_ticks"] = missed_ticks + dispatch_missed
        write_record(stream, record)
        if record["record_type"] == "inference":
            inference_count += 1
        next_tick_ns += period_ns
        finished_ns = time.monotonic_ns()
        missed_ticks = max(0, (finished_ns - next_tick_ns) // period_ns + 1)
        next_tick_ns += missed_ticks * period_ns
    return inference_count


def main():
    """加载资产并启动订阅，关闭日志与 ROS 后返回退出码。

    有成功推理时返回 0，无成功推理时保留日志并返回 1，捕获中断时返回 130。
    """
    args = arguments()
    policy = CPGTeleCon(args.config.resolve(), args.model)
    input_joints = set(policy.joint_names)
    output_joints = set(policy.action_names)
    if (len(policy.joint_names) != 23 or len(input_joints) != 23
            or len(policy.action_names) != 14 or len(output_joints) != 14
            or not output_joints <= input_joints or policy.history.shape != (10, 85)
            or policy.dt != POLICY_PERIOD_S):
        raise ValueError("站立策略须提供 23 个独立输入轴、14 个对应输出轴、10×85 观测栈和 0.01 秒周期")
    arm_reference = load_arm_reference(args.arm_reference, policy.joint_names[-8:])
    header = metadata(args, policy, arm_reference)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=[])
    node = None
    executor = None
    try:
        node = InferenceNode(policy.joint_names)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        with args.output.open("x", encoding="utf-8") as stream:
            write_record(stream, header)
            inference_count = record_inference(executor, node, policy, arm_reference, stream, args)
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    if inference_count == 0:
        print(f"没有成功推理，已保留采样日志：{args.output}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
