"""在承重工装上验证 CPGTeleCon 真机 HAL 控制与异常阻尼。"""

import argparse
from dataclasses import dataclass
import json
import math
import multiprocessing
from pathlib import Path
from queue import SimpleQueue
import signal
import subprocess
import sys
from threading import Event, Thread
import time

from aimdk_msgs.msg import CommonState, DomainErrorState, JointCommand, JointCommandArray, SystemStatus
from aimdk_msgs.srv import GetSystemState
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
import yaml

from cpgtelecon import CPGTeleCon, validate_stand_policy
from infer_stand import (
    ASSET_DIR, NS_PER_MS, NS_PER_SECOND, POLICY_PERIOD_S, Feedback, InferenceNode,
    add_inference_arguments, asset_provenance, infer_observation, load_arm_reference,
    observation_tick,
)


DATA_ROOT = Path("/home/agi/aimdk-fsc/data")
COLLECTION_COMMAND = ("ros2", "run", "data_collection", "collection_control")
HAL_PERIOD_NS = 2 * NS_PER_MS
HOLD_NS = 100 * NS_PER_MS
POLICY_PERIOD_NS = round(POLICY_PERIOD_S * NS_PER_SECOND)
MODE_SERVICE = "/aimdk_5Fmsgs/srv/GetSystemState"
DEVELOP_MC = "Develop_MC"
HARD_INPUT_ISSUES = {
    "missing_joint", "duplicate_joint", "nonfinite_joint_feedback", "nonfinite_imu_feedback",
    "invalid_imu_quaternion", "nonpositive_source_stamp", "source_stamp_regressed",
}
HAL_JOINTS = {
    "leg": tuple(f"{side}_{joint}_joint" for side in ("left", "right") for joint in (
        "hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll",
    )),
    "waist": ("waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"),
    "arm": tuple(f"{side}_{joint}_joint" for side in ("left", "right") for joint in (
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_yaw", "wrist_pitch", "wrist_roll",
    )),
    "head": ("head_yaw_joint", "head_pitch_joint"),
}


@dataclass(frozen=True)
class FeedbackSnapshot:
    """接收线程提交的反馈快照和最近一次推进的有效 IMU。"""

    samples: dict[str, Feedback]
    imu: Feedback | None
    fault: str | None


@dataclass
class TargetHold:
    """保存策略目标、HAL 过渡目标和不可恢复的阻尼原因。"""

    initial_rad: tuple[float, ...]
    blend_duration_ns: int
    accepted_ns: int | None = None
    target_rad: list | None = None
    hal_target_rad: tuple[float, ...] | None = None
    blend_elapsed_ns: int = 0
    reason: str | None = None

    @property
    def blend_progress(self):
        """返回过渡的线性进度，0 对应实测姿态，1 对应完整策略目标。"""
        return self.blend_elapsed_ns / self.blend_duration_ns

    @property
    def blend_weight(self):
        """返回正常命令共用的三次 S 曲线权重。"""
        progress = self.blend_progress
        return progress * progress * (3.0 - 2.0 * progress)

    def latch(self, reason):
        """锁存首个阻尼原因，后续事件保持原值。"""
        if self.reason is None:
            self.reason = reason

    def check_deadline(self, now_ns):
        """在接受候选目标之前检查距上次接受是否已达 100 ms。"""
        if self.accepted_ns is not None and now_ns - self.accepted_ns >= HOLD_NS:
            self.latch("policy_target_timeout")

    def accept(self, now_ns, target_rad):
        """接受有效策略目标，每次最多推进一拍插值，超时或锁存后返回假。"""
        self.check_deadline(now_ns)
        if self.reason is not None:
            return False
        if self.accepted_ns is not None:
            elapsed_ns = min(now_ns - self.accepted_ns, POLICY_PERIOD_NS)
            self.blend_elapsed_ns = min(self.blend_elapsed_ns + elapsed_ns, self.blend_duration_ns)
        self.accepted_ns = now_ns
        self.target_rad = target_rad
        weight = self.blend_weight
        self.hal_target_rad = tuple(
            start * (1.0 - weight) + target * weight
            for start, target in zip(self.initial_rad, target_rad, strict=True)
        )
        return True


def read_gain(raw, label, *, positive=False):
    """将原始值转为增益，非法值以 label 标明位置并抛出 ValueError。"""
    value = float(raw)
    if not math.isfinite(value) or value < 0 or (positive and value == 0):
        raise ValueError(f"{label} 需要{'正数' if positive else '非负数'}")
    return value


def load_control_config(path, policy_config):
    """核对策略与完整 HAL 分组，返回阻尼、保持增益及可选保持角。"""
    config = yaml.safe_load(path.read_text(encoding="utf-8"))["groups"]
    if not {"leg", "waist"} <= config.keys() <= HAL_JOINTS.keys():
        raise ValueError("groups 必须包含 leg 和 waist，可选 arm 和 head")
    action_names = tuple(policy_config["BaseConfig"]["action_seq"])
    if action_names != HAL_JOINTS["leg"] + HAL_JOINTS["waist"][1:]:
        raise ValueError("站立策略必须按腿 12 轴与腰 pitch/roll 的顺序输出")
    robot = policy_config["ACConfig"]["robot"]
    policy_gains = {
        name: (read_gain(kp, f"{name}.kp", positive=True), read_gain(kd, f"{name}.kd"))
        for name, kp, kd in zip(action_names, robot["kps"], robot["kds"], strict=True)
    }
    groups = {group: HAL_JOINTS[group] for group in HAL_JOINTS if group in config}
    damping, hold, hold_positions = {}, {}, {}
    for group, names in groups.items():
        if set(config[group]) != set(names):
            raise ValueError(f"{group} 配置须按 SDK 关节名完整覆盖 {names}")
        for name in names:
            values = config[group][name]
            damping[name] = read_gain(values["stop_damping"], f"{name}.stop_damping", positive=True)
            if name not in policy_gains:
                hold[name] = (read_gain(values["hold_stiffness"], f"{name}.hold_stiffness", positive=True),
                              read_gain(values["hold_damping"], f"{name}.hold_damping"))
                if "hold_position_rad" in values:
                    position = float(values["hold_position_rad"])
                    if not math.isfinite(position):
                        raise ValueError(f"{name}.hold_position_rad 需要有限角度")
                    hold_positions[name] = position
    return groups, damping, hold, policy_gains, hold_positions


def run_policy(connection, config, model, arm_reference_path):
    """在独立进程串行推进 ONNX，向发布端返回结果或推理异常。"""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    with connection:
        try:
            policy = CPGTeleCon(config, model)
            validate_stand_policy(policy)
            arm_reference = load_arm_reference(arm_reference_path, policy.joint_names[-8:])
            connection.send({"record_type": "worker_ready", "model": asset_provenance(policy.model_path)})
            while True:
                observation = connection.recv()
                connection.send(infer_observation(policy, arm_reference, observation))
        except (EOFError, BrokenPipeError):
            return
        except Exception as error:
            connection.send({"record_type": "fault", "reason": f"{type(error).__name__}: {error}"})


class PolicyChannel:
    """将四路有效观测以 100 Hz 提交给推理进程，最多保留一项在途请求。"""

    def __init__(self, connection, joint_names, args):
        """保存 IPC 连接、按策略排序的关节名及输入时序配置。"""
        self.connection = connection
        self.joint_names = joint_names
        self.args = args
        self.ready = False
        self.pending = False
        self.source_stamps = {}
        self.next_request_ns = 0

    def collect(self):
        """取回已完成的消息，过龄推理标记跳过，尚未返回时给出空值。"""
        if not self.connection.poll():
            return None
        result = self.connection.recv()
        kind = result["record_type"]
        if kind == "fault":
            raise RuntimeError(result["reason"])
        if kind == "worker_ready":
            self.ready = True
            return result
        self.pending = False
        if kind == "inference":
            elapsed_ms = (time.monotonic_ns() - result["tick_monotonic_ns"]) / NS_PER_MS
            held = result.get("imu_held", False)
            ages = result["receive_age_ms"]
            if (held and ages["imu"] + elapsed_ms >= self.args.imu_hold_ms
                    or any(age + elapsed_ms > self.args.max_receive_age_ms
                           for source, age in ages.items() if source != "imu" or not held)):
                return dict(result, record_type="skip", reason="result_input_age_exceeded")
        return result

    def submit(self, snapshot, *, allow_held_imu=False):
        """到策略拍点时提交有效观测，返回跳过记录或空值，不补算错过拍。"""
        now_ns = time.monotonic_ns()
        if not self.ready or now_ns < self.next_request_ns:
            return None
        if not self.next_request_ns:
            self.next_request_ns = now_ns
        self.next_request_ns += ((now_ns - self.next_request_ns) // POLICY_PERIOD_NS + 1) * POLICY_PERIOD_NS
        if self.pending:
            return None
        observation = observation_tick(
            snapshot.samples, self.joint_names, self.source_stamps, now_ns, self.args,
            held_imu=snapshot.imu if allow_held_imu else None, imu_hold_ms=self.args.imu_hold_ms,
        )
        if observation["record_type"] == "skip":
            return observation
        self.connection.send(observation)
        self.source_stamps.update(observation["source_stamp_ns"])
        self.pending = True
        return None


class ControlNode(InferenceNode):
    """在同一组 HAL 发布器中选择运行命令或锁存的纯阻尼命令。"""

    def __init__(self, joint_names, groups):
        """订阅策略和接管关节反馈，保留发布端口供接管时创建。"""
        super().__init__(joint_names, node_name="cpgtelecon_control_stand", extra_joints=groups)
        self.groups = groups
        self.command_publishers = {}
        self.messages = {}
        self.enabled = False
        self.interrupt = None
        self.collection_stop_requested = False
        self.collection_stop_thread = None
        self.handoff_required = False
        self.handoff_confirmed = False
        self.feedback_fault = None
        self.feedback_snapshot = FeedbackSnapshot({}, None, None)
        self.feedback_executor_error = None

    def refresh_snapshot(self, imu):
        """提交最新快照给控制线程，已提交的样本映射不再写入。"""
        self.feedback_snapshot = FeedbackSnapshot(self.feedback.copy(), imu, self.feedback_fault)

    def check_feedback_fault(self, source):
        """在接管期间锁存明确无效的反馈，输入暂缺或停帧由超时窗口处理。"""
        issue = self.feedback[source].issue
        if self.enabled and self.feedback_fault is None and issue in HARD_INPUT_ISSUES:
            self.feedback_fault = f"{source}:{issue}"

    def on_joints(self, group, message):
        """解析关节反馈，并识别 SDK 明确报告的接管组异常状态。"""
        super().on_joints(group, message)
        state = message.state.value
        if group in self.groups and state in (
            DomainErrorState.DAMPING, DomainErrorState.POWERDOWN,
            DomainErrorState.DISABLE, DomainErrorState.DISCONNECT,
        ):
            self.feedback[group] = self.feedback[group]._replace(issue=f"hal_group_state_{state}")
            if self.enabled and self.feedback_fault is None:
                self.feedback_fault = f"{group}:hal_group_state_{state}"
        self.check_feedback_fault(group)
        self.refresh_snapshot(self.feedback_snapshot.imu)

    def on_imu(self, message):
        """解析骨盆 IMU，锁存无效姿态或回退时间。"""
        super().on_imu(message)
        self.check_feedback_fault("imu")
        sample = self.feedback["imu"]
        previous = self.feedback_snapshot.imu
        if sample.issue is None and (previous is None or sample.stamp_ns > previous.stamp_ns):
            previous = sample
        self.refresh_snapshot(previous)

    def handle_signal(self, signum, _frame):
        """记录中断和 Ctrl+C 的采集停止请求，阻尼锁存后接受交还确认。"""
        if signum == signal.SIGUSR1:
            if self.handoff_required:
                self.handoff_confirmed = True
        else:
            if signum == signal.SIGINT:
                self.collection_stop_requested = True
            if self.interrupt is None:
                self.interrupt = signal.Signals(signum).name

    def conflicting_groups(self):
        """返回发现其他命令发布者的组，计数排除本节点已创建的发布器。"""
        return tuple(group for group in self.groups
                     if self.count_publishers(f"/aima/hal/joint/{group}/command")
                     > (group in self.command_publishers))

    def create_command_publishers(self):
        """按 SDK 顺序创建接管组的 HAL 命令端口与可复用消息。"""
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for group, names in self.groups.items():
            self.command_publishers[group] = self.create_publisher(
                JointCommandArray, f"/aima/hal/joint/{group}/command", qos,
            )
            self.messages[group] = JointCommandArray(joints=[JointCommand(name=name) for name in names])

    def initial_positions(self, snapshot, now_ns, max_age_ns):
        """返回此次接管组的实测位置，反馈缺失、过龄或异常时返回空值。"""
        positions = {}
        for group in self.groups:
            sample = snapshot.samples.get(group)
            if sample is None or sample.issue is not None or now_ns - sample.receive_ns > max_age_ns:
                return None
            positions.update((name, value[0]) for name, value in sample.values.items())
        return positions

    def publish_group(self, group, commands, sequence):
        """发布一组完整命令并返回发送时间，dry-run 返回空值。"""
        if not self.enabled:
            return None
        message = self.messages[group]
        stamp = self.get_clock().now().to_msg()
        message.header.stamp = stamp
        message.header.sequence = sequence
        for joint in message.joints:
            joint.position, joint.stiffness, joint.damping = commands[joint.name]
            joint.velocity = 0.0
            joint.effort = 0.0
        before_ns = time.monotonic_ns()
        self.command_publishers[group].publish(message)
        return {
            "before_ns": before_ns, "after_ns": time.monotonic_ns(),
            "stamp_ns": stamp.sec * NS_PER_SECOND + stamp.nanosec,
        }


class ControlLog:
    """在发布线程外写 JSONL，保留策略接受与逐组发布的单调时钟。"""

    def __init__(self, stream):
        """使用已打开的输出文件启动写线程。"""
        self.records = SimpleQueue()
        self.error = None
        self.writer = Thread(target=self.write, args=(stream,))
        self.writer.start()

    def write(self, stream):
        """写入接管、每拍和阻尼记录并报告文件异常。"""
        try:
            while (record := self.records.get()) is not None:
                stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
                if record["record_type"] == "notice":
                    stream.flush()
                    print(record["message"], flush=True)
        except (OSError, ValueError) as error:
            self.error = error

    def emit(self, record):
        """将本拍记录交给写线程，日志失败时停止积压。"""
        if self.error is None:
            self.records.put(record)

    def close(self):
        """交还后排空日志队列，等待文件写完。"""
        self.records.put(None)
        self.writer.join()


def spin_feedback(node, executor, stop):
    """持续处理反馈和服务响应，记录异常结束原因供发布线程处理。"""
    try:
        while not stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
    except ExternalShutdownException:
        return
    except Exception as error:
        node.feedback_executor_error = f"{type(error).__name__}: {error}"


def request_system_state(node, client):
    """用节点时钟填写查询时间戳，通过 client 发出请求并返回异步结果。"""
    request = GetSystemState.Request()
    request.header.header.stamp = node.get_clock().now().to_msg()
    return client.call_async(request)


def prepare_develop_mc(node, executor, client, wait_seconds):
    """在 wait_seconds 内查询系统模式，仅在终端确认后调用原厂迁移示例。

    返回假表示操作者取消。查询失败、缺少可交互终端或原厂示例执行失败时抛出异常。
    """
    deadline = time.monotonic() + wait_seconds
    if not client.wait_for_service(timeout_sec=wait_seconds):
        raise RuntimeError(f"未发现系统模式查询服务 {MODE_SERVICE}")
    response = request_system_state(node, client)
    executor.spin_until_future_complete(response, timeout_sec=max(0.0, deadline - time.monotonic()))
    if not response.done():
        response.cancel()
        raise RuntimeError("查询当前系统模式超时")
    status = response.result()
    if status.header.status.value != CommonState.SUCCESS:
        raise RuntimeError(f"查询当前系统模式失败（{status.header.message}）")
    if status.cur_state.casefold() == DEVELOP_MC.casefold():
        return True

    current = f"当前系统模式为 {status.cur_state}（状态 {status.curr_status.value}）"
    if not sys.stdin.isatty():
        raise RuntimeError(f"{current}，切换至 {DEVELOP_MC} 需要在终端确认")
    try:
        reply = input(f"{current}。确认工装已承重并切换至 {DEVELOP_MC}？[y/N] ")
    except EOFError:
        return False
    if reply.strip().casefold() not in ("y", "yes", "是"):
        return False
    result = subprocess.run(["ros2", "run", "py_examples", "migrate_system_state", DEVELOP_MC], check=False)
    if result.returncode:
        raise RuntimeError(f"原厂模式切换失败（migrate_system_state 退出码 {result.returncode}）")
    return True


def wait_for_takeover(node, channel, args, log, mode_client):
    """在启用前预热策略，等待有效首拍和真机模式、关节反馈及端点就绪。"""
    deadline_ns = time.monotonic_ns() + round(args.wait * NS_PER_SECOND)
    max_age_ns = args.max_receive_age_ms * NS_PER_MS
    mode_ready = mode_client is None
    next_query_ns = 0
    response = None
    while rclpy.ok() and time.monotonic_ns() < deadline_ns:
        if node.interrupt is not None:
            raise InterruptedError(node.interrupt)
        if log.error is not None:
            raise log.error
        if node.feedback_executor_error is not None:
            raise RuntimeError(node.feedback_executor_error)
        snapshot = node.feedback_snapshot
        now_ns = time.monotonic_ns()
        if mode_client is not None:
            if response is not None and response.done():
                status = response.result()
                mode_ready = (
                    status.header.status.value == CommonState.SUCCESS
                    and status.cur_state.casefold() == DEVELOP_MC.casefold()
                    and status.curr_status.value == SystemStatus.IN_READY
                )
                response = None
            if response is None and now_ns >= next_query_ns and mode_client.service_is_ready():
                response = request_system_state(node, mode_client)
                next_query_ns = now_ns + NS_PER_SECOND // 2
            if mode_ready and not node.command_publishers and not node.conflicting_groups():
                node.create_command_publishers()
        result = channel.collect()
        if result is not None:
            if result["record_type"] == "worker_ready":
                log.emit(result)
            elif result["record_type"] == "inference" and mode_ready:
                position = node.initial_positions(snapshot, now_ns, max_age_ns)
                endpoints_ready = not args.execute or (
                    node.command_publishers and not node.conflicting_groups()
                    and all(publisher.get_subscription_count() for publisher in node.command_publishers.values())
                )
                if position is not None and endpoints_ready:
                    return result, position
        skipped = channel.submit(node.feedback_snapshot)
        if skipped is not None:
            log.emit(skipped)
        time.sleep(HAL_PERIOD_NS / NS_PER_SECOND)
    raise RuntimeError("等待接管超时，检查模式、HAL 端点、反馈和策略输出")


def collection_status():
    """返回默认采集端点的 STATUS 字典，请求失败或应答格式错误时抛出异常。"""
    reply = subprocess.run(
        [*COLLECTION_COMMAND, "STATUS"], check=True, capture_output=True, text=True, start_new_session=True,
    )
    status = json.loads(reply.stdout)
    if not isinstance(status, dict):
        raise ValueError("采集 STATUS 应答必须是 JSON 对象")
    return status


def stop_collection(session_dir, log):
    """查询采集状态，session_dir 匹配且正在录制时发送 STOP，通过 log 记录结果。"""
    try:
        status = collection_status()
        active_session = status.get("session_dir")
        if status.get("recording_enabled") is not True:
            message = "采集器当前未在录制，跳过 STOP。"
        elif active_session != str(session_dir):
            message = f"当前采集会话 {active_session} 与绑定会话 {session_dir} 不匹配，跳过 STOP。"
        else:
            subprocess.run(
                [*COLLECTION_COMMAND, "STOP"], check=True, capture_output=True, text=True, start_new_session=True,
            )
            message = f"采集会话 {session_dir} 的 STOP 已收到 ACK。"
    except subprocess.CalledProcessError as error:
        detail = (error.stderr or "").strip() or (error.stdout or "").strip()
        message = f"采集 {error.cmd[-1]} 失败：{detail or error}"
    except (OSError, ValueError) as error:
        message = f"采集会话收尾失败：{error}"
    log.emit({"record_type": "notice", "message": message})


def run_control(node, channel, args, log, first, initial_positions,
                damping, hold, policy_gains, hold_positions):
    """从实测姿态调度 HAL 过渡，100 ms 超时或异常后持续阻尼直到显式交还。"""
    state = TargetHold(
        initial_rad=tuple(float(initial_positions[name]) for name in policy_gains),
        blend_duration_ns=max(1, round(args.blend_seconds * NS_PER_SECOND)),
    )
    normal_commands = {name: (float(initial_positions[name]), kp, kd) for name, (kp, kd) in hold.items()}
    damping_commands = {name: (0.0, 0.0, gain) for name, gain in damping.items()}
    started_ns = next_tick_ns = time.monotonic_ns()
    stop_ns = started_ns + round(args.seconds * NS_PER_SECOND) if args.seconds is not None else None
    sequence = 0
    damping_sequence = None
    command_attempted = False
    node.enabled = args.execute
    while rclpy.ok() and not node.handoff_confirmed:
        accepted = None
        conflicts = ()
        try:
            now_ns = time.monotonic_ns()
            if now_ns < next_tick_ns and node.interrupt is None:
                time.sleep((next_tick_ns - now_ns) / NS_PER_SECOND)
            if node.handoff_confirmed:
                break
            snapshot = node.feedback_snapshot
            now_ns = time.monotonic_ns()
            state.check_deadline(now_ns)
            if node.interrupt is not None:
                if not args.execute or not command_attempted:
                    return 130
                state.latch(node.interrupt)
                node.interrupt = None
            if stop_ns is not None and now_ns >= stop_ns:
                if not args.execute:
                    break
                state.latch("trial_duration_elapsed")
            if snapshot.fault is not None:
                state.latch(snapshot.fault)
            if node.feedback_executor_error is not None:
                state.latch(f"feedback_executor_failed: {node.feedback_executor_error}")
            if (args.imu_hold_ms > 0.0 and snapshot.imu is not None
                    and now_ns - snapshot.imu.receive_ns >= args.imu_hold_ms * NS_PER_MS):
                state.latch("imu_hold_timeout")
            if log.error is not None:
                state.latch("control_log_failed")
            if args.execute:
                conflicts = node.conflicting_groups()
                if conflicts:
                    if not command_attempted:
                        raise RuntimeError(f"启用前发现其他 HAL 发布者 {conflicts}")
                    state.latch("competing_hal_publisher")
            if state.reason is None:
                result = first if sequence == 0 else channel.collect()
                if result is not None:
                    if result["record_type"] == "inference":
                        if state.accept(time.monotonic_ns(), result["target_rad"]):
                            accepted = result
                            normal_commands.update(
                                (name, (target, *policy_gains[name]))
                                for name, target in zip(policy_gains, state.hal_target_rad, strict=True)
                            )
                            weight = state.blend_weight
                            for name, target in hold_positions.items():
                                position = initial_positions[name] * (1.0 - weight) + target * weight
                                normal_commands[name] = (position, *hold[name])
                    else:
                        log.emit(result)
                        if result["reason"] in ("invalid_output_shape", "nonfinite_output"):
                            state.latch(result["reason"])
                state.check_deadline(time.monotonic_ns())
            if not command_attempted and state.reason is not None:
                raise RuntimeError(state.reason)
        except Exception as error:
            if not command_attempted:
                raise
            state.latch(f"{type(error).__name__}: {error}")

        damping_state = state.reason is not None
        if damping_state and damping_sequence is None:
            damping_sequence = sequence
        phase = "damping" if damping_state else "new_target" if accepted is not None else "repeat"
        commands = damping_commands if damping_state else normal_commands
        cadence = sequence - damping_sequence if damping_state else sequence
        published = {}
        for group in node.groups:
            if group in conflicts or (group == "head" and cadence % 5):
                continue
            try:
                command_attempted = True
                timing = node.publish_group(group, commands, sequence)
            except Exception as error:
                log.emit({"record_type": "publish_error", "group": group, "sequence": sequence,
                          "reason": f"{type(error).__name__}: {error}"})
                state.latch(f"publish_failed:{group}")
                if not damping_state:
                    break
            else:
                if timing is not None:
                    published[group] = timing
        if damping_state and sequence == damping_sequence:
            node.handoff_required = args.execute
            message = f"已锁存阻尼 {state.reason}。"
            if args.execute:
                pid = multiprocessing.current_process().pid
                message += f"完成控制权交还后，在另一终端运行 kill -USR1 {pid} 结束进程。"
            log.emit({"record_type": "notice", "message": message})
        entry = {
            "record_type": "hal_tick", "sequence": sequence, "phase": phase,
            "tick_monotonic_ns": now_ns, "last_accepted_ns": state.accepted_ns,
            "published": published, "conflicting_groups": conflicts, "damping_reason": state.reason,
            "imu_latest_age_ms": (now_ns - snapshot.imu.receive_ns) / NS_PER_MS if snapshot.imu else None,
        }
        if not damping_state:
            entry["blend_progress"] = state.blend_progress
        if accepted is not None:
            entry["target_rad"] = state.target_rad
            entry["source_stamp_ns"] = accepted["source_stamp_ns"]
            entry["imu_held"] = accepted.get("imu_held", False)
            entry["imu_age_ms"] = accepted["receive_age_ms"]["imu"] + (
                state.accepted_ns - accepted["tick_monotonic_ns"]
            ) / NS_PER_MS
            if not damping_state:
                entry["hal_target_rad"] = state.hal_target_rad
                entry["hal_hold_target_rad"] = {name: normal_commands[name][0] for name in hold}
        log.emit(entry)
        if (args.execute and damping_state and args.collection_session is not None
                and node.collection_stop_requested
                and node.collection_stop_thread is None):
            stop_thread = Thread(
                target=stop_collection, args=(args.collection_session, log), name="collection-stop",
            )
            stop_thread.start()
            node.collection_stop_thread = stop_thread
        if state.reason is None:
            try:
                skipped = channel.submit(node.feedback_snapshot, allow_held_imu=True)
            except Exception as error:
                state.latch(f"{type(error).__name__}: {error}")
            else:
                if skipped is not None:
                    log.emit(skipped)
        sequence += 1
        next_tick_ns += HAL_PERIOD_NS
        finished_ns = time.monotonic_ns()
        if next_tick_ns <= finished_ns:
            next_tick_ns += ((finished_ns - next_tick_ns) // HAL_PERIOD_NS + 1) * HAL_PERIOD_NS
    log.emit({"record_type": "end", "handoff_confirmed": node.handoff_confirmed,
              "damping_reason": state.reason, "monotonic_ns": time.monotonic_ns()})
    return int(state.reason is not None and state.reason != "trial_duration_elapsed")


def arguments():
    """返回板端试次参数，时序或会话路径非法、缺少必填参数时由 argparse 退出。"""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("--execute", action="store_true", help="检查 Develop_MC，按需确认切换并接管 HAL 发布")
    output = parser.add_mutually_exclusive_group(required=True)
    output.add_argument("--output", type=Path, help=f"控制 JSONL 路径，可填绝对路径或 {DATA_ROOT} 下的相对路径")
    output.add_argument("--collection-root", type=Path,
                        help=f"从 STATUS 获取正在录制的会话并写入 control.jsonl，可填绝对路径或 {DATA_ROOT} 下的相对路径")
    parser.add_argument("--collection-session", type=Path,
                        help=f"Ctrl+C 时自动停止的采集会话，可填绝对路径或 {DATA_ROOT} 下的相对路径")
    parser.add_argument("--control-config", type=Path, default=ASSET_DIR / "hal_control.yaml",
                        help="接管组与逐轴增益 YAML（默认使用脚本旁的 hal_control.yaml）")
    add_inference_arguments(parser)
    parser.set_defaults(max_receive_age_ms=15.0, max_source_skew_ms=15.0)
    parser.add_argument("--imu-hold-ms", type=float, default=100.0,
                        help="仅 IMU 短时停滞时可复用的样本年龄上限（ms，默认 100，填 0 禁用）")
    parser.add_argument("--wait", type=float, default=30.0, help="启动时查询模式及随后等待接管各自的时限（秒）")
    parser.add_argument("--seconds", type=float,
                        help="从接管起的运行时长（秒），到期切入阻尼。省略时持续运行，可按 Ctrl+C 切入阻尼")
    parser.add_argument("--blend-seconds", type=float, default=1.0, help="接管插值的名义时长（秒，默认 1）")
    args = parser.parse_args()
    if not math.isfinite(args.imu_hold_ms) or args.imu_hold_ms < 0.0:
        parser.error("--imu-hold-ms 必须为有限非负数")
    for name in ("max_receive_age_ms", "max_source_skew_ms", "wait", "seconds", "blend_seconds"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error(f"--{name.replace('_', '-')} 必须为有限正数")
    if args.collection_root is not None:
        try:
            status = collection_status()
        except subprocess.CalledProcessError as error:
            parser.error(f"采集 STATUS 失败：{error.stderr.strip() or error}")
        except (OSError, ValueError) as error:
            parser.error(f"采集 STATUS 失败：{error}")
        root = (DATA_ROOT / args.collection_root).resolve()
        session_dir = status.get("session_dir")
        session = Path(session_dir) if isinstance(session_dir, str) else Path()
        if (status.get("recording_enabled") is not True or not session.is_absolute()
                or session.resolve().parent != root or not (session / "raw").is_dir()):
            parser.error(f"{root} 下没有可绑定的活动采集会话（STATUS session_dir={session_dir!r}）")
        args.output = session / "control.jsonl"
    else:
        args.output = DATA_ROOT / args.output
    if args.collection_session is not None:
        args.collection_session = DATA_ROOT / args.collection_session
    return args


def main():
    """在 PC2 启动独立推理进程、HAL 反馈及发布循环，返回试次退出码。"""
    args = arguments()
    print(f"控制日志路径：{args.output}", flush=True)
    policy_config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    joint_names = tuple(policy_config["BaseConfig"]["seq"])
    if joint_names != HAL_JOINTS["leg"] + HAL_JOINTS["waist"] + tuple(
        HAL_JOINTS["arm"][index] for index in (0, 1, 2, 3, 7, 8, 9, 10)
    ) or policy_config["BaseConfig"]["dt"] != POLICY_PERIOD_S:
        raise ValueError("策略输入关节清单或周期与当前真机控制入口不匹配")
    groups, damping, hold, gains, hold_positions = load_control_config(args.control_config, policy_config)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    context = multiprocessing.get_context("spawn")
    connection, worker_connection = context.Pipe()
    worker = context.Process(target=run_policy, args=(
        worker_connection, args.config.resolve(), args.model, args.arm_reference,
    ))
    with args.output.open("x", encoding="utf-8") as stream, connection, worker_connection:
        log = ControlLog(stream)
        node = None
        executor = None
        feedback_thread = None
        feedback_stop = Event()
        previous_handlers = {}
        try:
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            node = ControlNode(joint_names, groups)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            mode_client = None
            if args.execute:
                mode_client = node.create_client(GetSystemState, MODE_SERVICE)
                if not prepare_develop_mc(node, executor, mode_client, args.wait):
                    print("已取消模式切换和策略接管。", flush=True)
                    return 1
            for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGUSR1):
                previous_handlers[signum] = signal.signal(signum, node.handle_signal)
            worker.start()
            worker_connection.close()
            feedback_thread = Thread(target=spin_feedback, args=(node, executor, feedback_stop),
                                     name="hal-feedback")
            feedback_thread.start()
            channel = PolicyChannel(connection, joint_names, args)
            log.emit({
                "record_type": "metadata", "schema_version": 1, "execute": args.execute,
                "hold_ns": HOLD_NS, "blend_seconds": args.blend_seconds, "imu_hold_ms": args.imu_hold_ms,
                "run_seconds": args.seconds,
                "collection_session": str(args.collection_session) if args.collection_session is not None else None,
                "groups": groups, "action_names": tuple(gains),
                "worker_pid": worker.pid, "controller_pid": multiprocessing.current_process().pid,
                "max_receive_age_ms": args.max_receive_age_ms, "max_source_skew_ms": args.max_source_skew_ms,
                "assets": {name: asset_provenance(getattr(args, name))
                           for name in ("config", "arm_reference", "control_config")},
                "stop_damping": damping, "hold_gains": hold, "policy_gains": gains,
                "hold_position_rad": hold_positions,
            })
            first, positions = wait_for_takeover(node, channel, args, log, mode_client)
            log.emit({"record_type": "start", "position_rad": positions, "monotonic_ns": time.monotonic_ns()})
            mode = "HAL 控制" if args.execute else "只读演练"
            log.emit({
                "record_type": "notice",
                "message": f"{mode}启动，控制 PID {multiprocessing.current_process().pid}，推理 PID {worker.pid}。",
            })
            return run_control(
                node, channel, args, log, first, positions, damping, hold, gains, hold_positions,
            )
        except (InterruptedError, KeyboardInterrupt):
            return 130
        finally:
            if node is not None and node.collection_stop_thread is not None:
                node.collection_stop_thread.join()
            if feedback_thread is not None:
                feedback_stop.set()
                feedback_thread.join()
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
            for signum, handler in previous_handlers.items():
                signal.signal(signum, handler)
            if worker.pid is not None:
                if worker.is_alive():
                    worker.kill()
                worker.join()
            log.close()


if __name__ == "__main__":
    raise SystemExit(main())
