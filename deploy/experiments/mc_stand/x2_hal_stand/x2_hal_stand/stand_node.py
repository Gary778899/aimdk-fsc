"""通过 AimDK HAL 运行 CPGTeleCon 站立和双臂力矩控制。"""

import argparse
import csv
import os
from pathlib import Path
import signal
import sys
import time
import xml.etree.ElementTree as xml
from collections import namedtuple
from concurrent.futures import Future
from functools import partial
from queue import SimpleQueue
from threading import Thread

from aimdk_msgs.msg import JointCommand, JointCommandArray, JointStateArray
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
import yaml


ROBOT = "lx2501_3_t2d5"
JOINT = "right_elbow_joint"
CONTROL_PERIOD = 0.002
HANDOFF_SECONDS = 0.2
Snapshot = namedtuple("Snapshot", "position velocity quaternion gyro skew_s")
Feedback = namedtuple("Feedback", "values stamp_ns receive_ns")


class PolicyWorker:
    """在工作线程中维护 ONNX 策略状态，控制线程仅轮询完成结果。"""

    def __init__(self, infer, timeout_s):
        """启动推理线程，timeout_s 为两次采用有效目标之间允许的秒数。"""
        self.infer = infer
        self.timeout_s = timeout_s
        self.requests = SimpleQueue()
        self.pending = None
        self.last_output = None
        Thread(target=self.run, name="cpgtelecon-policy", daemon=True).start()

    def run(self):
        """串行处理推理请求，将计算异常交给控制线程处理。"""
        while (request := self.requests.get()) is not None:
            result, snapshot, arm_reference = request
            try:
                target = self.infer(snapshot, arm_reference)
            except Exception as error:
                result.set_exception(error)
            else:
                result.set_result(target)

    def update(self, snapshot, arm_reference, due):
        """返回已完成的新目标或空值，超时和推理异常由调用方锁存。"""
        now = time.monotonic()
        if self.last_output is None:
            self.last_output = now
        if now - self.last_output >= self.timeout_s:
            raise TimeoutError("站立策略输出超时")
        target = None
        if self.pending is not None and self.pending.done():
            target = self.pending.result()
            self.pending = None
            self.last_output = now
        if due and self.pending is None:
            self.pending = Future()
            self.requests.put((self.pending, snapshot, arm_reference))
        return target

    def close(self):
        """结束工作线程的请求循环，允许当前推理自行返回。"""
        self.requests.put(None)


class StandController:
    """由同一状态快照计算腿腰位置命令及双臂力矩。"""

    def __init__(self, args):
        """读取项目中的模型、策略及增益，校验 HAL 关节映射。"""
        sys.path.insert(0, str(args.workspace))
        from experiments.mc_stand.arm_torque import ArmTorque, PinocchioGravity
        from experiments.mc_stand.cpgtelecon import CPGTeleCon
        from experiments.mc_stand.random_arm_motion import RandomArmMotion

        params = args.workspace / "mc/bin/mc_param/src/robot" / ROBOT
        model = args.workspace / "sim_mujoco/configuration/robot" / ROBOT / "model_info"
        self.policy = CPGTeleCon(params / "rl/cpgtelecon_config.yaml")
        self.arm = ArmTorque(params / "classic/animation_player.yaml", JOINT,
                             args.torque, args.start, args.duration, args.ramp)
        self.gravity = (PinocchioGravity(params.parent.parent / "urdf/x2_31dof_hand.urdf",
                                         self.arm.joint_names) if args.gravity else None)
        mapping = yaml.safe_load((model / "default.yaml").read_text(encoding="utf-8"))["actual"]
        self.names = {group: tuple(names) for group, names in zip(
            mapping["active_joint_frame_type"], mapping["active_joint_name"], strict=True
        )}
        self.policy_arm_indices = [self.arm.joint_names.index(name) for name in self.policy.joint_names[-8:]]
        self.initial_position = None
        self.preparation_seconds = args.prepare
        self.position = set(self.names["leg"] + self.names["waist"] + self.names["head"])
        head = yaml.safe_load((params / "classic/only_head.yaml").read_text(encoding="utf-8"))["head_joints"]
        self.hold = {item["name"]: (item["position"], item["kp"], item["kd"]) for item in head}
        self.hold["waist_yaw_joint"] = (0.0, 40.0, 8.0)
        idle = yaml.safe_load((params / "classic/idle.yaml").read_text(encoding="utf-8"))
        self.prepare_targets = self.hold | {
            item["name"]: (item["position"], item["kp"], item["kd"])
            for item in idle["default_joints"]["joints"] if item["name"] in self.position
        }
        if (self.position != self.hold.keys() | set(self.policy.action_names)
                or self.position != self.prepare_targets.keys()
                or set(self.names["arm"]) != set(self.arm.joint_names)
                or len(self.position) + len(self.names["arm"]) != 31):
            raise ValueError("腿、腰、头及双臂映射没有完整覆盖 31 个执行关节")
        tree = xml.parse(model / "x2.xml")
        joint_ranges = {joint.attrib["name"]: tuple(map(float, joint.attrib["range"].split()))
                        for joint in tree.findall(".//worldbody//joint[@range]")}
        self.random_motion = None if args.random_seed is None else RandomArmMotion(
            model / "scene.xml", self.arm.joint_names, self.arm.reference, joint_ranges,
            args.random_seed, args.random_scale, args.start, args.seconds - args.prepare,
        )
        self.target_limits = np.array([joint_ranges[name] for name in self.policy.action_names]).T
        controls = {motor.attrib["joint"]: tuple(map(float, motor.attrib["ctrlrange"].split()))
                    for motor in tree.findall("./actuator/motor")}
        self.arm_limits = np.array([controls[name] for name in self.arm.joint_names]).T
        self.target = self.policy.action_q0.copy()
        self.divider = round(self.policy.dt / CONTROL_PERIOD)
        self.policy_tick = 0

    def infer(self, snapshot, arm_reference):
        """从状态快照和手臂参考计算腿腰目标，拒绝非有限或形状错误的动作。"""
        position, velocity, quaternion, gyro, _ = snapshot
        target = self.policy.step(
            [position[name] for name in self.policy.joint_names],
            [velocity[name] for name in self.policy.joint_names],
            gyro, quaternion, arm_reference[self.policy_arm_indices],
        )
        if (target.shape != self.target_limits[0].shape
                or not np.isfinite(self.policy.raw_action).all()
                or not np.isfinite(target).all()):
            raise RuntimeError("控制器计算得到无效策略目标")
        return np.clip(target, *self.target_limits)

    def step(self, snapshot, elapsed, policy_worker=None):
        """返回本拍关节命令和诊断，有工作线程时采用已完成的策略目标。"""
        position, velocity, quaternion, gyro, _ = snapshot
        if self.initial_position is None:
            self.initial_position = position
        prepare = elapsed < self.preparation_seconds
        policy_elapsed = elapsed - self.preparation_seconds
        u = min(1.0, elapsed / self.preparation_seconds)
        blend = u * u * (3.0 - 2.0 * u)
        arm_reference = self.arm.reference if self.random_motion is None else (
            self.random_motion.reference_at(policy_elapsed)
        )
        target = None
        if not prepare:
            due = self.policy_tick % self.divider == 0
            self.policy_tick += 1
            if policy_worker is not None:
                target = policy_worker.update(snapshot, arm_reference, due)
            elif due:
                target = self.infer(snapshot, arm_reference)
            if target is not None:
                self.target = target
        gravity = self.gravity.step(position, quaternion) if self.gravity else np.zeros(len(self.arm.joint_names))
        if prepare:
            arm_reference = (
                np.array([self.initial_position[name] for name in self.arm.joint_names]) * (1.0 - blend)
                + self.arm.reference * blend
            )
        force, added = self.arm.step(
            np.array([position[name] for name in self.arm.joint_names]),
            np.array([velocity[name] for name in self.arm.joint_names]), policy_elapsed, gravity, arm_reference,
        )
        applied = np.clip(force, *self.arm_limits)
        position_targets = self.hold | dict(zip(self.policy.action_names, zip(
            self.target, self.policy.kp, self.policy.kd, strict=True
        ), strict=True))
        commands = {}
        if prepare:
            for name, (target, kp, kd) in self.prepare_targets.items():
                commands[name] = (self.initial_position[name] * (1.0 - blend) + target * blend, 0.0, kp, kd)
        else:
            progress = min(1.0, policy_elapsed / HANDOFF_SECONDS)
            weight = progress * progress * (3.0 - 2.0 * progress)
            for name, target in position_targets.items():
                start = self.prepare_targets[name]
                q, kp, kd = (left * (1.0 - weight) + right * weight
                             for left, right in zip(start, target, strict=True))
                commands[name] = (q, 0.0, kp, kd)
        for name, torque in zip(self.arm.joint_names, applied, strict=True):
            commands[name] = (0.0, torque, 0.0, 0.0)
        elbow = self.arm.joint_index
        if not np.isfinite(self.target).all() or not np.isfinite(applied).all():
            raise RuntimeError("控制器计算得到非有限命令")
        phase = "prepare" if prepare else "policy"
        random_log = ()
        if self.random_motion is not None:
            if policy_elapsed >= self.random_motion.return_start:
                phase = "return"
            elif policy_elapsed >= self.random_motion.start:
                phase = "random_motion"
            elif policy_elapsed >= self.random_motion.approach_start:
                phase = "approach"
            right = self.random_motion.indices
            random_log = (*arm_reference[right], *force[right], *applied[right])
        return commands, (phase, target is not None, added, gravity[elbow], force[elbow], applied[elbow], random_log)


class StandNode(Node):
    """接收各部位反馈并向原厂仿真独占发布完整控制命令。"""

    def __init__(self, controller):
        """创建关节和 IMU 订阅，以及一套 Best Effort HAL 发布端点。"""
        super().__init__("x2_hal_stand")
        self.controller = controller
        self.feedback = {}
        self.feedback_fault = None
        self.takeover = False
        self.interrupt_signal = None
        self.damping_active = False
        self.handoff_confirmed = False
        self.publishers_by_group = {}
        self.message_by_group = {}
        self.subscriptions_by_group = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for group, names in controller.names.items():
            topic = f"/aima/hal/joint/{group}"
            self.publishers_by_group[group] = self.create_publisher(JointCommandArray, f"{topic}/command", qos)
            self.message_by_group[group] = JointCommandArray(joints=[JointCommand(name=name) for name in names])
            self.subscriptions_by_group.append(self.create_subscription(
                JointStateArray, f"{topic}/state", partial(self.on_joints, group), qos))
        self.imu_subscription = self.create_subscription(Imu, "/aima/hal/imu/torso/state", self.on_imu, qos)

    def on_joints(self, group, message):
        """保存一个完整部位的有效关节位置和速度。"""
        state = {joint.name: (joint.position, joint.velocity) for joint in message.joints}
        if (len(message.joints) == len(self.controller.names[group])
                and state.keys() == set(self.controller.names[group])
                and np.isfinite(list(state.values())).all()):
            self.store(group, state, message.header.stamp)
        elif self.takeover:
            self.feedback_fault = f"{group} 关节反馈无效"

    def on_imu(self, message):
        """保存从骨盆到世界的 wxyz 四元数及骨盆系角速度。"""
        q, w = message.orientation, message.angular_velocity
        quaternion = np.array([q.w, q.x, q.y, q.z])
        gyro = np.array([w.x, w.y, w.z])
        if np.isfinite(quaternion).all() and np.isfinite(gyro).all() and 0.9 <= np.linalg.norm(quaternion) <= 1.1:
            self.store("imu", (quaternion, gyro), message.header.stamp)
        elif self.takeover:
            self.feedback_fault = "骨盆 IMU 反馈无效"

    def store(self, group, values, stamp):
        """按来源时间记录最近一次有效反馈，拒收更早消息。"""
        source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous = self.feedback.get(group)
        if previous is None or source_ns > previous.stamp_ns:
            self.feedback[group] = Feedback(values, source_ns, time.monotonic_ns())
        elif source_ns < previous.stamp_ns and self.takeover:
            self.feedback_fault = f"{group} 反馈源时间回退"

    def handle_signal(self, signum, _frame):
        """记下人工中断，或接受已进入阻尼后的仿真交还确认。"""
        if signum == signal.SIGUSR1:
            if self.damping_active:
                self.handoff_confirmed = True
        elif self.interrupt_signal is None:
            self.interrupt_signal = signum

    def check_interrupt(self):
        """抛出收到的中断信号，由发布循环根据接管状态处理。"""
        if self.interrupt_signal is not None:
            raise InterruptedError(f"收到 {signal.Signals(self.interrupt_signal).name}")

    def snapshot(self):
        """复制当前有效的状态快照，反馈暂缺或超过 50 ms 时返回空。"""
        if len(self.feedback) != len(self.controller.names) + 1:
            return None
        now = time.monotonic_ns()
        stamps = [item.stamp_ns for item in self.feedback.values()]
        skew = (max(stamps) - min(stamps)) / 1e9
        if skew > 0.05 or any(now - item.receive_ns > 50_000_000 for item in self.feedback.values()):
            return None
        position, velocity = {}, {}
        for group in self.controller.names:
            for name, (q, dq) in self.feedback[group].values.items():
                position[name], velocity[name] = q, dq
        quaternion, gyro = self.feedback["imu"].values
        return Snapshot(position, velocity, quaternion, gyro, skew)

    def exclusive(self):
        """检查每组命令只有本节点发布且至少有一个匹配订阅端。"""
        return all(
            self.count_publishers(f"/aima/hal/joint/{group}/command") == 1
            and publisher.get_subscription_count() > 0
            for group, publisher in self.publishers_by_group.items()
        )

    def ready(self, wait):
        """等待命令发布权独占、接收端匹配及完整反馈，返回首份状态快照。"""
        deadline = time.monotonic() + wait
        while rclpy.ok() and time.monotonic() < deadline:
            self.check_interrupt()
            rclpy.spin_once(self, timeout_sec=0.01)
            snapshot = self.snapshot()
            if snapshot is not None and self.exclusive():
                return snapshot
        raise RuntimeError("未收到完整新鲜状态，或 HAL 命令端点未独占")

    def publish_commands(self, commands, sequence, damping_tick=None):
        """发布一拍命令并返回成功提交的组，阻尼首拍覆盖全部组。"""
        stamp = self.get_clock().now().to_msg()
        head_tick = sequence if damping_tick is None else damping_tick
        published = []
        for group, names in self.controller.names.items():
            if group == "head" and head_tick % 5:
                continue
            publisher = self.publishers_by_group[group]
            if damping_tick is not None and self.count_publishers(f"/aima/hal/joint/{group}/command") != 1:
                continue
            message = self.message_by_group[group]
            message.header.stamp = stamp
            message.header.sequence = sequence
            for name, joint in zip(names, message.joints, strict=True):
                position, effort, kp, kd = commands[name]
                joint.position = float(position)
                joint.velocity = 0.0
                joint.effort = float(effort)
                joint.stiffness = float(kp)
                joint.damping = float(kd)
            try:
                publisher.publish(message)
            except Exception:
                if damping_tick is None:
                    raise
                # 一组发送失败时，给其余接管组继续发阻尼，失败组按其发布周期重试。
            else:
                published.append(group)
        return "|".join(published)

    def wait_for_tick(self, deadline):
        """在单调时钟拍点前处理反馈，返回实际到达时间。"""
        now = time.monotonic()
        while now < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=deadline - now)
            now = time.monotonic()
        return now

    def hold_damping(self, commands, writer, error, index, started):
        """在原发布端持续发送阻尼，等待操作者确认仿真已结束。"""
        reason = f"{type(error).__name__}: {error}"
        empty_targets = ("",) * len(self.controller.policy.action_names)
        if self.controller.random_motion is not None:
            empty_targets += ("",) * (3 * len(self.controller.random_motion.joint_names))
        first_index = index
        next_tick = time.monotonic()
        while rclpy.ok() and not self.handoff_confirmed:
            now = time.monotonic()
            before_publish = time.monotonic_ns()
            groups = self.publish_commands(commands, index, index - first_index)
            if not self.damping_active:
                self.damping_active = True
                self.get_logger().error(
                    f"已锁存阻尼（{reason}）。确认仿真已结束后执行 kill -USR1 {os.getpid()}"
                )
            if writer is not None:
                try:
                    writer.writerow((
                        index, now - started, before_publish, "", "damping", False,
                        "", "", "", "", "", 0.0,
                        *empty_targets, groups, reason,
                    ))
                except (OSError, csv.Error):
                    writer = None
            index += 1
            next_tick += CONTROL_PERIOD
            if next_tick < now:
                next_tick = now + CONTROL_PERIOD
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def execute(self, args, writer, damping_commands):
        """正常运行返回真，接管后异常则持续发送阻尼，交还后返回假。"""
        self.ready(args.wait)
        started = next_tick = time.monotonic()
        index = 0
        worker = PolicyWorker(self.controller.infer, args.policy_timeout_ms / 1000)
        self.get_logger().info(f"收到仿真反馈，开始浮动基座站立控制（PID {os.getpid()}）")
        try:
            while rclpy.ok():
                now = self.wait_for_tick(next_tick)
                self.check_interrupt()
                if self.feedback_fault is not None:
                    raise RuntimeError(self.feedback_fault)
                elapsed = now - started
                if elapsed >= args.seconds or not rclpy.ok():
                    return True
                snapshot = self.snapshot()
                if snapshot is None or (index % 50 == 0 and not self.exclusive()):
                    raise RuntimeError("反馈中断、来源时钟偏差过大或命令发布权不再独占")
                commands, (phase, infer, added, gravity, effort, applied, random_log) = (
                    self.controller.step(snapshot, elapsed, worker)
                )
                self.check_interrupt()
                before_publish = time.monotonic_ns()
                sequence = index
                index += 1
                self.takeover = True
                groups = self.publish_commands(commands, sequence)
                if sequence == 0 and args.release_file is not None:
                    args.release_file.touch(exist_ok=False)
                writer.writerow((sequence, elapsed, before_publish, snapshot.skew_s, phase, infer,
                                 snapshot.position[JOINT], snapshot.velocity[JOINT], added, gravity,
                                 effort, applied, *self.controller.target, *random_log, groups, ""))
                next_tick += CONTROL_PERIOD
                if next_tick < now:
                    next_tick = now + CONTROL_PERIOD
        except Exception as error:
            if not self.takeover:
                raise
            failure = error
        else:
            return True
        finally:
            worker.close()
        self.hold_damping(damping_commands, writer, failure, index, started)
        return False


def load_damping_commands(path, groups):
    """从 path 读取逐轴正阻尼，返回 groups 中全部关节的命令，配置不匹配时抛出异常。"""
    gains = yaml.safe_load(path.read_text(encoding="utf-8"))["damping_nm_s_per_rad"]
    names = {name for joints in groups.values() for name in joints}
    if not isinstance(gains, dict):
        raise ValueError("damping_nm_s_per_rad 必须是按关节名索引的映射")
    if gains.keys() != names:
        raise ValueError(f"阻尼配置关节名不匹配，缺少 {sorted(names - gains.keys())}，"
                         f"多出 {sorted(gains.keys() - names)}")
    damping = {name: float(gain) for name, gain in gains.items()}
    if any(not np.isfinite(gain) or gain <= 0.0 for gain in damping.values()):
        raise ValueError("各关节阻尼必须为有限正数")
    return {name: (0.0, 0.0, 0.0, gain) for name, gain in damping.items()}


def arguments():
    """读取仿真假设、试验幅值和输出路径，拒绝未隔离的 ROS 域。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=Path("/workspace"), help="项目在容器内的路径")
    parser.add_argument("--output", type=Path, required=True, help="新建的控制日志 CSV")
    parser.add_argument("--seconds", type=float, default=8.0, help="运行时长（墙钟秒）")
    parser.add_argument("--wait", type=float, default=20.0, help="等待仿真就绪的秒数")
    parser.add_argument("--release-file", type=Path, help="首次发完命令后创建文件，释放暂缓的仿真步进")
    parser.add_argument("--damping-config", type=Path, required=True, help="逐轴纯阻尼配置 YAML")
    parser.add_argument("--policy-timeout-ms", type=float, required=True,
                        help="未采用有效策略输出的超时（ms）")
    parser.add_argument("--prepare", type=float, default=0.5, help="从零位进入原厂准备姿态的秒数")
    parser.add_argument("--gravity", action="store_true", help="启用 Pinocchio 重力补偿")
    parser.add_argument("--torque", type=float, default=0.0, help="右肘脉冲幅值（N·m）")
    parser.add_argument("--start", type=float, default=3.0, help="从策略接管到脉冲或随机试验进场的秒数")
    parser.add_argument("--duration", type=float, default=2.0, help="包含加卸载的脉冲总时长")
    parser.add_argument("--ramp", type=float, default=0.5, help="单侧渐变时间（秒）")
    parser.add_argument("--random-seed", type=int, help="启用右臂七轴随机姿态，记录随机种子")
    parser.add_argument("--random-scale", type=float, default=1.0,
                        help="相对工作空间起始姿态的探索范围比例，1 表示完整配置范围")
    args = parser.parse_args()
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not domain.isdecimal() or int(domain) == 0:
        parser.error("必须使用设置了 ROS_LOCALHOST_ONLY=1 的非零隔离仿真 DDS 域")
    if not np.isfinite(args.policy_timeout_ms) or args.policy_timeout_ms <= 0:
        parser.error("--policy-timeout-ms 必须为有限正数")
    if (not np.isfinite((args.seconds, args.wait, args.torque, args.start,
                         args.duration, args.ramp, args.prepare)).all()
            or min(args.seconds, args.wait, args.duration, args.prepare) <= 0
            or args.seconds <= args.prepare or min(args.start, args.ramp) < 0
            or (args.torque and args.prepare + args.start + args.duration > args.seconds)):
        parser.error("试验时序参数无效")
    if args.release_file is not None and args.release_file.exists():
        parser.error("释放标记须使用新的路径")
    if args.random_seed is not None and (
        args.random_seed < 0 or not (0.0 < args.random_scale <= 1.0)
        or args.torque != 0 or args.start < HANDOFF_SECONDS
        or args.prepare + args.start >= args.seconds
    ):
        parser.error("随机动作需要非负种子、有效探索比例和接管后的动作窗口，右肘脉冲须为零")
    return args


def main():
    """初始化实验控制器，执行试验并关闭 ROS 节点。"""
    args = arguments()
    controller = StandController(args)
    damping_commands = load_damping_commands(args.damping_config, controller.names)
    if args.policy_timeout_ms <= 1000 * controller.policy.dt:
        raise ValueError("--policy-timeout-ms 必须大于策略周期")
    random_columns = ()
    if controller.random_motion is not None:
        controller.random_motion.write(args.output.with_name("random_motion.json"))
        random_columns = tuple(
            f"{field}/{joint}"
            for field in ("reference_rad", "requested_nm", "effort_nm")
            for joint in controller.random_motion.joint_names
        )
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    previous_handlers = {}
    try:
        node = StandNode(controller)
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGUSR1):
            previous_handlers[signum] = signal.signal(signum, node.handle_signal)
        with args.output.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("sequence", "elapsed_s", "publish_monotonic_ns", "feedback_skew_s", "phase",
                             "policy_updated", "elbow_rad", "elbow_rad_s", "pulse_nm",
                             "gravity_nm", "arm_requested_nm", "arm_effort_nm",
                             *controller.policy.action_names, *random_columns,
                             "published_groups", "damping_reason"))
            if not node.execute(args, writer, damping_commands):
                raise SystemExit(1)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    main()
