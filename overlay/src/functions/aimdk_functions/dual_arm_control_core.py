"""单次双臂/夹爪控制的纯计算、反馈校验与源时间监视；不导入 ROS。"""
from dataclasses import dataclass
import math


JOINT_TAGS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
              'wrist_yaw', 'wrist_pitch', 'wrist_roll')
ARM_NAMES = tuple(f'{side}_{tag}_joint' for side in ('left', 'right') for tag in JOINT_TAGS)
URS = 'UPPERBODY_REMOTE_SPLIT'
ARM_POSITION_TOLERANCE = math.radians(3)


class ControlFailure(RuntimeError):
    """控制前置条件或反馈检查失败；不代表物理急停。"""


class FeedbackMonitor:
    def __init__(self, feedback_timeout=.2):
        """初始化反馈监视器。

        feedback_timeout 是接收间隔、源时间停滞及源时间年龄的秒数上限，
        默认 0.2 秒；无效数值抛出 ControlFailure。ROS 时钟停滞上限始终为 0.2 秒。
        """
        if not math.isfinite(feedback_timeout) or feedback_timeout <= 0:
            raise ControlFailure('feedback_timeout must be positive and finite')
        self.feedback_timeout = feedback_timeout
        self.latest = None
        self.source_advanced_at = None
        self.last_ros = None
        self.clock_advanced_at = None

    def accept(self, feedback):
        """接收含源时间与本地接收时间的样本；源时间回退时抛出 ControlFailure。"""
        previous = self.latest
        if previous and feedback.stamp < previous.stamp:
            raise ControlFailure('feedback source clock moved backwards')
        if previous is None or feedback.stamp > previous.stamp:
            self.source_advanced_at = feedback.received
        self.latest = feedback

    def observe_clock(self, now, ros_now):
        """以单调时钟观测 ROS 时钟推进；无效时间或回退时抛出 ControlFailure。"""
        if not math.isfinite(ros_now) or ros_now <= 0:
            raise ControlFailure('invalid ROS clock')
        if self.last_ros is not None and ros_now < self.last_ros:
            raise ControlFailure('ROS clock moved backwards')
        if self.last_ros is None or ros_now > self.last_ros:
            self.clock_advanced_at = now
        self.last_ros = ros_now

    def checked(self, now, ros_now):
        """返回满足各自时限的反馈；失败时抛出含实际年龄及上限的 ControlFailure。"""
        self.observe_clock(now, ros_now)
        fb = self.latest
        if fb is None:
            raise ControlFailure('feedback unavailable')
        ages = {
            'receive gap': (now - fb.received, self.feedback_timeout),
            'source timestamp frozen': (now - self.source_advanced_at, self.feedback_timeout),
            'ROS clock frozen': (now - self.clock_advanced_at, .2),
        }
        failures = [f'{name}={age:.6f}s > {limit:.6f}s'
                    for name, (age, limit) in ages.items() if age > limit]
        if failures:
            raise ControlFailure('; '.join(failures))
        age = ros_now - fb.stamp
        if not -.05 <= age <= self.feedback_timeout:
            raise ControlFailure(f'feedback source/local clock mismatch or stale stamp: {age:.3f}s; '
                              f'allowed [-0.050000, {self.feedback_timeout:.6f}]s')
        return fb



@dataclass(frozen=True)
class Sample:
    """保留解码值、原始源时间、本地单调接收时间和序号的反馈样本。"""
    positions: tuple
    stamp: float
    received: float
    serial: int
    data: dict


def header_data(header):
    """返回消息头原始源时间、测量时间与序号，用于日志，不改写时间。"""
    return dict(stamp_s=header.stamp.sec + header.stamp.nanosec * 1e-9,
                meas_stamp_s=header.meas_stamp.sec + header.meas_stamp.nanosec * 1e-9,
                sequence=header.sequence)


def sample(msg, received, serial, positions, data):
    """由原始消息、单调接收时间及位置构造 Sample；源时间无效时抛出 ControlFailure。"""
    header = header_data(msg.header)
    if not math.isfinite(header['stamp_s']) or header['stamp_s'] <= 0:
        raise ControlFailure('source timestamp must be nonzero and finite')
    return Sample(tuple(positions), header['stamp_s'], received, serial,
                  dict(header=header, **data))


def decode_arm(msg, received, serial):
    """按名称重排完整 14 关节反馈；缺失、重复、故障或非有限值时抛出 ControlFailure。"""
    names = [joint.name for joint in msg.joints]
    if len(names) != 14 or len(set(names)) != 14 or set(names) != set(ARM_NAMES):
        raise ControlFailure(f'expected exactly 14 unique arm joints; observed {names}')
    if msg.state.value != 0:
        raise ControlFailure(f'arm domain error={msg.state.value}')
    found = {joint.name: joint for joint in msg.joints}
    joints = []
    for name in ARM_NAMES:
        joint = found[name]
        if joint.error_code or not all(math.isfinite(v) for v in (
                joint.position, joint.velocity, joint.effort)):
            raise ControlFailure(f'invalid arm joint {name}: error={joint.error_code}')
        joints.append(dict(name=name, position=joint.position, velocity=joint.velocity,
                           effort=joint.effort, error_code=joint.error_code))
    return sample(msg, received, serial, [j['position'] for j in joints],
                  dict(observed_names=names, domain_state=msg.state.value, joints=joints))


def decode_arm_command(msg, received, serial):
    """按名称将MC的HAL命令映射为左7右7 rad；缺失、重复或非有限位置抛出ControlFailure。

    received为单调接收时间，serial为接收序号；返回保留原始源时间的Sample。
    速度、力矩、刚度与阻尼仅记录，不复制到原生位置接口。
    """
    names = [joint.name for joint in msg.joints]
    if len(names) != 14 or len(set(names)) != 14 or set(names) != set(ARM_NAMES):
        raise ControlFailure(f'expected exactly 14 unique arm command joints; observed {names}')
    found = {joint.name: joint for joint in msg.joints}
    positions = [found[name].position for name in ARM_NAMES]
    if not all(math.isfinite(value) for value in positions):
        raise ControlFailure('arm command positions must be finite')
    return sample(msg, received, serial, positions, dict(observed_names=names))


def decode_hand(msg, received, serial, *, optional_claws=False, no_claws=False):
    """校验 CLAW 开度及故障并返回样本；optional_claws 跳过 NONE 空状态和 SDK 灵巧手类型。

    received 为单调接收时间，serial 为接收序号。no_claws 要求收到的反馈为 NONE 空状态。
    无夹爪时返回 None，非法反馈或实际手型与声明冲突时抛出 ControlFailure。
    """
    hands = []
    for side in ('left', 'right'):
        kind = getattr(msg, f'{side}_hand_type').value
        values = getattr(msg, f'{side}_hands')
        if no_claws and (kind != 0 or values):
            raise ControlFailure(f'{side}: 已声明无夹爪，但收到手部反馈 type={kind}, count={len(values)}')
        if optional_claws and ((kind == 0 and not values) or kind in (1, 3, 4)):
            continue
        if kind != 2 or len(values) != 1:
            raise ControlFailure(f'{side}: expected CLAW=2 and one hand; type={kind}, count={len(values)}')
        hand = values[0]
        if (hand.faultcode or not all(math.isfinite(v) for v in (
                hand.position, hand.velocity, hand.effort)) or not 0 <= hand.position <= 1):
            raise ControlFailure(f'{side}: invalid claw feedback, faultcode={hand.faultcode}')
        hands.append(dict(side=side, type=kind, name=hand.name, position=hand.position,
                          velocity=hand.velocity, effort=hand.effort,
                          state=hand.state, faultcode=hand.faultcode,
                          stationary_candidate=hand.state == 0 and abs(hand.velocity) <= .01))
    return (sample(msg, received, serial, [h['position'] for h in hands], dict(hands=hands))
            if hands else None)


class Stream:
    """为各流保留时钟与时效检查及永久错误锁存。"""

    def __init__(self, name, decoder):
        """初始化具名反馈流及错误锁存；decoder 接受消息、单调接收时间和样本序号。"""
        self.name, self.decoder = name, decoder
        self.monitor = FeedbackMonitor()
        self.error = None
        self.serial = 0
        self.first_stamp = None
        self.required = True

    def accept(self, msg, received):
        """解码并接收样本；首次错误永久锁存，后续正常反馈不会清除错误。"""
        self.serial += 1
        try:
            self._accept_sample(self.decoder(msg, received, self.serial))
        except ControlFailure as error:
            self.error = self.error or error

    def _accept_sample(self, value):
        """监视反馈样本 value 的源时间并保留首个时间戳；回退抛出 ControlFailure。"""
        self.monitor.accept(value)
        if self.first_stamp is None:
            self.first_stamp = value.stamp

    def checked(self, now, ros_now):
        """返回接收时效、源时间年龄及推进均有效的样本；无效时抛出 ControlFailure。"""
        if self.error:
            raise ControlFailure(f'{self.name}: {self.error}')
        try:
            value = self.monitor.checked(now, ros_now)
        except ControlFailure as error:
            raise ControlFailure(f'{self.name}: {error}') from error
        if value.stamp <= self.first_stamp:
            raise ControlFailure(f'{self.name}: waiting for source timestamp advancement')
        return value


class TeleopClawStream(Stream):
    """遥操手反馈流；初始采样曾收到有效夹爪时校验其状态、时效和侧别。"""

    def __init__(self, decoder):
        """使用可返回 None 的夹爪解码器，直到首个夹爪样本前允许手反馈缺省。"""
        super().__init__('hand', decoder)
        self.required = False
        self.observation_only = False

    def accept(self, msg, received):
        """接收消息及单调时刻，纯观测时只推进用于原始日志的序号。"""
        if self.observation_only:
            self.serial += 1
        else:
            super().accept(msg, received)

    def _accept_sample(self, value):
        """记录有效手反馈；已收到夹爪样本后侧别变化或丢失报错。"""
        previous = self.monitor.latest
        if previous is not None and (value is None or tuple(
                hand['side'] for hand in value.data['hands']) != tuple(
                hand['side'] for hand in previous.data['hands'])):
            raise ControlFailure('已采样的夹爪反馈侧别改变')
        if value is not None:
            super()._accept_sample(value)
            self.required = True


def decode_urs_mc(msg, received, serial):
    """校验站立、URS/RUNNING 并保留原始源时间；状态不符时抛出 ControlFailure。"""
    action, status = msg.action_info.action_desc, msg.action_info.status.value
    if msg.body_status.value != 1 or action != URS or status != 100:
        raise ControlFailure(f'MC 必须为 body=STAND、URS/RUNNING：'
                             f'body={msg.body_status.value}, action={action}, status={status}')
    return sample(msg, received, serial, (), dict(body=msg.body_status.value,
                  action=action, action_status=status, fsm_raw=msg.fsm_state.current_state))


def joint_target(start, tag, offsets):
    """从完整 rad 起点和左右可选 rad 增量生成目标；None 表示未选侧。

    仅对被选侧的 tag 检查起点和目标限位；其余关节原样保持、不裁剪。
    无效数据、增量超过 10 度或越界时抛出 ControlFailure。
    """
    if (len(start) != 14 or not all(math.isfinite(v) for v in start)
            or tag not in JOINT_TAGS or len(offsets) != 2):
        raise ControlFailure('需要完整 14 关节有限起点、有效 tag 和左右增量')
    from .upper_body_kinematics.parameters import EXECUTION_LIMITS_RAD

    result = list(start)
    for side_index, offset in enumerate(offsets):
        if offset is None:
            continue
        if not math.isfinite(offset) or abs(offset) > math.radians(10):
            raise ControlFailure('单次关节增量绝对值不得超过 10 度，且必须为有限数值')
        index = side_index * 7 + JOINT_TAGS.index(tag)
        lower, upper = EXECUTION_LIMITS_RAD[index]
        target = start[index] + offset
        if not lower <= start[index] <= upper or not lower <= target <= upper:
            raise ControlFailure(f'{ARM_NAMES[index]} 起点 {math.degrees(start[index]):+.6f}° '
                                 f'或目标 {math.degrees(target):+.6f}° 超出范围 '
                                 f'[{math.degrees(lower):+.6f}, {math.degrees(upper):+.6f}]°；'
                                 '不裁剪、不自动调整起点，请核实姿态与机型限位')
        result[index] = target
    return tuple(result)


def gripper_target(hands, side, opening):
    """返回左右夹爪目标开度；未选侧保持采样值，无效参数时抛出 ControlFailure。"""
    if (side not in ('left', 'right', 'both') or len(hands) != 2
            or not all(math.isfinite(v) and 0 <= v <= 1 for v in (*hands, opening))):
        raise ControlFailure('需要有效侧别及两个当前开度和目标开度，范围均为 0..1')
    return tuple(opening if side in (name, 'both') else current
                 for name, current in zip(('left', 'right'), hands))


def interpolate(origin, target, elapsed, duration):
    """以秒为时间单位，返回起终点速度和加速度为零的完整五次插值 rad 目标。"""
    phase = max(0., min(1., elapsed / duration))
    blend = phase ** 3 * (10 - 15 * phase + 6 * phase * phase)
    return tuple(a + (b - a) * blend for a, b in zip(origin, target))


def check_arm(actual, target, tolerance=ARM_POSITION_TOLERANCE):
    """检查全部 14 个有限 rad 位置与目标的误差；超过 tolerance 时抛出 ControlFailure。"""
    if (len(actual) != 14 or len(target) != 14
            or not all(math.isfinite(v) for v in (*actual, *target))):
        raise ControlFailure('双臂反馈和目标必须是 14 个有限位置')
    for name, value, expected in zip(ARM_NAMES, actual, target):
        if abs(value - expected) > tolerance:
            raise ControlFailure(f'{name} 位置误差 {math.degrees(value-expected):+.3f}°，'
                                 f'超过 ±{math.degrees(tolerance):g}°')
