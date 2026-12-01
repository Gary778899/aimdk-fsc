#!/usr/bin/env python3
"""在 PC2 只读订阅 HAL，实时显示稳站工况下右臂七轴原始 MOB 残差。"""

import argparse
import csv
import math
import sys
import time
from bisect import bisect_right
from collections import deque
from contextlib import nullcontext
from functools import partial
from pathlib import Path

from dynamics import Dynamics
from hal_replay import CONFIG, read_frame, stream_specs
from stand_mob import INPUTS, StandMob, mob_csv_header, model_with_tools


NS_PER_MS = 1_000_000
AXIS_LABELS = ("ShPitch", "ShRoll", "ShYaw", "Elbow", "WrYaw", "WrPitch", "WrRoll")
STREAM_LABELS = {"arm_state": "臂", "leg_state": "腿", "waist_state": "腰",
                 "head_state": "头", "imu_torso": "骨盆 IMU"}


class LiveMob:
    """收集在线反馈，按臂源时间顺序输出与离线入口同结构的样本。"""

    def __init__(self, streams, mob, max_gap_ns, wait_ns):
        """绑定输入缓存，设置源时间断段间隔和等待配对消息的最长接收时间（ns）。"""
        self.streams = streams
        self.mob = mob
        self.max_gap_ns = max_gap_ns
        self.wait_ns = wait_ns
        self.history_ns = wait_ns + max_gap_ns + mob.max_age_ns
        self.pending = deque()

    def ingest(self, key, message, receive_ns, monotonic_ns):
        """按离线规则校验收到的消息，把有效的臂帧登记为待计算锚点。"""
        stream = self.streams[key]
        previous = len(stream.times)
        read_frame(stream, message, receive_ns, self.max_gap_ns)
        if key == "arm_state" and len(stream.times) > previous:
            self.pending.append((stream.times[-1], monotonic_ns))

    def ready(self, now_ns):
        """等待各流源时间到达锚点或等待超时，依次返回接收时刻和 MOB 样本。"""
        while self.pending:
            source_ns, arrived_ns = self.pending[0]
            if now_ns - arrived_ns < self.wait_ns and any(
                not stream.times or stream.times[-1] < source_ns for stream in self.streams.values()
            ):
                break
            self.pending.popleft()
            yield arrived_ns, self.mob.step(source_ns)

        # 保留截止点前最后一帧，覆盖尚未计算的锚点和配对候选。
        for stream in self.streams.values():
            if stream.times:
                cutoff = stream.times[-1] - self.history_ns
                if self.pending:
                    cutoff = min(cutoff, self.pending[0][0])
                trim = bisect_right(stream.times, cutoff) - 1
                if trim > 0:
                    del stream.times[:trim]
                    del stream.frames[:trim]


def display_line(latest, now_ns, stale_ns):
    """生成当前终端行，未配对、段首和停流均显示状态。"""
    if latest is None:
        return "等待四组 HAL 反馈和骨盆 IMU…"
    arrived_ns, sample = latest
    if now_ns - arrived_ns > stale_ns:
        return "反馈未推进，等待新帧…"
    if sample.missing:
        missing = "、".join(STREAM_LABELS[key] for key in sample.missing)
        return f"配对缺失或过龄：{missing}"
    if sample.dt_ns == 0:
        return f"段 {sample.segment_id} 初始化…"
    values = " ".join(f"{value:+8.3f}" for value in sample.terms[-1])
    return f"N·m {values}  段 {sample.segment_id}"


def run_ros(live, args, output):
    """运行只读 ROS 订阅和稳态时钟定时器，按显示频率刷新终端与可选 CSV。"""
    import rclpy
    from aimdk_msgs.msg import JointStateArray
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu

    class LiveMobNode(Node):
        """接收五路只读反馈，在单线程执行器中配对、计算和刷新终端。"""

        def __init__(self):
            """创建五路 BEST_EFFORT 订阅和 2 ms 计算调度定时器。"""
            super().__init__("x2_live_mob")
            self.latest = None
            self.next_display_ns = 0
            self.display_period_ns = round(1e9 / args.display_hz)
            self.stale_ns = max(100 * NS_PER_MS, 2 * live.wait_ns)
            self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.writer = csv.writer(output) if output is not None else None
            if self.writer is not None:
                self.writer.writerow(mob_csv_header())
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
            for key, stream in live.streams.items():
                kind = Imu if key == "imu_torso" else JointStateArray
                self.create_subscription(kind, stream.topic, partial(self.on_feedback, key), qos)
            self.create_timer(0.002, self.tick, clock=self.steady_clock)

        def on_feedback(self, key, message):
            """把消息按 key 写入缓存，分别记录 ROS 接收时间和本机单调时间。"""
            arrived_ns = time.monotonic_ns()
            live.ingest(key, message, self.get_clock().now().nanoseconds, arrived_ns)

        def tick(self):
            """计算到期锚点并记录每拍结果，按较低频率刷新终端。"""
            now_ns = time.monotonic_ns()
            for item in live.ready(now_ns):
                self.latest = item
                if self.writer is not None:
                    self.writer.writerow(item[1].csv_row())
            if now_ns >= self.next_display_ns:
                line = display_line(self.latest, now_ns, self.stale_ns)
                if sys.stdout.isatty():
                    print("\r\x1b[K" + line, end="", flush=True)
                else:
                    print(line, flush=True)
                if output is not None:
                    output.flush()
                self.next_display_ns = now_ns + self.display_period_ns

    rclpy.init(args=[])
    node = None
    try:
        node = LiveMobNode()
        model = str(args.tools) if args.tools is not None else "裸腕模型"
        print(f"右臂原始 MOB | {model} | 稳站骨盆线速度取零", flush=True)
        print("    " + " ".join(f"{label:>8}" for label in AXIS_LABELS), flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if sys.stdout.isatty():
            print()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    """解析终端、配对和模型参数，启动实时估测并在退出时关闭输出文件。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="保存逐帧 MOB CSV 的新文件路径")
    parser.add_argument("--display-hz", type=float, default=10, help="终端刷新频率（Hz）")
    parser.add_argument("--joint-config", type=Path, default=CONFIG, help="HAL 关节分组 JSON")
    parser.add_argument("--max-age-ms", type=float, default=15, help="最大配对年龄（ms）")
    parser.add_argument("--max-gap-ms", type=float, default=10, help="最大连续源时间间隔（ms）")
    parser.add_argument("--wait-ms", type=float, default=15, help="臂反馈等其他流到达的最长时间（ms）")
    parser.add_argument("--gain", type=float, default=100, help="MOB 增益（s⁻¹）")
    model = parser.add_mutually_exclusive_group(required=True)
    model.add_argument("--bare-wrist", action="store_true", help="使用随包裸腕惯量")
    model.add_argument("--tools", type=Path, help="实物固定工具的安装与惯性参数 JSON")
    args = parser.parse_args()
    if not math.isfinite(args.display_hz) or not 0.1 <= args.display_hz <= 100:
        parser.error("终端刷新频率须在 0.1 至 100 Hz 之间")
    if not math.isfinite(args.gain) or args.gain <= 0:
        parser.error("增益须为正的有限数")
    timing = tuple(value * NS_PER_MS for value in (args.max_age_ms, args.max_gap_ms, args.wait_ms))
    if any(not math.isfinite(value) or value < 1 for value in timing):
        parser.error("配对与等待时间须为至少 1 ns 的有限数")
    max_age_ns, max_gap_ns, wait_ns = map(round, timing)
    try:
        model_xml, _ = model_with_tools(args.tools)
        specs = stream_specs(args.joint_config)
        streams = {key: specs[key] for key in INPUTS}
        mob = StandMob(streams, Dynamics(model_xml), max_age_ns, args.gain)
        live = LiveMob(streams, mob, max_gap_ns, wait_ns)
        output_file = args.output.open("x", newline="", encoding="utf-8") if args.output else nullcontext()
        with output_file as output:
            run_ros(live, args, output)
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as exc:
        parser.exit(1, f"实时 MOB 启动或运行失败：{exc}\n")


if __name__ == "__main__":
    main()
