"""在本机隔离 DDS 域发布 CPGTeleCon 只读推理所需的合成 HAL 反馈。"""

import argparse
import math
import os
from pathlib import Path
import time


NANOSECONDS = 1_000_000_000
PUBLISH_HZ = 200
DISCOVERY_SECONDS = 2.0
JOINT_GROUPS = {"leg": slice(0, 12), "waist": slice(12, 15), "arm": slice(15, 23)}


def arguments():
    """返回发布时长，参数非法或 DDS 环境未隔离时报告用法并退出。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.0, help="合成反馈发布时长（秒，默认 10）")
    args = parser.parse_args()
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not domain.isdecimal() or int(domain) == 0:
        parser.error("必须设置 ROS_LOCALHOST_ONLY=1 和非零 ROS_DOMAIN_ID")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds 必须为有限正数")
    return args.seconds


def main():
    """按策略关节清单发布三组关节状态和骨盆 IMU，按时退出并关闭 ROS。"""
    seconds = arguments()

    import rclpy
    import yaml
    from aimdk_msgs.msg import JointState, JointStateArray
    from builtin_interfaces.msg import Time
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu

    config_path = Path(__file__).resolve().parent / "rl" / "cpgtelecon_config.yaml"
    with config_path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    names = config["BaseConfig"]["seq"]
    default_positions = config["ACConfig"]["robot"]["default_dof_pos"]
    joint_messages = {
        group: JointStateArray(joints=[
            JointState(name=name, position=float(position))
            for name, position in zip(names[indices], default_positions[indices], strict=True)
        ])
        for group, indices in JOINT_GROUPS.items()
    }
    hip = next(joint for joint in joint_messages["leg"].joints if joint.name == "left_hip_pitch_joint")
    hip_neutral = hip.position
    imu = Imu()
    imu.header.frame_id = "synthetic_torso"
    imu.orientation.w = 1.0
    imu.linear_acceleration.z = 9.80665

    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node("cpgtelecon_test_feedback")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        joint_publishers = {
            group: node.create_publisher(JointStateArray, f"/aima/hal/joint/{group}/state", qos)
            for group in JOINT_GROUPS
        }
        imu_publisher = node.create_publisher(Imu, "/aima/hal/imu/torso/state", qos)
        publishers = (*joint_publishers.values(), imu_publisher)
        discovery_deadline = time.monotonic() + DISCOVERY_SECONDS
        while rclpy.ok() and time.monotonic() < discovery_deadline:
            if all(publisher.get_subscription_count() for publisher in publishers):
                break
            time.sleep(0.02)

        node.get_logger().info(f"发布合成 HAL 反馈 {seconds:g} 秒，频率 {PUBLISH_HZ} Hz")
        period_ns = NANOSECONDS // PUBLISH_HZ
        epoch_ns = time.time_ns()
        start_ns = next_tick_ns = time.monotonic_ns()
        sequence = 0
        while rclpy.ok():
            now_ns = time.monotonic_ns()
            elapsed_s = (now_ns - start_ns) / NANOSECONDS
            if elapsed_s >= seconds:
                break
            # 四路消息共用一次采样时间，后续采样由单调时钟推进。
            sec, nanosec = divmod(epoch_ns + now_ns - start_ns, NANOSECONDS)
            stamp = Time(sec=sec, nanosec=nanosec)
            phase = math.tau * elapsed_s
            hip.position = hip_neutral + 0.01 * math.sin(phase)
            hip.velocity = 0.01 * math.tau * math.cos(phase)
            for group, message in joint_messages.items():
                message.header.stamp = stamp
                message.header.meas_stamp = stamp
                message.header.sequence = sequence
                joint_publishers[group].publish(message)
            imu.header.stamp = stamp
            imu_publisher.publish(imu)
            sequence += 1
            next_tick_ns += period_ns
            if next_tick_ns <= now_ns:
                next_tick_ns = now_ns + period_ns
            time.sleep(max(0.0, (next_tick_ns - time.monotonic_ns()) / NANOSECONDS))
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
