"""生成可复现的右臂七轴随机姿态序列。"""

import json

import numpy as np


# 浮动基座站立时使用的右臂随机采样范围，单位 rad。
RIGHT_ARM_RANGES = {
    "right_shoulder_pitch_joint": (-0.65, 1.35),
    "right_shoulder_roll_joint": (-0.85, 0.0),
    "right_shoulder_yaw_joint": (-0.70, 0.70),
    "right_elbow_joint": (-1.95, -0.55),
    "right_wrist_yaw_joint": (-0.85, 0.85),
    "right_wrist_pitch_joint": (-0.30, 0.30),
    "right_wrist_roll_joint": (-0.40, 0.60),
}
WORKSPACE_START_RAD = (-0.40, -0.35, 0.0, -1.25, 0.0, 0.0, 0.0)
WORKSPACE_MARGIN_M = 0.075
WORKSPACE_MAX_SPEED_M_S = 0.45
RIGHT_ARM_MAX_SPEED_RAD_S = (1.3, 1.0, 1.1, 0.85, 1.5, 1.1, 1.5)
QUINTIC_PEAK_DERIVATIVE = 1.875
APPROACH_SECONDS = 2.0
APPROACH_HOLD_SECONDS = 0.5
RETURN_SECONDS = 3.75


def blend(progress):
    """由 [0, 1] 内的时间进度计算端点速度及加速度为零的五次插值权重。"""
    return progress ** 3 * (10.0 + progress * (-15.0 + 6.0 * progress))


class ArmWorkspace:
    """在交付 MuJoCo 模型上检查随机参考的骨盆系末端位置。"""

    def __init__(self, scene, joint_names):
        """加载 scene，按 joint_names 解析位置地址及 MOB 右手加载点。"""
        import mujoco

        self.mujoco = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.addresses = [self.model.joint(name).qposadr[0] for name in joint_names]
        self.pelvis = self.model.body("pelvis").id
        self.wrist = self.model.body("right_wrist_roll_link").id
        # 与 experiments/mob_x2/end_effector.h 的右手加载点一致。
        self.local_point = np.array((0.0, 0.0, -0.15))

    def point(self, posture):
        """返回名义站立模型在右臂 posture（rad）下的骨盆系末端位置（m）。"""
        self.data.qpos[self.addresses] = posture
        self.mujoco.mj_kinematics(self.model, self.data)
        world = self.data.xpos[self.wrist] + self.data.xmat[self.wrist].reshape(3, 3) @ self.local_point
        return self.data.xmat[self.pelvis].reshape(3, 3).T @ (world - self.data.xpos[self.pelvis])

    def profile(self, source, target):
        """用 65 个五次插值点估算名义 x/z 最小值和单位时长末端峰值速度。"""
        step_count = 64
        weights = blend(np.linspace(0.0, 1.0, step_count + 1))
        points = np.array([self.point(source + weight * (target - source)) for weight in weights])
        min_xz = np.min(points[:, [0, 2]], axis=0)
        peak_speed = float(np.max(np.linalg.norm(np.diff(points, axis=0), axis=1)) * step_count)
        return min_xz, peak_speed


def travel_time(source, target, requested, unit_peak_speed):
    """按关节和 FK 末端限速，将请求的过渡时长延长至足够的秒数。"""
    unit_peak_joint_speed = QUINTIC_PEAK_DERIVATIVE * np.abs(target - source)
    joint_time = float(np.max(unit_peak_joint_speed / RIGHT_ARM_MAX_SPEED_RAD_S))
    # 为离散差分估计保留 2% 速度余量。
    hand_time = unit_peak_speed / (0.98 * WORKSPACE_MAX_SPEED_M_S)
    return max(requested, joint_time, hand_time)


class RandomArmMotion:
    """在固定左臂参考的同时，按预生成的时刻和目标运行右臂。"""

    def __init__(self, scene, joint_names, reference, joint_ranges, seed, scale, start, stop):
        """以 seed 生成随机序列，在接管后 start 秒开始进场，stop 秒结束。

        reference 按双臂 joint_names 排列，joint_ranges 为模型的关节限位。
        scale 为相对工作空间起始姿态的探索范围比例。
        动作窗口为空、范围超出模型或找不到合格过渡时抛出 ValueError。
        """
        self.seed = seed
        self.scale = scale
        self.approach_start = start
        self.joint_names = tuple(RIGHT_ARM_RANGES)
        self.indices = np.array([joint_names.index(name) for name in self.joint_names])
        self.reference = np.array(reference, copy=True)
        self.start_pose = np.array(WORKSPACE_START_RAD)
        nominal = np.asarray(list(RIGHT_ARM_RANGES.values()), dtype=float)
        self.ranges = self.start_pose[:, None] + scale * (nominal - self.start_pose[:, None])
        limits = np.array([joint_ranges[name] for name in self.joint_names])
        if np.any(self.ranges[:, 0] < limits[:, 0]) or np.any(self.ranges[:, 1] > limits[:, 1]):
            raise ValueError("随机动作范围超出模型关节限位")

        workspace = ArmWorkspace(scene, self.joint_names)
        home = self.reference[self.indices]
        _, approach_peak = workspace.profile(home, self.start_pose)
        self.approach_travel = travel_time(home, self.start_pose, APPROACH_SECONDS, approach_peak)
        self.start = start + self.approach_travel + APPROACH_HOLD_SECONDS
        self.return_start = stop - RETURN_SECONDS
        self.duration = self.return_start - self.start
        rng = np.random.default_rng(seed)
        self.segments = []
        elapsed = 0.0
        source = self.start_pose
        while elapsed < self.duration:
            travel = float(rng.uniform(0.9, 2.0))
            hold = float(rng.uniform(0.12, 0.35)) if rng.random() < 0.20 else 0.0
            for _ in range(128):
                target = rng.uniform(self.ranges[:, 0], self.ranges[:, 1])
                min_xz, unit_peak_speed = workspace.profile(source, target)
                if np.all(min_xz > WORKSPACE_MARGIN_M):
                    break
            else:
                raise ValueError("无法在设定关节范围内找到工作空间内的随机姿态过渡")
            travel = travel_time(source, target, travel, unit_peak_speed)
            if elapsed + travel > self.duration:
                break
            hold = min(hold, self.duration - (elapsed + travel))
            peak_joint_speed = QUINTIC_PEAK_DERIVATIVE * np.abs(target - source) / travel
            self.segments.append({"start_s": elapsed, "travel_s": travel, "hold_s": hold,
                                  "target_rad": target.tolist(), "nominal_min_xz_m": min_xz.tolist(),
                                  "nominal_peak_hand_speed_m_s": unit_peak_speed / travel,
                                  "nominal_peak_joint_speed_rad_s": peak_joint_speed.tolist()})
            elapsed += travel + hold
            source = target
        if not self.segments:
            raise ValueError("动作窗口不足以执行一段完整的随机过渡")
        _, return_peak = workspace.profile(source, home)
        self.return_travel = travel_time(source, home, 2.5, return_peak)
        if self.return_travel > RETURN_SECONDS:
            raise ValueError("剩余时间不足以从随机动作平滑返回默认姿态")
        self.starts = np.array([segment["start_s"] for segment in self.segments])
        self.targets = np.array([self.start_pose, *(segment["target_rad"] for segment in self.segments)])

    def reference_at(self, policy_elapsed):
        """由策略接管后经过的墙钟秒数，返回双臂位置参考（rad）。"""
        elapsed = policy_elapsed - self.start
        if policy_elapsed < self.approach_start:
            return self.reference
        output = self.reference.copy()
        if elapsed < 0:
            progress = min(1.0, (policy_elapsed - self.approach_start) / self.approach_travel)
            output[self.indices] += blend(progress) * (self.start_pose - output[self.indices])
            return output
        if policy_elapsed >= self.return_start:
            progress = min(1.0, (policy_elapsed - self.return_start) / self.return_travel)
            output[self.indices] = self.targets[-1] + blend(progress) * (output[self.indices] - self.targets[-1])
            return output
        index = int(np.searchsorted(self.starts, elapsed, side="right")) - 1
        progress = min(1.0, (elapsed - self.starts[index]) / self.segments[index]["travel_s"])
        output[self.indices] = self.targets[index] + blend(progress) * (self.targets[index + 1] - self.targets[index])
        return output

    def write(self, path):
        """将种子、采样范围和完整目标时间表写入新的 JSON 文件。"""
        plan = {"seed": self.seed, "scale": self.scale, "start_after_policy_s": self.start,
                "approach_start_after_policy_s": self.approach_start,
                "approach_travel_s": self.approach_travel,
                "return_start_after_policy_s": self.return_start, "return_travel_s": self.return_travel,
                "nominal_workspace_xz_margin_m": WORKSPACE_MARGIN_M,
                "nominal_max_hand_speed_m_s": WORKSPACE_MAX_SPEED_M_S,
                "max_joint_speed_rad_s": RIGHT_ARM_MAX_SPEED_RAD_S,
                "duration_s": self.duration, "time_basis": "monotonic_wall",
                "joint_names": self.joint_names, "initial_rad": self.start_pose.tolist(),
                "ranges_rad": self.ranges.tolist(), "segments": self.segments}
        with path.open("x", encoding="utf-8") as stream:
            json.dump(plan, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
