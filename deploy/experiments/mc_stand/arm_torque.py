"""双臂关节力矩与可选的 Pinocchio 重力前馈。"""

from pathlib import Path

import numpy as np
import yaml


class ArmTorque:
    """按双臂关节顺序生成软件侧保持力矩和单轴试验脉冲。"""

    def __init__(self, animation_config, joint, torque, start, duration, ramp=0.5):
        """读取保持姿态，配置脉冲幅值（N·m）、时间窗口和单侧渐变时间（s）。"""
        # 交付动画配置重定义了 arm_joints 和 planner。首组与原厂站立
        # 序列中的肩俯仰 0.4 rad、肘 -1.2 rad 及对应实录增益一致。
        loader = yaml.SafeLoader(Path(animation_config).read_text(encoding="utf-8"))
        sections = {}
        try:
            for key, value in loader.get_single_node().value:
                if key.value in ("arm_joints", "planner") and key.value not in sections:
                    sections[key.value] = loader.construct_object(value, deep=True)
        finally:
            loader.dispose()

        joints = sections["arm_joints"]
        self.joint_names = tuple(item["name"] for item in joints)
        self.reference = np.asarray(sections["planner"]["default_pos"], dtype=float)
        self.kp = np.asarray([item["kp"] for item in joints], dtype=float)
        self.kd = np.asarray([item["kd"] for item in joints], dtype=float)
        if len(self.joint_names) != 14 or len(set(self.joint_names)) != 14 or self.reference.shape != (14,):
            raise ValueError("双臂配置应提供 14 个独立关节及对应默认姿态")
        if joint not in self.joint_names:
            raise ValueError(f"双臂配置无此关节：{joint}")
        if not np.isfinite([torque, start, duration, ramp]).all() or min(start, duration, ramp) < 0:
            raise ValueError("脉冲参数须为有限值，起点、时长和渐变时间须非负")
        self.joint_index = self.joint_names.index(joint)
        self.torque = float(torque)
        self.start = float(start)
        self.stop = float(start + duration)
        self.ramp = min(float(ramp), duration / 2)

    def pulse_at(self, time):
        """返回仿真时刻 time 的附加力矩（N·m），使用三次插值完成加卸载。"""
        if not self.start <= time < self.stop:
            return 0.0
        if self.ramp == 0:
            return self.torque
        progress = min(time - self.start, self.stop - time, self.ramp) / self.ramp
        # 沿用原厂 TransitionRetargetInjector 的混合权重 s²(3−2s)。
        return self.torque * progress * progress * (3 - 2 * progress)

    def step(self, position, velocity, time, gravity_torque=None, reference=None):
        """用实测角度和角速度计算 14 轴总力矩及试验轴额外力矩，单位 N·m。

        position、velocity、可选的 gravity_torque 和 reference 均按 joint_names 排列。
        reference 缺省时使用配置中的保持姿态。
        time 为仿真秒，重力与保持力矩按本拍反馈计算，附加力矩按脉冲曲线取值。
        """
        target = self.reference if reference is None else reference
        total = self.kp * (target - position) - self.kd * velocity
        if gravity_torque is not None:
            total += gravity_torque
        added = self.pulse_at(time)
        total[self.joint_index] += added
        return total, added


class PinocchioGravity:
    """用浮动基座 URDF 计算双臂关节的广义重力项。"""

    def __init__(self, urdf, arm_joint_names):
        """加载 URDF 并记录实测关节名称、配置索引和所需双臂力矩索引。"""
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(str(urdf), pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        self.q = pin.neutral(self.model)
        # 跳过 universe 和自由基座。当前 X2 URDF 的其余活动关节均为限位单轴关节。
        self.joint_names = tuple(self.model.names[2:])
        joints = {name: self.model.joints[self.model.getJointId(name)] for name in self.joint_names}
        if any(joint.nq != 1 or joint.nv != 1 for joint in joints.values()):
            raise ValueError("当前重力补偿只支持浮动基座和单配置、单速度关节")
        self.position_indices = [joints[name].idx_q for name in self.joint_names]
        self.torque_indices = [joints[name].idx_v for name in arm_joint_names]

    def step(self, joint_positions, quaternion_wxyz):
        """返回双臂重力前馈（N·m），输入为按名索引的实测角和基座至世界系四元数。

        四元数使用 MuJoCo 的 wxyz 顺序，写入模型时转成 Pinocchio 的 xyzw 顺序。
        浮动基座的平移对重力关节项无影响，保持为零。
        """
        quaternion = np.asarray(quaternion_wxyz, dtype=float)
        norm = np.linalg.norm(quaternion)
        if quaternion.shape != (4,) or not np.isfinite(norm) or norm == 0:
            raise ValueError("基座四元数应为非零、有限的 wxyz 四元数")
        self.q[3:7] = quaternion[[1, 2, 3, 0]] / norm
        self.q[self.position_indices] = [joint_positions[name] for name in self.joint_names]
        gravity = self.pin.computeGeneralizedGravity(self.model, self.data, self.q)
        return gravity[self.torque_indices]
