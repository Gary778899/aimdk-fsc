"""交付版 X2 CPGTeleCon 的独立静止站立 runner。"""

from pathlib import Path

import numpy as np
import onnxruntime as ort
import yaml


def projected_gravity(quaternion_wxyz, roll_offset, pitch_offset):
    """将单位世界重力投到带安装修正的骨盆坐标系，返回 xyz 三分量。

    quaternion_wxyz 为骨盆到世界的姿态，偏置单位为 rad。
    """
    quaternion = np.asarray(quaternion_wxyz, dtype=np.float64)
    norm = np.linalg.norm(quaternion)
    if norm == 0.0:
        raise ValueError("骨盆四元数的模不能为零")
    w, x, y, z = quaternion / norm
    gravity_x = 2 * (w * y - x * z)
    gravity_y = -2 * (w * x + y * z)
    gravity_z = 1 - 2 * (w * w + z * z)

    # 原厂姿态修正为右乘滚转、俯仰偏置。向量变换按逆序应用。
    roll_sin, roll_cos = np.sin(roll_offset), np.cos(roll_offset)
    pitch_sin, pitch_cos = np.sin(pitch_offset), np.cos(pitch_offset)
    gravity_y, gravity_z = (
        roll_cos * gravity_y + roll_sin * gravity_z,
        -roll_sin * gravity_y + roll_cos * gravity_z,
    )
    return np.array([
        pitch_cos * gravity_x - pitch_sin * gravity_z,
        gravity_y,
        pitch_sin * gravity_x + pitch_cos * gravity_z,
    ])


def validate_stand_policy(policy):
    """校验站立策略的输入输出轴数、观测栈与周期，不满足时抛出 ValueError。

    policy 为已构造的 CPGTeleCon 实例，要求 23 个独立输入轴、14 个输出轴且输出
    属于输入、10×85 观测栈和 0.01 秒周期。
    """
    input_joints = set(policy.joint_names)
    output_joints = set(policy.action_names)
    if (len(policy.joint_names) != 23 or len(input_joints) != 23
            or len(policy.action_names) != 14 or len(output_joints) != 14
            or not output_joints <= input_joints
            or policy.history.shape != (10, 85)
            or policy.dt != 0.01):
        raise ValueError("站立策略须提供 23 个独立输入轴、14 个对应输出轴、10×85 观测栈和 0.01 秒周期")


class CPGTeleCon:
    """用原厂 ONNX 从 10 帧观测推理腿腰 14 轴静止站立目标。"""

    def __init__(self, config_path, model_path=None):
        """读取原厂策略 YAML，加载同机型 ONNX，并初始化模型状态。

        config_path 指向 rl/cpgtelecon_config.yaml。model_path 可覆盖
        YAML 中相对于机型目录的模型路径。
        """
        config_path = Path(config_path)
        with config_path.open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        base = config["BaseConfig"]
        ac = config["ACConfig"]
        cpg = config["CPGTeleConConfig"]
        self.joint_names = tuple(base["seq"])
        self.action_names = tuple(base["action_seq"])
        self.dt = float(base["dt"])
        self.frame_stack = ac["infer"]["frame_stack"]
        self.obs_count = base["obs_nums"]
        self.q0 = np.asarray(
            ac["robot"]["default_dof_pos"][:len(self.joint_names)], dtype=np.float32
        )
        action_indices = [self.joint_names.index(name) for name in self.action_names]
        self.action_q0 = self.q0[action_indices]
        self.kp = np.asarray(ac["robot"]["kps"], dtype=np.float64)
        self.kd = np.asarray(ac["robot"]["kds"], dtype=np.float64)
        self.default_kp = ac["robot"]["default_kp"]
        self.default_kd = ac["robot"]["default_kd"]
        self.action_scale = np.asarray(base["action_scale"], dtype=np.float32)
        self.roll_offset = base["imu_roll_offset"]
        self.pitch_offset = base["imu_pitch_offset"]
        self.obs_clip = ac["clips"]["obs_clip"]
        self.action_clip = ac["clips"]["action_clip"]
        self.obs_index = cpg["obs_index"]
        self.obs_scales = cpg["obs_scales"]
        cutoff = np.asarray(cpg["filter"]["q_vel_cutoff_freq"][:len(self.joint_names)])
        # 原厂一阶低通采用 RC = 1/(2πf)，滤波步长常数为 0.01 秒。
        self.velocity_alpha = self.dt / (self.dt + 1.0 / (2 * np.pi * cutoff))

        if model_path is None:
            model_path = config_path.parent.parent / base["policy"]["path"]
        self.model_path = Path(model_path).resolve()
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(self.model_path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name
        self.reset()

    def reset(self):
        """清空关节速度滤波状态、观测栈与前一步动作。"""
        self.filtered_velocity = np.zeros(len(self.joint_names), dtype=np.float64)
        self.history = np.zeros((self.frame_stack, self.obs_count), dtype=np.float32)
        self.observation = np.zeros(self.obs_count, dtype=np.float32)
        self.raw_action = np.zeros(len(self.action_names), dtype=np.float32)
        self.action = self.raw_action.copy()
        self.warmed_up = False

    def _infer_once(self, position, velocity, gyro, quaternion_wxyz, arm_reference):
        """根据本拍实测信号和手臂参考更新观测历史并保存本拍动作。"""
        self.filtered_velocity += self.velocity_alpha * (velocity - self.filtered_velocity)
        sections = {
            "pelvis_omega": gyro * self.obs_scales["ang_vel"],
            "pelvis_gvec": projected_gravity(
                quaternion_wxyz, self.roll_offset, self.pitch_offset
            ),
            "dof_pos": (position - self.q0) * self.obs_scales["dof_pos"],
            "dof_vel": self.filtered_velocity * self.obs_scales["dof_vel"],
            "action": self.action,
            "arm_target_pos": arm_reference,
            # 静止 SD trace 中速度、姿态和高度指令为零，CPG 停在这一相位。
            "q": (0.0, 1.0, 0.0, 1.0),
        }
        for name, values in sections.items():
            start = self.obs_index[name]
            self.observation[start:start + len(values)] = values
        np.clip(self.observation, -self.obs_clip, self.obs_clip, out=self.observation)
        self.history[:-1] = self.history[1:]
        self.history[-1] = self.observation
        self.raw_action = self.session.run(
            [self.output_name], {self.input_name: self.history.reshape(1, -1)}
        )[0][0]
        self.action = np.clip(self.raw_action, -self.action_clip, self.action_clip)

    def step(self, position, velocity, gyro, quaternion_wxyz, arm_reference):
        """返回本拍 14 轴位置目标，顺序为 action_names。

        position 和 velocity 按 joint_names 排列，单位为 rad 和 rad/s。
        gyro 为骨盆系角速度 rad/s，quaternion_wxyz 为骨盆到世界姿态。
        arm_reference 为 joint_names 最后 8 轴的绝对位置参考，单位 rad。
        首拍先用当前状态完成 10 次预热推理，再用当前状态执行正常一拍。
        """
        position = np.asarray(position, dtype=np.float32)
        velocity = np.asarray(velocity, dtype=np.float32)
        gyro = np.asarray(gyro, dtype=np.float32)
        if not self.warmed_up:
            for _ in range(self.frame_stack):
                self._infer_once(position, velocity, gyro, quaternion_wxyz, arm_reference)
            self.warmed_up = True
        self._infer_once(position, velocity, gyro, quaternion_wxyz, arm_reference)
        return self.action_q0 + self.action_scale * self.action
