"""X2 右臂七轴 MOB 与显式传递隐状态的 CPU MOB-Net 推理。"""

import math
from pathlib import Path

import numpy as np


class MomentumObserver:
    """按相邻采样帧的动量变化估算七轴外力矩。"""

    def __init__(self, gain=100.0):
        """用正的对角增益 gain（s⁻¹）初始化新的试次。"""
        self.gain = gain
        self.previous = None
        self.residual = np.zeros(7)

    def step(self, time_s, momentum, bias, mdot_v, effort, reset=False):
        """输入同帧七轴动力学项及实际驱动力矩，返回 N·m 残差；首帧或 reset 时重置。"""
        rate = effort - bias + mdot_v
        if self.previous is None or reset:
            self.residual.fill(0)
        else:
            last_time, last_p, last_rate = self.previous
            dt = time_s - last_time
            if dt <= 0:
                raise ValueError("同一连续段内时间应严格递增")
            weight = -math.expm1(-self.gain * dt)
            self.residual += weight * ((momentum - last_p) / dt - last_rate - self.residual)
        self.previous = time_s, momentum.copy(), rate
        return self.residual.copy()


def make_features(position, velocity, quaternion_wxyz, gyro, specific_force):
    """从右臂和腰十轴角度/角速度、骨盆至世界旋转、局部角速度与比力构造 32 维输入。"""
    w, x, y, z = quaternion_wxyz / np.linalg.norm(quaternion_wxyz)
    columns = [1 - 2 * (y*y + z*z), 2 * (x*y + w*z), 2 * (x*z - w*y),
               2 * (x*y - w*z), 1 - 2 * (x*x + z*z), 2 * (y*z + w*x)]
    return np.concatenate([position, velocity, columns, gyro, specific_force])


class MobNet:
    """对一个连续试次执行归一化、单步 GRU 和物理单位还原。"""

    def __init__(self, model_path: Path, settings):
        """加载 model_path 对应的 ONNX，读取 manifest 中该权重的归一化与隐状态尺寸。"""
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(model_path), opts, providers=["CPUExecutionProvider"])
        norm = settings["normalization"]
        self.input_mean = np.asarray(norm["input_mean"])
        self.input_std = np.asarray(norm["input_std"])
        self.target_mean = np.asarray(norm["target_mean"], dtype=np.float32)
        self.target_std = np.asarray(norm["target_std"], dtype=np.float32)
        self.hidden = np.zeros((1, 1, settings["model_config"]["hidden_size"]), dtype=np.float32)

    def step(self, features, reset=False):
        """输入单帧 32 维物理量；段首 reset 清空隐状态，返回七轴均值和方差。"""
        if reset:
            self.hidden.fill(0)
        values = ((features - self.input_mean) / self.input_std).astype(np.float32)
        mean, variance, self.hidden = self.session.run(
            ["mean", "variance", "next_hidden"], {"features": values[None, None, :], "hidden": self.hidden}
        )
        return (mean[0, 0] * self.target_std + self.target_mean,
                variance[0, 0] * self.target_std**2)
