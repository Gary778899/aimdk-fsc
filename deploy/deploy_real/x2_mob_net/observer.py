"""X2 右臂七轴动量观测器。"""

import math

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
