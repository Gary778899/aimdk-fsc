"""用内置 X2 浮动基座 MJCF 计算右臂 MOB 所需的名义动力学量。"""

from pathlib import Path

import mujoco
import numpy as np


NQ, NV = 38, 37
H = 1e-5
MODEL = Path(__file__).resolve().parent / "models" / "x2_dynamics.xml"
RIGHT_ARM = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
)


class Dynamics:
    """从浮动基座和全身关节状态求右臂七轴动力学量，每个实例复用一份计算缓存。"""

    def __init__(self, model_xml=None):
        """加载随包 MJCF 或包含固定工具的 model_xml 文本，读取关节顺序和右臂速度索引。"""
        self.model = (mujoco.MjModel.from_xml_path(str(MODEL)) if model_xml is None
                      else mujoco.MjModel.from_xml_string(model_xml))
        self._data = mujoco.MjData(self.model)
        self.joint_names = tuple(
            self.model.joint(index).name for index in range(1, self.model.njnt)
        )
        arm_ids = [self.model.joint(name).id for name in RIGHT_ARM]
        self.arm_dofs = self.model.jnt_dofadr[arm_ids]

    def terms(self, qpos, qvel):
        """由同一帧状态返回按 RIGHT_ARM 排列的 (动量, 偏置力矩, 质量矩阵变化项)。

        qpos 为 38 维浮动基座位置、wxyz 四元数和全身关节位置。
        qvel 为 37 维基座世界系线速度、基座局部角速度和全身关节速度。
        两组状态中的关节均按 joint_names 排列。状态维度或数值无效时抛出 ValueError。
        三个返回数组各为七维，单位依次为 N·m·s、N·m、N·m。
        """
        qpos = np.asarray(qpos, dtype=np.float64)
        qvel = np.ascontiguousarray(qvel, dtype=np.float64)
        if qpos.shape != (NQ,) or qvel.shape != (NV,):
            raise ValueError("X2 状态需要 38 维 qpos 和 37 维 qvel。")
        if not (np.isfinite(qpos).all() and np.isfinite(qvel).all()):
            raise ValueError("X2 动力学需要有限的 qpos 和 qvel。")

        data = self._data
        arm = self.arm_dofs
        momentum = np.empty((3, NV))
        data.qpos[:] = qpos
        data.qvel[:] = qvel
        mujoco.mj_fwdPosition(self.model, data)
        mujoco.mj_fwdVelocity(self.model, data)
        mujoco.mj_mulM(self.model, data, momentum[0], qvel)
        bias = data.qfrc_bias[arm]

        # 沿原帧速度在构型空间作中心差分，基座四元数交给 MuJoCo 积分。
        for index, delta in enumerate((H, -H), start=1):
            data.qpos[:] = qpos
            mujoco.mj_integratePos(self.model, data.qpos, qvel, delta)
            mujoco.mj_fwdPosition(self.model, data)
            mujoco.mj_mulM(self.model, data, momentum[index], qvel)
        mdot_v = (momentum[1, arm] - momentum[2, arm]) / (2 * H)
        return momentum[0, arm], bias, mdot_v
