"""用交付版仿真和 PyTorch 生成的同帧参考验证板端浮动基座 MOB 与两份 GRU。"""

import json
from pathlib import Path

import numpy as np

from dynamics import Dynamics
from observer import MobNet, MomentumObserver, make_features


ROOT = Path(__file__).resolve().parent


def check(name, actual, reference, atol):
    """比较全段数组并输出最大绝对差；超出绝对容差或存在非有限值时抛出异常。"""
    actual = np.asarray(actual)
    np.testing.assert_allclose(actual, reference, atol=atol, rtol=0, equal_nan=False, err_msg=name)
    print(f"{name:24} max_abs={np.max(np.abs(actual - reference)):.3g}")


def main():
    """载入随包挥手帧，验证动力学、缺步重置、特征、GRU 及补偿结果。"""
    settings = json.loads((ROOT / "models/manifest.json").read_text())
    dynamics = Dynamics()
    if list(dynamics.joint_names) != settings["joint_names"]:
        raise ValueError("模型关节顺序与样例不一致")
    joints = np.array([settings["joint_names"].index(name) for name in settings["feature_joints"]])
    models = {name: MobNet(ROOT / f"models/{name}.onnx", model)
              for name, model in settings["models"].items()}
    reference_model = settings["models"]["preset_nll"]
    observer = MomentumObserver(reference_model["gain_s_inv"])
    with np.load(ROOT / "examples/wave.npz", allow_pickle=False) as archive:
        frames = dict(archive)
    result = {key: [] for key in ("momentum", "bias", "mdot_v", "mob", "features", "reset")}
    predictions = {name: [] for name in models}
    for i, stamp in enumerate(frames["time_s"]):
        reset = (i == 0 or frames["segment"][i] != frames["segment"][i - 1]
                 or frames["step"][i] != frames["step"][i - 1] + 1
                 or not np.isclose(stamp - frames["time_s"][i - 1],
                                   reference_model["timestep_s"], rtol=1e-8, atol=1e-12))
        q, v = frames["qpos"][i], frames["qvel"][i]
        p, bias, mdot_v = dynamics.terms(q, v)
        residual = observer.step(stamp, p, bias, mdot_v, frames["effort"][i], reset)
        features = make_features(q[7 + joints], v[6 + joints], frames["quaternion_wxyz"][i],
                                 frames["gyro"][i], frames["specific_force"][i])
        result["momentum"].append(p)
        result["bias"].append(bias)
        result["mdot_v"].append(mdot_v)
        result["mob"].append(residual)
        result["features"].append(features)
        result["reset"].append(reset)
        for name, model in models.items():
            predictions[name].append(model.step(features, reset))
    np.testing.assert_array_equal(result.pop("reset"), frames["reset"])
    for key, values in result.items():
        check(key, values, frames[key], 1e-7)
    for name, outputs in predictions.items():
        mean, variance = np.asarray(outputs).transpose(1, 0, 2)
        check(name + " mean", mean, frames[name + "_mean"], 1e-5)
        check(name + " variance", variance, frames[name + "_variance"], 1e-5)
        check(name + " compensated", result["mob"] - mean, frames["mob"] - frames[name + "_mean"], 1e-5)
    print(f"通过：{len(frames['time_s'])} 帧，{frames['reset'].sum()} 个连续段。")


if __name__ == "__main__":
    main()
