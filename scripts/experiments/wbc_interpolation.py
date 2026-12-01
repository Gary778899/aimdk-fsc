#!/usr/bin/env python3
"""固定 GR00T 源码版本，离线比较 X2 关节渐进与定时插值。"""

import argparse
import csv
from dataclasses import dataclass
import hashlib
import json
import math
import numbers
from pathlib import Path
import sys
import time

import numpy as np
from scipy import interpolate


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'overlay/src/functions'))
from aimdk_functions.dual_arm_control_core import ARM_NAMES
from aimdk_functions.upper_body_cartesian_core import CapturedTarget
from aimdk_functions.upper_body_teleop_analyze import make_model
from aimdk_functions.upper_body_teleop_execution import approach_joints


WBC_COMMIT = '1e1ec4f5f27e6c3e03048f693bd7c60cce04afda'
WBC_SHA256 = '45d98a499d95073598e182826c276a28ad9825064949bd03205040f749808b04'
DT = 1 / 50
HORIZON = 1 / 20
DEFAULT_LOG = Path('log/teleop_approach_20261105_205243/upper_body_1793883170680680026_fbf71a59.jsonl')
DEFAULT_OUT = Path('exports/teleop_gr00t_comparison/interpolation')


@dataclass(frozen=True)
class Event:
    """共同输入的单调相对时间、源序号、事件类型和可选的完整 14 轴目标。"""

    at: float
    seq: int
    kind: str
    joints: np.ndarray | None = None


def load_policy(path):
    """从固定 SHA-256 的官方文件加载插值类，返回原算法并跳过接口模块依赖。"""
    source = path.read_bytes()
    if hashlib.sha256(source).hexdigest() != WBC_SHA256:
        raise ValueError(f'插值源码与官方固定提交 {WBC_COMMIT} 的 SHA-256 不符')
    # 官方基类没有构造状态，gymnasium 仅出现在类型注解。保留两类的完整方法。
    classes = source.decode('utf-8').split('class InterpolationPolicy', 1)[1]
    namespace = dict(Policy=object, np=np, si=interpolate, time_module=time, numbers=numbers)
    exec(compile('from __future__ import annotations\nclass InterpolationPolicy' + classes,
                 str(path), 'exec'), namespace)
    return namespace['InterpolationPolicy']


def x2_step(previous, goal, elapsed, speed):
    """复用生产的推进算法，输入关节单位 rad 与秒，返回补偿前的 14 轴目标。"""
    current = CapturedTarget(tuple(previous), (0., 0.))
    target = CapturedTarget(tuple(goal), (0., 0.))
    stepped, _ = approach_joints(current, target, elapsed, speed)
    return np.asarray(stepped.arm_rad)


def read_trial(path):
    """读取根源事件与发布诊断，返回回放时钟、模型、完整已接受 IK 和日志核对结果。"""
    recorded = path.read_bytes()
    keys = ('metadata', 'online_ik_config', 'command_published', 'ik_accepted', 'input_selected',
            'xr_input', 'execution_target_held', 'snapshot', 'error', 'exit')
    events = {key: [] for key in keys}
    for line in recorded.splitlines():
        row = json.loads(line)
        if row['event'] in events:
            events[row['event']].append((row['monotonic_s'], row['fields']))
    commands = [fields for _, fields in events['command_published']]
    if not commands or 'joint_approach' not in commands[0]:
        raise ValueError('需要记录 joint_approach 的实机遥操执行日志')
    origin = commands[0]['publish_begin_monotonic_s']
    elapsed = commands[-1]['publish_begin_monotonic_s'] - origin
    if tuple(events['snapshot'][0][1]['arm_names']) != ARM_NAMES:
        raise ValueError('日志关节顺序与 X2 关节槽位不一致')
    selected = {f['input_seq']: f for _, f in events['input_selected']}
    received = {f['frame']['seq']: f['frame']['received_monotonic_s'] for _, f in events['xr_input']}
    speed = commands[0]['joint_approach']['speed_rad_s']
    inputs, goals, holds = [], {}, {}
    for at, fields in events['execution_target_held']:
        seq, reason = fields['input_seq'], fields['reason']
        holds[seq] = np.asarray(fields['held_ideal_arm_rad'])
        freeze_time = received[seq] if reason == 'grip_edge' else at
        inputs.append(Event(max(0., freeze_time - origin), seq, reason))
    candidate_diff = 0.
    edge_delta = 0.
    initial = np.asarray(commands[0]['ideal_arm_rad'])
    for _, fields in events['ik_accepted']:
        seq, result = fields['input_seq'], fields['result']
        goal = np.asarray(result['arm_rad'])
        candidates = np.concatenate([result['arms'][side]['candidate_rad'] for side in ('left', 'right')])
        candidate_diff = max(candidate_diff, float(np.max(np.abs(candidates - goal))))
        goals[seq] = goal
        at = fields['accepted_monotonic_s'] - origin
        if selected[seq]['grip_edge']:
            # 本日志 Grip 边沿的接受目标与发布侧冻结一致，首次接管与初始目标一致。
            edge_delta = max(edge_delta, float(np.max(np.abs(goal - holds.get(seq, initial)))))
            kind = 'edge_accepted'
        else:
            kind = 'target'
        inputs.append(Event(max(0., at), seq, kind, goal))
    if edge_delta > 1e-10:
        raise ValueError('日志包含 Grip 边沿的关节重新捕获台阶，需显式区分新接管侧才能回放')
    config = events['online_ik_config'][0][1]
    baseline = check_logged_x2(commands, goals, speed)
    metadata = events['metadata'][0][1]
    baseline.update(log=str(path), source_sha256=hashlib.sha256(recorded).hexdigest(),
                    execution_code_sha256=metadata['code_sha256']['upper_body_teleop_execution.py'],
                    first_origin_delta_deg=math.degrees(float(np.max(np.abs(initial - config['origin_arm_rad'])))),
                    recorded_compensation_enabled=metadata['compensation_enabled'],
                    accepted_candidate_max_delta_deg=math.degrees(candidate_diff),
                    accepted_edge_vs_hold_max_delta_deg=math.degrees(edge_delta),
                    exit=events['exit'][-1][1], errors=[fields for _, fields in events['error']])
    return initial, sorted(inputs, key=lambda event: event.at), elapsed, speed, config, baseline


def check_logged_x2(commands, goals, speed):
    """按实际发布的 dt 和终点重建 X2 命令，返回与日志理想命令的逐轴最大偏差。"""
    ideals = np.asarray([c['ideal_arm_rad'] for c in commands])
    times = np.asarray([c['publish_begin_monotonic_s'] for c in commands])
    replay = [ideals[0]]
    goal_match_errors = []
    for command in commands[1:]:
        info = command['joint_approach']
        goal = np.asarray(command['ik_goal_arm_rad'])
        seq = command['input_seq']
        if not info['paused'] and seq in goals:
            goal_match_errors.append(np.max(np.abs(goal - goals[seq])))
        replay.append(replay[-1] if info['paused'] else x2_step(replay[-1], goal, info['elapsed_s'], speed))
    return dict(samples=len(commands), paused_samples=sum(c['joint_approach']['paused'] for c in commands),
                median_publish_period_ms=float(1000 * np.median(np.diff(times))),
                uncompensated_baseline_max_error_deg=float(np.degrees(np.max(np.abs(replay - ideals)))),
                unpaused_goal_comparisons=len(goal_match_errors),
                unpaused_goal_vs_accepted_max_delta_deg=float(np.degrees(max(goal_match_errors, default=0.))))


def simulate(policy_type, initial, inputs, elapsed, speed, horizon=HORIZON):
    """在共享 50 Hz 时钟下回放目标和冻结事件，返回四种命令、参考和实际消费的事件。

    horizon 为目标接受时刻到请求到达时刻的间隔，单位秒。
    """
    times = np.arange(math.floor(elapsed / DT) + 1) * DT
    modes = ('x2', 'wbc', 'wbc_anchored', 'wbc_last_tick')
    outputs = {mode: [initial] for mode in modes}
    plans = {mode: None for mode in modes[1:]}
    joint_key = 'target_upper_body_pose'
    input_index = 0
    target = initial
    reference, active, consumed = [initial], [False], [None]
    paused = True
    for previous_tick, now in zip(times, times[1:]):
        latest = None
        while input_index < len(inputs) and inputs[input_index].at <= now + 1e-12:
            event = inputs[input_index]
            input_index += 1
            if event.kind != 'target':
                paused, latest = True, None
                plans = dict.fromkeys(plans)
            else:
                paused, latest, target = False, event, event.joints
        outputs['x2'].append(outputs['x2'][-1] if paused else x2_step(outputs['x2'][-1], target, DT, speed))
        cutoffs = dict(wbc=now - 2 * DT, wbc_anchored=now, wbc_last_tick=previous_tick)
        for mode in plans:
            plan = plans[mode]
            previous = outputs[mode][-1]
            if paused:
                outputs[mode].append(previous)
                continue
            if latest is not None:
                if plan is None:
                    init_time = previous_tick if mode == 'wbc_last_tick' else now
                    plan = policy_type(init_time, {joint_key: previous}, max_change_rate=speed)
                    plans[mode] = plan
                plan.set_goal({joint_key: target, 'target_time': latest.at + horizon,
                               'interpolation_garbage_collection_time': cutoffs[mode]})
            outputs[mode].append(plan.get_action(now)[joint_key].copy())
        reference.append(target)
        active.append(not paused)
        consumed.append(latest)
    return dict(times=times, outputs={name: np.asarray(data) for name, data in outputs.items()},
                target=np.asarray(reference), active=np.asarray(active), consumed=consumed)


def describe(values):
    """返回标量或展平向量样本的 RMS、P95 和最大幅值，空样本返回空字典。"""
    array = np.asarray(values)
    if array.size == 0:
        return {}
    absolute = np.abs(array)
    return dict(rms=float(np.sqrt(np.mean(array**2))), p95=float(np.percentile(absolute, 95)),
                maximum=float(np.max(absolute)))


def lag_samples(q, target, moving):
    """在同批活动样本上扫描 0–500 ms 的目标先行量，返回最小位置 RMSE 对应的秒数。"""
    lag_limit = round(.5 / DT)
    indices = np.arange(lag_limit, len(q))
    for shift in range(lag_limit + 1):
        indices = indices[moving[indices - shift]]
    if not len(indices):
        return None
    errors = [np.mean((q[indices] - target[indices - shift]) ** 2) for shift in range(lag_limit + 1)]
    return DT * int(np.argmin(errors))


def metrics(replay, speed, config=None):
    """计算关节指令平滑度、限速、跟踪误差、时移及模型匹配时的名义 TCP 偏差。"""
    target, active = replay['target'], replay['active']
    models = {side: make_model(config, side) for side in ('left', 'right')} if config else {}
    moving_indices = np.flatnonzero(np.diff(active.astype(int)) == -1) + 1
    result = {}
    for name, q in replay['outputs'].items():
        velocities = np.diff(np.degrees(q), axis=0) / DT
        acceleration = np.diff(velocities, axis=0) / DT
        max_speed = np.max(np.abs(velocities), axis=1)
        frequencies = np.fft.rfftfreq(len(velocities), DT)
        spectrum = np.fft.rfft(velocities, axis=0)
        spectrum[frequencies < 5] = 0
        high_frequency = np.fft.irfft(spectrum, len(velocities), axis=0)
        result[name] = dict(
            step_deg=describe(max_speed * DT), acceleration_deg_s2=describe(np.max(np.abs(acceleration), axis=1)),
            axis_velocity_above_5hz_rms_deg_s=describe(high_frequency)['rms'],
            over_limit_ticks=int(np.count_nonzero(max_speed > math.degrees(speed) + 1e-8)),
            maximum_speed_deg_s=float(max(max_speed)), active_joint_error_deg=describe(np.degrees((q - target)[active])),
            active_lag_s=lag_samples(q, target, active), freeze_count=len(moving_indices),
            first_freeze_step_deg=describe(max_speed[moving_indices - 1] * DT),
            max_paused_step_deg=float(max(max_speed[~active[1:]], default=0.) * DT))
        for index, (side, model) in enumerate(models.items()):
            section = slice(index * 7, (index + 1) * 7)
            actual_xyz, actual_rot = model.fk_batch(q[active, section])
            desired_xyz, desired_rot = model.fk_batch(target[active, section])
            cosine = (np.einsum('nij,nij->n', actual_rot, desired_rot) - 1.) / 2.
            result[name][f'{side}_tcp_mm'] = describe(1000 * np.linalg.norm(actual_xyz - desired_xyz, axis=1))
            result[name][f'{side}_tcp_orientation_deg'] = describe(np.degrees(np.arccos(np.clip(cosine, -1., 1.))))
    return result


def reversal_case(initial):
    """以同一初始姿态构造一轴换向、冻结和恢复，返回共同事件流。"""
    offset = np.eye(len(initial))[7]
    return [Event(.503, 1, 'target', initial + np.radians(4) * offset),
            Event(.583, 2, 'target', initial - np.radians(4) * offset),
            Event(.733, 3, 'grip_edge'),
            Event(1.023, 4, 'target', initial + np.radians(1.5) * offset)]


def reversal_details(replay, events):
    """返回单轴开始运动、换向、冻结位置和恢复到 ±0.1° 区间的时刻。"""
    times = replay['times']
    capture = int(np.searchsorted(times, events[2].at))
    report = {}
    for name, q in replay['outputs'].items():
        pos = np.degrees(q[:, 7] - q[0, 7])
        delta = np.diff(pos, prepend=pos[0])
        forward = np.flatnonzero((times >= events[0].at) & (delta > 1e-8))[0]
        reverse = np.flatnonzero((times >= events[1].at) & (delta < -1e-8))[0]
        settled = np.flatnonzero((times >= events[3].at) & (np.abs(pos - 1.5) < .1))[0]
        report[name] = dict(onset_delay_ms=1000 * (times[forward] - events[0].at),
                            reversal_delay_ms=1000 * (times[reverse] - events[1].at),
                            frozen_joint_offset_deg=float(pos[capture]),
                            resume_to_within_0p1deg_ms=1000 * (times[settled] - events[3].at))
    return report


def peak_wbc_step(replay):
    """返回原版 WBC 最大相邻步长所在关节、时钟、输入序号和各方案同帧步长。"""
    q = replay['outputs']['wbc']
    tick, joint = np.unravel_index(np.abs(np.diff(q, axis=0)).argmax(), (len(q) - 1, len(ARM_NAMES)))
    event = replay['consumed'][tick + 1]
    return dict(time_s=float(replay['times'][tick + 1]), joint=ARM_NAMES[joint],
                target_seq=event.seq if event else None, target_time_s=event.at if event else None,
                signed_steps_deg={mode: float(np.degrees(data[tick + 1, joint] - data[tick, joint]))
                                  for mode, data in replay['outputs'].items()})


def save_series(path, replay):
    """导出共同时间、活动状态、消费的目标序号及各方案的具名关节位置，单位 rad。"""
    modes = dict(target=replay['target'], **replay['outputs'])
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'active', 'new_target_seq', 'new_target_time_s',
                         *[f'{mode}:{joint}:rad' for mode in modes for joint in ARM_NAMES]])
        for index, at in enumerate(replay['times']):
            event = replay['consumed'][index]
            writer.writerow([round(at, 9), int(replay['active'][index]),
                             event.seq if event else '', round(event.at, 9) if event else '',
                             *np.concatenate([q[index] for q in modes.values()])])


def plot(path, real, synthetic, speed):
    """绘制真实轨迹中最大速度跳变片段，以及合成换向和冻结的命令曲线。"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    labels = dict(x2='X2', wbc='Decoupled WBC', wbc_anchored='WBC (current-tick anchor)',
                  wbc_last_tick='WBC (previous-tick anchor)')
    figure, axes = plt.subplots(2, 2, figsize=(12, 6.5), constrained_layout=True)
    for replay, (position, velocity), name in zip((real, synthetic), axes, ('Recorded IK input', 'Reversal and hold')):
        times = replay['times']
        q = replay['outputs']['wbc']
        if replay is real:
            tick, joint = np.unravel_index(np.abs(np.diff(q, axis=0)).argmax(), (len(q) - 1, len(ARM_NAMES)))
            window = (max(0., times[tick] - 0.5), min(times[-1], times[tick] + 0.5))
        else:
            joint, window = 7, (.4, 1.25)
        shown = (times >= window[0] - DT) & (times <= window[1] + DT)
        target = np.degrees(replay['target'][:, joint] - q[0, joint])
        held_target = np.where(replay['active'], target, np.nan)
        position.step(times[shown], held_target[shown], where='post', color='0.35',
                      linestyle=':', label='Accepted IK target')
        for mode, joints in replay['outputs'].items():
            movement = np.degrees(joints[:, joint] - q[0, joint])
            style = '--' if mode == 'wbc_last_tick' else '-'
            position.plot(times[shown], movement[shown], linestyle=style, label=labels[mode])
            velocity.plot(times[1:][shown[1:]], (np.diff(movement) / DT)[shown[1:]], linestyle=style)
        position.set(title=f'{name} · {ARM_NAMES[joint]}', ylabel='Joint offset (deg)', xlim=window)
        velocity.set(ylabel='Command velocity (deg/s)', xlim=window)
        for sign in (-1, 1):
            velocity.axhline(sign * math.degrees(speed), color='0.5', linestyle=':', linewidth=.8)
        for axis in (position, velocity):
            axis.set_xlabel('Time (s)')
            axis.grid(alpha=.2)
        position.legend(fontsize='small')
    figure.savefig(path, dpi=170)
    plt.close(figure)


def main():
    """解析输入和输出路径，运行真实及合成回放，生成数据、指标和图。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--policy-source', required=True, type=Path, help='固定版本的官方 interpolation_policy.py')
    parser.add_argument('--log', default=DEFAULT_LOG, type=Path, help='X2 真机控制 JSONL')
    parser.add_argument('--out', default=DEFAULT_OUT, type=Path, help='实验输出目录')
    parser.add_argument('--horizon-ms', type=int, choices=range(20, 51), metavar='20..50',
                        default=round(HORIZON * 1000), help='接受目标后请求到达间隔（毫秒，默认 50）')
    args = parser.parse_args()
    policy = load_policy(args.policy_source)
    initial, events, elapsed, speed, config, baseline = read_trial(args.log)
    horizon = args.horizon_ms / 1000
    real = simulate(policy, initial, events, elapsed, speed, horizon)
    synthetic_events = reversal_case(initial)
    synthetic = simulate(policy, initial, synthetic_events, 1.5, speed, horizon)
    summary = dict(upstream_commit=WBC_COMMIT, upstream_interpolation_sha256=WBC_SHA256,
                   output_hz=1 / DT, wbc_target_horizon_s=horizon, speed_deg_s=math.degrees(speed),
                   input_counts={kind: sum(e.kind == kind for e in events) for kind in sorted({e.kind for e in events})},
                   consumed_goal_ticks=sum(e is not None for e in real['consumed']),
                   real_duration_s=real['times'][-1], real=metrics(real, speed, config),
                   model_sha256=config['model_sha256'], baseline=baseline,
                   synthetic=metrics(synthetic, speed), reversal=reversal_details(synthetic, synthetic_events),
                   real_peak_step=peak_wbc_step(real), synthetic_peak_step=peak_wbc_step(synthetic))
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    save_series(args.out / 'real.csv', real)
    save_series(args.out / 'reversal.csv', synthetic)
    plot(args.out / 'interpolation.png', real, synthetic, speed)


if __name__ == '__main__':
    main()
