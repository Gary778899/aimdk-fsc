"""从已有XR日志对照20 Hz最新帧与设备时间戳插值。"""

import argparse
import ast
from bisect import bisect_left, bisect_right
from collections import Counter
import csv
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


SIDES = ('left', 'right')
NS_PER_MS = 1_000_000
STEP_NS = 50 * NS_PER_MS
TIMEOUT_NS = 500 * NS_PER_MS
SOURCE_BRACKET_LIMIT_NS = 100 * NS_PER_MS
LOOKBACKS_MS = (0, 10, 20, 30, 40, 50)
PHASES_NS = (0, 12_500_000, 25_000_000, 37_500_000)
DETAIL_LOOKBACK_MS = 30
UPSTREAM = '1e1ec4f5f27e6c3e03048f693bd7c60cce04afda'


@dataclass(frozen=True)
class Frame:
    """设备、回调及可消费时刻均为整数纳秒，位置为米，朝向为xyzw。"""

    seq: int
    source_ns: int
    callback_ns: int
    available_ns: int
    identity: tuple
    pressed: tuple
    positions: np.ndarray
    quaternions: np.ndarray


def read_trace(path, threshold):
    """读取一份XR JSONL并返回有设备时间的帧、输入边界和日志摘要。"""
    digest = hashlib.sha256()
    events = Counter()
    raw_frames, acceptance, boundaries = [], {}, []
    device = None
    with path.open('rb') as stream:
        for line in stream:
            digest.update(line)
            row = json.loads(line)
            event, fields = row['event'], row['fields']
            events[event] += 1
            if event == 'metadata':
                device = fields['device_id']
            elif event == 'xr_frame':
                raw_frames.append(fields)
            elif event == 'input_timing':
                acceptance[fields['input_seq']] = round(fields['processing_age_s'] * 1e9)
            elif event == 'sdk_event':
                raw = fields['raw']
                kind = raw['kind']
                events[kind] += 1
                if kind == 'server_disconnected' or (
                    kind == 'device_missing' and raw['device_id'] == device
                ):
                    boundaries.append((round(raw['received_monotonic_s'] * 1e9), kind))
    if not raw_frames:
        raise ValueError(f'{path}没有完整XR帧')
    frames = []
    for fields in raw_frames:
        frame = fields['frame']
        controllers = [frame[side] for side in SIDES]
        callback_ns = round(frame['received_monotonic_s'] * 1e9)
        age_ns = acceptance.get(frame['seq'], 0)
        if (frame['source_time_ns'] is None or not frame['connected'] or frame['head'] is None
                or any(item['tracking_valid'] is False for item in controllers)):
            boundaries.append((callback_ns + age_ns, 'unavailable_frame'))
            continue
        frames.append(Frame(
            seq=frame['seq'], source_ns=frame['source_time_ns'], callback_ns=callback_ns,
            available_ns=callback_ns + age_ns,
            identity=(fields.get('sdk_connection_id'), frame['device_id'], frame['reference_space_id']),
            pressed=tuple(item['grip'] >= threshold for item in controllers),
            positions=np.array([item['pose']['position_m'] for item in controllers]),
            quaternions=Rotation.from_matrix([item['pose']['rotation_matrix']
                                             for item in controllers]).as_quat(),
        ))
    if len(frames) < 3 or any(b.available_ns < a.available_ns for a, b in zip(frames, frames[1:])):
        raise ValueError(f'{path}可用帧不足或消费时刻回退')
    return frames, sorted(boundaries), {
        'path': str(path), 'sha256': digest.hexdigest(), 'event_counts': dict(events),
        'frames': len(frames), 'frames_with_processing_age': len(acceptance),
        'device': device, 'invalid_boundaries': len(boundaries),
    }


def segment_frames(frames, boundaries):
    """以输入边界和Grip变化划分段，返回每帧段起点、边沿与分段原因。"""
    starts, edges, reasons = [], [], Counter()
    cuts = [item[0] for item in boundaries]
    for index, frame in enumerate(frames):
        if index == 0:
            starts.append(0)
            edges.append(any(frame.pressed))
            continue
        previous = frames[index - 1]
        hard_cut = (
            bisect_right(cuts, previous.available_ns) != bisect_right(cuts, frame.available_ns)
            or frame.identity != previous.identity
            or frame.callback_ns - previous.callback_ns > TIMEOUT_NS
            or frame.source_ns <= previous.source_ns
        )
        if hard_cut:
            reasons['input_epoch'] += 1
        edge = frame.pressed != ((False, False) if hard_cut else previous.pressed)
        edges.append(edge)
        if edge:
            reasons['grip'] += 1
        # 遇到较大的设备时钟间隔，仅截断插值段。最新帧仍按接收时限运行。
        jump = frame.source_ns - previous.source_ns > SOURCE_BRACKET_LIMIT_NS
        if jump:
            reasons['source_gap'] += 1
        starts.append(index if hard_cut or edge or jump else starts[-1])
    return starts, edges, dict(reasons)


def nlerp(left, right, alpha):
    """沿最短路径线性插值两组xyzw四元数并归一化，alpha在0到1之间。"""
    aligned = np.where(np.sum(left * right, axis=-1, keepdims=True) < 0, -right, right)
    value = (1 - alpha) * left + alpha * aligned
    return value / np.linalg.norm(value, axis=-1, keepdims=True)


def interpolate(left, right, target_ns):
    """按设备时间对两个同段支点做位置线性插值和姿态NLERP。"""
    if left.source_ns == right.source_ns:
        return left.positions, left.quaternions
    alpha = (target_ns - left.source_ns) / (right.source_ns - left.source_ns)
    return (1 - alpha) * left.positions + alpha * right.positions, nlerp(
        left.quaternions, right.quaternions, alpha,
    )


def load_sonic_source(path):
    """从本机SONIC文件提取纯插值代码与对应行号，无需导入其运行环境。"""
    source = path.read_bytes()
    tree = ast.parse(source, filename=str(path))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in ('_quat_lerp_normalized', '_interp_pose_axis_angle')]
    scope = {'np': np, 'sRot': Rotation}
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(path), 'exec'), scope)
    streamer = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                    and node.name == 'PoseStreamer')
    loop = next(node for node in streamer.body if isinstance(node, ast.FunctionDef)
                and node.name == 'run_once')
    assignments = {node.targets[0].id: node for node in loop.body
                   if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)}
    reference = {name: compile(ast.Expression(body=assignments[name].value), str(path), 'eval')
                 for name in ('denom', 'alpha', 'use_joints')}
    metadata = dict(path=str(path.resolve()), sha256=hashlib.sha256(source).hexdigest(),
                    lines={node.name: node.lineno for node in functions},
                    position_line=assignments['use_joints'].lineno)
    return scope, reference, metadata


def compare_sonic_source(frames, rows, sonic):
    """用已接收的相同支点和目标对照本机SONIC插值，返回最大数值差。"""
    scope, reference, _ = sonic
    count = 0
    position_error = quaternion_error = axis_angle_error = 0.
    for row in rows:
        if row['status'] != 'ok':
            continue
        left, right = frames[row['left']], frames[row['right']]
        position, quaternion = interpolate(left, right, row['target'])
        state = dict(
            curr_stamp_ns=right.source_ns, smpl_joints_np=right.positions,
            self=argparse.Namespace(
                prev_stamp_ns=left.source_ns, next_target_ns=row['target'],
                prev_smpl_joints_np=left.positions,
            ),
        )
        state['denom'] = eval(reference['denom'], scope, state)
        alpha = eval(reference['alpha'], scope, state)
        assert 0 <= alpha <= 1
        state['alpha'] = alpha
        upstream_position = eval(reference['use_joints'], scope, state)
        upstream_quat = np.stack([
            scope['_quat_lerp_normalized'](a, b, alpha)
            for a, b in zip(left.quaternions, right.quaternions)
        ])
        left_rotvec = Rotation.from_quat(left.quaternions).as_rotvec()
        right_rotvec = Rotation.from_quat(right.quaternions).as_rotvec()
        upstream_rotvec = scope['_interp_pose_axis_angle'](left_rotvec, right_rotvec, alpha)
        quaternion_rotation = Rotation.from_quat(quaternion)
        relative = quaternion_rotation * Rotation.from_rotvec(upstream_rotvec).inv()
        count += 1
        position_error = max(position_error, np.max(np.abs(position - upstream_position)))
        quaternion_error = max(quaternion_error, np.max(np.abs(quaternion - upstream_quat)))
        axis_angle_error = max(axis_angle_error, np.max(relative.magnitude()))
    assert position_error < 1e-12 and quaternion_error < 1e-12 and axis_angle_error < 1e-12
    return dict(ticks=count, hand_poses=2 * count,
                max_position_component_error_m=float(position_error),
                max_quaternion_component_error=float(quaternion_error),
                max_rotation_error_via_smpl_axis_angle_rad=float(axis_angle_error))


def angle_deg(left, right):
    """计算两组单位四元数的最短相对角，返回度。"""
    dot = np.abs(np.sum(left * right, axis=-1))
    return np.degrees(2 * np.arccos(np.clip(dot, 0, 1)))


def stats(values):
    """返回标量样本的数量、中位数、95分位和最大值，空样本只返回数量。"""
    if not len(values):
        return {'n': 0}
    return dict(n=len(values), p50=float(np.median(values)),
                p95=float(np.percentile(values, 95)), max=float(np.max(values)))


def calibrate_clock(frames):
    """用首个接收秒拟合固定设备到本机单调时钟偏移，返回整数纳秒。"""
    start_ns = frames[0].callback_ns
    base_ns = start_ns - frames[0].source_ns
    offsets_ns = [item.callback_ns - item.source_ns - base_ns for item in frames
                  if item.callback_ns < start_ns + 1000 * NS_PER_MS]
    return base_ns + round(np.median(offsets_ns))


def held_out_geometry(frames, starts):
    """每隔5帧留出一个真实样本，返回同段上一帧与双支点重建的误差和等待。"""
    errors = {side: {'previous_mm': [], 'interpolated_mm': [], 'previous_deg': [],
                     'interpolated_deg': [], 'wait_ms': []} for side in SIDES}
    for index in range(2, len(frames) - 1, 5):
        left, actual, right = frames[index - 1:index + 2]
        if starts[index - 1] != starts[index + 1]:
            continue
        position, rotation = interpolate(left, right, actual.source_ns)
        previous_angle = angle_deg(left.quaternions, actual.quaternions)
        interpolated_angle = angle_deg(rotation, actual.quaternions)
        for hand, side in enumerate(SIDES):
            if not actual.pressed[hand]:
                continue
            errors[side]['previous_mm'].append(
                np.linalg.norm(left.positions[hand] - actual.positions[hand]) * 1000)
            errors[side]['interpolated_mm'].append(
                np.linalg.norm(position[hand] - actual.positions[hand]) * 1000)
            errors[side]['previous_deg'].append(previous_angle[hand])
            errors[side]['interpolated_deg'].append(interpolated_angle[hand])
            errors[side]['wait_ms'].append((right.available_ns - actual.available_ns) / NS_PER_MS)
    return {side: {name: stats(values) for name, values in row.items()}
            for side, row in errors.items()}


def replay(frames, boundaries, starts, edges, clock_offset_ns, phase_ns, lookback_ms):
    """在固定本机20 Hz时刻消费已到达帧，返回各周期候选、支点及失败原因。"""
    available_ns = [frame.available_ns for frame in frames]
    source_ns = [frame.source_ns for frame in frames]
    cuts = [item[0] for item in boundaries]
    first_tick = frames[0].callback_ns + 1000 * NS_PER_MS + phase_ns
    output = []
    consumed = -1
    for tick in range(first_tick, available_ns[-1] + 1, STEP_NS):
        current = bisect_right(available_ns, tick) - 1
        newest = frames[current]
        target = tick - clock_offset_ns - lookback_ms * NS_PER_MS
        fresh = (tick - newest.callback_ns <= TIMEOUT_NS
                 and bisect_right(cuts, tick) == bisect_right(cuts, newest.available_ns))
        take_latest = fresh and current > consumed and not edges[current]
        consumed = current
        row = dict(tick=tick, target=target, current=current, latest=take_latest,
                   left=None, right=None, status='stale' if not fresh else 'no_right')
        if fresh:
            start = starts[current]
            right = bisect_left(source_ns, target, lo=start, hi=current + 1)
            if right <= current:
                left = right if source_ns[right] == target else right - 1
                row['status'] = 'before_segment'
                if left >= start:
                    row.update(left=left, right=right, status='ok')
                    assert starts[left] == starts[right] == start
        output.append(row)
    return output


def second_differences(positions, quaternions, triplets):
    """按triplets布尔掩码选出连续三拍，返回毫米和世界系旋转向量角度的二阶差分。"""
    rotations = Rotation.from_quat(quaternions)
    increments = (rotations[1:] * rotations[:-1].inv()).as_rotvec()
    return {
        'second_difference_mm': stats(
            np.linalg.norm(np.diff(positions, n=2, axis=0)[triplets], axis=1) * 1000),
        'second_difference_deg': stats(
            np.degrees(np.linalg.norm(np.diff(increments, axis=0)[triplets], axis=1))),
    }


def paired_geometry(frames, starts, rows):
    """在两方法都输出的连续Grip采样点比较位姿差异与离散二阶差分。"""
    result = {}
    for hand, side in enumerate(SIDES):
        differences_mm, differences_deg = [], []
        steps, positions, quaternions = [], [], []
        for row in rows:
            current = row['current']
            if not row['latest'] or row['status'] != 'ok' or not frames[current].pressed[hand]:
                continue
            latest = frames[current]
            progress, orientation = interpolate(frames[row['left']], frames[row['right']], row['target'])
            differences_mm.append(np.linalg.norm(latest.positions[hand] - progress[hand]) * 1000)
            differences_deg.append(angle_deg(latest.quaternions[hand], orientation[hand]))
            steps.append((row['tick'], starts[current]))
            positions.append((latest.positions[hand], progress[hand]))
            quaternions.append((latest.quaternions[hand], orientation[hand]))
        result[side] = {'between_methods_mm': stats(differences_mm),
                        'between_methods_deg': stats(differences_deg)}
        if len(steps) >= 3:
            ticks, segments = np.array(steps).T
            consecutive = (np.diff(ticks) == STEP_NS) & (np.diff(segments) == 0)
            triplets = consecutive[1:] & consecutive[:-1]
            for method, samples_xyz, samples_q in zip(('latest', 'interpolated'),
                                                      np.array(positions).transpose(1, 0, 2),
                                                      np.array(quaternions).transpose(1, 0, 2)):
                result[side][method] = second_differences(samples_xyz, samples_q, triplets)
    return result


def hold_missing_poses(frames, starts, rows):
    """按段起点重建两种逐拍位姿，首拍用原始位姿重置，失效节拍返回空值。"""
    outputs = []
    segment = None
    for row in rows:
        if row['status'] == 'stale':
            segment = None
            outputs.append(None)
            continue
        current = row['current']
        new_segment = starts[current] != segment
        if new_segment:
            segment = starts[current]
            seed = frames[segment]
            assert seed.available_ns <= row['tick']
            latest_pose = held_pose = (seed.positions, seed.quaternions)
        if row['latest']:
            frame = frames[current]
            latest_pose = (frame.positions, frame.quaternions)
        holding = row['status'] != 'ok'
        if not holding:
            held_pose = interpolate(frames[row['left']], frames[row['right']], row['target'])
        outputs.append(dict(segment=segment, latest=latest_pose, with_hold=held_pose,
                            holding=holding, raw_reset_hold=holding and new_segment))
    return outputs


def hold_geometry(frames, rows, outputs):
    """统计每侧Grip节拍覆盖与最长保持，并对两方法的共同连续三拍计算差分。"""
    result = {}
    for hand, side in enumerate(SIDES):
        active = [index for index, row in enumerate(rows) if frames[row['current']].pressed[hand]]
        indices = [index for index in active if outputs[index] is not None]
        samples = [outputs[index] for index in indices]
        segments = np.array([sample['segment'] for sample in samples])
        held = np.array([sample['holding'] for sample in samples], dtype=bool)
        consecutive = (np.diff(indices) == 1) & (np.diff(segments) == 0)
        hold_lengths = []
        for index in np.flatnonzero(held):
            if index > 0 and consecutive[index - 1] and held[index - 1]:
                hold_lengths[-1] += 1
            else:
                hold_lengths.append(1)
        longest = max(hold_lengths, default=0)
        recovery = consecutive & held[:-1] & ~held[1:]
        all_triplets = consecutive[1:] & consecutive[:-1]
        recovery_triplets = all_triplets & recovery[1:]
        comparison = {
            'active_ticks': len(active), 'latest_output_ticks': len(indices),
            'with_hold_output_ticks': len(indices), 'paired_output_ticks': len(indices),
            'grip_segments': len(set(segments)),
            'latest_new_pose_ticks': sum(rows[index]['latest'] for index in indices),
            'fresh_interpolation_ticks': int((~held).sum()), 'held_ticks': int(held.sum()),
            'raw_reset_hold_ticks': sum(sample['raw_reset_hold'] for sample in samples),
            'longest_hold_ticks': longest, 'longest_hold_ms': longest * STEP_NS / NS_PER_MS,
            'recovery_ticks': int(recovery.sum()),
            'all_triplets': int(all_triplets.sum()),
            'recovery_end_triplets': int(recovery_triplets.sum()),
        }
        for method in ('latest', 'with_hold'):
            if len(samples) < 3:
                comparison[method] = dict(second_difference_mm=stats([]), second_difference_deg=stats([]))
                continue
            positions = np.array([sample[method][0][hand] for sample in samples])
            quaternions = np.array([sample[method][1][hand] for sample in samples])
            comparison[method] = second_differences(positions, quaternions, all_triplets)
            comparison[method]['recovery_end'] = second_differences(
                positions, quaternions, recovery_triplets)
        result[side] = comparison
    return result


def summarize(frames, rows):
    """汇总普通周期覆盖率、接收年龄、相对源年龄及右支点余量。"""
    latest = [row for row in rows if row['latest']]
    valid = [row for row in rows if row['status'] == 'ok']
    paired = [row for row in valid if row['latest']]
    # 最晚到达的支点必须在本周期或之前可用。这里同时复核严格的时间包围。
    assert all(frames[row['left']].source_ns <= row['target'] <= frames[row['right']].source_ns
               and frames[row['right']].available_ns <= row['tick'] for row in valid)
    return {
        'ticks': len(rows), 'latest_ticks': len(latest), 'interpolated_ticks': len(valid),
        'paired_ticks': len(paired), 'statuses': dict(Counter(row['status'] for row in rows)),
        'latest_callback_age_ms': stats([
            (row['tick'] - frames[row['current']].callback_ns) / NS_PER_MS for row in latest]),
        'right_available_slack_ms': stats([
            (row['tick'] - frames[row['right']].available_ns) / NS_PER_MS for row in valid]),
        'added_source_age_ms_paired': stats([
            (frames[row['current']].source_ns - row['target']) / NS_PER_MS for row in paired]),
        'active_ticks_by_hand': {
            side: dict(latest=sum(frames[row['current']].pressed[hand] for row in latest),
                       interpolated=sum(frames[row['current']].pressed[hand] for row in valid),
                       paired=sum(frames[row['current']].pressed[hand] for row in paired))
            for hand, side in enumerate(SIDES)
        },
    }


def write_outputs(output, label, frames, rows, edges, held_outputs):
    """导出详细时序与原始Grip边沿，供重算可用性和分段。"""
    fields = ('tick_elapsed_ms', 'interpolation_source_ns', 'latest_frame_seq', 'latest_selected',
              'left_grip', 'right_grip', 'left_bracket_seq', 'right_bracket_seq',
              'source_minus_target_ms', 'right_available_slack_ms', 'status',
              'hold_policy_status', 'hold_policy_segment_start_seq')
    zero = frames[0].callback_ns
    with (output / f'{label}_ticks.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row, held in zip(rows, held_outputs):
            current = frames[row['current']]
            left, right = row['left'], row['right']
            writer.writerow(dict(
                tick_elapsed_ms=(row['tick'] - zero) / NS_PER_MS,
                interpolation_source_ns=row['target'], latest_frame_seq=current.seq,
                latest_selected=int(row['latest']), left_grip=int(current.pressed[0]),
                right_grip=int(current.pressed[1]),
                left_bracket_seq=frames[left].seq if left is not None else '',
                right_bracket_seq=frames[right].seq if right is not None else '',
                source_minus_target_ms=(current.source_ns - row['target']) / NS_PER_MS,
                right_available_slack_ms=(
                    (row['tick'] - frames[right].available_ns) / NS_PER_MS if right is not None else ''),
                status=row['status'],
                hold_policy_status=('inactive_input' if held is None else
                                    'raw_reset_hold' if held['raw_reset_hold'] else
                                    'hold' if held['holding'] else 'interpolated'),
                hold_policy_segment_start_seq=frames[held['segment']].seq if held is not None else '',
            ))
    with (output / f'{label}_grip_edges.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('seq', 'callback_elapsed_ms', 'available_elapsed_ms', 'left_grip', 'right_grip'))
        for frame, edge in zip(frames, edges):
            if edge:
                writer.writerow((frame.seq, (frame.callback_ns - zero) / NS_PER_MS,
                                 (frame.available_ns - zero) / NS_PER_MS, *map(int, frame.pressed)))


def drop_test(frames, boundaries, clock_offset_ns):
    """在原始Grip持续段删去750 ms内的回调，另模拟显式断连，返回离线时间窗核验。"""
    zero = frames[0].callback_ns
    availability = [item.available_ns for item in frames]
    for index, frame in enumerate(frames[:-1]):
        if not any(frame.pressed) or frame.available_ns < zero + 1000 * NS_PER_MS:
            continue
        end_ns = frame.available_ns + 750 * NS_PER_MS
        end = bisect_right(availability, end_ns)
        if end == len(frames) or any(item.pressed != frame.pressed for item in frames[index:end + 1]):
            continue
        remaining = frames[:index + 1] + frames[end:]
        result = {'last_frame_before_gap': frame.seq, 'first_frame_after_gap': frames[end].seq,
                  'frames_removed': end - index - 1, 'injected_silence_ms': 750}
        for name, cuts in (
            ('silent', boundaries),
            ('disconnect', sorted(boundaries + [(frame.available_ns + NS_PER_MS, 'injected_disconnect')])),
        ):
            starts, edges, _ = segment_frames(remaining, cuts)
            rows = replay(remaining, cuts, starts, edges, clock_offset_ns, 0, DETAIL_LOOKBACK_MS)
            held_outputs = hold_missing_poses(remaining, starts, rows)
            gap = [row for row in rows if frame.available_ns < row['tick'] < end_ns]
            first_new_index = index + 1
            assert all(row['right'] is None or row['right'] <= index for row in gap)
            assert all(row['left'] is None or starts[row['left']] == starts[row['right']]
                       for row in rows)
            assert starts[first_new_index] == first_new_index
            invalid = [row for row in gap if row['status'] == 'stale']
            assert invalid and sum(row['latest'] for row in gap) <= 1
            assert not any(row['latest'] or row['status'] == 'ok' for row in invalid)
            held_in_gap = [
                sample for row, sample in zip(rows, held_outputs)
                if frame.available_ns < row['tick'] < end_ns and sample is not None
            ]
            assert len(held_in_gap) <= len(gap) - len(invalid)
            assert all(sample is None for row, sample in zip(rows, held_outputs) if row['status'] == 'stale')
            assert all(sample['segment'] >= first_new_index
                       for row, sample in zip(rows, held_outputs)
                       if row['current'] >= first_new_index and sample is not None)
            result[name] = {
                'gap_ticks': len(gap), 'stale_ticks': len(invalid),
                'first_stale_from_last_available_ms': (invalid[0]['tick'] - frame.available_ns) / NS_PER_MS,
                'interpolated_ticks_in_gap': sum(row['status'] == 'ok' for row in gap),
                'latest_ticks_in_gap': sum(row['latest'] for row in gap),
                'hold_policy_ticks_in_gap': len(held_in_gap),
                'first_frame_after_gap_starts_new_segment': starts[first_new_index] == first_new_index,
            }
        return result
    return None


def analyze(path, output, threshold, sonic):
    """处理单份真实日志并输出对应的对照时序、几何与边界核验。"""
    frames, boundaries, result = read_trace(path, threshold)
    starts, edges, result['segment_splits'] = segment_frames(frames, boundaries)
    clock_offset_ns = calibrate_clock(frames)
    source_elapsed_ms = (frames[-1].source_ns - frames[0].source_ns) / NS_PER_MS
    callback_elapsed_ms = (frames[-1].callback_ns - frames[0].callback_ns) / NS_PER_MS
    result.update(
        source_interval_ms=stats(np.diff([frame.source_ns for frame in frames]) / NS_PER_MS),
        callback_interval_ms=stats(np.diff([frame.callback_ns for frame in frames]) / NS_PER_MS),
        source_elapsed_ms=source_elapsed_ms,
        callback_elapsed_ms=callback_elapsed_ms,
        callback_minus_mapped_source_ms=stats([
            (frame.callback_ns - frame.source_ns - clock_offset_ns) / NS_PER_MS for frame in frames]),
        clock_offset_ns=clock_offset_ns,
        grip_edges=sum(edges),
        grip_changes_by_hand={
            side: sum(a.pressed[hand] != b.pressed[hand] for a, b in zip(frames, frames[1:]))
            for hand, side in enumerate(SIDES)
        },
        held_out=held_out_geometry(frames, starts),
        hold_sensitivity_at_30ms=[],
        sweeps={},
    )
    for lookback_ms in LOOKBACKS_MS:
        phases = []
        for phase_ns in PHASES_NS:
            rows = replay(frames, boundaries, starts, edges, clock_offset_ns, phase_ns, lookback_ms)
            entry = summarize(frames, rows)
            phases.append(entry)
            if lookback_ms != DETAIL_LOOKBACK_MS:
                continue
            held_outputs = hold_missing_poses(frames, starts, rows)
            result['hold_sensitivity_at_30ms'].append({
                'phase_ms': phase_ns / NS_PER_MS,
                'by_hand': hold_geometry(frames, rows, held_outputs),
            })
            if phase_ns == 0:
                label = str(path.parent.name + '_' + path.stem)
                write_outputs(output, label, frames, rows, edges, held_outputs)
                result['paired_geometry_at_30ms_phase0'] = paired_geometry(frames, starts, rows)
                if sonic is not None:
                    result['sonic_source_equivalence_at_30ms_phase0'] = compare_sonic_source(
                        frames, rows, sonic)
        result['sweeps'][lookback_ms] = phases
    result['injected_dropout_at_30ms_phase0'] = drop_test(frames, boundaries, clock_offset_ns)
    return result


def plot_tradeoff(traces, path):
    """绘制四相位覆盖率区间和零相位相对源年龄P95，保存PNG。"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as pyplot

    figure, (coverage, age) = pyplot.subplots(1, 2, figsize=(10.6, 4.0), layout='constrained')
    for index, trace in enumerate(traces, 1):
        label = f"{index}. {Path(trace['path']).name}"
        rates = [
            [100 * row['paired_ticks'] / row['latest_ticks'] if row['latest_ticks'] else np.nan
             for row in trace['sweeps'][lag]]
            for lag in LOOKBACKS_MS
        ]
        line, = coverage.plot(LOOKBACKS_MS, [row[0] for row in rates], marker='o', label=label)
        coverage.fill_between(LOOKBACKS_MS, np.min(rates, axis=1), np.max(rates, axis=1),
                              color=line.get_color(), alpha=.14)
        ages = [trace['sweeps'][lag][0]['added_source_age_ms_paired'].get('p95', np.nan)
                for lag in LOOKBACKS_MS]
        age.plot(LOOKBACKS_MS, ages, marker='o', color=line.get_color())
    coverage.set_ylabel('Shared / latest-pose ticks (%)')
    coverage.set_ylim(0, 103)
    coverage.legend(loc='lower right', fontsize=8)
    age.set_ylabel('Additional source age, P95 (ms)')
    for axis in (coverage, age):
        axis.set_xlabel('Interpolation lookback (ms)')
        axis.set_xticks(LOOKBACKS_MS)
        axis.grid(alpha=.25)
    figure.savefig(path, dpi=150)
    pyplot.close(figure)


def main():
    """解析日志列表和输出位置，运行离线对照并保存机器可读统计。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--grip-threshold', type=float, default=.9)
    parser.add_argument('--plot', action='store_true', help='用Matplotlib生成覆盖率与内容年龄图')
    parser.add_argument('--sonic-source', type=Path, help='提取可信本地SONIC源码中的插值函数进行数值对照')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    sonic = load_sonic_source(args.sonic_source) if args.sonic_source is not None else None
    result = {
        'sonic_commit': UPSTREAM, 'rate_hz': 20, 'detail_lookback_ms': DETAIL_LOOKBACK_MS,
        'output_phases_ms': [value / NS_PER_MS for value in PHASES_NS],
        'grip_threshold': args.grip_threshold, 'input_timeout_ms': TIMEOUT_NS / NS_PER_MS,
        'source_bracket_limit_ms': SOURCE_BRACKET_LIMIT_NS / NS_PER_MS,
        'traces': [analyze(path, args.output, args.grip_threshold, sonic) for path in args.logs],
    }
    if sonic is not None:
        result['sonic_source'] = sonic[2]
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    if args.plot:
        plot_tradeoff(result['traces'], args.output / 'coverage_and_age.png')


if __name__ == '__main__':
    main()
