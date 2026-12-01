"""在同一批 X2 日志上汇总四种发布方法与不同目标到达时间的关节指标。"""

import argparse
import csv
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from wbc_interpolation import load_policy, metrics, read_trial, simulate


def main():
    """读取指定日志与固定版本的上游插值类，将各试次和到达时间的结果写入 CSV。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', type=Path, nargs='+')
    parser.add_argument('--policy-source', required=True, type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    policy = load_policy(args.policy_source)
    rows = []
    for path in args.logs:
        initial, events, elapsed, speed, _, provenance = read_trial(path)
        for horizon_ms in (20, 30, 40, 50):
            playback = simulate(policy, initial, events, elapsed, speed, horizon_ms / 1000)
            for method, values in metrics(playback, speed).items():
                lag = values['active_lag_s']
                rows.append(dict(trial=path.stem.split('_')[-1], source_sha256=provenance['source_sha256'],
                                 recorded_samples=provenance['samples'], horizon_ms=horizon_ms,
                                 policy=method, over_limit_ticks=values['over_limit_ticks'],
                                 peak_speed_deg_s=values['maximum_speed_deg_s'],
                                 velocity_ge5hz_rms_deg_s=values['axis_velocity_above_5hz_rms_deg_s'],
                                 acceleration_p95_deg_s2=values['acceleration_deg_s2']['p95'],
                                 active_joint_rmse_deg=values['active_joint_error_deg']['rms'],
                                 fit_ms=round(lag * 1000) if lag is not None else None))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
