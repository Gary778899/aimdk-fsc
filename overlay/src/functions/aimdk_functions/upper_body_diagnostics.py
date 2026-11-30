"""遥操阶段事件增量 JSONL 日志；显式日志目录沿用现有工作区 log 下载流程。"""

from bisect import bisect_left
import hashlib
import json
import math
from operator import itemgetter
from pathlib import Path
import time
import threading
from .recording_paths import create_recording


_NS_PER_SECOND = 1_000_000_000
_TIMING_BUCKETS_NS = (0, *(scale * factor for scale in (
    1, 10, 100, 1_000, 10_000, 100_000, 1_000_000, 10_000_000,
    100_000_000, 1_000_000_000, 10_000_000_000) for factor in (1, 2, 3, 5, 7)))
_SLOWEST_TIMING_COUNT = 8


class TimingDistribution:
    """固定桶统计耗时，并保留少量带单调时间的最慢样本；由调用方的现有锁串行更新。"""

    def __init__(self):
        """初始化固定大小的直方图和最慢样本列表。"""
        self.buckets = [0] * (len(_TIMING_BUCKETS_NS) + 1)
        self.count = self.total_ns = 0
        self.min_ns = self.max_ns = None
        self.slowest = []

    def add(self, began_ns, ended_ns, **context):
        """累加单调时间区间的耗时，单位为纳秒；context 用于定位保留的慢样本。"""
        duration_ns = ended_ns - began_ns
        self.buckets[bisect_left(_TIMING_BUCKETS_NS, duration_ns)] += 1
        self.count += 1
        self.total_ns += duration_ns
        if self.min_ns is None or duration_ns < self.min_ns:
            self.min_ns = duration_ns
        if self.max_ns is None or duration_ns > self.max_ns:
            self.max_ns = duration_ns
        if (len(self.slowest) < _SLOWEST_TIMING_COUNT
                or duration_ns > self.slowest[-1]['duration_ns']):
            self.slowest.append(dict(context, duration_ns=duration_ns,
                                     begin_monotonic_ns=began_ns, end_monotonic_ns=ended_ns))
            self.slowest.sort(key=itemgetter('duration_ns'), reverse=True)
            del self.slowest[_SLOWEST_TIMING_COUNT:]

    def percentile_upper_s(self, percentile):
        """返回指定整数百分位所在桶的上界（秒），并以实际最大值为上限。"""
        remaining = (self.count * percentile + 99) // 100
        for upper_ns, count in zip(_TIMING_BUCKETS_NS, self.buckets):
            remaining -= count
            if remaining <= 0:
                return min(upper_ns, self.max_ns) / _NS_PER_SECOND
        return self.max_ns / _NS_PER_SECOND

    def summary(self):
        """返回样本数、以秒计的耗时统计及最慢样本；慢样本的时间字段使用整数纳秒。"""
        if not self.count:
            return dict(count=0)
        return dict(count=self.count, min_s=self.min_ns / _NS_PER_SECOND,
                    mean_s=self.total_ns / self.count / _NS_PER_SECOND,
                    max_s=self.max_ns / _NS_PER_SECOND,
                    p50_upper_s=self.percentile_upper_s(50),
                    p95_upper_s=self.percentile_upper_s(95),
                    p99_upper_s=self.percentile_upper_s(99), slowest=self.slowest)


class TeleopTiming:
    """一场实时遥操的耗时统计，由反馈锁、命令锁及日志锁分别保护各组更新。"""

    def __init__(self):
        """为原始反馈转换、诊断及活动发布路径初始化各阶段统计。"""
        self.feedback_conversion = TimingDistribution()
        self.diagnostics_lock_wait = TimingDistribution()
        self.diagnostics_encode = TimingDistribution()
        self.diagnostics_write = TimingDistribution()
        self.publish_lock_wait = TimingDistribution()
        self.publish_lock_held = TimingDistribution()
        self.publish_gap = TimingDistribution()

    def summary(self):
        """在反馈及发布结束后返回所有阶段的耗时分布。"""
        return {name: timing.summary() for name, timing in vars(self).items()}


def json_value(value):
    """递归保留字典/列表中的原始字段，将非有限浮点明确编码为字符串；不改写为零。"""
    if isinstance(value, float) and not math.isfinite(value):
        return 'NaN' if math.isnan(value) else ('inf' if value > 0 else '-inf')
    if isinstance(value, dict):
        return {key: json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_value(item) for item in value]
    return value


def log_directory(value):
    """返回显式目录或按功能包标记探测的工作区log；探测失败要求显式指定目录。"""
    if value:
        return Path(value).expanduser().resolve()
    candidates = (Path.cwd(), *Path.cwd().parents, *Path(__file__).resolve().parents)
    for marker in ('overlay/src/functions/package.xml', 'src/functions/package.xml'):
        for candidate in candidates:
            if (candidate / marker).is_file():
                return candidate / 'log'
    raise ValueError('无法探测工作区，请指定 --log-dir /实际工作区/log')


def code_manifest():
    """记录实际加载安装位置及相关Python文件摘要，不依赖git或开发者源码绝对路径。"""
    root = Path(__file__).resolve().parent
    paths = (list(root.glob('upper_body_*.py'))
             + list((root / 'upper_body_kinematics').rglob('*.py'))
             + [root / 'dual_arm_control_core.py'])
    return {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(paths)}


class UpperBodyLog:
    """逐事件写入并 flush，保留已完成事件；不使用有界内存覆盖历史事件。"""

    def __init__(self, directory, *, measure_timing=False, **metadata):
        """在 directory 创建文件并记录 metadata；measure_timing 启用实时遥操耗时统计。"""
        self.path, self.stream = create_recording(directory, suffix='.jsonl')
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.timing = TeleopTiming() if measure_timing else None
        try:
            self.record('metadata', **metadata)
        except Exception:
            self.stream.close()
            raise

    def record(self, event, **fields):
        """增量记录 JSON 兼容 fields；非有限浮点保留为字符串，不支持的对象明确报错。"""
        timing = self.timing if event not in ('timing_summary', 'exit') else None
        waiting_ns = time.monotonic_ns() if timing is not None else None
        with self.lock:
            acquired_ns = time.monotonic_ns() if timing is not None else None
            now = time.monotonic()
            line = json.dumps(dict(event=event, wall_time_ns=time.time_ns(),
                                   monotonic_s=now, elapsed_s=now - self.started,
                                   fields=json_value(fields)), ensure_ascii=False, allow_nan=False)
            encoded_ns = time.monotonic_ns() if timing is not None else None
            self.stream.write(line + '\n')
            self.stream.flush()
            if timing is not None:
                written_ns = time.monotonic_ns()
                thread = threading.current_thread().name
                timing.diagnostics_lock_wait.add(waiting_ns, acquired_ns, event=event, thread=thread)
                timing.diagnostics_encode.add(acquired_ns, encoded_ns, event=event, thread=thread)
                timing.diagnostics_write.add(encoded_ns, written_ns, event=event, thread=thread)

    def close(self, reason='closed'):
        """写入已启用的计时汇总及退出原因 reason 后关闭；可重复关闭，写盘错误传播。"""
        with self.lock:
            if self.stream.closed:
                return
            try:
                if self.timing is not None:
                    self.record('timing_summary', **self.timing.summary())
                self.record('exit', reason=reason)
            finally:
                self.stream.close()
