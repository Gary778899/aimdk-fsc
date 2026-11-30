"""交互验收日志流式读取和摘要的离线回归。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from aimdk_functions.dual_arm_control_core import ARM_NAMES
from aimdk_functions.upper_body_acceptance import read_events, summarize


class AcceptanceLogTests(TestCase):
    """检查流式读取顺序、事件计数和摘要需要的前序命令。"""

    def test_summary_consumes_sorted_files_once(self):
        """反馈使用按文件名排序后的前一条命令，空行不计入总数。"""
        commands = [dict(event='command_published', fields=dict(
            arm_rad=[arm_position] * 14, calculation_seconds=.001))
                    for arm_position in (0., .1)]
        feedback = dict(event='feedback', fields=dict(stream='arm', raw=dict(joints=[
            dict(name=name, position=.1) for name in reversed(ARM_NAMES)
        ])))
        with TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory / 'b.jsonl').write_text('\n' + json.dumps(feedback), encoding='utf-8')
            (directory / 'a.jsonl').write_text(
                '\n'.join(json.dumps(row) for row in commands) + '\n', encoding='utf-8')
            events = read_events(directory)
            self.assertIs(iter(events), events)
            result = summarize(events)
        self.assertEqual(result['event_count'], 3)
        self.assertEqual(result['published_count'], 2)
        self.assertEqual(result['calculation_seconds']['count'], 2)
        self.assertEqual(result['receive_time_tracking_samples'], 1)
        self.assertEqual(result['max_abs_tracking_error_deg'], dict.fromkeys(ARM_NAMES, 0.))

    def test_read_events_raises_on_malformed_line(self):
        """读取有效行后遇到损坏记录时抛出原解析异常。"""
        with TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory / 'a.jsonl').write_text('{}\n{', encoding='utf-8')
            events = read_events(directory)
            self.assertEqual(next(events), {})
            with self.assertRaises(json.JSONDecodeError):
                next(events)
