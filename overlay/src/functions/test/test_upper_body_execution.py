"""使用反馈和时钟替身检查执行器的终点确认逻辑，无需 ROS。"""

from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from aimdk_functions import upper_body_execution
from aimdk_functions.dual_arm_control_core import ControlFailure, Sample
from aimdk_functions.upper_body_cartesian_core import CapturedTarget


class EndpointConfirmationTests(TestCase):
    """覆盖反馈停更、源时间重复、正常推进和超差后重新计时。"""

    def setUp(self):
        """准备执行器和末点目标，以回放动作的仅观测策略覆盖超差处理。"""
        self.target = CapturedTarget((0.,)*14, (.2, .7))
        self.diagnostics = Mock()
        options = SimpleNamespace(action='trajectory', duration=1., execute=True,
                                  feedback_timeout=.5, compensation=False)
        with patch.object(upper_body_execution, 'UpperBodyFeedbackPort'):
            self.executor = upper_body_execution.UpperBodyExecutor(
                Mock(), Mock(), options, self.diagnostics)
        self.executor.enable_commands = Mock()
        self.executor.last_sent = self.target
        self.executor.last_elapsed = options.duration
        self.executor.feedback.checked.return_value = dict(
            arm=self.arm_sample(10., 1., 1), hand=Sample((.3, .6), 10., 1., 1, {}))
        self.trajectory = Mock(kind='replay')
        self.trajectory.at.return_value = self.target

    def arm_sample(self, stamp, received, serial, *, error_rad=0.):
        """返回手臂样本，stamp和received分别为源时间和接收时间（秒），serial为接收序号。

        error_rad为首关节弧度误差，其余关节取目标位置。
        """
        return Sample((error_rad,) + self.target.arm_rad[1:], stamp, received, serial, {})

    def execute_with_samples(self, observations, *, feedback_error=None):
        """依次注入observations中的单调时间（秒）和手臂样本，返回确认快照。

        feedback_error指定样本耗尽时由反馈检查抛出的异常。
        """
        snapshots = [dict(arm=arm, hand=Sample((.3, .6), now+9., now, serial, {}))
                     for serial, (now, arm) in enumerate(observations, start=2)]
        if feedback_error is not None:
            snapshots.append(feedback_error)
        self.executor.spin = Mock(side_effect=snapshots)
        clock = SimpleNamespace(monotonic=Mock(side_effect=[1.] + [now for now, _ in observations]))
        with patch.object(upper_body_execution, 'time', clock):
            return self.executor.execute(self.target, self.target, self.trajectory)

    def assert_confirmed_window(self, start_stamp, end_stamp):
        """校验只确认一次，且日志中的首末源时间等于预期窗口。"""
        records = [call.kwargs for call in self.diagnostics.record.call_args_list
                   if call.args[0] == 'endpoint_confirmed']
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]['arm_feedback_stable_start_stamp_s'], start_stamp)
        self.assertEqual(records[0]['arm_feedback_stable_end_stamp_s'], end_stamp)

    def test_one_sample_cannot_fill_window_while_other_feedback_updates(self):
        """同一帧缓存超过0.3秒后仍等待，后续手臂反馈超时按原路径传播。"""
        arm = self.arm_sample(11.125, 2.125, 2)
        with self.assertRaisesRegex(ControlFailure, 'receive gap'):
            self.execute_with_samples([(2.125, arm), (2.25, arm), (2.5, arm)],
                                      feedback_error=ControlFailure('arm: receive gap'))
        self.assertFalse(self.executor.stopped)

    def test_duplicate_source_stamps_cannot_fill_window(self):
        """手臂序号和接收时间持续更新时，重复源时间仍无法确认。"""
        observations = [(now, self.arm_sample(11.125, now, serial))
                        for serial, now in enumerate((2.125, 2.25, 2.5), start=2)]
        with self.assertRaisesRegex(ControlFailure, 'source timestamp frozen'):
            self.execute_with_samples(observations,
                                      feedback_error=ControlFailure('arm: source timestamp frozen'))
        self.assertFalse(self.executor.stopped)

    def test_advancing_samples_confirm_by_source_time(self):
        """源时间跨度充分时确认并记录窗口，即使主循环仅经过0.25秒。"""
        first = self.arm_sample(11.125, 2.25, 2)
        middle = self.arm_sample(11.25, 2.375, 3)
        last = self.arm_sample(11.5, 2.5, 4)
        result = self.execute_with_samples([(2.25, first), (2.375, middle), (2.5, last)])
        self.assertIs(result['arm'], last)
        self.assertTrue(self.executor.stopped)
        self.assert_confirmed_window(first.stamp, last.stamp)

    def test_error_restarts_window_at_next_advancing_qualified_sample(self):
        """超差重置窗口，同源时间恢复正常后仍须等待下一次源时间推进。"""
        first = self.arm_sample(11.125, 2.125, 2)
        exceeded = self.arm_sample(11.25, 2.25, 3, error_rad=.1)
        repeated = self.arm_sample(11.25, 2.375, 4)
        restarted = self.arm_sample(11.5, 2.5, 5)
        middle = self.arm_sample(11.625, 2.625, 6)
        last = self.arm_sample(11.875, 2.875, 7)
        result = self.execute_with_samples([
            (2.125, first), (2.25, exceeded), (2.375, repeated), (2.5, restarted),
            (2.625, middle), (2.875, last),
        ])
        self.assertIs(result['arm'], last)
        self.assert_confirmed_window(restarted.stamp, last.stamp)
