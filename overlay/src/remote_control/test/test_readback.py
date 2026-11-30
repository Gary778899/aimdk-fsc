"""验证 XR 原始回调读回的解码次数、严格 JSON 和计数口径。"""

import base64
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from remote_control.readback import XR_SCHEMA, XrReadback


def xr_message(payload, seq=1, *, device_id='target', drained=False, error=None):
    """将 payload 文本和回调字段封装为可读回的 XR 话题消息。"""
    return json.dumps(dict(
        schema=XR_SCHEMA, sdk_connection_id='connection', callback_seq=seq,
        received_system_time_ns=1, received_monotonic_ns=1, received_monotonic_s=1.,
        kind='device_state', callback_type=1 << 25, status=0, device_id=device_id,
        payload_base64=base64.b64encode(payload.encode()).decode(), drained=drained, error=error,
    ))


class XrReadbackTests(unittest.TestCase):
    """通过话题信封验证目标设备的 Tracking 读回。"""

    def setUp(self):
        """用临时输入协议配置目标设备，并准备一组完整的双手原始字段。"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'input.json'
            path.write_text(json.dumps(dict(
                quaternion_order='xyzw', position_scale_m=1., reference_space_id='test-space',
                validity_field=None, valid_values=[], reference_space_field=None,
            )), encoding='utf-8')
            self.readback = XrReadback('target', None, path)
        hand = dict(pose='1,2,3,0,0,0,1', grip=.8, trigger=.4)
        self.value = dict(Controller=dict(left=hand, right=hand), timeStampNs=1234)

    def test_decode_once_per_json_layer(self):
        """对象和对象字符串格式的完整回调只解码一次 Base64 和各层 JSON。"""
        for seq, (value, expected_json_loads) in enumerate(
                ((self.value, 2), (json.dumps(self.value), 3)), 1):
            with self.subTest(value_type=type(value)):
                payload = json.dumps(dict(functionName='Tracking', value=value))
                message = xr_message(payload, seq)
                with patch.object(base64, 'b64decode', wraps=base64.b64decode) as decode:
                    with patch.object(json, 'loads', wraps=json.loads) as loads:
                        self.readback.observe(message)
                decode.assert_called_once()
                self.assertEqual(loads.call_count, expected_json_loads)
        self.assertEqual(self.readback.report()['target_complete_dual_hand_frames'], 2)

    def test_strict_json_in_inline_and_string_values(self):
        """任一 JSON 层中的重复键、非标准常量和浮点溢出均累计无效载荷。"""
        invalid_values = ('{"x":0,"x":1}', '{"x":NaN}', '{"x":1e999}')
        for seq, value in enumerate(invalid_values, 1):
            inline = '{"functionName":"Tracking","value":' + value + '}'
            wrapped = json.dumps(dict(functionName='Tracking', value=value))
            self.readback.observe(xr_message(inline, seq * 2 - 1))
            self.readback.observe(xr_message(wrapped, seq * 2))
        report = self.readback.report()
        self.assertEqual(report['devices']['target']['invalid_payloads'], 6)
        self.assertEqual(report['target_tracking_callbacks'], 3)
        self.assertEqual(report['target_complete_dual_hand_frames'], 0)

    def test_tracking_counts_by_phase_error_and_device(self):
        """排空事件只计 Tracking，目标设备的错误先计结构双手再计无效载荷。"""
        complete = json.dumps(dict(function='Tracking', value=self.value))
        drained = json.dumps(dict(function='Tracking', value='invalid JSON'))
        self.readback.observe(xr_message(complete, 1, error='callback failed'))
        self.readback.observe(xr_message(complete, 2, error=''))
        self.readback.observe(xr_message(drained, 3, drained=True))
        self.readback.observe(xr_message(complete, 4, device_id='other', error='callback failed'))
        report = self.readback.report()
        self.assertEqual(report['counts']['callback_errors'], 3)
        self.assertEqual(report['counts']['drained_events'], 1)
        self.assertEqual(report['devices']['target'], dict(
            tracking_callbacks=3, active_tracking_callbacks=2, active_dual_hand_fields=2,
            active_complete_dual_hand_frames=1, invalid_payloads=1,
        ))
        self.assertEqual(report['devices']['other'], dict(
            tracking_callbacks=1, active_tracking_callbacks=1, active_dual_hand_fields=1,
        ))
