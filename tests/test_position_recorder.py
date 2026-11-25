import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from fibre import ChannelBrokenException


class PositionRecorderTests(unittest.TestCase):
    def setUp(self):
        from pso.position_recorder import PositionRecorder
        self.recorder_class = PositionRecorder
        self.device = SimpleNamespace(position_recorder=SimpleNamespace(
            protocol_version=1, tick_hz=8000, tick_stride=40, capacity=6000,
            arm=Mock(return_value=100), freeze=Mock(return_value=220),
            length=3, first_tick=100, overflow=False, missed=False,
            word=Mock(side_effect=list(struct.unpack("<III", struct.pack("<iff", -3, 0.5, -0.25))) * 3),
        ))

    def recorder(self, seconds=None):
        return self.recorder_class(self.device, "SERIAL", 2000, required_seconds=seconds)

    def test_transfer_runs_after_confirmed_idle_and_decodes_signed_words(self):
        recorder = self.recorder()
        with patch("pso.position_recorder.time.sleep"), patch(
                "pso.position_recorder.time.monotonic", side_effect=[1, 1.001, 1.015, 1.016]):
            recorder.start()
            self.device.position_recorder.freeze.assert_not_called()
            meta, frames = recorder.finish(True, 1.005)
        self.assertEqual([row[0] for row in frames], [100, 140, 180])
        self.assertEqual(frames[0][1:], (-3, 0.5, -0.25))
        self.assertAlmostEqual(meta["clock_anchors"][0]["elapsed_s"], -0.0045)

    def test_missing_device_recorder_and_short_capacity(self):
        self.assertRaisesRegex(RuntimeError, "capacity", self.recorder, 35)
        recorder = self.recorder_class(object(), "SERIAL", 2000)
        message = "connected ODrive firmware does not expose the recorder"
        self.assertIn(message, recorder.finish(True, 0)[0]["error"])
        with self.assertRaisesRegex(RuntimeError, message):
            self.recorder_class(object(), "SERIAL", 2000, required_seconds=12)

    def test_disconnect_preserves_an_error_and_unknown_idle_skips_transfer(self):
        for idle in (True, False):
            with self.subTest(idle=idle), patch("pso.position_recorder.time.sleep"):
                device = self.device.position_recorder
                device.freeze.reset_mock(side_effect=True)
                device.freeze.side_effect = ChannelBrokenException()
                recorder = self.recorder()
                recorder.start()
                meta, rows = recorder.finish(idle, 0)
                self.assertIn("error", meta)
                self.assertEqual(rows, [])
                self.assertEqual(device.freeze.call_count, int(idle))

    def test_device_overflow_and_tick_gaps_are_retained(self):
        for flag in ("overflow", "missed"):
            with self.subTest(flag=flag), patch("pso.position_recorder.time.sleep"):
                device = self.device.position_recorder
                device.length = 0
                setattr(device, flag, True)
                recorder = self.recorder()
                recorder.start()
                meta, _ = recorder.finish(True, 0)
                self.assertTrue(meta[flag])
                setattr(device, flag, False)
