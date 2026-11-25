import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from fibre import ChannelBrokenException


class HostRecorderTests(unittest.TestCase):
    def test_cycle_preserves_the_control_deadline_and_counts_skips(self):
        from pso.usb_recorder import HostCapture

        axis = SimpleNamespace(encoder=Mock(), motor=SimpleNamespace(current_control=Mock()))
        recorder = HostCapture(axis, 2)
        recorder.start(0)
        with (patch("pso.usb_recorder.time.monotonic_ns", return_value=24_000_000),
              patch("pso.usb_recorder.read_frame") as read):
            recorder.cycle(0, 0.025, 0)
        read.assert_not_called()
        self.assertEqual(recorder.finish()[0]["skipped"], 5)

    def test_rates_schedule_200_opportunities_in_one_second(self):
        from pso.usb_recorder import host_offsets

        self.assertEqual(sum(len(host_offsets(1 / 40, i)) for i in range(40)), 200)
        self.assertEqual(sum(len(host_offsets(1 / 30, i)) for i in range(30)), 200)

    def test_usb_disconnect_is_saved_as_a_recorder_failure(self):
        from pso.usb_recorder import HostCapture

        axis = SimpleNamespace(encoder=Mock(), motor=SimpleNamespace(current_control=Mock()))
        recorder = HostCapture(axis, 2)
        with (patch("pso.usb_recorder.time.monotonic_ns", return_value=0),
              patch("pso.usb_recorder.read_frame", side_effect=ChannelBrokenException)):
            recorder.start(0)
            recorder.initial()
        metadata, frames = recorder.finish()
        self.assertIn("USB read failed", metadata["error"])
        self.assertEqual(frames, [])

    def test_timing_validation_and_all_six_replay_variants(self):
        import numpy as np
        from pso import pso_m0
        from pso.recorder import read_host_recording

        raw = []
        for index in range(1530):
            t = index * 5_000_000
            raw.append(dict(slot=index, scheduled_host_elapsed_ns=t, encoder_host_before_ns=t + 10_000,
                            encoder_host_after_ns=t + 300_000, encoder_shadow_count=index * 5,
                            iq_setpoint_host_before_ns=t + 350_000, iq_setpoint_host_after_ns=t + 650_000,
                            iq_setpoint_a=0.5, iq_measured_host_before_ns=t + 700_000,
                            iq_measured_host_after_ns=t + 1_000_000, iq_measured_a=0.25))
        times = np.arange(1, 305) / 40
        trial = SimpleNamespace(time=times, counts=1000 * times, speed=np.full(len(times), 30.0),
                                setup=SimpleNamespace(period=0.025), gains=(10, 0.2), initial_angle=lambda: 0,
                                position_initial=(0.002,), torque_calibration=(0.06, 0),
                                position_inputs=lambda: {})
        trace, windows = read_host_recording(dict(frame_count=len(raw), skipped=0), raw, trial, times, 7.6)
        np.testing.assert_allclose(trace.applied, 0.015)
        trial.recorder, trial.host_current_windows = trace, windows

        for label, damaged in (("gap", raw[:20] + raw[25:]),
                               ("disagree", [dict(row, encoder_shadow_count=30 + row["encoder_shadow_count"])
                                             for row in raw])):
            with self.subTest(label=label), self.assertRaisesRegex(ValueError, label):
                read_host_recording(dict(frame_count=len(damaged), skipped=5),
                                    damaged, trial, times, 7.6)

        def simulate(*args, timestamps, trace, measured_torque, hold_measured_torque, **kwargs):
            offset = 50 if hold_measured_torque and measured_torque[0] is not trial.recorder.time else 0
            # Fail only the earliest held-current reconstruction.
            if measured_torque[0][0] != windows[0, 0]:
                offset = 0
            trace.extend((t, 0, 30 + offset) for t in timestamps)
            return "user_stop", None

        with patch.object(pso_m0, "simulate", side_effect=simulate) as run:
            nominal, failures = pso_m0.host_rotor_checks(trial, None, times[:3], np.zeros(3), 6)
        self.assertEqual(run.call_count, 6)
        self.assertEqual(len(nominal), 3)
        self.assertEqual(failures, ["early hold: 50/6 RPM RMSE"])

    def test_host_rows_stay_in_the_same_file_and_out_of_the_plot(self):
        import csv
        import json
        from datetime import datetime, timezone
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from motor import m0_display
        from pso.usb_recorder import Frame, Reading, HEADER
        from ui.telemetry import TrialLog

        fields = tuple((key, "", "") for key in ("elapsed_s", *HEADER))
        cfg = {"axis_index": 0, "runtime": {"display_every_s": 1}}
        clock = datetime(2026, 11, 24, tzinfo=timezone.utc)
        frames = [Frame(0, 0, Reading(0, 10, 200_000), Reading(250_000, 0.5, 500_000),
                        Reading(600_000, 0.25, 900_000))]
        with TemporaryDirectory() as folder, patch.object(m0_display, "LOGS", Path(folder)):
            table = m0_display.TelemetryTable("position", fields, cfg=cfg, target_rpm=30,
                                             metadata={}, show_readings=False, notify=Mock())
            try:
                table.sample(0.005, 0.005, *([None] * len(HEADER)), errors=(0,) * len(m0_display.ERROR_KEYS))
                table.write_host_recorder(dict(frame_count=1, skipped=2), frames, stop_elapsed=0.01, stop_time=clock)
                table.finish("user_stop", "", 0.01, True, None, utc_time=clock)
            finally:
                table.close()
            with table.log_path.open() as stream:
                start, sample, recorder, recorded, stop = list(csv.DictReader(stream))
            self.assertEqual(sample["event"], "sample")
            self.assertEqual(recorder["event"], "host_recorder")
            self.assertEqual(json.loads(recorder["config_json"])["skipped"], 2)
            self.assertEqual(recorded["event"], "host_recorder_sample")
            self.assertEqual(int(recorded["encoder_shadow_count"]), 10)
            self.assertEqual(int(recorded["iq_measured_host_after_ns"]), 900_000)
            self.assertEqual(stop["event"], "stop")
            plot = TrialLog(table.log_path)
            try:
                plot.read(1)
                self.assertEqual(len(plot.points), 1)
                self.assertEqual(plot.stop["stop_reason"], "user_stop")
            finally:
                plot.close()
