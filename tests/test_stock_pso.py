"""Regression tests for stock-firmware Position PSO."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from motor import tuning
from pso import pso_m0 as pso
from pso import usb_recorder as usb
from pso.pso_model import FIRMWARE_PERIOD, position_pi


class StockPsoTest(unittest.TestCase):
    def test_position_integral_and_legacy_reference(self):
        self.assertEqual(pso.reference_pair("position", 30, [8, .2]), (8, .2, 0.0))
        fields = dict((key, value) for key, _, value in tuning.snapshot(0, "position")["fields"])
        self.assertEqual(fields["velocity.position_vel_integrator_gain"], 0.0)
        self.assertEqual(position_pi(1, .2, .01, 0, 1), (.2, .01 * FIRMWARE_PERIOD))
        self.assertEqual(position_pi(-1, .2, .01, .01, .08), (-.08, .01 * .99))
        self.assertEqual(position_pi(0, .2, .01, .08, .08), (.08, .08))

    def test_exact_torque_baseline_exception_preserves_candidate_bounds(self):
        baseline = (.02, .2)
        self.assertEqual(pso.reference_pair("torque", 200, baseline, baseline=baseline), baseline)
        with self.assertRaises(ValueError):
            pso.reference_pair("torque", 200, [.021, .2], baseline=baseline)
        with self.assertRaises(ValueError):
            pso.bounded_pair("torque", baseline)

    def test_mixed_timestamp_reconstruction_pairs_are_reported(self):
        audits = [pso.PhaseAudit(1, 1, 0, 1, 0, None, None, 0, None, {pair: 8})
                  for pair in (("approx linear", "approx hold"), ("recorded linear", "recorded hold"))]
        with patch("builtins.print") as printed:
            pso.report_phase("steady", audits)
        self.assertTrue(any("1/2" in str(call) for call in printed.call_args_list))

    def test_stock_timing_gate_checks_rate_gap_span_and_coverage(self):
        ns = usb.NANOSECONDS
        def frame(at, measured_after=1_000_000):
            return (usb.Reading(at, 0, at + 100_000),
                    usb.Reading(at + 200_000, 0., at + 300_000),
                    usb.Reading(at + 500_000, 0., at + measured_after))
        frames = [frame(at) for at in range(0, ns + 1, 5_000_000)]
        self.assertEqual(len(usb.usable_frames(frames, 0, ns)), 201)
        self.assertEqual(len(usb.usable_frames([frame(0, 2_500_000), *frames[1:]], 0, ns)), 200)
        with self.assertRaisesRegex(ValueError, "gap"):
            usb.usable_frames(frames[:50] + frames[52:], 0, ns)
        with self.assertRaisesRegex(ValueError, "rate"):
            usb.usable_frames(frames[::2], 0, ns)
        with self.assertRaisesRegex(ValueError, "coverage"):
            usb.usable_frames(frames[3:], 0, ns)

    def test_stock_capture_does_not_start_a_read_near_control_release(self):
        capture = usb.StockCapture()
        capture.frames.append((usb.Reading(0, 0, 1),) * 3)
        with (patch.object(usb.time, "monotonic_ns", return_value=4_000_000),
              patch.object(usb.time, "sleep") as sleep,
              patch.object(capture, "read") as read):
            capture.wait(None, .006, None)
        read.assert_not_called()
        sleep.assert_called_once_with(.002)

    def test_stock_export_matches_native_identity_and_preserves_read_brackets(self):
        from pso.pso_model import Setup, Trial
        from pso.recorder import read_recorder

        setup = Setup(30, .025, .1, .08, 1, 2, 2000, .4, 1, None)
        time = np.arange(1, 321) / 40
        speeds = np.full(len(time), 30.)
        counts = np.rint(time * 1000)
        trial = Trial(Path("native.csv"), setup, (10, .2, 0), time, speeds, speeds, counts,
                      np.zeros(len(time)), "user_stop", True, stop_elapsed=8.2,
                      digest=b"sample", torque_calibration=(-.06, 0), board_serial="board",
                      position_initial=(0, 0, 0, 0, 0), firmware=(0, 5, 1, 0))
        capture = usb.StockCapture()
        capture.firmware = trial.firmware
        capture.origin_ns = 10 * usb.NANOSECONDS
        for at in range(0, 8 * usb.NANOSECONDS, usb.FRAME_PERIOD_NS):
            start = at + capture.origin_ns
            capture.frames.append((usb.Reading(start, round(at / 1e6), start + 100_000),
                                   usb.Reading(start + 200_000, .2, start + 300_000),
                                   usb.Reading(start + 400_000, .15, start + 600_000)))
        with TemporaryDirectory() as temp:
            root = Path(temp)
            path = capture.export(root, trial)
            trace = read_recorder(root, trial, require_stock=True)
            self.assertTrue(path.is_file())
            np.testing.assert_allclose(trace.applied[:2], [-.009, -.009])
            np.testing.assert_allclose(trace.applied_brackets[:, 0], [.0004, .0006])
            self.assertLess(trace.commanded_time[0], trace.time[0])
            self.assertGreaterEqual(trace.time[-1], 7.025)
            trial.board_serial = "wrong board"
            with self.assertRaisesRegex(ValueError, "identity disagrees"):
                read_recorder(root, trial, require_stock=True)

    def test_stock_replay_rejects_a_timing_variant_even_when_midpoint_passes(self):
        from pso.pso_model import Setup, Trial
        from pso.recorder import RecorderTrace

        setup = Setup(30, .025, .1, .08, 1, 2, 2000, .4, 1, None)
        time = np.arange(1, 321) / 40
        speed = np.full(len(time), 30.)
        trial = Trial(Path("native.csv"), setup, (10, .2, .01), time, speed, speed,
                      np.rint(time * 1000), np.zeros(len(time)), "user_stop", True)
        recorder = RecorderTrace(time, speed * 0, speed * 0, time,
                                 np.array([time - .0005, time + .0005]))

        def model(*args, timestamps, references, trace, telemetry=None, measured_torque=None,
                  measured_hold=False, **kwargs):
            if measured_torque is not None and measured_hold:
                trace.extend(zip(timestamps, references, references + 20))
            else:
                trace.extend(zip(timestamps, references, references))
            return "user_stop", trial.metrics()

        with patch.object(pso, "simulate", side_effect=model):
            ok, detail = pso.replay(trial, None, rotor_recording=recorder)
        self.assertFalse(ok)
        self.assertIn("timing/reconstruction worst RMSE 20/6 RPM", detail)

    def test_exact_position_gain_excitation_stays_with_each_runtime_setup(self):
        from pso.pso_model import Setup

        base = (10, .2, 0.)
        gains = (base, (8, .2, 0.), (10, .15, 0.), (10, .2, .01))
        setup = Setup(30, .025, .1, .08, 1, 2, 2000, .4, 1, None)
        reverse = setup._replace(rpm=-30)
        trials = [NS(gains=gain, setup=case, metrics=lambda: True)
                  for case in (setup, reverse) for gain in gains]
        self.assertEqual(pso.position_excitation_setups(trials, trials, base), {setup, reverse})
        trials[-1].setup = reverse._replace(period=1/30)
        with self.assertRaisesRegex(ValueError, "-30 RPM"):
            pso.position_excitation_setups(trials, trials, base)

    def test_stock_idle_admission_uses_same_extra_read_scheduler(self):
        ticks = 10 * usb.NANOSECONDS
        capture = usb.StockCapture()
        axis = NS(encoder=NS(shadow_count=0), motor=NS(current_control=NS(Iq_setpoint=0., Iq_measured=0.)))
        dev = NS(fw_version_major=0, fw_version_minor=5, fw_version_revision=1, fw_version_unreleased=0)

        def elapsed(delay):
            nonlocal ticks
            ticks += round(delay * usb.NANOSECONDS)

        def signal(owner, name, origin):
            before = ticks
            elapsed(.0002)
            return usb.Reading(before - origin, getattr(owner, name), ticks - origin)

        def reader(board, selected, *, expected_state):
            self.assertEqual(expected_state, usb.motor_core.AXIS_STATE_IDLE)
            elapsed(.0007)
            sample = capture.read(selected)
            elapsed(.001)
            return NS(stock_sample=sample)

        with (patch.object(usb.time, "monotonic_ns", side_effect=lambda: ticks),
              patch.object(usb.time, "sleep", side_effect=elapsed),
              patch.object(usb, "read_signal", side_effect=signal) as read,
              patch.object(usb.motor_core, "ensure_idle") as idle):
            capture.admit(dev, axis, {}, .025, reader, None)
        self.assertGreater(read.call_count, 180 * 3)
        self.assertEqual(idle.call_count, 2)
        self.assertEqual(capture.frames, [])
