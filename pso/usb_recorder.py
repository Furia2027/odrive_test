"""Record timestamped M0 USB feedback while both axes are IDLE."""
import argparse
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
from statistics import median
import sys
import time
from typing import NamedTuple

from fibre import ChannelBrokenException
from odrive.enums import AXIS_STATE_IDLE

from motor import motor_core
from motor.paths import LOGS


NANOSECONDS = 1_000_000_000
HOST_MARGIN_NS = 2_000_000
HOST_CONTROL_RATES_HZ = (40, 30)
HOST_MIN_RATE = 180
HOST_MAX_GAP_NS = 15_000_000
HEADER = (
    "slot", "scheduled_host_elapsed_ns",
    "encoder_host_before_ns", "encoder_shadow_count", "encoder_host_after_ns",
    "iq_setpoint_host_before_ns", "iq_setpoint_a", "iq_setpoint_host_after_ns",
    "iq_measured_host_before_ns", "iq_measured_a", "iq_measured_host_after_ns",
)


class Reading(NamedTuple):
    before_ns: int
    value: int | float
    after_ns: int


class Frame(NamedTuple):
    slot: int
    scheduled_ns: int
    encoder: Reading
    commanded: Reading
    measured: Reading


def read_signal(owner, name, origin):
    before = time.monotonic_ns()
    value = getattr(owner, name)
    after = time.monotonic_ns()
    if not math.isfinite(value):
        raise RuntimeError(f"Invalid M0 reading for {name}")
    return Reading(before - origin, value, after - origin)


def read_frame(encoder, current, origin, slot, scheduled, *, cutoff=None):
    readings = []
    for owner, key in ((encoder, "shadow_count"), (current, "Iq_setpoint"), (current, "Iq_measured")):
        if cutoff is not None and time.monotonic_ns() >= cutoff:
            return None
        readings.append(read_signal(owner, key, origin))
    return Frame(slot, scheduled, *readings)


def host_offsets(period, cycle):
    if period == 1 / 40:
        return (0.007, 0.011, 0.015, 0.019, 0.022)
    return (0.007, 0.011, 0.015, 0.019, 0.023, 0.027, 0.030)[:6 if cycle % 3 == 2 else 7]


def usable_host_frames(frames):
    return [frame for frame in frames if frame.measured.after_ns - frame.encoder.before_ns <= HOST_MARGIN_NS]


def check_host_cadence(frames):
    starts = [frame.encoder.before_ns for frame in frames]
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    if not gaps or min(gaps) <= 0:
        raise ValueError("Host USB sample times are missing or out of order")
    if max(gaps) > HOST_MAX_GAP_NS:
        raise ValueError(f"Host USB sample gap {max(gaps) / 1e6:.2f} ms exceeds 15 ms")
    rate = len(gaps) * NANOSECONDS / sum(gaps)
    if rate < HOST_MIN_RATE:
        raise ValueError(f"Host USB rate {rate:.1f} rows/s is below {HOST_MIN_RATE}")
    return rate, max(gaps) / 1e6


class HostCapture:
    def __init__(self, axis, duration):
        self.encoder, self.current = axis.encoder, axis.motor.current_control
        self.duration = duration
        self.frames = []
        self.slots = 0
        self.error = ""

    def start(self, started):
        self.origin = round(started * NANOSECONDS)
        self.stop = self.origin + round(self.duration * NANOSECONDS)

    def _read(self, release, cutoff):
        slot = self.slots
        self.slots += 1
        if time.monotonic_ns() >= cutoff:
            return
        try:
            frame = read_frame(self.encoder, self.current, self.origin, slot, release - self.origin, cutoff=cutoff)
            if frame is not None:
                self.frames.append(frame)
        except (ChannelBrokenException, OSError, RuntimeError, ValueError) as exc:
            self.error = f"Host USB read failed: {exc or type(exc).__name__}"

    def initial(self):
        self._read(self.origin, self.origin + HOST_MARGIN_NS)

    def cycle(self, release, period, index):
        if self.error:
            return
        deadline = round((release + period) * NANOSECONDS)
        cutoff = deadline - HOST_MARGIN_NS
        for offset in host_offsets(period, index):
            scheduled = round((release + offset) * NANOSECONDS)
            if scheduled >= self.stop or self.error:
                break
            delay = scheduled - time.monotonic_ns()
            if delay > 0:
                time.sleep(delay / NANOSECONDS)
            self._read(scheduled, cutoff)
            if time.monotonic_ns() >= deadline and not self.error:
                self.error = "Host USB read reached the next Position control deadline"

    def finish(self):
        return {"source": "host_usb", "frame_count": len(self.frames),
                "skipped": self.slots - len(self.frames), "error": self.error}, self.frames


def admit_host_capture(dev, cfg, reader, *, check_cancel=None, seconds=2):
    axis = dev.axis0
    failures = []
    for hz in HOST_CONTROL_RATES_HZ:
        motor_core.ensure_idle(dev, cfg)
        recorder = HostCapture(axis, seconds)
        start, period = time.monotonic(), 1 / hz
        recorder.start(start)
        for tick in range(round(seconds * hz)):
            if check_cancel is not None:
                check_cancel()
            release = start + tick * period
            delay = release - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            reader(dev, axis, expected_state=AXIS_STATE_IDLE)
            if time.monotonic() - release > period / 2:
                failures.append(f"{hz} Hz: Position feedback exceeded its time budget")
                break
            recorder.cycle(release, period, tick)
            if recorder.error:
                failures.append(f"{hz} Hz: {recorder.error}")
                break
        else:
            try:
                rate, gap = check_host_cadence(usable_host_frames(recorder.frames))
            except ValueError as exc:
                failures.append(f"{hz} Hz: {exc}")
                continue
            motor_core.ensure_idle(dev, cfg)
            return period, rate, gap
    raise RuntimeError("Position host USB timing check failed · " + " · ".join(failures))


def capture_frames(axis, check_idle, period_ns, duration_ns):
    check_idle()
    encoder, current = axis.encoder, axis.motor.current_control
    origin = time.monotonic_ns()
    stop = origin + duration_ns
    next_idle_check = origin + NANOSECONDS
    slot = 0
    frames = []
    while (release := origin + slot * period_ns) < stop:
        delay = release - time.monotonic_ns()
        if delay > 0:
            time.sleep(delay / NANOSECONDS)
        now = time.monotonic_ns()
        if now >= next_idle_check:
            check_idle()
            now = time.monotonic_ns()
            next_idle_check = now + NANOSECONDS
        if now >= stop:
            break
        # Keep the original schedule and leave a slot gap when a frame runs late.
        slot = max(slot, (now - origin) // period_ns)
        frames.append(read_frame(encoder, current, origin, slot, slot * period_ns))
        slot += 1
    check_idle()
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", type=int, default=200, help="requested frames per second (default: 200)")
    parser.add_argument("--duration", type=int, default=15, help="recording duration in seconds (default: 15)")
    parser.add_argument("--output", type=Path, help="new CSV path (default: a timestamped file in logs/)")
    args = parser.parse_args()
    if not 0 < args.rate <= NANOSECONDS or args.duration <= 0:
        parser.error("rate and duration must be positive, at most one frame per nanosecond")
    period_ns = round(NANOSECONDS / args.rate)
    duration_ns = args.duration * NANOSECONDS
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    output = args.output or LOGS / f"m0_usb_idle_{timestamp}.csv"

    try:
        if output.exists():
            raise FileExistsError(f"Output already exists: {output}")
        cfg = motor_core.load_config(0, read_only=True)
        with motor_core.exclusive_motion():
            dev = motor_core.find_odrive(cfg)
            motor_core.verify_board(dev, cfg)
            print(f"Recording M0 IDLE feedback for {args.duration} s at {args.rate} Hz.", flush=True)
            frames = capture_frames(dev.axis0, lambda: motor_core.ensure_idle(dev, cfg, check_faults=False),
                                    period_ns, duration_ns)
        if not frames:
            raise RuntimeError("No feedback frames captured")
        with output.open("x", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(HEADER)
            writer.writerows((f.slot, f.scheduled_ns, *f.encoder, *f.commanded, *f.measured) for f in frames)
    except KeyboardInterrupt:
        print("USB recording interrupted.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"USB recording stopped: {exc}", file=sys.stderr)
        return 1

    scheduled_frames = (duration_ns + period_ns - 1) // period_ns
    print(f"Saved {len(frames)}/{scheduled_frames} frames to {output.resolve()} · both axes IDLE.")
    if len(frames) > 1:
        intervals = [b.encoder.before_ns - a.encoder.before_ns for a, b in zip(frames, frames[1:])]
        rate = len(intervals) * NANOSECONDS / sum(intervals)
        print(f"Actual rate {rate:.2f} Hz · max frame interval {max(intervals) / 1e6:.3f} ms")
    skew = [(f.measured.before_ns + f.measured.after_ns - f.encoder.before_ns - f.encoder.after_ns) / 2e6
            for f in frames]
    print(f"Encoder-to-measured-current USB midpoint separation · median {median(skew):.3f} ms, max {max(skew):.3f} ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
