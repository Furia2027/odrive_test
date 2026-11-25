"""Read synchronized M0 recorder exports without altering native trial data."""
import csv
import json
import math
from typing import NamedTuple

import numpy as np

from .usb_recorder import Frame, Reading, NANOSECONDS, check_host_cadence, usable_host_frames


CHANNELS = ("tick", "encoder_shadow_count", "iq_setpoint_a", "iq_measured_a")
MIN_RATE = 200


class RecorderTrace(NamedTuple):
    time: np.ndarray
    commanded: np.ndarray
    applied: np.ndarray


def read_host_recording(meta, rows, trial, native_read_times, scored_end):
    if meta.get("error"):
        raise ValueError(meta["error"])
    if (type(meta["frame_count"]) is not int or meta["frame_count"] != len(rows)
            or type(meta["skipped"]) is not int or meta["skipped"] < 0):
        raise ValueError("Host USB frame count or skip count is invalid")
    frames = []
    for row in rows:
        if None in row:
            raise ValueError("unexpected host recorder CSV fields")
        readings = []
        for prefix, signal, convert in (("encoder", "encoder_shadow_count", int),
                                        ("iq_setpoint", "iq_setpoint_a", float),
                                        ("iq_measured", "iq_measured_a", float)):
            readings.append(Reading(int(row[f"{prefix}_host_before_ns"]), convert(row[signal]),
                                    int(row[f"{prefix}_host_after_ns"])))
        frame = Frame(int(row["slot"]), int(row["scheduled_host_elapsed_ns"]), *readings)
        edges = [edge for reading in readings for edge in (reading.before_ns, reading.after_ns)]
        if (not 0 <= frame.scheduled_ns <= edges[0] or not -2**31 <= frame.encoder.value < 2**31
                or not all(math.isfinite(reading.value) for reading in readings)
                or any(a > b for a, b in zip(edges, edges[1:]))
                or (frames and (frame.slot <= frames[-1].slot
                    or frame.encoder.before_ns < frames[-1].measured.after_ns))):
            raise ValueError("invalid or unordered host USB timestamps or readings")
        frames.append(frame)
    usable = usable_host_frames(frames)
    if len(usable) < 2 or trial.position_initial is None or trial.torque_calibration is None:
        raise ValueError("Host USB capture lacks usable frames or native write timing")
    # Both endpoints of every current read must bracket the scored window.
    initial_ns = trial.position_initial[0] * NANOSECONDS
    end_index = min(np.searchsorted(trial.time, scored_end), len(trial.time) - 1)
    end_ns = trial.time[end_index] * NANOSECONDS
    first = np.searchsorted([f.measured.after_ns for f in usable], initial_ns, side="right") - 1
    last = np.searchsorted([f.measured.before_ns for f in usable], end_ns)
    if first < 0 or last >= len(usable) or first >= last:
        raise ValueError("Host USB capture does not cover the scored window")
    frames = usable[first:last + 1]
    check_host_cadence(frames)
    encoder_time = np.array([(f.encoder.before_ns + f.encoder.after_ns) / (2 * NANOSECONDS) for f in frames])
    native_time = np.asarray(native_read_times)[:end_index + 1]
    if (not np.isfinite(native_time).all() or not (np.diff(native_time) > 0).all()
            or np.any(native_time > trial.time[:end_index + 1])
            or np.any(trial.time[:end_index + 1] - native_time > trial.setup.period)
            or native_time[0] < encoder_time[0] or native_time[-1] > encoder_time[-1]):
        raise ValueError("Host USB encoder timestamps do not cover the native samples")
    raw = np.array([f.encoder.value for f in frames], dtype=np.int64)
    counts = np.r_[raw[0], raw[0] + np.cumsum((np.diff(raw) + 2**31) % 2**32 - 2**31)]
    right = np.clip(np.searchsorted(encoder_time, native_time), 1, len(counts) - 1)
    native_counts = trial.counts[:end_index + 1]
    counts += round((native_counts[0] - counts[right[0]]) / 2**32) * 2**32
    low, high = np.minimum(counts[right - 1], counts[right]), np.maximum(counts[right - 1], counts[right])
    if np.mean((low - 1 <= native_counts) & (native_counts <= high + 1)) < 0.95:
        raise ValueError("Host USB encoder readings disagree with the native counts")
    windows = np.array([(f.measured.before_ns, f.measured.after_ns) for f in frames]) / NANOSECONDS
    time = windows.mean(axis=1)
    commanded_time = [(f.commanded.before_ns + f.commanded.after_ns) / (2 * NANOSECONDS) for f in frames]
    scale, _ = trial.torque_calibration
    commanded = np.interp(time, commanded_time, [f.commanded.value for f in frames]) * scale
    measured = np.array([f.measured.value for f in frames]) * scale
    if not np.isfinite(commanded).all() or not np.isfinite(measured).all():
        raise ValueError("nonfinite host USB torque after unit conversion")
    return RecorderTrace(time, commanded, measured), windows


def recorder_paths(directory, trial):
    digest = trial.digest.hex()
    return directory / f"{digest}.csv", directory / f"{digest}.json"


def read_recorder(directory, trial):
    """Return the verified export for this native CSV, or None if absent."""
    digest = trial.digest.hex()
    csv_path, metadata_path = recorder_paths(directory, trial)
    if not csv_path.exists() and not metadata_path.exists():
        return None
    with metadata_path.open(encoding="utf-8") as stream:
        meta = json.load(stream)
    if meta["native_sha256"] != digest:
        raise ValueError("recorder identity disagrees with the native trial")
    with csv_path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream, strict=True)
        if reader.fieldnames != list(CHANNELS):
            raise ValueError("recorder CSV must contain the four synchronized channels in order")
        return validate_recorder(meta, read_frames(reader), trial)


def read_frames(rows, *, tick_key="tick"):
    frames = []
    for row in rows:
        if None in row:
            raise ValueError("unexpected recorder CSV fields")
        frames.append((int(row[tick_key]), int(row["encoder_shadow_count"]),
                       float(row["iq_setpoint_a"]), float(row["iq_measured_a"])))
    return frames


def validate_recorder(meta, frames, trial):
    if trial.metrics() is None or trial.torque_calibration is None or trial.stop_elapsed is None:
        raise ValueError("a synchronized recording requires a complete native trial")
    if (type(meta["axis"]) is not int or meta["axis"] != 0
            or not trial.board_serial or meta["board_serial"] != trial.board_serial
            or type(meta["encoder_cpr"]) is not int or meta["encoder_cpr"] != trial.setup.cpr):
        raise ValueError("recorder identity disagrees with the native trial")
    times, commanded, measured = align_recording(meta, frames, trial.time, trial.counts, trial.stop_elapsed)
    scale, _ = trial.torque_calibration
    commanded, measured = commanded * scale, measured * scale
    if not (np.isfinite(commanded).all() and np.isfinite(measured).all()):
        raise ValueError("invalid recorder torque after unit conversion")
    return RecorderTrace(times, commanded, measured)


def align_recording(meta, frames, native_time, native_counts, stop_elapsed):
    if meta["overflow"] is not False:
        raise ValueError("recorder reported overflow or provided no valid overflow status")
    tick_hz, stride = meta["tick_hz"], meta["tick_stride"]
    if (type(tick_hz) is not int or type(stride) is not int or stride <= 0 or tick_hz < MIN_RATE * stride):
        raise ValueError(f"invalid recorder cadence (at least {MIN_RATE} Hz required)")
    first, last = meta["clock_anchors"]
    first_tick, last_tick = first["tick"], last["tick"]
    start, end = first["elapsed_s"], last["elapsed_s"]
    if (type(first_tick) is not int or type(last_tick) is not int or not 0 <= first_tick < last_tick < 2**63
            or type(start) not in (int, float) or type(end) not in (int, float)
            or not (math.isfinite(start) and math.isfinite(end) and start < end)):
        raise ValueError("invalid clock anchors")
    seconds_per_tick = (end - start) / (last_tick - first_tick)
    if not math.isclose(seconds_per_tick * tick_hz, 1.0, rel_tol=0.01):
        raise ValueError("clock anchors disagree with the declared device tick rate")

    if len(frames) < 2:
        raise ValueError("too few recorder frames")
    ticks, raw_counts, commanded, measured = map(np.asarray, zip(*frames))
    if not (((first_tick <= ticks) & (ticks <= last_tick)).all() and (np.diff(ticks) == stride).all()):
        raise ValueError("recorder ticks are missing, duplicated, out of order, or outside the clock anchors")
    if (not ((-2**31 <= raw_counts) & (raw_counts < 2**31)).all()
            or not (np.isfinite(commanded).all() and np.isfinite(measured).all())):
        raise ValueError("invalid recorder count or current")
    time = start + (ticks - first_tick) * seconds_per_tick
    if time[0] > 1e-9 or time[-1] < stop_elapsed - 1e-9:
        raise ValueError("recorder does not cover the complete native trial")

    # Match the native encoder's rollover convention before checking clock alignment.
    increments = (np.diff(raw_counts) + 2**31) % 2**32 - 2**31
    counts = np.r_[raw_counts[0], raw_counts[0] + np.cumsum(increments)]
    if len(native_time) == 0:
        raise ValueError("no native samples for recorder clock alignment")
    native_counts = np.asarray(native_counts)
    right = np.clip(np.searchsorted(time, native_time), 1, len(time) - 1)
    counts += round((native_counts[0] - counts[right[0]]) / 2**32) * 2**32
    low, high = np.minimum(counts[right - 1], counts[right]), np.maximum(counts[right - 1], counts[right])
    agreement = (low - 1 <= native_counts) & (native_counts <= high + 1)
    if np.mean(agreement) < 0.95:
        raise ValueError("recorder clock alignment disagrees with native encoder counts")
    return time, commanded, measured
