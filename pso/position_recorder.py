"""Acquire device-clock Position samples over the Bench's ODrive USB connection."""

import argparse
import struct
import time

from fibre import ChannelBrokenException

from motor import motor_core

VERSION = 1
CAPACITY = 6000
TICK_MASK = (1 << 32) - 1
MAX_ANCHOR_SPAN_S = 0.002
CAPTURE_ERRORS = (AttributeError, ChannelBrokenException, OSError, RuntimeError,
                  ValueError, TypeError, struct.error)


class PositionRecorder:
    def __init__(self, dev, serial, cpr, *, required_seconds=None):
        self.first = None
        self.error = ""
        self.required_seconds = required_seconds
        self.meta = {"axis": 0, "board_serial": serial, "encoder_cpr": cpr}
        try:
            self.device = getattr(dev, "position_recorder", None)
            if self.device is None:
                raise ValueError("the connected ODrive firmware does not expose the recorder. "
                                 "Position PSO requires compatible recorder firmware on the drive.")
            if self.device.protocol_version != VERSION:
                raise ValueError("unsupported recorder protocol")
            self.hz, self.stride = self.device.tick_hz, self.device.tick_stride
            self.capacity = self.device.capacity
            if (self.stride <= 0 or self.hz != 200 * self.stride
                    or not 0 < self.capacity <= CAPACITY):
                raise ValueError("invalid recorder cadence or capacity")
            self.period = self.stride / self.hz
            if required_seconds is not None and self.capacity * self.period < required_seconds + 1:
                raise ValueError(f"recorder capacity is too small for a {required_seconds:g} s trial plus pre/post-roll")
        except CAPTURE_ERRORS as exc:
            self.error = f"Position recorder unavailable: {exc or type(exc).__name__}"
            if required_seconds is not None:
                raise RuntimeError(self.error) from exc

    def _anchor(self, action):
        before = time.monotonic()
        tick = action()
        after = time.monotonic()
        if type(tick) is not int or not 0 <= tick <= TICK_MASK:
            raise ValueError("invalid device clock anchor")
        return tick, (before + after) / 2, after - before

    def start(self):
        if self.error:
            return
        try:
            self.first = self._anchor(self.device.arm)
            if self.first[2] > MAX_ANCHOR_SPAN_S:
                raise ValueError("start clock anchor USB span exceeded 2 ms")
            time.sleep(2 * self.period)
        except CAPTURE_ERRORS as exc:
            self.error = f"Position recorder arm failed: {exc or type(exc).__name__}"
            if self.required_seconds is not None:
                raise RuntimeError(self.error) from exc

    def finish(self, idle, started):
        if not idle or self.first is None:
            return {**self.meta, "error": self.error or "Position recorder did not complete with IDLE confirmed"}, []
        frames = []
        meta = dict(self.meta)
        try:
            time.sleep(2 * self.period)
            last_tick, last_time, span = self._anchor(self.device.freeze)
            first_tick, first_time, first_span = self.first
            elapsed_ticks = (last_tick - first_tick) & TICK_MASK
            length = self.device.length
            if type(length) is not int or not 0 <= length <= self.capacity:
                raise ValueError("invalid recorder frame count")
            meta.update(tick_hz=self.hz, tick_stride=self.stride, overflow=self.device.overflow,
                        missed=self.device.missed, frame_count=length, clock_anchors=[
                            {"tick": first_tick, "elapsed_s": first_time - started, "usb_span_s": first_span},
                            {"tick": first_tick + elapsed_ticks, "elapsed_s": last_time - started, "usb_span_s": span},
                        ])
            if self.error or span > MAX_ANCHOR_SPAN_S:
                raise ValueError(self.error or "stop clock anchor USB span exceeded 2 ms")
            sample_tick = first_tick + ((self.device.first_tick - first_tick) & TICK_MASK)
            for index in range(length):
                words = (self.device.word(index * 3 + channel) for channel in range(3))
                count, commanded, measured = struct.unpack("<iff", struct.pack("<III", *words))
                frames.append((sample_tick + index * self.stride, count, commanded, measured))
        except (*CAPTURE_ERRORS, KeyboardInterrupt) as exc:
            meta["error"] = f"Position recorder download failed: {exc or type(exc).__name__}"
        return meta, frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", action="store_true", required=True,
                        help="read the recorder protocol version, cadence and capacity")
    parser.parse_args()
    try:
        cfg = motor_core.load_config(read_only=True)
        with motor_core.exclusive_motion():
            dev = motor_core.find_odrive(cfg)
            motor_core.verify_board(dev, cfg)
            motor_core.ensure_idle(dev, cfg, check_faults=False)
            recorder = PositionRecorder(dev, cfg["odrive_serial_number"], dev.axis0.encoder.config.cpr,
                                        required_seconds=0)
        print(f"Position recorder v{VERSION}: 200 Hz, {recorder.capacity} frames "
              f"({recorder.capacity * recorder.period:g} s)")
    except CAPTURE_ERRORS as exc:
        parser.exit(1, f"{exc or type(exc).__name__}\n")


if __name__ == "__main__":
    main()
