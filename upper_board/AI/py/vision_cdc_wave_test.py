#!/usr/bin/env python3
"""USB CDC vision-command waveform tester.

Sends the current 29-byte SP frame from the vision computer to the MCU:

    0..1   'S' 'P'
    2      mode (0=idle, 1=aim, 2=aim and fire)
    3..26  six little-endian IEEE-754 floats, in radians/radians per second
    27..28 CRC16, little-endian, over bytes 0..26

Examples (Windows):
    python AI\\py\\vision_cdc_wave_test.py --port COM7 --rate 70 --wave sine
    python AI\\py\\vision_cdc_wave_test.py --port COM7 --rate 50 --wave square \
        --axis yaw --amplitude-deg 10 --period 4

The serial baudrate is retained for pyserial API compatibility. USB CDC does
not use it for the actual USB link, but a value is still required by pyserial.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterable

try:
    import serial
    from serial import SerialException
except ImportError as exc:  # pragma: no cover - exercised when dependency is absent
    raise SystemExit("缺少 pyserial，请先执行: python -m pip install pyserial") from exc


FRAME_SIZE = 29
PAYLOAD_SIZE = 27
HEADER = b"SP"
DEG_TO_RAD = math.pi / 180.0


def _build_crc16_table() -> tuple[int, ...]:
    """Build the standard reflected CRC16 lookup table used by the firmware."""
    table = []
    for index in range(256):
        value = index
        for _ in range(8):
            value = (value >> 1) ^ 0x8408 if value & 1 else value >> 1
        table.append(value & 0xFFFF)
    return tuple(table)


# Generate the table instead of hand-copying 256 entries, avoiding
# transcription errors in the Python test tool.
CRC16_TABLE = _build_crc16_table()


@dataclass(frozen=True)
class Command:
    """Runtime command values in protocol units (radians and radians/sec)."""

    mode: int
    yaw: float
    yaw_vel: float
    yaw_acc: float
    pitch: float
    pitch_vel: float
    pitch_acc: float


def crc16(data: bytes) -> int:
    """Calculate the firmware-compatible reflected CRC16 (initial 0xFFFF)."""
    value = 0xFFFF
    for byte in data:
        value = ((value >> 8) ^ CRC16_TABLE[(value ^ byte) & 0xFF]) & 0xFFFF
    return value


def build_frame(command: Command) -> bytes:
    """Pack one 29-byte frame and append the CRC low byte first."""

    if not 0 <= command.mode <= 2:
        raise ValueError("mode must be 0, 1, or 2")
    payload = struct.pack(
        "<2sB6f",
        HEADER,
        command.mode,
        command.yaw,
        command.yaw_vel,
        command.yaw_acc,
        command.pitch,
        command.pitch_vel,
        command.pitch_acc,
    )
    if len(payload) != PAYLOAD_SIZE:
        raise AssertionError(f"unexpected payload size: {len(payload)}")
    checksum = crc16(payload)
    frame = payload + struct.pack("<H", checksum)
    if len(frame) != FRAME_SIZE or crc16(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
        raise AssertionError("local frame CRC/length self-check failed")
    return frame


def wave_value(phase: float, wave: str) -> tuple[float, float]:
    """Return normalized waveform value and derivative with respect to phase."""

    if wave == "sine":
        return math.sin(phase), math.cos(phase)
    if wave == "square":
        # At the exact edge choose the positive side; square-wave velocity is
        # deliberately zero because its ideal derivative is an impulse.
        return (1.0 if math.sin(phase) >= 0.0 else -1.0), 0.0
    raise ValueError(f"unsupported wave: {wave}")


def command_at(t: float, args: argparse.Namespace) -> Command:
    """Generate a command at elapsed time t."""

    phase = 2.0 * math.pi * t / args.period + args.phase_deg * DEG_TO_RAD
    value, derivative = wave_value(phase, args.wave)
    angular_frequency = 2.0 * math.pi / args.period
    position = args.offset_rad + args.amplitude_rad * value
    velocity = args.amplitude_rad * angular_frequency * derivative

    yaw = position if args.axis in ("yaw", "both") else args.yaw_offset_rad
    pitch = position if args.axis in ("pitch", "both") else args.pitch_offset_rad
    yaw_vel = velocity if args.axis in ("yaw", "both") and args.wave == "sine" else 0.0
    pitch_vel = velocity if args.axis in ("pitch", "both") and args.wave == "sine" else 0.0
    return Command(args.mode, yaw, yaw_vel, 0.0, pitch, pitch_vel, 0.0)


def parse_args(argv: Iterable[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Send 29-byte SP vision commands over USB CDC.")
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM7 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200,
                        help="pyserial compatibility value; USB CDC ignores UART baudrate")
    parser.add_argument("--rate", "--hz", dest="rate", type=float, default=70.0,
                        help="frame send rate in Hz, e.g. 50 or 70 (default: 70)")
    parser.add_argument("--wave", choices=("sine", "square"), default="sine",
                        help="position waveform (default: sine)")
    parser.add_argument("--axis", choices=("yaw", "pitch", "both"), default="yaw",
                        help="axis controlled by the waveform (default: yaw)")
    parser.add_argument("--amplitude-deg", type=float, default=5.0,
                        help="wave amplitude in degrees (default: 5)")
    parser.add_argument("--offset-deg", type=float, default=0.0,
                        help="wave offset on the selected axis in degrees")
    parser.add_argument("--period", type=float, default=4.0,
                        help="wave period in seconds (default: 4)")
    parser.add_argument("--phase-deg", type=float, default=0.0,
                        help="initial phase in degrees")
    parser.add_argument("--yaw-offset-deg", type=float, default=0.0,
                        help="fixed yaw when yaw is not selected")
    parser.add_argument("--pitch-offset-deg", type=float, default=0.0,
                        help="fixed pitch when pitch is not selected")
    parser.add_argument("--mode", type=int, choices=(0, 1, 2), default=1,
                        help="0 idle, 1 aim without fire, 2 aim and fire (default: 1)")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="run time in seconds; 0 means until Ctrl+C")
    parser.add_argument("--print-every", type=float, default=1.0,
                        help="print status every N seconds (default: 1)")
    parser.add_argument("--dry-run", action="store_true",
                        help="build and validate one frame without opening the serial port")
    args = parser.parse_args(argv)

    if args.rate <= 0.0 or args.period <= 0.0:
        parser.error("--rate and --period must be greater than zero")
    if args.duration < 0.0 or args.print_every <= 0.0:
        parser.error("--duration must be >= 0 and --print-every must be > 0")
    args.amplitude_rad = args.amplitude_deg * DEG_TO_RAD
    args.offset_rad = args.offset_deg * DEG_TO_RAD
    args.yaw_offset_rad = args.yaw_offset_deg * DEG_TO_RAD
    args.pitch_offset_rad = args.pitch_offset_deg * DEG_TO_RAD
    return args


def run(args: argparse.Namespace) -> None:
    interval = 1.0 / args.rate
    start = time.perf_counter()
    next_send = start
    next_print = start
    sent = 0

    print(f"wave={args.wave} axis={args.axis} rate={args.rate:g} Hz "
          f"period={args.period:g} s amplitude={args.amplitude_deg:g} deg mode={args.mode}")
    print("按 Ctrl+C 停止；USB CDC 的 --baud 仅用于满足 pyserial 接口。", flush=True)

    with serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.5) as port:
        while True:
            now = time.perf_counter()
            elapsed = now - start
            if args.duration and elapsed >= args.duration:
                break

            command = command_at(elapsed, args)
            frame = build_frame(command)
            written = port.write(frame)
            if written != FRAME_SIZE:
                raise IOError(f"short USB CDC write: {written}/{FRAME_SIZE} bytes")
            sent += 1

            if now >= next_print:
                print(
                    f"tx={sent:6d} t={elapsed:8.3f}s "
                    f"yaw={math.degrees(command.yaw):+8.3f}deg "
                    f"pitch={math.degrees(command.pitch):+8.3f}deg "
                    f"crc=0x{struct.unpack('<H', frame[-2:])[0]:04X}",
                    flush=True,
                )
                next_print += args.print_every

            next_send += interval
            sleep_time = next_send - time.perf_counter()
            if sleep_time > 0.0:
                time.sleep(sleep_time)
            elif sleep_time < -interval:
                # If the host was paused or USB was temporarily unavailable,
                # restart the schedule instead of sending a burst of stale frames.
                next_send = time.perf_counter()

    print(f"stopped after {sent} frames", flush=True)


def main(argv: Iterable[str] | None = None) -> int:
    args = parse_args(argv)
    first_frame = build_frame(command_at(0.0, args))
    if args.dry_run:
        print(f"valid {len(first_frame)}-byte frame: {first_frame.hex(' ')}")
        return 0
    try:
        run(args)
    except KeyboardInterrupt:
        print("\nstopped by user", flush=True)
    except (OSError, SerialException, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
