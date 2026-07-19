#!/usr/bin/env python3
"""
PC-side fixed-frame vision serial demo.

It simulates the upper computer and sends Vision_Recv_s frames to STM32:
  header(0xA5), bitfield byte, 11 floats, crc16(low byte first)

Example:
  python AI/vision_serial_test_demo.py --port COM7 --baud 115200
  python AI/vision_serial_test_demo.py --port COM7 --baud 921600 --hz 50 --amp-yaw 12
"""

import argparse
import math
import struct
import time

try:
    import serial
except ImportError as exc:
    raise SystemExit("pyserial is required. Install it with: pip install pyserial") from exc


CRC16_TABLE = [
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF,
    0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
    0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD,
    0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C,
    0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
    0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A,
    0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9,
    0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
    0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7,
    0x0840, 0x19C9, 0x2B52, 0x3AD3, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036,
    0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
    0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134,
    0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3,
    0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
    0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1,
    0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330,
    0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78,
]

SEND_FRAME_LEN = 48
RECV_FRAME_LEN = 28
MAX_YAW_DEG = 20.0
RETURN_YAW_SCALE_DEG = 90.0
DEFAULT_PERIOD_S = 1
DEFAULT_PRINT_INTERVAL_S = 0.2


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc = ((crc >> 8) ^ CRC16_TABLE[(crc ^ byte) & 0xFF]) & 0xFFFF
    return crc


class ReturnFrameParser:
    """Incremental parser for STM32 -> PC 0x5A attitude frames."""

    def __init__(self) -> None:
        self.rx_buf = bytearray()
        self.dropped_bytes = 0
        self.crc_fail = 0
        self.last_crc_expected = None
        self.last_crc_got = None
        self.last_bad_frame_hex = ""

    def feed(self, data: bytes):
        frames = []
        self.rx_buf.extend(data)

        while len(self.rx_buf) >= RECV_FRAME_LEN:
            sof_index = self.rx_buf.find(b"\x5A")
            if sof_index < 0:
                self.dropped_bytes += len(self.rx_buf)
                del self.rx_buf[:]
                return frames
            if sof_index > 0:
                self.dropped_bytes += sof_index
                del self.rx_buf[:sof_index]
            if len(self.rx_buf) < RECV_FRAME_LEN:
                return frames

            frame = bytes(self.rx_buf[:RECV_FRAME_LEN])
            del self.rx_buf[:RECV_FRAME_LEN]

            expected = crc16(frame[:-2])
            got = frame[-2] | (frame[-1] << 8)
            self.last_crc_expected = expected
            self.last_crc_got = got
            if expected != got:
                self.crc_fail += 1
                self.last_bad_frame_hex = frame.hex(" ").upper()
                continue

            _header, flags, roll_deg, pitch_deg, yaw_deg, aim_x, aim_y, aim_z, _checksum = struct.unpack(
                "<BB6fH", frame
            )
            frames.append(
                {
                    "flags": flags,
                    "color": flags & 0x01,
                    "reset_tracker": (flags >> 1) & 0x01,
                    "roll_deg": roll_deg,
                    "pitch_deg": pitch_deg,
                    "yaw_deg": yaw_deg,
                    "aim_x": aim_x,
                    "aim_y": aim_y,
                    "aim_z": aim_z,
                }
            )

        return frames


def sine_yaw_sample(
    now: float,
    amp_yaw_deg: float,
    period_s: float,
):
    amp_yaw_deg = max(0.0, min(MAX_YAW_DEG, amp_yaw_deg))
    period_s = max(0.001, period_s)

    omega = 2.0 * math.pi / period_s
    phase = omega * now
    yaw_deg = amp_yaw_deg * math.sin(phase)
    v_yaw_deg_s = amp_yaw_deg * omega * math.cos(phase)
    return yaw_deg, v_yaw_deg_s


def angle_diff_deg(current_deg: float, reference_deg: float) -> float:
    diff = current_deg - reference_deg
    while diff > 180.0:
        diff -= 360.0
    while diff < -180.0:
        diff += 360.0
    return diff


def make_frame(
    *,
    tracking: int,
    target_id: int,
    armors_num: int,
    x: float,
    y: float,
    z: float,
    yaw_deg: float,
    vx: float,
    vy: float,
    vz: float,
    v_yaw: float,
) -> bytes:
    flags = (
        (tracking & 0x01)
        | ((target_id & 0x07) << 1)
        | ((armors_num & 0x07) << 4)
    )
    frame_without_crc = struct.pack(
        "<BB11f",
        0xA5,
        flags,
        x,
        y,
        z,
        yaw_deg,
        vx,
        vy,
        vz,
        v_yaw,
        0.0,
        0.0,
        0.0,
    )
    checksum = crc16(frame_without_crc)
    return frame_without_crc + struct.pack("<H", checksum)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Send fixed-frame vision test packets.")
    parser.add_argument("--port", required=True, help="Serial port, for example COM7.")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate. Must match STM32.")
    parser.add_argument("--hz", type=float, default=50.0, help="Send frequency.")
    parser.add_argument("--amp-yaw", type=float, default=MAX_YAW_DEG,
                        help=f"Yaw error amplitude in degrees, max {MAX_YAW_DEG:g}.")
    parser.add_argument("--period", type=float, default=DEFAULT_PERIOD_S, help="Yaw sine period in seconds; larger is slower.")
    parser.add_argument("--print-interval", type=float, default=DEFAULT_PRINT_INTERVAL_S,
                        help="Console print interval in seconds.")
    parser.add_argument("--x", type=float, default=5.0, help="Target x, meters.")
    parser.add_argument("--y-amp", type=float, default=0.5, help="Target y sine amplitude, meters.")
    parser.add_argument("--z", type=float, default=0.2, help="Target z, meters.")
    parser.add_argument("--id", type=int, default=3, help="Target id field.")
    parser.add_argument("--armors", type=int, default=1, help="Armors number field.")
    parser.add_argument("--no-target-every", type=float, default=0.0,
                        help="If >0, send no-target frames for 0.5s every N seconds.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    args.amp_yaw = max(0.0, min(MAX_YAW_DEG, args.amp_yaw))
    args.hz = max(1.0, args.hz)
    args.period = max(0.001, args.period)
    args.print_interval = max(0.02, args.print_interval)
    interval = 1.0 / args.hz
    parser = ReturnFrameParser()
    last_feedback = None

    with serial.Serial(args.port, args.baud, timeout=0.001, write_timeout=0.2) as ser:
        print(f"opened {args.port} @ {args.baud}, sending {args.hz:g} Hz fixed frames")
        print(f"yaw amplitude limit: +/-{MAX_YAW_DEG:g} deg, period={args.period:g}s")
        print("press Ctrl+C to stop")
        start = time.perf_counter()
        last_print = 0.0

        while True:
            now = time.perf_counter() - start
            tracking = 1

            if args.no_target_every > 0:
                cycle = now % args.no_target_every
                if cycle < 0.5:
                    tracking = 0

            yaw_deg, v_yaw_deg_s = sine_yaw_sample(
                now,
                args.amp_yaw,
                args.period,
            )
            y = args.y_amp * math.sin(math.pi * now / args.period)

            frame = make_frame(
                tracking=tracking,
                target_id=args.id,
                armors_num=args.armors,
                x=args.x,
                y=y,
                z=args.z,
                yaw_deg=yaw_deg,
                vx=0.0,
                vy=0.0,
                vz=0.0,
                v_yaw=v_yaw_deg_s,
            )
            ser.write(frame)

            read_len = min(4096, ser.in_waiting or RECV_FRAME_LEN)
            rx = ser.read(read_len)
            if ser.in_waiting:
                rx += ser.read(min(4096, ser.in_waiting))
            if rx:
                for feedback in parser.feed(rx):
                    last_feedback = feedback

            if now - last_print >= args.print_interval:
                line = (
                    f"tracking={tracking} yaw={yaw_deg:+6.2f} deg "
                    f"v_yaw={v_yaw_deg_s:+6.2f} deg/s "
                    f"period={args.period:.2f}s"
                )
                if last_feedback is not None:
                    line += (
                        f" | fb yaw={last_feedback['yaw_deg']:+7.2f} deg "
                        f"pitch={last_feedback['pitch_deg']:+7.2f} deg "
                        f"roll={last_feedback['roll_deg']:+7.2f} deg"
                    )
                else:
                    line += f" | rx valid=0 crc_fail={parser.crc_fail}"
                print(line)
                last_print = now

            time.sleep(interval)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nstopped")
