#!/usr/bin/env python3
"""
GUI fixed-frame vision serial demo.

It sends Vision_Recv_s frames to STM32 and displays:
  - simulated target yaw error and x/y/z target point
  - STM32 returned Vision_Send_s attitude if USB-TTL RX is connected

Example:
  python AI/vision_serial_gui_demo.py --port COM7 --baud 115200
  python AI/vision_serial_gui_demo.py --port COM7 --baud 921600 --hz 50 --amp-yaw 15
"""

import argparse
import math
import threading
import time
import tkinter as tk
from collections import deque

try:
    import serial
except ImportError as exc:
    raise SystemExit("pyserial is required. Install it with: pip install pyserial") from exc

from vision_serial_test_demo import (
    DEFAULT_PERIOD_S,
    MAX_YAW_DEG,
    RETURN_YAW_SCALE_DEG,
    ReturnFrameParser,
    angle_diff_deg,
    make_frame,
    sine_yaw_sample,
)


SEND_FRAME_LEN = 48
RECV_FRAME_LEN = 28
YAW_PLOT_SCALE_DEG = max(MAX_YAW_DEG, RETURN_YAW_SCALE_DEG)


class SerialVisionWorker:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.return_parser = ReturnFrameParser()
        self.feedback_yaw_zero = None
        self.rx_print_count = 0
        self.state = {
            "ok": False,
            "opened": False,
            "error": "",
            "tx_count": 0,
            "tx_fail": 0,
            "last_tx_bytes": 0,
            "last_tx_time": None,
            "rx_count": 0,
            "rx_bytes": 0,
            "rx_raw_time": None,
            "rx_raw_age": None,
            "last_rx_hex": "",
            "dropped_bytes": 0,
            "crc_fail": 0,
            "last_crc_expected": None,
            "last_crc_got": None,
            "last_bad_frame_hex": "",
            "tracking": 1,
            "target_id": args.id,
            "x": args.x,
            "y": 0.0,
            "z": args.z,
            "yaw_error": 0.0,
            "v_yaw": 0.0,
            "imu_yaw": None,
            "imu_yaw_abs": None,
            "imu_pitch": None,
            "imu_roll": None,
            "color": None,
            "last_rx_age": None,
            "last_rx_time": None,
            "last_rx_print": "",
        }

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)

    def snapshot(self):
        with self.lock:
            snap = dict(self.state)
        if snap["last_rx_time"] is not None:
            snap["last_rx_age"] = time.perf_counter() - snap["last_rx_time"]
        if snap["rx_raw_time"] is not None:
            snap["rx_raw_age"] = time.perf_counter() - snap["rx_raw_time"]
        return snap

    def _set_state(self, **kwargs):
        with self.lock:
            self.state.update(kwargs)

    def _bump_state(self, key, amount=1):
        with self.lock:
            self.state[key] += amount
            return self.state[key]

    def _parse_rx_stream(self, data: bytes):
        frames = self.return_parser.feed(data)
        self._set_state(
            rx_bytes=self._bump_state("rx_bytes", len(data)),
            rx_raw_time=time.perf_counter(),
            last_rx_hex=data[-32:].hex(" ").upper(),
            dropped_bytes=self.return_parser.dropped_bytes,
            crc_fail=self.return_parser.crc_fail,
            last_crc_expected=self.return_parser.last_crc_expected,
            last_crc_got=self.return_parser.last_crc_got,
            last_bad_frame_hex=self.return_parser.last_bad_frame_hex,
        )

        for feedback in frames:
            yaw_abs = feedback["yaw_deg"]
            if self.feedback_yaw_zero is None:
                self.feedback_yaw_zero = yaw_abs - self.state["yaw_error"]
            yaw_rel = angle_diff_deg(yaw_abs, self.feedback_yaw_zero)
            self.rx_print_count += 1
            rx_line = (
                f"RX#{self.rx_print_count} "
                f"yaw_abs={yaw_abs:+8.2f} deg "
                f"yaw_rel={yaw_rel:+8.2f} deg "
                f"pitch={feedback['pitch_deg']:+8.2f} deg "
                f"roll={feedback['roll_deg']:+8.2f} deg "
                f"color={feedback['color']} "
                f"sent_yaw={self.state['yaw_error']:+8.2f} deg"
            )
            print(rx_line, flush=True)
            self._set_state(
                rx_count=self._bump_state("rx_count"),
                imu_yaw=yaw_rel,
                imu_yaw_abs=yaw_abs,
                imu_pitch=feedback["pitch_deg"],
                imu_roll=feedback["roll_deg"],
                color=feedback["color"],
                last_rx_time=time.perf_counter(),
                last_crc_expected=self.return_parser.last_crc_expected,
                last_crc_got=self.return_parser.last_crc_got,
                last_rx_print=rx_line,
            )

    def _run(self):
        self.args.hz = max(1.0, self.args.hz)
        self.args.period = max(0.001, self.args.period)
        interval = 1.0 / self.args.hz
        amp_yaw = max(0.0, min(MAX_YAW_DEG, self.args.amp_yaw))
        start = time.perf_counter()

        try:
            with serial.Serial(self.args.port, self.args.baud, timeout=0.001, write_timeout=0.2) as ser:
                self._set_state(ok=True, opened=True, error="")

                while not self.stop_event.is_set():
                    now = time.perf_counter() - start
                    tracking = 1

                    if self.args.no_target_every > 0:
                        cycle = now % self.args.no_target_every
                        if cycle < 0.5:
                            tracking = 0

                    yaw_deg, v_yaw_deg_s = sine_yaw_sample(now, amp_yaw, self.args.period)
                    y = self.args.y_amp * math.sin(math.pi * now / self.args.period)

                    frame = make_frame(
                        tracking=tracking,
                        target_id=self.args.id,
                        armors_num=self.args.armors,
                        x=self.args.x,
                        y=y,
                        z=self.args.z,
                        yaw_deg=yaw_deg,
                        vx=0.0,
                        vy=0.0,
                        vz=0.0,
                        v_yaw=v_yaw_deg_s,
                    )
                    written = ser.write(frame)
                    ser.flush()

                    read_len = max(128, min(4096, ser.in_waiting or 0))
                    rx = ser.read(read_len)
                    if ser.in_waiting:
                        rx += ser.read(min(4096, ser.in_waiting))
                    if rx:
                        self._parse_rx_stream(rx)

                    tx_ok = written == SEND_FRAME_LEN
                    self._set_state(
                        ok=tx_ok,
                        error="" if tx_ok else f"short serial write: {written}/{SEND_FRAME_LEN} bytes",
                        tx_count=self._bump_state("tx_count", 1 if tx_ok else 0),
                        tx_fail=self._bump_state("tx_fail", 0 if tx_ok else 1),
                        last_tx_bytes=written,
                        last_tx_time=time.perf_counter(),
                        tracking=tracking,
                        x=self.args.x,
                        y=y,
                        z=self.args.z,
                        yaw_error=yaw_deg,
                        v_yaw=v_yaw_deg_s,
                    )

                    time.sleep(interval)
        except Exception as exc:
            self._set_state(ok=False, error=str(exc))


class VisionGui:
    def __init__(self, root, worker):
        self.root = root
        self.worker = worker
        self.history_len = 240
        self.yaw_error_history = deque(maxlen=self.history_len)
        self.imu_yaw_history = deque(maxlen=self.history_len)
        self.imu_pitch_history = deque(maxlen=self.history_len)

        root.title("Vision Serial Test Demo")
        root.geometry("980x620")

        self.canvas = tk.Canvas(root, width=980, height=560, bg="#101418", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.footer = tk.Label(root, text="", anchor="w", bg="#111111", fg="#dddddd", font=("Consolas", 10))
        self.footer.pack(fill=tk.X)

        self._draw_loop()

    def _line(self, x1, y1, x2, y2, fill="#3a4652", width=1):
        self.canvas.create_line(x1, y1, x2, y2, fill=fill, width=width)

    def _text(self, x, y, text, fill="#d8dee9", size=11, anchor="nw"):
        self.canvas.create_text(x, y, text=text, fill=fill, font=("Consolas", size), anchor=anchor)

    def _draw_panel(self, x, y, w, h, title):
        self.canvas.create_rectangle(x, y, x + w, y + h, fill="#161b22", outline="#30363d")
        self._text(x + 12, y + 10, title, fill="#f0f6fc", size=12)

    def _draw_target_view(self, snap):
        x0, y0, w, h = 24, 24, 430, 250
        self._draw_panel(x0, y0, w, h, "Simulated target sent to STM32")

        cx = x0 + w / 2
        cy = y0 + 145
        radius = 82
        self.canvas.create_oval(cx - radius, cy - radius, cx + radius, cy + radius, outline="#39424e")
        self._line(cx - radius - 18, cy, cx + radius + 18, cy)
        self._line(cx, cy - radius - 18, cx, cy + radius + 18)

        yaw = snap["yaw_error"]
        yaw_clamped = max(-MAX_YAW_DEG, min(MAX_YAW_DEG, yaw))
        dot_x = cx + (yaw_clamped / MAX_YAW_DEG) * radius
        dot_y = cy - (snap["z"] / 2.0) * radius
        dot_y = max(cy - radius, min(cy + radius, dot_y))
        color = "#ff6b6b" if snap["tracking"] else "#8b949e"
        self.canvas.create_oval(dot_x - 8, dot_y - 8, dot_x + 8, dot_y + 8, fill=color, outline="")

        self._text(x0 + 16, y0 + 42, f"tracking: {snap['tracking']}")
        self._text(x0 + 16, y0 + 64, f"yaw error: {yaw:+.2f} deg")
        self._text(x0 + 16, y0 + 86, f"x/y/z: {snap['x']:.2f}, {snap['y']:+.2f}, {snap['z']:.2f} m")
        self._text(x0 + 16, y0 + 108, f"v_yaw: {snap['v_yaw']:+.2f} deg/s")

    def _draw_feedback_view(self, snap):
        x0, y0, w, h = 492, 24, 464, 250
        self._draw_panel(x0, y0, w, h, "STM32 returned attitude, optional RX wire")

        age = snap["last_rx_age"]
        raw_age = snap["rx_raw_age"]
        online = age is not None and age < 0.5
        raw_online = raw_age is not None and raw_age < 0.5
        if online:
            status = "valid 0x5A return frame"
            status_color = "#3fb950"
        elif raw_online:
            status = "raw RX bytes seen, no valid fixed frame"
            status_color = "#d29922"
        else:
            status = "no recent return bytes"
            status_color = "#f85149"

        self._text(x0 + 16, y0 + 42, status, fill=status_color)
        self._text(x0 + 16, y0 + 68, f"valid frames: {snap['rx_count']}   crc fail: {snap['crc_fail']}")
        self._text(x0 + 16, y0 + 90, f"raw bytes: {snap['rx_bytes']}   dropped before 0x5A: {snap['dropped_bytes']}")

        yaw = snap["imu_yaw"]
        yaw_abs = snap["imu_yaw_abs"]
        pitch = snap["imu_pitch"]
        roll = snap["imu_roll"]
        if yaw is None:
            if snap["last_rx_hex"]:
                self._text(x0 + 16, y0 + 122, "last raw:", fill="#8b949e")
                self._text(x0 + 90, y0 + 122, snap["last_rx_hex"], fill="#8b949e", size=9)
                if snap["last_crc_expected"] is not None:
                    self._text(
                        x0 + 16,
                        y0 + 148,
                        f"last crc expected/got: 0x{snap['last_crc_expected']:04X} / 0x{snap['last_crc_got']:04X}",
                        fill="#8b949e",
                    )
            else:
                self._text(x0 + 16, y0 + 122, "connect USB-TTL RX to STM32 TX to see feedback", fill="#8b949e")
        else:
            self._text(x0 + 16, y0 + 112, f"yaw rel: {yaw:+7.2f} deg")
            self._text(x0 + 16, y0 + 138, f"pitch: {pitch:+8.2f} deg")
            self._text(x0 + 16, y0 + 164, f"roll:  {roll:+8.2f} deg")
            self._text(x0 + 16, y0 + 190, f"yaw abs: {yaw_abs:+7.2f} deg", fill="#8b949e")
            self._text(x0 + 16, y0 + 218, snap["last_rx_print"], fill="#8b949e", size=8)

            gauge_x = x0 + 270
            gauge_y = y0 + 150
            self._line(gauge_x - 120, gauge_y, gauge_x + 120, gauge_y, fill="#39424e", width=3)
            marker = gauge_x + max(-RETURN_YAW_SCALE_DEG, min(RETURN_YAW_SCALE_DEG, yaw)) / RETURN_YAW_SCALE_DEG * 120.0
            self.canvas.create_rectangle(marker - 3, gauge_y - 18, marker + 3, gauge_y + 18, fill="#58a6ff", outline="")
            self._text(gauge_x - 120, gauge_y + 28, f"-{RETURN_YAW_SCALE_DEG:g}")
            self._text(gauge_x + 98, gauge_y + 28, f"+{RETURN_YAW_SCALE_DEG:g}")

    def _draw_history(self, snap):
        x0, y0, w, h = 24, 304, 932, 230
        self._draw_panel(x0, y0, w, h, "History: red=sent yaw, blue=returned yaw relative, green=returned pitch")

        self.yaw_error_history.append(snap["yaw_error"])
        self.imu_yaw_history.append(snap["imu_yaw"])
        self.imu_pitch_history.append(snap["imu_pitch"])

        plot_x = x0 + 20
        plot_y = y0 + 45
        plot_w = w - 40
        plot_h = h - 70
        mid_y = plot_y + plot_h / 2
        self.canvas.create_rectangle(plot_x, plot_y, plot_x + plot_w, plot_y + plot_h, outline="#30363d")
        self._line(plot_x, mid_y, plot_x + plot_w, mid_y, fill="#30363d")

        def draw_series(values, color, scale):
            pts = []
            vals = list(values)
            for i, val in enumerate(vals):
                if val is None:
                    continue
                x = plot_x + i * plot_w / max(1, self.history_len - 1)
                y = mid_y - max(-scale, min(scale, val)) / scale * (plot_h / 2 - 8)
                pts.extend([x, y])
            if len(pts) >= 4:
                self.canvas.create_line(*pts, fill=color, width=2)

        draw_series(self.yaw_error_history, "#ff6b6b", YAW_PLOT_SCALE_DEG)
        draw_series(self.imu_yaw_history, "#58a6ff", YAW_PLOT_SCALE_DEG)
        draw_series(self.imu_pitch_history, "#3fb950", YAW_PLOT_SCALE_DEG)

        self._text(
            plot_x,
            plot_y + plot_h + 10,
            f"Scale: all curves +/-{YAW_PLOT_SCALE_DEG:g} deg",
            fill="#8b949e",
        )
        self._text(
            plot_x + 520,
            plot_y + plot_h + 10,
            f"now: sent yaw {snap['yaw_error']:+7.2f} deg",
            fill="#ff6b6b",
        )
        if snap["imu_yaw"] is None:
            returned_text = "returned yaw: --"
        else:
            returned_text = f"returned yaw rel {snap['imu_yaw']:+7.2f} deg, abs {snap['imu_yaw_abs']:+7.2f} deg"
        self._text(
            plot_x + 520,
            plot_y + plot_h + 28,
            returned_text,
            fill="#58a6ff",
        )

    def _draw_loop(self):
        snap = self.worker.snapshot()
        self.canvas.delete("all")

        self._draw_target_view(snap)
        self._draw_feedback_view(snap)
        self._draw_history(snap)

        if snap["ok"]:
            status = (
                f"TX {snap['tx_count']} frames | last write {snap['last_tx_bytes']}/{SEND_FRAME_LEN} bytes | "
                f"RX {snap['rx_bytes']} bytes, valid {snap['rx_count']}, crc fail {snap['crc_fail']} | port ok"
            )
        elif not snap["opened"] and not snap["error"]:
            status = "opening serial port..."
        else:
            status = f"serial error: {snap['error']} | TX fail {snap['tx_fail']}"
        self.footer.config(text=status)

        self.root.after(33, self._draw_loop)


def parse_args():
    parser = argparse.ArgumentParser(description="GUI fixed-frame vision serial demo.")
    parser.add_argument("--port", required=True, help="Serial port, for example COM7.")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate. Must match STM32.")
    parser.add_argument("--hz", type=float, default=50.0, help="Send frequency.")
    parser.add_argument("--amp-yaw", type=float, default=MAX_YAW_DEG,
                        help=f"Yaw error amplitude in degrees, max {MAX_YAW_DEG:g}.")
    parser.add_argument("--period", type=float, default=DEFAULT_PERIOD_S, help="Yaw sine period in seconds; larger is slower.")
    parser.add_argument("--x", type=float, default=5.0, help="Target x, meters.")
    parser.add_argument("--y-amp", type=float, default=0.5, help="Target y sine amplitude, meters.")
    parser.add_argument("--z", type=float, default=0.2, help="Target z, meters.")
    parser.add_argument("--id", type=int, default=3, help="Target id field.")
    parser.add_argument("--armors", type=int, default=1, help="Armors number field.")
    parser.add_argument("--no-target-every", type=float, default=0.0,
                        help="If >0, send no-target frames for 0.5s every N seconds.")
    return parser.parse_args()


def main():
    args = parse_args()
    args.amp_yaw = max(0.0, min(MAX_YAW_DEG, args.amp_yaw))
    print(f"GUI yaw amplitude: +/-{args.amp_yaw:g} deg, plot scale: +/-{YAW_PLOT_SCALE_DEG:g} deg", flush=True)
    worker = SerialVisionWorker(args)
    worker.start()

    root = tk.Tk()
    app = VisionGui(root, worker)

    def on_close():
        worker.stop()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
