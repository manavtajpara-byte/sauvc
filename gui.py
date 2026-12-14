#!/usr/bin/env python3
"""SAUVC Custom AUV Flight Controller GUI

Tkinter dashboard for the user's Arduino Nano + MPU6050 + QMC5883P and
8 reversible-ESC / 6-DOF thruster-mixer firmware.

Serial protocol implemented by the Nano firmware:
  Host -> Nano: DOF,surge,sway,heave,roll,pitch,yaw | STOP | STATUS | PING | m | c
  Nano -> Host: startup/log messages, 15-column pipe-separated IMU telemetry,
                STATUS/ACK/PONG lines.

The Nano performs the 6x8 mixer and yaw heading-hold internally. This GUI
sends normalized DOF commands and displays actual reported IMU telemetry.
Thruster bars are explicitly a command-matrix PREVIEW, not ESC PWM feedback:
the current firmware does not stream measured per-ESC pulse widths.

Run:
  python3 sauvc_custom_fc_gui.py

Dependency:
  sudo apt install python3-tk python3-serial
"""
from __future__ import annotations

import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
from collections import deque
from typing import Optional

try:
    import serial
    from serial.tools import list_ports
    HAVE_SERIAL = True
except ImportError:
    serial = None
    list_ports = None
    HAVE_SERIAL = False

BAUD_RATE = 115200
SEND_PERIOD_MS = 100             # Nano command watchdog is 500 ms
STATUS_PERIOD_MS = 1000
TELEMETRY_STALE_S = 1.5
DRIFT_WINDOW_S = 30.0

AXES = ("SURGE", "SWAY", "HEAVE", "ROLL", "PITCH", "YAW")
AXIS_LABELS = ("Surge / Forward", "Sway / Right", "Heave / Up",
               "Roll / Right", "Pitch / Nose up", "Yaw / Right")
KEYMAP = {
    "w": (0, +1), "s": (0, -1),
    "a": (1, -1), "d": (1, +1),
    "r": (2, +1), "f": (2, -1),
    "u": (3, -1), "o": (3, +1),
    "i": (4, +1), "k": (4, -1),
    "j": (5, -1), "l": (5, +1),
}

# Exact thruster allocation signs supplied by the user. T1..T8 = ESC1..ESC8.
MIXER = (
    (+1, -1, -1, -1, -1, -1),  # T1
    (+1, +1, -1, +1, -1, +1),  # T2
    (+1, +1, +1, -1, +1, +1),  # T3
    (+1, -1, +1, +1, +1, -1),  # T4
    (-1, -1, -1, -1, +1, +1),  # T5
    (-1, +1, -1, +1, +1, -1),  # T6
    (-1, +1, +1, -1, -1, +1),  # T7
    (-1, -1, +1, +1, -1, -1),  # T8
)

BG = "#0b1118"
PANEL = "#121c27"
PANEL2 = "#172331"
BORDER = "#293847"
TEXT = "#e6edf3"
MUTED = "#93a4b5"
CYAN = "#36c5f0"
GREEN = "#35c477"
AMBER = "#f0b44d"
RED = "#f06464"


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap180(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def parse_header(line: str) -> Optional[list[str]]:
    parts = [p.strip().upper() for p in line.split("|")]
    if "ROLL" in parts and "PITCH" in parts and "FUSED_YAW" in parts:
        return parts
    return None


def parse_telemetry(line: str, header: Optional[list[str]]) -> tuple[Optional[list[str]], Optional[dict[str, float]]]:
    new_header = parse_header(line)
    if new_header:
        return new_header, None
    if not header:
        return header, None
    parts = [p.strip() for p in line.split("|")]
    if len(parts) != len(header):
        return header, None
    try:
        values = [float(v) for v in parts]
    except ValueError:
        return header, None
    return header, dict(zip(header, values))


def choose_ports() -> list[str]:
    if not HAVE_SERIAL:
        return []
    found = []
    try:
        for info in list_ports.comports():
            dev = info.device or ""
            if dev.startswith(("/dev/ttyUSB", "/dev/ttyACM")) or dev.startswith("COM"):
                found.append(dev)
    except Exception:
        pass
    return sorted(set(found))


class NanoLink:
    """Thread-safe serial reader/writer; all GUI updates go through a queue."""
    def __init__(self):
        self.ser = None
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self.reader: Optional[threading.Thread] = None
        self.port = ""

    @property
    def connected(self) -> bool:
        with self.lock:
            return bool(self.ser is not None and getattr(self.ser, "is_open", False))

    def connect(self, port: str) -> None:
        if not HAVE_SERIAL:
            raise RuntimeError("pySerial is missing. Install with: sudo apt install python3-serial")
        if self.connected:
            self.disconnect(send_stop=True)
        kwargs = dict(port=port, baudrate=BAUD_RATE, timeout=0.08, write_timeout=0.5)
        try:
            device = serial.Serial(**kwargs, exclusive=True)
        except TypeError:
            device = serial.Serial(**kwargs)
        with self.lock:
            self.ser = device
            self.port = port
        self.stop_event.clear()
        self.reader = threading.Thread(target=self._read_loop, daemon=True,
                                       name="NanoSerialReader")
        self.reader.start()
        self.events.put(("info", f"Connected to {port}; waiting for Nano calibration/header."))

    def _read_loop(self) -> None:
        while not self.stop_event.is_set():
            with self.lock:
                device = self.ser
            if device is None:
                break
            try:
                raw = device.readline()
            except Exception as exc:
                if not self.stop_event.is_set():
                    self.events.put(("error", f"Serial read failed: {exc}"))
                break
            if raw:
                line = raw.decode("utf-8", errors="replace").strip()
                if line:
                    self.events.put(("line", line))
        # Drop a failed/disappeared USB device so the UI cannot mistake an
        # open-but-dead file descriptor for a healthy link.
        if not self.stop_event.is_set():
            with self.lock:
                if self.ser is device:
                    self.ser = None
            try:
                device.close()
            except Exception:
                pass
        self.events.put(("reader_done", None))

    def send_line(self, line: str) -> bool:
        with self.lock:
            device = self.ser
            if device is None or not getattr(device, "is_open", False):
                return False
            try:
                device.write((line.strip() + "\n").encode("ascii", errors="strict"))
                device.flush()
                return True
            except Exception as exc:
                self.events.put(("error", f"Serial write failed: {exc}"))
                return False

    def send_dof(self, values: list[float]) -> bool:
        vals = [clamp(float(v), -1.0, 1.0) for v in values]
        return self.send_line("DOF," + ",".join(f"{v:.3f}" for v in vals))

    def disconnect(self, send_stop: bool = True) -> None:
        if send_stop:
            self.send_line("STOP")
            time.sleep(0.03)
        self.stop_event.set()
        with self.lock:
            device, self.ser = self.ser, None
        if device is not None:
            try:
                device.close()
            except Exception:
                pass
        self.port = ""


class AttitudeHUD(tk.Canvas):
    """Simple compass + artificial horizon drawn from Nano ROLL/PITCH/FUSED_YAW."""
    def __init__(self, parent, width=390, height=345):
        super().__init__(parent, width=width, height=height, bg=PANEL,
                         highlightthickness=0)
        self.w, self.h = width, height
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = None
        self.fresh = False
        self.bind("<Configure>", lambda _e: self.redraw())
        self.redraw()

    def update_values(self, roll, pitch, yaw, fresh=True):
        self.roll, self.pitch, self.yaw, self.fresh = roll, pitch, yaw, fresh
        self.redraw()

    def redraw(self):
        self.delete("all")
        w, h = max(self.winfo_width(), 260), max(self.winfo_height(), 250)
        cx, cy = w * 0.50, h * 0.53
        radius = min(w * 0.43, h * 0.40)
        # Compass outer ring.
        self.create_oval(cx-radius, cy-radius, cx+radius, cy+radius,
                         outline=BORDER, width=9)
        self.create_oval(cx-radius+8, cy-radius+8, cx+radius-8, cy+radius-8,
                         outline="#34485b", width=1)
        if self.yaw is None or not self.fresh:
            self.create_text(cx, cy, text="WAITING FOR IMU", fill=AMBER,
                             font=("DejaVu Sans Mono", 12, "bold"))
            return
        for deg in range(0, 360, 10):
            a = math.radians(deg - self.yaw - 90)
            major = (deg % 30 == 0)
            r1 = radius - (18 if major else 11)
            x1, y1 = cx + math.cos(a)*r1, cy + math.sin(a)*r1
            x2, y2 = cx + math.cos(a)*(radius-5), cy + math.sin(a)*(radius-5)
            self.create_line(x1, y1, x2, y2, fill=TEXT if major else MUTED,
                             width=2 if major else 1)
            if deg in (0, 90, 180, 270):
                tx, ty = cx + math.cos(a)*(radius-34), cy + math.sin(a)*(radius-34)
                label = {0:"N", 90:"E", 180:"S", 270:"W"}[deg]
                self.create_text(tx, ty, text=label, fill=CYAN if deg == 0 else TEXT,
                                 font=("DejaVu Sans", 11, "bold"))
        # Horizon panel: rotate the horizon line by roll, shift it by pitch.
        hr = radius * 0.58
        self.create_oval(cx-hr, cy-hr, cx+hr, cy+hr, fill="#111923",
                         outline="#506174", width=2)
        # draw a pitch ladder in the local horizon coordinates
        rot = math.radians(-self.roll)
        ca, sa = math.cos(rot), math.sin(rot)
        shift = clamp(self.pitch, -35, 35) * hr / 35.0
        for p in (-20, -10, 0, 10, 20):
            yy = p * hr / 35.0 + shift
            half = hr * (0.36 if p == 0 else 0.20)
            x1, y1 = -half, yy
            x2, y2 = half, yy
            X1, Y1 = cx + x1*ca-y1*sa, cy + x1*sa+y1*ca
            X2, Y2 = cx + x2*ca-y2*sa, cy + x2*sa+y2*ca
            self.create_line(X1, Y1, X2, Y2, fill=AMBER if p == 0 else MUTED,
                             width=3 if p == 0 else 1)
        # Fixed vehicle reference mark.
        self.create_line(cx-hr*0.48, cy, cx-hr*0.15, cy, fill=TEXT, width=3)
        self.create_line(cx+hr*0.15, cy, cx+hr*0.48, cy, fill=TEXT, width=3)
        self.create_oval(cx-4, cy-4, cx+4, cy+4, fill=AMBER, outline="")
        # Heading readout and roll/pitch values.
        self.create_rectangle(cx-58, cy-hr+10, cx+58, cy-hr+42,
                              fill=BG, outline=CYAN, width=1)
        self.create_text(cx, cy-hr+26, text=f"HDG {self.yaw % 360:06.2f}°",
                         fill=CYAN, font=("DejaVu Sans Mono", 11, "bold"))
        self.create_text(cx, h-19, text=f"ROLL {self.roll:+.2f}°     PITCH {self.pitch:+.2f}°",
                         fill=TEXT, font=("DejaVu Sans Mono", 10, "bold"))


class TrendPlot(tk.Canvas):
    """Small rolling trend plot; no matplotlib dependency."""
    def __init__(self, parent, title: str, key: str, unit: str, height=150):
        super().__init__(parent, height=height, bg="#0d151e", highlightthickness=1,
                         highlightbackground=BORDER)
        self.title, self.key, self.unit = title, key, unit
        self.samples: deque[tuple[float, float]] = deque(maxlen=240)
        self.bind("<Configure>", lambda _e: self.redraw())
        self.redraw()

    def add(self, t: float, value: Optional[float]):
        if value is None:
            return
        self.samples.append((t, value))
        self.redraw()

    def redraw(self):
        self.delete("all")
        w, h = max(self.winfo_width(), 180), max(self.winfo_height(), 110)
        self.create_text(10, 10, anchor="nw", text=self.title,
                         fill=TEXT, font=("DejaVu Sans", 9, "bold"))
        if len(self.samples) < 2:
            self.create_text(w/2, h/2, text="Collecting telemetry…", fill=MUTED)
            return
        now = self.samples[-1][0]
        pts = [(t, v) for t, v in self.samples if now-t <= 30.0]
        if len(pts) < 2:
            return
        vals = [v for _, v in pts]
        lo, hi = min(vals), max(vals)
        if abs(hi-lo) < 0.2:
            mid = (hi+lo)/2
            lo, hi = mid-0.2, mid+0.2
        pad_l, pad_r, pad_t, pad_b = 42, 10, 30, 24
        x0, x1, y0, y1 = pad_l, w-pad_r, h-pad_b, pad_t
        for i in range(5):
            yy = y1 + (y0-y1)*i/4
            self.create_line(x0, yy, x1, yy, fill="#243443")
        self.create_text(5, y1+3, anchor="nw", text=f"{hi:.1f}", fill=MUTED,
                         font=("DejaVu Sans Mono", 8))
        self.create_text(5, y0-10, anchor="nw", text=f"{lo:.1f}", fill=MUTED,
                         font=("DejaVu Sans Mono", 8))
        t0 = pts[0][0]
        span = max(1.0, pts[-1][0]-t0)
        coords = []
        for t, v in pts:
            x = x0 + (t-t0)/span*(x1-x0)
            y = y0 - (v-lo)/(hi-lo)*(y0-y1)
            coords.extend((x, y))
        if len(coords) >= 4:
            self.create_line(*coords, fill=CYAN, width=2, smooth=False)
        self.create_text(x0, h-5, anchor="sw", text="30 s window", fill=MUTED,
                         font=("DejaVu Sans", 8))
        self.create_text(x1, 10, anchor="ne", text=self.unit, fill=MUTED,
                         font=("DejaVu Sans", 8))


class CustomFCApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("SAUVC | Custom AUV Flight Controller")
        self.geometry("1450x920")
        self.minsize(1120, 720)
        self.configure(bg=BG)

        self.link = NanoLink()
        self.header: Optional[list[str]] = None
        self.telemetry: dict[str, float] = {}
        self.status_reply: dict[str, str] = {}
        self.ready = False
        self.last_telemetry_t = 0.0
        self.last_status_request = 0.0
        self.control_enabled = False
        self.values = [0.0] * 6
        self.master_power = tk.DoubleVar(value=0.15)
        self.axis_vars: list[tk.DoubleVar] = [tk.DoubleVar(value=0.0) for _ in range(6)]
        self.axis_value_labels: list[ttk.Label] = []
        self.held: dict[str, tuple[int, int]] = {}
        self.keyboard_enabled = tk.BooleanVar(value=True)
        self._closing = False
        self._last_roll_sample: Optional[tuple[float, float]] = None
        self.roll_rate_f = 0.0
        self.yaw_unwrapped: Optional[float] = None
        self._last_yaw_wrapped: Optional[float] = None
        self.drift_samples: deque[tuple[float, float]] = deque(maxlen=400)
        self.last_drift_dpm: Optional[float] = None
        self.last_roll_rate: Optional[float] = None
        self.log_lines: deque[str] = deque(maxlen=1500)
        self.thruster_bar_canvas: list[tk.Canvas] = []
        self.thruster_text_labels: list[ttk.Label] = []
        self.value_labels: dict[str, ttk.Label] = {}
        self.status_labels: dict[str, ttk.Label] = {}

        self._setup_styles()
        self._build()
        self._refresh_ports()
        self.bind_all("<KeyPress>", self._on_key_press)
        self.bind_all("<KeyRelease>", self._on_key_release)
        self.bind("<Unmap>", self._on_unmap)
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(40, self._drain_serial_events)
        self.after(100, self._control_tick)
        self.after(250, self._ui_tick)
        self.after(1000, self._status_tick)

    # ----------------------------- styling/layout -------------------------
    def _setup_styles(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TFrame", background=BG)
        style.configure("Panel.TFrame", background=PANEL)
        style.configure("Panel2.TFrame", background=PANEL2)
        style.configure("TLabel", background=BG, foreground=TEXT,
                        font=("DejaVu Sans", 9))
        style.configure("Panel.TLabel", background=PANEL, foreground=TEXT)
        style.configure("Muted.TLabel", background=PANEL, foreground=MUTED)
        style.configure("Title.TLabel", background=BG, foreground=TEXT,
                        font=("DejaVu Sans", 16, "bold"))
        style.configure("Big.TLabel", background=PANEL, foreground=CYAN,
                        font=("DejaVu Sans Mono", 21, "bold"))
        style.configure("Value.TLabel", background=PANEL, foreground=TEXT,
                        font=("DejaVu Sans Mono", 12, "bold"))
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", background=PANEL2, foreground=TEXT,
                        padding=(16, 8), font=("DejaVu Sans", 9, "bold"))
        style.map("TNotebook.Tab", background=[("selected", "#24465a")],
                  foreground=[("selected", "#ffffff")])
        style.configure("TButton", padding=7)
        style.configure("Accent.TButton", background="#12617c", foreground="white",
                         font=("DejaVu Sans", 9, "bold"))
        style.map("Accent.TButton", background=[("active", "#197b9c")])
        style.configure("Stop.TButton", background="#a52f38", foreground="white",
                         font=("DejaVu Sans", 10, "bold"), padding=9)
        style.map("Stop.TButton", background=[("active", "#c7434c")])
        style.configure("TLabelframe", background=BG, foreground=TEXT)
        style.configure("TLabelframe.Label", background=BG, foreground=CYAN,
                        font=("DejaVu Sans", 9, "bold"))
        style.configure("TScale", background=PANEL)
        style.configure("TCheckbutton", background=BG, foreground=TEXT)
        style.configure("TCombobox", fieldbackground=PANEL2, background=PANEL2,
                        foreground=TEXT)

    def _panel(self, parent, title: str, padding=10):
        frame = ttk.LabelFrame(parent, text=title, padding=padding)
        return frame

    def _build(self):
        header = tk.Frame(self, bg="#101e2b", height=62)
        header.pack(fill="x")
        header.pack_propagate(False)
        tk.Label(header, text="SAUVC  |  CUSTOM AUV FLIGHT CONTROLLER",
                 bg="#101e2b", fg=TEXT, font=("DejaVu Sans", 16, "bold")).pack(
                     side="left", padx=18)
        tk.Label(header, text="ARDUINO NANO  •  6 DOF  •  8 THRUSTERS",
                 bg="#101e2b", fg=CYAN, font=("DejaVu Sans Mono", 9, "bold")).pack(
                     side="right", padx=18)

        self._build_connection_bar()
        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill="both", expand=True, padx=8, pady=(0, 6))
        self._tab_dashboard()
        self._tab_control()
        self._tab_thrusters()
        self._tab_sensors()
        self._tab_console()
        footer = tk.Frame(self, bg="#101e2b", height=27)
        footer.pack(fill="x", side="bottom")
        footer.pack_propagate(False)
        self.footer_var = tk.StringVar(value="DISCONNECTED  |  ESC outputs must be verified with motors safely disabled")
        tk.Label(footer, textvariable=self.footer_var, bg="#101e2b", fg=MUTED,
                 anchor="w", font=("DejaVu Sans Mono", 8)).pack(fill="both", padx=10)

    def _build_connection_bar(self):
        bar = self._panel(self, "FLIGHT CONTROLLER CONNECTION", padding=8)
        bar.pack(fill="x", padx=8, pady=7)
        ttk.Label(bar, text="Serial port:").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar(value="/dev/ttyUSB0")
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=22,
                                       values=choose_ports())
        self.port_combo.grid(row=0, column=1, padx=5)
        ttk.Button(bar, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=3)
        ttk.Label(bar, text=f"Baud: {BAUD_RATE}").grid(row=0, column=3, padx=(12, 4))
        self.connect_btn = ttk.Button(bar, text="CONNECT + CALIBRATION MONITOR",
                                      style="Accent.TButton", command=self._connect)
        self.connect_btn.grid(row=0, column=4, padx=5)
        self.disconnect_btn = ttk.Button(bar, text="Disconnect", command=self._disconnect,
                                         state="disabled")
        self.disconnect_btn.grid(row=0, column=5, padx=4)
        self.stop_btn = ttk.Button(bar, text="EMERGENCY STOP", style="Stop.TButton",
                                   command=self._stop_all)
        self.stop_btn.grid(row=0, column=6, padx=(14, 4))
        self.link_status_var = tk.StringVar(value="DISCONNECTED")
        self.link_status_label = tk.Label(bar, textvariable=self.link_status_var,
                                           bg=PANEL, fg=RED,
                                           font=("DejaVu Sans Mono", 10, "bold"))
        self.link_status_label.grid(row=0, column=7, padx=12)
        bar.columnconfigure(8, weight=1)

    # ----------------------------- Dashboard ------------------------------
    def _tab_dashboard(self):
        tab = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(tab, text="Dashboard")
        cards = ttk.Frame(tab)
        cards.pack(fill="x", pady=(0, 8))
        for title, key in (("SERIAL LINK", "link"), ("IMU TELEMETRY", "imu"),
                           ("MAGNETOMETER", "mag"), ("ESC FAILSAFE", "failsafe")):
            card = ttk.Frame(cards, style="Panel.TFrame", padding=9)
            card.pack(side="left", fill="x", expand=True, padx=3)
            ttk.Label(card, text=title, style="Muted.TLabel").pack(anchor="w")
            value = ttk.Label(card, text="WAITING", style="Value.TLabel")
            value.pack(anchor="w", pady=(4, 0))
            self.status_labels[key] = value

        upper = ttk.Frame(tab)
        upper.pack(fill="both", expand=True)
        hud_panel = self._panel(upper, "ATTITUDE + HEADING HUD", padding=5)
        hud_panel.pack(side="left", fill="both", expand=False, padx=(0, 8))
        self.hud = AttitudeHUD(hud_panel, 390, 345)
        self.hud.pack(fill="both", expand=True)

        right = ttk.Frame(upper)
        right.pack(side="left", fill="both", expand=True)
        readouts = self._panel(right, "LIVE FLIGHT DATA", padding=10)
        readouts.pack(fill="x")
        fields = [
            ("FUSED YAW", "yaw", "°"), ("RAW HEADING", "raw_heading", "°"),
            ("FILTERED HEADING", "filtered_heading", "°"), ("ROLL", "roll", "°"),
            ("PITCH", "pitch", "°"), ("YAW RATE", "yaw_rate", "°/s"),
            ("ROLL RATE (derived)", "roll_rate", "°/s"),
            ("YAW DRIFT ESTIMATE", "drift", "°/min"),
        ]
        for i, (label, key, unit) in enumerate(fields):
            row, col = divmod(i, 2)
            cell = ttk.Frame(readouts, style="Panel.TFrame")
            cell.grid(row=row, column=col, sticky="ew", padx=7, pady=7)
            ttk.Label(cell, text=label, style="Muted.TLabel").pack(anchor="w")
            val = ttk.Label(cell, text="--", style="Big.TLabel")
            val.pack(anchor="w")
            self.value_labels[key] = val
        readouts.columnconfigure(0, weight=1)
        readouts.columnconfigure(1, weight=1)

        quick = self._panel(right, "CONTROLLER STATE", padding=10)
        quick.pack(fill="both", expand=True, pady=(8, 0))
        self.control_state_var = tk.StringVar(value="OUTPUT CONTROL DISABLED")
        ttk.Label(quick, textvariable=self.control_state_var,
                  font=("DejaVu Sans", 12, "bold"), foreground=AMBER).pack(anchor="w")
        self.compass_state_var = tk.StringVar(value="Compass: waiting for telemetry")
        ttk.Label(quick, textvariable=self.compass_state_var).pack(anchor="w", pady=4)
        self.sensor_error_var = tk.StringVar(value="MPU errors: --     MAG errors: --")
        ttk.Label(quick, textvariable=self.sensor_error_var).pack(anchor="w", pady=3)
        self.yaw_drift_note_var = tk.StringVar(
            value="Yaw drift is estimated only while outputs are stopped and compass is valid/trusted.")
        ttk.Label(quick, textvariable=self.yaw_drift_note_var, wraplength=530,
                  foreground=MUTED).pack(anchor="w", pady=(5, 0))

        plots = ttk.Frame(tab)
        plots.pack(fill="x", pady=(8, 0))
        self.yaw_plot = TrendPlot(plots, "FUSED YAW TREND (UNWRAPPED)", "yaw", "degrees")
        self.yaw_plot.pack(side="left", fill="both", expand=True, padx=(0, 4))
        self.roll_plot = TrendPlot(plots, "ROLL TREND", "roll", "degrees")
        self.roll_plot.pack(side="left", fill="both", expand=True, padx=(4, 0))

    # ----------------------------- Manual Control -------------------------
    def _tab_control(self):
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text="Manual Control")
        intro = ttk.Label(tab, text=(
            "Use sliders or hold the keyboard keys. The Nano applies the 6x8 mixer. "
            "Zero yaw input invokes the Nano's compass heading-hold controller."
        ), wraplength=1100, foreground=MUTED)
        intro.pack(anchor="w", pady=(0, 8))

        control_row = ttk.Frame(tab)
        control_row.pack(fill="both", expand=True)
        sliders = self._panel(control_row, "6-DOF COMMANDS  |  -1.00 TO +1.00", padding=12)
        sliders.pack(side="left", fill="both", expand=True, padx=(0, 8))
        for i, label in enumerate(AXIS_LABELS):
            row = ttk.Frame(sliders, style="Panel.TFrame")
            row.pack(fill="x", pady=8)
            top = ttk.Frame(row, style="Panel.TFrame")
            top.pack(fill="x")
            ttk.Label(top, text=label, style="Panel.TLabel",
                      font=("DejaVu Sans", 9, "bold")).pack(side="left")
            value_label = ttk.Label(top, text="0.00", style="Panel.TLabel",
                                    font=("DejaVu Sans Mono", 10, "bold"))
            value_label.pack(side="right")
            self.axis_value_labels.append(value_label)
            scale = ttk.Scale(row, from_=-1.0, to=1.0, orient="horizontal",
                              variable=self.axis_vars[i],
                              command=lambda v, idx=i: self._on_slider(idx, v))
            scale.pack(fill="x", pady=(3, 0))
            ttk.Label(row, text="-1.0  FULL NEGATIVE                         0                         FULL POSITIVE  +1.0",
                      style="Muted.TLabel").pack(fill="x")

        side = ttk.Frame(control_row)
        side.pack(side="left", fill="both", expand=True)
        enable_box = self._panel(side, "OUTPUT ENABLE / SAFETY", padding=12)
        enable_box.pack(fill="x")
        ttk.Label(enable_box, text="The Nano begins driving ESC outputs when it receives DOF commands.\n"
                  "Enabling control starts a 10 Hz DOF keepalive. STOP sends STOP immediately.",
                  wraplength=450, foreground=MUTED).pack(anchor="w")
        self.enable_control_btn = ttk.Button(enable_box, text="ENABLE CONTROL",
                                             style="Accent.TButton", command=self._enable_control)
        self.enable_control_btn.pack(fill="x", pady=(12, 5))
        ttk.Button(enable_box, text="HEADING HOLD (YAW INPUT = 0)",
                   command=self._heading_hold).pack(fill="x", pady=3)
        ttk.Button(enable_box, text="ZERO ALL DOF (CONTROL REMAINS ENABLED)",
                   command=self._zero_all).pack(fill="x", pady=3)
        ttk.Button(enable_box, text="STOP ALL THRUSTERS", style="Stop.TButton",
                   command=self._stop_all).pack(fill="x", pady=(8, 2))

        gain_box = self._panel(side, "KEYBOARD POWER", padding=12)
        gain_box.pack(fill="x", pady=(8, 0))
        self.power_label = ttk.Label(gain_box, text="15%", font=("DejaVu Sans Mono", 13, "bold"))
        self.power_label.pack(anchor="e")
        ttk.Scale(gain_box, from_=0.05, to=0.60, orient="horizontal",
                  variable=self.master_power,
                  command=lambda v: self.power_label.configure(text=f"{float(v)*100:.0f}%" )).pack(fill="x")
        ttk.Label(gain_box, text="Keyboard range is limited to 60% command.\n"
                  "Sliders remain independently adjustable from -100% to +100%.",
                  foreground=MUTED).pack(anchor="w", pady=(4, 0))

        keys = self._panel(tab, "KEYBOARD / MOMENTARY MOVEMENT", padding=10)
        keys.pack(fill="x", pady=(10, 0))
        key_rows = [
            ("SURGE", (("W", 0, +1), ("S", 0, -1))),
            ("SWAY", (("D", 1, +1), ("A", 1, -1))),
            ("HEAVE", (("R", 2, +1), ("F", 2, -1))),
            ("ROLL", (("O", 3, +1), ("U", 3, -1))),
            ("PITCH", (("I", 4, +1), ("K", 4, -1))),
            ("YAW", (("L", 5, +1), ("J", 5, -1))),
        ]
        grid = ttk.Frame(keys)
        grid.pack(fill="x")
        for col, (axis, buttons) in enumerate(key_rows):
            cell = ttk.Frame(grid)
            cell.grid(row=0, column=col, padx=4, sticky="nsew")
            ttk.Label(cell, text=axis, font=("DejaVu Sans", 8, "bold")).pack()
            btnrow = ttk.Frame(cell)
            btnrow.pack()
            for letter, idx, sign in buttons:
                b = tk.Button(btnrow, text=letter, width=3, bg="#24465a", fg="white",
                              activebackground="#32799a", relief="raised")
                b.pack(side="left", padx=2, pady=4)
                b.bind("<ButtonPress-1>", lambda _e, k=f"btn_{letter}", a=idx, s=sign:
                       self._hold_control(k, a, s))
                b.bind("<ButtonRelease-1>", lambda _e, k=f"btn_{letter}":
                       self._release_control(k))
        for col in range(6):
            grid.columnconfigure(col, weight=1)
        ttk.Label(keys, text="W/S Surge  •  A/D Sway  •  R/F Heave  •  U/O Roll  •  I/K Pitch  •  J/L Yaw  •  SPACE or ESC = STOP",
                  foreground=MUTED).pack(anchor="w", pady=(5, 0))

    # ----------------------------- Thruster page --------------------------
    def _tab_thrusters(self):
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text="Thrusters + Mixer")
        note = ttk.Label(tab, text=(
            "T1..T8 use ESC outputs on Nano pins D2..D9. Bars below are a calculated preview "
            "of the supplied DOF sign matrix only. They are NOT measured ESC PWM feedback; "
            "the current Nano telemetry does not transmit individual ESC pulse widths, and its "
            "on-board yaw-hold correction is not included in this preview."
        ), wraplength=1200, foreground=AMBER)
        note.pack(anchor="w", pady=(0, 10))
        body = ttk.Frame(tab)
        body.pack(fill="both", expand=True)
        mixbox = self._panel(body, "REQUESTED MATRIX MIX PREVIEW", padding=12)
        mixbox.pack(side="left", fill="both", expand=True, padx=(0, 8))
        self.thruster_bar_canvas = []
        self.thruster_text_labels = []
        for i in range(8):
            row = ttk.Frame(mixbox, style="Panel.TFrame")
            row.pack(fill="x", pady=9)
            ttk.Label(row, text=f"T{i+1}", width=4, style="Panel.TLabel",
                      font=("DejaVu Sans Mono", 10, "bold")).pack(side="left")
            c = tk.Canvas(row, width=420, height=22, bg="#0d151e",
                          highlightthickness=1, highlightbackground=BORDER)
            c.pack(side="left", fill="x", expand=True, padx=6)
            self.thruster_bar_canvas.append(c)
            lab = ttk.Label(row, text="0.000", width=9, style="Panel.TLabel")
            lab.pack(side="right")
            self.thruster_text_labels.append(lab)
        matrix_box = self._panel(body, "6 × 8 SIGN MATRIX", padding=10)
        matrix_box.pack(side="left", fill="y")
        matrix = ttk.Treeview(matrix_box, columns=[f"T{i}" for i in range(1, 9)],
                              show="tree headings", height=7)
        matrix.heading("#0", text="DOF")
        matrix.column("#0", width=75, anchor="center")
        for i in range(1, 9):
            matrix.heading(f"T{i}", text=f"T{i}")
            matrix.column(f"T{i}", width=42, anchor="center")
        for name, row in zip(AXES, zip(*MIXER)):
            matrix.insert("", "end", text=name, values=[f"{v:+d}" for v in row])
        matrix.pack()
        ttk.Label(matrix_box, text="ESC signal pins\nT1=D2  T2=D3  T3=D4  T4=D5\n"
                  "T5=D6  T6=D7  T7=D8  T8=D9",
                  foreground=MUTED, justify="left").pack(anchor="w", pady=10)

    # ----------------------------- Sensors / calibration ------------------
    def _tab_sensors(self):
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text="Sensors + Calibration")
        top = ttk.Frame(tab)
        top.pack(fill="x")
        vals = [
            ("RAW HEADING", "RAW_HEADING"), ("FILTERED HEADING", "FILTERED_HEADING"),
            ("MAG X", "MAG_X"), ("MAG Y", "MAG_Y"), ("MAG Z", "MAG_Z"),
            ("MPU ERR", "MPU_ERR"), ("MAG ERR", "MAG_ERR"),
            ("MAG VALID", "MAG_VALID"), ("MAG TRUSTED", "MAG_TRUSTED"),
            ("YAW RATE", "YAW_RATE"), ("ESC FAILSAFE", "ESC_FAILSAFE"),
        ]
        for i, (name, key) in enumerate(vals):
            card = ttk.Frame(top, style="Panel.TFrame", padding=8)
            card.grid(row=i//4, column=i%4, sticky="nsew", padx=4, pady=4)
            ttk.Label(card, text=name, style="Muted.TLabel").pack(anchor="w")
            lbl = ttk.Label(card, text="--", style="Value.TLabel")
            lbl.pack(anchor="w", pady=(3, 0))
            self.value_labels[f"sensor_{key}"] = lbl
        for c in range(4):
            top.columnconfigure(c, weight=1)

        cal = self._panel(tab, "NANO CALIBRATION COMMANDS", padding=12)
        cal.pack(fill="x", pady=(12, 0))
        ttk.Label(cal, text=(
            "MAG + GYRO ('m'): 45-second 3D magnetometer sweep followed by stationary gyro calibration.\n"
            "GYRO ONLY ('c'): repeats stationary gyro / level calibration.\n"
            "Keep all thrusters stopped. During 'm', rotate the complete IMU assembly through all axes; "
            "during gyro calibration, keep it completely still."
        ), wraplength=1150, foreground=MUTED).pack(anchor="w")
        actions = ttk.Frame(cal)
        actions.pack(anchor="w", pady=(10, 0))
        ttk.Button(actions, text="MAGNETOMETER + GYRO CALIBRATION (m)",
                   style="Accent.TButton", command=self._calibrate_mag).pack(side="left", padx=(0, 8))
        ttk.Button(actions, text="GYRO CALIBRATION ONLY (c)",
                   command=self._calibrate_gyro).pack(side="left", padx=5)
        ttk.Button(actions, text="REQUEST STATUS", command=lambda: self.link.send_line("STATUS")).pack(side="left", padx=5)
        self.cal_status_var = tk.StringVar(value="No calibration command sent from this GUI.")
        ttk.Label(cal, textvariable=self.cal_status_var, foreground=CYAN).pack(anchor="w", pady=(8, 0))

        info = self._panel(tab, "WHAT THIS CONTROLLER CURRENTLY REPORTS", padding=10)
        info.pack(fill="x", pady=(10, 0))
        ttk.Label(info, text=(
            "Available from Nano: roll, pitch, fused yaw, raw/filtered compass heading, magnetic XYZ, "
            "MPU/MAG error counters, compass validity/trust, yaw rate and ESC failsafe flag.\n"
            "Not currently provided by Nano: measured T1..T8 PWM feedback, depth, DVL position/velocity, "
            "leak sensor, battery voltage/current or water temperature. Those require additional firmware "
            "telemetry and/or connected sensors."
        ), wraplength=1180, foreground=MUTED).pack(anchor="w")

    # ----------------------------- Console ---------------------------------
    def _tab_console(self):
        tab = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(tab, text="Console + Events")
        top = ttk.Frame(tab)
        top.pack(fill="x")
        ttk.Button(top, text="Clear log", command=self._clear_log).pack(side="right")
        ttk.Button(top, text="PING", command=lambda: self._command("PING")).pack(side="right", padx=4)
        ttk.Button(top, text="STATUS", command=lambda: self._command("STATUS")).pack(side="right", padx=4)
        frame = ttk.Frame(tab)
        frame.pack(fill="both", expand=True, pady=(6, 0))
        self.console = tk.Text(frame, bg="#081018", fg="#c9d7e4", insertbackground=TEXT,
                               font=("DejaVu Sans Mono", 9), wrap="none",
                               relief="flat", height=25)
        vs = ttk.Scrollbar(frame, orient="vertical", command=self.console.yview)
        hs = ttk.Scrollbar(frame, orient="horizontal", command=self.console.xview)
        self.console.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
        self.console.grid(row=0, column=0, sticky="nsew")
        vs.grid(row=0, column=1, sticky="ns")
        hs.grid(row=1, column=0, sticky="ew")
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        self.console.tag_configure("good", foreground=GREEN)
        self.console.tag_configure("warn", foreground=AMBER)
        self.console.tag_configure("bad", foreground=RED)
        self.console.tag_configure("telemetry", foreground="#9fb4c8")

    # ----------------------------- Connection / commands ------------------
    def _refresh_ports(self):
        ports = choose_ports()
        self.port_combo.configure(values=ports)
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        if not ports and not self.port_var.get():
            self.port_var.set("/dev/ttyUSB0")

    def _connect(self):
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Select serial port", "Select the Nano USB serial port first.")
            return
        if not HAVE_SERIAL:
            messagebox.showerror("Missing dependency", "Install pySerial:\nsudo apt install python3-serial")
            return
        try:
            self.link.connect(port)
        except Exception as exc:
            messagebox.showerror("Connection failed", str(exc))
            self._log(f"ERROR: {exc}", "bad")
            return
        self.header = None
        self.ready = False
        self.telemetry.clear()
        self.status_reply.clear()
        self.last_telemetry_t = 0.0
        self._reset_drift()
        self.link_status_var.set("CONNECTED / CALIBRATING")
        self.link_status_label.configure(fg=AMBER)
        self.connect_btn.configure(state="disabled")
        self.disconnect_btn.configure(state="normal")
        self._log(f"Opened {port} at {BAUD_RATE} baud. Opening Nano serial may reset the board; waiting for calibration header.", "warn")

    def _disconnect(self):
        self._stop_all(send_stop=True, confirm=False)
        self.link.disconnect(send_stop=False)
        self.ready = False
        self.header = None
        self.link_status_var.set("DISCONNECTED")
        self.link_status_label.configure(fg=RED)
        self.connect_btn.configure(state="normal")
        self.disconnect_btn.configure(state="disabled")
        self._log("Serial link disconnected.", "warn")

    def _command(self, text: str):
        if not self.link.connected:
            self._log(f"Not connected; command not sent: {text}", "warn")
            return
        if self.link.send_line(text):
            self._log(f">> {text}", "good")

    def _enable_control(self):
        if not self.link.connected or not self.ready:
            messagebox.showwarning("Nano not ready", "Connect and wait for the Nano telemetry header before enabling outputs.")
            return
        if not messagebox.askyesno(
            "Enable thruster command stream",
            "This starts sending DOF commands to the Nano at 10 Hz.\n\n"
            "Make sure the AUV is restrained, propellers are clear, ESC neutral is verified, "
            "and the test area is safe. Enable control?"):
            return
        self.control_enabled = True
        self.enable_control_btn.configure(text="CONTROL ENABLED")
        self.control_state_var.set("CONTROL ENABLED — DOF keepalive active")
        self._log("Operator enabled DOF command stream. Zero yaw requests Nano heading hold if compass is valid/trusted.", "warn")

    def _stop_all(self, send_stop=True, confirm=False):
        if confirm and not messagebox.askyesno("Emergency stop", "Send STOP to neutralize all eight ESC outputs?"):
            return
        self.control_enabled = False
        self.held.clear()
        self.values = [0.0] * 6
        for var in self.axis_vars:
            var.set(0.0)
        self._sync_axis_labels()
        if send_stop and self.link.connected:
            self.link.send_line("STOP")
            self._log("!! STOP sent — Nano commanded all eight ESC outputs to neutral.", "bad")
        self.enable_control_btn.configure(text="ENABLE CONTROL")
        self.control_state_var.set("OUTPUT CONTROL DISABLED / STOPPED")
        self._update_thruster_preview()

    def _zero_all(self):
        self.held.clear()
        self.values = [0.0] * 6
        for var in self.axis_vars:
            var.set(0.0)
        self._sync_axis_labels()
        if not self.control_enabled:
            self._log("All DOF values zeroed. Enable control to start the Nano heading-hold loop.", "warn")
        else:
            self._log("All DOF values set to zero; Nano heading hold will capture/hold current yaw if compass usable.", "good")
        self._update_thruster_preview()

    def _heading_hold(self):
        self.held = {k: v for k, v in self.held.items() if v[0] != 5}
        self.values[5] = 0.0
        self.axis_vars[5].set(0.0)
        self._sync_axis_labels()
        self._log("Yaw input set to zero. Nano firmware interprets zero yaw as heading hold when compass is valid/trusted.", "good")
        if not self.control_enabled:
            self._log("Enable control to send the DOF keepalive and activate on-board yaw hold.", "warn")
        self._update_thruster_preview()

    def _calibration_command(self, command: str):
        if not self.link.connected:
            messagebox.showwarning("Not connected", "Connect to the Nano first.")
            return
        self._stop_all(send_stop=True, confirm=False)
        if command == "m":
            title = "Magnetometer + gyro recalibration"
            body = ("The Nano will neutralize the ESCs, run a 45-second 3D magnetometer sweep, "
                    "then stationary gyro calibration. Rotate the complete IMU assembly during "
                    "the magnetic sweep; keep it still during gyro calibration.")
        else:
            title = "Gyro recalibration"
            body = "The Nano will neutralize ESCs and run stationary gyro/level calibration. Keep the IMU completely still."
        if not messagebox.askyesno(title, body + "\n\nContinue?"):
            return
        self.ready = False
        # The Nano prints the same header after calibration. Clear the prior
        # header so that the repeated header marks readiness again.
        self.header = None
        self.cal_status_var.set(f"Command '{command}' sent. Waiting for calibration and new telemetry header…")
        self.link.send_line(command)
        self._log(f">> {command}  (calibration requested; output control disabled)", "warn")
        self.link_status_var.set("CALIBRATING")
        self.link_status_label.configure(fg=AMBER)

    def _calibrate_mag(self):
        self._calibration_command("m")

    def _calibrate_gyro(self):
        self._calibration_command("c")

    # ----------------------------- Control values -------------------------
    def _on_slider(self, axis: int, value: str):
        try:
            self.values[axis] = clamp(float(value), -1.0, 1.0)
        except (TypeError, ValueError):
            return
        self._sync_axis_labels()
        self._update_thruster_preview()

    def _sync_axis_labels(self):
        for i, (var, lab) in enumerate(zip(self.axis_vars, self.axis_value_labels)):
            value = self.values[i]
            lab.configure(text=f"{value:+.2f}  ({value*100:+.0f}%)")
            # Avoid slider callbacks recursively changing the value being set.
            if abs(var.get() - value) > 0.004:
                var.set(value)

    def _hold_control(self, key: str, axis: int, sign: int):
        self.held[key] = (axis, sign)
        self._recompute_held_axis(axis)

    def _release_control(self, key: str):
        item = self.held.pop(key, None)
        if item:
            self._recompute_held_axis(item[0])

    def _recompute_held_axis(self, axis: int):
        signs = [sign for a, sign in self.held.values() if a == axis]
        power = float(self.master_power.get())
        if signs:
            total = sum(signs)
            self.values[axis] = clamp(total * power, -1.0, 1.0)
        else:
            self.values[axis] = 0.0
        self._sync_axis_labels()
        self._update_thruster_preview()

    def _on_key_press(self, event):
        if not self.keyboard_enabled.get() or self._typing_focused():
            return
        key = (event.keysym or "").lower()
        if key in ("space", "escape"):
            self._stop_all()
            return "break"
        if key in KEYMAP:
            axis, sign = KEYMAP[key]
            self._hold_control("kbd_"+key, axis, sign)
            return "break"

    def _on_key_release(self, event):
        key = (event.keysym or "").lower()
        if key in KEYMAP:
            self._release_control("kbd_"+key)

    def _typing_focused(self) -> bool:
        widget = self.focus_get()
        return isinstance(widget, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text))

    def _control_tick(self):
        if self._closing:
            return
        if self.control_enabled and self.ready and self.link.connected:
            # Do not keep commanding the thrusters if fresh IMU telemetry stops.
            # STOP is sent immediately; the Nano's own 500 ms timeout is backup.
            if not self.last_telemetry_t or (time.monotonic() - self.last_telemetry_t) > TELEMETRY_STALE_S:
                self._log("IMU TELEMETRY STALE — sending STOP and disabling DOF stream.", "bad")
                self._stop_all(send_stop=True)
            elif not self.link.send_dof(self.values):
                self._log("DOF write failed; disabling command stream. Nano 500 ms timeout should neutralize ESCs.", "bad")
                self._stop_all(send_stop=False)
                self.link_status_var.set("SERIAL WRITE ERROR")
                self.link_status_label.configure(fg=RED)
        self.after(SEND_PERIOD_MS, self._control_tick)

    # ----------------------------- Telemetry / drift ----------------------
    def _reset_drift(self):
        self.drift_samples.clear()
        self.yaw_unwrapped = None
        self._last_yaw_wrapped = None
        self.last_drift_dpm = None
        self._last_roll_sample = None
        self.roll_rate_f = 0.0
        self.last_roll_rate = None

    def _fit_slope(self, points: list[tuple[float, float]]) -> Optional[float]:
        if len(points) < 10:
            return None
        t0 = points[0][0]
        xs = [t-t0 for t, _ in points]
        ys = [v for _, v in points]
        span = xs[-1]
        if span < 8.0:
            return None
        mx = sum(xs)/len(xs)
        my = sum(ys)/len(ys)
        denom = sum((x-mx)**2 for x in xs)
        if denom <= 1e-9:
            return None
        return sum((x-mx)*(y-my) for x, y in zip(xs, ys))/denom

    def _on_telemetry(self, row: dict[str, float]):
        now = time.monotonic()
        self.telemetry = row
        self.last_telemetry_t = now
        yaw = row.get("FUSED_YAW")
        if yaw is not None:
            if self._last_yaw_wrapped is None:
                self.yaw_unwrapped = yaw
            else:
                self.yaw_unwrapped += wrap180(yaw - self._last_yaw_wrapped)
            self._last_yaw_wrapped = yaw
        roll = row.get("ROLL")
        if roll is not None:
            if self._last_roll_sample is not None:
                old_t, old_roll = self._last_roll_sample
                dt = now - old_t
                if 0.02 <= dt <= 1.0:
                    rate = wrap180(roll-old_roll)/dt
                    self.roll_rate_f += 0.25*(rate-self.roll_rate_f)
                    self.last_roll_rate = self.roll_rate_f
            self._last_roll_sample = (now, roll)

        mag_ok = int(row.get("MAG_VALID", 0)) == 1 and int(row.get("MAG_TRUSTED", 0)) == 1
        stopped = (int(row.get("ESC_FAILSAFE", 1)) == 1 and
                   not self.control_enabled and all(abs(v) < 0.005 for v in self.values))
        if yaw is not None and mag_ok and stopped and self.yaw_unwrapped is not None:
            self.drift_samples.append((now, self.yaw_unwrapped))
            while self.drift_samples and now-self.drift_samples[0][0] > DRIFT_WINDOW_S:
                self.drift_samples.popleft()
            slope = self._fit_slope(list(self.drift_samples))
            if slope is not None:
                self.last_drift_dpm = slope * 60.0
        else:
            # Never join stationary-drift samples across a movement interval or
            # a bad compass interval; retain only the last completed estimate.
            self.drift_samples.clear()
        self.yaw_plot.add(now, self.yaw_unwrapped)
        self.roll_plot.add(now, roll)

    # ----------------------------- Event handling / UI ticks --------------
    def _drain_serial_events(self):
        if self._closing:
            return
        try:
            while True:
                kind, payload = self.link.events.get_nowait()
                if kind == "line":
                    line = str(payload)
                    self._log(line, "telemetry" if "|" in line else None)
                    new_header, row = parse_telemetry(line, self.header)
                    if new_header is not None and new_header != self.header:
                        self.header = new_header
                        self.ready = True
                        self.link_status_var.set("NANO READY / TELEMETRY LIVE")
                        self.link_status_label.configure(fg=GREEN)
                        self._log("Telemetry header received. Nano is ready for DOF commands.", "good")
                    if row is not None:
                        if not self.ready:
                            self.ready = True
                        self._on_telemetry(row)
                    if line.startswith("STATUS,"):
                        self.status_reply = self._parse_status(line)
                    if line.startswith(("MAG CALIBRATION", "GYRO CALIBRATION", "CALIBRATION", "WARNING", "ERROR")):
                        self.cal_status_var.set(line[:180])
                        if line.startswith("ERROR"):
                            self._log(line, "bad")
                    if line.startswith("ESC FAILSAFE"):
                        self._log(line, "warn")
                elif kind == "info":
                    self._log(str(payload), "good")
                elif kind == "error":
                    self._log(str(payload), "bad")
                    self.ready = False
                    self._stop_all(send_stop=False)
                    self.link_status_var.set("SERIAL ERROR / CHECK USB")
                    self.link_status_label.configure(fg=RED)
                elif kind == "reader_done":
                    if self.link.connected and not self._closing:
                        self.ready = False
                        self._stop_all(send_stop=False)
                        self.link_status_var.set("READER STOPPED")
                        self.link_status_label.configure(fg=RED)
        except queue.Empty:
            pass
        self.after(40, self._drain_serial_events)

    @staticmethod
    def _parse_status(line: str) -> dict[str, str]:
        result = {}
        for part in line.split(",")[1:]:
            if "=" in part:
                k, v = part.split("=", 1)
                result[k.strip().upper()] = v.strip()
        return result

    def _status_tick(self):
        if self._closing:
            return
        if self.link.connected:
            self.link.send_line("STATUS")
        self.after(STATUS_PERIOD_MS, self._status_tick)

    def _ui_tick(self):
        if self._closing:
            return
        connected = self.link.connected
        stale = not self.last_telemetry_t or (time.monotonic()-self.last_telemetry_t > TELEMETRY_STALE_S)
        self.status_labels["link"].configure(text="ACTIVE" if connected else "OFFLINE",
                                             foreground=GREEN if connected else RED)
        self.status_labels["imu"].configure(text=("WAITING" if not self.ready else
                                                  "STALE" if stale else "LIVE"),
                                            foreground=AMBER if (not self.ready or stale) else GREEN)
        row = self.telemetry
        mv = int(row.get("MAG_VALID", self.status_reply.get("MAG_VALID", 0) or 0)) if row else int(self.status_reply.get("MAG_VALID", 0) or 0)
        mt = int(row.get("MAG_TRUSTED", self.status_reply.get("MAG_TRUSTED", 0) or 0)) if row else int(self.status_reply.get("MAG_TRUSTED", 0) or 0)
        mag_text = "VALID + TRUSTED" if mv and mt else "NOT READY / UNTRUSTED"
        self.status_labels["mag"].configure(text=mag_text,
                                            foreground=GREEN if mv and mt else AMBER)
        fs = int(row.get("ESC_FAILSAFE", self.status_reply.get("ESC_FAILSAFE", 1) or 1)) if row else int(self.status_reply.get("ESC_FAILSAFE", 1) or 1)
        self.status_labels["failsafe"].configure(text="NEUTRAL / FAILSAFE" if fs else "DOF COMMAND ACTIVE",
                                                  foreground=GREEN if fs else AMBER)
        self.hud.update_values(row.get("ROLL") if row else None,
                               row.get("PITCH") if row else None,
                               row.get("FUSED_YAW") if row else None,
                               fresh=(not stale and bool(row)))
        self._update_value("yaw", row.get("FUSED_YAW"), "°")
        self._update_value("raw_heading", row.get("RAW_HEADING"), "°")
        self._update_value("filtered_heading", row.get("FILTERED_HEADING"), "°")
        self._update_value("roll", row.get("ROLL"), "°")
        self._update_value("pitch", row.get("PITCH"), "°")
        self._update_value("yaw_rate", row.get("YAW_RATE"), "°/s")
        self._update_value("roll_rate", self.last_roll_rate, "°/s")
        self._update_value("drift", self.last_drift_dpm, "°/min", signed=True)
        self._update_sensor_values(row)
        if self.control_enabled:
            mode = "HEADING HOLD" if abs(self.values[5]) < 0.04 else "MANUAL YAW"
            self.control_state_var.set(f"CONTROL ENABLED — {mode} — commands refreshed at 10 Hz")
        elif connected:
            self.control_state_var.set("OUTPUT CONTROL DISABLED / ESC STOP REQUESTED")
        else:
            self.control_state_var.set("OUTPUT CONTROL DISABLED")
        self.compass_state_var.set(f"Compass valid={mv} | trusted={mt} | yaw drift fit samples={len(self.drift_samples)}")
        self.sensor_error_var.set(
            f"MPU errors: {row.get('MPU_ERR', '--') if row else '--'}     "
            f"MAG errors: {row.get('MAG_ERR', '--') if row else '--'}")
        if not connected:
            self.footer_var.set("DISCONNECTED  |  Nano's 500 ms command timeout should neutralize ESCs if the USB link is lost")
        elif not self.ready:
            self.footer_var.set("CONNECTED  |  Waiting for calibration telemetry header; ESC outputs are expected to remain neutral")
        elif stale:
            self.footer_var.set("LINK ACTIVE  |  IMU TELEMETRY STALE — stop outputs and check Nano / I2C / USB")
        else:
            self.footer_var.set(f"LIVE  |  {self.link.port} @ {BAUD_RATE}  |  6-DOF command protocol  |  E-STOP: SPACE / ESC / button")
        self.after(250, self._ui_tick)

    def _update_value(self, key, value, unit="", signed=False):
        lab = self.value_labels.get(key)
        if not lab:
            return
        if value is None:
            lab.configure(text="--")
        elif isinstance(value, (int, float)):
            lab.configure(text=f"{value:+.2f} {unit}" if signed else f"{value:.2f} {unit}")

    def _update_sensor_values(self, row):
        mapping = {
            "RAW_HEADING": ("RAW_HEADING", "°"),
            "FILTERED_HEADING": ("FILTERED_HEADING", "°"),
            "MAG_X": ("MAG_X", ""), "MAG_Y": ("MAG_Y", ""), "MAG_Z": ("MAG_Z", ""),
            "MPU_ERR": ("MPU_ERR", ""), "MAG_ERR": ("MAG_ERR", ""),
            "MAG_VALID": ("MAG_VALID", ""), "MAG_TRUSTED": ("MAG_TRUSTED", ""),
            "YAW_RATE": ("YAW_RATE", "°/s"), "ESC_FAILSAFE": ("ESC_FAILSAFE", ""),
        }
        for key, (source, unit) in mapping.items():
            lab = self.value_labels.get("sensor_"+key)
            if not lab:
                continue
            val = row.get(source) if row else None
            lab.configure(text="--" if val is None else f"{val:.2f} {unit}".rstrip())

    # ----------------------------- Matrix preview -------------------------
    def _update_thruster_preview(self):
        # Preview includes only operator-entered DOF values. Nano's internal yaw
        # heading-hold effort and final normalization are not transmitted back.
        raw = [sum(sign*value for sign, value in zip(row, self.values)) for row in MIXER]
        peak = max(1.0, max((abs(v) for v in raw), default=1.0))
        for i, (canvas, label, value) in enumerate(zip(self.thruster_bar_canvas,
                                                        self.thruster_text_labels, raw)):
            norm = clamp(value/peak, -1.0, 1.0)
            canvas.delete("all")
            w = max(100, canvas.winfo_width())
            h = max(16, canvas.winfo_height())
            mid = w/2
            canvas.create_line(mid, 1, mid, h-1, fill="#708394", width=1)
            length = abs(norm)*(w/2-5)
            if norm >= 0:
                canvas.create_rectangle(mid, 4, mid+length, h-4, fill=GREEN, outline="")
            else:
                canvas.create_rectangle(mid-length, 4, mid, h-4, fill=AMBER, outline="")
            label.configure(text=f"{norm:+.3f}")

    # ----------------------------- log / shutdown -------------------------
    def _log(self, text: str, tag: Optional[str] = None):
        stamp = time.strftime("%H:%M:%S")
        entry = f"[{stamp}] {text}"
        self.log_lines.append(entry)
        if hasattr(self, "console"):
            self.console.insert("end", entry+"\n", tag or "telemetry")
            self.console.see("end")

    def _clear_log(self):
        self.log_lines.clear()
        self.console.delete("1.0", "end")

    def _on_unmap(self, _event=None):
        # If the operator minimizes the window, clear momentary keyboard inputs
        # and request STOP so a lost key-release cannot leave a command latched.
        if self.control_enabled and self.state() == "iconic":
            self._stop_all(send_stop=True)

    def _on_close(self):
        if self.control_enabled and not messagebox.askyesno(
                "Close controller", "Thruster control is enabled. Send STOP and close the GUI?"):
            return
        self._closing = True
        try:
            self.link.disconnect(send_stop=True)
        finally:
            self.destroy()


def main() -> int:
    if not HAVE_SERIAL:
        print("WARNING: pySerial not installed. GUI will open, but serial connection is disabled.")
        print("Install with: sudo apt install python3-serial")
    app = CustomFCApp()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
