#!/usr/bin/env python3
"""
SAUVC ArduSub Control GUI
=========================
Launches MAVProxy and drives it from buttons, sliders and the keyboard.
Every GUI action is sent to MAVProxy as a normal MAVProxy command, so
everything shows up in the terminal exactly as if you typed it.

Two launch modes:
  * Embedded          - MAVProxy runs inside the GUI's terminal pane (pty)
  * External terminal - MAVProxy runs in a real terminal window (via tmux);
                        the GUI types commands into it with `tmux send-keys`

Navigation: MAVProxy forwards telemetry to udp 127.0.0.1:14660, which the GUI
reads (pymavlink) to draw an ArduPilot-style HUD (artificial horizon, heading
tape, depth tape).  The motion pad / arrow keys drive the vehicle:

    UP / DOWN     -> heave      (rc 3)   ascend / descend
    LEFT / RIGHT  -> yaw        (rc 4)   or lateral strafe (rc 6), selectable
    FWD / BACK    -> forward    (rc 5)

Depth: SCALED_PRESSURE2 (Bar30 / external sensor) is read and converted to
metres.  Set a target depth and press HOLD DEPTH - a PID in the GUI drives
`rc 3 <pwm>` so the vehicle parks itself at that depth.

Install (Ubuntu):
    pip install MAVProxy
    sudo apt install python3-tk tmux



Run:
    python3 sub_gui.py
"""

import os
import re
import json
import sys
import glob
import math
import time
import queue
import shlex
import shutil
import signal
import threading
import subprocess
import tkinter as tk
from collections import deque
from tkinter import ttk, messagebox, filedialog

IS_POSIX = os.name == "posix"
if IS_POSIX:
    import pty
    import fcntl
    import struct
    import termios

try:
    from pymavlink import mavutil          # installed together with MAVProxy
    HAVE_PYMAVLINK = True
except ImportError:
    HAVE_PYMAVLINK = False

try:
    import cv2                             # pip install opencv-python
    import numpy as np
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False

try:
    import pyrealsense2 as rs              # pip install pyrealsense2
    HAVE_RS = True
except ImportError:
    HAVE_RS = False

try:
    from PIL import Image, ImageDraw, ImageFont, ImageTk   # pip install pillow
    HAVE_PIL = True
except ImportError:
    HAVE_PIL = False

# Task tabs (real AUV only): Qualification and Nav Task, the packages qualification_real/ and
# navigation_real/ next to this file, on real_common/ and ../vision/*.py; YOLO (torch + ultralytics)
# is optional. Each is imported on its own: the rest of the GUI works without either.
TASK_PACKAGES = {}                         # tab title -> (module or None, error text)
for _title, _name in (("Qualification", "qualification_real"), ("Nav Task", "navigation_real")):
    try:
        TASK_PACKAGES[_title] = (__import__(_name), "")
    except Exception as e:
        TASK_PACKAGES[_title] = (None, f"{type(e).__name__}: {e}")

# MAVProxy forwards all telemetry here (--out) so the GUI can read sensors
TELEM_PORT = 14660

# MAVProxy's own MAVLink system id.  Every rc override this GUI sends comes
# from it, and ArduSub drops overrides from any id MAV_GCS_SYSID does not
# accept (2026-10-07: it was set to 1 for MAVROS and nothing moved).
GUI_SYSID = 255

# Which way ch3 above 1500 moves THIS robot, by the frame name the Pixhawk
# announces ("Frame: ..." when MAVProxy connects).  CUSTOM / CUSTOM_STABFIX have
# the Throttle column reversed (pool logs 2026-10-06/08: ch3 > 1500 drove it DEEPER);
# CUSTOM_DEPTHFIX (firmware/ardusub_depthfix.apj, 2026-10-09) fixes that.
# HEAVE_REVERSED is used until the frame is known.  If it is ever wrong the depth
# hold stops itself ("RUNAWAY") within ~0.3 m.
HEAVE_REVERSED_BY_FRAME = {"CUSTOM": True, "CUSTOM_STABFIX": True, "CUSTOM_DEPTHFIX": False}
HEAVE_REVERSED = True

# Depth hold PID defaults (Kp, Ki, Kd, max offset, hover PWM, tolerance) - tuned
# 2026-10-09 in a simulation of the robot built from the 10-08 log: settles in
# < 20 s with < 5 cm swing across 54 plausible thrust / drag / delay variants
# (the old 220 / 40 / 90 kept swinging up to 27 cm in a third of them).
DH_DEFAULTS = (600.0, 60.0, 900.0, 250, 1500, 0.05)
DH_I_ZONE = 0.15            # m: the I term learns this close to the target ...
DH_STALL_V = 0.03           # m/s: ... or when the robot has stopped short of it (armed)
DH_I_MAX = 150.0            # PWM: largest push the I term may build up

# Depth sensor "not connected" check.  Unplugged, ArduSub keeps sending the last
# SCALED_PRESSURE2 value frozen (1002.50 mbar for 99 s on 2026-10-07) and clears the
# pressure-sensor health bit.  A live Bar30 never repeated a reading for more than
# 0.3 s (4 samples, 2026-10-06 log), so "unchanged this long" means not connected.
FROZEN_S = 2.0
FROZEN_SAMPLES = 15

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]|\x1b\][^\x07]*\x07|\x1b[=>()][0-9A-Za-z]?")

SUB_MODES = ["MANUAL", "STABILIZE", "ALT_HOLD", "POSHOLD",
             "ACRO", "SURFACE", "GUIDED", "AUTO", "CIRCLE"]

# ArduSub pilot input channels: label, rc channel
AXES = [
    ("Forward / Back", 5),
    ("Lateral (Right +)", 6),
    ("Heave (Up +)", 3),
    ("Yaw (Right +)", 4),
    ("Roll", 2),
    ("Pitch", 1),
]

CH_PITCH, CH_ROLL, CH_HEAVE, CH_YAW, CH_FWD, CH_LAT = 1, 2, 3, 4, 5, 6

# channels whose direction is reversed on this vehicle: the PWM actually sent is
# mirrored around 1500, so the GUI / keyboard / pad keep "forward = +" etc.
# Original custom frame table (restored 2026-10-04, roll/pitch/yaw fixed in
# firmware): its forward column is the opposite way round, so forward / back is
# reversed here, as in the 2026-09-28 pool test. With the pseudo-inverse table
# of 2026-10-01 this was set(). The old board needed {CH_FWD, CH_LAT, CH_PITCH}.
# 2026-10-09: forward is now reversed ON THE PIXHAWK (RC5_REVERSED = 1), so
# rc 5 1800 = forward for this GUI, typed rc commands and MAVROS alike, and the
# GUI must not reverse it again.  W / FORWARD / sequence "Forward 1800" send
# rc 5 1800.  To undo: RC5_REVERSED 0 on the FC AND RC_REVERSED = {CH_FWD} here.
RC_REVERSED = set()

# keyboard -> (rc channel, direction)
KEYMAP = {
    "w": (CH_FWD, +1), "s": (CH_FWD, -1),
    "d": (CH_LAT, +1), "a": (CH_LAT, -1),
    "r": (CH_HEAVE, +1), "f": (CH_HEAVE, -1),
    "e": (CH_YAW, +1), "q": (CH_YAW, -1),
}

# arrow key -> motion-pad action
ARROWKEYS = {"up": "up", "down": "down", "left": "left", "right": "right"}

NUM_MOTORS = 8

# flight modes in which the GUI yaw lock holds the heading the vehicle faces
YAW_LOCK_MODES = ("STABILIZE", "ALT_HOLD")

# pre-4.7 names of the position-controller gains (ArduSub 4.7 renamed them to
# PSC_D_* / PSC_NE_*); only used to explain old saved PID files
PSC_OLD_NAMES = {"PSC_POSZ_P", "PSC_VELZ_P", "PSC_VELZ_I", "PSC_VELZ_D",
                 "PSC_ACCZ_P", "PSC_ACCZ_I", "PSC_ACCZ_D", "PSC_ACCZ_IMAX",
                 "PSC_POSXY_P", "PSC_VELXY_P", "PSC_VELXY_I", "PSC_VELXY_D"}

# ArduSub control gains offered on the PID tuning tab:
#   (group title, hint, [(parameter, label), ...])
PID_GROUPS = [
    ("Roll  -  ATC_*_RLL  (STABILIZE, ALT_HOLD)",
     "Keeps the vehicle from leaning left / right. Angle P = how hard it goes "
     "back to level; Rate P / I / D = how the thrusters follow that. Too much "
     "Rate P or D -> fast side-to-side shake; too little -> slow, lazy levelling. "
     "Rate I removes a constant lean.",
     [("ATC_ANG_RLL_P", "Angle P"), ("ATC_RAT_RLL_P", "Rate P"),
      ("ATC_RAT_RLL_I", "Rate I"), ("ATC_RAT_RLL_D", "Rate D"),
      ("ATC_RAT_RLL_IMAX", "Rate I limit"), ("ATC_RAT_RLL_FF", "Rate feed-fwd"),
      ("ATC_RAT_RLL_FLTD", "D filter Hz"), ("ATC_RAT_RLL_FLTT", "Target filter Hz")]),

    ("Pitch  -  ATC_*_PIT  (STABILIZE, ALT_HOLD)",
     "Keeps the nose from dipping up / down. Same meaning as roll: Angle P = "
     "how hard it goes back to level, Rate P / I / D = how the thrusters follow. "
     "Rate I removes a constant nose-up / nose-down.",
     [("ATC_ANG_PIT_P", "Angle P"), ("ATC_RAT_PIT_P", "Rate P"),
      ("ATC_RAT_PIT_I", "Rate I"), ("ATC_RAT_PIT_D", "Rate D"),
      ("ATC_RAT_PIT_IMAX", "Rate I limit"), ("ATC_RAT_PIT_FF", "Rate feed-fwd"),
      ("ATC_RAT_PIT_FLTD", "D filter Hz"), ("ATC_RAT_PIT_FLTT", "Target filter Hz")]),

    ("Yaw / heading  -  ATC_*_YAW  (heading hold in STABILIZE, ALT_HOLD)",
     "Keeps the heading. Angle P = how hard it turns back to the held heading; "
     "Rate P / I / D = how the thrusters follow the turn. Swinging past the "
     "heading -> lower Rate P; slowly turning off heading -> raise Rate I. "
     "Too much Rate D makes the stern shake.",
     [("ATC_ANG_YAW_P", "Angle P"), ("ATC_RAT_YAW_P", "Rate P"),
      ("ATC_RAT_YAW_I", "Rate I"), ("ATC_RAT_YAW_D", "Rate D"),
      ("ATC_RAT_YAW_IMAX", "Rate I limit"), ("ATC_RAT_YAW_FF", "Rate feed-fwd"),
      ("ATC_RAT_YAW_FLTD", "D filter Hz"), ("ATC_RAT_YAW_FLTT", "Target filter Hz")]),

    ("Depth hold  -  PSC_D_*  (ALT_HOLD, SURFACE)",
     "The autopilot's own depth controller. Position P feeds velocity PID, "
     "which feeds acceleration PID. Raise PSC_D_ACC_P first if the vehicle "
     "sags; lower it if it buzzes or oscillates vertically.",
     [("PSC_D_POS_P", "Position P"), ("PSC_D_VEL_P", "Velocity P"),
      ("PSC_D_VEL_I", "Velocity I"), ("PSC_D_VEL_D", "Velocity D"),
      ("PSC_D_ACC_P", "Accel P"), ("PSC_D_ACC_I", "Accel I"),
      ("PSC_D_ACC_D", "Accel D"), ("PSC_D_ACC_IMAX", "Accel I limit")]),

    ("Position hold  -  PSC_NE_*  (POSHOLD, needs a position source)",
     "Only does anything when the vehicle has a horizontal position estimate "
     "(DVL, USBL or GPS at the surface).",
     [("PSC_NE_POS_P", "Position P"), ("PSC_NE_VEL_P", "Velocity P"),
      ("PSC_NE_VEL_I", "Velocity I"), ("PSC_NE_VEL_D", "Velocity D")]),
]

# depth conversion presets: label, pressure units per metre of depth
DEPTH_SCALES = [
    ("Fresh water (98.1 mbar/m)", 98.07),
    ("Sea water (100.6 mbar/m)", 100.6),
    ("Raw units (bar.py: 2.45/m)", 2.4517),
]

# camera presets: a RealSense is addressed by name/serial (not by port), then
# plain UVC webcams, then the usual ROV network-video endpoints
CAMERA_SOURCES = ["realsense", "0", "/dev/video0", "/dev/video1",
                  "udp://@:5600", "udp://@:5601", "rtsp://192.168.2.2:8554/video"]

# terminal noise filter: echoed `rc N PWM` commands and rate-request ACKs
NOISE_RE = re.compile(r"(?m)^(?:[A-Za-z0-9_]+> )?(?:rc \d+ \d+|Got COMMAND_ACK: "
                      r"SET_MESSAGE_INTERVAL: \w+)[ \t]*\n")
PROMPT_RE = re.compile(r"[A-Za-z0-9_]+> ")
RC_CMD_RE = re.compile(r"rc (\d+) \d+$")
DUP_PROMPT_RE = re.compile(r"([A-Za-z0-9_]+> )(?:\1)+")


def mavproxy_base_cmd():
    exe = shutil.which("mavproxy.py") or shutil.which("mavproxy")
    return [exe] if exe else [sys.executable, "-m", "MAVProxy.mavproxy"]


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# --------------------------------------------------------------------------
# Backends
# --------------------------------------------------------------------------
class EmbeddedBackend:
    """MAVProxy inside a pseudo-terminal; output streamed into the GUI."""
    echoes = IS_POSIX  # a pty echoes typed input back to us

    def __init__(self, on_output):
        self.on_output = on_output
        self.proc = None
        self.fd = None

    def start(self, cmd):
        env = dict(os.environ, TERM="dumb")
        if IS_POSIX:
            master, slave = pty.openpty()
            try:
                fcntl.ioctl(master, termios.TIOCSWINSZ,
                            struct.pack("HHHH", 50, 200, 0, 0))
            except OSError:
                pass
            self.proc = subprocess.Popen(
                cmd, stdin=slave, stdout=slave, stderr=slave,
                close_fds=True, start_new_session=True, env=env)
            os.close(slave)
            self.fd = master
            threading.Thread(target=self._read_pty, daemon=True).start()
        else:
            self.proc = subprocess.Popen(
                cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, bufsize=0, env=env)
            threading.Thread(target=self._read_pipe, daemon=True).start()

    def _read_pty(self):
        while True:
            try:
                data = os.read(self.fd, 4096)
            except OSError:
                break
            if not data:
                break
            self.on_output(data.decode(errors="replace"))
        self.on_output("\n[MAVProxy exited]\n")

    def _read_pipe(self):
        while True:
            data = self.proc.stdout.read(4096)
            if not data:
                break
            self.on_output(data.decode(errors="replace"))
        self.on_output("\n[MAVProxy exited]\n")

    def send(self, line):
        data = (line + "\n").encode()
        if IS_POSIX:
            while data:
                data = data[os.write(self.fd, data):]
        else:
            self.proc.stdin.write(data)
            self.proc.stdin.flush()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self):
        if not self.proc:
            return
        if self.proc.poll() is None:
            try:
                if IS_POSIX:
                    os.killpg(self.proc.pid, signal.SIGTERM)
                else:
                    self.proc.terminate()
                self.proc.wait(timeout=3)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


class TmuxBackend:
    """MAVProxy in a real terminal window, controlled through tmux."""
    SESSION = "sauvc_mav"
    LOG = "/tmp/sauvc_mavproxy.log"
    echoes = True

    def __init__(self, on_output):
        self.on_output = on_output
        self._stop_evt = threading.Event()
        self._alive = False           # cached `tmux has-session` result
        self._alive_t = 0.0

    def _tmux(self, *args, check=False):
        return subprocess.run(["tmux", *args], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, check=check)

    def start(self, cmd):
        if not IS_POSIX or not shutil.which("tmux"):
            raise RuntimeError("tmux not found. Install it: sudo apt install tmux")
        self._tmux("kill-session", "-t", self.SESSION)
        open(self.LOG, "w").close()
        self._tmux("new-session", "-d", "-s", self.SESSION, "-x", "200", "-y", "50",
                   shlex.join(cmd), check=True)
        self._tmux("pipe-pane", "-t", self.SESSION, "-o",
                   f"cat >> {shlex.quote(self.LOG)}", check=True)
        self._alive, self._alive_t = True, time.monotonic()
        self._open_terminal()
        self._stop_evt.clear()
        threading.Thread(target=self._tail, daemon=True).start()

    def _open_terminal(self):
        attach = ["tmux", "attach", "-t", self.SESSION]
        for term, flag in (("gnome-terminal", ["--"]), ("konsole", ["-e"]),
                           ("xfce4-terminal", ["-x"]), ("x-terminal-emulator", ["-e"]),
                           ("xterm", ["-e"])):
            if shutil.which(term):
                subprocess.Popen([term, *flag, *attach],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
        self.on_output(f"[No terminal emulator found. Attach manually: "
                       f"tmux attach -t {self.SESSION}]\n")

    def _tail(self):
        idle = 0
        with open(self.LOG, "rb") as f:
            while not self._stop_evt.is_set():
                data = f.read(4096)
                if data:
                    idle = 0
                    self.on_output(data.decode(errors="replace"))
                    continue
                idle += 1
                if idle % 10 == 0 and not self.running():
                    self.on_output("\n[MAVProxy / tmux session ended]\n")
                    break
                time.sleep(0.1)

    def send(self, line):
        # one tmux process per command (";" chains the two send-keys)
        self._tmux("send-keys", "-t", self.SESSION, "-l", line, ";",
                   "send-keys", "-t", self.SESSION, "Enter")

    def running(self):
        # running() is polled from the GUI loops many times a second; spawning
        # `tmux has-session` every time stalled the whole GUI, so cache it
        now = time.monotonic()
        if now - self._alive_t > 1.0:
            self._alive = self._tmux("has-session", "-t", self.SESSION).returncode == 0
            self._alive_t = now
        return self._alive

    def stop(self):
        self._stop_evt.set()
        self._alive = False
        self._tmux("kill-session", "-t", self.SESSION)


# --------------------------------------------------------------------------
# Telemetry (read-only) - attitude, heading, pressure, depth, mode, armed
# --------------------------------------------------------------------------
def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class TelemetryListener:
    """Listens on the UDP port MAVProxy forwards to (--out udpout:...).
    Asks the autopilot for faster ATTITUDE / SCALED_PRESSURE rates so the HUD
    and the depth controller are smooth, and tracks compass-cal progress."""

    # mavlink msg id -> (name, wanted Hz)
    WANT = {30: ("ATTITUDE", None),          # None -> use att_hz
            36: ("SERVO_OUTPUT_RAW", 10),    # read-only physical output feedback
            74: ("VFR_HUD", 5),
            137: ("SCALED_PRESSURE2", 10),
            29: ("SCALED_PRESSURE", 5)}

    def __init__(self, port, att_hz=20):
        self.port = port
        self.att_hz = att_hz
        self.error = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._conn = None
        self._target = None          # (sysid, compid) of the autopilot
        self._last_req = 0.0
        self._banner_req = 0.0       # last MAV_CMD_DO_SEND_BANNER (to learn the frame name)
        self._banner_n = 0
        self._gcs_req = 0.0          # last PARAM_REQUEST_READ for MAV_GCS_SYSID(_HI)
        self._gcs_req_n = 0          # unanswered requests in a row
        self._req_n = 0              # rate requests sent so far
        self._counts = {}
        self._params = {}            # param name -> (value, time seen)
        # Continuous heading history for a five-second least-squares rate estimate.
        # This is a heading-change estimate, not a direct measurement of gyro bias.
        self._yaw_samples = deque(maxlen=500)
        self._yaw_last_heading = None
        self._yaw_unwrapped = None
        self._param_req = queue.Queue()   # names asked for with request_param(), sent from _run
        self._rate_t = time.time()
        self._d = {"heading": None, "att_t": 0.0, "t": 0.0, "roll": None,
                   "p": None, "q": None, "r": None,
                   "heading_rate_est": None, "heading_rate_span": 0.0,
                   "heading_rate_rms": None, "yaw_unwrapped": None,
                   # SERVO_OUTPUT_RAW port groups: indexes 0..7 = outputs 1..8.
                   "servo_pwm": [None] * 16, "servo_t": 0.0,
                   "pitch": None, "depth": None, "mode": "-", "armed": False,
                   "att_hz": 0.0, "press_hz": 0.0,
                   # SCALED_PRESSURE (autopilot baro) and SCALED_PRESSURE2 (Bar30)
                   # *_t = time received here, *_tb = sensor time (time_boot_ms)
                   "p1_abs": None, "p1_diff": None, "p1_temp": None, "p1_t": 0.0,
                   "p1_tb": 0.0,
                   "p2_abs": None, "p2_diff": None, "p2_temp": None, "p2_t": 0.0,
                   "p2_tb": 0.0, "vfr_t": 0.0,
                   "climb": None,          # VFR_HUD climb (EKF vertical speed, m/s, + up)
                   "frame": None,          # frame name from the "Frame: ..." banner
                   # frozen-reading detection: last (press, temp), when it last
                   # changed and how many identical samples arrived since
                   "p1_last": None, "p1_chg_t": 0.0, "p1_same": 0,
                   "p2_last": None, "p2_chg_t": 0.0, "p2_same": 0,
                   # SYS_STATUS pressure-sensor health (None = not reported yet)
                   "baro_ok": None, "sys_t": 0.0,
                   "cal_t": 0.0, "cal_pct": 0, "cal_msg": "", "cal_block_t": 0.0}

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _hz(self, name):
        return self._d.get("hz_" + name, 0.0)

    def _request_rates(self, now):
        """SET_MESSAGE_INTERVAL until every message we need arrives fast enough."""
        # retry after 10 s, but back off to every 2 min: if the autopilot can't
        # deliver a rate, asking again forever only floods the terminal with ACKs
        wait = 10.0 if self._req_n < 3 else 120.0
        if not self._target or now - self._last_req < wait:
            return
        need = False
        for name, hz in self.WANT.values():
            hz = self.att_hz if hz is None else hz
            if self._d.get("hz_" + name, 0.0) < 0.7 * hz:
                need = True
                break
        if not need:
            return
        self._last_req = now
        self._req_n += 1
        sysid, compid = self._target
        for msg_id, (name, hz) in self.WANT.items():
            hz = self.att_hz if hz is None else hz
            try:
                self._conn.mav.command_long_send(
                    sysid, compid, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)
            except Exception:
                pass

    def _request_banner(self, now):
        """The heave direction depends on the frame name, which only arrives in the
        boot / connect banner.  If we missed it, ask the autopilot to resend it
        (every 5 s, at most 6 times)."""
        if self._d["frame"] or not self._target or self._banner_n >= 6 \
                or now - self._banner_req < 5.0:
            return
        self._banner_req = now
        self._banner_n += 1
        try:
            self._conn.mav.command_long_send(*self._target, 42428, 0,   # MAV_CMD_DO_SEND_BANNER
                                             0, 0, 0, 0, 0, 0, 0)
        except Exception:
            pass

    def _request_gcs_params(self, now):
        """Ask for MAV_GCS_SYSID / _HI (the 'FC ignores this GUI' check needs them;
        MAVProxy loads the list over FTP and does not pass it on).  Sent straight
        from here, MAVProxy forwards it without printing anything - 'param fetch'
        filled its console every minute.  Every 5 s until both arrive (gives up
        after a minute - older firmware), then every 60 s to catch changes."""
        if not self._target:
            return
        with self._lock:
            known = "MAV_GCS_SYSID" in self._params and "MAV_GCS_SYSID_HI" in self._params
        if known:
            self._gcs_req_n = 0
        elif self._gcs_req_n >= 12:
            return
        if now - self._gcs_req < (60.0 if known else 5.0):
            return
        self._gcs_req = now
        if not known:
            self._gcs_req_n += 1
        for name in (b"MAV_GCS_SYSID", b"MAV_GCS_SYSID_HI"):
            try:
                self._conn.mav.param_request_read_send(*self._target, name, -1)
            except Exception:
                pass

    def _run(self):
        try:
            self._conn = mavutil.mavlink_connection(
                f"udpin:127.0.0.1:{self.port}", source_system=254,
                source_component=190)
        except Exception as e:
            self.error = str(e)
            return
        types = ["ATTITUDE", "SERVO_OUTPUT_RAW", "VFR_HUD", "HEARTBEAT",
                 "SCALED_PRESSURE", "SCALED_PRESSURE2", "MAG_CAL_PROGRESS",
                 "MAG_CAL_REPORT", "STATUSTEXT", "PARAM_VALUE", "SYS_STATUS"]
        while not self._stop.is_set():
            try:
                msg = self._conn.recv_match(type=types, blocking=True, timeout=0.2)
            except Exception:
                msg = None
            now = time.time()

            if now - self._rate_t >= 1.0:
                span = now - self._rate_t
                with self._lock:
                    for name in ("ATTITUDE", "VFR_HUD", "SCALED_PRESSURE",
                                 "SCALED_PRESSURE2"):
                        self._d["hz_" + name] = self._counts.get(name, 0) / span
                    self._d["att_hz"] = self._d["hz_ATTITUDE"]
                    self._d["press_hz"] = max(self._d["hz_SCALED_PRESSURE"],
                                              self._d["hz_SCALED_PRESSURE2"])
                self._counts.clear()
                self._rate_t = now
            self._request_rates(now)
            self._request_banner(now)
            self._request_gcs_params(now)
            while self._target and not self._param_req.empty():
                try:
                    self._conn.mav.param_request_read_send(
                        *self._target, self._param_req.get_nowait().encode(), -1)
                except Exception:
                    pass
            if msg is None:
                continue

            t = msg.get_type()
            self._counts[t] = self._counts.get(t, 0) + 1
            with self._lock:
                d = self._d
                if t == "ATTITUDE":
                    heading = (math.degrees(msg.yaw) + 360.0) % 360.0
                    # A telemetry gap breaks the derivative window; do not turn a
                    # reconnection jump into a bogus yaw-drift estimate.
                    if d["att_t"] and now - d["att_t"] > 1.0:
                        self._yaw_samples.clear()
                        self._yaw_last_heading = None
                        self._yaw_unwrapped = None
                    if self._yaw_last_heading is None:
                        self._yaw_unwrapped = heading
                    else:
                        self._yaw_unwrapped += wrap180(heading - self._yaw_last_heading)
                    self._yaw_last_heading = heading
                    self._yaw_samples.append((now, self._yaw_unwrapped))
                    cutoff = now - 5.0
                    while len(self._yaw_samples) > 2 and self._yaw_samples[0][0] < cutoff:
                        self._yaw_samples.popleft()
                    d["heading"] = heading
                    d["yaw_unwrapped"] = self._yaw_unwrapped
                    d["heading_rate_est"] = None
                    d["heading_rate_span"] = 0.0
                    d["heading_rate_rms"] = None
                    if len(self._yaw_samples) >= 12:
                        t0 = self._yaw_samples[0][0]
                        xs = [sample[0] - t0 for sample in self._yaw_samples]
                        ys = [sample[1] for sample in self._yaw_samples]
                        span = xs[-1] - xs[0]
                        if span >= 3.5:
                            mx = sum(xs) / len(xs)
                            my = sum(ys) / len(ys)
                            var_x = sum((x - mx) ** 2 for x in xs)
                            if var_x > 1e-9:
                                slope = sum((x - mx) * (y - my)
                                            for x, y in zip(xs, ys)) / var_x
                                rms = math.sqrt(sum((y - (my + slope * (x - mx))) ** 2
                                                    for x, y in zip(xs, ys)) / len(xs))
                                d["heading_rate_est"] = slope  # deg/s from EKF heading
                                d["heading_rate_span"] = span
                                d["heading_rate_rms"] = rms
                    d["roll"] = math.degrees(msg.roll)
                    d["pitch"] = math.degrees(msg.pitch)
                    # body rates, deg/s (+ = roll right / nose up / turn right)
                    d["p"] = math.degrees(msg.rollspeed)
                    d["q"] = math.degrees(msg.pitchspeed)
                    d["r"] = math.degrees(msg.yawspeed)
                    d["att_t"] = d["t"] = now
                elif t == "SERVO_OUTPUT_RAW":
                    # MAVLink port 0 carries outputs 1..8; port 1 carries 9..16.
                    base = int(getattr(msg, "port", 0)) * 8
                    for i in range(1, 9):
                        idx = base + i - 1
                        if 0 <= idx < len(d["servo_pwm"]):
                            d["servo_pwm"][idx] = int(getattr(msg, f"servo{i}_raw", 0))
                    d["servo_t"] = now
                elif t == "VFR_HUD":
                    d["depth"] = msg.alt
                    d["climb"] = float(msg.climb)
                    d["vfr_t"] = now
                    if now - d["att_t"] > 0.5:      # fallback if no ATTITUDE
                        d["heading"] = float(msg.heading)
                        d["t"] = now
                elif t in ("SCALED_PRESSURE", "SCALED_PRESSURE2"):
                    k = "p1" if t == "SCALED_PRESSURE" else "p2"
                    d[k + "_abs"] = float(msg.press_abs)
                    d[k + "_diff"] = float(msg.press_diff)
                    d[k + "_temp"] = msg.temperature / 100.0
                    d[k + "_t"] = now
                    d[k + "_tb"] = msg.time_boot_ms / 1000.0
                    reading = (float(msg.press_abs), msg.temperature)
                    if reading != d[k + "_last"]:
                        d[k + "_last"] = reading
                        d[k + "_chg_t"] = now
                        d[k + "_same"] = 0
                    else:
                        d[k + "_same"] += 1
                elif t == "SYS_STATUS":
                    bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
                    if msg.onboard_control_sensors_present & bit:
                        d["baro_ok"] = bool(msg.onboard_control_sensors_health & bit)
                        d["sys_t"] = now
                elif t == "HEARTBEAT":
                    if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                        continue                    # ignore GCS heartbeats
                    self._target = (msg.get_srcSystem(), msg.get_srcComponent())
                    d["mode"] = mavutil.mode_string_v10(msg)
                    d["armed"] = bool(msg.base_mode &
                                      mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif t == "MAG_CAL_PROGRESS":
                    d["cal_t"] = now
                    d["cal_pct"] = msg.completion_pct
                    d["cal_msg"] = f"Compass {msg.compass_id}: {msg.completion_pct}% - keep rotating"
                elif t == "MAG_CAL_REPORT":
                    try:
                        name = mavutil.mavlink.enums["MAG_CAL_STATUS"][msg.cal_status].name
                        name = name.replace("MAG_CAL_", "")
                    except Exception:
                        name = str(msg.cal_status)
                    saved = "saved - reboot now" if msg.autosaved else "press Accept, then reboot"
                    d["cal_t"] = 0.0
                    d["cal_pct"] = 100 if name == "SUCCESS" else 0
                    d["cal_msg"] = (f"Compass {msg.compass_id}: {name}  "
                                    f"(fitness {msg.fitness:.1f}) - {saved}")
                elif t == "PARAM_VALUE":
                    name = msg.param_id
                    if isinstance(name, bytes):
                        name = name.decode(errors="replace")
                    name = name.split("\x00")[0].strip()
                    if name:
                        self._params[name] = (float(msg.param_value), now)
                elif t == "STATUSTEXT":
                    text = str(msg.text)
                    if "calibration running" in text.lower():
                        d["cal_block_t"] = now
                    if text.startswith("Frame:"):           # e.g. "Frame: CUSTOM_STABFIX"
                        d["frame"] = text.split(":", 1)[1].strip()
        self._conn.close()

    def snapshot(self):
        with self._lock:
            s = dict(self._d)
        s["cal_active"] = time.time() - s["cal_t"] < 3.0
        s["cal_blocking"] = s["cal_active"] or time.time() - s["cal_block_t"] < 15.0
        return s

    def params(self, names=None):
        """{name: (value, age_seconds)} for the requested names (or all)."""
        now = time.time()
        with self._lock:
            if names is None:
                items = list(self._params.items())
            else:
                items = [(n, self._params[n]) for n in names if n in self._params]
        return {n: (v, now - t) for n, (v, t) in items}

    def param_count(self):
        with self._lock:
            return len(self._params)

    def request_param(self, name):
        """Ask the autopilot for one parameter (any thread); the reply lands in params()."""
        self._param_req.put(name)

    def clear_cal(self):
        with self._lock:
            self._d.update(cal_t=0.0, cal_block_t=0.0, cal_pct=0,
                           cal_msg="Cancelled")

    def stop(self):
        self._stop.set()


# --------------------------------------------------------------------------
# ArduPilot-style HUD
# --------------------------------------------------------------------------
class ArduHUD(tk.Canvas):
    """Round attitude + heading instrument with a depth tape.

    * centre disc: artificial horizon (roll + pitch) with pitch ladder and
      roll scale, digital roll / pitch at the bottom
    * outer ring: compass card that turns under a fixed lubber mark at the
      top, N/E/S/W + every 30 deg, target-heading bug (click the ring or the
      disc to set a target heading)
    * depth tape down the right side (click it to set a target depth)
    * UP / DOWN / LEFT / RIGHT chevrons that light up with the motion demand

    Drawing is layered and only the layers whose values actually changed are
    redrawn; the frame, the aircraft marker and the lubber are drawn once and
    never touched again.  Without that the canvas rebuilt ~150 items 20x a
    second and the whole instrument flickered.
    """

    SKY, GROUND = "#2f6fb5", "#6b4a28"
    INK, DIM = "#e6edf3", "#8b949e"
    BUG, LIVE = "#f39c12", "#2ecc71"
    ACCENT, FACE, BEZEL = "#00d0ff", "#161b22", "#0b0f14"
    TAPE_W = 58
    RING = 0.22               # compass ring width, fraction of the outer radius
    PITCH_VIS = 35.0          # pitch degrees from the centre to the disc rim
    DEPTH_PPM = 40.0          # pixels per metre on the depth tape

    def __init__(self, parent, width=520, height=390,
                 on_heading=None, on_depth=None):
        super().__init__(parent, width=width, height=height, bg=self.BEZEL,
                         highlightthickness=1, highlightbackground="#30363d")
        self.w, self.h = width, height
        self.on_heading, self.on_depth = on_heading, on_depth
        self.hx1 = width - self.TAPE_W        # instrument area right edge
        self.cx = self.hx1 / 2.0
        self.cy = height / 2.0
        self.R = min(self.hx1, height) / 2.0 - 8      # outer (compass) radius
        self.r = self.R * (1.0 - self.RING)           # inner (horizon) radius
        self.PPD = self.r / self.PITCH_VIS            # pixels per degree of pitch
        self.st = {"roll": None, "pitch": None, "hdg": None, "tgt_hdg": None,
                   "depth": None, "tgt_depth": None, "mode": "-", "armed": False,
                   "fresh": False, "arrows": (), "note": ""}
        self._drawn = {}                      # layer -> values it was drawn with
        self._circle = [(math.sin(math.radians(a)), -math.cos(math.radians(a)))
                        for a in range(0, 360, 4)]            # unit circle, cw
        self.bind("<Button-1>", self._click)
        self._draw_static()
        self.redraw(force=True)

    # ---- geometry helpers ----
    def _rot(self, x, y, ang):
        """Rotate (x, y) about the centre by `ang` degrees (cw positive)."""
        a = math.radians(ang)
        dx, dy = x - self.cx, y - self.cy
        return (self.cx + dx * math.cos(a) - dy * math.sin(a),
                self.cy + dx * math.sin(a) + dy * math.cos(a))

    def _pol(self, deg, rad):
        """Point at `deg` clockwise from straight up, `rad` from the centre."""
        a = math.radians(deg)
        return self.cx + rad * math.sin(a), self.cy - rad * math.cos(a)

    def update_state(self, **kw):
        self.st.update(kw)
        self.redraw()

    # ---- painting ----
    def _draw_static(self):
        """Items that never change: frames, bezel, aircraft marker, lubber."""
        x0, cx, cy, R, r = self.hx1, self.cx, self.cy, self.R, self.r
        self.create_rectangle(x0, 0, self.w, self.h, fill="#11161d",
                              outline="#30363d", tags="bg")
        self.create_text((x0 + self.w) / 2, self.h - 8, text="DEPTH m",
                         fill=self.DIM, font=("DejaVu Sans Mono", 7), tags="bg")
        # bezel + compass card face
        self.create_oval(cx - R - 5, cy - R - 5, cx + R + 5, cy + R + 5,
                         fill="#10151b", outline="#2a3340", width=3, tags="bg")
        self.create_oval(cx - R, cy - R, cx + R, cy + R, fill=self.FACE,
                         outline="#2a3340", tags="bg")

        # aircraft / vehicle marker
        wing = r * 0.50
        for col, wid in (("#111111", 6), ("#f1c40f", 3)):
            for sgn in (-1, +1):
                self.create_line(cx + sgn * wing * 0.30, cy, cx + sgn * wing, cy,
                                 fill=col, width=wid, capstyle="round", tags="mark")
                self.create_line(cx + sgn * wing * 0.30, cy,
                                 cx + sgn * wing * 0.30, cy + 8,
                                 fill=col, width=wid, capstyle="round", tags="mark")
        self.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="#f1c40f",
                         outline="#111111", tags="mark")
        # rim of the horizon disc
        self.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#2a3340",
                         width=3, tags="mark")
        # fixed roll pointer at the top of the roll scale
        self.create_polygon(*self._pol(0, r - 15), *self._pol(-4.0, r - 2),
                            *self._pol(4.0, r - 2), fill="#f1c40f",
                            outline="#111111", tags="mark")
        # fixed lubber mark: the vehicle's nose on the compass card
        band = R - r
        self.create_polygon(cx, cy - R + band * 0.34, cx - 9, cy - R - 6,
                            cx + 9, cy - R - 6, fill=self.BUG,
                            outline="#111111", tags="mark")

    def redraw(self, force=False):
        st = self.st
        roll = 0.0 if st["roll"] is None else st["roll"]
        pitch = 0.0 if st["pitch"] is None else st["pitch"]
        hdg = st["hdg"]
        dirty = False

        # Repaint keys are quantised to the pixel grid: sub-pixel sensor noise
        # must not be able to trigger a repaint, or the instrument flickers.
        # horizon + pitch ladder + roll scale
        key = (round(roll * 4.0) / 4.0, round(pitch * self.PPD))
        if force or self._drawn.get("hz") != key:
            self.delete("hz")
            self._draw_horizon(roll, pitch)
            self._draw_roll_scale(roll)
            self._drawn["hz"] = key
            dirty = True

        # compass card: ~1 px of travel at the rim
        step = 180.0 / (math.pi * self.R)
        key = (None if hdg is None else round(hdg / step), st["tgt_hdg"])
        if force or self._drawn.get("ring") != key:
            self.delete("ring")
            self._draw_ring(hdg, st["tgt_hdg"])
            self._drawn["ring"] = key
            dirty = True

        # digital heading / roll / pitch
        key = (None if hdg is None else round(hdg % 360.0, 1),
               None if st["roll"] is None else round(roll, 1),
               None if st["pitch"] is None else round(pitch, 1))
        if force or self._drawn.get("dig") != key:
            self.delete("dig")
            self._draw_digits(hdg, st["roll"], st["pitch"])
            self._drawn["dig"] = key
            dirty = True

        # depth tape
        depth, tgt_d = st["depth"], st["tgt_depth"]
        key = (None if depth is None else round(depth, 2),
               None if tgt_d is None else round(tgt_d, 2))
        if force or self._drawn.get("dep") != key:
            self.delete("dep")
            self._draw_depth_tape(depth, tgt_d)
            self._drawn["dep"] = key
            dirty = True

        # motion chevrons
        key = tuple(sorted(st["arrows"] or ()))
        if force or self._drawn.get("arr") != key:
            self.delete("arr")
            self._draw_arrows(key)
            self._drawn["arr"] = key
            dirty = True

        # mode / armed / hold annunciators
        key = (st["mode"], st["armed"], st["note"], st["fresh"])
        if force or self._drawn.get("txt") != key:
            self.delete("txt")
            self._draw_corners(st)
            self._drawn["txt"] = key
            dirty = True

        if dirty:                     # keep the layers stacked in the right order
            for tag in ("ring", "hz", "mark", "dig", "dep", "arr", "txt"):
                self.tag_raise(tag)

    @staticmethod
    def _clip(poly, nx, ny, c):
        """Keep the part of polygon `poly` where nx*x + ny*y <= c."""
        out = []
        n = len(poly)
        for i in range(n):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
            d1, d2 = nx * x1 + ny * y1 - c, nx * x2 + ny * y2 - c
            if d1 <= 0:
                out.append((x1, y1))
            if (d1 < 0) != (d2 < 0) and d1 != d2:
                t = d1 / (d1 - d2)
                out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
        return out

    def _draw_horizon(self, roll, pitch):
        cx, cy, r = self.cx, self.cy, self.r
        disc = [(cx + r * ux, cy + r * uy) for ux, uy in self._circle]
        # horizon line: `pitch*PPD` below the centre along the rolled "down"
        a = math.radians(-roll)
        nx, ny = -math.sin(a), math.cos(a)          # unit normal pointing down
        off = pitch * self.PPD
        c = nx * cx + ny * cy + off
        for pts, col in ((self._clip(disc, nx, ny, c), self.SKY),
                         (self._clip(disc, -nx, -ny, -c), self.GROUND)):
            if len(pts) >= 3:
                self.create_polygon(*[v for p in pts for v in p], fill=col,
                                    outline="", tags="hz")
        # the horizon line itself, clipped to the disc
        if abs(off) < r:
            half = math.sqrt(r * r - off * off)
            hx, hy = cx + nx * off, cy + ny * off
            tx, ty = ny, -nx
            self.create_line(hx - tx * half, hy - ty * half, hx + tx * half,
                             hy + ty * half, fill="white", width=2, tags="hz")

        # pitch ladder
        for p in range(-80, 81, 5):
            if p == 0:
                continue
            y = cy + (pitch - p) * self.PPD
            major = p % 10 == 0
            half = r * (0.28 if major else 0.13)
            x1, y1 = self._rot(cx - half, y, -roll)
            x2, y2 = self._rot(cx + half, y, -roll)
            if max(math.hypot(x1 - cx, y1 - cy), math.hypot(x2 - cx, y2 - cy)) > r - 6:
                continue
            self.create_line(x1, y1, x2, y2, fill=self.INK, width=1,
                             dash=None if p > 0 else (4, 3), tags="hz")
            if major:
                for lx, ly in (self._rot(cx - half - 13, y, -roll),
                               self._rot(cx + half + 13, y, -roll)):
                    if math.hypot(lx - cx, ly - cy) < r - 8:
                        self.create_text(lx, ly, text=str(abs(p)), fill=self.INK,
                                         font=("DejaVu Sans Mono", 7), tags="hz")

    def _draw_roll_scale(self, roll):
        r = self.r
        for a in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            length = 12 if a % 30 == 0 else 7
            x1, y1 = self._pol(a - roll, r)
            x2, y2 = self._pol(a - roll, r - length)
            self.create_line(x1, y1, x2, y2, fill=self.INK,
                             width=2 if a == 0 else 1, tags="hz")

    def _draw_ring(self, hdg, tgt):
        R, r = self.R, self.r
        band = R - r
        if hdg is None:
            self.create_text(self.cx, self.cy - R + band / 2, text="NO HEADING",
                             fill="#c0392b", font=("DejaVu Sans Mono", 9, "bold"),
                             tags="ring")
            return
        letters = {0: "N", 90: "E", 180: "S", 270: "W"}
        for d in range(0, 360, 5):
            a = d - hdg                          # screen angle, cw from the top
            if d in letters:
                ln, wid, col = 0.32, 3, self.INK
            elif d % 30 == 0:
                ln, wid, col = 0.26, 2, self.INK
            elif d % 10 == 0:
                ln, wid, col = 0.20, 1, "#9aa4b0"
            else:
                ln, wid, col = 0.13, 1, "#5d6876"
            self.create_line(*self._pol(a, R - 2), *self._pol(a, R - 2 - band * ln),
                             fill=col, width=wid, tags="ring")
            if d in letters:
                self.create_text(*self._pol(a, R - band * 0.64), text=letters[d],
                                 fill="#ff5a4e" if d == 0 else self.INK,
                                 font=("DejaVu Sans", max(10, int(band * 0.34)),
                                       "bold"), tags="ring")
            elif d % 30 == 0:
                self.create_text(*self._pol(a, R - band * 0.64),
                                 text=f"{d // 10:02d}", fill="#aab4c0",
                                 font=("DejaVu Sans Mono", max(7, int(band * 0.22))),
                                 tags="ring")
        if tgt is not None:
            a = tgt - hdg
            self.create_polygon(*self._pol(a - 3.2, r + 1), *self._pol(a + 3.2, r + 1),
                                *self._pol(a + 3.2, r + band * 0.30),
                                *self._pol(a, r + band * 0.17),
                                *self._pol(a - 3.2, r + band * 0.30),
                                fill=self.LIVE, outline="#111111", tags="ring")

    def _draw_digits(self, hdg, roll, pitch):
        cx, cy, r = self.cx, self.cy, self.r
        # heading box near the top of the horizon
        y = cy - r * 0.52
        w2, h2 = r * 0.33, r * 0.12
        self.create_rectangle(cx - w2, y - h2, cx + w2, y + h2, fill="#0b0f14",
                              outline=self.ACCENT, width=2, tags="dig")
        self.create_text(cx, y, text="---.-°" if hdg is None else f"{hdg % 360:05.1f}°",
                         fill=self.ACCENT, font=("DejaVu Sans Mono",
                                                 max(11, int(r / 8.5)), "bold"),
                         tags="dig")
        # roll / pitch box near the bottom
        y = cy + r * 0.56
        w2, h2 = r * 0.64, r * 0.10
        self.create_rectangle(cx - w2, y - h2, cx + w2, y + h2, fill="#0b0f14",
                              outline="#1b6f86", tags="dig")
        fmt = lambda v: "  --.-" if v is None else f"{v:+6.1f}"
        self.create_text(cx, y, text=f"R {fmt(roll)}°  P {fmt(pitch)}°",
                         fill=self.ACCENT, font=("DejaVu Sans Mono",
                                                 max(8, int(r / 13)), "bold"),
                         tags="dig")

    def _draw_depth_tape(self, depth, tgt):
        x0 = self.hx1
        mid = self.h / 2.0
        if depth is None:
            self.create_text(x0 + self.TAPE_W / 2, mid, text="NO\nDEPTH",
                             fill="#c0392b", justify="center",
                             font=("DejaVu Sans Mono", 8, "bold"), tags="dep")
            return
        ppm = self.DEPTH_PPM
        span = self.h / ppm / 2.0
        d = math.floor((depth - span) * 4) / 4.0
        while d <= depth + span:
            y = mid + (d - depth) * ppm          # deeper = further down
            if 2 <= y <= self.h - 16:
                major = abs(d - round(d)) < 1e-6
                self.create_line(x0, y, x0 + (10 if major else 6), y,
                                 fill=self.DIM, tags="dep")
                if major:
                    self.create_text(x0 + 34, y, text=f"{d:+.0f}", fill=self.INK,
                                     font=("DejaVu Sans Mono", 8), tags="dep")
            d += 0.25
        if tgt is not None:
            y = clamp(mid + (tgt - depth) * ppm, 4, self.h - 4)
            self.create_polygon(x0, y, x0 + 9, y - 6, x0 + 9, y + 6,
                                fill=self.BUG, outline="", tags="dep")
            self.create_line(x0 + 9, y, self.w, y, fill=self.BUG, dash=(4, 3),
                             tags="dep")
        self.create_rectangle(x0 + 4, mid - 10, self.w - 2, mid + 10,
                              fill="#11161d", outline="#f1c40f", tags="dep")
        self.create_text((x0 + self.w) / 2 + 1, mid, text=f"{depth:5.2f}",
                         fill="#f1c40f", font=("DejaVu Sans Mono", 9, "bold"),
                         tags="dep")

    def _draw_arrows(self, arrows):
        """Motion-demand cross in the bottom-left corner of the instrument area."""
        a = set(arrows or ())
        px, py, arm = 44.0, self.h - 44.0, 20.0
        self.create_text(px, py - arm - 16, text="MOTION", fill=self.DIM,
                         font=("DejaVu Sans Mono", 7), tags="arr")
        specs = {
            "up":    ((px, py - arm), (0, -1)),
            "down":  ((px, py + arm), (0, +1)),
            "left":  ((px - arm, py), (-1, 0)),
            "right": ((px + arm, py), (+1, 0)),
        }
        for name, ((x, y), (dx, dy)) in specs.items():
            on = name in a
            col = self.LIVE if on else "#48525c"
            s = 12 if on else 9
            if dx:
                pts = (x + dx * s, y, x - dx * s * 0.6, y - s * 0.8,
                       x - dx * s * 0.6, y + s * 0.8)
            else:
                pts = (x, y + dy * s, x - s * 0.8, y - dy * s * 0.6,
                       x + s * 0.8, y - dy * s * 0.6)
            self.create_polygon(*pts, fill=col, outline="", tags="arr")

    def _draw_corners(self, st):
        self.create_text(8, 14, anchor="w", text=st["mode"],
                         fill="#58a6ff", font=("DejaVu Sans Mono", 10, "bold"),
                         tags="txt")
        self.create_text(self.hx1 - 8, self.h - 12, anchor="e",
                         text="ARMED" if st["armed"] else "DISARMED",
                         fill="#e74c3c" if st["armed"] else self.DIM,
                         font=("DejaVu Sans Mono", 10, "bold"), tags="txt")
        if st["note"]:
            self.create_text(8, 31, anchor="w", text=st["note"],
                             fill=self.BUG, font=("DejaVu Sans Mono", 9, "bold"),
                             tags="txt")
        if not st["fresh"]:
            self.create_text(self.cx, self.cy - self.r * 0.22, text="NO TELEMETRY",
                             fill="#ff6b5e", font=("DejaVu Sans Mono", 10, "bold"),
                             tags="txt")

    def _click(self, ev):
        dx, dy = ev.x - self.cx, ev.y - self.cy
        if ev.x >= self.hx1:
            if self.on_depth and self.st["depth"] is not None:
                self.on_depth(round(self.st["depth"] + (ev.y - self.h / 2.0)
                                    / self.DEPTH_PPM, 2))
        elif math.hypot(dx, dy) <= self.R and self.on_heading \
                and self.st["hdg"] is not None:
            # the clicked direction on the card, relative to the nose at the top
            rel = math.degrees(math.atan2(dx, -dy))
            self.on_heading(int(round(self.st["hdg"] + rel)) % 360)

class DepthTrace(tk.Canvas):
    """Rolling strip chart of measured depth vs target depth."""

    def __init__(self, parent, width=560, height=130, seconds=60):
        super().__init__(parent, width=width, height=height, bg="#0d1117",
                         highlightthickness=1, highlightbackground="#30363d")
        self.w, self.h, self.seconds = width, height, seconds
        self.pts = deque(maxlen=1200)
        self.fault = ""

    def add(self, depth, target):
        if depth is None:
            return
        self.pts.append((time.time(), depth, target))

    def set_fault(self, text):
        """Show 'DEPTH SENSOR NOT CONNECTED' instead of a trace ('' = sensor OK)."""
        if text and not self.fault:
            self.pts.clear()                    # never mix dead and live readings
        self.fault = text

    def redraw(self):
        self.delete("all")
        now = time.time()
        if self.fault:
            self.create_text(self.w / 2, self.h / 2 - 10, text="DEPTH SENSOR NOT CONNECTED",
                             fill="#e74c3c", font=("DejaVu Sans Mono", 13, "bold"))
            self.create_text(self.w / 2, self.h / 2 + 14, text=self.fault,
                             fill="#8b949e", font=("DejaVu Sans Mono", 9))
            return
        while self.pts and now - self.pts[0][0] > self.seconds:
            self.pts.popleft()
        if len(self.pts) < 2:
            self.create_text(self.w / 2, self.h / 2, text="waiting for depth data",
                             fill="#8b949e", font=("DejaVu Sans Mono", 9))
            return
        vals = [p[1] for p in self.pts] + [p[2] for p in self.pts if p[2] is not None]
        lo, hi = min(vals), max(vals)
        if hi - lo < 0.4:
            mid = (hi + lo) / 2.0
            lo, hi = mid - 0.2, mid + 0.2
        pad = (hi - lo) * 0.12
        lo, hi = lo - pad, hi + pad
        ys = lambda v: 12 + (v - lo) / (hi - lo) * (self.h - 24)   # deeper = lower
        xs = lambda t: self.w - (now - t) / self.seconds * (self.w - 4) - 2

        for frac in (0.0, 0.5, 1.0):
            v = lo + (hi - lo) * frac
            y = ys(v)
            self.create_line(0, y, self.w, y, fill="#21262d")
            self.create_text(4, y - 6, anchor="w", text=f"{v:+.2f}", fill="#6e7681",
                             font=("DejaVu Sans Mono", 7))

        tline = [c for t, _, g in self.pts if g is not None for c in (xs(t), ys(g))]
        if len(tline) >= 4:
            self.create_line(*tline, fill="#f39c12", width=1, dash=(5, 3))
        line = [c for t, d, _ in self.pts for c in (xs(t), ys(d))]
        self.create_line(*line, fill="#2ecc71", width=2)
        self.create_text(self.w - 4, 8, anchor="e",
                         text=f"depth {self.pts[-1][1]:+.2f} m   last {self.seconds}s",
                         fill="#8b949e", font=("DejaVu Sans Mono", 8))


# --------------------------------------------------------------------------
# Camera
# --------------------------------------------------------------------------
class CameraStream:
    """Background frame grabber (OpenCV).

    Opening a capture can block for seconds (a UDP stream with nothing on it,
    a busy /dev/video node), so everything happens on a worker thread and the
    GUI just picks up the most recent frame.
    """

    def __init__(self, source, on_log, width=0, height=0, fps=0):
        self.source = source
        self.on_log = on_log
        self.want = (int(width or 0), int(height or 0), int(fps or 0))
        self.error = None
        self.fps = 0.0
        self.size = None
        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _open(self):
        src = self.source.strip()
        cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
        w, h, fps = self.want
        if w and h:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        if fps:
            cap.set(cv2.CAP_PROP_FPS, fps)
        try:                                   # keep latency down where supported
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        return cap

    def _run(self):
        try:
            cap = self._open()
        except Exception as e:
            self.error = str(e)
            self.on_log(f"[camera] open failed: {e}\n")
            return
        if not cap or not cap.isOpened():
            self.error = f"cannot open {self.source!r}"
            self.on_log(f"[camera] {self.error}\n")
            return
        self.on_log(f"[camera] streaming from {self.source}\n")

        misses, n, t0 = 0, 0, time.time()
        while not self._stop.is_set():
            ok, frame = cap.read()
            if not ok or frame is None:
                misses += 1
                if misses > 200:
                    self.error = "stream ended / no frames"
                    self.on_log("[camera] stream ended\n")
                    break
                time.sleep(0.02)
                continue
            misses = 0
            with self._lock:
                self._frame = frame
                self._seq += 1
                self.size = (frame.shape[1], frame.shape[0])
            n += 1
            now = time.time()
            if now - t0 >= 1.0:
                self.fps = n / (now - t0)
                n, t0 = 0, now
        cap.release()

    def read(self):
        with self._lock:
            return self._frame, self._seq

    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)


class RealSenseStream:
    """Intel RealSense (D4xx / L5xx) through librealsense.

    A RealSense is not a UVC webcam.  It publishes several /dev/video nodes
    (depth Z16, infrared Y8, colour) and cv2.VideoCapture(index) usually lands
    on one OpenCV cannot decode - which is why the "webcam" path finds nothing.
    Frames are pulled from the librealsense pipeline instead, so the device is
    addressed by serial number, not by port.

    Same interface as CameraStream, so the GUI treats them identically.
    """

    VIEWS = ("color", "depth", "color+depth", "infrared")

    def __init__(self, on_log, view="color", width=640, height=480, fps=30,
                 serial=""):
        self.on_log = on_log
        self.view = view if view in self.VIEWS else "color"
        self.want = (int(width or 640), int(height or 480), int(fps or 30))
        self.serial = serial
        self.source = f"realsense:{serial}" if serial else "realsense"
        self.error = None
        self.fps = 0.0
        self.size = None
        self.device = ""
        self.centre_m = None          # depth at the centre pixel, metres
        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    @staticmethod
    def devices():
        """[(name, serial, firmware, product line)] for every connected camera."""
        if not HAVE_RS:
            return []
        out = []
        try:
            for d in rs.context().query_devices():
                get = lambda f: (d.get_info(f) if d.supports(f) else "?")
                out.append((get(rs.camera_info.name), get(rs.camera_info.serial_number),
                            get(rs.camera_info.firmware_version),
                            get(rs.camera_info.product_line)))
        except Exception:
            pass
        return out

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        w, h, fps = self.want
        need_color = "color" in self.view
        need_depth = "depth" in self.view
        need_ir = self.view == "infrared"

        pipe = rs.pipeline()
        cfg = rs.config()
        try:
            if self.serial:
                cfg.enable_device(self.serial)
            if need_color:
                cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
            if need_depth:
                cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
            if need_ir:
                cfg.enable_stream(rs.stream.infrared, 1, w, h, rs.format.y8, fps)
            profile = pipe.start(cfg)
        except RuntimeError as e:
            self.error = str(e).strip() or "could not start the RealSense pipeline"
            self.on_log(f"[camera] RealSense: {self.error}\n")
            return
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"
            self.on_log(f"[camera] RealSense: {self.error}\n")
            return

        try:
            dev = profile.get_device()
            self.device = (f"{dev.get_info(rs.camera_info.name)} "
                           f"({dev.get_info(rs.camera_info.serial_number)})")
        except Exception:
            self.device = "RealSense"
        self.on_log(f"[camera] RealSense streaming: {self.device}  view={self.view}\n")

        colorizer = rs.colorizer() if need_depth else None
        misses, n, t0 = 0, 0, time.time()
        while not self._stop.is_set():
            try:
                fs = pipe.wait_for_frames(2000)
            except RuntimeError:
                misses += 1
                if misses > 5:
                    self.error = "no frames (USB3 port? cable?)"
                    self.on_log("[camera] RealSense: no frames arriving\n")
                    break
                continue
            misses = 0
            try:
                frame = self._compose(fs, colorizer)
            except Exception as e:
                self.error = f"frame error: {e}"
                break
            if frame is None:
                continue
            with self._lock:
                self._frame = frame
                self._seq += 1
                self.size = (frame.shape[1], frame.shape[0])
            n += 1
            now = time.time()
            if now - t0 >= 1.0:
                self.fps = n / (now - t0)
                n, t0 = 0, now
        try:
            pipe.stop()
        except Exception:
            pass

    def _compose(self, fs, colorizer):
        """Build one BGR image for the selected view."""
        color = depth = None
        if "color" in self.view:
            cf = fs.get_color_frame()
            if cf:
                color = np.asanyarray(cf.get_data())          # already bgr8
        if "depth" in self.view:
            df = fs.get_depth_frame()
            if df:
                w, h = df.get_width(), df.get_height()
                try:
                    d = df.get_distance(w // 2, h // 2)
                    self.centre_m = d if d > 0 else None
                except Exception:
                    self.centre_m = None
                # the colorizer hands back RGB; keep everything BGR downstream
                depth = cv2.cvtColor(
                    np.asanyarray(colorizer.colorize(df).get_data()),
                    cv2.COLOR_RGB2BGR)
        if self.view == "infrared":
            irf = fs.get_infrared_frame(1)
            if not irf:
                return None
            return cv2.cvtColor(np.asanyarray(irf.get_data()), cv2.COLOR_GRAY2BGR)
        if self.view == "color":
            return color
        if self.view == "depth":
            return depth
        if color is None or depth is None:                    # color+depth
            return color if color is not None else depth
        if depth.shape[0] != color.shape[0]:                   # match heights
            scale = color.shape[0] / depth.shape[0]
            depth = cv2.resize(depth, (int(depth.shape[1] * scale), color.shape[0]))
        return np.hstack((color, depth))

    def read(self):
        with self._lock:
            return self._frame, self._seq

    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)


# --------------------------------------------------------------------------
# GUI
# --------------------------------------------------------------------------
class ScrollFrame(ttk.Frame):
    """A frame with a vertical scrollbar - put the content into `.body`.

    Keeps the tall tabs usable on small screens / short windows.
    """

    def __init__(self, parent):
        super().__init__(parent)
        bg = ttk.Style().lookup("TFrame", "background") or "#d9d9d9"
        self.canvas = tk.Canvas(self, highlightthickness=0, bg=bg)
        vs = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=vs.set)
        vs.pack(side="right", fill="y")
        self.canvas.pack(side="left", fill="both", expand=True)

        self.body = ttk.Frame(self.canvas, padding=8)
        self._win = self.canvas.create_window((0, 0), window=self.body, anchor="nw")
        self.body.bind("<Configure>", lambda e: self.canvas.configure(
            scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(
            self._win, width=e.width))
        self.bind("<Enter>", self._wheel_on)
        self.bind("<Leave>", self._wheel_off)

    def _scroll(self, step):
        if self.canvas.winfo_height() < (self.body.winfo_reqheight() - 2):
            self.canvas.yview_scroll(step, "units")

    def _wheel_on(self, _=None):
        self.bind_all("<MouseWheel>",
                      lambda e: self._scroll(-1 if e.delta > 0 else 1), add="+")
        self.bind_all("<Button-4>", lambda e: self._scroll(-1), add="+")
        self.bind_all("<Button-5>", lambda e: self._scroll(1), add="+")

    def _wheel_off(self, _=None):
        for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.unbind_all(seq)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("SAUVC 2027 - ArduSub MAVProxy Control")
        self.geometry("1320x820")
        self.minsize(1000, 640)

        self.out_q = queue.Queue()
        # commands go to MAVProxy from a worker thread: a slow pty / tmux write
        # must never freeze the GUI
        self.send_q = queue.Queue()
        threading.Thread(target=self._send_worker, daemon=True).start()
        self.backend = None
        self.history, self.hist_idx = [], 0
        self.rc_pending, self.rc_last = {}, {}
        self.axis_vars = {}
        self.key_jobs = {}
        self.seq_jobs = []

        # heading control state
        self.telem = None
        self._gcs_warned = False
        self.hc_active = False
        self.hc_target = None
        self.hc_settle = 0
        # yaw lock: holds whatever heading the vehicle faces (no compass target)
        self.yl_target = None        # locked heading, None = not locked
        self.yl_out = None           # last rc 4 PWM the lock sent, None = not steering
        self.yl_wait_t = 0.0         # don't lock before this time (turn settling)
        self.yl_int = 0.0            # integral term, PWM
        self.yl_prev = None          # (time, heading) of the previous step

        # depth control state
        self.dh_active = False
        self.dh_i = 0.0
        self.dh_der = 0.0
        self.dh_prev_err = None
        self.dh_settle = 0
        self._dh_run = None          # runaway guard: smallest |error| while pushing hard
        self._depth_fault = ""       # why the depth sensor can't be used ('' = OK)
        self._frame_seen = None      # firmware frame name last logged (heave direction)
        self.press_base = None       # surface baseline (pressure units)
        self.depth_f = None          # low-pass filtered depth (display + PID)
        self.depth_new = False       # depth_f was updated from a new sample this tick
        self._dep_t = None           # sensor time of the last sample filtered
        self._dep_dt = 0.1           # seconds between the last two samples
        self._dep_med = deque(maxlen=5)   # recent raw depths (spike rejection)
        self._press_hist = deque(maxlen=10)  # recent raw pressures (zeroing)
        self._tare_buf = []          # samples averaged for the auto surface tare
        self._tare_t = None
        self.disp = {}               # smoothed heading / roll / pitch for the HUD
        self._fc_neutral_since = None  # require 5 s of neutral GUI input before calling it drift

        # camera state
        self.cam = None
        self.cam_win = self.cam_win_label = None
        self._cam_drawn = None       # (frame seq, visible targets) last painted
        self._cam_photos = {}
        self._cam_font = None
        if HAVE_PIL:
            try:
                self._cam_font = ImageFont.load_default(size=13)
            except TypeError:        # Pillow < 10.1 has no size argument
                self._cam_font = ImageFont.load_default()
        self._pad_active = {}        # pad action -> rc channel currently driven
        self.task_tabs = []          # real-AUV task tabs (QualTab, NavTab); one may run at a time

        self._timers = {}            # periodic loop name -> pending after() id

        self._style()
        self._build()
        self._every("telem", 100, self._telem_loop)
        self._every("depth", 50, self._depth_loop)
        self._every("hud", 50, self._hud_loop)
        self._every("trace", 200, self._trace_loop)
        self._every("cam", 120, self._cam_loop)
        self.after(800, lambda: self._cam_scan(quiet=True))
        self._every("pid", 900, self._pid_loop)

        self.bind_all("<KeyPress>", self._on_key_press)
        self.bind_all("<KeyRelease>", self._on_key_release)
        self._every("drain", 50, self._drain_output)
        self._every("rc", 100, self._rc_pump)
        self._every("status", 1000, self._update_status)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _every(self, name, ms, fn):
        """Schedule the next tick of a periodic loop.

        Any pending tick of the same loop is cancelled first, so a loop can
        never end up with two chains running at once however it was started.
        """
        old = self._timers.get(name)
        if old is not None:
            try:
                self.after_cancel(old)
            except (tk.TclError, ValueError):
                pass
        self._timers[name] = self.after(ms, fn)

    # ---------- look ----------
    def _style(self):
        s = ttk.Style(self)
        try:
            s.theme_use("clam")
        except tk.TclError:
            pass
        s.configure("Title.TLabel", font=("Helvetica", 11, "bold"))
        s.configure("Hint.TLabel", foreground="#666")

    def _big_button(self, parent, text, color, cmd, width=16):
        return tk.Button(parent, text=text, command=cmd, bg=color, fg="white",
                         activebackground=color, font=("Helvetica", 11, "bold"),
                         width=width, height=2, relief="raised", bd=2)

    # ---------- layout ----------
    def _build(self):
        self._build_connection_bar()

        paned = ttk.PanedWindow(self, orient="horizontal")
        paned.pack(fill="both", expand=True, padx=6, pady=(0, 6))

        nb = ttk.Notebook(paned)
        paned.add(nb, weight=3)
        self._tab_nav(nb)
        self._tab_fc_monitor(nb)
        self._tab_depth(nb)
        self._tab_camera(nb)
        self._tab_arm(nb)
        self._tab_drive(nb)
        self._tab_seq(nb)
        self._tab_task(nb, "Qualification", "QualTab")
        self._tab_task(nb, "Nav Task", "NavTab")
        self._tab_motors(nb)
        self._tab_pid(nb)
        self._tab_autotune(nb)
        self._tab_calib(nb)

        self._build_terminal(paned)
        self.after(250, lambda: self._init_sash(paned))

        self.status = ttk.Label(self, text="Not connected", anchor="w",
                                relief="sunken", padding=4)
        self.status.pack(fill="x", side="bottom")

    def _init_sash(self, paned, tries=0):
        """Give the control tabs ~2/3 of the width; the terminal takes the rest."""
        w = paned.winfo_width()
        if w < 400:                       # not laid out yet - try again shortly
            if tries < 20:
                self.after(150, lambda: self._init_sash(paned, tries + 1))
            return
        try:
            paned.sashpos(0, int(w * 0.66))
        except tk.TclError:
            pass

    def _build_connection_bar(self):
        bar = ttk.LabelFrame(self, text="MAVProxy connection", padding=6)
        bar.pack(fill="x", padx=6, pady=6)

        ttk.Label(bar, text="Master:").grid(row=0, column=0, sticky="w")
        # the ACM number changes between boards / replugs, so prefer the
        # stable /dev/serial/by-id name of an ArduPilot board when one is there
        found = sorted(glob.glob("/dev/serial/by-id/*ArduPilot*"))
        self.master_var = tk.StringVar(value=found[0] if found else "/dev/ttyACM0")
        ttk.Combobox(bar, textvariable=self.master_var, width=26, values=found + [
            "/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "udpin:0.0.0.0:14550",
            "udpin:0.0.0.0:14770", "tcp:127.0.0.1:5760"]).grid(row=0, column=1, padx=4)

        ttk.Label(bar, text="Baud:").grid(row=0, column=2, sticky="w")
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(bar, textvariable=self.baud_var, width=8,
                     values=["57600", "115200", "921600"]).grid(row=0, column=3, padx=4)

        ttk.Label(bar, text="Extra args:").grid(row=0, column=4, sticky="w")
        self.extra_var = tk.StringVar(value="")
        ttk.Entry(bar, textvariable=self.extra_var, width=30).grid(row=0, column=5, padx=4)

        self.mode_var = tk.StringVar(value="embedded")
        mf = ttk.Frame(bar)
        mf.grid(row=1, column=0, columnspan=6, sticky="w", pady=(6, 0))
        ttk.Radiobutton(mf, text="Embedded terminal", value="embedded",
                        variable=self.mode_var).pack(side="left")
        ttk.Radiobutton(mf, text="External terminal (tmux)", value="tmux",
                        variable=self.mode_var).pack(side="left", padx=10)
        ttk.Label(mf, text="e.g. extra args: --out udp:127.0.0.1:14551 (for QGC)",
                  style="Hint.TLabel").pack(side="left", padx=10)

        ttk.Button(bar, text="Launch MAVProxy", command=self.launch).grid(
            row=0, column=6, padx=4)
        ttk.Button(bar, text="Stop", command=self.stop_backend).grid(
            row=1, column=6, padx=4, pady=(6, 0))

        self._big_button(bar, "E-STOP", "#c0392b", self.estop, width=10).grid(
            row=0, column=7, rowspan=2, padx=(16, 0))
        bar.columnconfigure(5, weight=1)

    def _build_terminal(self, paned):
        frame = ttk.Frame(paned)
        paned.add(frame, weight=2)

        head = ttk.Frame(frame)
        head.pack(fill="x")
        ttk.Label(head, text="MAVProxy terminal", style="Title.TLabel").pack(side="left")
        ttk.Button(head, text="Clear", command=lambda: self.term.delete("1.0", "end")
                   ).pack(side="right")
        self.hide_rc = tk.BooleanVar(value=True)
        ttk.Checkbutton(head, text="Hide rc echo", variable=self.hide_rc
                        ).pack(side="right", padx=8)

        tf = ttk.Frame(frame)
        tf.pack(fill="both", expand=True)
        self.term = tk.Text(tf, bg="#0d1117", fg="#c9d1d9", insertbackground="white",
                            font=("DejaVu Sans Mono", 10), wrap="word")
        sb = ttk.Scrollbar(tf, command=self.term.yview)
        self.term.configure(yscrollcommand=sb.set)
        self.term.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.term.tag_configure("gui", foreground="#58a6ff")

        cf = ttk.Frame(frame)
        cf.pack(fill="x", pady=(4, 0))
        ttk.Label(cf, text="Command:").pack(side="left")
        self.cmd_entry = ttk.Entry(cf)
        self.cmd_entry.pack(side="left", fill="x", expand=True, padx=4)
        self.cmd_entry.bind("<Return>", self._send_entry)
        self.cmd_entry.bind("<Up>", lambda e: self._history(-1))
        self.cmd_entry.bind("<Down>", lambda e: self._history(+1))
        ttk.Button(cf, text="Send", command=self._send_entry).pack(side="left")

    # ======================================================================
    # Navigation tab - HUD + motion pad + heading hold
    # ======================================================================
    def _tab_nav(self, nb):
        sf = ScrollFrame(nb)
        nb.add(sf, text="Navigation")
        t = sf.body

        top = ttk.Frame(t)
        top.pack(fill="x")
        self.hud = ArduHUD(top, on_heading=self._set_target,
                           on_depth=self._set_depth_target)
        self.hud.pack(side="left")

        info = ttk.Frame(top, padding=(12, 0))
        info.pack(side="left", anchor="n")
        self.tl = {}
        for i, key in enumerate(("Heading", "Target hdg", "Hdg error", "Roll",
                                 "Pitch", "Depth (m)", "Target depth", "Depth err",
                                 "Pressure", "Mode", "Armed", "Telemetry")):
            ttk.Label(info, text=key + ":").grid(row=i, column=0, sticky="w", pady=1)
            lbl = ttk.Label(info, text="-", font=("DejaVu Sans Mono", 10, "bold"))
            lbl.grid(row=i, column=1, sticky="w", padx=6)
            self.tl[key] = lbl
        ttk.Label(info, style="Hint.TLabel", justify="left",
                  text="Click the compass to set a\ntarget heading, the depth\n"
                       "tape to set a target depth."
                  ).grid(row=13, column=0, columnspan=2, sticky="w", pady=(8, 0))

        # ---- motion pad ----
        pad = ttk.LabelFrame(t, text="Motion pad  -  hold a button (or the arrow keys)",
                             padding=6)
        pad.pack(fill="x", pady=(8, 0))

        dpad = ttk.Frame(pad)
        dpad.grid(row=0, column=0, padx=(4, 18))
        self._pad_btn(dpad, "▲\nUP", "up", "#2980b9").grid(row=0, column=1, padx=2, pady=2)
        self._pad_btn(dpad, "◀\nLEFT", "left", "#2980b9").grid(row=1, column=0, padx=2)
        tk.Button(dpad, text="■\nSTOP", command=self.neutral_all, bg="#7f8c8d",
                  fg="white", font=("Helvetica", 10, "bold"), width=6, height=2
                  ).grid(row=1, column=1, padx=2)
        self._pad_btn(dpad, "▶\nRIGHT", "right", "#2980b9").grid(row=1, column=2, padx=2)
        self._pad_btn(dpad, "▼\nDOWN", "down", "#2980b9").grid(row=2, column=1, padx=2, pady=2)

        tf = ttk.Frame(pad)
        tf.grid(row=0, column=1, sticky="n")
        self._pad_btn(tf, "FWD", "fwd", "#16a085", w=8, h=1).grid(row=0, column=0, pady=2)
        self._pad_btn(tf, "BACK", "back", "#16a085", w=8, h=1).grid(row=1, column=0, pady=2)

        opt = ttk.Frame(pad)
        opt.grid(row=0, column=2, sticky="nw", padx=12)
        self.lr_mode = tk.StringVar(value="yaw")
        ttk.Label(opt, text="LEFT / RIGHT controls:").grid(row=0, column=0,
                                                           columnspan=2, sticky="w")
        ttk.Radiobutton(opt, text="Yaw - turn (rc 4)", value="yaw",
                        variable=self.lr_mode).grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Radiobutton(opt, text="Lateral - strafe (rc 6)", value="lat",
                        variable=self.lr_mode).grid(row=2, column=0, columnspan=2, sticky="w")

        self.pad_gain = tk.IntVar(value=200)
        ttk.Label(opt, text="Pad thrust (PWM offset):").grid(row=3, column=0,
                                                             sticky="w", pady=(6, 0))
        ttk.Spinbox(opt, from_=25, to=400, increment=25, width=6,
                    textvariable=self.pad_gain).grid(row=3, column=1, sticky="w",
                                                     pady=(6, 0))
        self.depth_step = tk.DoubleVar(value=0.10)
        ttk.Label(opt, text="UP/DOWN step while holding (m):").grid(row=4, column=0, sticky="w")
        ttk.Spinbox(opt, from_=0.02, to=1.0, increment=0.02, width=6,
                    textvariable=self.depth_step).grid(row=4, column=1, sticky="w")
        self.hdg_step = tk.IntVar(value=15)
        ttk.Label(opt, text="LEFT/RIGHT step while holding (deg):").grid(row=5, column=0, sticky="w")
        ttk.Spinbox(opt, from_=1, to=90, increment=5, width=6,
                    textvariable=self.hdg_step).grid(row=5, column=1, sticky="w")
        self.arrow_keys = tk.BooleanVar(value=True)
        ttk.Checkbutton(opt, text="Arrow keys drive the pad",
                        variable=self.arrow_keys).grid(row=6, column=0, columnspan=2,
                                                       sticky="w", pady=(4, 0))
        ttk.Label(opt, style="Hint.TLabel", wraplength=330, justify="left",
                  text="While a hold is active, UP/DOWN and LEFT/RIGHT re-trim the "
                       "target instead of giving raw thrust."
                  ).grid(row=7, column=0, columnspan=2, sticky="w", pady=(2, 0))

        # ---- station keeping ----
        sk = ttk.Frame(pad)
        sk.grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 0))
        self._big_button(sk, "HOLD POSITION\n(depth + heading)", "#8e44ad",
                         self._hold_position, width=20).pack(side="left", padx=3)
        self._big_button(sk, "RELEASE HOLD", "#7f8c8d", self._release_hold,
                         width=14).pack(side="left", padx=3)
        self.hold_status = ttk.Label(sk, text="Holds idle", style="Hint.TLabel")
        self.hold_status.pack(side="left", padx=10)

        # ---- heading controller ----
        cf = ttk.LabelFrame(t, text="Heading hold (sends `rc 4 <pwm>`)", padding=6)
        cf.pack(fill="x", pady=8)

        row = ttk.Frame(cf)
        row.grid(row=0, column=0, columnspan=6, sticky="w")
        ttk.Label(row, text="Target:").pack(side="left")
        self.tgt_var = tk.IntVar(value=0)
        ttk.Spinbox(row, from_=0, to=359, textvariable=self.tgt_var, width=5,
                    wrap=True).pack(side="left", padx=3)
        ttk.Button(row, text="Set", width=5,
                   command=lambda: self._set_target(self.tgt_var.get())).pack(side="left")
        ttk.Button(row, text="Use current", command=self._target_current
                   ).pack(side="left", padx=3)
        for lab, deg in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
            ttk.Button(row, text=lab, width=3,
                       command=lambda d=deg: self._set_target(d)).pack(side="left", padx=1)
        ttk.Label(row, text="  turn:").pack(side="left")
        for d in (-90, -45, -10, 10, 45, 90):
            ttk.Button(row, text=f"{d:+d}°", width=5,
                       command=lambda d=d: self._turn_relative(d)).pack(side="left", padx=1)

        self.hc_kp = tk.DoubleVar(value=4.0)
        self.hc_max = tk.IntVar(value=200)
        self.hc_min = tk.IntVar(value=40)
        self.hc_tol = tk.DoubleVar(value=3.0)
        gains = ttk.Frame(cf)
        gains.grid(row=1, column=0, columnspan=6, sticky="w", pady=(6, 0))
        for lab, var, lo, hi, inc in (("Kp (PWM/deg)", self.hc_kp, 0.5, 20, 0.5),
                                      ("Max offset", self.hc_max, 25, 400, 25),
                                      ("Min offset", self.hc_min, 0, 150, 5),
                                      ("Tolerance (deg)", self.hc_tol, 0.5, 20, 0.5)):
            ttk.Label(gains, text=lab).pack(side="left")
            ttk.Spinbox(gains, from_=lo, to=hi, increment=inc, textvariable=var,
                        width=6).pack(side="left", padx=(2, 12))

        self.hc_mode = tk.StringVar(value="hold")
        bf = ttk.Frame(cf)
        bf.grid(row=2, column=0, columnspan=6, sticky="w", pady=(6, 0))
        self._big_button(bf, "GO TO HEADING", "#27ae60", self._start_heading,
                         width=14).pack(side="left", padx=3)
        self._big_button(bf, "STOP", "#7f8c8d",
                         lambda: self._stop_heading("stopped by user"),
                         width=8).pack(side="left", padx=3)
        tk.Button(bf, text="Autopilot yaw\n(setyaw, GUIDED)",
                  command=self._autopilot_yaw).pack(side="left", padx=3)
        mr = ttk.Frame(bf)
        mr.pack(side="left", padx=10)
        ttk.Radiobutton(mr, text="Turn, then let ArduSub hold heading", value="release",
                        variable=self.hc_mode).pack(anchor="w")
        ttk.Radiobutton(mr, text="Continuous hold (GUI keeps correcting)", value="hold",
                        variable=self.hc_mode).pack(anchor="w")
        self.hc_status = ttk.Label(cf, text="Idle", style="Hint.TLabel")
        self.hc_status.grid(row=3, column=0, columnspan=6, sticky="w", pady=(2, 0))

        # ---- yaw lock ----
        yf = ttk.LabelFrame(t, text="Yaw lock - keep facing the same way "
                                    "(sends `rc 4 <pwm>`)", padding=6)
        yf.pack(fill="x", pady=(0, 8))
        self.yl_enabled = tk.BooleanVar(value=False)
        top = ttk.Frame(yf)
        top.grid(row=0, column=0, columnspan=8, sticky="w")
        ttk.Checkbutton(top, text="Enable yaw lock (armed, STABILIZE / ALT_HOLD)",
                        variable=self.yl_enabled,
                        command=lambda: self._yaw_lock_release(
                            "enabled" if self.yl_enabled.get() else "disabled")
                        ).pack(side="left")
        ttk.Button(top, text="Re-lock here",
                   command=lambda: self._yaw_lock_release("re-lock", wait=0.0)
                   ).pack(side="left", padx=8)
        ttk.Label(yf, style="Hint.TLabel", wraplength=640, justify="left",
                  text="Locks the heading the vehicle is facing when it is armed in "
                       "STABILIZE / ALT_HOLD (e.g. 250°) - not North - and steers back "
                       "to it if the vehicle turns, e.g. while driving forward. Your own "
                       "yaw input releases the lock; 0.6 s after you let go it locks "
                       "the new heading. Paused while Heading hold is running."
                  ).grid(row=1, column=0, columnspan=8, sticky="w", pady=(2, 4))
        self.yl_kp = tk.DoubleVar(value=3.0)
        self.yl_ki = tk.DoubleVar(value=0.5)
        self.yl_kd = tk.DoubleVar(value=1.0)
        self.yl_imax = tk.IntVar(value=60)
        self.yl_max = tk.IntVar(value=150)
        self.yl_min = tk.IntVar(value=45)
        self.yl_tol = tk.DoubleVar(value=1.5)
        self._yaw_lock_gain_boxes(yf, row=2)
        self.yl_status = ttk.Label(yf, text="Idle", style="Hint.TLabel")
        self.yl_status.grid(row=4, column=0, columnspan=8, sticky="w", pady=(4, 0))

    YAW_LOCK_GAINS = (("Kp (PWM/deg)", "yl_kp", 0.0, 30.0, 0.5),
                      ("Ki (PWM/deg/s)", "yl_ki", 0.0, 10.0, 0.1),
                      ("Kd (PWM per deg/s)", "yl_kd", 0.0, 20.0, 0.1),
                      ("I limit (PWM)", "yl_imax", 0, 300, 5),
                      ("Max offset (PWM)", "yl_max", 25, 400, 25),
                      ("Min offset (PWM)", "yl_min", 0, 150, 5),
                      ("Tolerance (deg)", "yl_tol", 0.0, 20.0, 0.5))

    def _yaw_lock_gain_boxes(self, parent, row):
        """Yaw lock gain spinboxes, 4 per line; the same variables everywhere."""
        for i, (lab, attr, lo, hi, inc) in enumerate(self.YAW_LOCK_GAINS):
            r, c = row + i // 4, (i % 4) * 2
            ttk.Label(parent, text=lab).grid(row=r, column=c, sticky="w", pady=1)
            ttk.Spinbox(parent, from_=lo, to=hi, increment=inc,
                        textvariable=getattr(self, attr), width=6
                        ).grid(row=r, column=c + 1, sticky="w", padx=(4, 14), pady=1)

    def _pad_btn(self, parent, text, action, color, w=6, h=2):
        b = tk.Button(parent, text=text, bg=color, fg="white", activebackground=color,
                      font=("Helvetica", 10, "bold"), width=w, height=h,
                      relief="raised", bd=2)
        b.bind("<ButtonPress-1>", lambda e, a=action: self._pad_press(a))
        b.bind("<ButtonRelease-1>", lambda e, a=action: self._pad_release(a))
        return b

    # ======================================================================
    # Custom flight-controller monitor - commanded DOF, attitude and outputs
    # ======================================================================
    def _tab_fc_monitor(self, nb):
        sf = ScrollFrame(nb)
        nb.add(sf, text="FC Monitor")
        t = sf.body

        ttk.Label(t, text="CUSTOM FLIGHT CONTROLLER - LIVE MONITOR",
                  style="Title.TLabel").pack(anchor="w")
        ttk.Label(t, style="Hint.TLabel", wraplength=950, justify="left",
                  text=("Read-only MAVLink feedback from the Pixhawk/ArduSub controller. "
                        "Movement bars show this GUI's six RC override commands; output "
                        "values come from SERVO_OUTPUT_RAW. Yaw drift is estimated from "
                        "the five-second heading trend while all six GUI axes are neutral. "
                        "It includes real vehicle rotation and compass effects, so it is "
                        "not an isolated measurement of IMU gyro bias.")
                  ).pack(anchor="w", pady=(2, 10))

        upper = ttk.Frame(t)
        upper.pack(fill="x")

        attitude = ttk.LabelFrame(upper, text="Measured attitude / yaw stability", padding=8)
        attitude.pack(side="left", fill="both", expand=True, padx=(0, 6))
        self.fc_value_labels = {}
        attitude_rows = (
            ("Heading", "Heading"), ("Roll", "Roll"), ("Pitch", "Pitch"),
            ("Roll rate", "Roll rate"), ("Pitch rate", "Pitch rate"),
            ("Gyro yaw rate", "Gyro yaw rate"),
            ("Heading rate (5 s fit)", "Heading rate"),
            ("Yaw drift (neutral)", "Yaw drift"),
            ("Heading fit RMS", "Fit RMS"),
            ("Flight mode / frame", "Mode / frame"),
            ("ATTITUDE telemetry", "ATTITUDE rate"),
        )
        for row, (key, label) in enumerate(attitude_rows):
            ttk.Label(attitude, text=key + ":").grid(row=row, column=0, sticky="w", pady=2)
            value = ttk.Label(attitude, text="--", font=("DejaVu Sans Mono", 10, "bold"))
            value.grid(row=row, column=1, sticky="w", padx=(10, 4), pady=2)
            self.fc_value_labels[label] = value

        movement = ttk.LabelFrame(upper, text="Commanded 6-DOF movement", padding=8)
        movement.pack(side="left", fill="both", expand=True, padx=(6, 0))
        ttk.Label(movement, text="Negative  ←  neutral  →  Positive",
                  style="Hint.TLabel").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 5))
        self.fc_move_widgets = {}
        move_axes = (
            ("Surge / Forward", CH_FWD), ("Sway / Right", CH_LAT),
            ("Heave / Up", CH_HEAVE), ("Yaw / Right", CH_YAW),
            ("Roll / Right", CH_ROLL), ("Pitch / Nose up", CH_PITCH),
        )
        for row, (label, channel) in enumerate(move_axes, start=1):
            ttk.Label(movement, text=label, width=19).grid(row=row, column=0, sticky="w", pady=3)
            bar = tk.Canvas(movement, width=230, height=20, bg="#e8edf2",
                            highlightthickness=1, highlightbackground="#b8c2cc")
            bar.grid(row=row, column=1, padx=5, sticky="ew")
            val = ttk.Label(movement, text="0%  (1500)", width=14,
                            font=("DejaVu Sans Mono", 9, "bold"))
            val.grid(row=row, column=2, sticky="e", padx=(4, 0))
            self.fc_move_widgets[channel] = (bar, val)
        movement.columnconfigure(1, weight=1)

        outputs = ttk.LabelFrame(t, text="Flight-controller servo / ESC output feedback (PWM µs)", padding=8)
        outputs.pack(fill="x", pady=(10, 0))
        ttk.Label(outputs, style="Hint.TLabel",
                  text="OUT1..OUT8 are physical output channels, not guaranteed thruster names. "
                       "Confirm SERVOx_FUNCTION / MOT_* mapping on your Pixhawk.").grid(
                           row=0, column=0, columnspan=8, sticky="w", pady=(0, 5))
        self.fc_motor_labels = []
        for i in range(8):
            cell = ttk.Frame(outputs, padding=(4, 3))
            cell.grid(row=1 + i // 4, column=i % 4, sticky="ew", padx=4)
            ttk.Label(cell, text=f"OUT{i + 1}").pack(side="left")
            value = ttk.Label(cell, text="waiting", width=9,
                              font=("DejaVu Sans Mono", 10, "bold"))
            value.pack(side="left", padx=(8, 0))
            self.fc_motor_labels.append(value)
            outputs.columnconfigure(i % 4, weight=1)

        self.fc_monitor_status = ttk.Label(t, text="Waiting for MAVLink telemetry...",
                                           style="Hint.TLabel")
        self.fc_monitor_status.pack(anchor="w", pady=(8, 0))

    def _fc_inputs_neutral(self):
        """True when all six RC override values from this GUI are centred."""
        channels = (CH_PITCH, CH_ROLL, CH_HEAVE, CH_YAW, CH_FWD, CH_LAT)
        try:
            return all(ch in self.axis_vars and
                       abs(int(self.axis_vars[ch].get()) - 1500) <= 20
                       for ch in channels)
        except (tk.TclError, ValueError):
            return False

    @staticmethod
    def _fc_draw_signed_bar(canvas, normalized):
        """Draw a centre-zero bar: left is negative, right is positive."""
        canvas.delete("all")
        width = max(120, canvas.winfo_width())
        height = max(18, canvas.winfo_height())
        mid = width / 2.0
        half = width / 2.0 - 5
        canvas.create_rectangle(3, 3, width - 3, height - 3, outline="#b8c2cc", fill="#f5f7fa")
        canvas.create_line(mid, 2, mid, height - 2, fill="#273746", width=2)
        length = abs(normalized) * half
        if normalized >= 0:
            canvas.create_rectangle(mid, 5, mid + length, height - 5,
                                    outline="", fill="#239b56")
        else:
            canvas.create_rectangle(mid - length, 5, mid, height - 5,
                                    outline="", fill="#2874a6")

    def _update_fc_monitor(self, s, raw_hdg):
        """Refresh command vectors, measured attitude, yaw trend and ESC feedback."""
        if not hasattr(self, "fc_value_labels"):
            return
        if not s or raw_hdg is None:
            self._fc_neutral_since = None
            for label in self.fc_value_labels.values():
                label.configure(text="NO TELEMETRY", foreground="#c0392b")
            for bar, value in self.fc_move_widgets.values():
                self._fc_draw_signed_bar(bar, 0.0)
                value.configure(text="--")
            for label in self.fc_motor_labels:
                label.configure(text="waiting", foreground="#c0392b")
            self.fc_monitor_status.configure(text="MAVLink ATTITUDE is stale or disconnected.",
                                             foreground="#c0392b")
            return

        def put(name, text, color=""):
            self.fc_value_labels[name].configure(text=text, foreground=color)

        put("Heading", f"{s['heading'] % 360.0:7.2f}°")
        put("Roll", f"{s['roll']:+7.2f}°")
        put("Pitch", f"{s['pitch']:+7.2f}°")
        put("Roll rate", "--" if s.get("p") is None else f"{s['p']:+7.3f}°/s")
        put("Pitch rate", "--" if s.get("q") is None else f"{s['q']:+7.3f}°/s")
        put("Gyro yaw rate", "--" if s.get("r") is None else f"{s['r']:+7.3f}°/s")

        heading_rate = s.get("heading_rate_est")
        fit_span = float(s.get("heading_rate_span", 0.0) or 0.0)
        fit_rms = s.get("heading_rate_rms")
        if heading_rate is None or fit_span < 3.5:
            put("Heading rate", f"collecting ({fit_span:.1f}/5.0 s)", "#b9770e")
            put("Fit RMS", "--")
            put("Yaw drift", "collecting", "#b9770e")
        else:
            put("Heading rate", f"{heading_rate:+.4f}°/s")
            put("Fit RMS", "--" if fit_rms is None else f"{fit_rms:.3f}°")
            neutral = self._fc_inputs_neutral()
            now_mono = time.monotonic()
            if neutral:
                if self._fc_neutral_since is None:
                    self._fc_neutral_since = now_mono
                neutral_s = now_mono - self._fc_neutral_since
                if neutral_s >= 5.0:
                    drift_min = heading_rate * 60.0
                    put("Yaw drift", f"{drift_min:+.2f}°/min",
                        "#c0392b" if abs(drift_min) > 2.0 else "#1e8449")
                else:
                    put("Yaw drift", f"wait neutral {neutral_s:.1f}/5.0 s", "#b9770e")
            else:
                self._fc_neutral_since = None
                put("Yaw drift", "not measured: GUI axes active", "#b9770e")

        frame = s.get("frame") or "unknown frame"
        put("Mode / frame", f"{s.get('mode', '-')} / {frame}")
        att_age = max(0.0, time.time() - s.get("att_t", 0.0))
        put("ATTITUDE rate", f"{s.get('att_hz', 0.0):.1f} Hz | age {att_age:.2f}s")

        # The bars reflect the six RC override setpoints currently selected in this GUI.
        for channel, (bar, value) in self.fc_move_widgets.items():
            var = self.axis_vars.get(channel)
            pwm = int(var.get()) if var is not None else 1500
            norm = clamp((pwm - 1500) / 400.0, -1.0, 1.0)
            self._fc_draw_signed_bar(bar, norm)
            value.configure(text=f"{norm * 100:+.0f}% ({pwm})")

        servo_age = time.time() - s.get("servo_t", 0.0) if s.get("servo_t") else 999.0
        servo_values = s.get("servo_pwm", [])
        for i, label in enumerate(self.fc_motor_labels):
            pwm = servo_values[i] if i < len(servo_values) else None
            if servo_age <= 1.5 and pwm is not None:
                label.configure(text=(f"{pwm} µs" if pwm else "0 / off"), foreground="")
            else:
                label.configure(text="no data", foreground="#c0392b")

        neutral = self._fc_inputs_neutral()
        neutral_s = (time.monotonic() - self._fc_neutral_since
                     if neutral and self._fc_neutral_since is not None else 0.0)
        note = (f"RC commands neutral for {neutral_s:.1f} s - yaw drift is the five-second "
                "heading slope; it includes physical vehicle rotation and magnetic effects."
                if neutral else
                "RC commands active - yaw drift display is suppressed; centre all six GUI axes to measure neutral heading trend.")
        self.fc_monitor_status.configure(
            text=f"MAVLink: {s.get('att_hz', 0.0):.1f} Hz | "
                 f"ESC feedback age: {servo_age:.2f} s | {note}",
            foreground="#1e8449" if servo_age <= 1.5 else "#b9770e")

    # ======================================================================
    # Depth / pressure tab
    # ======================================================================
    def _tab_depth(self, nb):
        sf = ScrollFrame(nb)
        nb.add(sf, text="Depth / Pressure")
        t = sf.body

        # ---- sensor ----
        sf = ttk.LabelFrame(t, text="Pressure sensor", padding=6)
        sf.pack(fill="x")

        self.press_src = tk.StringVar(value="p2")
        src = ttk.Frame(sf)
        src.grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(src, text="Depth source:").pack(side="left")
        for lab, val in (("Bar30 (PRESSURE2)", "p2"),
                         ("Baro (PRESSURE)", "p1"),
                         ("Autopilot (VFR_HUD)", "ap")):
            ttk.Radiobutton(src, text=lab, value=val, variable=self.press_src,
                            command=self._on_press_src).pack(side="left", padx=6)

        self.pl = {}
        grid = ttk.Frame(sf)
        grid.grid(row=1, column=0, columnspan=4, sticky="w", pady=(6, 0))
        rows = (("press_abs", "Absolute pressure"), ("press_diff", "Differential"),
                ("temp", "Temperature (°C)"), ("rate", "Message rate"),
                ("gauge", "Gauge (abs - surface)"), ("depth", "Raw depth (m)"),
                ("filtered", "Filtered depth (m)"))
        for i, (key, lab) in enumerate(rows):
            r, c = i % 3, (i // 3) * 2
            ttk.Label(grid, text=lab + ":").grid(row=r, column=c, sticky="w", pady=1)
            l = ttk.Label(grid, text="-", font=("DejaVu Sans Mono", 10, "bold"))
            l.grid(row=r, column=c + 1, sticky="w", padx=(6, 24))
            self.pl[key] = l

        cal = ttk.Frame(sf)
        cal.grid(row=2, column=0, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Label(cal, text="Surface baseline:").pack(side="left")
        self.base_lbl = ttk.Label(cal, text="not set",
                                  font=("DejaVu Sans Mono", 10, "bold"))
        self.base_lbl.pack(side="left", padx=6)
        self._big_button(cal, "ZERO AT SURFACE", "#2980b9", self._zero_surface,
                         width=16).pack(side="left", padx=6)
        ttk.Button(cal, text="Clear", command=self._clear_surface).pack(side="left")

        sc = ttk.Frame(sf)
        sc.grid(row=3, column=0, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Label(sc, text="Pressure units per metre:").grid(row=0, column=0, sticky="w")
        self.mbar_per_m = tk.DoubleVar(value=98.07)
        ttk.Spinbox(sc, from_=0.5, to=5000, increment=0.5, width=9,
                    textvariable=self.mbar_per_m).grid(row=0, column=1, sticky="w", padx=4)
        ttk.Label(sc, text="   Smoothing (0 = raw, 0.9 = heavy):").grid(
            row=0, column=2, sticky="w")
        self.depth_sm = tk.DoubleVar(value=0.8)
        ttk.Spinbox(sc, from_=0.0, to=0.95, increment=0.05, width=6,
                    textvariable=self.depth_sm).grid(row=0, column=3, sticky="w",
                                                     padx=4)
        pf = ttk.Frame(sc)
        pf.grid(row=1, column=0, columnspan=4, sticky="w", pady=(4, 0))
        for lab, val in DEPTH_SCALES:
            ttk.Button(pf, text=lab, command=lambda v=val: self.mbar_per_m.set(v)
                       ).pack(side="left", padx=2)
        ttk.Label(sf, style="Hint.TLabel", wraplength=640, justify="left",
                  text="Depth = (press_abs - surface baseline) / units-per-metre, "
                       "positive downwards. Zero the baseline with the vehicle "
                       "floating at the surface. If the reading is 40x off, your "
                       "sensor reports scaled units - use the raw-units preset or "
                       "type your own factor. Smoothing low-passes the depth used "
                       "by the HUD, the readouts and the hold PID - raise it if the "
                       "reading is noisy, lower it if the hold feels sluggish."
                  ).grid(row=4, column=0, columnspan=4, sticky="w", pady=(6, 0))

        # ---- depth hold (simple: RESET + type a depth) ----
        hf = ttk.LabelFrame(t, text="Depth hold", padding=6)
        hf.pack(fill="x", pady=10)

        r0 = ttk.Frame(hf)
        r0.grid(row=0, column=0, sticky="w")
        self._big_button(r0, "RESET", "#2980b9", self._depth_reset,
                         width=10).pack(side="left", padx=3)
        ttk.Label(r0, text="Depth (m):").pack(side="left", padx=(14, 4))
        self.dh_target = tk.DoubleVar(value=0.50)          # the depth being held
        self.dh_target_text = tk.StringVar(value="0.50")   # what is typed in the box
        entry = ttk.Entry(r0, textvariable=self.dh_target_text, width=7,
                          font=("DejaVu Sans Mono", 12, "bold"), justify="center")
        entry.pack(side="left", padx=3)
        entry.bind("<Return>", lambda e: self._start_depth())
        self._big_button(r0, "HOLD DEPTH", "#27ae60", self._start_depth,
                         width=12).pack(side="left", padx=(10, 3))
        self._big_button(r0, "STOP", "#7f8c8d",
                         lambda: self._stop_depth("stopped by user"),
                         width=8).pack(side="left", padx=3)

        ttk.Label(hf, style="Hint.TLabel", wraplength=640, justify="left",
                  text="1. Hold the depth sensor at the water surface and press RESET "
                       "(depth becomes 0.00 m, any hold stops).   2. Type the depth "
                       "(positive = below the surface).   3. HOLD DEPTH or Enter.  "
                       "Typing a new depth + Enter while holding moves the target.  "
                       "Gains: PID tab -> GUI hold controllers."
                  ).grid(row=1, column=0, sticky="w", pady=(6, 0))

        # Gains stay tunable on the PID tab (mirrored there), not on this panel.
        kp, ki, kd, mx, hover, tol = DH_DEFAULTS
        self.dh_kp = tk.DoubleVar(value=kp)
        self.dh_ki = tk.DoubleVar(value=ki)
        self.dh_kd = tk.DoubleVar(value=kd)
        self.dh_max = tk.IntVar(value=mx)
        self.dh_hover = tk.IntVar(value=hover)
        self.dh_tol = tk.DoubleVar(value=tol)
        self.dh_learned = 0.0        # I term from the last hold (buoyancy) - next hold starts there

        self.dh_status = ttk.Label(hf, text="Idle", style="Hint.TLabel")
        self.dh_status.grid(row=2, column=0, sticky="w", pady=(4, 0))

        self.trace = DepthTrace(t)
        self.trace.pack(anchor="w", pady=(4, 0))

    # ======================================================================
    # Camera tab - live view from a USB camera or a network stream
    # ======================================================================
    def _tab_camera(self, nb):
        t = ttk.Frame(nb, padding=8)
        nb.add(t, text="Camera")

        bar = ttk.Frame(t)
        bar.pack(fill="x")
        ttk.Label(bar, text="Source:").pack(side="left")
        self.cam_src = tk.StringVar(value=CAMERA_SOURCES[0])
        box = ttk.Combobox(bar, textvariable=self.cam_src, width=30,
                           values=CAMERA_SOURCES)
        box.pack(side="left", padx=4)
        self.cam_src_box = str(box)
        ttk.Label(bar, text="Size:").pack(side="left", padx=(8, 0))
        self.cam_size = tk.StringVar(value="auto")
        ttk.Combobox(bar, textvariable=self.cam_size, width=10,
                     values=["auto", "320x240", "640x480", "800x600", "1280x720"]
                     ).pack(side="left", padx=4)
        ttk.Label(bar, text="Rotate:").pack(side="left", padx=(8, 0))
        self.cam_rot = tk.IntVar(value=0)
        ttk.Combobox(bar, textvariable=self.cam_rot, width=5, state="readonly",
                     values=[0, 90, 180, 270]).pack(side="left", padx=4)

        bar1 = ttk.Frame(t)
        bar1.pack(fill="x", pady=(4, 0))
        ttk.Label(bar1, text="RealSense view:").pack(side="left")
        self.cam_view = tk.StringVar(value="color")
        ttk.Combobox(bar1, textvariable=self.cam_view, width=12, state="readonly",
                     values=list(RealSenseStream.VIEWS)).pack(side="left", padx=4)
        ttk.Button(bar1, text="Scan for cameras", command=self._cam_scan
                   ).pack(side="left", padx=8)
        self.cam_dev = ttk.Label(bar1, text="", style="Hint.TLabel")
        self.cam_dev.pack(side="left", padx=4)

        bar2 = ttk.Frame(t)
        bar2.pack(fill="x", pady=(6, 0))
        self.cam_btn = self._big_button(bar2, "START CAMERA", "#27ae60",
                                        self._cam_start, width=14)
        self.cam_btn.pack(side="left", padx=3)
        self._big_button(bar2, "STOP", "#7f8c8d", self._cam_stop,
                         width=8).pack(side="left", padx=3)
        ttk.Button(bar2, text="Snapshot", command=self._cam_snapshot
                   ).pack(side="left", padx=3)
        ttk.Button(bar2, text="Pop out window", command=self._cam_popout
                   ).pack(side="left", padx=3)
        self.cam_overlay = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar2, text="Telemetry overlay", variable=self.cam_overlay
                        ).pack(side="left", padx=10)

        self.cam_status = ttk.Label(t, text="Stopped", style="Hint.TLabel")
        self.cam_status.pack(anchor="w", pady=(4, 0))

        self.cam_holder = tk.Frame(t, bg="#0b0f14", height=380)
        self.cam_holder.pack(fill="both", expand=True, pady=(4, 0))
        self.cam_holder.pack_propagate(False)
        self.cam_label = tk.Label(self.cam_holder, bg="#0b0f14", fg="#8b949e",
                                  font=("DejaVu Sans Mono", 10),
                                  text="Camera stopped")
        self.cam_label.pack(fill="both", expand=True)

        if not HAVE_RS:
            self.cam_dev.configure(text="pyrealsense2 not installed",
                                   foreground="#c0392b")
        if not HAVE_CV2 or not HAVE_PIL:
            missing = " and ".join(n for n, ok in (("opencv-python", HAVE_CV2),
                                                   ("pillow", HAVE_PIL)) if not ok)
            self.cam_btn.configure(state="disabled")
            self.cam_status.configure(
                text=f"{missing} not installed - run:  pip install opencv-python pillow",
                foreground="#c0392b")
            self.cam_label.configure(text=f"{missing} missing")

        ttk.Label(t, style="Hint.TLabel", justify="left", wraplength=640,
                  text="RealSense: use the 'realsense' source (or realsense:<serial> "
                       "for a specific camera) - press Scan to list them. A RealSense "
                       "has no single port: its depth/IR /dev/video nodes cannot be "
                       "opened as a webcam, so 0 or /dev/video0 shows nothing. The "
                       "view selector picks colour, colorized depth, both side by "
                       "side, or infrared.\n"
                       "Plain USB camera: 0 or /dev/video0.  Network video: a udp:// "
                       "or rtsp:// URL (this OpenCV build has FFMPEG but no "
                       "GStreamer, so gst-launch pipelines do not work).  Snapshots "
                       "are written next to this script in snapshots/."
                  ).pack(anchor="w", pady=(6, 0))

    # ---------- camera control ----------
    def _cam_start(self):
        if not HAVE_CV2 or not HAVE_PIL:
            return
        self._cam_stop()
        src = self.cam_src.get().strip()
        if not src:
            return
        w = h = 0
        if "x" in self.cam_size.get():
            try:
                w, h = (int(v) for v in self.cam_size.get().lower().split("x"))
            except ValueError:
                w = h = 0

        if src.lower().startswith("realsense"):
            if not HAVE_RS:
                messagebox.showwarning(
                    "RealSense",
                    "pyrealsense2 is not installed.\n\npip install pyrealsense2")
                return
            serial = src.split(":", 1)[1].strip() if ":" in src else ""
            self.cam = RealSenseStream(self._log, view=self.cam_view.get(),
                                       width=w or 640, height=h or 480,
                                       serial=serial)
        else:
            self.cam = CameraStream(src, self._log, width=w, height=h)
        self.cam.start()
        self.cam_status.configure(text=f"Opening {src} ...", foreground="")
        self.cam_label.configure(text="Opening ...", image="")

    def _cam_stop(self):
        if self.cam:
            self.cam.stop()
            self.cam = None
        self._cam_drawn = None
        if hasattr(self, "cam_label"):
            self.cam_label.configure(image="", text="Camera stopped")
            self.cam_status.configure(text="Stopped", foreground="")
        if self.cam_win_label is not None:
            self.cam_win_label.configure(image="", text="Camera stopped")
        self._cam_photos.clear()      # only after nothing displays them any more

    def _cam_scan(self, quiet=False):
        """List RealSense devices and /dev/video nodes - a RealSense has no
        single 'port', so it is addressed by serial number.  librealsense takes
        seconds to enumerate, so that runs on a worker thread."""
        box = {}                     # filled by the worker, read on the Tk thread

        def work():
            box["res"] = (RealSenseStream.devices() if HAVE_RS else [],
                          sorted(glob.glob("/dev/video*")))

        def poll():
            if "res" in box:
                self._cam_scan_done(*box["res"], quiet)
            else:
                self.after(100, poll)
        threading.Thread(target=work, daemon=True).start()
        self.after(100, poll)

    def _cam_scan_done(self, found, nodes, quiet):
        if not quiet or found:
            self._log("[camera] --- scan ---\n")
            if not HAVE_RS:
                self._log("[camera] pyrealsense2 not installed "
                          "(pip install pyrealsense2)\n")
            for name, serial, fw, line in found:
                self._log(f"[camera] RealSense: {name}  serial {serial}  "
                          f"fw {fw}  {line}\n")
            self._log(f"[camera] /dev/video nodes: {', '.join(nodes) or 'none'}\n")

        if found:
            names = [f"realsense:{serial}" for _, serial, _, _ in found]
            box = self.nametowidget(self.cam_src_box)
            box.configure(values=["realsense"] + names + CAMERA_SOURCES[1:])
            self.cam_dev.configure(
                text=f"{len(found)} RealSense: {found[0][0]} ({found[0][1]})",
                foreground="#1e8449")
        elif HAVE_RS:
            self.cam_dev.configure(
                text="no RealSense found - check the USB3 cable/port",
                foreground="#c0392b")
        if nodes and not found and not quiet:
            self._log("[camera] tip: those /dev/video nodes may belong to a "
                      "RealSense; its depth/IR nodes cannot be opened as a "
                      "webcam - use the realsense source instead\n")

    def _cam_popout(self):
        if self.cam_win is not None and self.cam_win.winfo_exists():
            self.cam_win.lift()
            return
        win = tk.Toplevel(self)
        win.title("SAUVC camera")
        win.geometry("840x620")
        win.configure(bg="#0b0f14")
        lbl = tk.Label(win, bg="#0b0f14", fg="#8b949e", text="waiting for video",
                       font=("DejaVu Sans Mono", 10))
        lbl.pack(fill="both", expand=True)
        win.protocol("WM_DELETE_WINDOW", self._cam_popin)
        self.cam_win, self.cam_win_label = win, lbl

    def _cam_popin(self):
        if self.cam_win is not None:
            self.cam_win.destroy()
        self.cam_win = self.cam_win_label = None
        self._cam_photos.pop("win", None)

    def _cam_snapshot(self):
        if not self.cam:
            messagebox.showinfo("Snapshot", "Start the camera first.")
            return
        frame, _ = self.cam.read()
        if frame is None:
            messagebox.showinfo("Snapshot", "No frame received yet.")
            return
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapshots")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, time.strftime("cam_%Y%m%d_%H%M%S.png"))
        if cv2.imwrite(path, frame):
            self._log(f"[camera] snapshot saved: {path}\n")
            self.cam_status.configure(text=f"Saved {path}")
        else:
            self._log(f"[camera] could not write {path}\n")

    def _cam_targets(self):
        """(key, label, (width, height)) for every visible video surface."""
        out = []
        if self.cam_win is not None and self.cam_win.winfo_exists():
            out.append(("win", self.cam_win_label,
                        (max(160, self.cam_win.winfo_width()),
                         max(120, self.cam_win.winfo_height()))))
        if self.cam_holder.winfo_ismapped():
            out.append(("tab", self.cam_label,
                        (max(160, self.cam_holder.winfo_width()),
                         max(120, self.cam_holder.winfo_height()))))
        return out

    def _cam_render(self, frame, box):
        rot = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
               270: cv2.ROTATE_90_COUNTERCLOCKWISE}.get(self.cam_rot.get())
        if rot is not None:
            frame = cv2.rotate(frame, rot)
        fh, fw = frame.shape[:2]
        scale = min(box[0] / fw, box[1] / fh)
        if scale < 0.999 or scale > 1.001:
            frame = cv2.resize(frame, (max(1, int(fw * scale)), max(1, int(fh * scale))),
                               interpolation=cv2.INTER_AREA if scale < 1
                               else cv2.INTER_LINEAR)
        img = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        if self.cam_overlay.get():
            self._cam_draw_overlay(img)
        return ImageTk.PhotoImage(img)

    def _cam_draw_overlay(self, img):
        """Heading / depth / mode strip and a centre crosshair on the video."""
        s, _ = self._telem_snapshot()
        hdg = self.disp.get("hdg")
        depth = self._depth_filtered()
        bits = [f"HDG {hdg:05.1f}" if hdg is not None else "HDG  ---",
                f"D {depth:+.2f}m" if depth is not None else "D  ----",
                (s["mode"] if s else "-"),
                "ARMED" if (s and s["armed"]) else "disarmed"]
        if self.dh_active or self.hc_active:
            bits.append("HOLD")
        centre = getattr(self.cam, "centre_m", None) if self.cam else None
        if centre:
            bits.append(f"RANGE {centre:.2f}m")
        d = ImageDraw.Draw(img)
        d.rectangle([0, 0, img.width, 20], fill=(10, 15, 20))
        d.text((6, 4), "   ".join(bits), fill=(110, 240, 160), font=self._cam_font)
        cx, cy, r = img.width // 2, (img.height + 20) // 2, 12
        for x0, y0, x1, y1 in ((cx - r, cy, cx - 4, cy), (cx + 4, cy, cx + r, cy),
                               (cx, cy - r, cx, cy - 4), (cx, cy + 4, cx, cy + r)):
            d.line((x0, y0, x1, y1), fill=(241, 196, 15), width=1)
        for tab in self.task_tabs:              # what a task run (or its vision test) sees
            tab.draw_overlay(img)

    def _cam_loop(self):
        if self.cam:
            frame, seq = self.cam.read()
            if self.cam.error:
                self.cam_status.configure(text=f"Error: {self.cam.error}",
                                          foreground="#c0392b")
                self.cam_label.configure(image="", text=f"Error: {self.cam.error}")
                if self.cam_win_label is not None:
                    self.cam_win_label.configure(image="", text="Stream error")
                self._cam_photos.clear()
                self._cam_drawn = None
                self.cam.stop()          # close the capture / librealsense pipe
                self.cam = None
            elif frame is not None:
                targets = self._cam_targets()
                # repaint on a new frame, and also when a view appears or is
                # resized - otherwise a just-opened window stays blank until
                # the next frame shows up
                stamp = (seq, frozenset((k, box) for k, _, box in targets))
                if stamp != self._cam_drawn:
                    self._cam_drawn = stamp
                    for key, lbl, box in targets:
                        try:
                            photo = self._cam_render(frame, box)
                        except Exception as e:
                            self._log(f"[camera] render failed: {e}\n")
                            break
                        self._cam_photos[key] = photo   # keep a reference alive
                        lbl.configure(image=photo, text="")
                w, h = self.cam.size or (0, 0)
                who = getattr(self.cam, "device", "") or self.cam_src.get()
                extra = ""
                centre = getattr(self.cam, "centre_m", None)
                if centre:
                    extra = f"   centre {centre:.2f} m"
                self.cam_status.configure(
                    text=f"{who}   {w}x{h}   {self.cam.fps:.1f} fps{extra}",
                    foreground="#1e8449")
        self._every("cam", 50, self._cam_loop)

    # ---------- other tabs ----------
    def _tab_arm(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Arm/Mode")

        ttk.Label(t, text="Arming", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        af = ttk.Frame(t)
        af.grid(row=1, column=0, sticky="w", pady=6)
        self._big_button(af, "ARM", "#27ae60", self._arm).pack(side="left", padx=3)
        self._big_button(af, "DISARM", "#e67e22", lambda: self.send("disarm")).pack(side="left", padx=3)
        tk.Button(af, text="Force arm\n(skip checks)", command=self._force_arm
                  ).pack(side="left", padx=3)

        ttk.Label(t, text="Flight mode", style="Title.TLabel").grid(row=2, column=0, sticky="w", pady=(12, 0))
        mf = ttk.Frame(t)
        mf.grid(row=3, column=0, sticky="w", pady=6)
        for i, m in enumerate(SUB_MODES):
            ttk.Button(mf, text=m, width=12, command=lambda m=m: self.send(f"mode {m}")
                       ).grid(row=i // 3, column=i % 3, padx=3, pady=3)

        ttk.Label(t, text="Utilities", style="Title.TLabel").grid(row=4, column=0, sticky="w", pady=(12, 0))
        uf = ttk.Frame(t)
        uf.grid(row=5, column=0, sticky="w", pady=6)
        for txt, cmd in (("Status", "status"), ("Fetch params", "param fetch"),
                         ("Arm checks list", "arm list")):
            ttk.Button(uf, text=txt, command=lambda c=cmd: self.send(c)).pack(side="left", padx=3)
        ttk.Button(uf, text="Reboot autopilot", command=self._reboot).pack(side="left", padx=3)

    def _tab_drive(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Drive")

        ttk.Label(t, text="RC override (MAVProxy `rc` command). Arm and pick MANUAL / "
                          "STABILIZE / ALT_HOLD first.", style="Hint.TLabel",
                  wraplength=460).grid(row=0, column=0, columnspan=3, sticky="w")

        for r, (label, ch) in enumerate(AXES, start=1):
            ttk.Label(t, text=f"{label}  [ch {ch}]").grid(row=r, column=0, sticky="w", pady=4)
            var = tk.IntVar(value=1500)
            self.axis_vars[ch] = var
            sc = tk.Scale(t, from_=1100, to=1900, orient="horizontal", resolution=5,
                          length=280, variable=var,
                          command=lambda v, ch=ch: self._queue_rc(ch, int(float(v))))
            sc.grid(row=r, column=1, padx=4)
            if ch == CH_YAW:   # touching the yaw slider overrides heading control
                sc.bind("<ButtonPress-1>",
                        lambda e: self._stop_heading("manual yaw input"))
            if ch == CH_HEAVE:  # touching the heave slider overrides depth hold
                sc.bind("<ButtonPress-1>",
                        lambda e: self._stop_depth("manual heave input"))
            ttk.Button(t, text="Center", width=7,
                       command=lambda ch=ch: self._set_axis(ch, 1500)).grid(row=r, column=2)

        r = len(AXES) + 1
        ttk.Separator(t).grid(row=r, column=0, columnspan=3, sticky="ew", pady=8)

        self.kbd_enabled = tk.BooleanVar(value=False)
        ttk.Checkbutton(t, text="Keyboard drive  (W/S fwd, A/D lateral, Q/E yaw, "
                                "R/F up/down, Space = neutral)",
                        variable=self.kbd_enabled).grid(row=r + 1, column=0, columnspan=3, sticky="w")

        ttk.Label(t, text="Keyboard gain (PWM offset):").grid(row=r + 2, column=0, sticky="w")
        self.gain = tk.IntVar(value=150)
        tk.Scale(t, from_=25, to=400, orient="horizontal", resolution=25, length=280,
                 variable=self.gain).grid(row=r + 2, column=1)

        bf = ttk.Frame(t)
        bf.grid(row=r + 3, column=0, columnspan=3, sticky="w", pady=8)
        self._big_button(bf, "ALL NEUTRAL", "#2980b9", self.neutral_all).pack(side="left", padx=3)
        tk.Button(bf, text="Release overrides", command=self.release_overrides
                  ).pack(side="left", padx=3)

    # ---------- heading control ----------
    def _telem_snapshot(self):
        """Returns (snapshot, fresh_heading_or_None)."""
        if not self.telem:
            return None, None
        s = self.telem.snapshot()
        hdg = s["heading"] if time.time() - s["t"] < 2.0 else None
        return s, hdg

    def _set_target(self, deg):
        deg = int(deg) % 360
        self.hc_target = deg
        self.tgt_var.set(deg)
        self.hc_settle = 0

    def _target_current(self):
        _, hdg = self._telem_snapshot()
        if hdg is None:
            messagebox.showwarning("Heading", "No heading data yet.")
            return
        self._set_target(round(hdg))

    def _turn_relative(self, delta):
        _, hdg = self._telem_snapshot()
        base = self.hc_target if self.hc_active and self.hc_target is not None else hdg
        if base is None:
            messagebox.showwarning("Heading", "No heading data yet.")
            return
        self._set_target(round(base + delta))
        if not self.hc_active:
            self._start_heading()

    def _start_heading(self):
        if not self.backend or not self.backend.running():
            messagebox.showwarning("Heading", "Launch MAVProxy first.")
            return
        s, hdg = self._telem_snapshot()
        if hdg is None:
            messagebox.showwarning("Heading", "No compass data. Is the vehicle connected?")
            return
        if self.hc_target is None:           # never set: hold where we point now
            self._set_target(round(hdg))
        if not s["armed"] and not messagebox.askyesno(
                "Heading", "Vehicle is DISARMED - it will not turn. Start anyway?"):
            return
        if s["mode"] == "MANUAL":
            self._log("[heading] Tip: use STABILIZE or ALT_HOLD; in MANUAL the yaw "
                      "stick is raw thrust and the vehicle won't hold heading.\n")
        self.hc_active = True
        self.hc_settle = 0
        self.hc_status.configure(text=f"Turning to {self.hc_target}°")
        self._log(f"[heading] target {self.hc_target}° ({self.hc_mode.get()})\n")

    def _stop_heading(self, reason=""):
        if not self.hc_active:
            return
        self.hc_active = False
        self._set_axis(CH_YAW, 1500)
        self.hc_status.configure(text=f"Idle - {reason}" if reason else "Idle")
        self._log(f"[heading] stopped: {reason}\n")

    # ---------- yaw lock ----------
    def _yaw_lock_release(self, reason, wait=0.6):
        """Drop the locked heading; a new one is taken `wait` s later."""
        if self.yl_out is not None and self.axis_vars[CH_YAW].get() == self.yl_out:
            self._set_axis(CH_YAW, 1500)     # stop our own yaw command
        if self.yl_target is not None:
            self._log(f"[yaw lock] released: {reason}\n")
        self.yl_target, self.yl_out, self.yl_prev = None, None, None
        self.yl_int = 0.0
        self.yl_wait_t = time.time() + wait

    def _yaw_lock_step(self, s, hdg):
        """10 Hz: hold the heading the vehicle faced when the lock engaged."""
        reason = None
        if not self.yl_enabled.get():
            reason = "disabled"
        elif not s or not s["armed"]:
            reason = "disarmed"
        elif s["mode"] not in YAW_LOCK_MODES:
            reason = f"mode {s['mode']}"
        elif hdg is None or not self.backend or not self.backend.running():
            reason = "no heading"
        elif self.hc_active:
            reason = "heading hold running"
        elif getattr(self, "at_gen", None) is not None:
            reason = "auto-tune running"
        if reason:
            if self.yl_target is not None or self.yl_out is not None:
                self._yaw_lock_release(reason, wait=0.0)
            self.yl_status.configure(text=f"Idle - {reason}")
            return

        now = time.time()
        cur = self.axis_vars[CH_YAW].get()
        if self.yl_out is None:
            pilot = cur != 1500
        else:
            pilot = cur != self.yl_out      # pad / keys / slider / sequence / STOP
            if pilot and cur == 1500 and self.seq_idx >= 0:
                # a sequence Neutral / step end centred yaw - not a turn, so keep
                # the locked heading and take the yaw channel back
                pilot = False
        if pilot:
            if self.yl_target is not None:
                self._log("[yaw lock] released: pilot yaw input\n")
            self.yl_target, self.yl_out, self.yl_prev = None, None, None
            self.yl_int = 0.0
            self.yl_wait_t = now + 0.6       # re-lock once the turn has stopped
            self.yl_status.configure(text="Released - pilot yaw")
            return
        if self.yl_target is None:
            if now < self.yl_wait_t:
                self.yl_status.configure(text="Waiting for the turn to stop...")
                return
            self.yl_target = hdg % 360.0
            self.yl_int = 0.0
            self.yl_prev = (now, hdg)
            self._log(f"[yaw lock] locked {self.yl_target:.1f}°\n")

        try:
            kp, ki, kd = self.yl_kp.get(), self.yl_ki.get(), self.yl_kd.get()
            imax, mx = self.yl_imax.get(), self.yl_max.get()
            mn, tol = self.yl_min.get(), self.yl_tol.get()
        except (tk.TclError, ValueError):
            kp, ki, kd, imax, mx, mn, tol = 3.0, 0.5, 1.0, 60, 150, 45, 1.5
        t0, h0 = self.yl_prev
        dt = max(0.02, now - t0)
        rate = wrap180(hdg - h0) / dt        # deg/s, + = turning right
        self.yl_prev = (now, hdg)
        err = wrap180(self.yl_target - hdg)  # + = must turn right
        self.yl_int = clamp(self.yl_int + ki * err * dt, -imax, imax)
        out = clamp(kp * err + self.yl_int - kd * rate, -mx, mx)
        if abs(err) <= tol:
            out = 0.0                        # inside tolerance: let ArduSub hold
        elif abs(out) < mn:
            out = math.copysign(mn, out)     # get past the RC4 dead zone
        pwm = int(round(1500 + out))
        self._set_axis(CH_YAW, pwm)
        self.yl_out = pwm
        self.yl_status.configure(
            text=f"Locked {self.yl_target:05.1f}°  err {err:+5.1f}°  "
                 f"I {self.yl_int:+4.0f}  yaw {pwm}")

    def _autopilot_yaw(self):
        tgt = self.hc_target if self.hc_target is not None else self.tgt_var.get()
        self._stop_heading("handed to autopilot")
        # MAV_CMD_CONDITION_YAW: angle, deg/s, direction(0=shortest), 0=absolute
        self.send(f"setyaw {tgt} 30 0")

    # ---------- depth / pressure ----------
    def _press_now(self, s=None):
        """Current (press_abs, press_diff, temp, age) for the selected sensor."""
        if s is None:
            s, _ = self._telem_snapshot()
        if not s:
            return None, None, None, None
        k = "p1" if self.press_src.get() == "p1" else "p2"
        if s[k + "_t"] == 0.0:
            return None, None, None, None
        return s[k + "_abs"], s[k + "_diff"], s[k + "_temp"], time.time() - s[k + "_t"]

    def _depth_sensor_problem(self, s):
        """Why the selected depth source can't be trusted, or '' if it is fine.
        Also '' while there is no telemetry link at all - the 'waiting for ...'
        messages already cover that case."""
        now = time.time()
        if not s or now - s["t"] > 3.0:
            return ""
        src = self.press_src.get()
        k = "p1" if src == "p1" else "p2"
        if src == "ap":
            if s["vfr_t"] == 0.0 or now - s["vfr_t"] > 2.0:
                return "no depth from the autopilot"
        elif s[k + "_t"] == 0.0:
            return "no data from the sensor"
        elif now - s[k + "_t"] > 2.0:
            return f"no data for {now - s[k + '_t']:.0f} s"
        # the health bit is about the autopilot's depth sensor (Bar30 / VFR_HUD)
        if src != "p1" and s["baro_ok"] is False and now - s["sys_t"] < 5.0:
            return "Pixhawk reports the depth sensor as unhealthy"
        if src != "ap" and s[k + "_same"] >= FROZEN_SAMPLES and now - s[k + "_chg_t"] >= FROZEN_S:
            return f"reading frozen at {s[k + '_abs']:.1f} mbar"
        return ""

    def _vertical_speed(self, s):
        """EKF vertical speed in m/s, + = going DOWN (deeper), or None if stale."""
        if not s or s["climb"] is None or time.time() - s["vfr_t"] > 1.0:
            return None
        return -s["climb"]

    def _heave_reversed(self, s):
        """True if ch3 > 1500 moves this robot DOWN (decided by the frame name)."""
        frame = s.get("frame") if s else None
        if frame != self._frame_seen:
            self._frame_seen = frame
            if frame:
                rev = HEAVE_REVERSED_BY_FRAME.get(frame, HEAVE_REVERSED)
                known = "" if frame in HEAVE_REVERSED_BY_FRAME else " (unknown frame - default)"
                self._log(f"[depth] firmware frame {frame}: heave "
                          f"{'REVERSED (ch3 > 1500 = down)' if rev else 'normal (ch3 > 1500 = up)'}"
                          f"{known}\n")
        return HEAVE_REVERSED_BY_FRAME.get(frame, HEAVE_REVERSED)

    def _depth_sample(self, s):
        """(raw depth m positive down, sensor time, age s) of the newest reading
        from the selected source, or (None, None, None)."""
        if not s or self._depth_sensor_problem(s):
            return None, None, None             # never use (or auto-zero on) a dead sensor
        now = time.time()
        if self.press_src.get() == "ap":
            if s["depth"] is None or s["vfr_t"] == 0.0:
                return None, None, None
            # ArduSub reports alt (negative down)
            return -float(s["depth"]), s["vfr_t"], now - s["vfr_t"]
        k = "p1" if self.press_src.get() == "p1" else "p2"
        press, t_recv, t_sens = s[k + "_abs"], s[k + "_t"], s[k + "_tb"]
        if press is None or t_recv == 0.0:
            return None, None, None
        if now - t_recv > 2.0:
            return None, None, now - t_recv
        if self.press_base is None:
            # auto-tare on the average of the first 10 samples, not a single
            # (possibly noisy) one
            if t_sens != self._tare_t:
                self._tare_t = t_sens
                self._tare_buf.append(press)
            if len(self._tare_buf) < 10:
                return None, None, None
            self.press_base = sum(self._tare_buf) / len(self._tare_buf)
            self._tare_buf = []
            self._log(f"[depth] surface baseline auto-set to {self.press_base:.2f} "
                      f"(press ZERO AT SURFACE to redo it)\n")
        try:
            scale = float(self.mbar_per_m.get())
        except (tk.TclError, ValueError):
            scale = 98.07
        if scale <= 0:
            return None, None, None
        return (press - self.press_base) / scale, t_sens, now - t_recv

    def _depth_now(self, s=None):
        """Raw (unfiltered) depth in metres, positive downwards, or None."""
        if s is None:
            s, _ = self._telem_snapshot()
        raw, _, age = self._depth_sample(s)
        return None if raw is None or age > 2.0 else raw

    def _zero_surface(self):
        if self._depth_fault:
            messagebox.showwarning("Pressure", "DEPTH SENSOR NOT CONNECTED - "
                                               f"{self._depth_fault}.\nNothing to zero.")
            return
        press, _, _, age = self._press_now()
        if press is None or age is None or age > 2.0:
            messagebox.showwarning("Pressure", "No pressure data from the selected "
                                               "sensor yet.")
            return
        if self._press_hist:                 # average out the sensor noise
            press = sum(self._press_hist) / len(self._press_hist)
        self.press_base = press
        self._reset_depth_filter()
        self._reset_depth_pid()
        self._log(f"[depth] surface baseline set to {press:.2f}\n")

    def _clear_surface(self):
        self.press_base = None
        self._tare_buf = []
        self._reset_depth_filter()
        self._reset_depth_pid()

    def _reset_depth_filter(self):
        self.depth_f = None
        self.depth_new = False
        self._dep_t = None
        self._dep_med.clear()
        self._press_hist.clear()

    def _on_press_src(self):
        self._reset_depth_filter()
        self._reset_depth_pid()

    def _reset_depth_pid(self):
        self.dh_i = 0.0
        self.dh_der = 0.0
        self.dh_prev_err = None
        self.dh_settle = 0
        self._dh_run = None

    def _set_depth_target(self, m):
        self.dh_target.set(round(float(m), 2))
        self.dh_target_text.set(f"{float(m):.2f}")      # keep the text box in step
        self.dh_settle = 0

    def _depth_reset(self):
        """RESET: stop any hold, then take the current pressure as 0.00 m."""
        self._stop_depth("RESET")
        self._zero_surface()

    def _depth_target_current(self):
        d = self._depth_filtered()
        if d is None:
            messagebox.showwarning("Depth", "No depth data yet.")
            return
        self._set_depth_target(d)

    def _nudge_depth(self, delta):
        try:
            self._set_depth_target(self.dh_target.get() + delta)
        except (tk.TclError, ValueError):
            self._set_depth_target(delta)

    def _start_depth(self):
        try:
            target = float(self.dh_target_text.get().strip())
        except ValueError:
            messagebox.showwarning("Depth hold", "Type the depth in metres, e.g. 1.0")
            return
        if not -2.0 <= target <= 20.0:
            messagebox.showwarning("Depth hold", "Depth must be between -2 and 20 m.")
            return
        self._set_depth_target(target)
        if self.dh_active:                      # already holding: just move the target
            self.dh_status.configure(text=f"Holding {target:+.2f} m")
            self._log(f"[depth] new target {target:+.2f} m\n")
            return
        if not self.backend or not self.backend.running():
            messagebox.showwarning("Depth hold", "Launch MAVProxy first.")
            return
        s, _ = self._telem_snapshot()
        d = self._depth_filtered()
        if self._depth_fault:
            messagebox.showwarning("Depth hold", "DEPTH SENSOR NOT CONNECTED - "
                                                 f"{self._depth_fault}.\nCheck the Bar30 cable.")
            return
        if d is None:
            messagebox.showwarning("Depth hold",
                                   "No depth data. Check the pressure source on this "
                                   "tab and that the sensor is streaming.")
            return
        if s and not s["armed"] and not messagebox.askyesno(
                "Depth hold", "Vehicle is DISARMED - the thrusters will not run. "
                              "Start anyway?"):
            return
        if s and s["mode"] == "ALT_HOLD":
            self._log("[depth] Note: ArduSub is already holding depth in ALT_HOLD; "
                      "the GUI's rc 3 output fights it. Use MANUAL or STABILIZE.\n")
        self.dh_active = True
        self._reset_depth_pid()
        self.dh_i = self.dh_learned          # start with the buoyancy push learned last time
        self.dh_status.configure(text=f"Holding {self.dh_target.get():+.2f} m")
        self._log(f"[depth] hold target {self.dh_target.get():+.2f} m "
                  f"(now {d:+.2f} m)\n")

    def _stop_depth(self, reason=""):
        if not self.dh_active:
            return
        self.dh_active = False
        self._set_axis(CH_HEAVE, 1500)
        if not reason.startswith(("RUNAWAY", "DEPTH SENSOR")):
            self.dh_learned = self.dh_i      # keep what it learned about buoyancy
        self._reset_depth_pid()
        self.dh_status.configure(text=f"Idle - {reason}" if reason else "Idle")
        self._log(f"[depth] hold stopped: {reason}\n")

    def _hold_position(self):
        """Station keeping: hold the current depth and the current heading."""
        d = self._depth_filtered()
        if d is not None:
            self._set_depth_target(d)
        self._start_depth()
        _, hdg = self._telem_snapshot()
        if hdg is not None:
            self._set_target(round(hdg))
            self.hc_mode.set("hold")
            self._start_heading()

    def _release_hold(self):
        self._stop_depth("hold released")
        self._stop_heading("hold released")

    def _smooth(self, key, val, k=0.2, circular=False):
        """Low-pass a telemetry value for display so the readout doesn't jitter."""
        cur = self.disp.get(key)
        if val is None:
            self.disp[key] = None
            return None
        if cur is None:
            self.disp[key] = float(val)
        elif circular:
            diff = wrap180(val - cur)
            self.disp[key] = val if abs(diff) < 0.05 else (cur + k * diff) % 360.0
        else:
            self.disp[key] = val if abs(val - cur) < 0.02 else cur + k * (val - cur)
        return self.disp[key]

    def _depth_filtered(self):
        """Filtered depth in metres - what the HUD, readouts and PID all use."""
        return self.depth_f

    def _depth_loop(self):
        """20 Hz: smooth the telemetry, then run the depth PID on heave -> rc 3.

        This runs whichever tab is on top, so the HUD, the readouts and the
        camera overlay all read the same freshly filtered values.
        """
        s, hdg = self._telem_snapshot()
        # heading: light smoothing only (~0.07 s lag at 20 Hz) so turns show at once
        self._smooth("hdg", hdg, k=0.5, circular=True)
        self._smooth("roll", None if not s else s["roll"])
        self._smooth("pitch", None if not s else s["pitch"])
        self._filter_depth(s)

        if self.dh_active:
            d = self.depth_f
            if d is None or not self.backend or not self.backend.running():
                self._stop_depth(f"DEPTH SENSOR NOT CONNECTED - {self._depth_fault}"
                                 if self._depth_fault else "depth data lost")
            elif self.depth_new:
                # Step the PID only when a new depth sample arrived.  Running it
                # every 50 ms on a 10 Hz sensor made the derivative read
                # 0, 0, jump, 0, ... so the heave output kicked on every sample
                # and the vehicle bobbed (and the depth reading with it).
                dt = self._dep_dt
                try:
                    kp, ki, kd = self.dh_kp.get(), self.dh_ki.get(), self.dh_kd.get()
                    mx, hover, tol = self.dh_max.get(), self.dh_hover.get(), self.dh_tol.get()
                    target = self.dh_target.get()
                except (tk.TclError, ValueError):
                    kp, ki, kd, mx, hover, tol = DH_DEFAULTS
                    target = 0.0

                err = target - d                      # + = we must go deeper

                # D = brake on the measured vertical speed.  The Pixhawk's EKF climb
                # rate is low-lag; differentiating the smoothed depth (the old way) came
                # ~0.5 s late, so the brake acted too late and the robot bobbed
                # (2026-10-08 pool log: 40-68 cm swings, ~20-30 s period).
                v_down = self._vertical_speed(s)
                if v_down is None:                    # no EKF speed: fall back
                    raw_der = 0.0 if self.dh_prev_err is None else (err - self.dh_prev_err) / dt
                    self.dh_der = 0.7 * self.dh_der + 0.3 * raw_der
                    v_down = -self.dh_der
                self.dh_prev_err = err

                p, dterm = kp * err, -kd * v_down
                # I (in PWM) learns the push needed against buoyancy - but only near
                # the target and never while saturated.  Integrating all the way down
                # from the surface wound it up to full thrust and drove the robot
                # past the target to the floor: the slow sine wave.
                # It also learns when the robot has stopped short of the target: the
                # robot floats up, and once its buoyancy takes more than Kp x I_ZONE
                # (90 PWM) to hold, P alone parks it outside the zone for good
                # (simulated 2026-10-24: 0.22 m above the target, never got there).
                raw = p + self.dh_i + dterm
                stalled = abs(v_down) < DH_STALL_V and bool(s and s["armed"])
                if (abs(err) < DH_I_ZONE or stalled) and not (abs(raw) >= mx and raw * err > 0):
                    self.dh_i = clamp(self.dh_i + ki * err * dt, -DH_I_MAX, DH_I_MAX)

                out = clamp(p + self.dh_i + dterm, -mx, mx)

                # Runaway guard: pushing (nearly) flat out towards the target but
                # the error still grows -> heave goes the wrong way.  Stop, don't chase.
                if abs(out) >= 0.8 * mx and out * err > 0 and abs(err) > 0.15:
                    self._dh_run = abs(err) if self._dh_run is None else min(self._dh_run, abs(err))
                    if abs(err) > self._dh_run + 0.30:
                        self._stop_depth("RUNAWAY - moved away from the target while pushing")
                        self.after(0, lambda: messagebox.showwarning(
                            "Depth hold stopped",
                            "The depth moved AWAY from the target while the hold pushed hard "
                            "towards it, so the hold was stopped.\n\nHeave is probably the other "
                            "way round for this firmware: check HEAVE_REVERSED_BY_FRAME at the "
                            "top of sub_gui.py."))
                        self._every("depth", 50, self._depth_loop)
                        return
                else:
                    self._dh_run = None

                if self._heave_reversed(s):
                    out = -out
                pwm = int(round(clamp(hover - out, 1500 - mx, 1500 + mx) / 5.0) * 5)
                self._set_axis(CH_HEAVE, clamp(pwm, 1100, 1900))

                inside = abs(err) <= tol
                self.dh_settle = self.dh_settle + 1 if inside else 0
                mark = "  ON TARGET" if self.dh_settle >= 10 else ""
                self.dh_status.configure(
                    text=f"Holding {target:+.2f} m   depth {d:+.2f} m   "
                         f"err {err:+.2f} m   heave {pwm}{mark}")
        self._every("depth", 50, self._depth_loop)

    def _filter_depth(self, s):
        """Median-of-5 spike rejection + time-constant low-pass, stepped once per
        new sensor sample (not per GUI tick, which duplicated samples and made
        the smoothing depend on how laggy the GUI was)."""
        self.depth_new = False
        fault = self._depth_sensor_problem(s)
        if fault != self._depth_fault:
            self._log(f"[depth] DEPTH SENSOR NOT CONNECTED - {fault}\n" if fault
                      else "[depth] depth sensor OK again\n")
            self._depth_fault = fault
        if fault:
            self._reset_depth_filter()          # no depth at all, not a stale one
            return
        raw, t, age = self._depth_sample(s)
        if raw is None or age is None or age > 2.0:
            if age is not None and age > 2.0:
                self._reset_depth_filter()      # really lost - don't show stale data
            return
        if t == self._dep_t:
            return                               # same sample as last tick
        if self.press_src.get() != "ap":
            k = "p1" if self.press_src.get() == "p1" else "p2"
            self._press_hist.append(s[k + "_abs"])
        dt = 0.1 if self._dep_t is None else t - self._dep_t
        if not 0.0 < dt < 1.0:                   # first sample / reboot / gap
            dt = 0.1
        self._dep_t, self._dep_dt = t, dt

        self._dep_med.append(raw)
        med = sorted(self._dep_med)[len(self._dep_med) // 2]
        try:
            sm = clamp(float(self.depth_sm.get()), 0.0, 0.95)
        except (tk.TclError, ValueError):
            sm = 0.8
        # "smoothing" is the old per-50 ms factor; turn it into a time constant
        tau = 0.0 if sm <= 0.0 else -0.05 / math.log(sm)
        if self.depth_f is None or tau <= 0.0:
            self.depth_f = med
        else:
            self.depth_f += (1.0 - math.exp(-dt / tau)) * (med - self.depth_f)
        self.depth_new = True

    def _trace_loop(self):
        d = self._depth_filtered()
        try:
            tgt = self.dh_target.get() if self.dh_active else None
        except (tk.TclError, ValueError):
            tgt = None
        self.trace.set_fault(self._depth_fault)
        if not self._depth_fault:
            self.trace.add(d, tgt)
        if self.trace.winfo_ismapped():        # don't repaint a hidden chart
            self.trace.redraw()
        self._every("trace", 200, self._trace_loop)

    # ---------- motion pad ----------
    def _pad_press(self, action):
        try:
            gain = int(self.pad_gain.get())
        except (tk.TclError, ValueError):
            gain = 200

        if action in ("up", "down"):
            if self.dh_active:                       # re-trim the held depth
                try:
                    step = float(self.depth_step.get())
                except (tk.TclError, ValueError):
                    step = 0.1
                self._nudge_depth(-step if action == "up" else step)
                return
            self._set_axis(CH_HEAVE, 1500 + (gain if action == "up" else -gain))
            self._pad_active[action] = CH_HEAVE

        elif action in ("left", "right"):
            sign = +1 if action == "right" else -1
            if self.lr_mode.get() == "yaw":
                if self.hc_active:                   # re-trim the held heading
                    try:
                        step = int(self.hdg_step.get())
                    except (tk.TclError, ValueError):
                        step = 15
                    self._set_target(self.hc_target + sign * step)
                    return
                self._set_axis(CH_YAW, 1500 + sign * gain)
                self._pad_active[action] = CH_YAW
            else:
                self._set_axis(CH_LAT, 1500 + sign * gain)
                self._pad_active[action] = CH_LAT

        elif action in ("fwd", "back"):
            self._set_axis(CH_FWD, 1500 + (gain if action == "fwd" else -gain))
            self._pad_active[action] = CH_FWD

    def _pad_release(self, action):
        ch = self._pad_active.pop(action, None)
        if ch is not None:
            self._set_axis(ch, 1500)

    def _pad_arrows(self):
        """Which HUD chevrons should be lit, from the live rc values."""
        a = set()
        get = lambda ch: self.axis_vars[ch].get() if ch in self.axis_vars else 1500
        if get(CH_HEAVE) > 1520:
            a.add("up")
        elif get(CH_HEAVE) < 1480:
            a.add("down")
        for ch in (CH_YAW, CH_LAT):
            if get(ch) > 1520:
                a.add("right")
            elif get(ch) < 1480:
                a.add("left")
        return a

    # ---------- periodic updates ----------
    def _telem_loop(self):
        s, raw_hdg = self._telem_snapshot()
        hdg = self.disp.get("hdg")
        depth = self._depth_filtered()
        raw_depth = self._depth_now(s)

        tl = self.tl
        tl["Heading"].configure(text="-" if hdg is None else f"{hdg:6.1f}°")
        tl["Target hdg"].configure(text="-" if self.hc_target is None
                                   else f"{self.hc_target:6d}°")
        err = None if (hdg is None or self.hc_target is None) else wrap180(self.hc_target - hdg)
        tl["Hdg error"].configure(text="-" if err is None else f"{err:+6.1f}°")
        fmt = lambda v, u="°": "-" if v is None else f"{v:+6.1f}{u}"
        if s:
            tl["Roll"].configure(text=fmt(self.disp.get("roll", s["roll"])))
            tl["Pitch"].configure(text=fmt(self.disp.get("pitch", s["pitch"])))
            tl["Mode"].configure(text=s["mode"])
            tl["Armed"].configure(text="YES" if s["armed"] else "no",
                                  foreground="#c0392b" if s["armed"] else "")
        fault = self._depth_fault
        tl["Depth (m)"].configure(text="NO SENSOR" if fault else "-" if depth is None
                                  else f"{depth:+6.2f}",
                                  foreground="#c0392b" if fault else "")
        try:
            dtgt = self.dh_target.get()
        except (tk.TclError, ValueError):
            dtgt = None
        tl["Target depth"].configure(text="-" if dtgt is None else f"{dtgt:+6.2f}")
        derr = None if (depth is None or dtgt is None) else dtgt - depth
        tl["Depth err"].configure(text="-" if derr is None else f"{derr:+6.2f}")
        press, pdiff, ptemp, page = self._press_now(s)
        tl["Pressure"].configure(
            text="-" if press is None else f"{press:9.2f}",
            foreground="" if (page is not None and page < 2.0 and not fault) else "#c0392b")

        if not HAVE_PYMAVLINK:
            tl["Telemetry"].configure(text="pymavlink missing", foreground="#c0392b")
        elif self.telem and self.telem.error:
            tl["Telemetry"].configure(text="error", foreground="#c0392b")
        else:
            tl["Telemetry"].configure(
                text=f"OK {s['att_hz']:.0f} Hz" if (s and raw_hdg is not None) else "waiting",
                foreground="#1e8449" if raw_hdg is not None else "#c0392b")

        # pressure tab readouts
        self.pl["press_abs"].configure(text="-" if press is None else f"{press:.2f}")
        self.pl["press_diff"].configure(text="-" if pdiff is None else f"{pdiff:.2f}")
        self.pl["temp"].configure(text="-" if ptemp is None else f"{ptemp:.1f}")
        if s:
            src = self.press_src.get()
            hz = (s.get("hz_SCALED_PRESSURE", 0.0) if src == "p1"
                  else s.get("hz_VFR_HUD", 0.0) if src == "ap"
                  else s.get("hz_SCALED_PRESSURE2", 0.0))
            self.pl["rate"].configure(text=f"{hz:.1f} Hz",
                                      foreground="" if hz > 0.5 else "#c0392b")
        gauge = None if (press is None or self.press_base is None) else press - self.press_base
        self.pl["gauge"].configure(text="-" if gauge is None else f"{gauge:+.2f}")
        self.pl["depth"].configure(text="-" if raw_depth is None else f"{raw_depth:+.3f}")
        self.pl["filtered"].configure(text="NOT CONNECTED" if fault else "-" if depth is None
                                      else f"{depth:+.3f}",
                                      foreground="#c0392b" if fault else "")
        self.base_lbl.configure(text="not set" if self.press_base is None
                                else f"{self.press_base:.2f}")

        holds = []
        if self.dh_active:
            holds.append("depth")
        if self.hc_active:
            holds.append("heading")
        self.hold_status.configure(text="Holding: " + " + ".join(holds) if holds
                                   else "Holds idle")

        # calibration tab
        if s:
            if s["cal_active"]:
                self.cal_bar.configure(value=s["cal_pct"])
                self.cal_lbl.configure(text=s["cal_msg"], foreground="#8e44ad")
            elif s["cal_blocking"]:
                self.cal_lbl.configure(text="Pixhawk reports a compass calibration is "
                                            "running - press CANCEL to allow arming",
                                       foreground="#c0392b")
            else:
                self.cal_bar.configure(value=s["cal_pct"])
                self.cal_lbl.configure(text=s["cal_msg"] or "Not running",
                                       foreground="")

        # heading controller
        if self.hc_active:
            if hdg is None or not self.backend or not self.backend.running():
                self._stop_heading("telemetry lost")
            else:
                try:
                    kp, mx = self.hc_kp.get(), self.hc_max.get()
                    mn, tol = self.hc_min.get(), self.hc_tol.get()
                except (tk.TclError, ValueError):
                    kp, mx, mn, tol = 4.0, 200, 40, 3.0
                if abs(err) <= tol:
                    self._set_axis(CH_YAW, 1500)
                    self.hc_settle += 1
                    if self.hc_settle >= 5:  # ~0.5 s inside tolerance
                        if self.hc_mode.get() == "release":
                            self._stop_heading(f"reached {self.hc_target}° - "
                                               "ArduSub holding")
                        else:
                            self.hc_status.configure(
                                text=f"Holding {self.hc_target}° (err {err:+.1f}°)")
                else:
                    self.hc_settle = 0
                    off = clamp(kp * err, -mx, mx)
                    if abs(off) < mn:
                        off = math.copysign(mn, off)
                    pwm = int(round((1500 + off) / 5.0) * 5)
                    self._set_axis(CH_YAW, pwm)
                    self.hc_status.configure(
                        text=f"Turning to {self.hc_target}°  err {err:+.1f}°  yaw {pwm}")

        self._yaw_lock_step(s, hdg)
        self._update_fc_monitor(s, raw_hdg)

        self._every("telem", 100, self._telem_loop)

    def _hud_loop(self):
        if not self.hud.winfo_ismapped():      # another tab is on top
            self._every("hud", 100, self._hud_loop)
            return
        s, raw_hdg = self._telem_snapshot()
        # smoothed in _depth_loop: raw ATTITUDE at 20 Hz makes the horizon and
        # the tapes shimmer
        hdg = self.disp.get("hdg")
        roll, pitch = self.disp.get("roll"), self.disp.get("pitch")
        depth = self._depth_filtered()
        try:
            dtgt = self.dh_target.get() if self.dh_active else None
        except (tk.TclError, ValueError):
            dtgt = None
        note = ""
        if self.dh_active and self.hc_active:
            note = "POSITION HOLD"
        elif self.dh_active:
            note = "DEPTH HOLD"
        elif self.hc_active:
            note = "HEADING HOLD"
        elif self.yl_target is not None:
            note = f"YAW LOCK {self.yl_target:03.0f}°"
        self.hud.update_state(
            roll=roll, pitch=pitch,
            hdg=hdg, depth=depth, tgt_depth=dtgt,
            tgt_hdg=self.hc_target if self.hc_active or self.yl_target is None
            else round(self.yl_target),
            mode="-" if not s else s["mode"], armed=bool(s and s["armed"]),
            fresh=raw_hdg is not None, arrows=self._pad_arrows(), note=note)
        self._every("hud", 50, self._hud_loop)

    def _arm(self):
        s, _ = self._telem_snapshot()
        if s and s["cal_blocking"]:
            if messagebox.askyesno(
                    "Compass calibration running",
                    "A compass calibration is running on the Pixhawk, so arming "
                    "will fail.\n\nCancel the calibration and arm?"):
                self._cal_cancel()
                self.after(1500, lambda: self.send("arm throttle"))
            return
        self.send("arm throttle")

    # ---------- calibration ----------
    def _tab_calib(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Calibration")

        mf = ttk.LabelFrame(t, text="Compass (magnetometer)", padding=8)
        mf.pack(fill="x")
        ttk.Label(mf, justify="left", text=(
            "1. Vehicle DISARMED, thrusters mounted, away from steel and magnets.\n"
            "2. Press START, then slowly rotate the vehicle through every\n"
            "   orientation (nose up/down, rolled left/right, upside down)\n"
            "   until it reaches 100%.\n"
            "3. Press ACCEPT if it was not auto-saved, then REBOOT.\n"
            "The vehicle cannot be armed while a calibration is running.")
        ).pack(anchor="w")

        bf = ttk.Frame(mf)
        bf.pack(anchor="w", pady=8)
        self._big_button(bf, "START", "#8e44ad", self._cal_start, width=9).pack(side="left", padx=3)
        self._big_button(bf, "ACCEPT", "#27ae60",
                         lambda: self.send("magcal accept"), width=9).pack(side="left", padx=3)
        self._big_button(bf, "CANCEL", "#c0392b", self._cal_cancel, width=9).pack(side="left", padx=3)
        ttk.Button(bf, text="Reboot\nautopilot", command=self._reboot).pack(side="left", padx=3)

        self.cal_bar = ttk.Progressbar(mf, maximum=100, length=380)
        self.cal_bar.pack(anchor="w")
        self.cal_lbl = ttk.Label(mf, text="Not running", wraplength=460)
        self.cal_lbl.pack(anchor="w", pady=(4, 0))
        ttk.Button(mf, text="Show COMPASS_* params",
                   command=lambda: self.send("param show COMPASS_*")
                   ).pack(anchor="w", pady=(8, 0))

        of = ttk.LabelFrame(t, text="Other sensors (vehicle disarmed)", padding=8)
        of.pack(fill="x", pady=10)
        ttk.Button(of, text="Gyro calibration (keep still)",
                   command=lambda: self._confirm_send(
                       "Keep the vehicle completely still, then continue.", "gyrocal")
                   ).pack(side="left", padx=3)
        ttk.Button(of, text="Level calibration (vehicle level)",
                   command=lambda: self._confirm_send(
                       "Place the vehicle level, then continue.", "accelcalsimple")
                   ).pack(side="left", padx=3)
        ttk.Button(of, text="Zero depth at surface", command=self._zero_surface
                   ).pack(side="left", padx=3)

    def _confirm_send(self, text, cmd):
        if messagebox.askokcancel("Calibration", text):
            self.send(cmd)

    def _cal_start(self):
        s, _ = self._telem_snapshot()
        if s and s["armed"]:
            messagebox.showwarning("Calibration", "Disarm the vehicle first.")
            return
        if messagebox.askokcancel(
                "Compass calibration",
                "Start compass calibration?\n\nRotate the vehicle slowly in all "
                "directions until it reaches 100%. Arming is blocked until it "
                "finishes or you press CANCEL."):
            self._stop_heading("compass calibration")
            self.send("magcal start")

    def _cal_cancel(self):
        self.send("magcal cancel")
        if self.telem:
            self.telem.clear_cal()

    # ======================================================================
    # Sequence tab - timed list of rc / mavproxy commands
    # ======================================================================
    SEQ_TYPES = ["Mode", "RC", "Wait", "Neutral", "Command"]
    SEQ_MODE_TIMEOUT = 4.0       # s to wait for the autopilot to report a new mode

    def _tab_seq(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Sequence")

        self.seq_steps = []          # list of step dicts
        self.seq_job = None          # pending after() of the runner
        self.seq_idx = -1            # index of the running step, -1 = idle
        self.seq_loop = 0            # current pass (1-based while running)
        self.seq_end = 0.0           # time the current phase ends
        self.seq_phase = ""          # "run" / "delay"
        self._seq_ch_names = [f"{lab}  [ch {ch}]" for lab, ch in AXES]

        ttk.Label(t, style="Hint.TLabel", wraplength=640, justify="left",
                  text="Mode steps switch the flight mode and wait until the Pixhawk "
                       "confirms it (the sequence stops if it doesn't within 4 s); "
                       "the last mode stays active after the sequence ends. "
                       "Each step runs for its Duration, then the channel is centred "
                       "(if ticked) and the Delay after runs before the next step "
                       "starts. Duration 0 with 'center after' off keeps the channel "
                       "set and goes straight on, so two channels can run together "
                       "(e.g. heave down, then forward for 3 s). Arm and pick a mode "
                       "first. STOP / Space / ALL NEUTRAL abort the sequence."
                  ).pack(anchor="w")

        # ---- step editor ----
        ed = ttk.LabelFrame(t, text="Step", padding=6)
        ed.pack(fill="x", pady=(8, 0))
        self.seq_type = tk.StringVar(value="Mode")
        self.seq_ch = tk.StringVar(value=self._seq_ch_names[0])
        self.seq_pwm = tk.IntVar(value=1650)
        self.seq_dur = tk.StringVar(value="2")
        self.seq_delay = tk.StringVar(value="1")
        self.seq_center = tk.BooleanVar(value=True)
        self.seq_cmd = tk.StringVar(value="")
        self.seq_mode = tk.StringVar(value="STABILIZE")

        ttk.Label(ed, text="Type:").grid(row=0, column=0, sticky="w")
        cb = ttk.Combobox(ed, textvariable=self.seq_type, values=self.SEQ_TYPES,
                          state="readonly", width=10)
        cb.grid(row=0, column=1, sticky="w", padx=4)
        cb.bind("<<ComboboxSelected>>", lambda e: self._seq_editor_state())
        ttk.Label(ed, text="Channel:").grid(row=0, column=2, sticky="w", padx=(10, 0))
        self.seq_ch_box = ttk.Combobox(ed, textvariable=self.seq_ch, state="readonly",
                                       values=self._seq_ch_names, width=24)
        self.seq_ch_box.grid(row=0, column=3, sticky="w", padx=4)
        ttk.Label(ed, text="PWM:").grid(row=0, column=4, sticky="w", padx=(10, 0))
        self.seq_pwm_box = ttk.Spinbox(ed, from_=1100, to=1900, increment=25,
                                       textvariable=self.seq_pwm, width=6)
        self.seq_pwm_box.grid(row=0, column=5, sticky="w", padx=4)

        ttk.Label(ed, text="Duration (s):").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Spinbox(ed, from_=0, to=600, increment=0.5, textvariable=self.seq_dur,
                    width=6).grid(row=1, column=1, sticky="w", padx=4, pady=(6, 0))
        ttk.Label(ed, text="Delay after (s):").grid(row=1, column=2, sticky="w",
                                                    padx=(10, 0), pady=(6, 0))
        ttk.Spinbox(ed, from_=0, to=600, increment=0.5, textvariable=self.seq_delay,
                    width=6).grid(row=1, column=3, sticky="w", padx=4, pady=(6, 0))
        self.seq_center_chk = ttk.Checkbutton(ed, text="Center channel after",
                                              variable=self.seq_center)
        self.seq_center_chk.grid(row=1, column=4, columnspan=2, sticky="w",
                                 padx=(10, 0), pady=(6, 0))

        ttk.Label(ed, text="Mode:").grid(row=2, column=0, sticky="w", pady=(6, 0))
        self.seq_mode_box = ttk.Combobox(ed, textvariable=self.seq_mode, values=SUB_MODES,
                                         state="readonly", width=12)
        self.seq_mode_box.grid(row=2, column=1, sticky="w", padx=4, pady=(6, 0))
        ttk.Label(ed, style="Hint.TLabel",
                  text="next step starts once the Pixhawk reports this mode"
                  ).grid(row=2, column=2, columnspan=4, sticky="w", padx=(10, 0),
                         pady=(6, 0))

        ttk.Label(ed, text="MAVProxy cmd:").grid(row=3, column=0, sticky="w", pady=(6, 0))
        self.seq_cmd_box = ttk.Entry(ed, textvariable=self.seq_cmd, width=40)
        self.seq_cmd_box.grid(row=3, column=1, columnspan=5, sticky="we", padx=4,
                              pady=(6, 0))

        bf = ttk.Frame(ed)
        bf.grid(row=4, column=0, columnspan=6, sticky="w", pady=(8, 0))
        for txt, fn in (("Add", self._seq_add), ("Update selected", self._seq_update),
                        ("Delete", self._seq_delete), ("Up", lambda: self._seq_move(-1)),
                        ("Down", lambda: self._seq_move(+1)), ("Clear all", self._seq_clear),
                        ("Save...", self._seq_save), ("Load...", self._seq_load)):
            ttk.Button(bf, text=txt, command=fn).pack(side="left", padx=2)

        # ---- step list ----
        lf = ttk.Frame(t)
        lf.pack(fill="both", expand=True, pady=(8, 0))
        cols = ("n", "type", "what", "dur", "delay", "center")
        self.seq_tree = ttk.Treeview(lf, columns=cols, show="headings", height=10,
                                     selectmode="browse")
        for c, txt, w in (("n", "#", 36), ("type", "Type", 80), ("what", "Action", 260),
                          ("dur", "Duration", 70), ("delay", "Delay after", 80),
                          ("center", "Center", 60)):
            self.seq_tree.heading(c, text=txt)
            self.seq_tree.column(c, width=w, anchor="w" if c == "what" else "center")
        self.seq_tree.tag_configure("active", background="#f9e79f")
        sb = ttk.Scrollbar(lf, orient="vertical", command=self.seq_tree.yview)
        self.seq_tree.configure(yscrollcommand=sb.set)
        self.seq_tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.seq_tree.bind("<<TreeviewSelect>>", lambda e: self._seq_to_editor())

        # ---- run controls ----
        rf = ttk.Frame(t)
        rf.pack(fill="x", pady=(8, 0))
        self._big_button(rf, "RUN", "#27ae60", self._seq_run, width=10).pack(side="left", padx=3)
        self._big_button(rf, "STOP", "#c0392b", self.neutral_all, width=10).pack(side="left", padx=3)
        ttk.Label(rf, text="Repeat:").pack(side="left", padx=(10, 0))
        self.seq_repeat = tk.IntVar(value=1)
        ttk.Spinbox(rf, from_=1, to=99, textvariable=self.seq_repeat, width=4
                    ).pack(side="left", padx=4)
        self.seq_status = ttk.Label(rf, text="Idle", font=("DejaVu Sans Mono", 10, "bold"))
        self.seq_status.pack(side="left", padx=10)

        self._seq_editor_state()

    # ======================================================================
    # Task tabs - SAUVC tasks run by themselves on the real AUV (Qualification, Nav Task)
    # ======================================================================
    def _tab_task(self, nb, title, cls):
        sf = ScrollFrame(nb)
        nb.add(sf, text=title)
        module, error = TASK_PACKAGES[title]
        if module is None:
            ttk.Label(sf.body, text=f"{title} tab not available:\n{error}\n\n"
                                    "It needs the qualification_real/, navigation_real/ and real_common/ "
                                    "folders next to this file, ../vision/*.py and opencv-python.",
                      foreground="#c0392b", justify="left").pack(anchor="w", padx=10, pady=10)
            return
        self.task_tabs.append(getattr(module, cls)(self, sf.body, heave_table=HEAVE_REVERSED_BY_FRAME))

    def _task_busy(self, what):
        """True (and says so) while a task run (Qualification, Nav Task) owns the sticks."""
        for tab in self.task_tabs:
            if tab.running:
                messagebox.showwarning(what, f"The {tab.TITLE} run is active - STOP it first.")
                return True
        return False

    # ---------- sequence: editing ----------
    def _seq_editor_state(self):
        typ = self.seq_type.get()
        self.seq_ch_box.configure(state="readonly" if typ == "RC" else "disabled")
        self.seq_pwm_box.configure(state="normal" if typ == "RC" else "disabled")
        self.seq_center_chk.configure(state="normal" if typ == "RC" else "disabled")
        self.seq_cmd_box.configure(state="normal" if typ == "Command" else "disabled")
        self.seq_mode_box.configure(state="readonly" if typ == "Mode" else "disabled")

    def _seq_from_editor(self):
        typ = self.seq_type.get()
        try:
            dur = max(0.0, float(self.seq_dur.get()))
            delay = max(0.0, float(self.seq_delay.get()))
        except ValueError:
            messagebox.showerror("Sequence", "Duration and delay must be numbers.")
            return None
        step = {"type": typ, "dur": dur, "delay": delay}
        if typ == "RC":
            try:
                pwm = int(self.seq_pwm.get())
            except (tk.TclError, ValueError):
                messagebox.showerror("Sequence", "PWM must be a whole number.")
                return None
            step["ch"] = AXES[self._seq_ch_names.index(self.seq_ch.get())][1]
            step["pwm"] = int(clamp(pwm, 1100, 1900))
            step["center"] = bool(self.seq_center.get())
        elif typ == "Command":
            cmd = self.seq_cmd.get().strip()
            if not cmd:
                messagebox.showerror("Sequence", "Enter a MAVProxy command.")
                return None
            step["cmd"] = cmd
        elif typ == "Mode":
            step["mode"] = self.seq_mode.get()
        return step

    def _seq_to_editor(self):
        i = self._seq_selected()
        if i is None or self.seq_idx >= 0:
            return
        s = self.seq_steps[i]
        self.seq_type.set(s["type"])
        self.seq_dur.set(f"{s['dur']:g}")
        self.seq_delay.set(f"{s['delay']:g}")
        if s["type"] == "RC":
            chs = [ch for _, ch in AXES]
            self.seq_ch.set(self._seq_ch_names[chs.index(s["ch"])])
            self.seq_pwm.set(s["pwm"])
            self.seq_center.set(s.get("center", True))
        if s["type"] == "Command":
            self.seq_cmd.set(s["cmd"])
        if s["type"] == "Mode":
            self.seq_mode.set(s["mode"])
        self._seq_editor_state()

    @staticmethod
    def _seq_describe(s):
        if s["type"] == "RC":
            name = next(lab for lab, ch in AXES if ch == s["ch"])
            return f"{name} [ch {s['ch']}] = {s['pwm']}  ({s['pwm'] - 1500:+d})"
        if s["type"] == "Command":
            return s["cmd"]
        if s["type"] == "Mode":
            return f"mode {s['mode']}"
        if s["type"] == "Neutral":
            return "all channels 1500"
        return "hold current outputs"

    def _seq_refresh(self):
        self.seq_tree.delete(*self.seq_tree.get_children())
        for i, s in enumerate(self.seq_steps):
            center = ("yes" if s.get("center", True) else "no") if s["type"] == "RC" else "-"
            self.seq_tree.insert("", "end", iid=str(i),
                                 tags=("active",) if i == self.seq_idx else (),
                                 values=(i + 1, s["type"], self._seq_describe(s),
                                         f"{s['dur']:g} s", f"{s['delay']:g} s", center))

    def _seq_selected(self):
        sel = self.seq_tree.selection()
        return int(sel[0]) if sel else None

    def _seq_editable(self):
        if self.seq_idx >= 0:
            messagebox.showwarning("Sequence", "Stop the running sequence first.")
            return False
        return True

    def _seq_select(self, i):
        if 0 <= i < len(self.seq_steps):
            self.seq_tree.selection_set(str(i))
            self.seq_tree.see(str(i))

    def _seq_add(self):
        if not self._seq_editable():
            return
        step = self._seq_from_editor()
        if step is None:
            return
        i = self._seq_selected()
        i = len(self.seq_steps) if i is None else i + 1   # insert after selection
        self.seq_steps.insert(i, step)
        self._seq_refresh()
        self._seq_select(i)

    def _seq_update(self):
        i = self._seq_selected()
        if i is None or not self._seq_editable():
            return
        step = self._seq_from_editor()
        if step is None:
            return
        self.seq_steps[i] = step
        self._seq_refresh()
        self._seq_select(i)

    def _seq_delete(self):
        i = self._seq_selected()
        if i is None or not self._seq_editable():
            return
        del self.seq_steps[i]
        self._seq_refresh()
        self._seq_select(min(i, len(self.seq_steps) - 1))

    def _seq_move(self, d):
        i = self._seq_selected()
        if i is None or not self._seq_editable() or not 0 <= i + d < len(self.seq_steps):
            return
        st = self.seq_steps
        st[i], st[i + d] = st[i + d], st[i]
        self._seq_refresh()
        self._seq_select(i + d)

    def _seq_clear(self):
        if not self.seq_steps or not self._seq_editable():
            return
        if messagebox.askyesno("Sequence", "Delete all steps?"):
            self.seq_steps.clear()
            self._seq_refresh()

    def _seq_save(self):
        if not self.seq_steps:
            messagebox.showinfo("Sequence", "No steps to save.")
            return
        path = filedialog.asksaveasfilename(
            title="Save sequence", defaultextension=".json",
            initialdir=os.path.dirname(os.path.abspath(__file__)),
            initialfile="sauvc_sequence.json",
            filetypes=[("Sequence", "*.json"), ("All files", "*")])
        if not path:
            return
        try:
            with open(path, "w") as f:
                json.dump({"saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "steps": self.seq_steps}, f, indent=2)
        except OSError as e:
            messagebox.showerror("Sequence", str(e))
            return
        self._log(f"[seq] saved {len(self.seq_steps)} steps to {path}\n")

    def _seq_load(self):
        if not self._seq_editable():
            return
        path = filedialog.askopenfilename(
            title="Load sequence",
            initialdir=os.path.dirname(os.path.abspath(__file__)),
            filetypes=[("Sequence", "*.json"), ("All files", "*")])
        if not path:
            return
        try:
            with open(path) as f:
                data = json.load(f)
            chs = {ch for _, ch in AXES}
            steps = []
            for s in data.get("steps", []):
                step = {"type": s["type"], "dur": max(0.0, float(s.get("dur", 0))),
                        "delay": max(0.0, float(s.get("delay", 0)))}
                if step["type"] not in self.SEQ_TYPES:
                    raise ValueError(f"unknown step type {step['type']!r}")
                if step["type"] == "RC":
                    if int(s["ch"]) not in chs:
                        raise ValueError(f"unknown channel {s['ch']}")
                    step.update(ch=int(s["ch"]), pwm=int(clamp(int(s["pwm"]), 1100, 1900)),
                                center=bool(s.get("center", True)))
                elif step["type"] == "Command":
                    step["cmd"] = str(s["cmd"])
                elif step["type"] == "Mode":
                    if s["mode"] not in SUB_MODES:
                        raise ValueError(f"unknown mode {s['mode']!r}")
                    step["mode"] = s["mode"]
                steps.append(step)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
            messagebox.showerror("Sequence", f"Could not load {path}:\n{e}")
            return
        self.seq_steps = steps
        self._seq_refresh()
        self._log(f"[seq] loaded {len(steps)} steps from {path}\n")

    # ---------- sequence: running ----------
    def _seq_run(self):
        if self.seq_idx >= 0 or self._task_busy("Sequence"):
            return
        if not self.seq_steps:
            messagebox.showinfo("Sequence", "Add some steps first.")
            return
        if not self.backend or not self.backend.running():
            messagebox.showwarning("Sequence", "MAVProxy is not connected.")
            return
        s, _ = self._telem_snapshot()
        if s and not s["armed"] and any(x["type"] == "RC" for x in self.seq_steps) \
                and not messagebox.askyesno("Sequence",
                                            "Vehicle is not armed - run anyway?"):
            return
        # Warn only if an RC step would really DRIVE while in MANUAL / ACRO.  A
        # 'mode MANUAL' at the end (nothing driven after it) is not a problem - it
        # used to trigger this warning anyway.  A second pass starts in the mode
        # the first one ended in, so walk the steps twice when repeating.
        mode = s["mode"] if s else None
        where = None
        for _ in range(min(self._seq_reps(), 2)):
            for x in self.seq_steps:
                if x["type"] == "Mode":
                    mode = x["mode"]
                elif x["type"] == "RC" and mode in ("MANUAL", "ACRO") and where is None:
                    where = mode
        if where:
            if not messagebox.askyesno(
                    "Sequence",
                    f"The sequence will drive in {where}.\n\nIn {where} ArduSub does "
                    "not stabilise, so the roll / pitch / yaw PID gains and the "
                    "heading lock have no effect. Add a 'Mode STABILIZE' (or "
                    "ALT_HOLD) step first to use them.\n\nRun anyway?"):
                return
        self.seq_loop = 1
        self._log(f"[seq] start: {len(self.seq_steps)} steps x "
                  f"{self._seq_reps()}\n")
        self._seq_start_step(0)
        self._seq_tick()

    def _seq_reps(self):
        try:
            return max(1, int(self.seq_repeat.get()))
        except (tk.TclError, ValueError):
            return 1

    def _seq_start_step(self, i):
        if i >= len(self.seq_steps):
            if self.seq_loop < self._seq_reps():
                self.seq_loop += 1
                i = 0
            else:
                self._seq_finish("done")
                return
        self.seq_idx = i
        self._seq_refresh()
        s = self.seq_steps[i]
        typ = s["type"]
        if typ == "RC":
            if s["ch"] == CH_YAW:
                self._stop_heading("sequence yaw step")
            if s["ch"] == CH_HEAVE:
                self._stop_depth("sequence heave step")
            self._set_axis(s["ch"], s["pwm"])
        elif typ == "Neutral":
            for _, ch in AXES:
                self._set_axis(ch, 1500)
        elif typ == "Command":
            self.send(s["cmd"])
        elif typ == "Mode":
            self._rc_flush()         # e.g. heave re-centred before ALT_HOLD takes over
            self.send(f"mode {s['mode']}")
            self._log(f"[seq] step {i + 1}: mode {s['mode']} - waiting for the "
                      f"Pixhawk to confirm\n")
            self.seq_phase = "mode"
            self.seq_end = time.time() + self.SEQ_MODE_TIMEOUT
            self._seq_mode_poll(i)
            return
        self._log(f"[seq] step {i + 1}: {typ} {self._seq_describe(s)} "
                  f"for {s['dur']:g} s\n")
        self._seq_wait("run", s["dur"], lambda: self._seq_end_step(i))

    def _seq_mode_poll(self, i):
        """Hold the sequence until the heartbeat shows the requested mode."""
        s = self.seq_steps[i]
        snap, hdg = self._telem_snapshot()
        if snap is None or hdg is None:
            # no live telemetry to confirm with - carry on after the duration
            self._log(f"[seq] no telemetry - cannot confirm mode {s['mode']}, "
                      f"continuing\n")
        elif snap["mode"] != s["mode"]:
            if time.time() < self.seq_end:
                self.seq_job = self.after(100, lambda: self._seq_mode_poll(i))
                return
            self.neutral_all()               # also aborts the sequence
            msg = (f"mode {s['mode']} not accepted (still {snap['mode']}) - "
                   f"sequence stopped")
            self.seq_status.configure(text=f"Idle - {msg}")
            self._log(f"[seq] {msg}\n")
            return
        else:
            self._log(f"[seq] mode {s['mode']} confirmed\n")
        self._seq_wait("run", s["dur"], lambda: self._seq_end_step(i))

    def _seq_end_step(self, i):
        s = self.seq_steps[i]
        if s["type"] == "RC" and s.get("center", True):
            self._set_axis(s["ch"], 1500)
        self._seq_wait("delay", s["delay"], lambda: self._seq_start_step(i + 1))

    def _seq_wait(self, phase, secs, then):
        self.seq_phase = phase
        self.seq_end = time.time() + secs
        self.seq_job = self.after(int(secs * 1000), then)

    def _seq_tick(self):
        """Status line: step, phase and time left."""
        if self.seq_idx < 0:
            return
        left = max(0.0, self.seq_end - time.time())
        rep = self._seq_reps()
        loop = f"  pass {self.seq_loop}/{rep}" if rep > 1 else ""
        what = {"run": "running", "delay": "delay",
                "mode": "waiting for mode"}.get(self.seq_phase, "")
        self.seq_status.configure(
            text=f"Step {self.seq_idx + 1}/{len(self.seq_steps)}  {what}  "
                 f"{left:4.1f} s{loop}")
        self._every("seq_ui", 100, self._seq_tick)

    def _seq_finish(self, reason):
        if self.seq_job is not None:
            try:
                self.after_cancel(self.seq_job)
            except (tk.TclError, ValueError):
                pass
            self.seq_job = None
        was_running = self.seq_idx >= 0
        self.seq_idx = -1
        self._seq_refresh()
        self.seq_status.configure(text=f"Idle - {reason}")
        if was_running:
            self._log(f"[seq] {reason}\n")

    def _seq_abort(self, reason="stopped"):
        """Called from neutral_all: stop the runner (neutral_all centres the rc)."""
        if self.seq_idx >= 0:
            self._seq_finish(reason)

    # ======================================================================
    # Auto Tune tab - direction check (MANUAL) + step-response tuning (STABILIZE)
    # ======================================================================
    # axis -> (rc channel, telemetry angle key or None, telemetry rate key, param code)
    AT_AXES = {"roll": (CH_ROLL, "roll", "p", "RLL"),
               "pitch": (CH_PITCH, "pitch", "q", "PIT"),
               "yaw": (CH_YAW, None, "r", "YAW")}
    # gain limits: (min, max) per parameter kind, roll/pitch and yaw
    AT_LIMITS = {"RP": {"ANG": (1.0, 12.0), "P": (0.01, 0.35), "I": (0.01, 0.5),
                        "D": (0.0, 0.012)},
                 "YAW": {"ANG": (1.0, 12.0), "P": (0.02, 0.6), "I": (0.002, 0.2),
                         "D": (0.0, 0.0)}}

    def _tab_autotune(self, nb):
        sf = ScrollFrame(nb)
        nb.add(sf, text="Auto Tune")
        t = sf.body
        self.at_gen = None           # running test script (generator), None = idle
        self.at_job = None
        self.at_wait = 0.0
        self.at_buf = None           # samples being recorded, None = not recording
        self.at_start_gains = {}

        ttk.Label(t, style="Hint.TLabel", wraplength=660, justify="left",
                  text="Automatic roll / pitch / yaw tuning. Put the vehicle in open "
                       "water, ARMED, with room to tilt and turn. 1) DIRECTION CHECK "
                       "(runs in MANUAL) gives short roll / pitch / yaw pulses and "
                       "checks the vehicle turns the commanded way - if an axis is "
                       "reversed no PID value can work, so tuning is refused. "
                       "2) AUTO TUNE (runs in STABILIZE) tilts or turns the vehicle a "
                       "little, lets go, measures how it comes back and adjusts Rate P, "
                       "Rate D, Angle P and Rate I, up to 'Max rounds' times per axis. "
                       "It aborts on too much tilt, disarm or lost telemetry; STOP / "
                       "Space / E-STOP abort too. Keep a hand on E-STOP."
                  ).pack(anchor="w")

        opt = ttk.LabelFrame(t, text="Settings", padding=6)
        opt.pack(fill="x", pady=(8, 0))
        self.at_axis_vars = {}
        for i, name in enumerate(("roll", "pitch", "yaw")):
            v = tk.BooleanVar(value=True)
            self.at_axis_vars[name] = v
            ttk.Checkbutton(opt, text=name.capitalize(), variable=v
                            ).grid(row=0, column=i, sticky="w", padx=(0, 12))
        self.at_step = tk.IntVar(value=120)
        self.at_rounds = tk.IntVar(value=8)
        self.at_limit = tk.IntVar(value=35)
        for i, (lab, var, lo, hi, inc) in enumerate(
                (("Step size (PWM)", self.at_step, 60, 250, 10),
                 ("Max rounds / axis", self.at_rounds, 1, 15, 1),
                 ("Abort tilt (deg)", self.at_limit, 15, 60, 5))):
            ttk.Label(opt, text=lab).grid(row=1, column=2 * i, sticky="w", pady=(6, 0))
            ttk.Spinbox(opt, from_=lo, to=hi, increment=inc, textvariable=var,
                        width=6).grid(row=1, column=2 * i + 1, sticky="w",
                                      padx=(4, 14), pady=(6, 0))

        bf = ttk.Frame(t)
        bf.pack(fill="x", pady=8)
        self._big_button(bf, "1  DIRECTION CHECK\n(MANUAL)", "#2980b9",
                         lambda: self._at_start("check"), width=18).pack(side="left", padx=3)
        self._big_button(bf, "2  AUTO TUNE\n(STABILIZE)", "#27ae60",
                         lambda: self._at_start("tune"), width=18).pack(side="left", padx=3)
        self._big_button(bf, "STOP", "#c0392b", lambda: self._at_abort("stopped by user"),
                         width=8).pack(side="left", padx=3)
        ttk.Button(bf, text="Restore start\ngains", command=self._at_restore
                   ).pack(side="left", padx=8)
        self.at_status = ttk.Label(t, text="Idle", font=("DejaVu Sans Mono", 10, "bold"))
        self.at_status.pack(anchor="w")
        self.at_text = tk.Text(t, height=18, width=96, bg="#0d1117", fg="#c9d1d9",
                               font=("DejaVu Sans Mono", 9), state="disabled")
        self.at_text.pack(fill="both", expand=True, pady=(6, 0))

    # ---------- small helpers ----------
    def _at_say(self, line):
        self.at_text.configure(state="normal")
        self.at_text.insert("end", line + "\n")
        self.at_text.see("end")
        self.at_text.configure(state="disabled")
        self._log(f"[autotune] {line}\n")

    def _at_param(self, name):
        live = self.telem.params([name]) if self.telem else {}
        return live[name][0] if name in live else None

    def _at_set(self, name, value):
        value = float(f"{value:.4g}")
        self.send(f"param set {name} {value:g}")
        if name in self.pid_rows:               # keep the PID tab box in step
            self.pid_rows[name][0].set(f"{value:g}")
        return value

    def _at_gain_names(self, code):
        return {"ANG": f"ATC_ANG_{code}_P", "P": f"ATC_RAT_{code}_P",
                "I": f"ATC_RAT_{code}_I", "D": f"ATC_RAT_{code}_D"}

    def _at_center(self):
        for _, ch in AXES:
            self._set_axis(ch, 1500)

    # ---------- start / stop ----------
    def _at_start(self, kind):
        if self.at_gen is not None or self._task_busy("Auto Tune"):
            return
        if not self.backend or not self.backend.running():
            messagebox.showwarning("Auto Tune", "Launch MAVProxy first.")
            return
        s, hdg = self._telem_snapshot()
        if not s or hdg is None or s.get("p") is None:
            messagebox.showwarning("Auto Tune", "No live attitude telemetry.")
            return
        if not s["armed"]:
            messagebox.showwarning("Auto Tune", "Arm the vehicle first (in the water).")
            return
        axes = [a for a, v in self.at_axis_vars.items() if v.get()]
        if not axes:
            messagebox.showwarning("Auto Tune", "Tick at least one axis.")
            return
        what = ("give short roll / pitch / yaw pulses in MANUAL" if kind == "check"
                else "tilt / turn the vehicle repeatedly in STABILIZE and change "
                     "its roll / pitch / yaw gains")
        if not messagebox.askokcancel("Auto Tune", f"This will {what}.\n\nAxes: "
                                      f"{', '.join(axes)}\nVehicle in open water, "
                                      f"armed, hand on E-STOP?"):
            return
        self._seq_abort("auto-tune")
        self._stop_heading("auto-tune")
        self._stop_depth("auto-tune")
        if kind == "tune":
            self.at_start_gains = {}
            for a in axes:
                for n in self._at_gain_names(self.AT_AXES[a][3]).values():
                    v = self._at_param(n)
                    if v is not None:
                        self.at_start_gains[n] = v
        self.at_text.configure(state="normal")
        self.at_text.delete("1.0", "end")
        self.at_text.configure(state="disabled")
        self.at_gen = (self._at_check_script(axes) if kind == "check"
                       else self._at_tune_script(axes))
        self.at_wait = 0.0
        self.at_buf = None
        self._at_tick()

    def _at_abort(self, reason):
        if getattr(self, "at_gen", None) is None:
            return
        self.at_gen = None
        self.at_buf = None
        if self.at_job is not None:
            try:
                self.after_cancel(self.at_job)
            except (tk.TclError, ValueError):
                pass
            self.at_job = None
        self._at_center()
        self.at_status.configure(text=f"Stopped - {reason}")
        self._at_say(f"STOPPED: {reason}")

    def _at_restore(self):
        if not self.at_start_gains:
            messagebox.showinfo("Auto Tune", "No start gains stored yet.")
            return
        for i, (n, v) in enumerate(self.at_start_gains.items()):
            self.after(i * 60, lambda n=n, v=v: self._at_set(n, v))
        self._at_say("restored the gains from before the auto-tune: " +
                     ", ".join(f"{n}={v:g}" for n, v in self.at_start_gains.items()))

    def _at_tick(self):
        """20 Hz driver: safety checks, sample recording, run the script."""
        if self.at_gen is None:
            return
        s, hdg = self._telem_snapshot()
        if not s or hdg is None or s.get("p") is None:
            self._at_abort("telemetry lost")
            return
        if not s["armed"]:
            self._at_abort("vehicle disarmed")
            return
        try:
            lim = float(self.at_limit.get())
        except (tk.TclError, ValueError):
            lim = 35.0
        if abs(s["roll"]) > lim or abs(s["pitch"]) > lim:
            self._at_abort(f"tilt {s['roll']:+.0f}/{s['pitch']:+.0f} deg over the "
                           f"{lim:.0f} deg limit")
            if s["mode"] != "MANUAL":
                self.send("mode MANUAL")
            return
        if self.at_buf is not None:
            self.at_buf.append((time.time(), s["roll"], s["pitch"], hdg,
                                s["p"], s["q"], s["r"]))
        if time.time() >= self.at_wait:
            try:
                delay = next(self.at_gen)
            except StopIteration:
                self.at_gen = None
                self._at_center()
                return
            except RuntimeError as e:
                self._at_abort(str(e))
                return
            self.at_wait = time.time() + delay
        self.at_job = self.after(50, self._at_tick)

    def _at_mode(self, mode):
        """Script helper: switch mode and wait for the heartbeat to confirm it."""
        self._at_center()
        self._rc_flush()
        self.send(f"mode {mode}")
        t0 = time.time()
        while time.time() - t0 < 4.0:
            s, _ = self._telem_snapshot()
            if s and s["mode"] == mode:
                return
            yield 0.1
        raise RuntimeError(f"mode {mode} not accepted")

    def _at_record(self, secs):
        """Script helper: record samples for `secs`; returns them."""
        self.at_buf = []
        yield secs
        buf, self.at_buf = self.at_buf, None
        return buf

    # ---------- 1) direction check ----------
    def _at_check_script(self, axes):
        step = int(self.at_step.get())
        self.at_status.configure(text="Direction check - switching to MANUAL")
        yield from self._at_mode("MANUAL")
        reversed_axes = []
        for a in axes:
            ch, _, rk, _ = self.AT_AXES[a]
            k = {"p": 4, "q": 5, "r": 6}[rk]
            resp = {}
            for sign in (+1, -1):
                self.at_status.configure(text=f"Direction check - {a} "
                                              f"{'+' if sign > 0 else '-'} pulse")
                self._at_center()
                base = yield from self._at_record(0.6)
                self._set_axis(ch, 1500 + sign * step)
                pulse = yield from self._at_record(0.7)
                self._set_axis(ch, 1500)
                yield 1.2                                  # let it stop
                b = sum(x[k] for x in base) / max(1, len(base))
                late = [x[k] for x in pulse if x[0] >= pulse[-1][0] - 0.35] or [b]
                resp[sign] = sum(late) / len(late) - b
            diff = resp[+1] - resp[-1]
            if abs(diff) < 3.0:
                verdict = "NO CLEAR RESPONSE (raise the step size?)"
            elif diff > 0:
                verdict = "OK"
            else:
                verdict = "REVERSED"
                reversed_axes.append(a)
            self._at_say(f"{a:5s}: + pulse -> {resp[+1]:+6.1f} deg/s, - pulse -> "
                         f"{resp[-1]:+6.1f} deg/s   => {verdict}")
        self._at_center()
        if reversed_axes:
            msg = (f"REVERSED: {', '.join(reversed_axes)}. The motor matrix turns these "
                   f"axes the wrong way, so STABILIZE pushes away from level and no PID "
                   f"value can fix it. Flash firmware/ardusub_stabilize_fix.apj (roll / "
                   f"pitch / yaw signs flipped) and run this check again.")
            self.at_status.configure(text="Direction check FAILED - see below")
        else:
            msg = "All checked axes turn the commanded way - AUTO TUNE can be used."
            self.at_status.configure(text="Direction check OK")
        self._at_say(msg)
        self.at_last_check = (time.time(), reversed_axes)

    # ---------- 2) step-response tuning ----------
    def _at_metrics(self, a, hold, after):
        """Response after letting go: overshoot, settling, oscillation, shake, error."""
        _, ak, rk, _ = self.AT_AXES[a]
        k = {"roll": 1, "pitch": 2}.get(ak)
        rkk = {"p": 4, "q": 5, "r": 6}[rk]
        t0 = after[0][0]
        if k is not None:                               # roll / pitch: angle back to 0
            e = [(x[0] - t0, x[k]) for x in after]
            a0 = e[0][1]
            if abs(a0) < 2.0:
                return {"small": True, "a0": a0}
            sgn = 1 if a0 > 0 else -1
            band = max(1.5, 0.12 * abs(a0))
            overshoot = max(0.0, -min(v * sgn for _, v in e)) / abs(a0)
            steady = sum(abs(v) for tt, v in e if tt >= e[-1][0] - 1.0) / \
                max(1, sum(1 for tt, _ in e if tt >= e[-1][0] - 1.0))
            unit = "deg"
        else:                                           # yaw: turn rate back to 0
            r_hold = [x[rkk] for x in hold if x[0] >= hold[-1][0] - 0.3]
            a0 = sum(r_hold) / max(1, len(r_hold))
            if abs(a0) < 8.0:
                return {"small": True, "a0": a0}
            e = [(x[0] - t0, x[rkk]) for x in after]
            sgn = 1 if a0 > 0 else -1
            band = max(4.0, 0.15 * abs(a0))
            overshoot = max(0.0, -min(v * sgn for _, v in e)) / abs(a0)
            last = [x for x in after if x[0] >= after[-1][0] - 1.5]
            steady = abs(wrap180(last[-1][3] - last[0][3])) / 1.5 if len(last) > 1 else 0
            unit = "deg/s"
        settle = 0.0
        for tt, v in e:
            if abs(v) > band:
                settle = tt
        crossings, prev = 0, 0
        for _, v in e:
            if abs(v) > band:
                s_ = 1 if v > 0 else -1
                if prev and s_ != prev:
                    crossings += 1
                prev = s_
        rates = [x[rkk] for x in hold + after]
        sm = [sum(rates[max(0, i - 2):i + 3]) / len(rates[max(0, i - 2):i + 3])
              for i in range(len(rates))]
        shake = (sum((r - m) ** 2 for r, m in zip(rates, sm)) / max(1, len(rates))) ** 0.5
        return {"small": False, "a0": a0, "overshoot": overshoot, "settle": settle,
                "crossings": crossings, "shake": shake, "steady": steady, "unit": unit}

    def _at_tune_script(self, axes):
        chk = getattr(self, "at_last_check", None)
        if not chk or time.time() - chk[0] > 3600 or chk[1]:
            self._at_say("NOTE: run DIRECTION CHECK first (no passed check in the last "
                         "hour). Tuning a reversed axis makes it worse.")
            raise RuntimeError("direction check needed first")
        step = int(self.at_step.get())
        rounds = max(1, int(self.at_rounds.get()))
        self.at_status.configure(text="Auto tune - switching to STABILIZE")
        yield from self._at_mode("STABILIZE")
        summary = {}
        for a in axes:
            ch, _, _, code = self.AT_AXES[a]
            names = self._at_gain_names(code)
            lim = self.AT_LIMITS["YAW" if a == "yaw" else "RP"]
            g = {kind: self._at_param(n) for kind, n in names.items()}
            if any(v is None for v in g.values()):
                self._at_say(f"{a}: gains not read from the vehicle yet - press 'Read "
                             f"from vehicle' on the PID tab, skipping {a}")
                continue
            self._at_say(f"--- {a.upper()} start: " +
                         "  ".join(f"{k}={v:g}" for k, v in g.items()))
            ceiling, best, sign = False, None, +1
            for rnd in range(1, rounds + 1):
                self.at_status.configure(text=f"Auto tune - {a} round {rnd}/{rounds}")
                self._at_center()
                yield 1.5                                   # settle
                self._set_axis(ch, 1500 + sign * step)
                hold = yield from self._at_record(1.0 if a == "yaw" else 1.5)
                self._set_axis(ch, 1500)
                after = yield from self._at_record(4.0)
                sign = -sign
                m = self._at_metrics(a, hold, after)
                if m["small"]:
                    step = min(250, int(step * 1.4))
                    self._at_say(f"{a} r{rnd}: response too small ({m['a0']:+.1f}) - "
                                 f"step size -> {step}")
                    continue
                score = m["settle"] + 2 * m["overshoot"] + m["crossings"] + m["shake"] / 10
                if best is None or score < best[0]:
                    best = (score, dict(g))
                line = (f"{a} r{rnd}: start {m['a0']:+5.1f}  overshoot "
                        f"{100 * m['overshoot']:3.0f}%  settle {m['settle']:3.1f}s  "
                        f"swings {m['crossings']}  shake {m['shake']:4.1f}  "
                        f"left {m['steady']:3.1f}{m['unit']}")
                change = None
                if m["shake"] > 12 or m["crossings"] >= 2:
                    ceiling = True
                    change = [("P", g["P"] * 0.75)] + ([("D", g["D"] * 0.8)]
                                                       if g["D"] > 0 else [])
                    why = "oscillating -> lower Rate P"
                elif m["overshoot"] > 0.25:
                    if lim["D"][1] > 0 and g["D"] < lim["D"][1]:
                        change, why = [("D", max(g["D"] * 1.3, 0.001))], \
                            "overshoot -> more Rate D"
                    else:
                        change, why = [("ANG", g["ANG"] * 0.85)], "overshoot -> less Angle P"
                elif m["settle"] > 1.5:
                    if not ceiling and g["P"] < lim["P"][1]:
                        change, why = [("P", g["P"] * 1.25)], "slow -> more Rate P"
                    else:
                        change, why = [("ANG", g["ANG"] * 1.15)], "slow -> more Angle P"
                elif m["steady"] > 1.5:
                    change, why = [("I", g["I"] * 1.3)], "leftover error -> more Rate I"
                if change is None:
                    self._at_say(line + "   => GOOD")
                    best = (score, dict(g))
                    break
                for kind, v in change:
                    lo, hi = lim[kind]
                    g[kind] = self._at_set(names[kind], min(hi, max(lo, v)))
                self._at_say(line + f"   => {why}: " +
                             ", ".join(f"{k}={g[k]:g}" for k, _ in change))
                yield 0.5                                   # let the new gain apply
            if best and best[1] != g:                       # keep the best round
                for kind, v in best[1].items():
                    self._at_set(names[kind], v)
                    yield 0.1
                g = best[1]
                self._at_say(f"{a}: kept the best round's gains")
            summary[a] = g
            self._at_say(f"--- {a.upper()} result: " +
                         "  ".join(f"{k}={v:g}" for k, v in g.items()))
        self._at_center()
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            time.strftime("autotune_%Y%m%d_%H%M.json"))
        try:
            with open(path, "w") as f:
                json.dump({"saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "start": self.at_start_gains,
                           "params": {self._at_gain_names(self.AT_AXES[a][3])[k]: v
                                      for a, g in summary.items() for k, v in g.items()}},
                          f, indent=2)
            self._at_say(f"saved to {path} (PID tab: Load set... to reuse)")
        except OSError as e:
            self._at_say(f"could not save results: {e}")
        self.at_status.configure(text="Auto tune finished")

    def _tab_motors(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Motors")

        ttk.Label(t, text="Uses MAVProxy `motortest <n> 1 <pwm> <sec>`. ArduSub normally "
                          "requires the vehicle to be ARMED. Keep hands clear of props!",
                  style="Hint.TLabel", wraplength=460).grid(row=0, column=0, columnspan=4, sticky="w")

        ttk.Label(t, text="PWM:").grid(row=1, column=0, sticky="w", pady=6)
        self.mt_pwm = tk.IntVar(value=1600)
        tk.Scale(t, from_=1100, to=1900, orient="horizontal", resolution=10, length=260,
                 variable=self.mt_pwm).grid(row=1, column=1, columnspan=2, sticky="w")

        ttk.Label(t, text="Duration (s):").grid(row=2, column=0, sticky="w")
        self.mt_dur = tk.IntVar(value=2)
        ttk.Spinbox(t, from_=1, to=10, textvariable=self.mt_dur, width=5).grid(row=2, column=1, sticky="w")

        grid = ttk.LabelFrame(t, text="Thrusters (MOT_n_DIRECTION = reverse)", padding=6)
        grid.grid(row=3, column=0, columnspan=4, sticky="ew", pady=10)
        self.rev_vars = {}
        for i in range(1, NUM_MOTORS + 1):
            row, col = (i - 1) // 2, ((i - 1) % 2) * 3
            ttk.Button(grid, text=f"Test M{i}", width=10,
                       command=lambda i=i: self.motor_test(i)).grid(row=row, column=col, padx=4, pady=3)
            v = tk.BooleanVar(value=False)
            self.rev_vars[i] = v
            ttk.Checkbutton(grid, text="Reverse", variable=v,
                            command=lambda i=i: self.send(
                                f"param set MOT_{i}_DIRECTION {-1 if self.rev_vars[i].get() else 1}")
                            ).grid(row=row, column=col + 1, padx=(0, 20))

        sf = ttk.Frame(t)
        sf.grid(row=4, column=0, columnspan=4, sticky="w")
        ttk.Button(sf, text="Test all in order", command=self.test_all).pack(side="left", padx=3)
        ttk.Button(sf, text="Cancel sequence", command=self.cancel_sequence).pack(side="left", padx=3)
        ttk.Button(sf, text="Show MOT_* params",
                   command=lambda: self.send("param show MOT_*")).pack(side="left", padx=3)

        ff = ttk.LabelFrame(t, text="Frame", padding=6)
        ff.grid(row=5, column=0, columnspan=4, sticky="ew", pady=10)
        ttk.Button(ff, text="Set FRAME_CONFIG = 7 (CUSTOM)",
                   command=lambda: self.send("param set FRAME_CONFIG 7")).pack(side="left", padx=3)
        ttk.Button(ff, text="Show FRAME_CONFIG",
                   command=lambda: self.send("param show FRAME_CONFIG")).pack(side="left", padx=3)
        ttk.Label(ff, text="(reboot after changing)", style="Hint.TLabel").pack(side="left", padx=6)

    # ======================================================================
    # PID tuning - ArduSub's own control gains, read back live from the vehicle
    # ======================================================================
    def _tab_pid(self, nb):
        sf = ScrollFrame(nb)
        nb.add(sf, text="PID Tuning")
        t = sf.body

        top = ttk.Frame(t)
        top.pack(fill="x")
        ttk.Button(top, text="Read from vehicle", command=self._pid_refresh
                   ).pack(side="left", padx=3)
        self._big_button(top, "WRITE CHANGED", "#27ae60", self._pid_write_changed,
                         width=14).pack(side="left", padx=3)
        ttk.Button(top, text="Undo edits", command=self._pid_revert
                   ).pack(side="left", padx=3)
        ttk.Button(top, text="Save set...", command=self._pid_save
                   ).pack(side="left", padx=(16, 3))
        ttk.Button(top, text="Load set...", command=self._pid_load
                   ).pack(side="left", padx=3)
        self.pid_status = ttk.Label(t, text="waiting for parameters",
                                    style="Hint.TLabel")
        self.pid_status.pack(anchor="w", pady=(4, 0))
        ttk.Label(t, style="Hint.TLabel", justify="left", wraplength=660,
                  text="Each row is:  gain name  -  value on the vehicle  -  the box "
                       "you type a new value into.  Values are read back live over "
                       "MAVLink and written with `param set`, so every change shows "
                       "up in the terminal.  Edited boxes turn yellow until you "
                       "write them.  Tune in the water, one gain at a time, P first, "
                       "and keep a hand on E-STOP."
                  ).pack(anchor="w", pady=(2, 6))

        self.pid_rows = {}          # param name -> (StringVar, value label, entry)
        for title, note, rows in PID_GROUPS:
            gf = ttk.LabelFrame(t, text=title, padding=6)
            gf.pack(fill="x", pady=4)
            if note:
                ttk.Label(gf, style="Hint.TLabel", text=note,
                          wraplength=640).grid(row=0, column=0, columnspan=8,
                                               sticky="w", pady=(0, 4))
            for i, (name, label) in enumerate(rows):
                r, c = 1 + i // 2, (i % 2) * 4
                ttk.Label(gf, text=label).grid(row=r, column=c, sticky="w", pady=1)
                cur = ttk.Label(gf, text="-", width=9, anchor="e",
                                font=("DejaVu Sans Mono", 10, "bold"))
                cur.grid(row=r, column=c + 1, sticky="e", padx=(6, 2))
                var = tk.StringVar()
                ent = tk.Entry(gf, textvariable=var, width=9,
                               font=("DejaVu Sans Mono", 10))
                ent.grid(row=r, column=c + 2, padx=2)
                ent.bind("<Return>", lambda e, n=name: self._pid_write_one(n))
                ttk.Button(gf, text="Set", width=4,
                           command=lambda n=name: self._pid_write_one(n)
                           ).grid(row=r, column=c + 3, padx=(0, 14))
                self.pid_rows[name] = [var, cur, ent, None]   # [var,label,entry,vehicle]

        yl = ttk.LabelFrame(t, text="Yaw lock (GUI)  -  hold the heading you were "
                                    "facing (not stored on the vehicle)", padding=6)
        yl.pack(fill="x", pady=4)
        ttk.Label(yl, style="Hint.TLabel", wraplength=640,
                  text="Kp = how hard it steers back per degree of error; Ki = removes "
                       "a steady turn (e.g. while driving forward); Kd = brakes the "
                       "turn so it doesn't swing past. Min offset must be above the "
                       "RC4 dead zone (40). Same boxes as on the Navigation tab."
                  ).grid(row=0, column=0, columnspan=8, sticky="w", pady=(0, 4))
        self._yaw_lock_gain_boxes(yl, row=1)

        gui = ttk.LabelFrame(t, text="GUI hold controllers (not stored on the "
                                     "vehicle - these are this program's own loops)",
                             padding=6)
        gui.pack(fill="x", pady=4)
        ttk.Label(gui, style="Hint.TLabel", wraplength=640,
                  text="The heading boxes are also on the Navigation tab; the depth "
                       "hold gains are only here (the Depth tab keeps just RESET + depth)."
                  ).grid(row=0, column=0, columnspan=8, sticky="w", pady=(0, 4))
        mirror = (("Depth Kp (PWM/m)", self.dh_kp), ("Depth Ki", self.dh_ki),
                  ("Depth Kd (brake, PWM per m/s)", self.dh_kd), ("Depth max offset", self.dh_max),
                  ("Depth hover PWM", self.dh_hover), ("Depth tolerance (m)", self.dh_tol),
                  ("Heading Kp (PWM/deg)", self.hc_kp), ("Heading max offset", self.hc_max),
                  ("Heading min offset", self.hc_min), ("Heading tol (deg)", self.hc_tol))
        for i, (label, var) in enumerate(mirror):
            r, c = 1 + i // 2, (i % 2) * 2
            ttk.Label(gui, text=label).grid(row=r, column=c, sticky="w", pady=1)
            ttk.Spinbox(gui, from_=0, to=2000, increment=1, textvariable=var,
                        width=9).grid(row=r, column=c + 1, padx=(6, 24), pady=1)

    # ---------- PID helpers ----------
    def _pid_names(self):
        return [n for _, _, rows in PID_GROUPS for n, _ in rows]

    def _pid_refresh(self):
        """Ask the vehicle for each PID parameter, spaced out so MAVProxy copes."""
        if not self.backend or not self.backend.running():
            messagebox.showwarning("PID", "Launch MAVProxy first.")
            return
        names = self._pid_names()
        for i, name in enumerate(names):
            self.after(i * 60, lambda n=name: self.send(f"param fetch {n}"))
        self.pid_status.configure(text=f"requested {len(names)} parameters ...")

    def _pid_write_one(self, name):
        var, _, _, vehicle = self.pid_rows[name]
        txt = var.get().strip()
        if not txt:
            return
        try:
            val = float(txt)
        except ValueError:
            messagebox.showwarning("PID", f"{name}: '{txt}' is not a number.")
            return
        if vehicle is not None and abs(val - vehicle) < 1e-9:
            return                                  # nothing to write
        self.send(f"param set {name} {val:g}")
        self._log(f"[pid] {name}: {vehicle if vehicle is not None else '?'} -> {val:g}\n")

    def _pid_changed(self):
        out = []
        for name, (var, _, _, vehicle) in self.pid_rows.items():
            txt = var.get().strip()
            if not txt:
                continue
            try:
                val = float(txt)
            except ValueError:
                continue
            if vehicle is None or abs(val - vehicle) > 1e-9:
                out.append((name, val, vehicle))
        return out

    def _pid_write_changed(self):
        changed = self._pid_changed()
        if not changed:
            messagebox.showinfo("PID", "Nothing has been edited.")
            return
        lines = "\n".join(f"  {n}:  {'?' if v is None else f'{v:g}'}  ->  {x:g}"
                          for n, x, v in changed)
        if not messagebox.askokcancel("Write PID gains",
                                      f"Write {len(changed)} parameter(s) to the "
                                      f"vehicle?\n\n{lines}"):
            return
        for i, (name, val, _) in enumerate(changed):
            self.after(i * 60, lambda n=name, v=val: self.send(f"param set {n} {v:g}"))
        self._log(f"[pid] writing {len(changed)} parameter(s)\n")

    def _pid_revert(self):
        for name, row in self.pid_rows.items():
            row[0].set("" if row[3] is None else f"{row[3]:g}")

    def _pid_save(self):
        vals = {}
        for name, (var, _, _, vehicle) in self.pid_rows.items():
            txt = var.get().strip()
            try:
                vals[name] = float(txt) if txt else vehicle
            except ValueError:
                vals[name] = vehicle
        vals = {k: v for k, v in vals.items() if v is not None}
        if not vals:
            messagebox.showinfo("PID", "No values to save yet.")
            return
        path = filedialog.asksaveasfilename(
            title="Save PID set", defaultextension=".json",
            initialdir=os.path.dirname(os.path.abspath(__file__)),
            initialfile="sauvc_pids.json",
            filetypes=[("PID set", "*.json"), ("All files", "*")])
        if not path:
            return
        try:
            with open(path, "w") as f:
                json.dump({"saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "params": vals}, f, indent=2, sort_keys=True)
        except OSError as e:
            messagebox.showerror("PID", str(e))
            return
        self._log(f"[pid] saved {len(vals)} gains to {path}\n")
        self.pid_status.configure(text=f"saved {len(vals)} gains to {path}")

    def _pid_load(self):
        path = filedialog.askopenfilename(
            title="Load PID set",
            initialdir=os.path.dirname(os.path.abspath(__file__)),
            filetypes=[("PID set", "*.json"), ("All files", "*")])
        if not path:
            return
        try:
            with open(path) as f:
                data = json.load(f)
        except (OSError, ValueError) as e:
            messagebox.showerror("PID", str(e))
            return
        vals = data.get("params", data)
        if not isinstance(vals, dict):
            messagebox.showerror("PID", "That file has no parameter list.")
            return
        n = 0
        for name, val in vals.items():
            if name in self.pid_rows:
                try:
                    self.pid_rows[name][0].set(f"{float(val):g}")
                    n += 1
                except (TypeError, ValueError):
                    pass
        self._log(f"[pid] loaded {n} gains from {path} - press WRITE CHANGED "
                  f"to send them\n")
        old = sorted(PSC_OLD_NAMES & set(vals))
        if old:
            self._log(f"[pid] skipped pre-4.7 names {', '.join(old)} - ArduSub 4.7 "
                      f"renamed them to PSC_D_* / PSC_NE_* with new scaling, so "
                      f"re-tune those gains instead of copying the old values\n")
        self.pid_status.configure(
            text=f"loaded {n} gains from {os.path.basename(path)} - "
                 f"not written yet")

    def _pid_loop(self):
        """Refresh the vehicle column and mark the boxes the user has edited."""
        if not self.pid_rows or not self.pid_status.winfo_ismapped():
            self._every("pid", 1000, self._pid_loop)
            return
        live = self.telem.params(self._pid_names()) if self.telem else {}
        for name, row in self.pid_rows.items():
            var, lbl, ent, _ = row
            if name in live:
                val = live[name][0]
                row[3] = val
                lbl.configure(text=f"{val:g}", foreground="")
                if not var.get().strip():
                    var.set(f"{val:g}")
            else:
                lbl.configure(text="-", foreground="#c0392b")
            txt = var.get().strip()
            try:
                edited = txt != "" and (row[3] is None
                                        or abs(float(txt) - row[3]) > 1e-9)
            except ValueError:
                edited = True
            ent.configure(bg="#fff3bf" if edited else "white")

        changed = len(self._pid_changed())
        known = sum(1 for n in self._pid_names() if n in live)
        total = self.telem.param_count() if self.telem else 0
        msg = f"{known}/{len(self.pid_rows)} PID values from the vehicle"
        if total:
            msg += f"   ({total} parameters cached)"
        if changed:
            msg += f"   -   {changed} edited, not written"
        elif known < len(self.pid_rows):
            msg += "   -   press 'Read from vehicle' (or wait for MAVProxy's fetch)"
        self.pid_status.configure(text=msg,
                                  foreground="#b8860b" if changed else "")
        self._every("pid", 500, self._pid_loop)

    # ---------- backend control ----------
    def launch(self):
        if self.backend and self.backend.running():
            if not messagebox.askyesno("Running", "MAVProxy is already running. Restart it?"):
                return
            self.stop_backend()

        master = self.master_var.get().strip()

        cmd = mavproxy_base_cmd() + ["--master", master]
        if not master.startswith(("udp", "tcp")):
            cmd += ["--baudrate", self.baud_var.get().strip()]
        try:
            cmd += shlex.split(self.extra_var.get())
        except ValueError as e:
            messagebox.showerror("Extra args", str(e))
            return

        if HAVE_PYMAVLINK:
            # the GUI asks for the fast messages it needs itself (see
            # TelemetryListener.WANT); streaming *everything* at 10 Hz just
            # loads MAVProxy and the GUI on the Jetson
            cmd += ["--streamrate", "4",
                    "--out", f"udpout:127.0.0.1:{TELEM_PORT}"]
            if self.telem is None:
                self.telem = TelemetryListener(TELEM_PORT)
                self.telem.start()
        else:
            self._log("[pymavlink not found - HUD and depth hold disabled]\n")

        cls = TmuxBackend if self.mode_var.get() == "tmux" else EmbeddedBackend
        self.backend = cls(self.out_q.put)
        self._log(f"$ {shlex.join(cmd)}\n")
        try:
            self.backend.start(cmd)
        except Exception as e:
            self.backend = None
            messagebox.showerror("Launch failed", str(e))
            return
        self.rc_last.clear()

    def stop_backend(self):
        for tab in self.task_tabs:
            tab.abort("MAVProxy stopped")
        self._stop_heading("MAVProxy stopped")
        self._seq_abort("MAVProxy stopped")
        self._stop_depth("MAVProxy stopped")
        if self.backend:
            self.backend.stop()
            self._log("[MAVProxy stopped]\n")
        self.backend = None

    def send(self, line):
        backend = self.backend
        if not backend or not backend.running():
            self._log(f"[not connected] {line}\n")
            return False
        self.send_q.put((backend, line))
        if not backend.echoes:
            self._log(f"> {line}\n")
        return True

    def _send_worker(self):
        """Writes queued commands to MAVProxy off the GUI thread.  If it falls
        behind, only the newest `rc N <pwm>` per channel is sent - a stale stick
        position is worse than a skipped one."""
        while True:
            batch = [self.send_q.get()]
            try:
                while True:
                    batch.append(self.send_q.get_nowait())
            except queue.Empty:
                pass
            last_rc = {}
            for i, (_, line) in enumerate(batch):
                m = RC_CMD_RE.match(line)
                if m:
                    last_rc[m.group(1)] = i
            for i, (backend, line) in enumerate(batch):
                m = RC_CMD_RE.match(line)
                if m and last_rc[m.group(1)] != i:
                    continue
                if backend is not self.backend:  # MAVProxy was stopped/restarted
                    continue
                try:
                    backend.send(line)
                except Exception as e:
                    self._log(f"[send failed: {e}] {line}\n")

    # ---------- commands ----------
    def estop(self):
        self._at_abort("E-STOP")
        self._stop_heading("E-STOP")
        self._stop_depth("E-STOP")
        self.cancel_sequence()
        self.neutral_all()
        self.send("disarm force")

    def _force_arm(self):
        if messagebox.askyesno("Force arm", "Arm while skipping pre-arm checks?"):
            self.send("arm throttle force")

    def _reboot(self):
        if messagebox.askyesno("Reboot", "Reboot the autopilot now?"):
            self.send("reboot")

    def motor_test(self, i):
        self.send(f"motortest {i} 1 {self.mt_pwm.get()} {self.mt_dur.get()}")

    def test_all(self):
        self.cancel_sequence()
        step_ms = int((self.mt_dur.get() + 1) * 1000)
        for n in range(1, NUM_MOTORS + 1):
            self.seq_jobs.append(self.after((n - 1) * step_ms, lambda n=n: self.motor_test(n)))

    def cancel_sequence(self):
        for j in self.seq_jobs:
            self.after_cancel(j)
        self.seq_jobs.clear()

    # ---------- RC override ----------
    def _queue_rc(self, ch, pwm):
        self.rc_pending[ch] = pwm

    def _set_axis(self, ch, pwm):
        self.axis_vars[ch].set(pwm)
        self._queue_rc(ch, pwm)

    def neutral_all(self):
        for tab in self.task_tabs:
            tab.abort("all neutral / STOP")
        self._at_abort("all neutral / STOP")
        self._seq_abort("stopped - all neutral")
        self._stop_heading("neutral")
        self._stop_depth("neutral")
        self._pad_active.clear()
        for _, ch in AXES:
            self.rc_last.pop(ch, None)  # force re-send
            self._set_axis(ch, 1500)
        self._rc_flush()

    def release_overrides(self):
        for tab in self.task_tabs:
            tab.abort("overrides released")
        self._seq_abort("overrides released")
        self._stop_heading("overrides released")
        self._stop_depth("overrides released")
        for _, ch in AXES:
            self.axis_vars[ch].set(1500)
            self.send(f"rc {ch} 0")
            self.rc_last[ch] = 0

    def _rc_flush(self):
        for ch, v in list(self.rc_pending.items()):
            out = 3000 - v if ch in RC_REVERSED and v else v
            if self.rc_last.get(ch) != v and self.send(f"rc {ch} {out}"):
                self.rc_last[ch] = v
        self.rc_pending.clear()

    def _rc_pump(self):
        if self.rc_pending:
            self._rc_flush()
        self._every("rc", 100, self._rc_pump)  # max 10 Hz of rc commands

    # ---------- keyboard ----------
    def _typing(self):
        w = self.focus_get()
        return isinstance(w, (tk.Entry, ttk.Entry, ttk.Combobox, ttk.Spinbox, tk.Text))

    def _on_key_press(self, ev):
        if self._typing():
            return
        k = ev.keysym.lower()

        if k in ARROWKEYS and self.arrow_keys.get():
            job = self.key_jobs.pop(k, None)
            if job:                      # auto-repeat: cancel the pending release
                self.after_cancel(job)
            else:
                self._pad_press(ARROWKEYS[k])
            return "break"

        if not self.kbd_enabled.get():
            return
        if k == "space":
            self.neutral_all()
            return "break"
        if k in KEYMAP:
            job = self.key_jobs.pop(k, None)
            if job:  # auto-repeat: cancel the pending release
                self.after_cancel(job)
            ch, sign = KEYMAP[k]
            if ch == CH_YAW:
                self._stop_heading("manual yaw input")
            if ch == CH_HEAVE:
                self._stop_depth("manual heave input")
            self._set_axis(ch, 1500 + sign * self.gain.get())

    def _on_key_release(self, ev):
        k = ev.keysym.lower()
        if k in ARROWKEYS and self.arrow_keys.get():
            self.key_jobs[k] = self.after(80, lambda: self._arrow_up(k))
            return
        if not self.kbd_enabled.get():
            return
        if k in KEYMAP:
            self.key_jobs[k] = self.after(60, lambda: self._key_up(k))

    def _key_up(self, k):
        self.key_jobs.pop(k, None)
        self._set_axis(KEYMAP[k][0], 1500)

    def _arrow_up(self, k):
        self.key_jobs.pop(k, None)
        self._pad_release(ARROWKEYS[k])

    # ---------- terminal ----------
    def _send_entry(self, _=None):
        line = self.cmd_entry.get().strip()
        if not line:
            return
        self.history.append(line)
        self.hist_idx = len(self.history)
        self.cmd_entry.delete(0, "end")
        self.send(line)

    def _history(self, step):
        if not self.history:
            return "break"
        self.hist_idx = max(0, min(len(self.history), self.hist_idx + step))
        self.cmd_entry.delete(0, "end")
        if self.hist_idx < len(self.history):
            self.cmd_entry.insert(0, self.history[self.hist_idx])
        return "break"

    def _log(self, text):
        self.out_q.put(("gui", text))

    def _drain_output(self):
        # Take at most ~32 kB per tick and merge consecutive MAVProxy chunks, so
        # a burst of output (param download, link-lost spam) costs a handful of
        # Text inserts instead of hundreds and can't lock up the GUI.
        chunks, size = [], 0
        try:
            while size < 32768:
                c = self.out_q.get_nowait()
                tag, text = c if isinstance(c, tuple) else (None, c)
                size += len(text)
                if chunks and chunks[-1][0] == tag:
                    chunks[-1] = (tag, chunks[-1][1] + text)
                else:
                    chunks.append((tag, text))
        except queue.Empty:
            pass
        if chunks:
            at_bottom = self.term.yview()[1] > 0.98
            for tag, text in chunks:
                text = ANSI_RE.sub("", text).replace("\r\n", "\n")
                text = text.replace("\r", "").replace("\x07", "").replace("\x08", "")
                last = self.term.get("end-1c linestart", "end-1c")
                if tag == "gui":
                    if last:                       # start GUI notes on a new line
                        text = "\n" + text
                elif self.hide_rc.get():
                    text = NOISE_RE.sub("", text)
                    m = PROMPT_RE.match(text)
                    if m and last == m.group(0):   # don't stack "MANUAL> MANUAL> "
                        text = text[m.end():]
                    text = DUP_PROMPT_RE.sub(r"\1", text)
                if text:
                    self.term.insert("end", text, tag or ())
            lines = int(self.term.index("end-1c").split(".")[0])
            if lines > 5000:
                self.term.delete("1.0", f"{lines - 5000}.0")
            if at_bottom:
                self.term.see("end")
        self._every("drain", 50, self._drain_output)

    def _update_status(self):
        if self.backend and self.backend.running():
            mode = "tmux" if isinstance(self.backend, TmuxBackend) else "embedded"
            msg = f"MAVProxy running ({mode})  |  master: {self.master_var.get()}"
            color = "#1e8449"
            if self.dh_active or self.hc_active:
                holds = " + ".join(h for h, on in (("depth", self.dh_active),
                                                   ("heading", self.hc_active)) if on)
                msg += f"  |  HOLD ACTIVE: {holds}"
            s, _ = self._telem_snapshot()
            if s and s["cal_blocking"]:
                msg += "  |  COMPASS CALIBRATION RUNNING - arming blocked (Calibration tab)"
                color = "#d35400"
            problem = self._gcs_sysid_problem()
            if problem:
                msg += f"  |  FC IGNORES THIS GUI ({problem}, needs {GUI_SYSID}) - motion commands dropped"
                color = "#c0392b"
                if not self._gcs_warned:
                    self._gcs_warned = True
                    if problem.startswith("MAV_GCS_SYSID"):
                        fix = (f"param set MAV_GCS_SYSID_HI {GUI_SYSID}   (accepts every id from "
                               f"MAV_GCS_SYSID up to {GUI_SYSID}: this GUI AND MAVROS both work)")
                    else:
                        fix = f"param set SYSID_MYGCS {GUI_SYSID}   (MAVROS then stops working)"
                    self._log(f"\n[GUI] WARNING: the Pixhawk only accepts rc overrides from the MAVLink system "
                              f"set by {problem}.\n      This GUI (MAVProxy) is system {GUI_SYSID}, so every "
                              f"motion command is ignored in every mode (MANUAL: no thruster moves).\n"
                              f"      Fix (all sticks neutral first):  {fix}\n")
            else:
                self._gcs_warned = False
            self.status.configure(text=msg, foreground=color)
        else:
            self.status.configure(text="Not connected", foreground="#c0392b")
        self._every("status", 1000, self._update_status)

    def _gcs_sysid_problem(self):
        """'MAV_GCS_SYSID=1' style text when the FC will drop this GUI's rc
        overrides, '' when it accepts them (or the parameter is not known yet)."""
        if not self.telem:
            return ""
        p = self.telem.params(["MAV_GCS_SYSID", "MAV_GCS_SYSID_HI", "SYSID_MYGCS"])
        if "MAV_GCS_SYSID" in p:                       # ArduSub 4.7+
            if "MAV_GCS_SYSID_HI" not in p:            # _HI arrives just after it
                return ""
            low = int(p["MAV_GCS_SYSID"][0])
            high = int(p["MAV_GCS_SYSID_HI"][0])
            # HI below the base means "only the base id" (GCS::sysid_is_gcs)
            ok = GUI_SYSID == low if high <= low else low <= GUI_SYSID <= high
            return "" if ok else f"MAV_GCS_SYSID={low}"
        if "SYSID_MYGCS" in p:                         # older firmware
            value = int(p["SYSID_MYGCS"][0])
            return "" if value == GUI_SYSID else f"SYSID_MYGCS={value}"
        return ""

    def _on_close(self):
        if self.backend and self.backend.running():
            if not messagebox.askyesno("Quit", "Neutralize, disarm and stop MAVProxy?"):
                return
            self.neutral_all()
            self.send("disarm")
            self.update()
            deadline = time.time() + 1.5         # let the send worker flush
            while not self.send_q.empty() and time.time() < deadline:
                time.sleep(0.02)
            time.sleep(0.4)
            self.stop_backend()
        for tab in self.task_tabs:
            tab.shutdown()
        self._cam_stop()
        if self.telem:
            self.telem.stop()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
