#!/usr/bin/env python3
"""Reconnect-safe keyboard controller for an Arduino Nano 8-thruster AUV.

Nano protocol:
  DOF,surge,sway,heave,roll,pitch,yaw\n
The Nano applies the 6x8 mixer. STOP or a 500 ms command timeout sends all ESCs
neutral. Commands are latched: a movement key sets an axis until changed/stopped.
"""
from __future__ import annotations

import argparse
import curses
import os
import sys
import time
from typing import Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("Missing pyserial. Install with: sudo apt install python3-serial", file=sys.stderr)
    raise SystemExit(1)

BAUD_RATE = 115200
SEND_INTERVAL_S = 0.10
SERIAL_TIMEOUT_S = 0.02
CALIBRATION_TIMEOUT_S = 240.0
DEFAULT_POWER = 0.20
MIN_POWER = 0.05
MAX_POWER = 0.60
POWER_STEP = 0.05
RECONNECT_DELAY_S = 2.0

AXIS_NAMES = ("SURGE", "SWAY", "HEAVE", "ROLL", "PITCH", "YAW")
KEYMAP = {
    "w": (0, +1, "Surge forward"), "s": (0, -1, "Surge reverse"),
    "a": (1, -1, "Sway left"), "d": (1, +1, "Sway right"),
    "r": (2, +1, "Heave up"), "f": (2, -1, "Heave down"),
    "u": (3, -1, "Roll negative"), "o": (3, +1, "Roll positive"),
    "i": (4, +1, "Pitch positive"), "k": (4, -1, "Pitch negative"),
    "j": (5, -1, "Yaw left / counter-clockwise"),
    "l": (5, +1, "Yaw right / clockwise"),
}


class LinkLost(Exception):
    """Serial device disappeared or stopped responding at the OS level."""


def discover_port() -> str:
    candidates = []
    known_ids = {
        (0x1A86, 0x7523), (0x1A86, 0x5523), (0x2341, 0x0043),
        (0x2341, 0x0001), (0x2A03, 0x0043), (0x0403, 0x6001),
        (0x10C4, 0xEA60),
    }
    for info in list_ports.comports():
        dev = info.device or ""
        if not dev.startswith(("/dev/ttyUSB", "/dev/ttyACM")):
            continue
        desc = " ".join((info.description or "", info.manufacturer or "", info.product or "")).lower()
        score = (100 if (info.vid, info.pid) in known_ids else 0)
        if any(w in desc for w in ("arduino", "ch340", "ch341", "usb serial", "ftdi", "cp210")):
            score += 50
        candidates.append((score, dev))
    if not candidates:
        raise RuntimeError("No USB serial device found. Check Nano and run: arduino-cli board list")
    candidates.sort(key=lambda item: (-item[0], item[1]))
    return candidates[0][1]


def make_dof_packet(values: list[float]) -> bytes:
    if len(values) != 6 or any(not -1.0 <= v <= 1.0 for v in values):
        raise ValueError("DOF values must be six numbers in the range -1..+1")
    return ("DOF," + ",".join(f"{v:.3f}" for v in values) + "\n").encode("ascii")


def send_stop(ser: Optional[serial.Serial]) -> None:
    if ser is None:
        return
    try:
        if ser.is_open:
            ser.write(b"STOP\n")
            ser.flush()
    except (serial.SerialException, OSError, ValueError):
        # If the USB device is already gone, the Nano's 500 ms failsafe is backup.
        pass


def open_serial(port: str) -> serial.Serial:
    # exclusive=True prevents a second process (e.g. Serial Monitor or another
    # Python script) from silently reading the same tty on Linux.
    try:
        ser = serial.Serial(
            port=port,
            baudrate=BAUD_RATE,
            timeout=SERIAL_TIMEOUT_S,
            write_timeout=0.5,
            exclusive=True,
        )
    except TypeError:
        # Compatibility with older pySerial versions that lack exclusive.
        ser = serial.Serial(port=port, baudrate=BAUD_RATE,
                            timeout=SERIAL_TIMEOUT_S, write_timeout=0.5)
    except (serial.SerialException, OSError) as exc:
        raise LinkLost(f"Cannot open {port}: {exc}") from exc
    return ser


def wait_for_header(ser: serial.Serial) -> list[str]:
    print("Waiting for Nano IMU calibration / telemetry header...", flush=True)
    print("When MAG CAL starts: rotate the complete IMU/AUV slowly through all 3 axes for 45 seconds.", flush=True)
    print("When GYRO CAL starts: stop moving it and keep it completely still for about 10-15 seconds.", flush=True)
    deadline = time.monotonic() + CALIBRATION_TIMEOUT_S
    while time.monotonic() < deadline:
        try:
            raw = ser.readline()
        except (serial.SerialException, OSError) as exc:
            raise LinkLost(f"Serial read failed during startup: {exc}") from exc
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        print("NANO:", line, flush=True)
        upper = line.upper()
        if "FUSED_YAW" in upper and "ROLL" in upper and "PITCH" in upper:
            return [p.strip() for p in upper.split("|")]
    raise TimeoutError("Nano did not print its FUSED_YAW telemetry header within 240 seconds")


def parse_telemetry(line: str, header: Optional[list[str]]) -> tuple[Optional[list[str]], dict[str, str]]:
    parts = [p.strip() for p in line.split("|")]
    upper = [p.upper() for p in parts]
    if "FUSED_YAW" in upper and "ROLL" in upper and "PITCH" in upper:
        return upper, {}
    if not header or len(parts) != len(header) or not parts or not parts[0].isdigit():
        return header, {}
    return header, dict(zip(header, parts))


def safe_addstr(screen, row: int, col: int, value: str, width: int) -> None:
    if row < 0 or col < 0 or width <= 1:
        return
    try:
        screen.addnstr(row, col, value, max(0, width - col - 1))
    except curses.error:
        pass


def draw_screen(screen, port: str, values: list[float], power: float,
                armed: bool, telemetry: dict[str, str], message: str,
                help_on: bool) -> None:
    screen.erase()
    height, width = screen.getmaxyx()
    lines = [
        "AUV KEYBOARD CONTROL - ARDUINO NANO / 8 THRUSTERS",
        f"Port: {port} | {BAUD_RATE} baud | Link: ACTIVE",
        "",
        "MOVEMENT: W/S Surge | A/D Sway | R/F Heave | U/O Roll | I/K Pitch | J/L Yaw",
        "Keys are LATCHED: each press sets that axis; other axes remain unchanged.",
        "SPACE or X = STOP | Q = STOP and quit | 0 = zero all DOF | H = yaw hold",
        "N = clear last-selected axis | V = Nano STATUS | ? = toggle help",
        f"Power: {power:.2f} | 1=0.10 2=0.20 3=0.35 4=0.50 +/-=change by 0.05 (max {MAX_POWER:.2f})",
        "",
        "CURRENT 6-DOF COMMAND:",
        "   ".join(f"{name}: {v:+.2f}" for name, v in zip(AXIS_NAMES, values)),
        f"State: {'COMMAND ACTIVE - refreshing every 100 ms' if armed else 'STOPPED / NEUTRAL'}",
        "",
        f"IMU yaw: {telemetry.get('FUSED_YAW', '--')} deg | yaw rate: {telemetry.get('YAW_RATE', '--')} deg/s",
        f"Compass valid: {telemetry.get('MAG_VALID', '--')} | trusted: {telemetry.get('MAG_TRUSTED', '--')} | ESC failsafe: {telemetry.get('ESC_FAILSAFE', '--')}",
        f"Nano: {message}",
    ]
    if help_on:
        lines += [
            "",
            "HELP: The Nano applies your 6x8 matrix in T1..T8 order.",
            "Python sends DOF,surge,sway,heave,roll,pitch,yaw. Nano computes all 8 ESC pulses.",
            "Zero yaw command enables heading hold when the compass is valid and trusted.",
            "Compass unavailable: the Nano can only damp yaw rate, not hold absolute heading.",
            "Check motor directions at low power with propellers removed / vehicle restrained.",
        ]
    lines.append("Keep clear of propellers. Link loss invokes the Nano's 500 ms neutral failsafe.")
    for row, text in enumerate(lines[:height]):
        safe_addstr(screen, row, 0, text, width)
    screen.refresh()


def keyboard_loop(screen, ser: serial.Serial, port: str, header: list[str]) -> None:
    curses.curs_set(0)
    screen.keypad(True)
    screen.nodelay(True)

    values = [0.0] * 6
    power = DEFAULT_POWER
    armed = False
    last_send = 0.0
    last_status = 0.0
    telemetry: dict[str, str] = {}
    message = "Ready; thrusters neutral. Press a movement key to start."
    help_on = False
    last_axis: Optional[int] = None

    send_stop(ser)
    while True:
        # Read limited telemetry lines each cycle; treat OS-level disconnect as LinkLost.
        for _ in range(8):
            try:
                raw = ser.readline()
            except (serial.SerialException, OSError) as exc:
                raise LinkLost(f"USB serial device was disconnected while reading: {exc}") from exc
            if not raw:
                break
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            header, parsed = parse_telemetry(line, header)
            if parsed:
                telemetry = parsed
            elif line.startswith(("ACK,", "STATUS,", "ERROR,", "ESC FAILSAFE", "MAG", "WARNING")):
                message = line[:150]

        for _ in range(16):
            key = screen.getch()
            if key == -1:
                break
            if key in (ord("q"), ord("Q")):
                send_stop(ser)
                return
            if key in (ord("x"), ord("X"), ord(" ")):
                values = [0.0] * 6
                armed = False
                send_stop(ser)
                message = "STOP sent: all eight ESCs commanded to neutral."
                continue
            if key == ord("0"):
                values = [0.0] * 6
                armed = True
                message = "All DOF inputs zero; yaw heading hold remains active when compass is usable."
                continue
            if key in (ord("h"), ord("H")):
                values[5] = 0.0
                last_axis = 5
                armed = True
                message = "Yaw input zero: heading hold enabled when compass is valid/trusted."
                continue
            if key in (ord("n"), ord("N")):
                if last_axis is None:
                    message = "No axis selected yet."
                else:
                    values[last_axis] = 0.0
                    armed = True
                    message = f"{AXIS_NAMES[last_axis]} set to zero; other axes retained."
                continue
            if key in (ord("v"), ord("V")):
                try:
                    ser.write(b"STATUS\n")
                    ser.flush()
                    last_status = time.monotonic()
                except (serial.SerialException, OSError) as exc:
                    raise LinkLost(f"USB serial write failed: {exc}") from exc
                continue
            if key == ord("?"):
                help_on = not help_on
                continue
            if key in (ord("1"), ord("2"), ord("3"), ord("4")):
                power = {ord("1"): 0.10, ord("2"): 0.20,
                         ord("3"): 0.35, ord("4"): 0.50}[key]
                for i, value in enumerate(values):
                    if value:
                        values[i] = (1.0 if value > 0 else -1.0) * power
                message = f"Power set to {power:.2f}."
                continue
            if key in (ord("+"), ord("=")):
                power = min(MAX_POWER, round(power + POWER_STEP, 2))
                for i, value in enumerate(values):
                    if value:
                        values[i] = (1.0 if value > 0 else -1.0) * power
                message = f"Power increased to {power:.2f}."
                continue
            if key == ord("-"):
                power = max(MIN_POWER, round(power - POWER_STEP, 2))
                for i, value in enumerate(values):
                    if value:
                        values[i] = (1.0 if value > 0 else -1.0) * power
                message = f"Power decreased to {power:.2f}."
                continue
            try:
                char = chr(key).lower()
            except (ValueError, TypeError):
                char = ""
            if char in KEYMAP:
                index, sign, action = KEYMAP[char]
                values[index] = sign * power
                last_axis = index
                armed = True
                message = f"{action}: {values[index]:+.2f}; other active axes retained."

        now = time.monotonic()
        if armed and now - last_send >= SEND_INTERVAL_S:
            try:
                ser.write(make_dof_packet(values))
                ser.flush()
                last_send = now
            except (serial.SerialException, OSError) as exc:
                raise LinkLost(f"USB serial write failed: {exc}") from exc

        draw_screen(screen, port, values, power, armed, telemetry, message, help_on)
        time.sleep(0.02)


def main() -> int:
    parser = argparse.ArgumentParser(description="Reconnect-safe keyboard controller for 8-thruster AUV")
    parser.add_argument("--port", default=None, help="USB serial port, e.g. /dev/ttyUSB0")
    args = parser.parse_args()
    port = args.port or discover_port()

    print("AUV 8-THRUSTER KEYBOARD CONTROLLER", flush=True)
    print(f"Target Nano: {port} at {BAUD_RATE} baud", flush=True)
    print("On any serial disconnect, controls are cleared, the port is reopened, and thrusters remain neutral.", flush=True)

    while True:
        ser: Optional[serial.Serial] = None
        try:
            print(f"\nConnecting to Arduino Nano on {port}...", flush=True)
            ser = open_serial(port)
            # Opening the Nano USB serial port may reset the ATmega328P. Wait for
            # the resumed/calibrated firmware to print its header before control.
            header = wait_for_header(ser)
            print("Nano telemetry detected. Sending STOP before opening keyboard UI.", flush=True)
            send_stop(ser)
            curses.wrapper(keyboard_loop, ser, port, header)
            return 0
        except LinkLost as exc:
            print(f"\nSERIAL LINK LOST: {exc}", file=sys.stderr, flush=True)
            print("Closing the old handle and trying to reconnect. All keyboard commands have been cleared.", file=sys.stderr, flush=True)
        except (serial.SerialException, OSError) as exc:
            print(f"\nSERIAL ERROR: {exc}", file=sys.stderr, flush=True)
            print("Check USB cable/power and make sure no other program owns the port.", file=sys.stderr, flush=True)
        except KeyboardInterrupt:
            print("\nStopped by user.", flush=True)
            send_stop(ser)
            return 0
        except curses.error as exc:
            send_stop(ser)
            print(f"Terminal UI error: {exc}. Run from a normal interactive terminal.", file=sys.stderr)
            return 3
        except TimeoutError as exc:
            print(f"\nSTARTUP TIMEOUT: {exc}", file=sys.stderr, flush=True)
        finally:
            send_stop(ser)
            if ser is not None:
                try:
                    if ser.is_open:
                        ser.close()
                except (serial.SerialException, OSError):
                    pass
        time.sleep(RECONNECT_DELAY_S)


if __name__ == "__main__":
    raise SystemExit(main())
