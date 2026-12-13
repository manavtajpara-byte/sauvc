#!/usr/bin/env python3
"""Interactive 6-DOF command sender for the eight-thruster Arduino Nano AUV."""

from __future__ import annotations

import sys
import threading
import time
from typing import Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("Install pyserial first: python3 -m pip install pyserial", file=sys.stderr)
    raise SystemExit(1)

BAUD_RATE = 115200
PORT: Optional[str] = None       # Set to "/dev/ttyUSB0" to force a specific port.
SEND_INTERVAL_S = 0.10           # 10 Hz command heartbeat; Nano timeout is 0.5 s.
CALIBRATION_TIMEOUT_S = 90.0

class SharedCommand:
    def __init__(self) -> None:
        self.values = [0.0] * 6
        self.enabled = False
        self.running = True
        self.lock = threading.Lock()


def find_port() -> str:
    if PORT:
        return PORT
    candidates = []
    for info in list_ports.comports():
        dev = info.device or ""
        if dev.startswith(("/dev/ttyUSB", "/dev/ttyACM")):
            candidates.append(dev)
    if not candidates:
        raise RuntimeError("No /dev/ttyUSB* or /dev/ttyACM* port found. Check the Nano USB connection.")
    return candidates[0]


def send_dof(ser: serial.Serial, values: list[float]) -> None:
    if len(values) != 6 or any(not -1.0 <= v <= 1.0 for v in values):
        raise ValueError("Six values in the range -1.0 to +1.0 are required")
    packet = "DOF," + ",".join(f"{v:.3f}" for v in values) + "\n"
    ser.write(packet.encode("ascii"))
    ser.flush()


def receive_loop(ser: serial.Serial, state: SharedCommand) -> None:
    while True:
        with state.lock:
            if not state.running:
                break
        try:
            raw = ser.readline()
        except (serial.SerialException, OSError) as exc:
            print(f"\nSerial read error: {exc}", file=sys.stderr, flush=True)
            with state.lock:
                state.running = False
            break
        if raw:
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                print(f"NANO: {line}", flush=True)


def transmit_loop(ser: serial.Serial, state: SharedCommand) -> None:
    while True:
        with state.lock:
            running = state.running
            enabled = state.enabled
            values = state.values[:]
        if not running:
            break
        if enabled:
            try:
                send_dof(ser, values)
            except (serial.SerialException, OSError) as exc:
                print(f"\nSerial write error: {exc}", file=sys.stderr, flush=True)
                with state.lock:
                    state.running = False
                break
        time.sleep(SEND_INTERVAL_S)


def main() -> int:
    port = find_port()
    print(f"Connecting to Arduino Nano on {port} at {BAUD_RATE} baud...")
    ser = serial.Serial(port=port, baudrate=BAUD_RATE, timeout=0.2, write_timeout=0.5)
    state = SharedCommand()

    try:
        # Opening a Nano USB serial port normally resets the board. Wait until
        # the sketch prints its telemetry header, which is emitted after calibration.
        print("Waiting for IMU calibration to finish. Keep the IMU still during calibration...")
        deadline = time.monotonic() + CALIBRATION_TIMEOUT_S
        ready = False
        while time.monotonic() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                print(f"NANO: {line}", flush=True)
            if "FUSED_YAW" in line and "ROLL" in line and "PITCH" in line:
                ready = True
                break
        if not ready:
            raise TimeoutError("Nano did not print the IMU telemetry header within 90 seconds")

        rx = threading.Thread(target=receive_loop, args=(ser, state), daemon=True)
        tx = threading.Thread(target=transmit_loop, args=(ser, state), daemon=True)
        rx.start()
        tx.start()

        print("\n8-THRUSTER 6-DOF TEST CONTROL")
        print("Order: SURGE SWAY HEAVE ROLL PITCH YAW")
        print("Range: each value -1.0 to +1.0")
        print("Example: 0.20 0 0 0 0 0   (20% surge; zero yaw = heading hold)")
        print("Type 'stop' for immediate neutral, 'status' for status, or 'quit' to exit.")

        while True:
            try:
                user_line = input("DOF> ").strip()
            except EOFError:
                user_line = "quit"

            lowered = user_line.lower()
            if lowered in ("quit", "exit", "q"):
                ser.write(b"STOP\n")
                ser.flush()
                with state.lock:
                    state.enabled = False
                    state.running = False
                break
            if lowered == "stop":
                ser.write(b"STOP\n")
                ser.flush()
                with state.lock:
                    state.enabled = False
                    state.values = [0.0] * 6
                print("STOP sent: all eight thrusters commanded to neutral.")
                continue
            if lowered == "status":
                ser.write(b"STATUS\n")
                ser.flush()
                continue
            if lowered in ("help", "h", "?"):
                print("Enter: surge sway heave roll pitch yaw   (each -1.0..+1.0)")
                print("Zero yaw gives heading hold when the compass is valid; nonzero yaw is manual yaw.")
                print("stop = neutral all thrusters | status = Nano status | quit = STOP and exit")
                continue

            try:
                parts = user_line.replace(",", " ").split()
                values = [float(part) for part in parts]
                if len(values) != 6 or any(not -1.0 <= v <= 1.0 for v in values):
                    raise ValueError
            except ValueError:
                print("Enter exactly six numbers from -1.0 to +1.0, e.g. 0.2 0 0 0 0 0")
                continue

            with state.lock:
                state.values = values
                state.enabled = True
            print("Setpoint active: " + ", ".join(f"{v:+.2f}" for v in values))

        rx.join(timeout=0.5)
        tx.join(timeout=0.5)
        return 0

    except KeyboardInterrupt:
        try:
            ser.write(b"STOP\n")
            ser.flush()
        except (serial.SerialException, OSError):
            pass
        print("\nSTOP sent to Nano.")
        return 0
    finally:
        with state.lock:
            state.running = False
            state.enabled = False
        if ser.is_open:
            ser.close()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError, TimeoutError, serial.SerialException, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(2)
