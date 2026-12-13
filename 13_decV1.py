
import serial
import serial.tools.list_ports
import time
import re

BAUD_RATE = 115200

ser = None
reference = None


def find_arduino():

    while True:

        ports = list(serial.tools.list_ports.comports())

        print("\nSEARCHING FOR ARDUINO NANO...")

        if not ports:
            print("NO SERIAL DEVICES FOUND")
            time.sleep(2)
            continue

        for p in ports:

            print(
                f"FOUND: {p.device} | "
                f"{p.description} | VID={p.vid} PID={p.pid}"
            )

        # Prefer USB serial devices
        candidates = [
            p.device for p in ports
            if p.device.startswith(("/dev/ttyUSB", "/dev/ttyACM"))
        ]

        # Fallback: try every available serial device
        if not candidates:
            candidates = [p.device for p in ports]

        for port in candidates:

            try:

                print(f"\nCONNECTING TO {port}...")

                connection = serial.Serial(
                    port,
                    BAUD_RATE,
                    timeout=1
                )

                # Nano automatically restarts on serial connection
                time.sleep(3)
                connection.reset_input_buffer()

                print("ARDUINO SERIAL CONNECTION ESTABLISHED")

                return connection

            except (serial.SerialException, OSError) as e:

                print(f"FAILED: {port} - {e}")

        time.sleep(2)


def parse_data(line):

    pattern = (
        r"YAW:\s*(-?\d+(?:\.\d+)?)"
        r".*?PITCH:\s*(-?\d+(?:\.\d+)?)"
        r".*?ROLL:\s*(-?\d+(?:\.\d+)?)"
    )

    match = re.search(pattern, line, re.IGNORECASE)

    if match:
        return tuple(map(float, match.groups()))

    return None


def delta(current, initial):

    return (current - initial + 180) % 360 - 180


def display(yaw, pitch, roll):

    global reference

    if reference is None:

        reference = (yaw, pitch, roll)

        print("\n==============================================")
        print("FIRST READING AFTER ARDUINO CALIBRATION")
        print("==============================================")

        print(f"REFERENCE YAW   : {yaw:.2f}")
        print(f"REFERENCE PITCH : {pitch:.2f}")
        print(f"REFERENCE ROLL  : {roll:.2f}")

        print("==============================================\n")

    dy = delta(yaw, reference[0])
    dp = delta(pitch, reference[1])
    dr = delta(roll, reference[2])

    print(
        f"YAW: {yaw:8.2f} | "
        f"PITCH: {pitch:8.2f} | "
        f"ROLL: {roll:8.2f} || "
        f"DELTA YAW: {dy:8.2f} | "
        f"DELTA PITCH: {dp:8.2f} | "
        f"DELTA ROLL: {dr:8.2f}"
    )


def main():

    global ser, reference

    print("==============================================")
    print(" RASPBERRY PI 5 - ARDUINO NANO SENSOR MONITOR")
    print("==============================================")

    while True:

        try:

            ser = find_arduino()

            reference = None

            print("\nWAITING FOR ARDUINO CALIBRATION...\n")

            while True:

                line = ser.readline().decode(
                    "utf-8", errors="ignore"
                ).strip()

                if not line:
                    continue

                data = parse_data(line)

                if data:

                    display(*data)

                else:

                    print("[ARDUINO]", line)

        except KeyboardInterrupt:

            print("\nPROGRAM STOPPED")
            break

        except (serial.SerialException, OSError) as e:

            print("\nCONNECTION LOST:", e)

            reference = None

            try:
                if ser and ser.is_open:
                    ser.close()
            except:
                pass

            print("RECONNECTING...")
            time.sleep(2)

    if ser and ser.is_open:
        ser.close()


if __name__ == "__main__":
    main()
