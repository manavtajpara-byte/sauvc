
import serial
import serial.tools.list_ports
import time
import re
import sys

# ==========================================
# CONFIGURATION
# ==========================================

BAUD_RATE = 115200
SERIAL_TIMEOUT = 2
RECONNECT_DELAY = 2

# Reference values after calibration
reference_yaw = None
reference_pitch = None
reference_roll = None

# ==========================================
# AUTOMATIC ARDUINO PORT DETECTION
# ==========================================

def find_arduino():

    ports = serial.tools.list_ports.comports()

    for port in ports:

        description = port.description.lower()
        manufacturer = (port.manufacturer or "").lower()

        if (
            "arduino" in description
            or "ch340" in description
            or "usb serial" in description
            or "usb-serial" in description
            or "wch" in manufacturer
        ):
            print(f"\nARDUINO FOUND: {port.device}")
            print(f"DEVICE: {port.description}")

            return port.device

    return None


# ==========================================
# PARSE SENSOR DATA
# ==========================================

def parse_data(data):

    pattern = (
        r"YAW:\s*(-?\d+\.?\d*)"
        r".*?PITCH:\s*(-?\d+\.?\d*)"
        r".*?ROLL:\s*(-?\d+\.?\d*)"
    )

    match = re.search(pattern, data, re.IGNORECASE)

    if match:

        yaw = float(match.group(1))
        pitch = float(match.group(2))
        roll = float(match.group(3))

        return yaw, pitch, roll

    return None


# ==========================================
# DELTA CALCULATION
# ==========================================

def calculate_delta(current, reference):

    # Handle angle wraparound at +/-180 degrees
    return (current - reference + 180) % 360 - 180


# ==========================================
# DISPLAY DATA
# ==========================================

def display_data(yaw, pitch, roll):

    global reference_yaw
    global reference_pitch
    global reference_roll

    if reference_yaw is None:

        reference_yaw = yaw
        reference_pitch = pitch
        reference_roll = roll

        print("\n========================================")
        print("CALIBRATION REFERENCE CAPTURED")
        print("========================================")

        print(f"Reference Yaw   : {yaw:.2f}")
        print(f"Reference Pitch : {pitch:.2f}")
        print(f"Reference Roll  : {roll:.2f}")

    delta_yaw = calculate_delta(yaw, reference_yaw)
    delta_pitch = calculate_delta(pitch, reference_pitch)
    delta_roll = calculate_delta(roll, reference_roll)

    print(
        f"YAW: {yaw:8.2f} | "
        f"PITCH: {pitch:8.2f} | "
        f"ROLL: {roll:8.2f} || "
        f"DELTA YAW: {delta_yaw:8.2f} | "
        f"DELTA PITCH: {delta_pitch:8.2f} | "
        f"DELTA ROLL: {delta_roll:8.2f}"
    )


# ==========================================
# MAIN PROGRAM
# ==========================================

def main():

    global reference_yaw
    global reference_pitch
    global reference_roll

    print("\n==============================================")
    print("     ARDUINO NANO MPU + MAGNETOMETER")
    print("==============================================")

    while True:

        try:

            port = find_arduino()

            if port is None:

                print("Searching for Arduino Nano...")
                time.sleep(RECONNECT_DELAY)
                continue

            print(f"\nCONNECTING TO {port}...")

            # Opening serial triggers Arduino Nano reset
            ser = serial.Serial(
                port,
                BAUD_RATE,
                timeout=SERIAL_TIMEOUT
            )

            print("ARDUINO CONNECTED!")
            print("WAITING FOR SENSOR CALIBRATION...")

            # Clear previous reference after reconnect
            reference_yaw = None
            reference_pitch = None
            reference_roll = None

            # Wait for Arduino reset and calibration
            time.sleep(2)

            ser.reset_input_buffer()

            print("\nLIVE SENSOR DATA")
            print("-" * 150)

            while True:

                line = ser.readline().decode(
                    "utf-8", errors="ignore"
                ).strip()

                if not line:
                    continue

                # Show Arduino calibration/status messages
                if not any(
                    key in line.upper()
                    for key in ["YAW:", "PITCH:", "ROLL:"]
                ):
                    print(f"[ARDUINO] {line}")
                    continue

                result = parse_data(line)

                if result is not None:

                    yaw, pitch, roll = result

                    display_data(yaw, pitch, roll)

        except (serial.SerialException, OSError) as e:

            print(f"\nCONNECTION LOST: {e}")
            print("RECONNECTING...")

            reference_yaw = None
            reference_pitch = None
            reference_roll = None

            try:
                ser.close()
            except:
                pass

            time.sleep(RECONNECT_DELAY)

        except KeyboardInterrupt:

            print("\nPROGRAM STOPPED.")
            sys.exit(0)


if __name__ == "__main__":
    main()
