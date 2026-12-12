import os
import time
import serial
import sys

PORT = "/dev/ttyUSB0"
BAUD_RATE = 115200
DURATION_S = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0

HEADER = "t_ms,jitter_ms,ax,ay,az,gx,gy,gz,temp"
FIELDS = len(HEADER.split(","))

os.makedirs("thermal", exist_ok=True)
file_dir = os.path.join("thermal", time.strftime("imu_%Y-%m-%d_%H-%M-%S.csv"))

try:
    ser = serial.Serial(PORT, BAUD_RATE, timeout=1)
except serial.SerialException as e:
    raise SystemExit(f"Cannot open {PORT}: {e}")

time.sleep(2)
ser.reset_input_buffer()

ok = bad = 0
try:
    with open(file_dir, "w", encoding="utf-8") as file:
        file.write(HEADER + "\n")
        end = time.monotonic() + DURATION_S
        while time.monotonic() < end:
            line = ser.readline().decode(errors="ignore").strip()
            parts = line.split(",")
            if len(parts) == FIELDS and all(p.lstrip("-").isdigit() for p in parts):
                file.write(line + "\n")
                ok += 1
            elif line:
                bad += 1
except serial.SerialException as e:
    print(f"Serial error: {e}")
except KeyboardInterrupt:
    pass
finally:
    ser.close()
    print(f"{ok} samples, {bad} skipped -> {file_dir}")
