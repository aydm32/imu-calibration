import serial
import time

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=1)
time.sleep(2)
ser.reset_input_buffer()

while True:
    line = ser.readline().decode(errors="ignore").strip()
    print(line)
