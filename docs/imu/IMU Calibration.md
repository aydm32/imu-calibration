
# Introduction: 

- The goal of this project is to get accurate data from IMU sensors, in this experiment I will use [[MPU6050]], it's known as a noisy sensor and it not used in industry, mostly they use it in educational purposes. 
# Material used
- PC with Python language and the required libraries. 
- STM32 Bluepill development board.
- ST-Link V2 for flashing and debugging.
- USB-A to USB Micro-B cable.
- MPU6050 sensor module.
- Jumping wires.
# Procedure
- The sensor will send data to the PC Serially using USB-CDC driver for STM32, and then from the Python side we will use PySerial lib to open the serial port and then process the data.

# Theoretical Preparation



