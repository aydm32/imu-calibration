#include <Arduino.h>
#include <Wire.h>

// NOTE: Temperature in degrees C =
//   (TEMP_OUT Register Value as a signed quantity)/333.87 + 21

// Output: t_ms,jitter_ms,ax,ay,az,gx,gy,gz,temp  (raw counts)
//   accel 16384 LSB/g | gyro 131 LSB/(deg/s) | temp_C = raw/333.87 + 21
// jitter_ms = (time since previous sample) - 10 ms
// I2C: SDA -> A4, SCL -> A5
// for Wire.begin() I2C0 : SDA -> A4 |  SCL -> A5

#define I2C_FREQ 400000UL // for fast mode
#define SERIAL_BAUD 115200UL

#define MPU6050_ADR 0x68       // device address
#define MPU6050_PWR 0x6B       // sensor enable
#define MPU6050_GYRO_CFG 0x1B  // FS_SEL = 0 for |250 deg/s| 0x00
#define MPU6050_ACCEL_CFG 0x1C // AFS_SEL = 0 for |2g| 0x00
#define ACCEL_XOUT_H 0x3B
#define MPU6050_DLPF_GYRO 0x1A  // Digital low pass filter address (gyro)
#define MPU6050_DLPF_ACCEL 0x1D // DLPF (ACCEL)
#define MPU6050_SMPLRT_DIV 0x19 // sample rate divider f = 1000 / (1+divider)
#define MPU6050_INT_ENABLE 0x38 // INT_ENABLE: data-ready flag
#define MPU6050_INT_STATUS 0x3A
#define MPU6050_WHO 0x75
#define PERIOD_MS 10

#define GYRO_SENS 131
#define ACCEL_SENS 16384
#define TEMP_DEG(temp) temp / 333.87 + 21

static uint32_t lastSample = 0;

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool read_raw(int16_t raw[7]) {
  Wire.beginTransmission(MPU6050_ADR);
  Wire.write(ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADR, (uint8_t)14) != 14)
    return false;

  for (uint8_t i = 0; i < 7; ++i) {
    uint8_t hr = Wire.read();
    uint8_t lr = Wire.read();
    raw[i] = int16_t(((uint16_t)hr << 8) | lr);
  }
  return true;
}

static bool readReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(MPU6050_ADR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADR, (uint8_t)1) != 1)
    return false;
  val = Wire.read();
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire.begin();
  Wire.setClock(I2C_FREQ);

  writeReg(MPU6050_PWR, 0x80);
  delay(100);
  writeReg(MPU6050_PWR, 0x01);
  writeReg(MPU6050_DLPF_GYRO, 0x04);  // gyro DLPF ~20Hz
  writeReg(MPU6050_DLPF_ACCEL, 0x04); // accel DLPF ~20Hz
  writeReg(MPU6050_SMPLRT_DIV, 9);    // 100 Hz ouput
  writeReg(MPU6050_ACCEL_CFG, 0x00);
  writeReg(MPU6050_GYRO_CFG, 0x00);
  delay(100);
  lastSample = millis();
}

void loop() {
  uint8_t st;
  if (!readReg(MPU6050_INT_STATUS, st) || !(st & 0x01))
    return;

  uint32_t t_ms = millis();
  int16_t raw[7];
  if (!(read_raw(raw))) {
    Serial.print(F("# read_fail\n"));
    lastSample = t_ms;
    return;
  }

  long jitter = (long)(t_ms - lastSample) - PERIOD_MS;
  lastSample = t_ms;

  char line[96];

  int n = snprintf(line, sizeof(line), "%lu,%ld,%d,%d,%d,%d,%d,%d,%d\n", t_ms,
                   (long)jitter, raw[0], raw[1], raw[2], raw[4], raw[5], raw[6],
                   raw[3]);
  if (n > 0)
    Serial.write((const uint8_t *)line, n);
}
