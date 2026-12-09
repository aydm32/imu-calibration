#include <Arduino.h>
#include <Wire.h>

// NOTE: Temperature in degrees C =
//   (TEMP_OUT Register Value as a signed quantity)/340 + 36.53

// for Wire.begin() I2C0 : SDA -> A4 |  SCL -> A5
#define I2C_FREQ 400000 // for fast mode

#define MPU6050_ADR 0x68
#define MPU6050_PWR 0x6B
#define MPU6050_LPF 0x1A // ACCEL: 44 hz
#define MPU6050_WHO 0x75
#define MPU6050_GYRO_CFG 0x1B  // FS_SEL = 0 for |250 deg/s| 0x00
#define MPU6050_ACCEL_CFG 0x1C // AFS_SEL = 0 for |2g| 0x00
#define ACCEL_XOUT_H 0x3B

static const uint16_t SAMPLING_PERIOD_MS = 10; // 100 hz
static uint32_t nextSample = 0;

static void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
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

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(I2C_FREQ);
  writeReg(MPU6050_PWR, 0x01);
  writeReg(MPU6050_ACCEL_CFG, 0x00);
  writeReg(MPU6050_GYRO_CFG, 0x00);
  nextSample = millis();
}

void loop() {
  if (int32_t(millis() - nextSample) < 0)
    return;
  int16_t raw[7];
  uint32_t t_ms = millis();
  int32_t jitter = (int32_t)(t_ms - nextSample);
  nextSample += SAMPLING_PERIOD_MS;
  read_raw(raw);
  Serial.print(t_ms);
  Serial.print(',');
  Serial.print(jitter);
  Serial.print(',');
  Serial.print(raw[0]);
  Serial.print(',');
  Serial.print(raw[1]);
  Serial.print(',');
  Serial.print(raw[2]);
  Serial.print(',');
  Serial.print(raw[4]);
  Serial.print(',');
  Serial.print(raw[5]);
  Serial.print(',');
  Serial.print(raw[6]);
  Serial.print(',');
  Serial.print(raw[3]);
  Serial.print('\n');
  // the output line;  t_ms,jitter,ax,ay,az,gx,gy,gz,T
}
