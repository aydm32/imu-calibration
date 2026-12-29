#include <Arduino.h>
#include <Wire.h>
#include <avr/wdt.h>

// ICM-42688-P, I2C, Arduino Nano
// Output: t_ms,jitter_ms,ax,ay,az,gx,gy,gz,temp  (raw counts)
//   accel 16384 LSB/g (+-2 g) | gyro 131 LSB/(deg/s) (+-250 dps)
//   temp_C = raw/132.48 + 25

#define I2C_FREQ 100000UL // raise to 400000UL only once the bus is clean
#define SERIAL_BAUD 115200UL
#define ICM_ADDR 0x68

#define REG_DEVICE_CONFIG 0x11
#define REG_TEMP_DATA1 0x1D
#define REG_INT_STATUS 0x2D
#define REG_PWR_MGMT0 0x4E
#define REG_GYRO_CONFIG0 0x4F
#define REG_ACCEL_CONFIG0 0x50
#define REG_GYRO_CONFIG1 0x51
#define REG_GYRO_ACCEL_CONFIG0 0x52
#define REG_WHO_AM_I 0x75

#define ICM_WHO_AM_I_VAL 0x47
#define PERIOD_MS 10

// FS_SEL (bits 7:5) = 011 -> +-250 dps / +-2 g
// ODR (bits 3:0)    = 1000 -> 100 Hz   (0100 would be 4 kHz!)
#define GYRO_CONFIG_VAL 0x68
#define ACCEL_CONFIG_VAL 0x68
// UI filter BW = ODR/5 = 20 Hz for both
#define UI_FILTER_VAL 0x22
// gyro low-noise (11) + accel low-noise (11)
#define PWR_VAL 0x0F

static uint32_t lastSample = 0;
static uint32_t failCount = 0;

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)ICM_ADDR, (uint8_t)1) != 1)
    return false;
  val = Wire.read();
  return true;
}

static bool writeVerify(uint8_t reg, uint8_t val) {
  uint8_t rb = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    if (writeReg(reg, val) && readReg(reg, rb) && rb == val)
      return true;
    delay(2);
  }
  return false;
}

// raw[0]=temp, raw[1..3]=accel xyz, raw[4..6]=gyro xyz
static bool read_raw(int16_t raw[7]) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(REG_TEMP_DATA1);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)ICM_ADDR, (uint8_t)14) != 14)
    return false;
  for (uint8_t i = 0; i < 7; ++i) {
    uint8_t hr = Wire.read();
    uint8_t lr = Wire.read();
    raw[i] = (int16_t)(((uint16_t)hr << 8) | lr);
  }
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire.begin();
  Wire.setClock(I2C_FREQ);
  Wire.setWireTimeout(3000, true); // reset bus on hang
  delay(100);

  writeReg(REG_DEVICE_CONFIG, 0x01); // soft reset
  delay(10);

  uint8_t who = 0;
  if (!readReg(REG_WHO_AM_I, who) || who != ICM_WHO_AM_I_VAL) {
    Serial.print(F("# WHO_AM_I=0x"));
    Serial.println(who, HEX);
    while (1)
      delay(1000);
  }

  bool ok = true;
  ok &= writeVerify(REG_GYRO_CONFIG0, GYRO_CONFIG_VAL);
  ok &= writeVerify(REG_ACCEL_CONFIG0, ACCEL_CONFIG_VAL);
  ok &= writeVerify(REG_GYRO_CONFIG1, 0x00);
  ok &= writeVerify(REG_GYRO_ACCEL_CONFIG0, UI_FILTER_VAL);
  ok &= writeVerify(REG_PWR_MGMT0, PWR_VAL); // last: turns sensors on
  delay(100);

  Serial.print(ok ? F("# cfg ok\n") : F("# cfg FAIL\n"));
  lastSample = millis();
  wdt_enable(WDTO_2S); // if the Nano boot-loops, delete this line
}

void loop() {
  wdt_reset();

  uint8_t st;
  if (!readReg(REG_INT_STATUS, st)) {
    if (++failCount > 50) {
      Serial.print(F("# int_status_fail\n"));
      failCount = 0;
    }
    return;
  }
  failCount = 0;

  if (!(st & 0x08)) // bit 3 = DATA_RDY_INT
    return;

  uint32_t t_ms = millis();
  int16_t raw[7];
  if (!read_raw(raw)) {
    Serial.print(F("# read_fail\n"));
    lastSample = t_ms;
    return;
  }

  // Reject a corrupt burst: all gyro axes read as 0xFFFF
  if (raw[4] == -1 && raw[5] == -1 && raw[6] == -1) {
    Serial.print(F("# read_corrupt\n"));
    lastSample = t_ms;
    return;
  }

  long jitter = (long)(t_ms - lastSample) - PERIOD_MS;
  lastSample = t_ms;

  char line[96];
  int n =
      snprintf(line, sizeof(line), "%lu,%ld,%d,%d,%d,%d,%d,%d,%d\n", t_ms,
               jitter, raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[0]);
  if (n > 0)
    Serial.write((const uint8_t *)line, n);
}
