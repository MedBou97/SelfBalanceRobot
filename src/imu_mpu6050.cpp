#include "imu_mpu6050.h"
#include <Wire.h>
#include "config.h"

namespace {
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_INT_PIN_CFG  = 0x37;
constexpr uint8_t REG_INT_ENABLE   = 0x38;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)IMU_ADDR, (size_t)n, true) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
}  // namespace

bool imuInit(uint8_t* whoAmI) {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ);
  Wire.setTimeOut(5);  // ms; takilirsa kontrol dongusu uzun beklemesin

  uint8_t who = 0;
  if (!readRegs(REG_WHO_AM_I, &who, 1)) { if (whoAmI) *whoAmI = 0; return false; }
  if (whoAmI) *whoAmI = who;

  bool ok = true;
  ok &= writeReg(REG_PWR_MGMT_1, 0x80);      // reset
  delay(100);                                // yalniz acilista (kontrol dongusu baslamadan)
  ok &= writeReg(REG_PWR_MGMT_1, 0x01);      // uyan, saat kaynagi gyro X PLL
  delay(10);
  ok &= writeReg(REG_SMPLRT_DIV, 4);         // 1 kHz / (1+4) = 200 Hz
  ok &= writeReg(REG_CONFIG, 3);             // DLPF 42/44 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 1 << 3);   // +-500 dps
  ok &= writeReg(REG_ACCEL_CONFIG, 1 << 3);  // +-4 g
  ok &= writeReg(REG_INT_PIN_CFG, 0x10);     // aktif HIGH, push-pull, 50 us darbe, her okumada temizle
  ok &= writeReg(REG_INT_ENABLE, 0x01);      // DATA_RDY
  return ok;
}

bool imuRead(ImuRaw& r) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
  for (int i = 0; i < 3; i++) {
    r.a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    r.g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[8 + 2 * i + 1]);  // 6,7 = sicaklik
  }
  return true;
}
