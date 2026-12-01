// imu_mpu6050.h - MPU6050 kayit seviyesi surucu. YALNIZ controlTask cagirir (I2C kurali).
#pragma once
#include <Arduino.h>

struct ImuRaw {
  int16_t a[3];   // ax, ay, az [LSB]
  int16_t g[3];   // gx, gy, gz [LSB]
};

// I2C'yi baslatir, kayitlari ayarlar (200 Hz, DLPF 42 Hz, +-500 dps, +-4 g, INT veri-hazir).
// whoAmI'ye okunan degeri yazar. Basariliysa true.
bool imuInit(uint8_t* whoAmI);
// 14 baytlik blok okuma (ACCEL_XOUT_H'den). Basariliysa true.
bool imuRead(ImuRaw& r);
