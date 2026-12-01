// storage.h - kalibrasyon degerleri NVS'de (docs/04_yazilim_mimarisi.md kural 6). Yalniz cekirdek 0 gorevleri.
#pragma once

struct Stored {
  float theta0 = 0;        // "dik" aci ofseti [rad]
  bool  theta0Valid = false;
  float gyro[3] = {0, 0, 0};  // gyro ofseti [LSB]
  bool  gyroValid = false;
};

void storageLoad(Stored& s);
void storageSaveTheta0(float theta0);
void storageSaveGyro(const float gyro[3]);
void storageClear();
