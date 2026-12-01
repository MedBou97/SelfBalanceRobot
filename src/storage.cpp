#include "storage.h"
#include <Preferences.h>

static const char* NS = "denge";

void storageLoad(Stored& s) {
  Preferences p;
  if (!p.begin(NS, true)) return;   // ilk acilista ad alani yok
  s.theta0Valid = p.isKey("th0");
  s.theta0 = p.getFloat("th0", 0.0f);
  s.gyroValid = p.isKey("gx");
  s.gyro[0] = p.getFloat("gx", 0.0f);
  s.gyro[1] = p.getFloat("gy", 0.0f);
  s.gyro[2] = p.getFloat("gz", 0.0f);
  p.end();
}

void storageSaveTheta0(float theta0) {
  Preferences p;
  if (!p.begin(NS, false)) return;
  p.putFloat("th0", theta0);
  p.end();
}

void storageSaveGyro(const float gyro[3]) {
  Preferences p;
  if (!p.begin(NS, false)) return;
  p.putFloat("gx", gyro[0]);
  p.putFloat("gy", gyro[1]);
  p.putFloat("gz", gyro[2]);
  p.end();
}

void storageClear() {
  Preferences p;
  if (!p.begin(NS, false)) return;
  p.clear();
  p.end();
}
