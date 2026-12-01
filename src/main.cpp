// main.cpp - gorevleri baslatir; Arduino loop() bos (docs/04_yazilim_mimarisi.md kural 4).
//   cekirdek 1: controlTask   (200 Hz, MPU6050 INT)        - control.cpp
//   cekirdek 0: supervisorTask (50 Hz, durum makinesi)       - state_machine.cpp
//               commTask       (Wi-Fi SoftAP, ESP-NOW, HTTP) - comm_wifi.cpp
//               telemetryTask  (20 Hz WebSocket)             - comm_wifi.cpp
//               consoleTask    (seri komutlar)               - console.cpp
#include <Arduino.h>
#include "config.h"
#include "shared.h"
#include "motors.h"
#include "control.h"
#include "state_machine.h"
#include "comm_wifi.h"
#include "console.h"

void setup() {
  // Motor surucu pinlerini acilista hemen guvenli duruma cek.
  const int motorPins[] = {PIN_MOT_L_DIR, PIN_MOT_L_PWM, PIN_MOT_R_DIR, PIN_MOT_R_PWM};
  for (int p : motorPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== Denge robotu firmware ===");
  Serial.printf("Chip: %s rev %d, %d cekirdek, %lu MHz, flash %lu KB\n", ESP.getChipModel(),
                ESP.getChipRevision(), ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz(),
                (unsigned long)(ESP.getFlashChipSize() / 1024));
  Serial.println("Acilis: 2 s robota dokunma (gyro kalibrasyonu). Komutlar icin: yardim");

  commandQueueInit();
  supervisorStart();   // once gecerli bir Setpoint yayinlansin
  controlStart();
  commStart();
  telemetryStart();
  consoleStart();
}

void loop() {
  vTaskDelete(nullptr);  // loop gorevi kullanilmiyor
}
