// motors.h - DIR + PWM (LEDC, 20 kHz). Gerilim komutu olculen pil gerilimiyle ölceklenir.
#pragma once

bool motorsInit();
// uL, uR: istenen motor gerilimi [V] (olu bolge telafisi ve doyma CAGIRAN tarafta).
// vbat: olculen pil gerilimi. vbat gecersizse motorlar kapali kalir.
void motorsSet(float uL, float uR, float vbat);
// Hemen kapat (watchdog / acil durum; her cekirdekten cagrilabilir).
void motorsKill();
