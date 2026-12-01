#include "motors.h"
#include <Arduino.h>
#include "config.h"

namespace {
constexpr uint32_t DUTY_MAX = (1u << PWM_BITS) - 1;
bool s_ok = false;

void setOne(int pinDir, int pinPwm, float u, float vbat) {
  float duty = fabsf(u) / vbat;
  if (duty > 1.0f) duty = 1.0f;
  int fwd = MOT_DIR_FWD_LEVEL;
  digitalWrite(pinDir, u >= 0.0f ? fwd : !fwd);
  ledcWrite(pinPwm, (uint32_t)(duty * DUTY_MAX + 0.5f));
}
}  // namespace

bool motorsInit() {
  pinMode(PIN_MOT_L_DIR, OUTPUT);
  pinMode(PIN_MOT_R_DIR, OUTPUT);
  digitalWrite(PIN_MOT_L_DIR, LOW);
  digitalWrite(PIN_MOT_R_DIR, LOW);
  s_ok = ledcAttach(PIN_MOT_L_PWM, PWM_FREQ, PWM_BITS) &&
         ledcAttach(PIN_MOT_R_PWM, PWM_FREQ, PWM_BITS);
  motorsKill();
  return s_ok;
}

void motorsSet(float uL, float uR, float vbat) {
  if (!s_ok) return;
  if (!(vbat >= VBAT_VALID_MIN)) { motorsKill(); return; }
  setOne(PIN_MOT_L_DIR, PIN_MOT_L_PWM, uL * MOT_L_SIGN, vbat);
  setOne(PIN_MOT_R_DIR, PIN_MOT_R_PWM, uR * MOT_R_SIGN, vbat);
}

void motorsKill() {
  if (!s_ok) return;
  ledcWrite(PIN_MOT_L_PWM, 0);
  ledcWrite(PIN_MOT_R_PWM, 0);
}
