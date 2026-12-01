#include "battery.h"
#include <Arduino.h>
#include "config.h"

static float s_v = -1.0f;

void batteryInit() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);  // ~0..3,1 V
}

float batteryUpdate(float dt) {
  float v = analogReadMilliVolts(PIN_VBAT_ADC) * 0.001f * VBAT_DIV * VBAT_CAL;
  if (s_v < 0.0f) s_v = v;
  else s_v += (v - s_v) * (dt / (VBAT_TAU + dt));
  return s_v;
}
