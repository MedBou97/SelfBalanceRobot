// battery.h - pil gerilimi (GPIO34, ADC1, 100k/27k bolucu). supervisorTask 50 Hz cagirir.
#pragma once

void  batteryInit();
float batteryUpdate(float dt);   // suzulmus gerilim [V]
