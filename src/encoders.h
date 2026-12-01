// encoders.h - PCNT ile 4x quadrature okuma, tasma 32 bit biriktirilir.
#pragma once
#include <stdint.h>

bool encodersInit();
// Ham sayimlar (isaret duzeltmesi yok; ENC_x_SIGN controlTask'ta uygulanir).
void encodersRead(int32_t& left, int32_t& right);
