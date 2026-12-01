// comm_espnow.h - eldiven alicisi. Wi-Fi baslatildiktan sonra cagrilir (ayni kanal).
#pragma once
#include <stdint.h>

#pragma pack(push, 1)
struct GloveMsg {
  uint8_t magic;   // 0xA5
  uint8_t seq;     // her yeni komutta +1
  uint8_t cmd;     // 0 DUR, 1 ILERI, 2 GERI, 3 SOL, 4 SAG, 5 SARJA_GIT
  uint8_t crc;     // magic ^ seq ^ cmd
};
#pragma pack(pop)

bool espnowInit();
