#include "comm_espnow.h"
#include <Arduino.h>
#include <esp_now.h>
#include "config.h"
#include "shared.h"

namespace {
int s_lastSeq = -1;

bool macAllowed(const uint8_t* mac) {
  bool any = true;
  for (int i = 0; i < 6; i++) if (GLOVE_MAC[i] != 0) any = false;
  return any || memcmp(mac, GLOVE_MAC, 6) == 0;
}

// Wi-Fi gorevinde (cekirdek 0) calisir: kisa tut, yalniz dogrula ve kuyruga koy.
void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (!info || len != (int)sizeof(GloveMsg)) return;
  if (!macAllowed(info->src_addr)) return;
  GloveMsg m;
  memcpy(&m, data, sizeof(m));
  if (m.magic != GLOVE_MAGIC) return;
  if ((uint8_t)(m.magic ^ m.seq ^ m.cmd) != m.crc) return;
  gloveSeen(m.cmd);                     // baglanti canli (tekrar paketleri dahil)
  if (m.seq == s_lastSeq) return;       // ayni komut ikinci kez islenmez
  s_lastSeq = m.seq;
  if (m.cmd > (uint8_t)CmdType::SARJA_GIT) return;
  Command c;
  c.type = (CmdType)m.cmd;
  c.src = CmdSrc::ELDIVEN;
  commandSend(c);
}
}  // namespace

bool espnowInit() {
  if (esp_now_init() != ESP_OK) return false;
  return esp_now_register_recv_cb(onRecv) == ESP_OK;
}
