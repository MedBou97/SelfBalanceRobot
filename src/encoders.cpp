#include "encoders.h"
#include <driver/pulse_cnt.h>
#include <driver/gpio.h>
#include "config.h"

namespace {
pcnt_unit_handle_t s_unit[2] = {nullptr, nullptr};
constexpr int LIMIT = 30000;

bool makeUnit(int pinA, int pinB, pcnt_unit_handle_t* out) {
  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit = -LIMIT;
  ucfg.high_limit = LIMIT;
  ucfg.flags.accum_count = 1;   // sinira varinca sayimi biriktir (32 bit)
  if (pcnt_new_unit(&ucfg, out) != ESP_OK) return false;

  pcnt_glitch_filter_config_t f = {};
  f.max_glitch_ns = ENC_GLITCH_NS;
  pcnt_unit_set_glitch_filter(*out, &f);

  // 4x quadrature: iki kanal, her biri bir kenari sayar, digerinin seviyesine gore yon
  pcnt_chan_config_t ca = {};
  ca.edge_gpio_num = pinA;
  ca.level_gpio_num = pinB;
  pcnt_channel_handle_t chA = nullptr;
  if (pcnt_new_channel(*out, &ca, &chA) != ESP_OK) return false;
  pcnt_chan_config_t cb = {};
  cb.edge_gpio_num = pinB;
  cb.level_gpio_num = pinA;
  pcnt_channel_handle_t chB = nullptr;
  if (pcnt_new_channel(*out, &cb, &chB) != ESP_OK) return false;

  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  // Hall cikislari acik kollektor olabilir: ic pull-up (enkoder 3,3 V ile beslenir)
  gpio_set_pull_mode((gpio_num_t)pinA, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)pinB, GPIO_PULLUP_ONLY);

  pcnt_unit_add_watch_point(*out, LIMIT);   // biriktirme icin sinirlar izlenmeli
  pcnt_unit_add_watch_point(*out, -LIMIT);
  if (pcnt_unit_enable(*out) != ESP_OK) return false;
  pcnt_unit_clear_count(*out);
  return pcnt_unit_start(*out) == ESP_OK;
}
}  // namespace

bool encodersInit() {
  return makeUnit(PIN_ENC_L_A, PIN_ENC_L_B, &s_unit[0]) &&
         makeUnit(PIN_ENC_R_A, PIN_ENC_R_B, &s_unit[1]);
}

void encodersRead(int32_t& left, int32_t& right) {
  int l = 0, r = 0;
  if (s_unit[0]) pcnt_unit_get_count(s_unit[0], &l);
  if (s_unit[1]) pcnt_unit_get_count(s_unit[1], &r);
  left = l;
  right = r;
}
