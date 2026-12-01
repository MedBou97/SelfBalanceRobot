#include "shared.h"
#include <stdarg.h>
#include <freertos/queue.h>

static portMUX_TYPE s_spMux   = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_snapMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_tuneMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_supMux  = portMUX_INITIALIZER_UNLOCKED;

static Setpoint  s_setpoint;
static Snapshot  s_snapshot;
static SupStatus s_sup;
static TuneSample s_tune[TUNE_RING];
static uint32_t   s_tuneHead = 0;   // yazilan toplam ornek sayisi
static QueueHandle_t s_cmdQueue = nullptr;

const char* stateName(RobotState s) {
  switch (s) {
    case RobotState::KALIBRASYON: return "KALIBRASYON";
    case RobotState::BEKLEME:     return "BEKLEME";
    case RobotState::DENGE_TUT:   return "DENGE_TUT";
    case RobotState::HAREKET:     return "HAREKET";
    case RobotState::DONUS:       return "DONUS";
    case RobotState::YANASMA:     return "YANASMA";
    case RobotState::SARJ:        return "SARJ";
    case RobotState::DUSTU:       return "DUSTU";
    case RobotState::ACIL_STOP:   return "ACIL_STOP";
    case RobotState::TEST:        return "TEST";
  }
  return "?";
}

void setpointWrite(const Setpoint& s) { portENTER_CRITICAL(&s_spMux); s_setpoint = s; portEXIT_CRITICAL(&s_spMux); }
void setpointRead(Setpoint& s)        { portENTER_CRITICAL(&s_spMux); s = s_setpoint; portEXIT_CRITICAL(&s_spMux); }
void snapshotWrite(const Snapshot& s) { portENTER_CRITICAL(&s_snapMux); s_snapshot = s; portEXIT_CRITICAL(&s_snapMux); }
void snapshotRead(Snapshot& s)        { portENTER_CRITICAL(&s_snapMux); s = s_snapshot; portEXIT_CRITICAL(&s_snapMux); }

void tunePush(const TuneSample& s) {
  portENTER_CRITICAL(&s_tuneMux);
  s_tune[s_tuneHead % TUNE_RING] = s;
  s_tuneHead++;
  portEXIT_CRITICAL(&s_tuneMux);
}

int tuneRead(uint32_t& readerHead, TuneSample* out, int maxN) {
  int n = 0;
  portENTER_CRITICAL(&s_tuneMux);
  uint32_t head = s_tuneHead;
  if (head - readerHead > (uint32_t)TUNE_RING) readerHead = head - TUNE_RING;  // tasma: eskiler kayip
  while (readerHead != head && n < maxN) {
    out[n++] = s_tune[readerHead % TUNE_RING];
    readerHead++;
  }
  portEXIT_CRITICAL(&s_tuneMux);
  return n;
}

void commandQueueInit() { s_cmdQueue = xQueueCreate(16, sizeof(Command)); }
bool commandSend(const Command& c) { return s_cmdQueue && xQueueSend(s_cmdQueue, &c, 0) == pdTRUE; }
bool commandReceive(Command& c) { return s_cmdQueue && xQueueReceive(s_cmdQueue, &c, 0) == pdTRUE; }

void supStatusWrite(const SupStatus& s) {
  portENTER_CRITICAL(&s_supMux);
  // eldiven alanlari ESP-NOW geri cagirmasindan yazilir; onlari koru
  uint32_t gl = s_sup.gloveLastMs, gc = s_sup.gloveCount; uint8_t gcmd = s_sup.gloveLastCmd;
  s_sup = s;
  s_sup.gloveLastMs = gl; s_sup.gloveCount = gc; s_sup.gloveLastCmd = gcmd;
  portEXIT_CRITICAL(&s_supMux);
}
void supStatusRead(SupStatus& s) { portENTER_CRITICAL(&s_supMux); s = s_sup; portEXIT_CRITICAL(&s_supMux); }

constexpr int NOTE_N = 8, NOTE_LEN = 80;
static char s_notes[NOTE_N][NOTE_LEN];
static uint32_t s_noteSeq = 0;
static portMUX_TYPE s_noteMux = portMUX_INITIALIZER_UNLOCKED;

void supNote(const char* fmt, ...) {
  char buf[NOTE_LEN];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  portENTER_CRITICAL(&s_noteMux);
  memcpy(s_notes[s_noteSeq % NOTE_N], buf, NOTE_LEN);
  s_noteSeq++;
  portEXIT_CRITICAL(&s_noteMux);
}

bool noteRead(uint32_t& readerSeq, char* out, size_t n) {
  bool got = false;
  portENTER_CRITICAL(&s_noteMux);
  if (s_noteSeq - readerSeq > (uint32_t)NOTE_N) readerSeq = s_noteSeq - NOTE_N;
  if (readerSeq != s_noteSeq) {
    strlcpy(out, s_notes[readerSeq % NOTE_N], n);
    readerSeq++;
    got = true;
  }
  portEXIT_CRITICAL(&s_noteMux);
  return got;
}

uint32_t tuneHeadNow() {
  portENTER_CRITICAL(&s_tuneMux);
  uint32_t h = s_tuneHead;
  portEXIT_CRITICAL(&s_tuneMux);
  return h;
}

void gloveSeen(uint8_t cmd) {
  portENTER_CRITICAL(&s_supMux);
  s_sup.gloveLastMs = millis();
  s_sup.gloveCount++;
  s_sup.gloveLastCmd = cmd;
  portEXIT_CRITICAL(&s_supMux);
}
