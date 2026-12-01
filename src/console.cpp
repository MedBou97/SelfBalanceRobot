#include "console.h"
#include <Arduino.h>
#include "config.h"
#include "shared.h"
#include "storage.h"

namespace {

constexpr float RAD2DEG = 57.2957795f;

enum class Stream : uint8_t { NONE, IMU, ENC, DENGE, IR };
enum class Meas : uint8_t { NONE, STEP, DEADBAND };

Stream s_stream = Stream::NONE;
Meas s_meas = Meas::NONE;
uint32_t s_measHead = 0, s_measT0 = 0;
float s_measV = 0;

// basamak olcumu icin (3,2 s x 200 Hz)
constexpr int MEAS_MAX = 700;
float s_mu[MEAS_MAX], s_mwL[MEAS_MAX], s_mwR[MEAS_MAX];
int s_mn = 0;
float s_dbL = -1, s_dbR = -1;

void help() {
  Serial.println(
    "\n--- Komutlar ---\n"
    "durum                      genel durum\n"
    "izle imu|enc|denge|ir|kapat  canli veri (Serial Plotter uyumlu)\n"
    "denge ac | denge kapat     dengeyi etkinlestir (robot 0,5 s dik tutulunca baslar)\n"
    "kazanc kx kv kth kthd      K carpanlari 0..1.5 (or. kazanc 0 0 0.5 0.5)\n"
    "dikkal                     dengede 5 s ortalama -> dik aci NVS'ye\n"
    "motor l|r|b <V> [s]        TEKERLER HAVADA: sabit gerilim (en cok 6 V, 10 s)\n"
    "adim <V>                   TEKERLER HAVADA: 2 s basamak, hiz ve zaman sabiti\n"
    "olubolge                   TEKERLER HAVADA: 0->3 V rampa, olu bolge\n"
    "ileri | geri | sol | sag | dur | sarj   eldiven komutlarinin aynisi\n"
    "git <m> | don <derece>     ozel manevra\n"
    "acil | birak               acil stop / birak\n"
    "ayar ac | ayar kapat       200 Hz WebSocket kaydi\n"
    "nvs sil                    kalibrasyonlari sil (yeniden baslat)\n");
}

void printStatus() {
  Snapshot n; SupStatus st;
  snapshotRead(n); supStatusRead(st);
  Serial.printf("\nDurum: %s   denge %s   pil %.2f V%s%s\n", stateName(st.state), st.armed ? "ACIK" : "kapali",
                st.vbat, st.vbatValid ? "" : " (gecersiz)", st.lowBatt ? " DUSUK" : "");
  Serial.printf("IMU: %s%s%s  kalibrasyon %s%s  adim max %.0f us  dongu %s\n",
                n.imuOk ? "okunuyor" : "OKUNAMIYOR", n.imuFault ? " HATA" : "", "",
                n.calibDone ? "tamam" : "suruyor", n.calibPoor ? " (zayif)" : "",
                n.stepUsMax, n.timerMode ? "zamanlayici" : "MPU6050 INT");
  Serial.printf("egim %.2f deg  egim hizi %.1f deg/s  sapma %.1f deg  dik ofset %.3f deg\n",
                n.th * RAD2DEG, n.thd * RAD2DEG, n.psi * RAD2DEG, st.theta0 * RAD2DEG);
  Serial.printf("gyro ofset [LSB] %.1f %.1f %.1f\n", n.gyroOff[0], n.gyroOff[1], n.gyroOff[2]);
  Serial.printf("enkoder ham L %ld  R %ld   x %.3f m  v %.3f m/s  X %.3f  Y %.3f\n",
                (long)n.encL, (long)n.encR, n.x, n.v, n.X, n.Y);
  Serial.printf("kazanc carpanlari %.2f %.2f %.2f %.2f\n", st.gainScale[0], st.gainScale[1], st.gainScale[2],
                st.gainScale[3]);
  Serial.printf("acil stop %s (buton %s)  sarj %s  IR L %.2f R %.2f\n", n.estopActive ? "AKTIF" : "yok",
                n.estopButton ? "basili" : "serbest", n.charging ? "var" : "yok", n.irL, n.irR);
  bool gl = st.gloveCount > 0 && millis() - st.gloveLastMs < GLOVE_LINK_TIMEOUT_MS;
  Serial.printf("eldiven %s  paket %lu  son komut %u\n", gl ? "bagli" : "yok", (unsigned long)st.gloveCount,
                st.gloveLastCmd);
}

void printStream() {
  Snapshot n;
  snapshotRead(n);
  switch (s_stream) {
    case Stream::IMU:
      Serial.printf("th:%.2f,thd:%.1f,aFwd:%.3f,aUp:%.3f,gz:%.1f\n", n.th * RAD2DEG, n.thd * RAD2DEG,
                    n.accFwd, n.accUp, n.gz * RAD2DEG);
      break;
    case Stream::ENC:
      Serial.printf("encL:%ld,encR:%ld,aL:%.1f,aR:%.1f,wL:%.2f,wR:%.2f\n", (long)n.encL, (long)n.encR,
                    ENC_L_SIGN * n.encL * 360.0f / ENC_CPR, ENC_R_SIGN * n.encR * 360.0f / ENC_CPR, n.wL, n.wR);
      break;
    case Stream::DENGE:
      Serial.printf("th:%.2f,x:%.3f,v:%.3f,psi:%.1f,uL:%.2f,uR:%.2f,xr:%.3f,vcmd:%.3f\n", n.th * RAD2DEG, n.x,
                    n.v, n.psi * RAD2DEG, n.uL, n.uR, n.Xr, n.vcmd);
      break;
    case Stream::IR:
      Serial.printf("irL:%.2f,irR:%.2f,chg:%d,estop:%d\n", n.irL, n.irR, n.charging, n.estopButton);
      break;
    default: break;
  }
}

void send(CmdType t, float a = 0, float b = 0, float c = 0, float d = 0) {
  Command cmd;
  cmd.type = t; cmd.src = CmdSrc::SERI;
  cmd.a = a; cmd.b = b; cmd.c = c; cmd.d = d;
  if (!commandSend(cmd)) Serial.println("Komut kuyrugu dolu");
}

void startMeas(Meas m, float v) {
  s_meas = m;
  s_measV = v;
  s_measHead = tuneHeadNow();
  s_measT0 = millis();
  s_mn = 0;
  s_dbL = s_dbR = -1;
}

void stepReport() {
  int i0 = -1, i1 = -1;
  for (int i = 0; i < s_mn; i++) if (s_mu[i] != 0) { if (i0 < 0) i0 = i; i1 = i; }
  if (i0 < 0 || i1 - i0 < 150) { Serial.println("Basamak olcumu basarisiz (gerilim uygulanmadi mi? pil/acil stop?)"); return; }
  const int nAvg = 100;   // son 0,5 s
  const char* name[2] = {"Sol", "Sag"};
  float* w[2] = {s_mwL, s_mwR};
  float u = s_mu[i1];
  for (int k = 0; k < 2; k++) {
    float fin = 0;
    for (int i = i1 - nAvg + 1; i <= i1; i++) fin += w[k][i];
    fin /= nAvg;
    int i63 = -1;
    for (int i = i0; i <= i1; i++)
      if (fabsf(w[k][i]) >= 0.632f * fabsf(fin)) { i63 = i; break; }
    float t63 = i63 >= 0 ? (i63 - i0) * TS * 1000.0f : -1;
    Serial.printf("%s teker: %.2f V -> %.2f rad/s (%.0f rpm), zaman sabiti ~%.0f ms, V/w = %.3f V*s/rad%s\n",
                  name[k], u, fin, fin * 60.0f / 6.2832f, t63, fabsf(fin) > 0.1f ? u / fin : 0.0f,
                  fin * u < 0 ? "  YON TERS (MOT_x_SIGN veya ENC_x_SIGN)" : "");
  }
  Serial.println("Not: Ke = (V - I*R)/w; akimi ampermetreyle olc. Sonuclari docs/02_donanim.md'ye yaz.");
}

void updateMeas() {
  if (s_meas == Meas::NONE) return;
  TuneSample buf[16];
  int k;
  while ((k = tuneRead(s_measHead, buf, 16)) > 0) {
    for (int j = 0; j < k; j++) {
      const TuneSample& t = buf[j];
      if (s_meas == Meas::STEP) {
        if (s_mn < MEAS_MAX) { s_mu[s_mn] = t.uL; s_mwL[s_mn] = t.wL; s_mwR[s_mn] = t.wR; s_mn++; }
      } else {
        if (s_dbL < 0 && fabsf(t.wL) > 1.0f && t.uL > 0) s_dbL = t.uL;
        if (s_dbR < 0 && fabsf(t.wR) > 1.0f && t.uR > 0) s_dbR = t.uR;
      }
    }
  }
  SupStatus st;
  supStatusRead(st);
  bool running = st.state == RobotState::TEST;
  uint32_t el = millis() - s_measT0;
  if (s_meas == Meas::DEADBAND && s_dbL >= 0 && s_dbR >= 0 && running) send(CmdType::TEST_DUR);
  if (el > 300 && !running) {
    if (s_meas == Meas::STEP) stepReport();
    else Serial.printf("Olu bolge (havada): sol %s V, sag %s V  -> V_DEADBAND (config.h)\n",
                       s_dbL >= 0 ? String(s_dbL, 2).c_str() : "?", s_dbR >= 0 ? String(s_dbR, 2).c_str() : "?");
    s_meas = Meas::NONE;
  }
}

bool is(const char* a, const char* b) { return a && !strcmp(a, b); }
float num(const char* s, float def = 0) { return s ? atof(s) : def; }

void handleLine(char* line) {
  for (char* p = line; *p; p++) *p = tolower(*p);
  char* save = nullptr;
  char* c0 = strtok_r(line, " \t", &save);
  char* c1 = strtok_r(nullptr, " \t", &save);
  char* c2 = strtok_r(nullptr, " \t", &save);
  char* c3 = strtok_r(nullptr, " \t", &save);
  char* c4 = strtok_r(nullptr, " \t", &save);
  if (!c0) return;

  if (is(c0, "yardim") || is(c0, "help") || is(c0, "?")) help();
  else if (is(c0, "durum")) printStatus();
  else if (is(c0, "izle")) {
    if (is(c1, "imu")) s_stream = Stream::IMU;
    else if (is(c1, "enc")) s_stream = Stream::ENC;
    else if (is(c1, "denge")) s_stream = Stream::DENGE;
    else if (is(c1, "ir")) s_stream = Stream::IR;
    else s_stream = Stream::NONE;
  }
  else if (is(c0, "denge")) send(is(c1, "ac") ? CmdType::DENGE_AC : CmdType::DENGE_KAPAT);
  else if (is(c0, "kazanc")) {
    if (!c4) { Serial.println("kullanim: kazanc kx kv kth kthd"); return; }
    send(CmdType::KAZANC, num(c1), num(c2), num(c3), num(c4));
  }
  else if (is(c0, "dikkal")) send(CmdType::DIKKAL);
  else if (is(c0, "motor")) {
    if (!c2) { Serial.println("kullanim: motor l|r|b <V> [s]"); return; }
    float v = num(c2), dur = num(c3, 2);
    float uL = (is(c1, "l") || is(c1, "b")) ? v : 0;
    float uR = (is(c1, "r") || is(c1, "b")) ? v : 0;
    Serial.println("UYARI: tekerler havada olmali.");
    send(CmdType::MOTOR, uL, uR, dur);
  }
  else if (is(c0, "adim")) {
    if (!c1) { Serial.println("kullanim: adim <V>"); return; }
    Serial.println("UYARI: tekerler havada olmali. 3 s suruyor...");
    startMeas(Meas::STEP, num(c1));
    send(CmdType::ADIM, num(c1));
  }
  else if (is(c0, "olubolge")) {
    Serial.println("UYARI: tekerler havada olmali. 0 -> 3 V rampa...");
    startMeas(Meas::DEADBAND, 0);
    send(CmdType::OLUBOLGE);
  }
  else if (is(c0, "ileri")) send(CmdType::ILERI);
  else if (is(c0, "geri")) send(CmdType::GERI);
  else if (is(c0, "sol")) send(CmdType::SOL);
  else if (is(c0, "sag")) send(CmdType::SAG);
  else if (is(c0, "dur")) send(CmdType::DUR);
  else if (is(c0, "sarj")) send(CmdType::SARJA_GIT);
  else if (is(c0, "git")) { if (c1) send(CmdType::GIT, num(c1)); }
  else if (is(c0, "don")) { if (c1) send(CmdType::DON, num(c1)); }
  else if (is(c0, "acil")) send(CmdType::ACIL);
  else if (is(c0, "birak")) send(CmdType::BIRAK);
  else if (is(c0, "ayar")) send(CmdType::AYAR, is(c1, "ac") ? 1.0f : 0.0f);
  else if (is(c0, "nvs") && is(c1, "sil")) { storageClear(); Serial.println("NVS silindi; yeniden baslat."); }
  else Serial.printf("Bilinmeyen komut: %s  (yardim)\n", c0);
}

void consoleTask(void*) {
  char line[96];
  size_t len = 0;
  uint32_t noteSeq = 0;
  uint32_t lastStream = 0;
  char note[96];
  help();
  for (;;) {
    while (Serial.available()) {
      int ch = Serial.read();
      if (ch == '\r') continue;
      if (ch == '\n') {
        line[len] = 0;
        if (len) handleLine(line);
        len = 0;
      } else if (len < sizeof(line) - 1) {
        line[len++] = (char)ch;
      }
    }
    while (noteRead(noteSeq, note, sizeof(note))) Serial.printf("[%lu ms] %s\n", (unsigned long)millis(), note);
    updateMeas();
    if (s_stream != Stream::NONE && millis() - lastStream >= 50) {
      lastStream = millis();
      printStream();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

}  // namespace

void consoleStart() {
  xTaskCreatePinnedToCore(consoleTask, "console", 6144, nullptr, 1, nullptr, 0);
}
