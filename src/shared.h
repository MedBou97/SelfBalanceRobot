// shared.h - gorevler arasi veri yapilari.
// Cekirdekler arasi (supervisor <-> control) veri YALNIZ Setpoint ve Snapshot ile,
// portMUX kritik bolgesinde kisa kopya olarak tasinir (docs/04_yazilim_mimarisi.md kural 3).
// Komutlar FreeRTOS kuyrugu ile gelir (yalniz cekirdek 0 gorevleri arasinda).
#pragma once
#include <Arduino.h>
#include "config.h"

// ---------- Robot durumu (telemetri "durum" alani ile ayni sayilar) ----------
enum class RobotState : uint8_t {
  KALIBRASYON = 0, BEKLEME = 1, DENGE_TUT = 2, HAREKET = 3, DONUS = 4,
  YANASMA = 5, SARJ = 6, DUSTU = 7, ACIL_STOP = 8, TEST = 9
};
const char* stateName(RobotState s);

enum class Motion : uint8_t { YOK = 0, STATIK = 1, HAREKET = 2, DONUS = 3, TOPARLANMA = 4 };
enum class Direction : uint8_t { YOK = 0, ILERI = 1, GERI = 2, SOL = 3, SAG = 4 };

// ---------- controlTask calisma bicimi ----------
enum class CtrlMode : uint8_t { OFF = 0, BALANCE = 1, TEST = 2 };

// Referans parcasi. controlTask bunu kendi 200 Hz zamaniyla degerlendirir
// (make_scenario.m: bekle / git / don). VEL: yanasma icin dogrudan v, w.
enum class SegKind : uint8_t { HOLD = 0, LINE = 1, TURN = 2, VEL = 3 };
struct Segment {
  uint16_t id = 0;          // degisince controlTask parcayi bastan baslatir
  SegKind  kind = SegKind::HOLD;
  float X0 = 0, Y0 = 0, psi0 = 0;  // baslangic pozu (HOLD: hedef poz)
  float dist = 0;           // LINE: isaretli mesafe [m]
  float dpsi = 0;           // TURN: isaretli aci [rad]
  float v = 0, w = 0;       // VEL: komut [m/s], [rad/s]
};

// supervisor -> control
struct Setpoint {
  CtrlMode mode = CtrlMode::OFF;
  uint16_t resetGen = 0;    // artinca kestirim/integratorler sifirlanir
  Segment  seg;
  float vbat = 0;           // olculen pil gerilimi [V]
  float gainScale[4] = {1, 1, 1, 1};  // K_X, K_V, K_TH, K_THD carpanlari (adim 6)
  float theta0 = 0;         // "dik" aci ofseti [rad] (NVS)
  float testUL = 0, testUR = 0;  // TEST modunda dogrudan gerilim [V]
  bool  estop = false;      // telefondan / seriden acil stop
  float gyroOffNvs[3] = {0, 0, 0};  // acilis kalibrasyonu basarisizsa yedek [LSB]
  bool  gyroNvsValid = false;
};

// control -> supervisor / telemetri / konsol
struct Snapshot {
  uint32_t step = 0;        // her kontrol adiminda +1 (watchdog)
  uint32_t tMs = 0;
  bool calibDone = false, calibPoor = false;
  bool imuOk = false, imuFault = false, timerMode = false;
  bool fallen = false, estopActive = false, estopButton = false;
  bool balancing = false;
  uint16_t resetGenSeen = 0;
  uint16_t segDoneId = 0;   // bitmis son LINE/TURN parcasinin id'si
  float th = 0, thd = 0, gz = 0;     // [rad], [rad/s]; th = filtre - theta0
  float thRaw = 0;                   // theta0 cikarilmadan [rad]
  float accFwd = 0, accUp = 0;       // [g]
  float x = 0, v = 0, psi = 0, X = 0, Y = 0;
  float Xr = 0, Yr = 0, psir = 0, vr = 0;  // anlik referans
  float vcmd = 0;
  float uL = 0, uR = 0;              // uygulanan gerilim [V]
  int32_t encL = 0, encR = 0;        // ham sayim (isaret duzeltmesiz)
  float wL = 0, wR = 0;              // teker acisal hizi (govdeye gore) [rad/s]
  float irL = 0, irR = 0;            // IR "gorme orani" 0..1
  bool  charging = false;
  float stepUsMax = 0;               // son 1 s'deki en uzun adim [us]
  float gyroOff[3] = {0, 0, 0};      // [LSB]
};

// 200 Hz kayit ornegi (halka tampon; ayar modu ve motor olcumleri)
struct TuneSample {
  uint32_t tMs;
  float th, thd, x, v, psi, uL, uR, wL, wR;
};

void     setpointWrite(const Setpoint& s);
void     setpointRead(Setpoint& s);
void     snapshotWrite(const Snapshot& s);
void     snapshotRead(Snapshot& s);
void     tunePush(const TuneSample& s);                 // yalniz controlTask
// okuyucu kendi sayacini tutar; en fazla maxN ornek dondurur
int      tuneRead(uint32_t& readerHead, TuneSample* out, int maxN);

// ---------- Komutlar ----------
enum class CmdType : uint8_t {
  DUR = 0, ILERI = 1, GERI = 2, SOL = 3, SAG = 4, SARJA_GIT = 5,  // eldiven kodlari
  GIT, DON,                 // a = mesafe [m] / aci [derece]
  ACIL, BIRAK,              // acil stop / birak
  DENGE_AC, DENGE_KAPAT,    // arm / disarm
  KAZANC,                   // a,b,c,d = K carpanlari
  DIKKAL,                   // dik aci kalibrasyonu
  MOTOR,                    // a = uL, b = uR, c = sure [s]
  ADIM,                     // a = gerilim (iki teker), 2 s basamak
  OLUBOLGE,                 // rampa 0 -> 3 V
  TEST_DUR,
  AYAR,                     // a = 1 ac / 0 kapat (200 Hz telemetri)
};
enum class CmdSrc : uint8_t { ELDIVEN = 0, SERI = 1, WIFI = 2 };
struct Command {
  CmdType type;
  CmdSrc  src;
  float a = 0, b = 0, c = 0, d = 0;
};
void commandQueueInit();
bool commandSend(const Command& c);
bool commandReceive(Command& c);   // beklemez

// ---------- Cekirdek 0 ortak durumu (supervisor yazar, digerleri okur) ----------
struct SupStatus {
  RobotState state = RobotState::KALIBRASYON;
  Motion    motion = Motion::YOK;
  Direction dir = Direction::YOK;
  bool armed = false;
  float vbat = 0;
  bool vbatValid = false, lowBatt = false, charging = false;
  bool tuneMode = false;
  bool ctrlWatchdog = false;
  float gainScale[4] = {1, 1, 1, 1};
  float theta0 = 0;
  uint32_t gloveLastMs = 0;
  uint32_t gloveCount = 0;
  uint8_t  gloveLastCmd = 0xFF;
};
void supStatusWrite(const SupStatus& s);   // eldiven alanlarina dokunmaz
void supStatusRead(SupStatus& s);
void gloveSeen(uint8_t cmd);               // ESP-NOW geri cagirmasindan

// Olay notlari (8'lik halka). controlTask DONGUSUNDE cagirma (vsnprintf).
void supNote(const char* fmt, ...);
bool noteRead(uint32_t& readerSeq, char* out, size_t n);   // yeni not varsa true
uint32_t tuneHeadNow();
