#include "state_machine.h"
#include <Arduino.h>
#include "config.h"
#include "shared.h"
#include "battery.h"
#include "motors.h"
#include "storage.h"

namespace {

constexpr float DEG = 0.01745329252f;
constexpr float DT = 1.0f / SUP_HZ;

enum class TestKind : uint8_t { NONE, CONST, STEP, RAMP };
enum class DockPhase : uint8_t { ARA, YAKLAS };

struct Sup {
  SupStatus st;
  Setpoint sp;
  Snapshot snap;
  RobotState state = RobotState::KALIBRASYON;
  float stateT = 0;          // durumda gecen sure [s]
  float uprightT = 0;        // |theta| < esik suresi [s]
  uint16_t segId = 0;
  float refX = 0, refY = 0, refPsi = 0;  // aktif parcanin bitis pozu
  bool hasPending = false;
  Command pending;
  // test
  TestKind test = TestKind::NONE;
  float testUL = 0, testUR = 0, testDur = 0, testV = 0;
  // dik aci kalibrasyonu
  bool upCal = false;
  float upSum = 0, upT = 0;
  int upN = 0;
  // yanasma
  DockPhase dock = DockPhase::ARA;
  float dockT = 0, phaseT = 0, lostT = 0, chgT = 0, stallT = 0;
  // watchdog
  uint32_t lastStep = 0;
  float wdT = 0;
  bool gyroSaved = false, timerNoted = false, vbatNoted = false;
  Stored stored;
};
Sup S;

void enter(RobotState ns, const char* why) {
  if (S.state == ns) return;
  supNote("%s -> %s%s%s", stateName(S.state), stateName(ns), why ? " : " : "", why ? why : "");
  S.state = ns;
  S.stateT = 0;
  S.uprightT = 0;
  S.upCal = false;
  switch (ns) {
    case RobotState::KALIBRASYON:
    case RobotState::BEKLEME:
    case RobotState::SARJ:
    case RobotState::DUSTU:
    case RobotState::ACIL_STOP:
      S.sp.mode = CtrlMode::OFF;
      S.hasPending = false;
      S.test = TestKind::NONE;
      S.sp.testUL = S.sp.testUR = 0;
      break;
    case RobotState::TEST:
      S.sp.mode = CtrlMode::TEST;
      break;
    default:
      S.sp.mode = CtrlMode::BALANCE;
      break;
  }
}

void newSeg(SegKind k) {
  S.segId++;
  if (S.segId == 0) S.segId = 1;
  S.sp.seg = Segment();
  S.sp.seg.id = S.segId;
  S.sp.seg.kind = k;
}

void startHold(float X, float Y, float psi) {
  newSeg(SegKind::HOLD);
  S.sp.seg.X0 = X; S.sp.seg.Y0 = Y; S.sp.seg.psi0 = psi;
  S.refX = X; S.refY = Y; S.refPsi = psi;
  S.st.dir = Direction::YOK;
}

void startLine(float dist) {
  newSeg(SegKind::LINE);
  S.sp.seg.X0 = S.refX; S.sp.seg.Y0 = S.refY; S.sp.seg.psi0 = S.refPsi;
  S.sp.seg.dist = dist;
  S.refX += dist * cosf(S.refPsi);
  S.refY += dist * sinf(S.refPsi);
  S.st.dir = dist >= 0 ? Direction::ILERI : Direction::GERI;
  enter(RobotState::HAREKET, dist >= 0 ? "ileri" : "geri");
}

void startTurn(float dpsi) {
  newSeg(SegKind::TURN);
  S.sp.seg.X0 = S.refX; S.sp.seg.Y0 = S.refY; S.sp.seg.psi0 = S.refPsi;
  S.sp.seg.dpsi = dpsi;
  S.refPsi += dpsi;
  S.st.dir = dpsi >= 0 ? Direction::SOL : Direction::SAG;
  enter(RobotState::DONUS, dpsi >= 0 ? "sol" : "sag");
}

// DUR: hareket sirasinda referansi frenleme mesafesi kadar ileride sabitle
void holdAtStop() {
  const Snapshot& n = S.snap;
  if (S.state == RobotState::HAREKET) {
    float d = n.vr * fabsf(n.vr) / (2 * A_MAX);
    startHold(n.Xr + d * cosf(n.psir), n.Yr + d * sinf(n.psir), n.psir);
  } else if (S.state == RobotState::DONUS) {
    startHold(S.sp.seg.X0, S.sp.seg.Y0, n.psir);
  } else {
    startHold(n.X, n.Y, n.psi);   // yanasma: bulundugu yerde dur
  }
  S.hasPending = false;
  enter(RobotState::DENGE_TUT, "dur");
}

void startDock() {
  newSeg(SegKind::VEL);
  S.dock = DockPhase::ARA;
  S.dockT = S.phaseT = S.lostT = S.chgT = S.stallT = 0;
  S.st.dir = Direction::YOK;
  enter(RobotState::YANASMA, "IR arama");
}

bool isMoveCmd(CmdType t) {
  return t == CmdType::ILERI || t == CmdType::GERI || t == CmdType::SOL || t == CmdType::SAG ||
         t == CmdType::GIT || t == CmdType::DON || t == CmdType::SARJA_GIT;
}

void executeMove(const Command& c) {
  switch (c.type) {
    case CmdType::ILERI: startLine(MOVE_DIST_M); break;
    case CmdType::GERI:  startLine(-MOVE_DIST_M); break;
    case CmdType::SOL:   startTurn(TURN_DEG * DEG); break;
    case CmdType::SAG:   startTurn(-TURN_DEG * DEG); break;
    case CmdType::GIT:   startLine(constrain(c.a, -3.0f, 3.0f)); break;
    case CmdType::DON:   startTurn(constrain(c.a, -360.0f, 360.0f) * DEG); break;
    case CmdType::SARJA_GIT: startDock(); break;
    default: break;
  }
}

bool idleForTest() {
  if (S.state != RobotState::BEKLEME) { supNote("Test yalniz BEKLEME durumunda (simdi %s)", stateName(S.state)); return false; }
  if (!S.st.vbatValid) { supNote("Pil olcumu yok (%.2f V): motor testi yapilamaz", S.st.vbat); return false; }
  return true;
}

void handleCommand(const Command& c) {
  switch (c.type) {
    case CmdType::ACIL:
      S.sp.estop = true;
      enter(RobotState::ACIL_STOP, "komut");
      return;
    case CmdType::BIRAK:
      if (S.state == RobotState::ACIL_STOP) {
        if (S.snap.estopButton) { supNote("Acil stop butonu hala basili"); return; }
        S.sp.estop = false;
        S.st.ctrlWatchdog = false;
        enter(RobotState::BEKLEME, "birakildi");
      } else if (S.state == RobotState::SARJ) {
        enter(RobotState::BEKLEME, "sarjdan cikis");
      }
      return;
    case CmdType::DENGE_AC:
      S.st.armed = true;
      supNote("Denge acik: robotu 0,5 s dik tut, motorlar calisacak");
      return;
    case CmdType::DENGE_KAPAT:
      S.st.armed = false;
      if (S.sp.mode == CtrlMode::BALANCE) enter(RobotState::BEKLEME, "denge kapatildi (robotu tut)");
      else supNote("Denge kapali");
      return;
    case CmdType::KAZANC:
      S.sp.gainScale[0] = constrain(c.a, 0.0f, 1.5f);
      S.sp.gainScale[1] = constrain(c.b, 0.0f, 1.5f);
      S.sp.gainScale[2] = constrain(c.c, 0.0f, 1.5f);
      S.sp.gainScale[3] = constrain(c.d, 0.0f, 1.5f);
      supNote("Kazanc carpanlari: x %.2f  v %.2f  th %.2f  thd %.2f",
              S.sp.gainScale[0], S.sp.gainScale[1], S.sp.gainScale[2], S.sp.gainScale[3]);
      return;
    case CmdType::DIKKAL:
      if (S.state != RobotState::DENGE_TUT) { supNote("dikkal yalniz DENGE_TUT durumunda"); return; }
      S.upCal = true; S.upSum = 0; S.upN = 0; S.upT = 0;
      supNote("Dik aci kalibrasyonu: %.0f s robota dokunma", UPRIGHT_CAL_S);
      return;
    case CmdType::MOTOR:
      if (!idleForTest()) return;
      S.test = TestKind::CONST;
      S.testUL = constrain(c.a, -TEST_V_MAX, TEST_V_MAX);
      S.testUR = constrain(c.b, -TEST_V_MAX, TEST_V_MAX);
      S.testDur = constrain(c.c > 0 ? c.c : 2.0f, 0.1f, 10.0f);
      enter(RobotState::TEST, "motor");
      return;
    case CmdType::ADIM:
      if (!idleForTest()) return;
      S.test = TestKind::STEP;
      S.testV = constrain(c.a, -TEST_V_MAX, TEST_V_MAX);
      S.testDur = 3.0f;                 // 0,5 s sifir + 2 s basamak + 0,5 s sifir
      enter(RobotState::TEST, "basamak");
      return;
    case CmdType::OLUBOLGE:
      if (!idleForTest()) return;
      S.test = TestKind::RAMP;
      S.testDur = 3.0f;                 // 0 -> 3 V, 1 V/s
      enter(RobotState::TEST, "olu bolge rampasi");
      return;
    case CmdType::TEST_DUR:
      if (S.state == RobotState::TEST) enter(RobotState::BEKLEME, "test durduruldu");
      return;
    case CmdType::AYAR:
      S.st.tuneMode = c.a > 0.5f;
      supNote("Ayar kaydi (200 Hz WebSocket) %s", S.st.tuneMode ? "acik" : "kapali");
      return;
    case CmdType::DUR:
      if (S.state == RobotState::HAREKET || S.state == RobotState::DONUS || S.state == RobotState::YANASMA)
        holdAtStop();
      else if (S.state == RobotState::TEST)
        enter(RobotState::BEKLEME, "test durduruldu");
      S.hasPending = false;
      return;
    default:
      break;
  }
  if (isMoveCmd(c.type)) {
    if (S.state == RobotState::DENGE_TUT) {
      executeMove(c);
    } else if (S.state == RobotState::HAREKET || S.state == RobotState::DONUS) {
      S.pending = c;          // tek yer: son gelen komut bekler
      S.hasPending = true;
      supNote("Komut manevra bitince calisacak");
    } else {
      supNote("Komut reddedildi: durum %s", stateName(S.state));
    }
  }
}

void runTest() {
  float t = S.stateT;
  float uL = 0, uR = 0;
  switch (S.test) {
    case TestKind::CONST: uL = S.testUL; uR = S.testUR; break;
    case TestKind::STEP:  if (t >= 0.5f && t < 2.5f) uL = uR = S.testV; break;
    case TestKind::RAMP:  uL = uR = t * 1.0f; break;
    default: break;
  }
  S.sp.testUL = uL;
  S.sp.testUR = uR;
  if (t >= S.testDur) enter(RobotState::BEKLEME, "test bitti");
}

void runDock() {
  const Snapshot& n = S.snap;
  S.dockT += DT; S.phaseT += DT;
  const bool seen = fmaxf(n.irL, n.irR) >= IR_SEEN;
  float v = 0, w = 0;

  S.chgT = n.charging ? S.chgT + DT : 0;
  if (S.chgT >= DOCK_CHG_HOLD_S) { enter(RobotState::SARJ, "sarj basladi, motorlar kapali"); return; }

  if (S.dock == DockPhase::ARA) {
    w = IR_SEARCH_W;
    if (seen) { S.dock = DockPhase::YAKLAS; S.phaseT = 0; S.lostT = 0; supNote("IR isaret bulundu"); }
    else if (S.phaseT >= DOCK_SEARCH_S) { holdAtStop(); supNote("Istasyon bulunamadi"); return; }
  } else {
    if (seen) {
      S.lostT = 0;
      w = constrain(IR_K_W * (n.irL - n.irR), -IR_W_MAX, IR_W_MAX);
      bool aligned = n.irL >= IR_SEEN && n.irR >= IR_SEEN && fabsf(n.irL - n.irR) < IR_ALIGN_TOL;
      v = aligned ? DOCK_V : 0.0f;
    } else {
      S.lostT += DT;
      if (S.lostT >= DOCK_LOST_S) { S.dock = DockPhase::ARA; S.phaseT = 0; supNote("IR isaret kayboldu, arama"); }
    }
    if (DOCK_STALL_DETECT && n.vcmd >= 0.5f * DOCK_V && fabsf(n.v) < DOCK_STALL_V) S.stallT += DT;
    else S.stallT = 0;
    if (S.stallT >= DOCK_STALL_S) { enter(RobotState::SARJ, "temas (ilerleme yok), motorlar kapali"); return; }
  }
  if (S.dockT >= DOCK_TIMEOUT_S) { holdAtStop(); supNote("Yanasma zaman asimi"); return; }
  S.sp.seg.v = v;   // id ayni: controlTask yeni v, w'yi her adimda okur
  S.sp.seg.w = w;
}

void updateLed() {
  uint32_t ms = millis();
  bool on;
  switch (S.state) {
    case RobotState::KALIBRASYON: on = (ms / 100) & 1; break;
    case RobotState::BEKLEME:     on = (ms % 1000) < 100; break;
    case RobotState::TEST:        on = (ms / 250) & 1; break;
    case RobotState::SARJ:        on = (ms % 2000) < 1000; break;
    case RobotState::DUSTU:
    case RobotState::ACIL_STOP:   on = (ms / 200) & 1; break;
    default:                      on = true; break;
  }
  digitalWrite(PIN_LED_STATUS, on);
}

void tick() {
  snapshotRead(S.snap);
  const Snapshot& n = S.snap;
  S.stateT += DT;

  // ---- pil ----
  float vb = batteryUpdate(DT);
  S.st.vbat = vb;
  S.st.vbatValid = vb >= VBAT_VALID_MIN;
  S.st.lowBatt = S.st.vbatValid && vb < VBAT_LOW;
  S.st.charging = n.charging;
  S.sp.vbat = vb;
  if (!S.st.vbatValid && !S.vbatNoted && millis() > 3000) {
    S.vbatNoted = true;
    supNote("Pil olcumu %.2f V (< %.1f V): motorlar calismaz. USB ile normal.", vb, VBAT_VALID_MIN);
  }
  if (S.st.vbatValid) S.vbatNoted = false;

  // ---- controlTask watchdog ----
  if (n.step == S.lastStep) S.wdT += DT; else S.wdT = 0;
  S.lastStep = n.step;
  if (S.wdT * 1000.0f >= CTRL_WATCHDOG_MS && millis() > 3000 && !S.st.ctrlWatchdog) {
    motorsKill();
    S.st.ctrlWatchdog = true;
    enter(RobotState::ACIL_STOP, "controlTask durdu (watchdog)");
  }
  if (S.st.ctrlWatchdog) motorsKill();

  if (n.timerMode && !S.timerNoted) { S.timerNoted = true; supNote("Kontrol dongusu yedek zamanlayicida (MPU6050 INT yok)"); }

  // ---- kalibrasyon sonucu ----
  if (n.calibDone && !S.gyroSaved && n.imuOk) {
    S.gyroSaved = true;
    if (!n.calibPoor) {
      bool differs = !S.stored.gyroValid;
      for (int i = 0; i < 3; i++) if (fabsf(n.gyroOff[i] - S.stored.gyro[i]) > 2.0f) differs = true;
      if (differs) storageSaveGyro(n.gyroOff);
    } else {
      supNote("Gyro kalibrasyonu sirasinda robot hareketliydi; ofset zayif");
    }
  }

  // ---- komutlar ----
  Command c;
  while (commandReceive(c)) handleCommand(c);

  // ---- guvenlik gecisleri (controlTask motorlari zaten kesti) ----
  const bool balancingState = S.sp.mode == CtrlMode::BALANCE;
  if (balancingState || S.state == RobotState::TEST || S.state == RobotState::BEKLEME) {
    if (n.estopActive && S.state != RobotState::ACIL_STOP)
      enter(RobotState::ACIL_STOP, n.estopButton ? "buton" : "komut");
    else if (balancingState && n.fallen)
      enter(RobotState::DUSTU, "egim > 45 derece");
    else if (balancingState && n.imuFault)
      enter(RobotState::ACIL_STOP, "IMU hatasi");
  }

  // ---- durum makinesi ----
  const bool upright = fabsf(n.th) < TILT_START_DEG * DEG;
  switch (S.state) {
    case RobotState::KALIBRASYON:
      if (n.calibDone) enter(RobotState::BEKLEME, n.imuFault ? "IMU yok" : "gyro ofseti alindi");
      break;

    case RobotState::BEKLEME:
      S.uprightT = (upright && n.imuOk) ? S.uprightT + DT : 0;
      if (S.st.armed && S.st.vbatValid && !n.imuFault && !n.estopActive && S.uprightT >= START_HOLD_S) {
        S.sp.resetGen++;
        startHold(0, 0, 0);
        enter(RobotState::DENGE_TUT, "denge basladi");
      }
      break;

    case RobotState::DENGE_TUT:
      if (S.upCal) {
        if (fabsf(n.v) < 0.05f) { S.upSum += n.thRaw; S.upN++; }
        S.upT += DT;
        if (S.upT >= UPRIGHT_CAL_S && S.upN > 0) {
          S.sp.theta0 = S.upSum / S.upN;
          storageSaveTheta0(S.sp.theta0);
          S.upCal = false;
          supNote("Dik aci = %.3f derece, NVS'ye kaydedildi", S.sp.theta0 / DEG);
        }
      }
      if (S.hasPending) { S.hasPending = false; executeMove(S.pending); }
      break;

    case RobotState::HAREKET:
    case RobotState::DONUS:
      if (n.segDoneId == S.segId && n.resetGenSeen == S.sp.resetGen) {
        S.st.dir = Direction::YOK;
        enter(RobotState::DENGE_TUT, "manevra bitti");
      }
      break;

    case RobotState::YANASMA:
      runDock();
      break;

    case RobotState::DUSTU:
      S.uprightT = upright ? S.uprightT + DT : 0;
      if (S.uprightT >= FALL_RECOVER_S) enter(RobotState::BEKLEME, "robot kaldirildi");
      break;

    case RobotState::TEST:
      runTest();
      break;

    case RobotState::ACIL_STOP:
      // yalniz buton sebebiyle girildiyse: buton 1 s birakili kalinca BEKLEME
      S.uprightT = (!n.estopButton) ? S.uprightT + DT : 0;
      if (!S.sp.estop && !S.st.ctrlWatchdog && !n.imuFault && S.uprightT >= 1.0f)
        enter(RobotState::BEKLEME, "acil stop butonu birakildi");
      break;

    case RobotState::SARJ:
      break;
  }

  // ---- telemetri icin hareket bilgisi ----
  switch (S.state) {
    case RobotState::DENGE_TUT:
      S.st.motion = fabsf(n.th) > RECOVER_DEG * DEG ? Motion::TOPARLANMA : Motion::STATIK; break;
    case RobotState::HAREKET:
    case RobotState::YANASMA: S.st.motion = Motion::HAREKET; break;
    case RobotState::DONUS:   S.st.motion = Motion::DONUS; break;
    default:                  S.st.motion = Motion::YOK; break;
  }
  if (S.sp.mode != CtrlMode::BALANCE) S.st.dir = Direction::YOK;

  S.st.state = S.state;
  memcpy(S.st.gainScale, S.sp.gainScale, sizeof(S.st.gainScale));
  S.st.theta0 = S.sp.theta0;
  setpointWrite(S.sp);
  supStatusWrite(S.st);
  updateLed();
}

void supervisorTask(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    tick();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / SUP_HZ));
  }
}

}  // namespace

void supervisorStart() {
  pinMode(PIN_LED_STATUS, OUTPUT);
  batteryInit();
  storageLoad(S.stored);
  S.st.armed = AUTO_ARM;
  S.sp.theta0 = S.stored.theta0Valid ? S.stored.theta0 : 0.0f;
  for (int i = 0; i < 3; i++) S.sp.gyroOffNvs[i] = S.stored.gyro[i];
  S.sp.gyroNvsValid = S.stored.gyroValid;
  S.sp.vbat = batteryUpdate(DT);
  setpointWrite(S.sp);           // controlTask baslamadan gecerli bir Setpoint olsun
  S.st.theta0 = S.sp.theta0;
  supStatusWrite(S.st);
  xTaskCreatePinnedToCore(supervisorTask, "supervisor", 4096, nullptr, 3, nullptr, 0);
}
