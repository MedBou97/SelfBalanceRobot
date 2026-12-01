// control.cpp - denge dongusu. KURAL: bu dosyadaki adim fonksiyonunda Serial, delay,
// malloc, Wi-Fi/ESP-NOW cagrisi YOK. I2C yalniz buradan kullanilir.
#include "control.h"
#include <Arduino.h>
#include <esp_timer.h>
#include <esp_task_wdt.h>
#include <driver/gpio.h>
#include "config.h"
#include "shared.h"
#include "imu_mpu6050.h"
#include "encoders.h"
#include "motors.h"

namespace {

constexpr float DEG = 0.01745329252f;
constexpr float TWO_PI_F = 6.28318530718f;

TaskHandle_t s_task = nullptr;
esp_timer_handle_t s_timer = nullptr;
bool s_timerMode = false;

void IRAM_ATTR imuIsr() {
  BaseType_t woken = pdFALSE;
  if (s_task) vTaskNotifyGiveFromISR(s_task, &woken);
  if (woken) portYIELD_FROM_ISR();
}

void timerCb(void*) {
  if (s_task) xTaskNotifyGive(s_task);
}

void startTimerMode() {
  if (s_timerMode) return;
  detachInterrupt(PIN_IMU_INT);
  if (!s_timer) {
    esp_timer_create_args_t a = {};
    a.callback = timerCb;
    a.name = "ctrl5ms";
    esp_timer_create(&a, &s_timer);
  }
  esp_timer_start_periodic(s_timer, (uint64_t)(TS * 1e6f));
  s_timerMode = true;
}

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float signf(float x) { return x > 0 ? 1.0f : (x < 0 ? -1.0f : 0.0f); }

// ---------------- Referans parcasi (make_scenario.m: seg_line / seg_turn) ----------------
struct SegRun {
  Segment seg;
  uint32_t startStep = 0;
  float T = 0, ta = 0, tc = 0, vp = 0, L = 0, sgn = 1;
};

void segStart(SegRun& r, const Segment& s, uint32_t step) {
  r.seg = s;
  r.startStep = step;
  r.T = r.ta = r.tc = r.vp = r.L = 0;
  r.sgn = 1;
  if (s.kind == SegKind::LINE) {
    r.L = fabsf(s.dist);
    r.sgn = s.dist >= 0 ? 1.0f : -1.0f;
    r.ta = MOVE_VMAX / A_MAX;
    r.vp = MOVE_VMAX;
    if (r.L < MOVE_VMAX * r.ta) {
      r.ta = sqrtf(r.L / A_MAX);
      r.vp = A_MAX * r.ta;
    }
    r.tc = (r.vp > 0) ? (r.L - r.vp * r.ta) / r.vp : 0;
    r.T = 2 * r.ta + r.tc;
  } else if (s.kind == SegKind::TURN) {
    r.T = fmaxf(TURN_T_MIN, 1.5f * fabsf(s.dpsi) / TURN_W_PEAK);
  }
}

// tau anindaki referans poz ve hizlar. LINE/TURN bitince son pozda durur.
void segEval(const SegRun& r, float tau, float& X, float& Y, float& psi, float& v, float& w, bool& done) {
  const Segment& s = r.seg;
  X = s.X0; Y = s.Y0; psi = s.psi0; v = 0; w = 0; done = false;
  switch (s.kind) {
    case SegKind::HOLD:
    case SegKind::VEL:
      break;
    case SegKind::LINE: {
      float sd, vd;
      if (tau < r.ta) {
        sd = 0.5f * A_MAX * tau * tau; vd = A_MAX * tau;
      } else if (tau < r.ta + r.tc) {
        sd = 0.5f * A_MAX * r.ta * r.ta + r.vp * (tau - r.ta); vd = r.vp;
      } else if (tau < r.T) {
        float p = tau - r.ta - r.tc;
        sd = 0.5f * A_MAX * r.ta * r.ta + r.vp * r.tc + r.vp * p - 0.5f * A_MAX * p * p;
        vd = r.vp - A_MAX * p;
      } else {
        sd = r.L; vd = 0; done = true;
      }
      X = s.X0 + r.sgn * sd * cosf(s.psi0);
      Y = s.Y0 + r.sgn * sd * sinf(s.psi0);
      v = r.sgn * vd;
      break;
    }
    case SegKind::TURN: {
      float sN = (r.T > 0) ? fminf(tau / r.T, 1.0f) : 1.0f;
      psi = s.psi0 + s.dpsi * (3 * sN * sN - 2 * sN * sN * sN);
      w = (sN < 1.0f) ? s.dpsi * (6 * sN - 6 * sN * sN) / r.T : 0.0f;
      done = tau >= r.T;
      break;
    }
  }
}

// ---------------- Denetleyici durumu ----------------
struct Ctl {
  // kalibrasyon
  bool calibDone = false, calibPoor = false;
  int calTries = 0, calSettle = 0, calN = 0;
  double sum[3] = {0, 0, 0}, sumsq[3] = {0, 0, 0};
  float gyroOff[3] = {0, 0, 0};
  // IMU
  bool imuInitOk = false, imuFault = false;
  int imuFails = 0;
  ImuRaw raw = {};
  bool thInit = false;
  float thF = 0;
  // kestirim
  int32_t encL0 = 0, encR0 = 0;
  float aLp = 0, aRp = 0, vfilt = 0, psih = 0, Xh = 0, Yh = 0;
  float wL = 0, wR = 0;
  float irL = 0, irR = 0;
  // referans ve kontrol
  float sref = 0, vcmd = 0, psic = 0, yawI = 0, af = 0;
  bool fallen = false;
  uint16_t resetGen = 0;
  SegRun seg;
  bool segValid = false;
  uint16_t segDoneId = 0;
  // zamanlama
  uint32_t step = 0;
  float stepUsMax = 0, stepUsWin = 0;
};

Ctl c;

void resetEstimator(int32_t encL, int32_t encR, uint16_t gen) {
  c.encL0 = encL; c.encR0 = encR;
  c.aLp = c.aRp = 0; c.vfilt = 0; c.psih = 0; c.Xh = c.Yh = 0;
  c.sref = 0; c.vcmd = 0; c.psic = 0; c.yawI = 0; c.af = 0;
  c.fallen = false;
  c.segValid = false;
  c.resetGen = gen;
}

void calibrationStep(const Setpoint& sp, bool imuOk) {
  if (!imuOk) return;
  if (c.calSettle < 40) { c.calSettle++; return; }   // 0,2 s otur
  for (int i = 0; i < 3; i++) {
    double g = c.raw.g[i];
    c.sum[i] += g;
    c.sumsq[i] += g * g;
  }
  c.calN++;
  if (c.calN < (int)(GYRO_CAL_S / TS)) return;

  float mean[3], stdMax = 0;
  for (int i = 0; i < 3; i++) {
    mean[i] = (float)(c.sum[i] / c.calN);
    float var = (float)(c.sumsq[i] / c.calN) - mean[i] * mean[i];
    float sd = sqrtf(fmaxf(var, 0.0f)) / IMU_GYRO_LSB_PER_DPS;
    if (sd > stdMax) stdMax = sd;
  }
  bool still = stdMax < GYRO_CAL_STD_MAX;
  if (still) {
    for (int i = 0; i < 3; i++) c.gyroOff[i] = mean[i];
    c.calibDone = true;
  } else if (++c.calTries >= GYRO_CAL_TRIES) {
    if (sp.gyroNvsValid) {
      for (int i = 0; i < 3; i++) c.gyroOff[i] = sp.gyroOffNvs[i];
    } else {
      for (int i = 0; i < 3; i++) c.gyroOff[i] = mean[i];
      c.calibPoor = true;
    }
    c.calibDone = true;
  }
  c.calN = 0;
  for (int i = 0; i < 3; i++) c.sum[i] = c.sumsq[i] = 0;
}

inline bool readActive(int pin, bool activeLow) {
  int lv = gpio_get_level((gpio_num_t)pin);
  return activeLow ? (lv == 0) : (lv != 0);
}

void controlStep() {
  const int64_t t0 = esp_timer_get_time();
  c.step++;

  Setpoint sp;
  setpointRead(sp);

  // ---------- sensorler ----------
  bool imuOk = false;
  if (c.imuInitOk) {
    imuOk = imuRead(c.raw);
    if (imuOk) c.imuFails = 0;
    else if (++c.imuFails >= IMU_FAIL_LIMIT) c.imuFault = true;
  }
  int32_t encL, encR;
  encodersRead(encL, encR);
  if (sp.resetGen != c.resetGen) resetEstimator(encL, encR, sp.resetGen);

  float acc[3], gyr[3];
  for (int i = 0; i < 3; i++) {
    acc[i] = c.raw.a[i] / IMU_ACC_LSB_PER_G;
    gyr[i] = (c.raw.g[i] - c.gyroOff[i]) / IMU_GYRO_LSB_PER_DPS * DEG;  // rad/s
  }
  const float accFwd = IMU_FWD_SIGN * acc[IMU_FWD_AXIS];
  const float accUp  = IMU_UP_SIGN * acc[IMU_UP_AXIS];
  const float thAcc  = atan2f(accFwd, accUp);
  const float thd    = IMU_PITCH_SIGN * gyr[IMU_PITCH_AXIS];
  const float gz     = IMU_YAW_SIGN * gyr[IMU_YAW_AXIS];

  if (!c.calibDone) {
    calibrationStep(sp, imuOk);
    c.thF = thAcc;            // ofset bilinmeden yalniz ivmeolcer
    c.thInit = true;
  } else if (!c.thInit) {
    c.thF = thAcc;
    c.thInit = true;
  } else {
    c.thF = CF_ALPHA * (c.thF + thd * TS) + (1.0f - CF_ALPHA) * thAcc;
  }
  const float th = c.thF - sp.theta0;

  // enkoder: teker-govde BAGIL acisi
  const float k = TWO_PI_F / ENC_CPR;
  const float aL = ENC_L_SIGN * (float)(encL - c.encL0) * k;
  const float aR = ENC_R_SIGN * (float)(encR - c.encR0) * k;
  const float sH = WHEEL_R * ((aL + aR) * 0.5f + th);
  const float vRaw = WHEEL_R * (((aL - c.aLp) + (aR - c.aRp)) / (2 * TS) + thd);
  c.vfilt = 0.5f * c.vfilt + 0.5f * vRaw;
  const float vH = c.vfilt;
  c.wL = 0.5f * c.wL + 0.5f * (aL - c.aLp) / TS;
  c.wR = 0.5f * c.wR + 0.5f * (aR - c.aRp) / TS;
  c.aLp = aL; c.aRp = aR;
  const float psiEnc = WHEEL_R * (aR - aL) / TRACK_D;
  c.psih = YAW_ALPHA * (c.psih + gz * TS) + (1.0f - YAW_ALPHA) * psiEnc;
  c.Xh += vH * cosf(c.psih) * TS;
  c.Yh += vH * sinf(c.psih) * TS;

  // ayrik girisler
  const bool estopBtn = readActive(PIN_ESTOP_BTN, true);
  const bool charging = readActive(PIN_CHG_STAT, true);
  const float seenL = readActive(PIN_IR_L, IR_ACTIVE_LOW) ? 1.0f : 0.0f;
  const float seenR = readActive(PIN_IR_R, IR_ACTIVE_LOW) ? 1.0f : 0.0f;
  c.irL += (seenL - c.irL) * (TS / IR_TAU);
  c.irR += (seenR - c.irR) * (TS / IR_TAU);
  const bool estop = sp.estop || estopBtn;

  // ---------- kontrol ----------
  float uL = 0, uR = 0;
  float Xr = 0, Yr = 0, psir = 0, vr = 0, wr = 0;
  bool balancing = false;

  if (sp.mode == CtrlMode::BALANCE && c.calibDone) {
    if (!c.fallen && fabsf(th) > TILT_CUTOFF_DEG * DEG) c.fallen = true;
    balancing = !c.fallen && !estop && !c.imuFault;

    if (!c.segValid || sp.seg.id != c.seg.seg.id) {
      segStart(c.seg, sp.seg, c.step);
      c.segValid = true;
    }
    bool done;
    segEval(c.seg, (c.step - c.seg.startStep) * TS, Xr, Yr, psir, vr, wr, done);
    if (done && (c.seg.seg.kind == SegKind::LINE || c.seg.seg.kind == SegKind::TURN))
      c.segDoneId = c.seg.seg.id;

    if (balancing) {
      // yol takibi (Kanayama) veya dogrudan hiz komutu
      float vc, wc;
      if (c.seg.seg.kind == SegKind::VEL) {
        vc = sp.seg.v;          // VEL parcasinda v, w id degismeden guncellenir
        wc = sp.seg.w;
      } else {
        const float dX = Xr - c.Xh, dY = Yr - c.Yh;
        const float cp = cosf(c.psih), sn = sinf(c.psih);
        const float ex = cp * dX + sn * dY;
        const float ey = -sn * dX + cp * dY;
        const float ep = atan2f(sinf(psir - c.psih), cosf(psir - c.psih));
        vc = vr * cosf(ep) + TRK_KX * ex;
        wc = wr + vr * (TRK_KY * ey + TRK_KPSI * sinf(ep));
      }
      vc = clampf(vc, -V_MAX, V_MAX);
      wc = clampf(wc, -W_MAX, W_MAX);

      // ivme sinirli hiz komutu ve yol referansi
      const float dv = clampf(vc - c.vcmd, -A_MAX * TS, A_MAX * TS);
      c.vcmd += dv;
      c.sref += c.vcmd * TS;
      c.af += (dv / TS - c.af) * TS / FF_TAU;
      const float thff = FF_TH_A * c.af;
      const float uff = FF_U_V * c.vcmd + FF_U_A * c.af;

      // denge: LQR + ileri besleme
      const float e0 = sH - c.sref, e1 = vH - c.vcmd, e2 = th - thff, e3 = thd;
      const float u0 = -(K_X * sp.gainScale[0] * e0 + K_V * sp.gainScale[1] * e1 +
                         K_TH * sp.gainScale[2] * e2 + K_THD * sp.gainScale[3] * e3) + uff;

      // sapma PID
      c.psic += wc * TS;
      c.psic = c.psih + clampf(c.psic - c.psih, -YAW_E_LIM, YAW_E_LIM);
      const float epsi = c.psic - c.psih;
      c.yawI = clampf(c.yawI + epsi * TS, -YAW_I_LIM, YAW_I_LIM);
      const float delta = YAW_KP * epsi + YAW_KD * (wc - gz) + YAW_KI * c.yawI;

      uL = u0 - delta;
      uR = u0 + delta;
      if (fabsf(uL) > 0.02f) uL += signf(uL) * V_DEADBAND;
      if (fabsf(uR) > 0.02f) uR += signf(uR) * V_DEADBAND;
      const float vav = sp.vbat - V_DROP;
      uL = clampf(uL, -vav, vav);
      uR = clampf(uR, -vav, vav);
    }
  } else if (sp.mode == CtrlMode::TEST && !estop) {
    // motor olcumleri (tekerler havada). Egim kesmesi yok, olu bolge telafisi yok.
    const float lim = fminf(TEST_V_MAX, sp.vbat - V_DROP);
    uL = clampf(sp.testUL, -lim, lim);
    uR = clampf(sp.testUR, -lim, lim);
  }

  if (uL == 0.0f && uR == 0.0f) motorsKill();
  else motorsSet(uL, uR, sp.vbat);

  // ---------- paylasim ----------
  const uint32_t tMs = (uint32_t)(t0 / 1000);
  Snapshot s;
  s.step = c.step;
  s.tMs = tMs;
  s.calibDone = c.calibDone; s.calibPoor = c.calibPoor;
  s.imuOk = imuOk; s.imuFault = c.imuFault || !c.imuInitOk; s.timerMode = s_timerMode;
  s.fallen = c.fallen; s.estopActive = estop; s.estopButton = estopBtn;
  s.balancing = balancing;
  s.resetGenSeen = c.resetGen;
  s.segDoneId = c.segDoneId;
  s.th = th; s.thd = thd; s.gz = gz; s.thRaw = c.thF;
  s.accFwd = accFwd; s.accUp = accUp;
  s.x = sH; s.v = vH; s.psi = c.psih; s.X = c.Xh; s.Y = c.Yh;
  s.Xr = Xr; s.Yr = Yr; s.psir = psir; s.vr = vr; s.vcmd = c.vcmd;
  s.uL = uL; s.uR = uR;
  s.encL = encL; s.encR = encR;
  s.wL = c.wL; s.wR = c.wR;
  s.irL = c.irL; s.irR = c.irR;
  s.charging = charging;
  s.stepUsMax = c.stepUsMax;
  for (int i = 0; i < 3; i++) s.gyroOff[i] = c.gyroOff[i];
  snapshotWrite(s);

  TuneSample ts = {tMs, th, thd, sH, vH, c.psih, uL, uR, c.wL, c.wR};
  tunePush(ts);

  const float us = (float)(esp_timer_get_time() - t0);
  if (us > c.stepUsWin) c.stepUsWin = us;
  if (c.step % 200 == 0) { c.stepUsMax = c.stepUsWin; c.stepUsWin = 0; }
}

void controlTask(void*) {
  // --- donanim kurulumu (dongu oncesi; burada bekleme serbest) ---
  pinMode(PIN_ESTOP_BTN, INPUT_PULLUP);
  pinMode(PIN_CHG_STAT, INPUT_PULLUP);
  pinMode(PIN_IR_L, INPUT);
  pinMode(PIN_IR_R, INPUT);
  motorsInit();
  encodersInit();

  uint8_t who = 0;
  c.imuInitOk = imuInit(&who);
  if (!c.imuInitOk) {
    c.calibDone = true;   // IMU yok: motor/enkoder testleri yapilabilsin, denge acilmaz
    supNote("MPU6050 bulunamadi (WHO_AM_I=0x%02X). Kablolari kontrol et.", who);
    startTimerMode();
  } else {
    if (who != 0x68) supNote("MPU6050 WHO_AM_I=0x%02X (klon olabilir), devam", who);
    pinMode(PIN_IMU_INT, INPUT);
    attachInterrupt(PIN_IMU_INT, imuIsr, RISING);   // ISR cekirdek 1'de kurulur
    ImuRaw dummy;
    imuRead(dummy);                                   // bekleyen kesmeyi temizle
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0) {
      supNote("MPU6050 INT gelmiyor (GPIO%d). Yedek zamanlayici kullaniliyor.", PIN_IMU_INT);
      startTimerMode();
    }
  }
  esp_task_wdt_add(nullptr);

  for (;;) {
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(IMU_INT_TIMEOUT_MS)) == 0 && !s_timerMode) {
      startTimerMode();       // INT kesildi: zamanlayiciya gec (Snapshot.timerMode ile bildirilir)
    }
    esp_task_wdt_reset();
    controlStep();
  }
}

}  // namespace

void controlStart() {
  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, configMAX_PRIORITIES - 1, &s_task, 1);
}
