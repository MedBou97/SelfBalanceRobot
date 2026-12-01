// config.h - tum pinler, sabitler ve kazanclar burada.
// Kaynak: docs/02_donanim.md, docs/03_model_ve_kontrol.md, docs/04_yazilim_mimarisi.md
// Kazanclar TAHMINI motor verisiyle hesaplandi; motor olculunce yeniden hesapla.
// "DOGRULA" yazan her deger donanim uzerinde kontrol edilmeli (docs/05_test_plani.md).
#pragma once
#include <stdint.h>

// ---------- Pinler ----------
constexpr int PIN_I2C_SDA   = 21;
constexpr int PIN_I2C_SCL   = 22;
constexpr int PIN_IMU_INT   = 19;
constexpr int PIN_ENC_L_A   = 32;
constexpr int PIN_ENC_L_B   = 33;
constexpr int PIN_ENC_R_A   = 25;
constexpr int PIN_ENC_R_B   = 26;
constexpr int PIN_MOT_L_DIR = 27;
constexpr int PIN_MOT_L_PWM = 13;
constexpr int PIN_MOT_R_DIR = 16;
constexpr int PIN_MOT_R_PWM = 17;
constexpr int PIN_VBAT_ADC  = 34;   // 100k / 27k bolucu
constexpr int PIN_IR_1      = 35;   // yalniz giris, ic pull-up yok
constexpr int PIN_IR_2      = 39;   // yalniz giris, ic pull-up yok
// Bos pinlerden (02_donanim.md: 4, 18, 23)
constexpr int PIN_ESTOP_BTN  = 4;   // DOGRULA: acil stop butonu GND'ye, aktif LOW (ic pull-up)
constexpr int PIN_CHG_STAT   = 18;  // DOGRULA: sarj devresi CHG/STAT cikisi, aktif LOW (ic pull-up)
constexpr int PIN_LED_STATUS = 23;  // DOGRULA: durum LED'i (220 ohm ile GND'ye)

constexpr int  PIN_IR_L      = PIN_IR_1;  // DOGRULA: sol on IR alici
constexpr int  PIN_IR_R      = PIN_IR_2;  // DOGRULA: sag on IR alici
constexpr bool IR_ACTIVE_LOW = true;      // TSOP tipi alici isaret gorunce LOW verir

// ---------- Wi-Fi SoftAP + WebSocket (telefon) ----------
// ESP-NOW ayni kanali kullanir; eldiven bu kanala sabitlenmeli.
constexpr const char* WIFI_SSID      = "DengeRobotu";
constexpr const char* WIFI_PASS      = "denge2026";  // DEGISTIR: en az 8 karakter
constexpr int         WIFI_CHANNEL   = 6;            // 1, 6 veya 11
constexpr int         WS_PORT        = 80;           // ws://192.168.4.1/ws
constexpr int         WS_MAX_CLIENTS = 2;

// ---------- Eldiven (ESP-NOW) ----------
constexpr uint8_t  GLOVE_MAGIC = 0xA5;
// Eldivenin MAC adresi. Hepsi 0 ise her gondericiden paket kabul edilir (gelistirme).
constexpr uint8_t  GLOVE_MAC[6] = {0, 0, 0, 0, 0, 0};
constexpr uint32_t GLOVE_LINK_TIMEOUT_MS = 2000;

// ---------- Zamanlama ----------
constexpr float TS         = 0.005f;   // 200 Hz kontrol
constexpr int   SUP_HZ     = 50;
constexpr int   TELEM_HZ   = 20;
constexpr int   PWM_FREQ   = 20000;
constexpr int   PWM_BITS   = 10;

// ---------- MPU6050 ----------
constexpr uint8_t  IMU_ADDR             = 0x68;     // AD0 = GND
constexpr uint32_t I2C_FREQ             = 400000;
constexpr float    IMU_ACC_LSB_PER_G    = 8192.0f;  // +-4 g
constexpr float    IMU_GYRO_LSB_PER_DPS = 65.5f;    // +-500 dps
constexpr uint32_t IMU_INT_TIMEOUT_MS   = 20;       // INT gelmezse yedek zamanlayiciya gec
constexpr int      IMU_FAIL_LIMIT       = 3;        // ust uste okuma hatasi -> motorlar kapali
// Eksen eslemesi (sensor eksenleri: 0 = X, 1 = Y, 2 = Z).
// Varsayim: sensorun X'i robotun onune, Z'si yukari bakiyor.
//   theta_acc = atan2(FWD_SIGN * a[FWD], UP_SIGN * a[UP])   (one egilme pozitif)
//   thetadot  = PITCH_SIGN * g[PITCH],  psidot = YAW_SIGN * g[YAW] (sola donus pozitif)
constexpr int   IMU_FWD_AXIS   = 0;  constexpr float IMU_FWD_SIGN   = -1.0f;  // DOGRULA
constexpr int   IMU_UP_AXIS    = 2;  constexpr float IMU_UP_SIGN    =  1.0f;  // DOGRULA
constexpr int   IMU_PITCH_AXIS = 1;  constexpr float IMU_PITCH_SIGN =  1.0f;  // DOGRULA
constexpr int   IMU_YAW_AXIS   = 2;  constexpr float IMU_YAW_SIGN   =  1.0f;  // DOGRULA
constexpr float GYRO_CAL_S          = 2.0f;   // acilista hareketsiz ofset suresi
constexpr float GYRO_CAL_STD_MAX    = 0.5f;   // dps; bunun ustu "hareket var"
constexpr int   GYRO_CAL_TRIES      = 3;

// ---------- Mekanik / motor ----------
constexpr float WHEEL_R      = 0.0325f;  // m (Ø65)
constexpr float TRACK_D      = 0.200f;   // m  DOGRULA: olc
constexpr float ENC_CPR      = 440.0f;   // sayim / teker turu  DOGRULA: olc
constexpr float ENC_L_SIGN   =  1.0f;    // DOGRULA: robot ileri giderken iki aci da artmali
constexpr float ENC_R_SIGN   = -1.0f;    // DOGRULA: motorlar ayna simetrik takili
constexpr uint32_t ENC_GLITCH_NS = 1000;
constexpr float MOT_L_SIGN   =  1.0f;    // DOGRULA: pozitif gerilim tekeri ileri dondurmeli
constexpr float MOT_R_SIGN   = -1.0f;    // DOGRULA
constexpr int   MOT_DIR_FWD_LEVEL = 1;   // DOGRULA: DIR=HIGH ile pozitif yon
constexpr float VBAT_DIV     = (100.0f + 27.0f) / 27.0f;
constexpr float VBAT_CAL     = 1.0f;     // DOGRULA: multimetre / olculen oranini yaz
constexpr float VBAT_TAU     = 0.5f;     // s, pil olcum filtresi
constexpr float VBAT_VALID_MIN = 7.0f;   // bunun alti "pil olcumu yok" -> motorlar kapali
constexpr float V_DROP       = 0.3f;     // surucu dusumu
constexpr float V_DEADBAND   = 0.55f;    // DOGRULA: olc (olubolge komutu)
constexpr float VBAT_LOW     = 9.9f;     // 3S dusuk pil uyarisi
constexpr float TEST_V_MAX   = 6.0f;     // motor testlerinde izin verilen en buyuk gerilim

// ---------- Kestirim ----------
constexpr float CF_ALPHA     = 0.99f;    // egim tamamlayici filtre
constexpr float YAW_ALPHA    = 0.98f;    // gyro + enkoder sapma

// ---------- Denge LQR (V, SI) : u0 = -K * [x-xr, v-vc, th-thff, thd] + uff ----------
constexpr float K_X     = -73.39f;
constexpr float K_V     = -71.98f;
constexpr float K_TH    = -148.38f;
constexpr float K_THD   = -13.94f;

// ---------- Ileri besleme ----------
constexpr float FF_TH_A   = 0.1849f;   // th_ff = FF_TH_A * a_f       [rad/(m/s^2)]
constexpr float FF_U_V    = 3.505f;    // u_ff  = FF_U_V * v + FF_U_A * a_f
constexpr float FF_U_A    = 1.399f;
constexpr float FF_TAU    = 0.15f;     // ivme alcak geciren [s]
constexpr float A_MAX     = 0.4f;      // m/s^2
constexpr float V_MAX     = 0.3f;      // m/s
constexpr float W_MAX     = 2.0f;      // rad/s

// ---------- Sapma PID ----------
constexpr float YAW_KP    = 19.19f;
constexpr float YAW_KD    = 2.209f;
constexpr float YAW_KI    = 38.39f;
constexpr float YAW_I_LIM = 0.2f;      // rad*s
constexpr float YAW_E_LIM = 0.5f;      // rad

// ---------- Rota takibi (Kanayama) ----------
constexpr float TRK_KX = 1.5f, TRK_KY = 10.0f, TRK_KPSI = 3.0f;

// ---------- Manevralar (make_scenario.m ile ayni profiller) ----------
constexpr float MOVE_DIST_M   = 0.5f;   // eldiven ILERI / GERI
constexpr float TURN_DEG      = 90.0f;  // eldiven SOL / SAG
constexpr float MOVE_VMAX     = 0.25f;  // yamuk hiz profili tepe hizi [m/s]
constexpr float TURN_W_PEAK   = 1.6f;   // kubik donus profili tepe hizi [rad/s]
constexpr float TURN_T_MIN    = 1.0f;   // s

// ---------- Guvenlik ----------
constexpr float TILT_CUTOFF_DEG = 45.0f;
constexpr float TILT_START_DEG  = 5.0f;   // BEKLEME -> DENGE_TUT
constexpr float START_HOLD_S    = 0.5f;
constexpr float FALL_RECOVER_S  = 1.0f;   // DUSTU -> BEKLEME: bu sure dik tutulmali
constexpr bool  AUTO_ARM        = false;  // true: acilista "denge ac" gerekmez (final icin)
constexpr uint32_t CTRL_WATCHDOG_MS = 60; // controlTask bu kadar adim atmazsa motorlar kesilir
constexpr float RECOVER_DEG     = 3.0f;   // telemetri: DENGE_TUT'ta bunun ustu "toparlaniyor"
constexpr float UPRIGHT_CAL_S   = 5.0f;   // "dikkal": dengede ortalama suresi

// ---------- Yanasma (IR) - istasyon donanimi netlesince ayarlanacak ----------
constexpr float IR_TAU          = 0.10f;  // s, "gorme orani" filtresi
constexpr float IR_SEEN         = 0.20f;  // bu oranin ustu "isaret var"
constexpr float IR_SEARCH_W     = 0.6f;   // rad/s, arama donusu
constexpr float IR_K_W          = 1.5f;   // w = K * (solOran - sagOran)
constexpr float IR_W_MAX        = 0.8f;   // rad/s
constexpr float IR_ALIGN_TOL    = 0.30f;  // |sol - sag| bunun altinda ileri git
constexpr float DOCK_V          = 0.08f;  // m/s, yaklasma hizi
constexpr float DOCK_LOST_S     = 1.0f;   // isaret bu kadar kaybolursa aramaya don
constexpr float DOCK_SEARCH_S   = 12.0f;  // aramada bulamazsa vazgec
constexpr float DOCK_TIMEOUT_S  = 45.0f;
constexpr float DOCK_CHG_HOLD_S = 1.0f;   // CHG/STAT bu kadar aktif -> SARJ
constexpr bool  DOCK_STALL_DETECT = true; // CHG yoksa: itiyor ama ilerlemiyor -> temas
constexpr float DOCK_STALL_V    = 0.01f;  // m/s
constexpr float DOCK_STALL_S    = 1.5f;

// ---------- Telemetri ----------
constexpr int TUNE_RING  = 64;   // 200 Hz kayit halka tamponu (ornek)
constexpr int TUNE_BATCH = 10;   // ayar modunda bir WebSocket mesajindaki ornek sayisi
