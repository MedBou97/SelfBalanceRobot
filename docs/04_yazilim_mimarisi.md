# 04 – Yazılım mimarisi (ESP32)

## Araç zinciri
VS Code + PlatformIO, `platform = espressif32` (Arduino çekirdeği 4.0, ESP-IDF 6.1), `board = esp32dev`, `framework = arduino`, `board_build.partitions = huge_app.csv` (3 MB uygulama, OTA yok). ESP-IDF sürücüleri doğrudan kullanılır: PCNT (`driver/pulse_cnt.h`), LEDC, esp_timer, NVS (`Preferences`), `esp_http_server` (WebSocket), `esp_now`. Dış kütüphane yok. ROS/micro-ROS kullanılmıyor (06_karar_kaydi.md).

Klasör yapısı:
```
src/
  main.cpp            görevleri başlatır, loop() boş
  config.h            pinler, sabitler, kazançlar, eksen/işaret eşlemeleri (tek yer)
  shared.*            Setpoint / Snapshot, 200 Hz kayıt halkası, komut kuyruğu, olay notları
  imu_mpu6050.*       kayıt seviyesi sürücü (yalnız controlTask)
  encoders.*          PCNT 4x quadrature, 32 bit biriktirme
  motors.*            DIR + LEDC PWM 20 kHz, pil gerilimiyle ölçekleme
  battery.*           ADC1 + filtre
  control.*           controlTask: kalibrasyon, kestirim, Kanayama, LQR + FF, sapma PID, güvenlik
  state_machine.*     supervisorTask: durumlar, komutlar, manevralar, testler, yanaşma, watchdog, LED
  storage.*           NVS (gyro ofseti, dik açı)
  comm_espnow.*       eldiven alıcısı
  comm_wifi.*         SoftAP + HTTP/WebSocket sunucusu, telemetryTask, hata ayıklama sayfası
  console.*           seri konsol: komutlar, canlı izleme, motor ölçümleri
```

## Görevler (FreeRTOS)
| Görev | Çekirdek | Hız | Öncelik | İş |
|---|---|---|---|---|
| `controlTask` | 1 | 200 Hz, MPU6050 INT tetikler (INT yoksa esp_timer 5 ms) | configMAX_PRIORITIES−1 | IMU → filtre → enkoder → kestirim → referans → LQR + FF + sapma → PWM; eğim/acil stop/IMU kesmesi |
| `supervisorTask` | 0 | 50 Hz | 3 | durum makinesi, komut kuyruğu, manevra hedefleri, pil, controlTask watchdog'u, LED |
| `commTask` | 0 | 10 Hz | 2 | Wi-Fi SoftAP + ESP-NOW + HTTP sunucusunu başlatır; eldiven bağlantısını izler |
| HTTP sunucu görevi | 0 | olay | 2 | `/` sayfası, `/ws` WebSocket (ESP-IDF `esp_http_server`) |
| `telemetryTask` | 0 | 20 Hz | 1 | Snapshot → WebSocket (ayar modunda 200 Hz kayıt, 10'arlı paket) |
| `consoleTask` | 0 | 100 Hz | 1 | seri komutlar ve çıktı (Serial yalnız burada) |

ESP-NOW alma geri çağırması Wi-Fi görevinde (çekirdek 0) çalışır; yalnız doğrular ve komut kuyruğuna koyar.

## Kesin kurallar
1. `controlTask` beklemez: Serial, delay, malloc, Wi-Fi/ESP-NOW/WebSocket çağrısı yok. Bir adım < 2 ms; ölçümden PWM'e gecikme < 10 ms. (Yalnız açılıştaki donanım kurulumu bekleyebilir.)
2. I2C (MPU6050) yalnız `controlTask` içinden okunur.
3. Çekirdekler arası veri yalnız iki yapı ile (`src/shared.h`):
   - `Setpoint` (supervisor → control): mod (OFF/BALANCE/TEST), sıfırlama sayacı, referans parçası (HOLD/LINE/TURN/VEL), pil gerilimi, kazanç çarpanları, dik açı ofseti, test gerilimleri, acil stop, NVS gyro ofseti.
   - `Snapshot` (control → supervisor/telemetri/konsol): adım sayacı, θ, θ̇, ivme, x, v, ψ, X, Y, anlık referans, uL, uR, enkoder, teker hızları, IR, şarj, bayraklar, adım süresi.
   - Kopyalama `portENTER_CRITICAL` içinde. 200 Hz kayıt halkası (`TuneSample`) da aynı kuralla yazılır. Kuyruk yalnız komutlar için.
4. Arduino `loop()` boş (`vTaskDelete(NULL)`); görevler `xTaskCreatePinnedToCore` ile.
5. Watchdog: `controlTask` görev watchdog'unu her adımda besler. `supervisorTask`, Snapshot adım sayacı 60 ms artmazsa motorları kendisi keser ve ACIL_STOP'a geçer.
6. Kazançlar, pinler, eksen ve işaret eşlemeleri yalnız `config.h`'de. Kalibrasyon değerleri (gyro ofseti, dik açı) NVS'de.

## controlTask akışı (referans: `controller_step.m`)
1. `Setpoint` kopyala; sıfırlama sayacı değiştiyse kestirim ve integratörleri sıfırla (enkoder ofseti = anlık sayım).
2. MPU6050 oku (14 bayt). Üst üste 3 hata → IMU hatası, motorlar kapalı.
3. Açılışta 2 s gyro ofseti (σ < 0,5 °/s değilse yeniden; 3 denemeden sonra NVS'deki değer).
4. θ = 0,99·(θ + θ̇·Ts) + 0,01·atan2(a_ileri, a_yukarı) − θ₀. Eksenler `config.h`'deki eşlemeyle seçilir.
5. Enkoder α (teker-gövde açısı) → x = r·((αL+αR)/2 + θ), v (2 örnek ortalama), ψ = 0,98·(ψ + gz·Ts) + 0,02·ψ_enc, odometri X, Y.
6. Referans parçası robotun kendi 200 Hz zamanıyla değerlendirilir: HOLD (sabit poz), LINE (yamuk hız profili, v_max 0,25 m/s, a_max 0,4 m/s²), TURN (kübik, T = max(1, 1,5·|Δψ|/1,6) s), VEL (yanaşma için doğrudan v, ω).
7. Kanayama → v_c, ω_c; ivme sınırlı v_cmd; ileri besleme; LQR; sapma PID; ölü bölge; doyma (V_pil − 0,3).
8. |θ| > 45° → motorlar o adımda kapanır (düştü kilidi). Acil stop butonu doğrudan okunur.
9. PWM = |u| / V_pil, DIR = işaret. Snapshot ve kayıt örneği yayınla.

## Durum makinesi (supervisorTask)
| Durum (kod) | Motor | Giriş | Çıkış |
|---|---|---|---|
| KALIBRASYON (0) | kapalı | açılış | gyro ofseti alındı → BEKLEME |
| BEKLEME (1) | kapalı | kalibrasyon bitti / düştü / acil stop bırakıldı / test bitti | `denge ac` yapıldıysa, pil geçerli, IMU sağlam ve 0,5 s boyunca \|θ\| < 5° → DENGE_TUT |
| DENGE_TUT (2) | açık | denge başladı / manevra bitti / DUR | eldiven komutu |
| HAREKET (3) | açık | İLERİ/GERİ (±0,5 m) | profil bitti → DENGE_TUT |
| DONUS (4) | açık | SOL/SAĞ (±90°) | profil bitti → DENGE_TUT |
| YANASMA (5) | açık | SARJA_GIT | CHG/STAT 1 s aktif veya temas (itiyor, ilerlemiyor 1,5 s) → SARJ; bulamazsa/45 s → DENGE_TUT |
| SARJ (6) | kapalı (dock'a yaslanmış) | temas | `birak` veya yeniden başlatma |
| DUSTU (7) | kapalı | \|θ\| > 45° | robot 1 s dik tutulunca → BEKLEME |
| ACIL_STOP (8) | kapalı | buton / telefon / seri / IMU hatası / watchdog | buton 1 s bırakılınca (yalnız buton sebebiyse) veya `birak` → BEKLEME |
| TEST (9) | test gerilimi | `motor`, `adim`, `olubolge` (yalnız BEKLEME'den) | süre bitti / `dur` → BEKLEME |

- DUSTU ve ACIL_STOP'ta motorları `controlTask` aynı adımda keser; supervisor yalnız durumu günceller.
- Açılışta denge kapalıdır (`AUTO_ARM = false`). `denge ac` komutu gerekir. Final için `AUTO_ARM = true` yapılabilir.
- Manevra sürerken gelen komut: DUR her zaman hemen uygulanır (referans, frenleme mesafesi kadar ileride sabitlenir). Diğer hareket komutlarından **son gelen bir tanesi** saklanır ve manevra bitince çalışır.
- Eldiven susarsa robot DENGE_TUT'ta kalır, durmaz.

## Eldiven → robot (ESP-NOW)
```c
typedef struct __attribute__((packed)) {
  uint8_t  magic;   // 0xA5
  uint8_t  seq;     // her yeni komutta +1
  uint8_t  cmd;     // 0 DUR, 1 ILERI, 2 GERI, 3 SOL, 4 SAG, 5 SARJA_GIT
  uint8_t  crc;     // magic ^ seq ^ cmd
} GloveMsg;
```
- Eldiven, robotun **SoftAP MAC adresine** ve `WIFI_CHANNEL` kanalına (şu an 6) gönderir. Robot MAC'i açılışta seri porta yazılır.
- Aynı seq ikinci kez işlenmez (eldiven aynı komutu güvenilirlik için birkaç kez gönderebilir; bağlantı canlılığı için de sayılır).
- `config.h` `GLOVE_MAC` hepsi 0 ise her gönderici kabul edilir (geliştirme); eldiven MAC'i yazılınca yalnız o kabul edilir.
- Paket biçimi eldiven ekibiyle (Elektronik/Biyomedikal) ortak sabitlenecek.

## Robot → telefon (Wi-Fi SoftAP + WebSocket)
Şartname: şarj durumu ve eğim en az 1 Hz, bağlantı 2 s'den fazla kopmamalı. Kablosuz yöntem serbest. Karar gerekçesi: 06_karar_kaydi.md.

**Bağlantı**
- Robot kendi erişim noktasını açar (SoftAP). SSID `DengeRobotu`, WPA2 şifresi ve kanal `config.h`'de (`WIFI_SSID`, `WIFI_PASS`, `WIFI_CHANNEL`). BLE yığını kullanılmaz.
- Wi-Fi güç tasarrufu kapalı (`WIFI_PS_NONE`).
- Robot IP'si `192.168.4.1`. WebSocket: `ws://192.168.4.1/ws` (port 80). `http://192.168.4.1/` adresinde canlı değerleri ve eğim grafiğini gösteren hata ayıklama sayfası var (telefon tarayıcısından açılabilir).
- En fazla 2 istemci. 20 Hz durum akışı kalp atışı görevi görür: istemci 2 s veri alamazsa yeniden bağlanmalı. Gönderim hatasında robot istemciyi kapatır.
- Android, internet çıkışı olmayan ağda "bağlı kalınsın mı?" diye sorar; "evet" seçilmeli. Kabul testinde kopma süresi ölçülecek.

**Telefon → robot:** metin (text) çerçeveleri. Hareket komutu kabul edilmez; şartnameye göre hareket komutu yalnız eldivenden gelir.
| Metin | Etki |
|---|---|
| `acil` (veya `estop`) | ACIL_STOP |
| `birak` | acil stop'u bırak → BEKLEME |
| `ayar 1` / `ayar 0` | 200 Hz ayar kaydını aç / kapat |

**Robot → telefon:** ikili (binary) çerçeve, little-endian, `packed`. Her mesaj 8 baytlık başlıkla başlar:
| Bayt | Alan | Tip | Not |
|---|---|---|---|
| 0 | tip | uint8 | 1 = durum, 2 = ayar kaydı |
| 1 | sürüm | uint8 | 1 |
| 2 | seq | uint16 | her mesajda +1 (kayıp tespiti) |
| 4 | t | uint32 | ms, açılıştan beri |

**Tip 1 – durum**, 20 Hz, toplam **27 bayt**:
| Bayt | Alan | Tip | Birim |
|---|---|---|---|
| 8 | eğim θ (öne pozitif) | int16 | 0,01° |
| 10 | eğim hızı θ̇ | int16 | 0,1 °/s |
| 12 | ivme, ileri ekseni | int16 | mg |
| 14 | ivme, yukarı ekseni | int16 | mg |
| 16 | hız v | int16 | mm/s |
| 18 | sapma ψ (sola pozitif) | int16 | 0,1° |
| 20 | durum | uint8 | durum makinesi tablosundaki kod (0–9) |
| 21 | hareket bilgisi | uint8 | 0 yok, 1 statik denge, 2 hareket ediyor, 3 dönüyor, 4 toparlanıyor |
| 22 | yön | uint8 | 0 yok, 1 ileri, 2 geri, 3 sol, 4 sağ |
| 23 | pil gerilimi | uint16 | mV |
| 25 | şarj oluyor | uint8 | 0/1 (CHG/STAT girişi) |
| 26 | bayraklar | uint8 | bit0 düştü, bit1 acil stop, bit2 düşük pil, bit3 IMU hatası, bit4 pil ölçümü yok, bit5 denge açık, bit6 eldiven bağlı, bit7 kontrol watchdog |

**Tip 2 – ayar kaydı** (yalnız `ayar 1` sonrası, denge ayarı için): başlık + `n` (uint8, bayt 8) + `n` örnek (en çok 10). Her örnek 40 bayt: t_ms (uint32), θ, θ̇, x, v, ψ, uL, uR, ωL, ωR (float32; rad, rad/s, m, m/s, V). 20 Hz'de 10'arlı paket → 200 Hz kayıt.

Bağlantı ve biçim robot tarafında (bizim ekip) sabitlendi; telefon ekibine (Bilgisayar) bu bölüm verilir. Değişiklik gerekirse `sürüm` alanı artırılır.

## Seri konsol (115200 baud)
Her geliştirme adımı buradan test edilir; komut listesi `yardim`. Ayrıntı ve sıra: 05_test_plani.md. `izle ...` çıktısı `ad:değer,ad:değer` biçimindedir (Arduino/PlatformIO Serial Plotter ile çizilebilir).

## MPU6050 ayarları
| Kayıt | Değer |
|---|---|
| PWR_MGMT_1 | 0x01 (saat kaynağı gyro X PLL) |
| SMPLRT_DIV | 4 → 200 Hz |
| CONFIG (DLPF_CFG) | 3 → 42–44 Hz, ~5 ms gecikme |
| GYRO_CONFIG | ±500 °/s |
| ACCEL_CONFIG | ±4 g |
| INT_PIN_CFG | 0x10 (aktif HIGH, 50 µs darbe, her okumada temizle) |
| INT_ENABLE | DATA_RDY |
I2C 400 kHz; 14 baytlık blok okuma (ACCEL_XOUT_H'den). Eksen yönleri `config.h`'deki `IMU_*_AXIS` / `IMU_*_SIGN` ile düzeltilir. Varsayım: sensörün X'i robotun önüne, Z'si yukarı bakıyor.

## PWM ve enkoder
- PWM: LEDC, 20 kHz, 10 bit. Gerilim komutu `MOT_x_SIGN` ile çevrilir; DIR seviyesi `MOT_DIR_FWD_LEVEL`.
- PCNT: her motor için bir birim, iki kanal (4x quadrature), glitch filtresi 1 µs, ±30000 sınırlarında 32 bit biriktirme, iç pull-up. İşaret `ENC_x_SIGN` ile: robot ileri giderken iki teker açısı da artmalı.
