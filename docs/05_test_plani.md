# 05 – Geliştirme sırası, ölçümler ve kabul testleri

Her adım bitmeden sonrakine geçme. Her adımın sonunda seri porttan ölçülebilir bir çıktı olsun.

## Geliştirme sırası
Firmware'in tamamı yazıldı ve derleniyor (01.12.2026), ama **hiçbir adım donanımda doğrulanmadı**. Aşağıdaki sıra, her parçayı seri konsoldan (115200 baud, `yardim`) ayrı ayrı doğrulamak içindir. `config.h`'de `DOGRULA` yazan değerler bu adımlarda düzeltilir. Bir adım geçmeden sonrakine geçme.

1. **Kurulum** – yükle (`Upload and Monitor`). Kabul: açılış mesajı, `[.. ms] KALIBRASYON -> BEKLEME`, Wi-Fi adı ve robot AP MAC'i görünüyor. `durum` çalışıyor.
2. **MPU6050** – SDA 21, SCL 22, INT 19, VCC 3V3, AD0 GND. Açılışta 2 s dokunma. `durum`: "IMU okunuyor", döngü "MPU6050 INT", adım max < 2000 µs. `izle imu`:
   - robotu öne eğ → `th` artmalı (değilse `IMU_FWD_SIGN` / `IMU_PITCH_SIGN`), eğim hızı `thd` aynı işarette
   - üstten bakınca sola döndür → `gz` pozitif (değilse `IMU_YAW_SIGN`)
   - dururken `th` gürültüsü < 0,2° rms; 30 s'de sürüklenme yok
3. **Enkoderler** – `izle enc`. Tekeri elle tam 1 tur → `encL`/`encR` ≈ ±440 (gerçek değeri `ENC_CPR`'ye yaz). Robotu elle ileri it → `aL` ve `aR` ikisi de artmalı (değilse `ENC_x_SIGN`).
4. **Motorlar (tekerler havada, pil bağlı)** – `durum`'da pil geçerli olmalı (değilse bölücü / `VBAT_CAL`). `motor l 2` → sol teker ileri dönmeli (değilse `MOT_L_SIGN`), `motor r 2` aynı. Sonra `olubolge` (→ `V_DEADBAND`), `adim 3` ve `adim 6` (→ boşta hız, zaman sabiti; test gerilimi en çok 6 V). Ölçümler aşağıda.
5. **Güvenlik** – (a) acil stop butonu (GPIO4–GND) basılınca `ACIL_STOP`, bırakınca 1 s sonra `BEKLEME`; (b) `acil` / `birak`; (c) denge açıkken robotu 45°'den fazla yatır → `DUSTU`, motorlar aynı anda durmalı; (d) pil < 9,9 V'ta `durum`da "DUSUK". Watchdog yazılımda; ölçmek gerekmez.
6. **Denge** – robotu elde tut, acil stop erişilebilir olsun. `kazanc 0 0 0.5 0.5` → `denge ac` → robotu dik tut: 0,5 s sonra motorlar devreye girer; öne eğince tekerler öne gitmeli. Sonra `kazanc 0 0 1 1`, sonra `kazanc 0 1 1 1`, en son `kazanc 1 1 1 1`. Dengede 10 s bekle → `dikkal` (dik açı NVS'ye). Telefonda/dizüstünde `http://192.168.4.1` ve `ayar 1` ile 200 Hz kayıt alınabilir.
7. **Sapma ve manevralar** – `ileri`, `geri` (0,5 m), `sol`, `sag` (90°), `git 1`, `git -1`, `dur`. Ölçüt: kabul testleri tablosu.
8. **Haberleşme** – eldiven robotun AP MAC'ine ve kanal 6'ya gönderir; konsolda "Eldiven baglandi". Komutun 2 s içinde tepki verdiğini ölç. Telefonda `ws://192.168.4.1/ws` bağlantısının 2 s'den fazla kopmadığını ve Wi-Fi açıkken adım süresinin < 2000 µs kaldığını (`durum`) doğrula.
9. **Yanaşma** – istasyon IR vericisi ve CHG/STAT bağlantısı netleşince. `izle ir`: istasyona bakınca `irL`/`irR` > 0,2. Sonra `sarj`: arama → hizalama → 0,08 m/s yaklaşma → temas → `SARJ` (motorlar kapalı). IR algoritması geçicidir; parametreler `config.h` "Yanasma".

## Motor parametre ölçümleri (adım 4)
| Ne | Nasıl | Sonuç nereye |
|---|---|---|
| Sargı direnci R | Motor uçlarında multimetre, mili 4–5 konuma çevirip en düşük değer | `robot_params.m` motor bloğu |
| Boşta hız ve akım | 6 V ve 12 V'ta enkoderden hız, ampermetreden akım | Ke = (V − I·R)/ω |
| Mekanik zaman sabiti | Boşta gerilim basamağı; hızın %63'üne varma süresi | Jm |
| Ölü bölge | PWM'i yavaşça artır; tekerin döndüğü gerilim (havada ve yerde) | V_db |
| Redüktör boşluğu | Motor sabitken tekeri iki yöne çevir, açıyı ölç | > 2° ise not et |
| Gövde kütlesi, AM yüksekliği | Tart; bıçak sırtı üzerinde dengeleyerek AM'yi bul | mb, l |
| Gövde ataleti | Gövdeyi aksından baş aşağı as, küçük salınım periyodu T: I_aks = mb·g·l·T²/4π², Ib = I_aks − mb·l² | Ib |
Ölçümler bitince MATLAB'da `design_controller(robot_params())` → yeni K, FF, sapma kazançları → `config.h`.

## Kabul testleri (şartname, MATLAB `run_all_tests` ile de koşulur)
| Test | Geçme ölçütü |
|---|---|
| 30 s statik denge | düşmeden 30 s |
| 1 m ileri + 3 s dur / 1 m geri + 3 s dur | son konum 0,8–1,2 m; durunca kaymıyor |
| ±10° toparlanma | ikisi de 10 s içinde (simülasyon ~0,7 s) |
| Eldiven 5 komut | ileri/geri ~0,5 m, dönüş ~90°, tepki ≤ 2 s, denge korunuyor |
| Pasif kararlılık | motorlar enerjisizken ±10°'den bırakınca düşüyor |
| Yanaşma | 30 cm / 90° yaklaşma bölgesinden otonom yerleşme; stabil olunca motorlar duruyor |
| Telefon | eğim + şarj durumu ≥ 1 Hz, kopma ≤ 2 s |
| Tek parametre seti | dolu (12,6 V) ve boş (~9,6 V) pilde, kutulu ve kutusuz aynı firmware ile geçiyor |

## Hata ayıklama ipuçları
- Robot bir yöne kaçıp düşüyor: θ işareti veya motor yönü ters; ya da "dik" açı kalibrasyonu yanlış.
- Hızlı titreme: K4 (eğim hızı) çok büyük veya gyro gürültüsü / gecikme fazla; IMU montajı gevşek.
- Yavaş ileri-geri salınım: konum/hız kazançları ya da enkoder işareti.
- Sürekli bir yöne kayıyor: IMU sıfır hatası (1° ≈ 3,5 cm), kalibre et.
- Dönüşte durmuyor: sapma PID işareti veya gyro z ekseni.
Telemetriyle eğim, u, x'i 100–200 Hz'de kaydetmek için gerekirse Serial'i yalnız düşük öncelikli görevden, tampon üzerinden kullan.
