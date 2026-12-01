# 02 – Donanım

Durum: 30.11.2026 itibarıyla parçalar alındı. Değerlerin çoğu satıcı/benzer ürün verisinden tahmin; "ÖLÇ" yazanlar ölçülüp bu dosya güncellenmeli.

## Seçilen parçalar
| Parça | Model | Not |
|---|---|---|
| Mikrodenetleyici | ESP32-WROOM-32D DevKit | 2 çekirdek, PCNT, MCPWM/LEDC, ESP-NOW + Wi-Fi |
| IMU | MPU6050 (I2C) | Ayar: 04_yazilim_mimarisi.md |
| Motor ×2 | JGB37-520 12 V 1000 RPM, Hall enkoderli (Robotistan, ürün kodu 24149) | Ayrıntı aşağıda |
| Motor sürücü | 5–35 V 15 A çift motor sürücü kartı (Robotistan, ürün kodu 11776) | Kanal başına DIR + PWM; anlık 30 A |
| Pil | 3S Li-ion, BMS'li | 12,6 V dolu, ~10,8 V yükte, ~9,6 V boş kabul |
| Teker | Ø65 mm, 6 mm altıgen kaplin (Robotistan) | |

Seçim gerekçesi ve elenen seçenekler: 06_karar_kaydi.md.

## Motor: JGB37-520 12 V 1000 RPM
Satıcı sayfasında tork/akım yok. Kullanılan veri (CHIHAI GM37-520 12 V tablosu, 1:10):
| Büyüklük | Değer | Durum |
|---|---|---|
| Redüktör oranı | 1:10 (1000 RPM) | ÖLÇ: enkoder sayımı ile |
| Boşta hız / akım @12 V | 960 rpm / ≤0,16 A | ÖLÇ |
| Kilitli tork / akım @12 V | 2 kg·cm (0,196 N·m) / ≤3,5 A | Karamsar veri: 1,6 kg·cm, 2,4 A |
| Sargı direnci R | ≈ 3,4 Ω (12 V / 3,5 A) | ÖLÇ: multimetre |
| Zemk sabiti Ke (çıkışta) | ≈ 0,114 V·s/rad | ÖLÇ: boşta hız + akım |
| Tork sabiti Kt (çıkışta, verim dahil) | ≈ 0,056 N·m/A | |
| Ölü bölge | ≈ 0,55 V | ÖLÇ |
| Rotor ataleti Jm | ≈ 2×10⁻⁶ kg·m² (tahmin) → tekerde Jr = Jm·N² ≈ 2×10⁻⁴ | ÖLÇ: zaman sabiti |
| Enkoder | 11 PPR motor milinde, A/B Hall → 11 × 4 × 10 = **440 sayım/teker turu** → 0,46 mm/sayım (Ø65) | ÖLÇ |
| Mekanik | Redüktör Ø37 mm, 6 mm D-mil, mil motor merkezinden **7 mm kaçık**, 31 mm çaplı daire üzerinde 6 × M3 | Boyu ÖLÇ |
| Kütle | ≈ 170–175 g | |
| Enkoder beslemesi | Ayrı 3,3 V veya 5 V. **ESP32 için 3,3 V kullan.** Enkoder VCC'ye 12 V verme. | |

Kablo renkleri motora göre değişebilir; tipik: kırmızı/beyaz motor uçları, mavi enkoder VCC, siyah enkoder GND, sarı A, yeşil B. **Takmadan önce multimetre ile doğrula.**

Akım: ±10° toparlanmada anlık ~3,1 A, hareket sırasında < 0,85 A, dururken < 0,3 A (simülasyon). Bu yüzden TB6612 (1,2 A sürekli) yerine 15 A kart seçildi.

## Pin haritası (ESP32-WROOM-32D)
| İşlev | GPIO | Not |
|---|---|---|
| MPU6050 SDA / SCL | 21 / 22 | 400 kHz |
| MPU6050 INT | 19 | veri-hazır kesmesi |
| Sol enkoder A / B | 32 / 33 | PCNT birim 0 |
| Sağ enkoder A / B | 25 / 26 | PCNT birim 1 |
| Sürücü DIR1 / PWM1 | 27 / 13 | sol motor |
| Sürücü DIR2 / PWM2 | 16 / 17 | sağ motor |
| Pil gerilimi | 34 | ADC1; 100 kΩ / 27 kΩ bölücü (12,6 V → 2,68 V) |
| IR alıcılar | 35, 39 | yalnız giriş pinleri |
| Acil stop butonu | 4 | butondan GND'ye, iç pull-up, basılı = LOW (yazılım kesmesi; ana güç kesme ayrıca fiziksel) |
| Şarj CHG/STAT girişi | 18 | şarj devresinin açık-drenaj çıkışı, aktif LOW, iç pull-up (DOGRULA: elektrik ekibi) |
| Durum LED'i | 23 | 220 Ω ile GND'ye; yanıp sönme deseni duruma göre |

Kullanma: 6–11 (flash), 0, 2, 5, 12, 15 (strap; özellikle 12), 1 ve 3 (USB seri). ADC2 pinleri Wi-Fi açıkken analog okuma yapamaz.

Sürücü kartının kontrol girişlerinin ESP32'nin 3,3 V lojiğiyle sürülebildiğini ilk testte doğrula; değilse seviye dönüştürücü kullan.

## Güç ve güvenlik (elektrik ekibiyle birlikte)
- 3S paket BMS'li olmalı. Motor hattında gecikmeli sigorta ya da PTC (iki motor aynı anda ~3 A çekebilir → ~6 A anlık).
- Erişilebilir acil stop / ana anahtar: motor gücünü fiziksel olarak keser.
- ESP32 için 3S → 5 V buck regülatör; enkoder ve MPU6050 3,3 V'tan (DevKit regülatörü).
- Şarj durum bilgisi (CHG/STAT) ESP32'nin bir girişine de bağlanırsa telefona "şarj oluyor" gönderilebilir.

## Mekanik özet (CAD ile güncellenecek)
- Ağırlık merkezi aksın üstünde; yeni motorlarla tahmini l ≈ 45 mm, gövde ≈ 0,92 kg.
- İz genişliği: iki motor sırt sırta + teker; motor boyu ölçülünce kesinleşecek (~200 mm varsayıldı).
- IMU aks hizasına yakın (±2–3 cm), orta düzlemde, rijit.
- İlaç kutusu üst katta duvarlı yuvada (≥ 20 mm duvar).
