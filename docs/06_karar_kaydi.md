# 06 – Karar kaydı (neden böyle?)

| Tarih | Karar | Neden | Elenen seçenekler |
|---|---|---|---|
| 24.11.2026 | Kontrol: ayrık LQR + ileri besleme, sapma için ayrı PID | Dört durumu modelden hesaplanan kazançlarla birlikte geri besler; kararlılık garantili; ileri besleme 1 m'de aşmayı ~12 cm'den ~3 cm'ye indirdi | Kademeli PID (deneme-yanılma ayarı) |
| 24.11.2026 | Enkoderli motor şart | Enkodersiz robot simülasyonda statikte ±7–23 cm salındı, 1 m harekette düştü; mesafe (0,8–1,2 m), 0,5 m komutları ve yanaşma ölçüm ister | Enkodersiz + voltajdan hız tahmini |
| 24.11.2026 | Kontrol frekansı 200 Hz, gecikme < 10 ms | Kararsız kutup ~9 rad/s; 20 ms gecikmede salınım başlıyor | 100 Hz (çalışır ama pay az) |
| 25.11.2026 | Ağırlık merkezi aksın üstünde, IMU aks hizasında | Pasif kararlılık ön testi; IMU uzaktaysa sahte ivme | — |
| 29.11.2026 | Pil 3S Li-ion (ekipte mevcut) | — | 2S |
| 29.11.2026 | Motor: JGB37-520 12 V 1000 RPM enkoderli (Robotistan, stokta) | 3S ile tüm testleri geçiyor (±10°'den 0,7 s, ≥40° toparlanma, 1 m'de gerilimin %34'ü) | Motorobit 12 V 80 RPM (hız yetmiyor, 1 m'de düştü); 25GA-370 12 V 200 RPM (teknik olarak en iyi, hiçbir mağazada stokta yok); 6 V 130 RPM (arkasında enkoder yeri yok) |
| 29.11.2026 | Sürücü: 5–35 V 15 A çift kanal | Motor anlık ~3 A çekiyor; TB6612 1,2 A sürekli | TB6612 + yazılım akım sınırı (ucuz ama payı az); L298N (2 V düşüm) |
| 29.11.2026 | Teker Ø65 mm | Hızlı motorla küçük teker daha çok kuvvet ve çözünürlük veriyor | 80, 100 mm |
| 30.11.2026 | ROS2 / micro-ROS yok | Denge ESP32 içinde; micro-ROS ayrı bilgisayar + agent ister, gecikme ve bellek yükü getirir; eldiven ve telefon için ESP-NOW/BLE yeterli | micro-ROS; ROS2 sadece telemetri görselleştirme için ileride dizüstünde opsiyonel |
| 30.11.2026 | FreeRTOS: çekirdek 1 denge, çekirdek 0 iletişim + durum makinesi | Wi-Fi/BLE yığını çekirdek 0'da; denge döngüsü kesintisiz kalır | Tek döngü (loop) |
| 30.11.2026 | Araç zinciri: PlatformIO + Arduino çatısı | Kolay; ESP-IDF sürücülerine erişim var | Saf ESP-IDF |
| 30.11.2026 | Telefon bağlantısı: Wi-Fi SoftAP + WebSocket (BLE yerine) | ESP-NOW zaten Wi-Fi radyosunu kullanıyor; BLE eklenince radyo Wi-Fi/BT arasında zaman paylaşımına girer, eldiven paketlerine gecikme ve ~50–100 KB RAM yükü getirir. SoftAP'ta kanalı robot belirler, eldiven sabit kanala ayarlanır. Denge ayarı için 200 Hz kayıt taşıyabilir. Şartname kablosuz yöntemi serbest bırakıyor. Telefon ekibi (Bilgisayar) da Wi-Fi bekliyor; bağlantı ve mesaj biçimini robot tarafı belirler, ev modemi kullanılmaz. | BLE (NimBLE) notify; Wi-Fi STA ile ev modemine bağlanma (kanal modeme göre değişir, eldiven takip etmek zorunda kalır) |

| 01.12.2026 | Tüm adımların firmware'i donanım doğrulaması olmadan yazıldı | Kart bağlantı sorunu çözülürken zaman kazanmak (kullanıcı isteği). Her adım seri konsoldan ayrı test edilebilir; motorlar açılışta kapalı, denge `denge ac` komutuyla açılır | Adım adım yazıp her birini donanımda doğrulamak (05_test_plani.md sırası hâlâ geçerli) |
| 01.12.2026 | WebSocket için ESP-IDF `esp_http_server` (dış kütüphane yok) | Arduino çekirdeği 4.0 / ESP-IDF 6.1 ile uyum riski yok; HTTP görevi çekirdek 0'a ve düşük önceliğe sabitlenebiliyor | ESPAsyncWebServer + AsyncTCP |
| 01.12.2026 | Manevra sırasında gelen komut: son gelen bir tanesi saklanır, manevra bitince çalışır; DUR hemen | Eldivende arka arkaya basmalar kaybolmaz ama birikmez. Ekip farklı karar verirse `state_machine.cpp` `handleCommand` | Tümünü reddetmek; sınırsız kuyruk |
| 01.12.2026 | Manevralar referans yörünge parçası olarak controlTask'ta 200 Hz değerlendirilir | MATLAB `make_scenario` + `controller_step` ile aynı davranış (yamuk profil, kübik dönüş, Kanayama) | Supervisor'ın 50 Hz'de v_cmd üretmesi |
| 01.12.2026 | Ek pinler: acil stop 4, CHG/STAT 18, durum LED'i 23 | 02_donanim.md'deki boş pinler | — |
| 01.12.2026 | IR yanaşma: iki alıcının "görme oranı" farkıyla dönüş, ikisi de görünce 0,08 m/s yaklaşma, CHG/STAT veya temas (itiyor-ilerlemiyor) → motorlar kapalı | İstasyon donanımı belli değil; en basit çalışabilir algoritma. **Geçici** | — |
| 01.12.2026 | `huge_app.csv` bölümleme | Varsayılan 1,25 MB uygulama alanının %81'i doluydu; OTA kullanılmıyor | Varsayılan bölümleme |

## Açık sorular (ekiple / diğer bölümlerle)
- Eldiven paket biçimi ve eşleşme (Elektronik + Biyomedikal)
- Eldivenin ESP-NOW'u robotun SoftAP MAC'ine ve sabit kanala göndermesi (Elektronik + Biyomedikal)
- CHG/STAT sinyalinin ESP32'ye bağlanması, istasyon kontak yüksekliği, IR verici tipi/frekansı (Elektrik)
- Manevra sırasında gelen yeni komut: geçici olarak "son gelen bir tanesi saklanır" seçildi; ekip onaylamalı
- IR verici/alıcı tipi ve yerleşimi (yanaşma algoritması buna göre ayarlanacak)
- Robot istasyondan otomatik ayrılsın mı (şartnamede serbest)?
