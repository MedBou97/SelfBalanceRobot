// comm_wifi.h - Wi-Fi SoftAP + WebSocket (ESP-IDF esp_http_server) ve telemetryTask.
// Mesaj bicimi: docs/04_yazilim_mimarisi.md "Robot -> telefon".
#pragma once

// commTask: Wi-Fi, ESP-NOW ve HTTP/WebSocket sunucusunu cekirdek 0'da baslatir.
void commStart();
// telemetryTask: 20 Hz durum (tip 1), ayar modunda 200 Hz kayit (tip 2).
void telemetryStart();
