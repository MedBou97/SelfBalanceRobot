#include "comm_wifi.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_http_server.h>
#include <lwip/sockets.h>
#include "config.h"
#include "shared.h"
#include "comm_espnow.h"

namespace {

constexpr float RAD2DEG = 57.2957795f;

// ---------------- Mesaj bicimi (docs/04_yazilim_mimarisi.md) ----------------
#pragma pack(push, 1)
struct MsgHeader {
  uint8_t  type;      // 1 durum, 2 ayar kaydi
  uint8_t  ver;       // 1
  uint16_t seq;
  uint32_t tMs;
};
struct MsgStatus {
  MsgHeader h;
  int16_t  th;        // 0,01 derece
  int16_t  thd;       // 0,1 derece/s
  int16_t  accFwd;    // mg
  int16_t  accUp;     // mg
  int16_t  v;         // mm/s
  int16_t  psi;       // 0,1 derece
  uint8_t  state;     // RobotState
  uint8_t  motion;    // Motion
  uint8_t  dir;       // Direction
  uint16_t vbatMv;
  uint8_t  charging;
  uint8_t  flags;
};
struct MsgTuneSample {
  uint32_t tMs;
  float th, thd, x, v, psi, uL, uR, wL, wR;
};
struct MsgTune {
  MsgHeader h;
  uint8_t n;
  MsgTuneSample s[TUNE_BATCH];
};
#pragma pack(pop)
static_assert(sizeof(MsgStatus) == 27, "MsgStatus 27 bayt olmali (dokumanla ayni)");
static_assert(sizeof(MsgTuneSample) == 40, "ayar ornegi 40 bayt");

enum : uint8_t {
  F_DUSTU = 1 << 0, F_ACIL = 1 << 1, F_DUSUK_PIL = 1 << 2, F_IMU_HATA = 1 << 3,
  F_PIL_YOK = 1 << 4, F_DENGE_ACIK = 1 << 5, F_ELDIVEN = 1 << 6, F_WATCHDOG = 1 << 7,
};

// ---------------- WebSocket istemcileri ----------------
httpd_handle_t s_server = nullptr;
portMUX_TYPE s_cliMux = portMUX_INITIALIZER_UNLOCKED;
int s_clients[WS_MAX_CLIENTS];

void clientsInit() { for (int i = 0; i < WS_MAX_CLIENTS; i++) s_clients[i] = -1; }

bool addClient(int fd) {
  bool ok = false;
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] == fd) ok = true;
  for (int i = 0; i < WS_MAX_CLIENTS && !ok; i++)
    if (s_clients[i] < 0) { s_clients[i] = fd; ok = true; }
  portEXIT_CRITICAL(&s_cliMux);
  return ok;
}

void removeClient(int fd) {
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] == fd) s_clients[i] = -1;
  portEXIT_CRITICAL(&s_cliMux);
}

int copyClients(int* out) {
  int n = 0;
  portENTER_CRITICAL(&s_cliMux);
  for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_clients[i] >= 0) out[n++] = s_clients[i];
  portEXIT_CRITICAL(&s_cliMux);
  return n;
}

void onClose(httpd_handle_t, int fd) {
  removeClient(fd);
  close(fd);
}

// Telefon -> robot: yalniz acil stop ve ayar modu (hareket komutu yalniz eldivenden).
void handleText(char* s) {
  for (char* p = s; *p; p++) *p = tolower(*p);
  Command c;
  c.src = CmdSrc::WIFI;
  if (!strcmp(s, "acil") || !strcmp(s, "estop")) c.type = CmdType::ACIL;
  else if (!strcmp(s, "birak")) c.type = CmdType::BIRAK;
  else if (!strcmp(s, "ayar 1")) { c.type = CmdType::AYAR; c.a = 1; }
  else if (!strcmp(s, "ayar 0")) { c.type = CmdType::AYAR; c.a = 0; }
  else return;
  commandSend(c);
}

esp_err_t wsHandler(httpd_req_t* req) {
  if (req->method == HTTP_GET) {      // el sikisma
    int fd = httpd_req_to_sockfd(req);
    if (!addClient(fd)) {
      supNote("WebSocket: en fazla %d istemci, yeni baglanti kapatildi", WS_MAX_CLIENTS);
      httpd_sess_trigger_close(req->handle, fd);
    } else {
      supNote("WebSocket istemcisi baglandi (fd %d)", fd);
    }
    return ESP_OK;
  }
  httpd_ws_frame_t f = {};
  if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK) return ESP_FAIL;   // once uzunluk
  if (f.len == 0 || f.len > 63) return ESP_OK;
  uint8_t buf[64];
  f.payload = buf;
  if (httpd_ws_recv_frame(req, &f, f.len) != ESP_OK) return ESP_FAIL;
  if (f.type == HTTPD_WS_TYPE_TEXT) {
    buf[f.len] = 0;
    handleText((char*)buf);
  }
  return ESP_OK;
}

const char INDEX_HTML[] = R"HTML(<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>Denge Robotu</title>
<style>body{font-family:sans-serif;margin:16px;background:#111;color:#eee}td{padding:2px 10px}
button{font-size:17px;margin:4px;padding:8px 14px}canvas{width:100%;height:160px;background:#222}</style>
</head><body><h3>Denge Robotu</h3><div id=c>baglaniyor...</div><table id=t></table>
<canvas id=g width=600 height=160></canvas>
<p><button onclick="s('acil')" style="background:#c33;color:#fff">ACIL STOP</button>
<button onclick="s('birak')">Birak</button><button onclick="s('ayar 1')">Ayar kaydi ac</button>
<button onclick="s('ayar 0')">Ayar kaydi kapat</button></p>
<script>
const D=['KALIBRASYON','BEKLEME','DENGE_TUT','HAREKET','DONUS','YANASMA','SARJ','DUSTU','ACIL_STOP','TEST'],
H=['yok','statik denge','hareket','donus','toparlanma'],Y=['yok','ileri','geri','sol','sag'];
let w,th=[],last=0;
function s(m){if(w&&w.readyState==1)w.send(m)}
function con(){w=new WebSocket('ws://'+location.host+'/ws');w.binaryType='arraybuffer';
w.onopen=()=>c.textContent='bagli';w.onclose=()=>{c.textContent='koptu, yeniden baglaniyor';setTimeout(con,1000)};
w.onmessage=e=>{const d=new DataView(e.data);last=Date.now();if(d.getUint8(0)!=1)return;
const r={'egim':(d.getInt16(8,true)/100).toFixed(2)+' deg','egim hizi':(d.getInt16(10,true)/10).toFixed(1)+' deg/s',
'ivme ileri':d.getInt16(12,true)+' mg','ivme yukari':d.getInt16(14,true)+' mg','hiz':d.getInt16(16,true)+' mm/s',
'sapma':(d.getInt16(18,true)/10).toFixed(1)+' deg','durum':D[d.getUint8(20)],'hareket':H[d.getUint8(21)],
'yon':Y[d.getUint8(22)],'pil':(d.getUint16(23,true)/1000).toFixed(2)+' V','sarj':d.getUint8(25)?'evet':'hayir',
'bayraklar':'0x'+d.getUint8(26).toString(16)};
t.innerHTML=Object.entries(r).map(([k,v])=>'<tr><td>'+k+'</td><td>'+v+'</td></tr>').join('');
th.push(d.getInt16(8,true)/100);if(th.length>200)th.shift();draw()}}
function draw(){const x=g.getContext('2d');x.clearRect(0,0,600,160);x.strokeStyle='#555';x.beginPath();
x.moveTo(0,80);x.lineTo(600,80);x.stroke();x.strokeStyle='#4af';x.beginPath();
th.forEach((v,i)=>{const y=80-v*4;i?x.lineTo(i*3,y):x.moveTo(0,y)});x.stroke()}
setInterval(()=>{if(w&&w.readyState==1&&Date.now()-last>2000)c.textContent='2 s veri yok'},500);
con();
</script></body></html>)HTML";

esp_err_t rootHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

bool startServer() {
  clientsInit();
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = WS_PORT;
  cfg.core_id = 0;
  cfg.task_priority = 2;            // supervisor'dan (3) dusuk
  cfg.max_open_sockets = 4;
  cfg.lru_purge_enable = true;
  cfg.close_fn = onClose;
  if (httpd_start(&s_server, &cfg) != ESP_OK) { s_server = nullptr; return false; }

  httpd_uri_t root = {};
  root.uri = "/";
  root.method = HTTP_GET;
  root.handler = rootHandler;
  httpd_register_uri_handler(s_server, &root);

  httpd_uri_t ws = {};
  ws.uri = "/ws";
  ws.method = HTTP_GET;
  ws.handler = wsHandler;
  ws.is_websocket = true;
  httpd_register_uri_handler(s_server, &ws);
  return true;
}

void commTask(void*) {
  WiFi.mode(WIFI_AP);
  bool apOk = WiFi.softAP(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL, 0, 4);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  bool nowOk = espnowInit();
  bool srvOk = startServer();
  supNote("Wi-Fi %s: '%s' kanal %d, http://%s", apOk ? "acik" : "HATA", WIFI_SSID, WIFI_CHANNEL,
          WiFi.softAPIP().toString().c_str());
  supNote("Robot AP MAC (eldiven buraya gondermeli): %s", WiFi.softAPmacAddress().c_str());
  if (!nowOk) supNote("ESP-NOW baslatilamadi");
  if (!srvOk) supNote("HTTP/WebSocket sunucusu baslatilamadi");

  // eldiven baglanti izleme
  bool linked = false;
  for (;;) {
    SupStatus st;
    supStatusRead(st);
    bool now = st.gloveCount > 0 && (millis() - st.gloveLastMs) < GLOVE_LINK_TIMEOUT_MS;
    if (now != linked) {
      linked = now;
      supNote("Eldiven %s", linked ? "baglandi" : "sustu (robot dengede kalir)");
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

inline int16_t sat16(float x) {
  if (x > 32767.0f) return 32767;
  if (x < -32768.0f) return -32768;
  return (int16_t)lroundf(x);
}

bool sendBin(int fd, const void* data, size_t len) {
  if (httpd_ws_get_fd_info(s_server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) { removeClient(fd); return false; }
  httpd_ws_frame_t f = {};
  f.type = HTTPD_WS_TYPE_BINARY;
  f.payload = (uint8_t*)data;
  f.len = len;
  f.final = true;
  if (httpd_ws_send_data(s_server, fd, &f) != ESP_OK) {
    removeClient(fd);
    httpd_sess_trigger_close(s_server, fd);
    return false;
  }
  return true;
}

void telemetryTask(void*) {
  uint16_t seq = 0;
  uint32_t tuneHead = tuneHeadNow();
  static MsgTune tune;       // ~410 bayt, yigitta degil
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000 / TELEM_HZ));
    int fds[WS_MAX_CLIENTS];
    int nc = s_server ? copyClients(fds) : 0;
    SupStatus st;
    supStatusRead(st);
    if (nc == 0 || !st.tuneMode) tuneHead = tuneHeadNow();   // eski kayitlari atla
    if (nc == 0) continue;

    Snapshot n;
    snapshotRead(n);
    MsgStatus m = {};
    m.h = {1, 1, seq++, n.tMs};
    m.th = sat16(n.th * RAD2DEG * 100);
    m.thd = sat16(n.thd * RAD2DEG * 10);
    m.accFwd = sat16(n.accFwd * 1000);
    m.accUp = sat16(n.accUp * 1000);
    m.v = sat16(n.v * 1000);
    m.psi = sat16(n.psi * RAD2DEG * 10);
    m.state = (uint8_t)st.state;
    m.motion = (uint8_t)st.motion;
    m.dir = (uint8_t)st.dir;
    m.vbatMv = (uint16_t)constrain(st.vbat * 1000.0f, 0.0f, 65535.0f);
    m.charging = st.charging;
    uint8_t fl = 0;
    if (st.state == RobotState::DUSTU) fl |= F_DUSTU;
    if (st.state == RobotState::ACIL_STOP || n.estopActive) fl |= F_ACIL;
    if (st.lowBatt) fl |= F_DUSUK_PIL;
    if (n.imuFault) fl |= F_IMU_HATA;
    if (!st.vbatValid) fl |= F_PIL_YOK;
    if (st.armed) fl |= F_DENGE_ACIK;
    if (st.gloveCount > 0 && millis() - st.gloveLastMs < GLOVE_LINK_TIMEOUT_MS) fl |= F_ELDIVEN;
    if (st.ctrlWatchdog) fl |= F_WATCHDOG;
    m.flags = fl;
    for (int i = 0; i < nc; i++) sendBin(fds[i], &m, sizeof(m));

    if (st.tuneMode) {
      TuneSample buf[TUNE_BATCH];
      for (int batch = 0; batch < 3; batch++) {
        int k = tuneRead(tuneHead, buf, TUNE_BATCH);
        if (k == 0) break;
        tune.h = {2, 1, seq++, n.tMs};
        tune.n = (uint8_t)k;
        for (int j = 0; j < k; j++) {
          const TuneSample& s = buf[j];
          tune.s[j] = {s.tMs, s.th, s.thd, s.x, s.v, s.psi, s.uL, s.uR, s.wL, s.wR};
        }
        size_t len = sizeof(MsgHeader) + 1 + k * sizeof(MsgTuneSample);
        for (int i = 0; i < nc; i++) sendBin(fds[i], &tune, len);
      }
    }
  }
}

}  // namespace

void commStart() {
  xTaskCreatePinnedToCore(commTask, "comm", 4096, nullptr, 2, nullptr, 0);
}

void telemetryStart() {
  xTaskCreatePinnedToCore(telemetryTask, "telemetry", 4096, nullptr, 1, nullptr, 0);
}
