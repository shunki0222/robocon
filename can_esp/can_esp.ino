/*
 * スマホコントローラ -> CAN (TWAI) -> STM
 *
 * スマホを ESP32 の Wi-Fi に接続し、ブラウザで http://192.168.4.1 を開く。
 * 画面のスティックとボタンは WebSocket (port 81) で届き、50Hz で CAN 送信する。
 *
 * 追加ライブラリは不要。ESP32 の Arduino コアだけで動く。
 *
 * CAN データ 8byte（旧 PS4 版と同じ並び） ID 0x100 / 500kbps / 標準ID
 *   [0] LX  0=左  128=中心  255=右
 *   [1] LY  0=上  128=中心  255=下
 *   [2] RX  左スティックと同じ向き
 *   [3] RY
 *   [4] bit0:× bit1:○ bit2:□ bit3:△ bit4:L1 bit5:R1 bit6:L2 bit7:R2
 *   [5] bit0:Up bit1:Down bit2:Left bit3:Right bit4:Options bit5:Share
 *   [6] L2 アナログ 0-255（ボタンを押している間は 255）
 *   [7] R2 アナログ 0-255
 *
 * WebSocket の受信形式
 *   binary: 上の 8byte そのまま
 *   text:   "lx,ly,rx,ry,buttons,dpad,l2,r2"
 *
 * スマホが切れるか、入力が INPUT_TIMEOUT_MS 途切れたら
 * スティック中心・ボタンオフのフレームを送り続ける。
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <cstring>
#include "driver/twai.h"
#include "mbedtls/base64.h"
#include "mbedtls/sha1.h"

static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_5;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_4;
static constexpr uint32_t CAN_ID = 0x100;
static constexpr uint32_t SEND_INTERVAL_MS = 20;  // 50Hz送信
static constexpr uint32_t INPUT_TIMEOUT_MS = 300;

static const char* AP_SSID = "RoboController";
static const char* AP_PASS = "robocon2026";

struct ControlState {
  uint8_t lx;
  uint8_t ly;
  uint8_t rx;
  uint8_t ry;
  uint8_t buttons;
  uint8_t dpad;
  uint8_t l2;
  uint8_t r2;
};

ControlState ctrl = {128, 128, 128, 128, 0, 0, 0, 0};
uint32_t last_send_ms = 0;
uint32_t last_input_ms = 0;
uint8_t ws_clients = 0;

WebServer server(80);
WiFiServer wsServer(81);
WiFiClient wsClient;

enum WsPhase : uint8_t { WS_IDLE, WS_HANDSHAKE, WS_OPEN };
WsPhase wsPhase = WS_IDLE;
char hsBuf[768];
size_t hsLen = 0;
uint32_t hsStartMs = 0;
uint32_t lastWsRxMs = 0;

enum RxState : uint8_t { RX_B0, RX_B1, RX_LEN, RX_MASK, RX_DATA };
RxState rxState = RX_B0;
uint8_t rxOpcode = 0;
bool rxMasked = false;
uint32_t rxLen = 0;
uint8_t rxLenLeft = 0;
uint8_t rxMask[4] = {};
uint8_t rxMaskGot = 0;
uint8_t rxData[128];
size_t rxGot = 0;

static const char INDEX_HTML[] PROGMEM = R"PAGE(<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<title>Controller</title>
<style>
  html, body {
    margin: 0;
    height: 100%;
    background: #101114;
    color: #f2f2f2;
    font-family: -apple-system, "Segoe UI", sans-serif;
    touch-action: none;
    user-select: none;
    -webkit-user-select: none;
    -webkit-touch-callout: none;
    overflow: hidden;
    overscroll-behavior: none;
  }
  header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    padding: 8px 12px;
    background: #181a1f;
    font-size: 14px;
  }
  #st { color: #ff5a5a; font-weight: 700; }
  #vals { color: #bbb; font-variant-numeric: tabular-nums; }
  main {
    height: calc(100% - 38px);
    display: flex;
    align-items: center;
    justify-content: space-evenly;
    box-sizing: border-box;
    padding: 8px;
    gap: 8px;
  }
  .joy {
    position: relative;
    width: min(70vh, 34vw);
    height: min(70vh, 34vw);
    max-width: 240px;
    max-height: 240px;
    border-radius: 50%;
    background: radial-gradient(circle at 50% 50%, #24262c 0 58%, transparent 59%), #1a1c22;
    border: 2px solid #3a3d46;
    box-sizing: border-box;
    flex: 0 0 auto;
  }
  .knob {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 34%;
    height: 34%;
    margin-left: -17%;
    margin-top: -17%;
    border-radius: 50%;
    background: #2f89ff;
    box-shadow: 0 2px 8px rgba(0, 0, 0, 0.45);
    pointer-events: none;
  }
  .mid { display: flex; flex-direction: column; align-items: center; gap: 8px; }
  .pads { display: flex; align-items: center; gap: 12px; }
  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 46px);
    grid-template-areas: ". u ." "l . r" ". d .";
    gap: 4px;
    padding: 4px;
    background: #16181d;
    border-radius: 12px;
    touch-action: none;
  }
  .dpad span {
    display: flex;
    align-items: center;
    justify-content: center;
    background: #2a2d34;
    border: 1px solid #4a4e58;
    border-radius: 10px;
    min-height: 46px;
    pointer-events: none;
  }
  .dpad span.on { background: #0a84ff; border-color: #0a84ff; }
  .dpad .u { grid-area: u; }
  .dpad .d { grid-area: d; }
  .dpad .l { grid-area: l; }
  .dpad .r { grid-area: r; }
  .face { display: grid; grid-template-columns: 52px 52px; gap: 6px; }
  .row { display: flex; flex-wrap: wrap; gap: 6px; justify-content: center; max-width: 320px; }
  button {
    -webkit-appearance: none;
    appearance: none;
    -webkit-tap-highlight-color: transparent;
    font: inherit;
    font-size: 15px;
    color: #fff;
    background: #2a2d34;
    border: 1px solid #4a4e58;
    border-radius: 10px;
    min-width: 46px;
    min-height: 46px;
    padding: 6px 8px;
  }
  button.on { background: #0a84ff; border-color: #0a84ff; }
  @media (orientation: portrait) {
    main { flex-wrap: wrap; align-content: center; }
    .mid { order: -1; width: 100%; }
    .joy { width: 42vw; height: 42vw; }
  }
</style>
</head>
<body>
<header>
  <span id="st">切断</span>
  <span id="vals">128 128 128 128</span>
</header>
<main>
  <div id="joyL" class="joy"><div class="knob"></div></div>
  <div class="mid">
    <div class="pads">
      <div id="dpad" class="dpad">
        <span class="u">↑</span>
        <span class="l">←</span>
        <span class="r">→</span>
        <span class="d">↓</span>
      </div>
      <div class="face">
        <button type="button" data-target="btn" data-mask="4">□</button>
        <button type="button" data-target="btn" data-mask="8">△</button>
        <button type="button" data-target="btn" data-mask="1">×</button>
        <button type="button" data-target="btn" data-mask="2">○</button>
      </div>
    </div>
    <div class="row">
      <button type="button" data-target="btn" data-mask="16">L1</button>
      <button type="button" data-target="btn" data-mask="64" data-analog="l2">L2</button>
      <button type="button" data-target="dpad" data-mask="32">SHARE</button>
      <button type="button" data-target="dpad" data-mask="16">OPT</button>
      <button type="button" data-target="btn" data-mask="128" data-analog="r2">R2</button>
      <button type="button" data-target="btn" data-mask="32">R1</button>
    </div>
  </div>
  <div id="joyR" class="joy"><div class="knob"></div></div>
</main>
<script>
const s = { lx:128, ly:128, rx:128, ry:128, btn:0, dpad:0, l2:0, r2:0 };
let ws = null;
let reconnectTimer = null;

function axis(n) {
  if (n > 1) n = 1;
  if (n < -1) n = -1;
  const v = n >= 0 ? 128 + n * 127 : 128 + n * 128;
  return Math.max(0, Math.min(255, Math.round(v)));
}

function bindJoy(id, xkey, ykey) {
  const el = document.getElementById(id);
  const knob = el.querySelector(".knob");
  let pid = null;
  let arming = false;
  function apply(nx, ny) {
    s[xkey] = axis(nx);
    s[ykey] = axis(ny);
  }
  function pos(e) {
    const rect = el.getBoundingClientRect();
    let dx = e.clientX - (rect.left + rect.width / 2);
    let dy = e.clientY - (rect.top + rect.height / 2);
    const max = Math.max(1, rect.width / 2 - knob.offsetWidth / 2);
    const dist = Math.hypot(dx, dy);
    if (dist > max) {
      dx *= max / dist;
      dy *= max / dist;
    }
    knob.style.transform = "translate(" + dx + "px," + dy + "px)";
    apply(dx / max, dy / max);
  }
  function end(e) {
    if (arming || pid !== e.pointerId) return;
    pid = null;
    knob.style.transform = "translate(0px,0px)";
    apply(0, 0);
  }
  el.addEventListener("pointerdown", function (e) {
    if (pid !== null) return;
    pid = e.pointerId;
    arming = true;
    el.setPointerCapture(e.pointerId);
    arming = false;
    pos(e);
  });
  el.addEventListener("pointermove", function (e) {
    if (pid !== e.pointerId) return;
    pos(e);
  });
  el.addEventListener("pointerup", end);
  el.addEventListener("pointercancel", end);
  el.addEventListener("lostpointercapture", end);
}

function press(el, down) {
  const mask = Number(el.dataset.mask);
  const key = el.dataset.target;
  s[key] = (down ? (s[key] | mask) : (s[key] & ~mask)) & 255;
  if (el.dataset.analog) s[el.dataset.analog] = down ? 255 : 0;
  el.classList.toggle("on", down);
}

function bindDpad() {
  const el = document.getElementById("dpad");
  const dirs = {
    1: el.querySelector(".u"),
    2: el.querySelector(".d"),
    4: el.querySelector(".l"),
    8: el.querySelector(".r")
  };
  let pid = null;
  let arming = false;
  function paint(mask) {
    s.dpad = (s.dpad & ~15) | mask;
    Object.keys(dirs).forEach(function (bit) {
      dirs[bit].classList.toggle("on", (mask & Number(bit)) !== 0);
    });
  }
  function pos(e) {
    const rect = el.getBoundingClientRect();
    const x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    const y = ((e.clientY - rect.top) / rect.height) * 2 - 1;
    let mask = 0;
    if (y < -0.3) mask |= 1;
    if (y > 0.3) mask |= 2;
    if (x < -0.3) mask |= 4;
    if (x > 0.3) mask |= 8;
    paint(mask);
  }
  function end(e) {
    if (arming || pid !== e.pointerId) return;
    pid = null;
    paint(0);
  }
  el.addEventListener("pointerdown", function (e) {
    if (pid !== null) return;
    e.preventDefault();
    pid = e.pointerId;
    arming = true;
    el.setPointerCapture(e.pointerId);
    arming = false;
    pos(e);
  });
  el.addEventListener("pointermove", function (e) {
    if (pid !== e.pointerId) return;
    pos(e);
  });
  el.addEventListener("pointerup", end);
  el.addEventListener("pointercancel", end);
  el.addEventListener("lostpointercapture", end);
}

document.querySelectorAll("button").forEach(function (el) {
  el.addEventListener("pointerdown", function (e) {
    e.preventDefault();
    el.setPointerCapture(e.pointerId);
    press(el, true);
  });
  function up() { press(el, false); }
  el.addEventListener("pointerup", up);
  el.addEventListener("pointercancel", up);
  el.addEventListener("lostpointercapture", up);
});

function setStatus(ok) {
  const el = document.getElementById("st");
  el.textContent = ok ? "接続中" : "切断";
  el.style.color = ok ? "#3ddc84" : "#ff5a5a";
}

function sendFrame() {
  document.getElementById("vals").textContent =
    s.lx + " " + s.ly + " " + s.rx + " " + s.ry;
  if (!ws || ws.readyState !== 1) return;
  ws.send(new Uint8Array([s.lx, s.ly, s.rx, s.ry, s.btn, s.dpad, s.l2, s.r2]));
}

function connect() {
  ws = new WebSocket("ws://" + location.hostname + ":81");
  ws.binaryType = "arraybuffer";
  ws.onopen = function () { setStatus(true); };
  ws.onerror = function () { ws.close(); };
  ws.onclose = function () {
    setStatus(false);
    if (reconnectTimer) return;
    reconnectTimer = setTimeout(function () {
      reconnectTimer = null;
      connect();
    }, 400);
  };
}

document.addEventListener("contextmenu", function (e) { e.preventDefault(); });
bindJoy("joyL", "lx", "ly");
bindJoy("joyR", "rx", "ry");
bindDpad();
connect();
(function loop() {
  sendFrame();
  requestAnimationFrame(loop);
})();
setInterval(sendFrame, 50);
</script>
</body>
</html>)PAGE";

bool initCanTwai() {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    return false;
  }
  if (twai_start() != ESP_OK) {
    return false;
  }
  return true;
}

void maintainCan() {
  twai_status_info_t status;
  if (twai_get_status_info(&status) != ESP_OK) {
    return;
  }
  static uint32_t last_log_ms = 0;
  uint32_t now = millis();
  bool log = (now - last_log_ms) >= 1000;

  if (status.state == TWAI_STATE_BUS_OFF) {
    if (twai_initiate_recovery() == ESP_OK && log) {
      last_log_ms = now;
      Serial.println("CAN bus-off recovery started");
    }
  } else if (status.state == TWAI_STATE_STOPPED) {
    if (twai_start() == ESP_OK && log) {
      last_log_ms = now;
      Serial.println("CAN restarted");
    }
  }
}

void setNeutral() {
  ctrl.lx = 128;
  ctrl.ly = 128;
  ctrl.rx = 128;
  ctrl.ry = 128;
  ctrl.buttons = 0;
  ctrl.dpad = 0;
  ctrl.l2 = 0;
  ctrl.r2 = 0;
}

void applyPayload(const uint8_t* d) {
  ctrl.lx = d[0];
  ctrl.ly = d[1];
  ctrl.rx = d[2];
  ctrl.ry = d[3];
  ctrl.buttons = d[4];
  ctrl.dpad = d[5];
  ctrl.l2 = d[6];
  ctrl.r2 = d[7];
  last_input_ms = millis();
}

bool parseCsvPayload(const uint8_t* payload, size_t length) {
  if (length == 0 || length > 48) {
    return false;
  }
  char buf[49];
  memcpy(buf, payload, length);
  buf[length] = '\0';

  int v[8];
  if (sscanf(buf, "%d,%d,%d,%d,%d,%d,%d,%d",
             &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) != 8) {
    return false;
  }

  uint8_t d[8];
  for (int i = 0; i < 8; i++) {
    if (v[i] < 0) v[i] = 0;
    if (v[i] > 255) v[i] = 255;
    d[i] = static_cast<uint8_t>(v[i]);
  }
  applyPayload(d);
  return true;
}

void resetRx() {
  rxState = RX_B0;
  rxOpcode = 0;
  rxMasked = false;
  rxLen = 0;
  rxLenLeft = 0;
  rxMaskGot = 0;
  rxGot = 0;
}

void dropClient() {
  bool was_open = ws_clients > 0;
  ws_clients = 0;
  wsPhase = WS_IDLE;
  hsLen = 0;
  resetRx();
  if (wsClient) {
    wsClient.stop();
  }
  if (was_open) {
    setNeutral();
    Serial.println("Phone disconnected");
  }
}

void wsSend(uint8_t opcode, const uint8_t* data, size_t length) {
  uint8_t hdr[4];
  hdr[0] = 0x80 | (opcode & 0x0F);
  size_t hdr_len;
  if (length < 126) {
    hdr[1] = static_cast<uint8_t>(length);
    hdr_len = 2;
  } else {
    hdr[1] = 126;
    hdr[2] = static_cast<uint8_t>((length >> 8) & 0xFF);
    hdr[3] = static_cast<uint8_t>(length & 0xFF);
    hdr_len = 4;
  }
  wsClient.write(hdr, hdr_len);
  if (length > 0 && data != nullptr) {
    wsClient.write(data, length);
  }
}

void handleFrame() {
  if (rxOpcode == 0x8) {
    dropClient();
    return;
  }
  if (rxOpcode == 0x9) {
    wsSend(0xA, rxData, rxGot);
  } else if (rxOpcode == 0x2 && rxGot >= 8) {
    applyPayload(rxData);
  } else if (rxOpcode == 0x1) {
    parseCsvPayload(rxData, rxGot);
  }
  resetRx();
}

bool consumeByte(uint8_t b) {
  switch (rxState) {
    case RX_B0:
      if ((b & 0x70) != 0) {
        dropClient();
        return false;
      }
      rxOpcode = b & 0x0F;
      rxState = RX_B1;
      break;
    case RX_B1: {
      rxMasked = (b & 0x80) != 0;
      uint8_t len7 = b & 0x7F;
      if (!rxMasked) {
        dropClient();
        return false;
      }
      if (len7 == 127) {
        rxLen = 0;
        rxLenLeft = 8;
        rxState = RX_LEN;
      } else if (len7 == 126) {
        rxLen = 0;
        rxLenLeft = 2;
        rxState = RX_LEN;
      } else {
        rxLen = len7;
        rxMaskGot = 0;
        rxState = RX_MASK;
      }
      break;
    }
    case RX_LEN:
      rxLen = (rxLen << 8) | b;
      rxLenLeft--;
      if (rxLenLeft == 0) {
        if (rxLen > sizeof(rxData)) {
          dropClient();
          return false;
        }
        rxMaskGot = 0;
        rxState = RX_MASK;
      }
      break;
    case RX_MASK:
      rxMask[rxMaskGot++] = b;
      if (rxMaskGot == 4) {
        rxGot = 0;
        if (rxLen == 0) {
          handleFrame();
        } else {
          rxState = RX_DATA;
        }
      }
      break;
    case RX_DATA:
      if (rxGot < sizeof(rxData)) {
        rxData[rxGot] = b ^ rxMask[rxGot & 3];
      }
      rxGot++;
      if (rxGot >= rxLen) {
        handleFrame();
      }
      break;
  }
  return wsPhase == WS_OPEN || wsPhase == WS_HANDSHAKE;
}

const char* findWebSocketKey(const char* header) {
  const char token[] = "sec-websocket-key:";
  const size_t token_len = sizeof(token) - 1;
  for (const char* p = header; *p != '\0'; p++) {
    size_t i = 0;
    while (i < token_len) {
      char c = p[i];
      if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
      if (c != token[i]) break;
      i++;
    }
    if (i == token_len) {
      const char* key = p + token_len;
      while (*key == ' ' || *key == '\t') key++;
      return key;
    }
    if (*p == '\n') continue;
  }
  return nullptr;
}

bool sendHandshake(const char* key_start) {
  char key[40];
  size_t key_len = 0;
  while (key_start[key_len] != '\0' && key_start[key_len] != '\r' &&
         key_start[key_len] != '\n' && key_len < sizeof(key) - 1) {
    key[key_len] = key_start[key_len];
    key_len++;
  }
  key[key_len] = '\0';
  if (key_len == 0) return false;

  char source[96];
  int source_len = snprintf(source, sizeof(source),
                            "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key);
  if (source_len <= 0 || source_len >= static_cast<int>(sizeof(source))) {
    return false;
  }

  unsigned char hash[20];
  if (mbedtls_sha1_ret(reinterpret_cast<const unsigned char*>(source),
                       static_cast<size_t>(source_len), hash) != 0) {
    return false;
  }

  unsigned char accept_b64[40];
  size_t accept_len = 0;
  if (mbedtls_base64_encode(accept_b64, sizeof(accept_b64) - 1, &accept_len,
                            hash, sizeof(hash)) != 0) {
    return false;
  }
  accept_b64[accept_len] = '\0';

  char response[180];
  int response_len = snprintf(
      response, sizeof(response),
      "HTTP/1.1 101 Switching Protocols\r\n"
      "Upgrade: websocket\r\n"
      "Connection: Upgrade\r\n"
      "Sec-WebSocket-Accept: %s\r\n"
      "\r\n",
      reinterpret_cast<char*>(accept_b64));
  if (response_len <= 0 || response_len >= static_cast<int>(sizeof(response))) {
    return false;
  }
  return wsClient.write(reinterpret_cast<uint8_t*>(response), response_len) ==
         static_cast<size_t>(response_len);
}

void readHandshake() {
  while (wsClient.available() > 0 && hsLen < sizeof(hsBuf) - 1) {
    int v = wsClient.read();
    if (v < 0) break;
    hsBuf[hsLen++] = static_cast<char>(v);
  }
  hsBuf[hsLen] = '\0';

  if (hsLen >= sizeof(hsBuf) - 1 || millis() - hsStartMs > 2000) {
    dropClient();
    return;
  }

  char* header_end = strstr(hsBuf, "\r\n\r\n");
  if (header_end == nullptr) return;

  const char* key = findWebSocketKey(hsBuf);
  size_t header_len = static_cast<size_t>(header_end + 4 - hsBuf);
  if (key == nullptr || !sendHandshake(key)) {
    dropClient();
    return;
  }

  wsPhase = WS_OPEN;
  ws_clients = 1;
  lastWsRxMs = millis();
  resetRx();
  Serial.print("Phone connected: ");
  Serial.println(wsClient.remoteIP());

  for (size_t i = header_len; i < hsLen; i++) {
    if (!consumeByte(static_cast<uint8_t>(hsBuf[i]))) return;
  }
  hsLen = 0;
}

void readFrames() {
  if (millis() - lastWsRxMs > 1000) {
    dropClient();
    return;
  }
  while (wsClient.available() > 0) {
    int v = wsClient.read();
    if (v < 0) break;
    lastWsRxMs = millis();
    if (!consumeByte(static_cast<uint8_t>(v))) return;
  }
}

void pollWebSocket() {
  if (wsClient) {
    if (wsClient.connected()) {
      if (wsPhase == WS_HANDSHAKE) readHandshake();
      else if (wsPhase == WS_OPEN) readFrames();
      return;
    }
    dropClient();
  }

  WiFiClient incoming = wsServer.available();
  if (!incoming) return;
  wsClient = incoming;
  wsClient.setNoDelay(true);
  wsPhase = WS_HANDSHAKE;
  hsLen = 0;
  hsStartMs = millis();
  resetRx();
}

void sendCanFrame() {
  twai_message_t tx_msg = {};
  tx_msg.identifier = CAN_ID;
  tx_msg.extd = 0;
  tx_msg.rtr = 0;
  tx_msg.data_length_code = 8;
  tx_msg.data[0] = ctrl.lx;
  tx_msg.data[1] = ctrl.ly;
  tx_msg.data[2] = ctrl.rx;
  tx_msg.data[3] = ctrl.ry;
  tx_msg.data[4] = ctrl.buttons;
  tx_msg.data[5] = ctrl.dpad;
  tx_msg.data[6] = ctrl.l2;
  tx_msg.data[7] = ctrl.r2;

  esp_err_t err = twai_transmit(&tx_msg, pdMS_TO_TICKS(5));
  if (err != ESP_OK) {
    static uint32_t last_err_ms = 0;
    uint32_t now = millis();
    if (now - last_err_ms >= 1000) {
      last_err_ms = now;
      Serial.printf("CAN transmit error: %d\n", static_cast<int>(err));
    }
  }
}

void setup() {
  Serial.begin(115200);

  if (!initCanTwai()) {
    Serial.println("CAN (TWAI) init failed");
    while (true) {
      delay(1000);
    }
  }
  Serial.println("CAN (TWAI) started at 500kbps");

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  IPAddress ap_ip(192, 168, 4, 1);
  WiFi.softAPConfig(ap_ip, ap_ip, IPAddress(255, 255, 255, 0));
  if (!WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 3)) {
    Serial.println("WiFi AP failed");
    while (true) {
      delay(1000);
    }
  }

  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
  });
  server.onNotFound([]() { server.send(204, "text/plain", ""); });
  server.begin();
  wsServer.begin();
  wsServer.setNoDelay(true);

  setNeutral();
  Serial.println("WiFi AP started");
  Serial.printf("  SSID: %s\n", AP_SSID);
  Serial.printf("  PASS: %s\n", AP_PASS);
  Serial.print("  Open http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();
  pollWebSocket();
  maintainCan();

  uint32_t now = millis();
  bool input_fresh = (now - last_input_ms) <= INPUT_TIMEOUT_MS;
  if (ws_clients == 0 || !input_fresh) {
    setNeutral();
  }

  if (now - last_send_ms >= SEND_INTERVAL_MS) {
    last_send_ms = now;
    sendCanFrame();
  }
}
