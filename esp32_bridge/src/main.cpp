/**
 * @file    main.cpp
 * @brief   Integrated ESP32S Telemetry Bridge (WiFi UDP + Bluetooth SPP + Web PID Tuner)
 *          for Pixhawk 2.4.8 TELEM1 (USART2 @ 115200).
 *
 * Wiring (ESP32S <-> Pixhawk TELEM1):
 *   - ESP32 GPIO 16 (RX2) <--- Pixhawk PD5 (TELEM1 TX)
 *   - ESP32 GPIO 17 (TX2) ---> Pixhawk PD6 (TELEM1 RX)
 *   - ESP32 GND           ---- Pixhawk GND
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <BluetoothSerial.h>
#include <math.h>
#include <string.h>

/* Hardware UART2 Pins for Pixhawk TELEM1 */
static const int PIXHAWK_RX_PIN = 16;
static const int PIXHAWK_TX_PIN = 17;
static const uint32_t PIXHAWK_BAUD = 115200;

/* WiFi AP & UDP MAVLink Settings */
static const char *WIFI_SSID = "FC_ISI_Telem";
static const char *WIFI_PASS = "fcisitelem";
static const uint16_t MAV_UDP_PORT = 14550;

/* Bluetooth SPP Name */
static const char *BT_NAME = "FC_ISI_BT";

static WiFiUDP udp;
static WebServer server(80);
static BluetoothSerial SerialBT;

static IPAddress gcsIp(192, 168, 4, 255);
static uint16_t gcsPort = MAV_UDP_PORT;
static bool gcsKnown = false;

/* Live Telemetry Snapshot (decoded from Pixhawk MAVLink v2 stream) */
struct LiveTelem {
  float roll_deg = 0.0f;
  float pitch_deg = 0.0f;
  float yaw_deg = 0.0f;
  float tgt_roll_deg = 0.0f;
  float tgt_pitch_deg = 0.0f;
  float tgt_yaw_deg = 0.0f;
  float alt_m = 0.0f;
  uint16_t throttle_pct = 0;
  uint32_t rx_packets = 0;
};

static LiveTelem telem;

struct PidParam {
  char name[17];
  float value;
  bool valid;
};

static const int MAX_PARAMS = 24;
static PidParam pidParams[MAX_PARAMS];
static uint8_t mavSeq = 0;

/* MAVLink v2 Parser State */
static uint8_t mavBuf[280];
static uint16_t mavIdx = 0;
static uint8_t mavLen = 0;

/**
 * @brief   Accumulates one byte into an X.25 CRC16 checksum.
 * @param   data  Input byte.
 * @param   crc   Current CRC value.
 * @return  Updated CRC16 value.
 */
static inline uint16_t crcAccum(uint8_t data, uint16_t crc) {
  uint8_t tmp = data ^ (uint8_t)(crc & 0xFFU);
  tmp ^= (uint8_t)(tmp << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

/**
 * @brief   Sends a MAVLink v2 frame over Serial2 to Pixhawk TELEM1.
 * @param   msgid     24-bit MAVLink message ID.
 * @param   payload   Payload bytes.
 * @param   len       Payload length.
 * @param   crcExtra  MAVLink CRC_EXTRA byte.
 */
static void sendMavlinkToPixhawk(uint32_t msgid, const uint8_t *payload, uint8_t len, uint8_t crcExtra) {
  uint8_t pkt[280];
  pkt[0] = 0xFD;
  pkt[1] = len;
  pkt[2] = 0;
  pkt[3] = 0;
  pkt[4] = mavSeq++;
  pkt[5] = 255; /* GCS sysid */
  pkt[6] = 190; /* GCS compid */
  pkt[7] = (uint8_t)(msgid & 0xFFU);
  pkt[8] = (uint8_t)((msgid >> 8) & 0xFFU);
  pkt[9] = (uint8_t)((msgid >> 16) & 0xFFU);
  memcpy(&pkt[10], payload, len);

  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 1; i < (uint16_t)(10 + len); i++) {
    crc = crcAccum(pkt[i], crc);
  }
  crc = crcAccum(crcExtra, crc);
  pkt[10 + len] = (uint8_t)(crc & 0xFFU);
  pkt[11 + len] = (uint8_t)((crc >> 8) & 0xFFU);

  Serial2.write(pkt, 12 + len);
}

/**
 * @brief   Requests the full parameter list from Pixhawk via PARAM_REQUEST_LIST (#21).
 */
static void requestParamList() {
  uint8_t p[2] = {1, 1}; /* target_system=1, target_component=1 */
  sendMavlinkToPixhawk(21U, p, sizeof(p), 159U);
}

/**
 * @brief   Sends a hot-tune PARAM_SET (#23) command to Pixhawk.
 * @param   name   Parameter name (max 16 chars).
 * @param   value  New float value.
 */
static void sendParamSet(const char *name, float value) {
  uint8_t p[23];
  memset(p, 0, sizeof(p));
  memcpy(&p[0], &value, 4);
  p[4] = 1; /* target_system */
  p[5] = 1; /* target_component */
  strncpy((char *)&p[6], name, 16);
  p[22] = 9; /* MAV_PARAM_TYPE_REAL32 */
  sendMavlinkToPixhawk(23U, p, sizeof(p), 168U);
}

/**
 * @brief   Decodes key telemetry & parameter packets from Pixhawk for the Web UI.
 * @param   frame  Complete MAVLink v2 frame buffer.
 * @param   len    Payload length.
 */
static void decodeMavlinkFrame(const uint8_t *frame, uint8_t len) {
  uint32_t msgid = (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16);
  const uint8_t *p = &frame[10];
  uint8_t zeroPadded[64];
  memset(zeroPadded, 0, sizeof(zeroPadded));
  memcpy(zeroPadded, p, len < sizeof(zeroPadded) ? len : sizeof(zeroPadded));

  telem.rx_packets++;

  if (msgid == 30U) { /* ATTITUDE */
    float r, pi, y;
    memcpy(&r,  &zeroPadded[4], 4);
    memcpy(&pi, &zeroPadded[8], 4);
    memcpy(&y,  &zeroPadded[12], 4);
    telem.roll_deg  = r  * 57.29578f;
    telem.pitch_deg = pi * 57.29578f;
    telem.yaw_deg   = y  * 57.29578f;
  } else if (msgid == 83U) { /* ATTITUDE_TARGET */
    float q0, q1, q2, q3;
    memcpy(&q0, &zeroPadded[4], 4);
    memcpy(&q1, &zeroPadded[8], 4);
    memcpy(&q2, &zeroPadded[12], 4);
    memcpy(&q3, &zeroPadded[16], 4);
    telem.tgt_roll_deg  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * 57.29578f;
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    telem.tgt_pitch_deg = (fabsf(sinp) >= 1.0f ? copysignf(1.5707963f, sinp) : asinf(sinp)) * 57.29578f;
    telem.tgt_yaw_deg   = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * 57.29578f;
  } else if (msgid == 74U) { /* VFR_HUD */
    uint16_t thr;
    memcpy(&telem.alt_m, &zeroPadded[8], 4);
    memcpy(&thr, &zeroPadded[18], 2);
    telem.throttle_pct = thr;
  } else if (msgid == 22U) { /* PARAM_VALUE */
    float val;
    uint16_t idx;
    memcpy(&val, &zeroPadded[0], 4);
    memcpy(&idx, &zeroPadded[6], 2);
    if (idx < MAX_PARAMS) {
      memcpy(pidParams[idx].name, &zeroPadded[8], 16);
      pidParams[idx].name[16] = '\0';
      pidParams[idx].value = val;
      pidParams[idx].valid = true;
    }
  }
}

/**
 * @brief   Feeds one UART byte into MAVLink v2 frame detector and forwards complete frames.
 * @param   b  Byte received from Pixhawk Serial2.
 */
static void processPixhawkByte(uint8_t b) {
  if (mavIdx == 0) {
    if (b == 0xFD) {
      mavBuf[mavIdx++] = b;
    }
    return;
  }

  mavBuf[mavIdx++] = b;
  if (mavIdx == 2) {
    mavLen = b;
  }

  uint16_t totalLen = (uint16_t)mavLen + 12U;
  if (mavIdx >= totalLen || mavIdx >= sizeof(mavBuf)) {
    if (mavIdx == totalLen) {
      /* Forward to WiFi UDP */
      udp.beginPacket(gcsKnown ? gcsIp : IPAddress(192, 168, 4, 255), gcsPort);
      udp.write(mavBuf, totalLen);
      udp.endPacket();

      /* Forward to Bluetooth SPP if connected */
      if (SerialBT.hasClient()) {
        SerialBT.write(mavBuf, totalLen);
      }

      /* Decode for built-in Web Dashboard */
      decodeMavlinkFrame(mavBuf, mavLen);
    }
    mavIdx = 0;
  }
}

/* Single-file embedded Web Dashboard for Live Angle Tracking & PID Hot-Tuning */
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>FC_ISI Telemetry & PID</title>
<style>
body{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:16px}
.card{background:#1e293b;border-radius:10px;padding:14px;margin-bottom:14px;border:1px solid #334155}
h2{margin:0 0 10px;font-size:16px;color:#38bdf8}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:10px}
.box{background:#0f172a;padding:10px;border-radius:8px;text-align:center}
.val{font-size:20px;font-weight:700;color:#4ade80}
.tgt{font-size:12px;color:#94a3b8}
table{width:100%;border-collapse:collapse;font-size:13px}
td,th{padding:6px;border-bottom:1px solid #334155;text-align:left}
input{width:80px;background:#0f172a;color:#fff;border:1px solid #475569;border-radius:4px;padding:4px}
button{background:#0284c7;color:#fff;border:0;border-radius:6px;padding:6px 12px;cursor:pointer}
button:hover{background:#0369a1}
</style></head><body>
<div class="card"><h2>Attitude Tracking (Actual vs RC Target)</h2>
<div class="grid">
<div class="box"><div>Roll</div><div class="val" id="r">0.0</div><div class="tgt">Target: <span id="tr">0.0</span>&deg;</div></div>
<div class="box"><div>Pitch</div><div class="val" id="p">0.0</div><div class="tgt">Target: <span id="tp">0.0</span>&deg;</div></div>
<div class="box"><div>Yaw</div><div class="val" id="y">0.0</div><div class="tgt">Target: <span id="ty">0.0</span>&deg;</div></div>
<div class="box"><div>Alt / Thr</div><div class="val" id="a">0.0m</div><div class="tgt">Packets: <span id="pk">0</span></div></div>
</div></div>
<div class="card"><h2>PID Hot-Tuning (FRAM) <button onclick="reqParams()">Refresh</button></h2>
<table id="pt"><tr><th>Param</th><th>Value</th><th>Action</th></tr></table></div>
<script>
function upd(){fetch('/api/state').then(r=>r.json()).then(d=>{
r.innerText=d.r.toFixed(1)+'°';p.innerText=d.p.toFixed(1)+'°';y.innerText=d.y.toFixed(1)+'°';
tr.innerText=d.tr.toFixed(1);tp.innerText=d.tp.toFixed(1);ty.innerText=d.ty.toFixed(1);
a.innerText=d.alt.toFixed(1)+'m / '+d.thr+'%';pk.innerText=d.pk;
}).catch(()=>{});}
function loadParams(){fetch('/api/params').then(r=>r.json()).then(arr=>{
let h='<tr><th>Param</th><th>Value</th><th>Action</th></tr>';
arr.forEach(x=>{h+=`<tr><td>${x.n}</td><td><input id="v_${x.n}" value="${x.v.toFixed(4)}"></td><td><button onclick="setP('${x.n}')">Set</button></td></tr>`;});
pt.innerHTML=h;});}
function reqParams(){fetch('/api/req_params').then(()=>setTimeout(loadParams,600));}
function setP(n){let v=document.getElementById('v_'+n).value;fetch(`/api/set?n=${encodeURIComponent(n)}&v=${encodeURIComponent(v)}`).then(()=>setTimeout(loadParams,200));}
setInterval(upd,100);setTimeout(reqParams,500);
</script></body></html>
)rawliteral";

/**
 * @brief   Serves the embedded HTML dashboard page.
 */
static void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

/**
 * @brief   Returns live telemetry JSON for the Web UI.
 */
static void handleState() {
  char json[256];
  snprintf(json, sizeof(json),
           "{\"r\":%.2f,\"p\":%.2f,\"y\":%.2f,\"tr\":%.2f,\"tp\":%.2f,\"ty\":%.2f,\"alt\":%.2f,\"thr\":%u,\"pk\":%lu}",
           telem.roll_deg, telem.pitch_deg, telem.yaw_deg,
           telem.tgt_roll_deg, telem.tgt_pitch_deg, telem.tgt_yaw_deg,
           telem.alt_m, (unsigned int)telem.throttle_pct, (unsigned long)telem.rx_packets);
  server.send(200, "application/json", json);
}

/**
 * @brief   Returns cached Pixhawk PID parameters as JSON.
 */
static void handleParams() {
  String json = "[";
  bool first = true;
  for (int i = 0; i < MAX_PARAMS; i++) {
    if (pidParams[i].valid) {
      if (!first) json += ",";
      json += "{\"n\":\"" + String(pidParams[i].name) + "\",\"v\":" + String(pidParams[i].value, 5) + "}";
      first = false;
    }
  }
  json += "]";
  server.send(200, "application/json", json);
}

/**
 * @brief   Triggers a fresh PARAM_REQUEST_LIST to Pixhawk.
 */
static void handleReqParams() {
  requestParamList();
  server.send(200, "text/plain", "OK");
}

/**
 * @brief   Handles hot-tuning a PID parameter from the Web UI.
 */
static void handleSetParam() {
  if (server.hasArg("n") && server.hasArg("v")) {
    String name = server.arg("n");
    float val = server.arg("v").toFloat();
    sendParamSet(name.c_str(), val);
  }
  server.send(200, "text/plain", "OK");
}

/**
 * @brief   Arduino setup: initializes UART2, WiFi AP, UDP 14550, Bluetooth SPP, and WebServer.
 */
void setup() {
  Serial2.setRxBufferSize(1024);
  Serial2.begin(PIXHAWK_BAUD, SERIAL_8N1, PIXHAWK_RX_PIN, PIXHAWK_TX_PIN);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  udp.begin(MAV_UDP_PORT);

  SerialBT.begin(BT_NAME);

  server.on("/", handleRoot);
  server.on("/api/state", handleState);
  server.on("/api/params", handleParams);
  server.on("/api/req_params", handleReqParams);
  server.on("/api/set", handleSetParam);
  server.begin();

  delay(500);
  requestParamList();
}

/**
 * @brief   Main bridge loop: forwards MAVLink bidirectionally across UART2, WiFi UDP, and BT SPP.
 */
void loop() {
  while (Serial2.available()) {
    processPixhawkByte((uint8_t)Serial2.read());
  }

  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    gcsIp = udp.remoteIP();
    gcsPort = udp.remotePort();
    gcsKnown = true;

    uint8_t rxBuf[280];
    int len = udp.read(rxBuf, sizeof(rxBuf));
    if (len > 0) {
      Serial2.write(rxBuf, (size_t)len);
    }
  }

  while (SerialBT.available()) {
    Serial2.write((uint8_t)SerialBT.read());
  }

  server.handleClient();
}
