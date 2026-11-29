/**
 * @file    main.cpp
 * @brief   ESP32 WiFi AP + MAVLink v2 UDP (14550) Bridge + Web Config Portal
 * @details Inspired by DroneBridge for ESP32:
 *            - WiFi AP: Pixhawk_MAVLink (192.168.4.1)
 *            - UDP Bridge: Port 14550 (Broadcast + unicast to active GCS clients)
 *            - UART2: GPIO15 (RX <- Pixhawk TX), GPIO13 (TX -> Pixhawk RX)
 *              @ TELEM1_LINK_BAUD (shared/telem1_link.h, same constant as the firmware)
 *              with CRC-validated auto-baud fallback so the link never stays mismatched
 *            - Web UI: http://192.168.4.1 (Live stats + NVS Preferences config)
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>
#include "telem1_link.h"   /* shared with firmware: TELEM1_LINK_BAUD, pins */

struct BridgeConfig {
  char     ssid[33];
  char     password[65];
  uint8_t  channel;
  uint16_t udp_port;
  uint32_t baudrate;
  uint8_t  rx_pin;
  uint8_t  tx_pin;
};

static BridgeConfig cfg;
static Preferences  prefs;
static WiFiUDP      udp;
static WebServer    server(80);

// Track up to 4 active UDP GCS endpoints
struct UdpClient {
  IPAddress ip;
  uint16_t  port;
  uint32_t  last_seen_ms;
};
static UdpClient clients[4];

// MAVLink v2 lightweight inspector for Web UI stats
static inline uint16_t crc_acc(uint8_t b, uint16_t crc) {
  uint8_t tmp = b ^ (uint8_t)(crc & 0xFFU);
  tmp ^= (uint8_t)(tmp << 4U);
  return (uint16_t)((crc >> 8U) ^ ((uint16_t)tmp << 8U) ^ ((uint16_t)tmp << 3U) ^ ((uint16_t)tmp >> 4U));
}

static uint8_t mav_crc_extra(uint32_t msgid) {
  switch (msgid) {
    case 0:  return 50;
    case 1:  return 124;
    case 21: return 159;
    case 22: return 220;
    case 23: return 168;
    case 30: return 39;
    case 33: return 104;
    case 65: return 118;
    case 74: return 20;
    case 76: return 152;
    case 36: return 222;  // SERVO_OUTPUT_RAW
    case 77: return 143;
    case 83: return 22;   // ATTITUDE_TARGET
    default: return 0;
  }
}

static float get_f32(const uint8_t *p) {
  float v = 0.0f;
  memcpy(&v, p, 4);
  return v;
}

static uint16_t get_u16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

enum ParseState {
  ST_IDLE = 0, ST_LEN, ST_INC, ST_CMP, ST_SEQ, ST_SYS, ST_COMP,
  ST_ID0, ST_ID1, ST_ID2, ST_PAY, ST_CRCL, ST_CRCH
};
static ParseState pst = ST_IDLE;
static uint8_t  pkt_len = 0, pay_idx = 0, crc_l = 0;
static uint32_t pkt_id = 0;
static uint16_t crc_calc = 0xFFFF;
static uint8_t  payload[256];

// Live diagnostics
static uint32_t mav_ok_total = 0, mav_ok_sec = 0, mav_ok_cur = 0, mav_crc_err = 0;
static uint32_t uart_rx_bytes = 0, udp_tx_bytes = 0, udp_rx_bytes = 0;
static float    att_r = 0, att_p = 0, att_y = 0, hud_alt = 0;
static uint16_t hud_thr = 0, batt_mv = 0;
static int8_t   batt_pct = -1;
static uint32_t last_stat_ms = 0;

// UART batch buffer for low-latency UDP framing
static uint8_t  uart_buf[256];
static size_t   uart_buf_len = 0;
static uint32_t last_uart_byte_ms = 0;

/* ---- Link speed: fixed (cfg.baudrate != 0) or AUTO (cfg.baudrate == 0) ----
 * AUTO starts at TELEM1_LINK_BAUD and only moves on if no CRC-valid MAVLink
 * frame arrives within AUTOBAUD_WINDOW_MS. Once frames are valid the speed is
 * locked; if the link then goes silent for AUTOBAUD_RELOCK_MS (e.g. the FC was
 * reflashed with another speed) the scan restarts. Locking on CRC-valid frames
 * (not on "some bytes arrived") is what makes it safe: a wrong baud produces
 * bytes but never a valid X.25 CRC. */
static const uint32_t BAUD_CANDIDATES[TELEM1_LINK_BAUD_NUM] = TELEM1_LINK_BAUD_CANDIDATES;
static const uint32_t AUTOBAUD_WINDOW_MS = 2500;
static const uint32_t AUTOBAUD_RELOCK_MS = 5000;
static uint32_t link_baud = TELEM1_LINK_BAUD;
static uint8_t  baud_idx = 0;
static bool     baud_locked = false;
static uint32_t baud_try_start_ms = 0;
static uint32_t last_valid_frame_ms = 0;
static uint32_t baud_switches = 0;

static void apply_link_baud(uint32_t baud) {
  link_baud = baud;
  Serial2.updateBaudRate(baud);
  while (Serial2.available() > 0) Serial2.read();   /* discard bytes decoded at the old speed */
  baud_try_start_ms = millis();
  baud_switches++;
  Serial.printf("[LINK] UART2 -> %lu bps (%s)\n", (unsigned long)baud, cfg.baudrate ? "fixed" : "auto");
}

static void service_autobaud() {
  if (cfg.baudrate != 0) return;                     /* user forced a fixed speed */
  uint32_t now = millis();
  if (baud_locked) {
    if (now - last_valid_frame_ms > AUTOBAUD_RELOCK_MS) {
      baud_locked = false;                           /* link lost: rescan from the shared default */
      baud_idx = 0;
      apply_link_baud(BAUD_CANDIDATES[0]);
    }
    return;
  }
  if (now - baud_try_start_ms > AUTOBAUD_WINDOW_MS) {
    baud_idx = (uint8_t)((baud_idx + 1) % TELEM1_LINK_BAUD_NUM);
    apply_link_baud(BAUD_CANDIDATES[baud_idx]);
  }
}

static void load_config() {
  prefs.begin("px4_bridge", true);
  String s = prefs.getString("ssid", "Pixhawk_MAVLink");
  String p = prefs.getString("pass", "pixhawk1234");
  cfg.channel  = (uint8_t)prefs.getUChar("chan", 6);
  cfg.udp_port = (uint16_t)prefs.getUShort("port", 14550);
  cfg.baudrate = prefs.getUInt("baud2", 0);   /* 0 = AUTO (recommended); new key drops old 921600 default */
  cfg.rx_pin   = (uint8_t)prefs.getUChar("rx", TELEM1_ESP32_RX_PIN);
  cfg.tx_pin   = (uint8_t)prefs.getUChar("tx", TELEM1_ESP32_TX_PIN);
  prefs.end();

  strlcpy(cfg.ssid, s.c_str(), sizeof(cfg.ssid));
  strlcpy(cfg.password, p.c_str(), sizeof(cfg.password));
  if (cfg.channel < 1 || cfg.channel > 13) cfg.channel = 6;
  if (cfg.udp_port == 0) cfg.udp_port = 14550;
}

static void save_config() {
  prefs.begin("px4_bridge", false);
  prefs.putString("ssid", cfg.ssid);
  prefs.putString("pass", cfg.password);
  prefs.putUChar("chan", cfg.channel);
  prefs.putUShort("port", cfg.udp_port);
  prefs.putUInt("baud2", cfg.baudrate);
  prefs.putUChar("rx", cfg.rx_pin);
  prefs.putUChar("tx", cfg.tx_pin);
  prefs.end();
}

static void handle_mav_msg() {
  last_valid_frame_ms = millis();
  if (!baud_locked) {
    baud_locked = true;
    Serial.printf("[LINK] MAVLink locked @ %lu bps\n", (unsigned long)link_baud);
  }
  mav_ok_total++;
  mav_ok_cur++;
  if (pkt_len < 64) memset(payload + pkt_len, 0, 64 - pkt_len);
  if (pkt_id == 30) {
    att_r = get_f32(&payload[4]) * 57.29578f;
    att_p = get_f32(&payload[8]) * 57.29578f;
    att_y = get_f32(&payload[12]) * 57.29578f;
  } else if (pkt_id == 74) {
    hud_alt = get_f32(&payload[8]);
    hud_thr = get_u16(&payload[18]);
  } else if (pkt_id == 1) {
    batt_mv  = get_u16(&payload[14]);
    batt_pct = (int8_t)payload[30];
  }
}

static void parse_mav_byte(uint8_t b) {
  switch (pst) {
    case ST_IDLE:
      if (b == 0xFD) { crc_calc = 0xFFFF; pay_idx = 0; pst = ST_LEN; }
      break;
    case ST_LEN:
      pkt_len = b; crc_calc = crc_acc(b, crc_calc); pst = ST_INC;
      break;
    case ST_INC:
      crc_calc = crc_acc(b, crc_calc);
      pst = (b == 0) ? ST_CMP : ST_IDLE;
      break;
    case ST_CMP:  crc_calc = crc_acc(b, crc_calc); pst = ST_SEQ; break;
    case ST_SEQ:  crc_calc = crc_acc(b, crc_calc); pst = ST_SYS; break;
    case ST_SYS:  crc_calc = crc_acc(b, crc_calc); pst = ST_COMP; break;
    case ST_COMP: crc_calc = crc_acc(b, crc_calc); pst = ST_ID0; break;
    case ST_ID0:  pkt_id = b; crc_calc = crc_acc(b, crc_calc); pst = ST_ID1; break;
    case ST_ID1:  pkt_id |= ((uint32_t)b << 8); crc_calc = crc_acc(b, crc_calc); pst = ST_ID2; break;
    case ST_ID2:
      pkt_id |= ((uint32_t)b << 16);
      crc_calc = crc_acc(b, crc_calc);
      pst = (pkt_len > 0) ? ST_PAY : ST_CRCL;
      break;
    case ST_PAY:
      payload[pay_idx++] = b;
      crc_calc = crc_acc(b, crc_calc);
      if (pay_idx >= pkt_len) pst = ST_CRCL;
      break;
    case ST_CRCL: crc_l = b; pst = ST_CRCH; break;
    case ST_CRCH: {
      uint16_t rx_crc = (uint16_t)crc_l | ((uint16_t)b << 8);
      uint8_t ex = mav_crc_extra(pkt_id);
      uint16_t exp_crc = crc_acc(ex, crc_calc);
      pst = ST_IDLE;
      if (ex != 0) {
        if (rx_crc == exp_crc) handle_mav_msg();
        else mav_crc_err++;
      }
      break;
    }
  }
}

static void flush_uart_to_udp() {
  if (uart_buf_len == 0) return;

  uint32_t now = millis();
  bool any_unicast = false;
  for (int i = 0; i < 4; i++) {
    if (clients[i].port != 0 && (now - clients[i].last_seen_ms) < 10000) {
      udp.beginPacket(clients[i].ip, clients[i].port);
      udp.write(uart_buf, uart_buf_len);
      udp.endPacket();
      udp_tx_bytes += uart_buf_len;
      any_unicast = true;
    }
  }
  if (!any_unicast) {
    IPAddress bcast(192, 168, 4, 255);
    udp.beginPacket(bcast, cfg.udp_port);
    udp.write(uart_buf, uart_buf_len);
    udp.endPacket();
    udp_tx_bytes += uart_buf_len;
  }
  uart_buf_len = 0;
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pixhawk MAVLink ESP32 Bridge</title>
<style>
  :root{--bg:#080B11;--card:#0F172A;--bd:#1E293B;--txt:#F8FAFC;--muted:#94A3B8;--cy:#38BDF8;--em:#10B981;--am:#F59E0B;}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,Segoe UI,Roboto,monospace;}
  body{margin:0;padding:18px;background:var(--bg);color:var(--txt);}
  .wrap{max-width:780px;margin:0 auto;display:grid;gap:14px;}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:8px;padding:16px;}
  h1{margin:0 0 6px;font-size:18px;color:var(--cy);}
  h2{margin:0 0 12px;font-size:13px;color:var(--muted);letter-spacing:.6px;text-transform:uppercase;}
  .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px;}
  .stat{background:#0B131E;border:1px solid var(--bd);border-radius:6px;padding:10px;}
  .stat .k{font-size:11px;color:var(--muted);}
  .stat .v{font-size:16px;font-weight:700;margin-top:4px;color:var(--em);}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;}
  @media(max-width:600px){.grid{grid-template-columns:1fr;}}
  label{display:block;font-size:11px;color:var(--muted);margin-bottom:4px;}
  input,select{width:100%;padding:8px 10px;background:#080B11;color:var(--txt);border:1px solid var(--bd);border-radius:5px;font-size:13px;}
  .btns{display:flex;gap:10px;margin-top:14px;flex-wrap:wrap;}
  button{padding:9px 16px;border:none;border-radius:5px;font-weight:700;cursor:pointer;font-size:13px;}
  .save{background:var(--em);color:#052E16;}
  .reboot{background:var(--am);color:#451A03;}
  #msg{margin-top:10px;font-size:12px;color:var(--cy);}
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1>PIXHAWK MAVLINK BRIDGE</h1>
    <div style="font-size:12px;color:var(--muted)">WiFi AP &harr; UDP :14550 &harr; Pixhawk TELEM1 (MAVLink v2)</div>
  </div>
  <div class="card">
    <h2>Live Telemetry & Link</h2>
    <div class="stats">
      <div class="stat"><div class="k">MAVLink RX</div><div class="v" id="rx_rate">0 pkt/s</div></div>
      <div class="stat"><div class="k">CRC Errors</div><div class="v" id="crc_err">0</div></div>
      <div class="stat"><div class="k">Roll / Pitch / Yaw</div><div class="v" id="att">0 / 0 / 0</div></div>
      <div class="stat"><div class="k">Alt / Thr / Batt</div><div class="v" id="hud">0m / 0%</div></div>
      <div class="stat"><div class="k">UDP TX / RX</div><div class="v" id="udp_io">0 / 0 B</div></div>
      <div class="stat"><div class="k">WiFi Clients</div><div class="v" id="sta">0</div></div>
      <div class="stat"><div class="k">TELEM1 Baud</div><div class="v" id="lbaud">-</div></div>
    </div>
  </div>
  <form class="card" id="cfgForm">
    <h2>Configuration (Saved in ESP32 NVS)</h2>
    <div class="grid">
      <div><label>WiFi AP SSID</label><input name="ssid" id="ssid" maxlength="32" required></div>
      <div><label>WiFi AP Password (min 8 chars)</label><input name="pass" id="pass" maxlength="64" minlength="8" required></div>
      <div><label>WiFi Channel (1-13)</label><input name="chan" id="chan" type="number" min="1" max="13" required></div>
      <div><label>MAVLink UDP Port</label><input name="port" id="port" type="number" min="1024" max="65535" required></div>
      <div><label>TELEM1 Baudrate</label>
        <select name="baud" id="baud">
          <option value="0">AUTO (khuyến nghị, mặc định 921600)</option>
          <option value="57600">57600 (cố định)</option>
          <option value="115200">115200 (cố định)</option>
          <option value="921600">921600 (cố định)</option>
        </select>
      </div>
      <div><label>UART2 Pins (RX / TX)</label>
        <div style="display:flex;gap:8px;">
          <input name="rx" id="rx" type="number" min="0" max="39" required>
          <input name="tx" id="tx" type="number" min="0" max="39" required>
        </div>
      </div>
    </div>
    <div class="btns">
      <button class="save" type="submit">Save Settings</button>
      <button class="reboot" type="button" onclick="doReboot()">Reboot ESP32</button>
    </div>
    <div id="msg"></div>
  </form>
</div>
<script>
async function loadCfg(){
  const r = await fetch('/api/config'); const d = await r.json();
  ssid.value=d.ssid; pass.value=d.pass; chan.value=d.chan;
  port.value=d.port; baud.value=d.baud; rx.value=d.rx; tx.value=d.tx;
}
async function pollStatus(){
  try{
    const r = await fetch('/api/status'); const d = await r.json();
    rx_rate.textContent = d.mav_ok_sec + ' pkt/s';
    crc_err.textContent = d.crc_err;
    att.textContent = d.roll.toFixed(1)+' / '+d.pitch.toFixed(1)+' / '+d.yaw.toFixed(1);
    hud.textContent = d.alt.toFixed(1)+'m / '+d.thr+'% / '+(d.batt_mv/1000).toFixed(2)+'V';
    udp_io.textContent = d.udp_tx + ' / ' + d.udp_rx + ' B';
    sta.textContent = d.sta;
    lbaud.textContent = d.baud + (d.fixed ? ' (cố định)' : (d.locked ? ' (auto, khóa)' : ' (đang dò...)'));
    lbaud.style.color = d.locked ? '' : '#F59E0B';
  }catch(e){}
}
cfgForm.onsubmit = async (e)=>{
  e.preventDefault();
  const body = new URLSearchParams(new FormData(cfgForm));
  const r = await fetch('/api/save',{method:'POST',body});
  msg.textContent = await r.text();
};
async function doReboot(){
  await fetch('/api/reboot',{method:'POST'});
  msg.textContent = 'Rebooting ESP32... reconnect WiFi in ~5 seconds.';
}
loadCfg(); pollStatus(); setInterval(pollStatus, 1000);
</script>
</body>
</html>
)rawliteral";

static String json_escape(const char *s) {
  String out;
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') out += '\\';
    out += *s;
  }
  return out;
}

static bool is_valid_uart_pin(uint8_t pin, bool is_tx) {
  if (pin > 39) return false;
  if (pin >= 6 && pin <= 11) return false; /* SPI Flash pins */
  if (is_tx && pin >= 34) return false;    /* Input-only pins */
  return true;
}

static void setup_web_server() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/api/config", HTTP_GET, []() {
    String json = "{";
    json += "\"ssid\":\"" + json_escape(cfg.ssid) + "\",";
    json += "\"pass\":\"" + json_escape(cfg.password) + "\",";
    json += "\"chan\":" + String(cfg.channel) + ",";
    json += "\"port\":" + String(cfg.udp_port) + ",";
    json += "\"baud\":" + String(cfg.baudrate) + ",";
    json += "\"rx\":" + String(cfg.rx_pin) + ",";
    json += "\"tx\":" + String(cfg.tx_pin) + "}";
    server.send(200, "application/json", json);
  });

  server.on("/api/status", HTTP_GET, []() {
    String json = "{";
    json += "\"mav_ok_sec\":" + String(mav_ok_sec) + ",";
    json += "\"mav_ok_total\":" + String(mav_ok_total) + ",";
    json += "\"crc_err\":" + String(mav_crc_err) + ",";
    json += "\"roll\":" + String(att_r, 1) + ",";
    json += "\"pitch\":" + String(att_p, 1) + ",";
    json += "\"yaw\":" + String(att_y, 1) + ",";
    json += "\"alt\":" + String(hud_alt, 2) + ",";
    json += "\"thr\":" + String(hud_thr) + ",";
    json += "\"batt_mv\":" + String(batt_mv) + ",";
    json += "\"batt_pct\":" + String(batt_pct) + ",";
    json += "\"udp_tx\":" + String(udp_tx_bytes) + ",";
    json += "\"udp_rx\":" + String(udp_rx_bytes) + ",";
    json += "\"sta\":" + String(WiFi.softAPgetStationNum()) + ",";
    json += "\"baud\":" + String(link_baud) + ",";
    json += "\"fixed\":" + String(cfg.baudrate ? "true" : "false") + ",";
    json += "\"locked\":" + String(baud_locked ? "true" : "false") + ",";
    json += "\"baud_switches\":" + String(baud_switches) + "}";
    server.send(200, "application/json", json);
  });

  server.on("/api/save", HTTP_POST, []() {
    if (server.hasArg("ssid")) strlcpy(cfg.ssid, server.arg("ssid").c_str(), sizeof(cfg.ssid));
    if (server.hasArg("pass") && server.arg("pass").length() >= 8) {
      strlcpy(cfg.password, server.arg("pass").c_str(), sizeof(cfg.password));
    }
    if (server.hasArg("chan")) cfg.channel = (uint8_t)constrain(server.arg("chan").toInt(), 1, 13);
    if (server.hasArg("port")) cfg.udp_port = (uint16_t)constrain(server.arg("port").toInt(), 1024, 65535);
    if (server.hasArg("baud")) {
      uint32_t b = (uint32_t)server.arg("baud").toInt();
      cfg.baudrate = (b == 0 || b == 57600 || b == 115200 || b == 230400 || b == 921600) ? b : 0;
    }
    if (server.hasArg("rx")) {
      uint8_t p = (uint8_t)constrain(server.arg("rx").toInt(), 0, 39);
      if (is_valid_uart_pin(p, false)) cfg.rx_pin = p;
    }
    if (server.hasArg("tx")) {
      uint8_t p = (uint8_t)constrain(server.arg("tx").toInt(), 0, 39);
      if (is_valid_uart_pin(p, true)) cfg.tx_pin = p;
    }
    save_config();
    server.send(200, "text/plain", "Saved to NVS! Click Reboot ESP32 to apply changes.");
  });

  server.on("/api/reboot", HTTP_POST, []() {
    server.send(200, "text/plain", "Rebooting...");
    delay(250);
    ESP.restart();
  });

  server.begin();
}

void setup() {
  delay(300); /* Allow 3.3V LDO & USB power to stabilize before WiFi RF init */
  Serial.begin(115200);
  load_config();

  Serial2.setRxBufferSize(4096);   /* must precede begin(); ~44 ms of 921600 data absorbs WiFi/web latency */
  link_baud = cfg.baudrate ? cfg.baudrate : TELEM1_LINK_BAUD;
  Serial2.begin(link_baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);
  baud_try_start_ms = millis();

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  IPAddress ap_ip(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(ap_ip, ap_ip, subnet);
  if (!WiFi.softAP(cfg.ssid, cfg.password, cfg.channel, 0, 4)) {
    delay(500);
    WiFi.softAP(cfg.ssid, cfg.password, cfg.channel, 0, 4);
  }

  udp.begin(cfg.udp_port);
  setup_web_server();

  Serial.println("============================================================");
  Serial.printf(" WiFi AP: %s | Pass: %s | IP: 192.168.4.1\n", cfg.ssid, cfg.password);
  Serial.printf(" UDP MAVLink Port: %u | UART2 RX:%u TX:%u @ %lu bps (%s)\n",
                cfg.udp_port, cfg.rx_pin, cfg.tx_pin, (unsigned long)link_baud,
                cfg.baudrate ? "fixed" : "auto");
  Serial.println("============================================================");
  last_stat_ms = millis();
}

void loop() {
  server.handleClient();

  // 1. UART2 -> UDP (batch up to 200 bytes or 8ms idle for low latency)
  while (Serial2.available() > 0) {
    uint8_t b = (uint8_t)Serial2.read();
    uart_rx_bytes++;
    parse_mav_byte(b);
    uart_buf[uart_buf_len++] = b;
    last_uart_byte_ms = millis();
    if (uart_buf_len >= 200) {
      flush_uart_to_udp();
    }
  }
  if (uart_buf_len > 0 && (millis() - last_uart_byte_ms) >= 8) {
    flush_uart_to_udp();
  }

  // 2. UDP -> UART2 (register active GCS endpoint and forward MAVLink commands)
  int pkt_size = udp.parsePacket();
  if (pkt_size > 0) {
    IPAddress rip = udp.remoteIP();
    uint16_t rport = udp.remotePort();
    uint32_t now = millis();
    int slot = -1;
    for (int i = 0; i < 4; i++) {
      if (clients[i].ip == rip && clients[i].port == rport) { slot = i; break; }
      if (slot == -1 && (clients[i].port == 0 || (now - clients[i].last_seen_ms) >= 10000)) slot = i;
    }
    if (slot != -1) {
      clients[slot].ip = rip;
      clients[slot].port = rport;
      clients[slot].last_seen_ms = now;
    }

    uint8_t rx_pkt[288];
    int n = udp.read(rx_pkt, sizeof(rx_pkt));
    if (n > 0) {
      udp_rx_bytes += (uint32_t)n;
      Serial2.write(rx_pkt, (size_t)n);
    }
  }

  // 3. Auto-baud supervision (no-op when a fixed speed is configured)
  service_autobaud();

  // 4. 1-second stats roll-over
  uint32_t now = millis();
  if (now - last_stat_ms >= 1000) {
    last_stat_ms = now;
    mav_ok_sec = mav_ok_cur;
    mav_ok_cur = 0;
  }
}
