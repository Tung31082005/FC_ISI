/**
 * @file    main.cpp
 * @brief   ESP32S Telemetry Bridge for Pixhawk 2.4.8 TELEM1 (USART2 @ 57600 8N1)
 *          - WiFi AP + MAVLink UDP 14550 (QGroundControl)
 *          - Bluetooth SPP passthrough
 *          - Built-in Web Ground Station (live attitude, altitude, RC, motors,
 *            link diagnostics, PID/parameter hot-tuning, save to FRAM, disarm)
 *
 * Wiring (ESP32S <-> Pixhawk TELEM1, 6-pin DF13/JST-GH):
 *   - Pixhawk pin 2  TX (PD5, out) ---> ESP32 GPIO 16 (RX2)
 *   - Pixhawk pin 3  RX (PD6, in ) <--- ESP32 GPIO 17 (TX2)
 *   - Pixhawk pin 6  GND           ---- ESP32 GND     (common ground is mandatory)
 *   - Pixhawk pin 1  +5V           ---> ESP32 VIN/5V  (optional, only if not USB powered)
 *   TX must go to RX (crossed). Both sides are 3.3 V logic.
 *
 * Diagnostics shown on the Web UI "Link" card:
 *   rx_bytes == 0               -> nothing arrives: wiring (TX/RX swapped, no GND) or FC not running
 *   rx_bytes > 0, frames == 0   -> bytes arrive but no valid MAVLink: baud mismatch (must be 57600)
 *   crc_errors growing fast     -> noise / wrong baud / long unshielded wires
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <BluetoothSerial.h>
#include <math.h>
#include <string.h>

/* ---------------- Hardware / network configuration ---------------- */
static const int      PIXHAWK_RX_PIN = 16;
static const int      PIXHAWK_TX_PIN = 17;
static const uint32_t PIXHAWK_BAUD   = 57600;   /* must match TELEM1_BAUDRATE in firmware */

static const char    *WIFI_SSID     = "FC_ISI_Telem";
static const char    *WIFI_PASS     = "fcisitelem";
static const uint16_t MAV_UDP_PORT  = 14550;
static const char    *BT_NAME       = "FC_ISI_BT";

static const uint8_t  GCS_SYSID  = 255;
static const uint8_t  GCS_COMPID = 190;
static const uint8_t  FC_SYSID   = 1;
static const uint8_t  FC_COMPID  = 1;

static WiFiUDP udp;
static WebServer server(80);
static BluetoothSerial SerialBT;

static IPAddress gcsIp(192, 168, 4, 255);
static uint16_t  gcsPort  = MAV_UDP_PORT;
static bool      gcsKnown = false;

/* ---------------- Live telemetry snapshot ---------------- */
struct LiveTelem {
  float roll = 0, pitch = 0, yaw = 0;           /* deg */
  float p = 0, q = 0, r = 0;                    /* deg/s */
  float tr = 0, tp = 0, ty = 0;                 /* target deg */
  float thrust = 0;                             /* 0..1 collective */
  float alt = 0, climb = 0;                     /* m, m/s */
  int16_t heading = 0;
  uint16_t thr_pct = 0;
  float ax = 0, ay = 0, az = 0;                 /* g */
  float press = 0, btemp = 0;
  uint16_t rc[8] = {0};
  uint8_t rssi = 0;
  uint16_t motor[4] = {0};
  bool armed = false;
  uint32_t mode = 0;
  uint8_t sys_state = 0;
  float vbat = 0, ibat = -1;
  int8_t batt_pct = -1;
  uint32_t sens_present = 0, sens_health = 0;
  uint16_t fc_rx_crc_err = 0;
  int16_t last_ack_cmd = -1;
  int16_t last_ack_res = -1;
};
static LiveTelem telem;

/* ---------------- Link diagnostics ---------------- */
struct LinkStats {
  uint32_t rx_bytes = 0;
  uint32_t rx_frames = 0;
  uint32_t crc_errors = 0;
  uint32_t unknown_msgs = 0;
  uint32_t tx_frames = 0;
  uint32_t last_frame_ms = 0;
  uint32_t last_hb_ms = 0;
  uint32_t last_byte_ms = 0;
  uint32_t seq_lost = 0;
  int16_t  last_seq = -1;
  uint32_t udp_rx = 0;
  /* per-second rates */
  uint32_t win_start_ms = 0, win_frames = 0, win_bytes = 0;
  float    frame_rate = 0, byte_rate = 0;
};
static LinkStats linkStat;

/* ---------------- Parameter cache ---------------- */
static const int MAX_PARAMS = 64;
struct PidParam {
  char name[17];
  float value;
  bool valid;
  uint32_t updated_ms;
};
static PidParam params[MAX_PARAMS];
static uint16_t paramTotal = 0;
static uint32_t lastParamRxMs = 0;
static uint32_t lastParamReqMs = 0;
static bool     paramListWanted = true;

static uint8_t mavSeq = 0;

/* ---------------- MAVLink helpers ---------------- */
static inline uint16_t crcAccum(uint8_t data, uint16_t crc) {
  uint8_t tmp = data ^ (uint8_t)(crc & 0xFFU);
  tmp ^= (uint8_t)(tmp << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

/** CRC_EXTRA for every message the Pixhawk firmware sends (common.xml). -1 = unknown. */
static int crcExtraFor(uint32_t msgid) {
  switch (msgid) {
    case 0:  return 50;   /* HEARTBEAT */
    case 1:  return 124;  /* SYS_STATUS */
    case 22: return 220;  /* PARAM_VALUE */
    case 27: return 144;  /* RAW_IMU */
    case 29: return 115;  /* SCALED_PRESSURE */
    case 30: return 39;   /* ATTITUDE */
    case 36: return 222;  /* SERVO_OUTPUT_RAW */
    case 65: return 118;  /* RC_CHANNELS */
    case 74: return 20;   /* VFR_HUD */
    case 77: return 143;  /* COMMAND_ACK */
    case 83: return 22;   /* ATTITUDE_TARGET */
    default: return -1;
  }
}

/** Sends a MAVLink v2 frame to the Pixhawk (as GCS 255/190). */
static void sendMavlinkToPixhawk(uint32_t msgid, const uint8_t *payload, uint8_t len, uint8_t crcExtra) {
  uint8_t pkt[280];
  while (len > 1 && payload[len - 1] == 0) len--;   /* MAVLink v2 zero-trimming */
  pkt[0] = 0xFD;
  pkt[1] = len;
  pkt[2] = 0;
  pkt[3] = 0;
  pkt[4] = mavSeq++;
  pkt[5] = GCS_SYSID;
  pkt[6] = GCS_COMPID;
  pkt[7] = (uint8_t)(msgid & 0xFFU);
  pkt[8] = (uint8_t)((msgid >> 8) & 0xFFU);
  pkt[9] = (uint8_t)((msgid >> 16) & 0xFFU);
  memcpy(&pkt[10], payload, len);
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 1; i < (uint16_t)(10 + len); i++) crc = crcAccum(pkt[i], crc);
  crc = crcAccum(crcExtra, crc);
  pkt[10 + len] = (uint8_t)(crc & 0xFFU);
  pkt[11 + len] = (uint8_t)(crc >> 8);
  Serial2.write(pkt, 12 + len);
  linkStat.tx_frames++;
}

static void requestParamList() {
  uint8_t p[2] = {FC_SYSID, FC_COMPID};
  sendMavlinkToPixhawk(21U, p, sizeof(p), 159U);    /* PARAM_REQUEST_LIST */
  lastParamReqMs = millis();
}

static void requestParamIndex(uint16_t idx) {
  uint8_t p[20];
  memset(p, 0, sizeof(p));
  int16_t i = (int16_t)idx;
  memcpy(&p[0], &i, 2);
  p[2] = FC_SYSID;
  p[3] = FC_COMPID;
  sendMavlinkToPixhawk(20U, p, sizeof(p), 214U);    /* PARAM_REQUEST_READ */
}

static void sendParamSet(const char *name, float value) {
  uint8_t p[23];
  memset(p, 0, sizeof(p));
  memcpy(&p[0], &value, 4);
  p[4] = FC_SYSID;
  p[5] = FC_COMPID;
  strncpy((char *)&p[6], name, 16);
  p[22] = 9;                                         /* MAV_PARAM_TYPE_REAL32 */
  sendMavlinkToPixhawk(23U, p, sizeof(p), 168U);
}

static void sendCommandLong(uint16_t cmd, float p1) {
  uint8_t p[33];
  memset(p, 0, sizeof(p));
  memcpy(&p[0], &p1, 4);
  memcpy(&p[28], &cmd, 2);
  p[30] = FC_SYSID;
  p[31] = FC_COMPID;
  sendMavlinkToPixhawk(76U, p, sizeof(p), 152U);    /* COMMAND_LONG */
}

/* ---------------- Decoding ---------------- */
static float rd_f(const uint8_t *p, int off) { float v; memcpy(&v, p + off, 4); return v; }
static uint16_t rd_u16(const uint8_t *p, int off) { uint16_t v; memcpy(&v, p + off, 2); return v; }
static int16_t rd_i16(const uint8_t *p, int off) { int16_t v; memcpy(&v, p + off, 2); return v; }
static uint32_t rd_u32(const uint8_t *p, int off) { uint32_t v; memcpy(&v, p + off, 4); return v; }

static const float R2D = 57.2957795f;

static void decodeMessage(uint32_t msgid, const uint8_t *p /* zero-padded to 255 */) {
  switch (msgid) {
    case 0:   /* HEARTBEAT */
      telem.mode = rd_u32(p, 0);
      telem.armed = (p[6] & 128U) != 0;
      telem.sys_state = p[7];
      linkStat.last_hb_ms = millis();
      break;
    case 1:   /* SYS_STATUS */
      telem.sens_present = rd_u32(p, 0);
      telem.sens_health  = rd_u32(p, 8);
      { uint16_t mv = rd_u16(p, 14); telem.vbat = (mv == 0xFFFF) ? 0.0f : mv / 1000.0f; }
      { int16_t ca = rd_i16(p, 16); telem.ibat = (ca < 0) ? -1.0f : ca / 100.0f; }
      telem.fc_rx_crc_err = rd_u16(p, 18);
      telem.batt_pct = (int8_t)p[30];
      break;
    case 22: { /* PARAM_VALUE */
      uint16_t count = rd_u16(p, 4);
      uint16_t idx = rd_u16(p, 6);
      if (count > 0 && count <= MAX_PARAMS) paramTotal = count;
      if (idx < MAX_PARAMS) {
        memcpy(params[idx].name, p + 8, 16);
        params[idx].name[16] = '\0';
        params[idx].value = rd_f(p, 0);
        params[idx].valid = true;
        params[idx].updated_ms = millis();
      }
      lastParamRxMs = millis();
      break;
    }
    case 27:  /* RAW_IMU (mg) */
      telem.ax = rd_i16(p, 8) / 1000.0f;
      telem.ay = rd_i16(p, 10) / 1000.0f;
      telem.az = rd_i16(p, 12) / 1000.0f;
      break;
    case 29:  /* SCALED_PRESSURE */
      telem.press = rd_f(p, 4);
      telem.btemp = rd_i16(p, 12) / 100.0f;
      break;
    case 30:  /* ATTITUDE */
      telem.roll  = rd_f(p, 4) * R2D;
      telem.pitch = rd_f(p, 8) * R2D;
      telem.yaw   = rd_f(p, 12) * R2D;
      telem.p = rd_f(p, 16) * R2D;
      telem.q = rd_f(p, 20) * R2D;
      telem.r = rd_f(p, 24) * R2D;
      break;
    case 36:  /* SERVO_OUTPUT_RAW */
      for (int i = 0; i < 4; i++) telem.motor[i] = rd_u16(p, 4 + i * 2);
      break;
    case 65:  /* RC_CHANNELS */
      for (int i = 0; i < 8; i++) {
        uint16_t v = rd_u16(p, 4 + i * 2);
        telem.rc[i] = (v == 0xFFFF) ? 0 : v;
      }
      telem.rssi = p[41];
      break;
    case 74:  /* VFR_HUD */
      telem.alt = rd_f(p, 8);
      telem.climb = rd_f(p, 12);
      telem.heading = rd_i16(p, 16);
      telem.thr_pct = rd_u16(p, 18);
      break;
    case 77:  /* COMMAND_ACK */
      telem.last_ack_cmd = (int16_t)rd_u16(p, 0);
      telem.last_ack_res = p[2];
      break;
    case 83: { /* ATTITUDE_TARGET */
      float q0 = rd_f(p, 4), q1 = rd_f(p, 8), q2 = rd_f(p, 12), q3 = rd_f(p, 16);
      telem.tr = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * R2D;
      float sinp = 2.0f * (q0 * q2 - q3 * q1);
      telem.tp = (fabsf(sinp) >= 1.0f ? copysignf(1.5707963f, sinp) : asinf(sinp)) * R2D;
      telem.ty = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * R2D;
      telem.thrust = rd_f(p, 32);
      break;
    }
    default:
      break;
  }
}

/* ---------------- Robust MAVLink v2 parser (CRC checked, self re-syncing) ---------------- */
static uint8_t  frame[280];
static uint16_t fIdx = 0;
static uint16_t fTotal = 0;

static void forwardFrame(const uint8_t *buf, uint16_t len) {
  udp.beginPacket(gcsKnown ? gcsIp : IPAddress(192, 168, 4, 255), gcsPort);
  udp.write(buf, len);
  udp.endPacket();
  if (SerialBT.hasClient()) SerialBT.write(buf, len);
}

static void handleCompleteFrame() {
  uint8_t len = frame[1];
  uint32_t msgid = (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16);
  int extra = crcExtraFor(msgid);

  if (extra >= 0) {
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 1; i < (uint16_t)(10 + len); i++) crc = crcAccum(frame[i], crc);
    crc = crcAccum((uint8_t)extra, crc);
    uint16_t rx = (uint16_t)frame[10 + len] | ((uint16_t)frame[11 + len] << 8);
    if (crc != rx) {
      linkStat.crc_errors++;
      return;   /* caller re-scans for the next 0xFD */
    }
    uint8_t payload[255];
    memset(payload, 0, sizeof(payload));
    memcpy(payload, &frame[10], len);
    decodeMessage(msgid, payload);
  } else {
    linkStat.unknown_msgs++;
  }

  /* sequence loss counter (from autopilot only) */
  if (frame[5] == FC_SYSID) {
    if (linkStat.last_seq >= 0) {
      uint8_t expect = (uint8_t)(linkStat.last_seq + 1);
      linkStat.seq_lost += (uint8_t)(frame[4] - expect);
    }
    linkStat.last_seq = frame[4];
  }

  linkStat.rx_frames++;
  linkStat.win_frames++;
  linkStat.last_frame_ms = millis();
  forwardFrame(frame, fTotal);
}

static void processPixhawkByte(uint8_t b);

/** On CRC failure, re-feed the bytes after the bad STX so a real frame start is not lost. */
static void resyncFrom(uint16_t start) {
  uint8_t tmp[280];
  uint16_t n = fIdx - start;
  memcpy(tmp, &frame[start], n);
  fIdx = 0;
  fTotal = 0;
  for (uint16_t i = 0; i < n; i++) processPixhawkByte(tmp[i]);
}

static void processPixhawkByte(uint8_t b) {
  if (fIdx == 0) {
    if (b != 0xFD) return;            /* hunt for MAVLink v2 STX */
    frame[fIdx++] = b;
    return;
  }
  frame[fIdx++] = b;
  if (fIdx == 3) {
    /* incompat_flags: bit0 = signed frame (+13 byte signature) */
    fTotal = (uint16_t)frame[1] + 12U + ((b & 0x01U) ? 13U : 0U);
    if (b & 0xFEU) { resyncFrom(1); return; }   /* unknown incompat flag -> not a frame */
  }
  if (fIdx >= 3 && fIdx == fTotal) {
    uint32_t crcErrBefore = linkStat.crc_errors;
    handleCompleteFrame();
    if (linkStat.crc_errors != crcErrBefore) {
      resyncFrom(1);
    } else {
      fIdx = 0;
      fTotal = 0;
    }
  } else if (fIdx >= sizeof(frame)) {
    resyncFrom(1);
  }
}

/* ---------------- Web dashboard ---------------- */
static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>FC_ISI Ground Station</title>
<style>
:root{--bg:#0b1020;--card:#131a2e;--line:#243150;--txt:#e6ecff;--mut:#8a97b8;--acc:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--bad:#ef4444;--tgt:#f472b6}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:14px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{position:sticky;top:0;z-index:5;display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:10px 14px;background:#0e1428ee;border-bottom:1px solid var(--line);backdrop-filter:blur(6px)}
header b{font-size:15px;margin-right:auto;letter-spacing:.3px}
.pill{padding:3px 10px;border-radius:999px;font-weight:600;font-size:12px;background:#1e293b;color:var(--mut);border:1px solid var(--line)}
.pill.ok{background:#052e1a;color:#4ade80;border-color:#14532d}.pill.warn{background:#2d1f04;color:#fbbf24;border-color:#78350f}.pill.bad{background:#2d0a0a;color:#f87171;border-color:#7f1d1d}
main{display:grid;gap:12px;padding:12px;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));max-width:1400px;margin:auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px;min-width:0}
.card h2{flex-wrap:wrap;margin:0 0 10px;font-size:13px;text-transform:uppercase;letter-spacing:.8px;color:var(--acc);display:flex;align-items:center;gap:8px}
.card h2 .sp{margin-left:auto}
.row{display:flex;gap:12px;align-items:center;flex-wrap:wrap}
canvas{display:block;width:100%;border-radius:10px;background:#0a0f1e}
.kv{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px}
.kv div{background:#0d1428;border:1px solid var(--line);border-radius:8px;padding:6px 8px}
.kv small{display:block;color:var(--mut);font-size:11px}.kv span{font-weight:700;font-size:16px;font-variant-numeric:tabular-nums}
.kv em{font-style:normal;color:var(--tgt);font-size:12px;margin-left:4px}
.bars{display:grid;gap:6px}.bar{display:grid;grid-template-columns:44px 1fr 52px;gap:8px;align-items:center;font-size:12px}
.bar i{display:block;height:10px;border-radius:6px;background:#0d1428;border:1px solid var(--line);overflow:hidden}
.bar i b{display:block;height:100%;background:linear-gradient(90deg,#0ea5e9,#38bdf8);width:0}
.bar span{text-align:right;font-variant-numeric:tabular-nums;color:var(--mut)}
.big{font-size:30px;font-weight:800;font-variant-numeric:tabular-nums}
.vthr{width:26px;height:120px;border-radius:8px;background:#0d1428;border:1px solid var(--line);position:relative;overflow:hidden}
.vthr b{position:absolute;bottom:0;left:0;right:0;background:linear-gradient(0deg,#16a34a,#4ade80)}
.vthr i{position:absolute;left:0;right:0;height:2px;background:var(--tgt)}
table{width:100%;border-collapse:collapse;font-size:13px}th,td{padding:6px 4px;border-bottom:1px solid var(--line);text-align:left}
th{color:var(--mut);font-weight:600;font-size:11px;text-transform:uppercase}
td.n{font-family:ui-monospace,Consolas,monospace;font-size:12px}
input{width:100%;max-width:110px;background:#0a0f1e;color:var(--txt);border:1px solid #33456e;border-radius:6px;padding:5px 7px;font:inherit}
input.dirty{border-color:var(--warn)}input.okf{border-color:var(--ok)}
button{background:#0369a1;color:#fff;border:0;border-radius:7px;padding:6px 12px;font-weight:600;cursor:pointer;font:inherit}
button:hover{filter:brightness(1.15)}button.sec{background:#1e293b;border:1px solid var(--line)}button.danger{background:#b91c1c}
.tabs{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px}.tabs button{background:#1e293b;border:1px solid var(--line);padding:4px 10px;font-size:12px}
.tabs button.on{background:#0369a1;border-color:#0369a1}
.diag{display:grid;grid-template-columns:1fr 1fr;gap:4px 14px;font-size:13px}.diag span{color:var(--mut)}.diag b{text-align:right;font-variant-numeric:tabular-nums}
.hint{margin-top:8px;padding:8px 10px;border-radius:8px;font-size:12.5px;background:#0d1428;border:1px solid var(--line);color:var(--mut)}
.hint.bad{border-color:#7f1d1d;color:#fecaca;background:#1f0b0b}.hint.warn{border-color:#78350f;color:#fde68a;background:#1f1606}
.full{grid-column:1/-1}
#toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);background:#1e293b;border:1px solid var(--line);padding:8px 14px;border-radius:8px;opacity:0;transition:.25s;pointer-events:none}
#toast.show{opacity:1}
.legend{display:flex;gap:12px;font-size:12px;color:var(--mut)}.legend i{display:inline-block;width:12px;height:3px;margin-right:4px;vertical-align:middle}
</style></head><body>
<header><b>FC_ISI &middot; Ground Station</b>
<span id="lk" class="pill">LINK ?</span><span id="arm" class="pill">DISARMED</span><span id="md" class="pill">MODE</span><span id="bt" class="pill">BATT</span>
<button class="danger" onclick="disarm()">DISARM</button></header>
<main>
<section class="card"><h2>Attitude <span class="sp legend"><span><i style="background:#fff"></i>thực tế</span><span><i style="background:var(--tgt)"></i>mục tiêu</span></span></h2>
<canvas id="hz" height="220"></canvas>
<div class="kv"><div><small>Roll</small><span id="r">0.0</span><em id="tr"></em></div><div><small>Pitch</small><span id="p">0.0</span><em id="tp"></em></div><div><small>Yaw</small><span id="y">0</span><em id="ty"></em></div></div>
</section>
<section class="card"><h2>Độ cao &amp; Ga</h2>
<div class="row"><div style="flex:1"><small style="color:var(--mut)">Độ cao (m)</small><div class="big" id="alt">0.00</div>
<small style="color:var(--mut)">Tốc độ leo (m/s)</small><div class="big" id="vz" style="font-size:22px">0.00</div>
<small style="color:var(--mut)">Áp suất / nhiệt</small><div id="pr" style="font-weight:600">-</div></div>
<div style="text-align:center"><div class="vthr"><b id="thrb"></b><i id="hovl"></i></div><small style="color:var(--mut)">Ga <span id="thr">0</span>%</small></div></div>
<canvas id="ac" height="90" style="margin-top:10px"></canvas></section>
<section class="card"><h2>Biểu đồ Roll / Pitch (10 s)</h2><canvas id="ch" height="200"></canvas>
<div class="legend" style="margin-top:6px"><span><i style="background:#38bdf8"></i>Roll</span><span><i style="background:#f59e0b"></i>Pitch</span><span><i style="background:var(--tgt)"></i>Mục tiêu</span></div></section>
<section class="card"><h2>Motor <span style="text-transform:none">(µs)</span></h2><div class="bars" id="mot"></div><h2 style="margin-top:14px">RC <span style="text-transform:none">(µs)</span> <span class="sp" id="rssi" style="color:var(--mut);font-size:11px"></span></h2><div class="bars" id="rcb"></div></section>
<section class="card"><h2>Kết nối Pixhawk &harr; ESP32</h2><div class="diag" id="dg"></div><div id="hint" class="hint"></div></section>
<section class="card full"><h2>Tham số / PID <span class="sp" id="pc" style="color:var(--mut);font-size:11px"></span>
<button class="sec" onclick="reqParams()">Tải lại</button><button onclick="saveFram()">Lưu FRAM</button></h2>
<div class="tabs" id="tabs"></div><input id="q" placeholder="Tìm tham số..." style="max-width:260px;margin-bottom:8px" oninput="renderParams()">
<table><thead><tr><th>Tên</th><th>Giá trị</th><th></th></tr></thead><tbody id="pt"></tbody></table></section>
</main><div id="toast"></div>
<script>
const $=id=>document.getElementById(id),MODES=['STABILIZE','ALT_HOLD','ACRO'];
const GROUPS=[['Rate PID',/^MC_(RR|PR|YR)_/],['Góc',/^MC_(ROLL|PITCH|YAW)_P|^MC_MAX_ANG/],['Giữ độ cao',/^MPC_/],['Trim/Calib',/^(SENS_|CAL_)/],['RC/Chế độ',/^(RC_|FLT_)/],['An toàn',/^(BAT_|CBRK_)/]];
let S={},P=[],grp='Rate PID',hist=[],altH=[],edits={};
function toast(t){const e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(e._t);e._t=setTimeout(()=>e.classList.remove('show'),1800)}
function fit(c){const r=window.devicePixelRatio||1,w=c.clientWidth,h=c.height/(c._r||1);if(c.width!==Math.round(w*r)){c._r=r;c.width=w*r;c.height=h*r;c.style.height=h+'px'}const x=c.getContext('2d');x.setTransform(r,0,0,r,0,0);return[x,w,h]}
function horizon(){const c=$('hz');const[x,w,h]=fit(c);const cx=w/2,cy=h/2,ppd=h/60;
x.save();x.translate(cx,cy);x.rotate(-S.r*Math.PI/180);const off=S.p*ppd;
x.fillStyle='#1d4ed8';x.fillRect(-w,-2*h+off,2*w,2*h);x.fillStyle='#78350f';x.fillRect(-w,off,2*w,2*h);
x.strokeStyle='#fff';x.lineWidth=2;x.beginPath();x.moveTo(-w,off);x.lineTo(w,off);x.stroke();
x.lineWidth=1;x.font='10px system-ui';x.fillStyle='#fff';for(let d=-30;d<=30;d+=10){if(!d)continue;const yy=off-d*ppd;x.beginPath();x.moveTo(-28,yy);x.lineTo(28,yy);x.stroke();x.fillText(d,32,yy+3)}
x.restore();
x.save();x.translate(cx,cy);x.rotate(-S.tr*Math.PI/180);x.strokeStyle='#f472b6';x.lineWidth=2;x.setLineDash([6,4]);const to=S.tp*ppd;x.beginPath();x.moveTo(-70,to);x.lineTo(70,to);x.stroke();x.restore();
x.strokeStyle='#facc15';x.lineWidth=3;x.beginPath();x.moveTo(cx-60,cy);x.lineTo(cx-18,cy);x.lineTo(cx-8,cy+8);x.moveTo(cx+60,cy);x.lineTo(cx+18,cy);x.lineTo(cx+8,cy+8);x.stroke();
x.fillStyle='#0a0f1ecc';x.fillRect(cx-34,6,68,20);x.fillStyle='#fff';x.font='bold 13px system-ui';x.textAlign='center';x.fillText(String(Math.round((S.y+360)%360)).padStart(3,'0')+'°',cx,21);x.textAlign='left'}
function chart(){const c=$('ch');const[x,w,h]=fit(c);x.fillStyle='#0a0f1e';x.fillRect(0,0,w,h);const sc=h/2/45;
x.strokeStyle='#243150';x.lineWidth=1;[-30,-15,0,15,30].forEach(d=>{const y=h/2-d*sc;x.beginPath();x.moveTo(0,y);x.lineTo(w,y);x.stroke();x.fillStyle='#8a97b8';x.font='10px system-ui';x.fillText(d+'°',2,y-2)});
const n=hist.length;if(n<2)return;const dx=w/100;
const ln=(k,col,dash)=>{x.strokeStyle=col;x.setLineDash(dash||[]);x.lineWidth=1.6;x.beginPath();hist.forEach((v,i)=>{const X=w-(n-1-i)*dx,Y=h/2-v[k]*sc;i?x.lineTo(X,Y):x.moveTo(X,Y)});x.stroke();x.setLineDash([])};
ln('tr','#f472b680',[4,3]);ln('tp','#f472b680',[2,3]);ln('r','#38bdf8');ln('p','#f59e0b')}
function altChart(){const c=$('ac');const[x,w,h]=fit(c);x.fillStyle='#0a0f1e';x.fillRect(0,0,w,h);const n=altH.length;if(n<2)return;
let mn=Math.min(...altH),mx=Math.max(...altH);if(mx-mn<1){const m=(mx+mn)/2;mn=m-.5;mx=m+.5}
x.strokeStyle='#4ade80';x.lineWidth=1.6;x.beginPath();altH.forEach((v,i)=>{const X=w-(n-1-i)*(w/100),Y=h-4-(v-mn)/(mx-mn)*(h-8);i?x.lineTo(X,Y):x.moveTo(X,Y)});x.stroke();
x.fillStyle='#8a97b8';x.font='10px system-ui';x.fillText(mx.toFixed(1)+' m',4,11);x.fillText(mn.toFixed(1)+' m',4,h-3)}
function bars(id,vals,lo,hi,labels){const e=$(id);if(e.children.length!==vals.length){e.innerHTML=vals.map((_,i)=>`<div class="bar"><small>${labels[i]}</small><i><b></b></i><span></span></div>`).join('')}
vals.forEach((v,i)=>{const r=e.children[i];r.querySelector('b').style.width=(v?Math.max(0,Math.min(100,(v-lo)/(hi-lo)*100)):0)+'%';r.querySelector('span').textContent=v||'-'})}
function setPill(id,txt,cls){const e=$(id);e.textContent=txt;e.className='pill '+(cls||'')}
function fmt(v,d){return (v>=0?'+':'')+v.toFixed(d)}
function upd(){fetch('/api/state').then(r=>r.json()).then(d=>{S=d;
$('r').textContent=fmt(d.r,1)+'°';$('p').textContent=fmt(d.p,1)+'°';$('y').textContent=Math.round((d.y+360)%360)+'°';
$('tr').textContent='→'+fmt(d.tr,1);$('tp').textContent='→'+fmt(d.tp,1);$('ty').textContent='→'+Math.round((d.ty+360)%360);
$('alt').textContent=d.alt.toFixed(2);$('vz').textContent=fmt(d.vz,2);$('pr').textContent=d.press?d.press.toFixed(1)+' hPa / '+d.bt.toFixed(1)+'°C':'-';
const th=Math.round(d.th*100);$('thr').textContent=th;$('thrb').style.height=th+'%';const hv=(P.find(x=>x&&x.n==='MPC_THR_HOVER')||{}).v;$('hovl').style.bottom=(hv?hv*100:-5)+'%';
bars('mot',d.mot,1000,2000,['M1','M2','M3','M4']);bars('rcb',d.rc,1000,2000,['Roll','Pitch','Thr','Yaw','CH5','CH6','CH7','CH8']);$('rssi').textContent=d.rc[0]?'RSSI '+d.rssi:'Không có RC';
hist.push({r:d.r,p:d.p,tr:d.tr,tp:d.tp});if(hist.length>100)hist.shift();altH.push(d.alt);if(altH.length>100)altH.shift();
const L=d.link,age=L.age;let lk,lc,hint='',hc='';
if(L.bytes===0){lk='KHÔNG CÓ DỮ LIỆU';lc='bad';hc='bad';hint='ESP32 chưa nhận được byte nào từ TELEM1. Kiểm tra: TX Pixhawk → GPIO16, RX Pixhawk ← GPIO17 (đấu chéo), nối chung GND, Pixhawk đã chạy firmware.'}
else if(L.frames===0){lk='SAI BAUD?';lc='bad';hc='bad';hint='Có byte nhưng không có gói MAVLink hợp lệ: baud hai bên phải cùng 57600 (TELEM1_BAUDRATE). CRC lỗi: '+L.crc}
else if(age>2000){lk='MẤT LINK '+(age/1000).toFixed(0)+'s';lc='bad';hc='warn';hint='Đã từng nhận dữ liệu nhưng ngừng >2 s. Kiểm tra nguồn Pixhawk / dây lỏng.'}
else if(L.crc>0&&L.crc*20>L.frames){lk='LINK NHIỄU';lc='warn';hc='warn';hint='Tỉ lệ lỗi CRC cao: dây quá dài/không chống nhiễu, hoặc GND chưa tốt.'}
else{lk='LINK '+L.fps.toFixed(0)+' msg/s';lc='ok';hint='Link ổn định. UDP 14550 cho QGroundControl, Bluetooth "FC_ISI_BT".'}
setPill('lk',lk,lc);$('hint').textContent=hint;$('hint').className='hint '+hc;
setPill('arm',d.armed?'ARMED':'DISARMED',d.armed?'bad':'ok');setPill('md',MODES[d.mode]||('MODE '+d.mode),'');
setPill('bt',d.vb>0?d.vb.toFixed(1)+'V'+(d.bp>=0?' '+d.bp+'%':''):'USB','');
$('dg').innerHTML=[['Byte nhận',L.bytes],['Tốc độ',(L.bps/1000).toFixed(2)+' kB/s'],['Gói hợp lệ',L.frames],['Gói/giây',L.fps.toFixed(1)],['Lỗi CRC',L.crc],['Mất gói (seq)',L.lost],['Gói gửi FC',L.tx],['Lỗi CRC phía FC',d.fccrc],['Gói cuối',age<100000?age+' ms':'-'],['Heartbeat',L.hb<100000?L.hb+' ms':'-'],['UDP vào',L.udp],['Bluetooth',L.bt?'Đã kết nối':'-']].map(a=>`<span>${a[0]}</span><b>${a[1]}</b>`).join('');
}).catch(()=>setPill('lk','ESP32 OFFLINE','bad'));}
function loadParams(){fetch('/api/params').then(r=>r.json()).then(d=>{P=d.p;$('pc').textContent=d.p.filter(x=>x).length+'/'+(d.total||'?')+' tham số';renderParams()})}
function renderParams(){const t=$('tabs');t.innerHTML=GROUPS.concat([['Tất cả',/./]]).map(g=>`<button class="${g[0]===grp?'on':''}" onclick="grp='${g[0]}';renderParams()">${g[0]}</button>`).join('');
const q=$('q').value.trim().toUpperCase(),g=(GROUPS.find(x=>x[0]===grp)||['',/./])[1];
$('pt').innerHTML=P.map((x,i)=>x&&(q?x.n.includes(q):g.test(x.n))?`<tr><td class="n">${x.n}</td><td><input id="v_${i}" value="${edits[x.n]!==undefined?edits[x.n]:+x.v.toFixed(5)}" class="${edits[x.n]!==undefined?'dirty':''}" oninput="edits['${x.n}']=this.value;this.className='dirty'" onkeydown="if(event.key==='Enter')setP(${i})"></td><td><button onclick="setP(${i})">Set</button></td></tr>`:'').join('')||'<tr><td colspan=3 style="color:var(--mut)">Chưa có tham số – bấm "Tải lại".</td></tr>'}
function reqParams(){fetch('/api/req_params').then(()=>{toast('Đang tải tham số...');let k=0;const t=setInterval(()=>{loadParams();if(++k>12)clearInterval(t)},700)})}
function setP(i){const x=P[i],v=$('v_'+i).value;if(isNaN(parseFloat(v))){toast('Giá trị không hợp lệ');return}
fetch(`/api/set?n=${encodeURIComponent(x.n)}&v=${encodeURIComponent(v)}`).then(()=>{delete edits[x.n];setTimeout(()=>{loadParams();const nv=(P[i]||{}).v;toast(x.n+' = '+(nv!==undefined?+nv.toFixed(5):v))},400)})}
function saveFram(){fetch('/api/save').then(()=>toast('Đã gửi lệnh lưu FRAM'))}
function disarm(){if(confirm('Tắt động cơ (DISARM) ngay?'))fetch('/api/disarm').then(()=>toast('Đã gửi DISARM'))}
function frame(){if(S.link){horizon();chart();altChart()}requestAnimationFrame(frame)}
setInterval(upd,100);setInterval(()=>{if(!P.filter(x=>x).length)loadParams()},2000);setTimeout(reqParams,600);requestAnimationFrame(frame);
</script></body></html>
)rawliteral";

static void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handleState() {
  static char json[1100];
  uint32_t now = millis();
  uint32_t age = linkStat.rx_frames ? (now - linkStat.last_frame_ms) : 999999U;
  uint32_t hb  = linkStat.last_hb_ms ? (now - linkStat.last_hb_ms) : 999999U;
  snprintf(json, sizeof(json),
           "{\"r\":%.2f,\"p\":%.2f,\"y\":%.2f,\"tr\":%.2f,\"tp\":%.2f,\"ty\":%.2f,"
           "\"gr\":[%.1f,%.1f,%.1f],\"alt\":%.2f,\"vz\":%.2f,\"hdg\":%d,\"th\":%.3f,"
           "\"acc\":[%.2f,%.2f,%.2f],\"press\":%.2f,\"bt\":%.1f,"
           "\"rc\":[%u,%u,%u,%u,%u,%u,%u,%u],\"rssi\":%u,\"mot\":[%u,%u,%u,%u],"
           "\"armed\":%s,\"mode\":%lu,\"vb\":%.2f,\"ib\":%.2f,\"bp\":%d,"
           "\"sens\":[%lu,%lu],\"fccrc\":%u,\"ack\":[%d,%d],"
           "\"link\":{\"bytes\":%lu,\"frames\":%lu,\"crc\":%lu,\"unk\":%lu,\"lost\":%lu,\"tx\":%lu,"
           "\"age\":%lu,\"hb\":%lu,\"fps\":%.1f,\"bps\":%.0f,\"udp\":%lu,\"bt\":%s}}",
           telem.roll, telem.pitch, telem.yaw, telem.tr, telem.tp, telem.ty,
           telem.p, telem.q, telem.r, telem.alt, telem.climb, (int)telem.heading, telem.thrust,
           telem.ax, telem.ay, telem.az, telem.press, telem.btemp,
           telem.rc[0], telem.rc[1], telem.rc[2], telem.rc[3], telem.rc[4], telem.rc[5], telem.rc[6], telem.rc[7],
           (unsigned)telem.rssi, telem.motor[0], telem.motor[1], telem.motor[2], telem.motor[3],
           telem.armed ? "true" : "false", (unsigned long)telem.mode, telem.vbat, telem.ibat, (int)telem.batt_pct,
           (unsigned long)telem.sens_present, (unsigned long)telem.sens_health, (unsigned)telem.fc_rx_crc_err,
           (int)telem.last_ack_cmd, (int)telem.last_ack_res,
           (unsigned long)linkStat.rx_bytes, (unsigned long)linkStat.rx_frames, (unsigned long)linkStat.crc_errors,
           (unsigned long)linkStat.unknown_msgs, (unsigned long)linkStat.seq_lost, (unsigned long)linkStat.tx_frames,
           (unsigned long)age, (unsigned long)hb, linkStat.frame_rate, linkStat.byte_rate,
           (unsigned long)linkStat.udp_rx, SerialBT.hasClient() ? "true" : "false");
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

static void handleParams() {
  String json;
  json.reserve(2400);
  json = "{\"total\":";
  json += String(paramTotal);
  json += ",\"p\":[";
  int last = -1;
  for (int i = 0; i < MAX_PARAMS; i++) if (params[i].valid) last = i;
  for (int i = 0; i <= last; i++) {
    if (i) json += ",";
    if (params[i].valid) {
      json += "{\"n\":\"";
      json += params[i].name;
      json += "\",\"v\":";
      json += String(params[i].value, 5);
      json += "}";
    } else {
      json += "null";
    }
  }
  json += "]}";
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

static void handleReqParams() {
  paramListWanted = true;
  requestParamList();
  server.send(200, "text/plain", "OK");
}

static void handleSetParam() {
  if (server.hasArg("n") && server.hasArg("v")) {
    String name = server.arg("n");
    float val = server.arg("v").toFloat();
    if (name.length() > 0 && name.length() <= 16 && isfinite(val)) {
      sendParamSet(name.c_str(), val);
      server.send(200, "text/plain", "OK");
      return;
    }
  }
  server.send(400, "text/plain", "bad args");
}

static void handleSave() {
  sendCommandLong(245U, 1.0f);   /* MAV_CMD_PREFLIGHT_STORAGE: write params */
  server.send(200, "text/plain", "OK");
}

static void handleDisarm() {
  sendCommandLong(400U, 0.0f);   /* MAV_CMD_COMPONENT_ARM_DISARM: disarm */
  server.send(200, "text/plain", "OK");
}

/* ---------------- Arduino entry points ---------------- */
void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(4096);
  Serial2.begin(PIXHAWK_BAUD, SERIAL_8N1, PIXHAWK_RX_PIN, PIXHAWK_TX_PIN);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  WiFi.setSleep(false);
  udp.begin(MAV_UDP_PORT);

  SerialBT.begin(BT_NAME);

  server.on("/", handleRoot);
  server.on("/api/state", handleState);
  server.on("/api/params", handleParams);
  server.on("/api/req_params", handleReqParams);
  server.on("/api/set", handleSetParam);
  server.on("/api/save", handleSave);
  server.on("/api/disarm", handleDisarm);
  server.begin();

  Serial.printf("[BRIDGE] AP %s  http://%s  UART2 %lu baud (RX=%d TX=%d)\n",
                WIFI_SSID, WiFi.softAPIP().toString().c_str(),
                (unsigned long)PIXHAWK_BAUD, PIXHAWK_RX_PIN, PIXHAWK_TX_PIN);
  linkStat.win_start_ms = millis();
}

static void serviceParams() {
  uint32_t now = millis();
  if (!paramListWanted) return;
  /* Wait for the link, then (re)request the list; afterwards fetch any missing index */
  if (linkStat.last_hb_ms == 0) return;
  if (paramTotal == 0) {
    if (now - lastParamReqMs > 3000) requestParamList();
    return;
  }
  if (now - lastParamRxMs < 1500) return;  /* list still streaming */
  int missing = -1;
  for (int i = 0; i < paramTotal && i < MAX_PARAMS; i++) {
    if (!params[i].valid) { missing = i; break; }
  }
  if (missing < 0) { paramListWanted = false; return; }
  if (now - lastParamReqMs > 300) {
    requestParamIndex((uint16_t)missing);
    lastParamReqMs = now;
  }
}

void loop() {
  int n = 0;
  while (Serial2.available() && n < 2048) {
    uint8_t b = (uint8_t)Serial2.read();
    linkStat.rx_bytes++;
    linkStat.win_bytes++;
    linkStat.last_byte_ms = millis();
    processPixhawkByte(b);
    n++;
  }

  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    gcsIp = udp.remoteIP();
    gcsPort = udp.remotePort();
    gcsKnown = true;
    uint8_t rxBuf[512];
    int len = udp.read(rxBuf, sizeof(rxBuf));
    if (len > 0) {
      Serial2.write(rxBuf, (size_t)len);
      linkStat.udp_rx++;
    }
  }

  while (SerialBT.available()) {
    Serial2.write((uint8_t)SerialBT.read());
  }

  uint32_t now = millis();
  if (now - linkStat.win_start_ms >= 1000) {
    float dt = (now - linkStat.win_start_ms) / 1000.0f;
    linkStat.frame_rate = linkStat.win_frames / dt;
    linkStat.byte_rate = linkStat.win_bytes / dt;
    linkStat.win_frames = 0;
    linkStat.win_bytes = 0;
    linkStat.win_start_ms = now;
  }

  serviceParams();
  server.handleClient();
}
