/**
 * @file    main.cpp
 * @brief   Stage 1 ESP32 Diagnostic Bridge: Pixhawk TELEM1 (UART2 @ TELEM1_LINK_BAUD) -> USB Serial (115200)
 * @details No WiFi enabled in Stage 1. Validates MAVLink v2 framing, X.25 CRC-16 + CRC_EXTRA,
 *          packet loss (seq), and 2-way PARAM_REQUEST_LIST before enabling WiFi UDP.
 *
 * Wiring:
 *   Pixhawk TELEM1 TX (Pin 2) -> ESP32 GPIO15 (RX2)
 *   Pixhawk TELEM1 RX (Pin 3) <- ESP32 GPIO13 (TX2)
 *   Pixhawk TELEM1 GND(Pin 6) -- ESP32 GND
 *   (Do NOT connect TELEM1 5V pin if ESP32 is powered via USB!)
 */

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "telem1_link.h"   /* shared with firmware: same TELEM1 speed and pins */
#define TELEM_RX_PIN TELEM1_ESP32_RX_PIN
#define TELEM_TX_PIN TELEM1_ESP32_TX_PIN
#define TELEM_BAUD   TELEM1_LINK_BAUD

static inline uint16_t crc_acc(uint8_t b, uint16_t crc) {
  uint8_t tmp = b ^ (uint8_t)(crc & 0xFFU);
  tmp ^= (uint8_t)(tmp << 4U);
  return (uint16_t)((crc >> 8U) ^ ((uint16_t)tmp << 8U) ^ ((uint16_t)tmp << 3U) ^ ((uint16_t)tmp >> 4U));
}

static uint8_t mav_crc_extra(uint32_t msgid) {
  switch (msgid) {
    case 0:  return 50;   // HEARTBEAT
    case 1:  return 124;  // SYS_STATUS
    case 21: return 159;  // PARAM_REQUEST_LIST
    case 22: return 220;  // PARAM_VALUE
    case 23: return 168;  // PARAM_SET
    case 30: return 39;   // ATTITUDE
    case 33: return 104;  // GLOBAL_POSITION_INT
    case 65: return 118;  // RC_CHANNELS
    case 74: return 20;   // VFR_HUD
    case 76: return 152;  // COMMAND_LONG
    case 77: return 143;  // COMMAND_ACK
    case 36: return 222;  // SERVO_OUTPUT_RAW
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
static uint8_t  pkt_len = 0, pkt_seq = 0, pkt_sys = 0, pkt_comp = 0, pay_idx = 0, crc_l = 0;
static uint32_t pkt_id = 0;
static uint16_t crc_calc = 0xFFFF;
static uint8_t  payload[256];

// Per-second stats
static uint32_t ok_cnt = 0, crc_err_cnt = 0, seq_loss_cnt = 0;
static uint32_t c_hb = 0, c_att = 0, c_gps = 0, c_hud = 0, c_sys = 0, c_rc = 0;
static bool     has_seq = false;
static uint8_t  last_seq = 0;

// Latest decoded telemetry
static float    att_r = 0, att_p = 0, att_y = 0;
static float    hud_alt = 0;
static uint16_t hud_thr = 0;
static uint16_t batt_mv = 0;
static int8_t   batt_pct = -1;
static uint32_t last_report_ms = 0;

static void send_param_request_list() {
  uint8_t buf[14];
  static uint8_t tx_seq = 0;
  buf[0] = 0xFD;
  buf[1] = 2;    // len
  buf[2] = 0;    // incompat
  buf[3] = 0;    // compat
  buf[4] = tx_seq++;
  buf[5] = 255;  // GCS sysid
  buf[6] = 190;  // GCS compid
  buf[7] = 21;   // PARAM_REQUEST_LIST
  buf[8] = 0;
  buf[9] = 0;
  buf[10] = 1;   // target_system
  buf[11] = 1;   // target_component
  uint16_t c = 0xFFFF;
  for (int i = 1; i < 12; i++) c = crc_acc(buf[i], c);
  c = crc_acc(mav_crc_extra(21), c);
  buf[12] = (uint8_t)(c & 0xFF);
  buf[13] = (uint8_t)((c >> 8) & 0xFF);
  Serial2.write(buf, sizeof(buf));
  Serial.println("[ESP32-DIAG] Sent PARAM_REQUEST_LIST (#21) -> TELEM1");
}

static void handle_msg() {
  ok_cnt++;
  if (has_seq) {
    uint8_t diff = (uint8_t)(pkt_seq - last_seq);
    if (diff > 1) seq_loss_cnt += (diff - 1);
  }
  has_seq = true;
  last_seq = pkt_seq;

  // Pad trailing zeros for MAVLink v2 trimmed payloads
  if (pkt_len < 64) {
    memset(payload + pkt_len, 0, 64 - pkt_len);
  }

  switch (pkt_id) {
    case 0: c_hb++; break;
    case 1:
      c_sys++;
      batt_mv  = get_u16(&payload[14]);
      batt_pct = (int8_t)payload[30];
      break;
    case 22: { // PARAM_VALUE
      float val = get_f32(&payload[0]);
      uint16_t cnt = get_u16(&payload[4]);
      uint16_t idx = get_u16(&payload[6]);
      char name[17];
      memcpy(name, &payload[8], 16);
      name[16] = '\0';
      Serial.printf("  [PARAM %02u/%u] %-16s = %.4f\n", idx, cnt, name, val);
      break;
    }
    case 30: // ATTITUDE
      c_att++;
      att_r = get_f32(&payload[4]) * 57.29578f;
      att_p = get_f32(&payload[8]) * 57.29578f;
      att_y = get_f32(&payload[12]) * 57.29578f;
      break;
    case 33: c_gps++; break;
    case 65: c_rc++;  break;
    case 74: // VFR_HUD
      c_hud++;
      hud_alt = get_f32(&payload[8]);
      hud_thr = get_u16(&payload[18]);
      break;
    case 77: { // COMMAND_ACK
      uint16_t cmd = get_u16(&payload[0]);
      uint8_t  res = payload[2];
      Serial.printf("  [CMD_ACK] cmd=%u result=%u\n", cmd, res);
      break;
    }
    default: break;
  }
}

static void parse_byte(uint8_t b) {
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
    case ST_SEQ:  pkt_seq = b; crc_calc = crc_acc(b, crc_calc); pst = ST_SYS; break;
    case ST_SYS:  pkt_sys = b; crc_calc = crc_acc(b, crc_calc); pst = ST_COMP; break;
    case ST_COMP: pkt_comp = b; crc_calc = crc_acc(b, crc_calc); pst = ST_ID0; break;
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
      if (ex != 0 && rx_crc == exp_crc) {
        handle_msg();
      } else {
        crc_err_cnt++;
      }
      break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(4096);   /* 921600 link: avoid UART FIFO overflow */
  Serial2.begin(TELEM_BAUD, SERIAL_8N1, TELEM_RX_PIN, TELEM_TX_PIN);
  delay(500);
  Serial.println("============================================================");
  Serial.printf(" ESP32 Stage-1 MAVLink v2 Diagnostic (TELEM1 %lu -> USB)\n", (unsigned long)TELEM_BAUD);
  Serial.println(" WiFi: OFF | Type 'p' + Enter to test PARAM_REQUEST_LIST");
  Serial.println("============================================================");
  last_report_ms = millis();
}

void loop() {
  while (Serial2.available() > 0) {
    parse_byte((uint8_t)Serial2.read());
  }

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'p' || c == 'P') {
      send_param_request_list();
    }
  }

  uint32_t now = millis();
  if (now - last_report_ms >= 1000) {
    last_report_ms = now;
    Serial.printf(
        "[TELEM1] OK:%u/s CRC_ERR:%u LOSS:%u | HB:%u ATT:%u GPS:%u HUD:%u SYS:%u RC:%u | R:%+.1f P:%+.1f Y:%+.1f | Alt:%.2fm Thr:%u%% Batt:%.2fV(%d%%)\n",
        ok_cnt, crc_err_cnt, seq_loss_cnt,
        c_hb, c_att, c_gps, c_hud, c_sys, c_rc,
        att_r, att_p, att_y, hud_alt, hud_thr, batt_mv / 1000.0f, batt_pct);
    ok_cnt = crc_err_cnt = seq_loss_cnt = 0;
    c_hb = c_att = c_gps = c_hud = c_sys = c_rc = 0;
  }
}
