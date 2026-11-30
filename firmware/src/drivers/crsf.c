/**
 * @file    crsf.c
 * @brief   CRSF (ExpressLRS 3.x / TBS Crossfire) Receiver Protocol Driver.
 */

#include "crsf.h"
#ifndef HOST_SIL_CRSF
#include "ch.h"
#include "hal.h"
#include "telemetry.h"
#include "mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"
#include "battery.h"
#include "gps.h"
#include "flight_controller.h"
#include "safety.h"
#endif
#include <math.h>
#include <string.h>

static crsf_state_t crsf_st;
static uint8_t      rx_frame[CRSF_MAX_FRAME_SIZE];
static uint8_t      rx_idx = 0U;
static uint8_t      expected_frame_len = 0U;

uint8_t crsf_crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0U;
  for (size_t i = 0U; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0U; b < 8U; b++) {
      if (crc & 0x80U) {
        crc = (uint8_t)((crc << 1U) ^ 0xD5U);
      } else {
        crc = (uint8_t)(crc << 1U);
      }
    }
  }
  return crc;
}

static uint16_t crsf_ticks_to_us(uint16_t ticks) {
  /* Standard CRSF conversion: 992 -> 1500 us, 172 -> 988 us, 1811 -> 2012 us */
  int32_t us = 1500 + (((int32_t)ticks - 992) * 5) / 8;
  if (us < 900) us = 900;
  if (us > 2100) us = 2100;
  return (uint16_t)us;
}

static void decode_rc_channels(const uint8_t *payload, uint32_t now_ms) {
  uint32_t bitbuf = 0U;
  uint8_t  bits_in_buf = 0U;
  size_t   byte_idx = 0U;

  for (uint8_t ch = 0U; ch < CRSF_MAX_CHANNELS; ch++) {
    while (bits_in_buf < 11U && byte_idx < CRSF_RC_PAYLOAD_LEN) {
      bitbuf |= ((uint32_t)payload[byte_idx++]) << bits_in_buf;
      bits_in_buf += 8U;
    }
    uint16_t raw11 = (uint16_t)(bitbuf & 0x07FFU);
    bitbuf >>= 11U;
    bits_in_buf -= 11U;
    crsf_st.pwm[ch] = crsf_ticks_to_us(raw11);
  }

  crsf_st.channel_count = CRSF_MAX_CHANNELS;
  crsf_st.frame_count++;
  crsf_st.last_frame_ms = now_ms;
  crsf_st.link_up = true;
}

static void decode_link_stats(const uint8_t *payload) {
  uint8_t rssi1 = payload[0];
  uint8_t rssi2 = payload[1];
  uint8_t active_ant = payload[4];
  uint8_t rssi_inv = (active_ant == 1U) ? rssi2 : rssi1;

  crsf_st.rssi_dbm     = (int8_t)(-((int16_t)rssi_inv));
  crsf_st.link_quality = payload[2];
  crsf_st.snr_db       = (int8_t)payload[3];
}

static void process_frame(uint32_t now_ms) {
  uint8_t frame_len = rx_frame[1]; /* [type + payload + crc] */
  uint8_t type = rx_frame[2];
  uint8_t crc_rx = rx_frame[2U + frame_len - 1U];
  uint8_t crc_calc = crsf_crc8(&rx_frame[2], (size_t)(frame_len - 1U));

  if (crc_rx != crc_calc) {
    crsf_st.crc_error_count++;
    return;
  }

  const uint8_t *payload = &rx_frame[3];
  uint8_t payload_len = (uint8_t)(frame_len - 2U);

  if (type == CRSF_FRAMETYPE_RC_CHANNELS && payload_len >= CRSF_RC_PAYLOAD_LEN) {
    decode_rc_channels(payload, now_ms);
  } else if (type == CRSF_FRAMETYPE_LINK_STATS && payload_len >= CRSF_LINK_STATS_PAYLOAD_LEN) {
    decode_link_stats(payload);
  }
}

void crsf_init(void) {
  memset(&crsf_st, 0, sizeof(crsf_st));
  rx_idx = 0U;
  expected_frame_len = 0U;
}

void crsf_parse_bytes(const uint8_t *buf, size_t len, uint32_t now_ms) {
  if (buf == NULL) return;

  for (size_t i = 0U; i < len; i++) {
    uint8_t b = buf[i];

    if (rx_idx == 0U) {
      if (b == CRSF_SYNC_BYTE) {
        rx_frame[rx_idx++] = b;
      }
    } else if (rx_idx == 1U) {
      /* CRSF length byte covers [type .. crc], valid range [2 .. 62] */
      if (b >= 2U && b <= (CRSF_MAX_FRAME_SIZE - 2U)) {
        rx_frame[rx_idx++] = b;
        expected_frame_len = (uint8_t)(b + 2U);
      } else {
        rx_idx = (b == CRSF_SYNC_BYTE) ? 1U : 0U;
        if (rx_idx == 1U) rx_frame[0] = b;
      }
    } else {
      rx_frame[rx_idx++] = b;
      if (rx_idx >= expected_frame_len) {
        process_frame(now_ms);
        rx_idx = 0U;
        expected_frame_len = 0U;
      }
    }
  }
}

void crsf_poll(void) {
#ifndef HOST_SIL_CRSF
  uint8_t buf[64];
  uint32_t now_ms = (uint32_t)TIME_I2MS(chVTGetSystemTime());
  for (uint8_t iter = 0U; iter < 8U; iter++) {
    size_t n = telemetry_read(TELEM_PORT_2, buf, sizeof(buf), TIME_IMMEDIATE);
    if (n == 0U) break;
    crsf_parse_bytes(buf, n, now_ms);
  }
#endif
}

void crsf_get_state(crsf_state_t *out) {
  if (out != NULL) {
    *out = crsf_st;
  }
}

static void put_u16_be(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)((v >> 8U) & 0xFFU);
  p[1] = (uint8_t)(v & 0xFFU);
}

static void put_i16_be(uint8_t *p, int16_t v) {
  put_u16_be(p, (uint16_t)v);
}

static void put_i32_be(uint8_t *p, int32_t v) {
  uint32_t u = (uint32_t)v;
  p[0] = (uint8_t)((u >> 24U) & 0xFFU);
  p[1] = (uint8_t)((u >> 16U) & 0xFFU);
  p[2] = (uint8_t)((u >> 8U) & 0xFFU);
  p[3] = (uint8_t)(u & 0xFFU);
}

static int16_t clamp_i16(int32_t v) {
  if (v < -32767) return -32767;
  if (v > 32767) return 32767;
  return (int16_t)v;
}

static size_t crsf_pack_frame(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t payload_len) {
  if (out == NULL || payload == NULL || payload_len > (CRSF_MAX_FRAME_SIZE - 4U)) {
    return 0U;
  }
  out[0] = CRSF_SYNC_BYTE;
  out[1] = (uint8_t)(payload_len + 2U); /* type + payload + crc */
  out[2] = type;
  if (payload_len > 0U) {
    memcpy(&out[3], payload, payload_len);
  }
  out[3U + payload_len] = crsf_crc8(&out[2], (size_t)(payload_len + 1U));
  return (size_t)(payload_len + 4U);
}

static float wrap_pi_f(float rad) {
  const float pi = 3.14159265f;
  while (rad > pi) rad -= 2.0f * pi;
  while (rad < -pi) rad += 2.0f * pi;
  return rad;
}

size_t crsf_encode_attitude(uint8_t *out, float pitch_rad, float roll_rad, float yaw_rad) {
  uint8_t p[6];
  int32_t p_val = (int32_t)(wrap_pi_f(pitch_rad) * 10000.0f);
  int32_t r_val = (int32_t)(wrap_pi_f(roll_rad) * 10000.0f);
  int32_t y_val = (int32_t)(wrap_pi_f(yaw_rad) * 10000.0f);
  put_i16_be(&p[0], clamp_i16(p_val));
  put_i16_be(&p[2], clamp_i16(r_val));
  put_i16_be(&p[4], clamp_i16(y_val));
  return crsf_pack_frame(out, CRSF_FRAMETYPE_ATTITUDE, p, sizeof(p));
}

size_t crsf_encode_battery(uint8_t *out, float voltage_v, float current_a, uint32_t mah, uint8_t pct) {
  uint8_t p[8];
  if (voltage_v < 0.0f) voltage_v = 0.0f;
  if (current_a < 0.0f) current_a = 0.0f;
  if (pct > 100U) pct = 100U;
  uint32_t dv = (uint32_t)(voltage_v * 10.0f + 0.5f);
  uint32_t da = (uint32_t)(current_a * 10.0f + 0.5f);
  if (dv > 65535U) dv = 65535U;
  if (da > 65535U) da = 65535U;
  if (mah > 0xFFFFFFU) mah = 0xFFFFFFU;

  put_u16_be(&p[0], (uint16_t)dv);
  put_u16_be(&p[2], (uint16_t)da);
  p[4] = (uint8_t)((mah >> 16U) & 0xFFU);
  p[5] = (uint8_t)((mah >> 8U) & 0xFFU);
  p[6] = (uint8_t)(mah & 0xFFU);
  p[7] = pct;
  return crsf_pack_frame(out, CRSF_FRAMETYPE_BATTERY, p, sizeof(p));
}

size_t crsf_encode_vario(uint8_t *out, float vz_ms) {
  uint8_t p[2];
  put_i16_be(&p[0], clamp_i16((int32_t)(vz_ms * 100.0f)));
  return crsf_pack_frame(out, CRSF_FRAMETYPE_VARIO, p, sizeof(p));
}

size_t crsf_encode_baro_alt(uint8_t *out, float alt_m) {
  uint8_t p[2];
  int32_t dm = (int32_t)(alt_m * 10.0f) + 10000;
  if (dm < 0) dm = 0;
  if (dm > 0x7FFF) dm = 0x7FFF;
  put_u16_be(&p[0], (uint16_t)dm);
  return crsf_pack_frame(out, CRSF_FRAMETYPE_BARO_ALT, p, sizeof(p));
}

size_t crsf_encode_flight_mode(uint8_t *out, const char *mode_str) {
  if (mode_str == NULL) return 0U;
  uint8_t p[16];
  uint8_t n = 0U;
  while (n < 15U && mode_str[n] != '\0') {
    p[n] = (uint8_t)mode_str[n];
    n++;
  }
  p[n++] = 0U;
  return crsf_pack_frame(out, CRSF_FRAMETYPE_FLIGHT_MODE, p, n);
}

size_t crsf_encode_gps(uint8_t *out, int32_t lat_1e7, int32_t lon_1e7,
                       float speed_ms, float heading_deg, float alt_m, uint8_t sats) {
  uint8_t p[15];
  if (speed_ms < 0.0f) speed_ms = 0.0f;
  while (heading_deg < 0.0f) heading_deg += 360.0f;
  while (heading_deg >= 360.0f) heading_deg -= 360.0f;
  uint32_t spd_10kmh = (uint32_t)(speed_ms * 36.0f + 0.5f);
  if (spd_10kmh > 65535U) spd_10kmh = 65535U;
  uint16_t hdg_cdeg = (uint16_t)(heading_deg * 100.0f);
  int32_t alt_off = (int32_t)alt_m + 1000;
  if (alt_off < 0) alt_off = 0;
  if (alt_off > 65535) alt_off = 65535;

  put_i32_be(&p[0], lat_1e7);
  put_i32_be(&p[4], lon_1e7);
  put_u16_be(&p[8], (uint16_t)spd_10kmh);
  put_u16_be(&p[10], hdg_cdeg);
  put_u16_be(&p[12], (uint16_t)alt_off);
  p[14] = sats;
  return crsf_pack_frame(out, CRSF_FRAMETYPE_GPS, p, sizeof(p));
}

#ifndef HOST_SIL_CRSF
static void send_crsf_frame(const uint8_t *buf, size_t len) {
  if (len == 0U) return;
  chSysLock();
  size_t room = (size_t)oqGetEmptyI(&SD3.oqueue);
  chSysUnlock();
  if (room >= len) {
    telemetry_write(TELEM_PORT_2, buf, len);
  }
}
#endif

void crsf_send_telemetry_50hz(void) {
#ifndef HOST_SIL_CRSF
  if (!crsf_st.link_up) return;

  static uint32_t tick_50hz = 0U;
  uint8_t tx_buf[CRSF_MAX_FRAME_SIZE];
  size_t n = 0U;

  /* 10 Hz: ATTITUDE (0x1E) */
  if ((tick_50hz % 5U) == 0U) {
    ahrs_state_t ahrs;
    if (mahony_ahrs_get_state(&ahrs)) {
      n = crsf_encode_attitude(tx_buf, ahrs.euler.pitch, ahrs.euler.roll, ahrs.euler.yaw);
      send_crsf_frame(tx_buf, n);
    }
  }

  /* 5 Hz: VARIO (0x07) + BARO_ALTITUDE (0x09) */
  if ((tick_50hz % 10U) == 1U) {
    altitude_state_t alt;
    if (altitude_kf_get_state(&alt)) {
      n = crsf_encode_vario(tx_buf, alt.climb_rate_ms);
      send_crsf_frame(tx_buf, n);
      n = crsf_encode_baro_alt(tx_buf, alt.height_m);
      send_crsf_frame(tx_buf, n);
    }
  }

  /* 2 Hz: BATTERY_SENSOR (0x08) */
  if ((tick_50hz % 25U) == 3U) {
    battery_data_t batt;
    battery_get_data(&batt);
    float v = batt.connected ? batt.voltage_v : batt.vdd_5v;
    float c = batt.connected ? batt.current_a : 0.0f;
    uint32_t mah = batt.connected ? (uint32_t)batt.mah_consumed : 0U;
    uint8_t pct = batt.connected ? batt.percentage : 0U;
    n = crsf_encode_battery(tx_buf, v, c, mah, pct);
    send_crsf_frame(tx_buf, n);
  }

  /* 2 Hz: FLIGHT_MODE (0x21) */
  if ((tick_50hz % 25U) == 8U) {
    flight_controller_status_t fc;
    flight_controller_get_status(&fc);
    const char *m = "STAB";
    if (safety_is_failsafe_landing()) m = "FAIL";
    else if (fc.mode == FLIGHT_MODE_ALT_HOLD) m = "ALTH";
    else if (fc.mode == FLIGHT_MODE_ACRO) m = "ACRO";

    char fm_str[10];
    size_t i = 0U;
    while (m[i] != '\0' && i < 6U) {
      fm_str[i] = m[i];
      i++;
    }
    if (fc.is_armed) fm_str[i++] = '*';
    fm_str[i] = '\0';
    n = crsf_encode_flight_mode(tx_buf, fm_str);
    send_crsf_frame(tx_buf, n);
  }

  /* 2 Hz: GPS (0x02) */
  if ((tick_50hz % 25U) == 13U) {
    gps_data_t gps;
    ahrs_state_t ahrs;
    gps_get_data(&gps);
    bool have_ahrs = mahony_ahrs_get_state(&ahrs);
    float hdg = have_ahrs ? ahrs.yaw_deg : 0.0f;
    n = crsf_encode_gps(tx_buf, gps.lat_raw_1e7, gps.lon_raw_1e7,
                        gps.ground_speed_m_s, hdg, gps.altitude_msl_m,
                        gps.satellites_used);
    send_crsf_frame(tx_buf, n);
  }

  tick_50hz++;
#endif
}
