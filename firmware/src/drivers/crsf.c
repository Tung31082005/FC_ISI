/**
 * @file    crsf.c
 * @brief   CRSF (ExpressLRS 3.x / TBS Crossfire) Receiver Protocol Driver.
 */

#include "crsf.h"
#ifndef HOST_SIL_CRSF
#include "ch.h"
#include "hal.h"
#include "telemetry.h"
#endif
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
