/**
 * @file    mavlink_v2.c
 * @brief   Minimal Zero-Heap MAVLink v2 Protocol Core Implementation.
 */

#include "mavlink_v2.h"
#include <string.h>

/* X.25 / MCRF4XX CRC-16 accumulator */
static inline uint16_t crc_accumulate(uint8_t data, uint16_t crc) {
  uint8_t tmp = data ^ (uint8_t)(crc & 0xFFU);
  tmp ^= (uint8_t)(tmp << 4U);
  return (uint16_t)((crc >> 8U) ^ ((uint16_t)tmp << 8U) ^ ((uint16_t)tmp << 3U) ^ ((uint16_t)tmp >> 4U));
}

static inline void put_u16_le(uint8_t *dst, uint16_t v) {
  dst[0] = (uint8_t)(v & 0xFFU);
  dst[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static inline void put_i16_le(uint8_t *dst, int16_t v) {
  put_u16_le(dst, (uint16_t)v);
}

static inline void put_u32_le(uint8_t *dst, uint32_t v) {
  dst[0] = (uint8_t)(v & 0xFFU);
  dst[1] = (uint8_t)((v >> 8U) & 0xFFU);
  dst[2] = (uint8_t)((v >> 16U) & 0xFFU);
  dst[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static inline void put_i32_le(uint8_t *dst, int32_t v) {
  put_u32_le(dst, (uint32_t)v);
}

static inline void put_f32_le(uint8_t *dst, float v) {
  uint32_t u = 0U;
  memcpy(&u, &v, sizeof(u));
  put_u32_le(dst, u);
}

static inline uint16_t get_u16_le(const uint8_t *src) {
  return (uint16_t)src[0] | ((uint16_t)src[1] << 8U);
}

static inline float get_f32_le(const uint8_t *src) {
  uint32_t u = (uint32_t)src[0] |
               ((uint32_t)src[1] << 8U) |
               ((uint32_t)src[2] << 16U) |
               ((uint32_t)src[3] << 24U);
  float f = 0.0f;
  memcpy(&f, &u, sizeof(f));
  return f;
}

uint8_t mavlink_v2_crc_extra(uint32_t msgid) {
  switch (msgid) {
    case MAV_MSG_ID_HEARTBEAT:           return 50U;
    case MAV_MSG_ID_SYS_STATUS:          return 124U;
    case MAV_MSG_ID_PARAM_REQUEST_LIST:  return 159U;
    case MAV_MSG_ID_PARAM_VALUE:         return 220U;
    case MAV_MSG_ID_PARAM_SET:           return 168U;
    case MAV_MSG_ID_ATTITUDE:            return 39U;
    case MAV_MSG_ID_GLOBAL_POSITION_INT: return 104U;
    case MAV_MSG_ID_RC_CHANNELS:         return 118U;
    case MAV_MSG_ID_VFR_HUD:             return 20U;
    case MAV_MSG_ID_COMMAND_LONG:        return 152U;
    case MAV_MSG_ID_COMMAND_ACK:         return 143U;
    case MAV_MSG_ID_SERVO_OUTPUT_RAW:    return 222U;
    case MAV_MSG_ID_ATTITUDE_TARGET:     return 22U;
    default:                             return 0U;
  }
}

void mavlink_v2_parser_init(mavlink_v2_parser_t *p) {
  if (p == NULL) return;
  memset(p, 0, sizeof(*p));
  p->state = MAV_PARSE_IDLE;
}

bool mavlink_v2_parse_char(mavlink_v2_parser_t *p, uint8_t b, mavlink_v2_msg_t *out_msg) {
  if (p == NULL) return false;

  switch (p->state) {
    case MAV_PARSE_IDLE:
      if (b == MAVLINK_V2_STX) {
        p->crc_calc = 0xFFFFU;
        p->payload_idx = 0U;
        memset(&p->msg, 0, sizeof(p->msg));
        p->state = MAV_PARSE_LEN;
      }
      break;

    case MAV_PARSE_LEN:
      if (b > MAVLINK_V2_MAX_PAYLOAD_LEN) {
        p->state = MAV_PARSE_IDLE;
      } else {
        p->msg.len = b;
        p->crc_calc = crc_accumulate(b, p->crc_calc);
        p->state = MAV_PARSE_INCOMPAT;
      }
      break;

    case MAV_PARSE_INCOMPAT:
      p->msg.incompat_flags = b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      /* Reject packets with unknown incompatibility flags (e.g. signed/encrypted not supported) */
      if (b != 0U) {
        p->state = MAV_PARSE_IDLE;
      } else {
        p->state = MAV_PARSE_COMPAT;
      }
      break;

    case MAV_PARSE_COMPAT:
      p->msg.compat_flags = b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = MAV_PARSE_SEQ;
      break;

    case MAV_PARSE_SEQ:
      p->msg.seq = b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = MAV_PARSE_SYSID;
      break;

    case MAV_PARSE_SYSID:
      p->msg.sysid = b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = MAV_PARSE_COMPID;
      break;

    case MAV_PARSE_COMPID:
      p->msg.compid = b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = MAV_PARSE_MSGID_0;
      break;

    case MAV_PARSE_MSGID_0:
      p->msg.msgid = (uint32_t)b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = MAV_PARSE_MSGID_1;
      break;

    case MAV_PARSE_MSGID_1:
      p->msg.msgid |= ((uint32_t)b << 8U);
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = MAV_PARSE_MSGID_2;
      break;

    case MAV_PARSE_MSGID_2:
      p->msg.msgid |= ((uint32_t)b << 16U);
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      p->state = (p->msg.len > 0U) ? MAV_PARSE_PAYLOAD : MAV_PARSE_CRC_L;
      break;

    case MAV_PARSE_PAYLOAD:
      p->msg.payload[p->payload_idx++] = b;
      p->crc_calc = crc_accumulate(b, p->crc_calc);
      if (p->payload_idx >= p->msg.len) {
        p->state = MAV_PARSE_CRC_L;
      }
      break;

    case MAV_PARSE_CRC_L:
      p->crc_l = b;
      p->state = MAV_PARSE_CRC_H;
      break;

    case MAV_PARSE_CRC_H: {
      uint16_t rx_crc = (uint16_t)p->crc_l | ((uint16_t)b << 8U);
      uint8_t extra = mavlink_v2_crc_extra(p->msg.msgid);
      uint16_t expected_crc = crc_accumulate(extra, p->crc_calc);
      p->state = MAV_PARSE_IDLE;
      if (extra != 0U && rx_crc == expected_crc) {
        p->rx_ok_count++;
        if (out_msg != NULL) {
          *out_msg = p->msg;
        }
        return true;
      } else {
        p->rx_crc_err_count++;
      }
      break;
    }

    default:
      p->state = MAV_PARSE_IDLE;
      break;
  }

  return false;
}

size_t mavlink_v2_pack(uint8_t *out_buf,
                       uint8_t sysid,
                       uint8_t compid,
                       uint8_t *seq,
                       uint32_t msgid,
                       const uint8_t *payload,
                       uint8_t full_payload_len) {
  if (out_buf == NULL || payload == NULL || full_payload_len > MAVLINK_V2_MAX_PAYLOAD_LEN) {
    return 0U;
  }

  /* MAVLink v2 trailing-zero truncation (keep at least 1 byte if payload is non-empty) */
  uint8_t len = full_payload_len;
  while (len > 1U && payload[len - 1U] == 0U) {
    len--;
  }

  uint8_t cur_seq = (seq != NULL) ? (*seq)++ : 0U;

  out_buf[0] = MAVLINK_V2_STX;
  out_buf[1] = len;
  out_buf[2] = 0U; /* incompat_flags */
  out_buf[3] = 0U; /* compat_flags */
  out_buf[4] = cur_seq;
  out_buf[5] = sysid;
  out_buf[6] = compid;
  out_buf[7] = (uint8_t)(msgid & 0xFFU);
  out_buf[8] = (uint8_t)((msgid >> 8U) & 0xFFU);
  out_buf[9] = (uint8_t)((msgid >> 16U) & 0xFFU);

  if (len > 0U) {
    memcpy(&out_buf[10], payload, len);
  }

  uint16_t crc = 0xFFFFU;
  for (uint8_t i = 1U; i < (uint8_t)(10U + len); i++) {
    crc = crc_accumulate(out_buf[i], crc);
  }
  crc = crc_accumulate(mavlink_v2_crc_extra(msgid), crc);

  out_buf[10U + len] = (uint8_t)(crc & 0xFFU);
  out_buf[11U + len] = (uint8_t)((crc >> 8U) & 0xFFU);

  return (size_t)(12U + len);
}

size_t mavlink_v2_encode_heartbeat(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                   uint32_t custom_mode, uint8_t type, uint8_t autopilot,
                                   uint8_t base_mode, uint8_t system_status) {
  uint8_t p[9];
  put_u32_le(&p[0], custom_mode);
  p[4] = type;
  p[5] = autopilot;
  p[6] = base_mode;
  p[7] = system_status;
  p[8] = 3U; /* MAVLink v2 */
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_HEARTBEAT, p, sizeof(p));
}

size_t mavlink_v2_encode_sys_status(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                    uint32_t sensors_present, uint32_t sensors_enabled,
                                    uint32_t sensors_health, uint16_t load_permill,
                                    uint16_t voltage_mv, int16_t current_ca,
                                    int8_t battery_remaining) {
  uint8_t p[31];
  memset(p, 0, sizeof(p));
  put_u32_le(&p[0], sensors_present);
  put_u32_le(&p[4], sensors_enabled);
  put_u32_le(&p[8], sensors_health);
  put_u16_le(&p[12], load_permill);
  put_u16_le(&p[14], voltage_mv);
  put_i16_le(&p[16], current_ca);
  p[30] = (uint8_t)battery_remaining;
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_SYS_STATUS, p, sizeof(p));
}

size_t mavlink_v2_encode_attitude(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                  uint32_t time_boot_ms, float roll, float pitch, float yaw,
                                  float rollspeed, float pitchspeed, float yawspeed) {
  uint8_t p[28];
  put_u32_le(&p[0], time_boot_ms);
  put_f32_le(&p[4], roll);
  put_f32_le(&p[8], pitch);
  put_f32_le(&p[12], yaw);
  put_f32_le(&p[16], rollspeed);
  put_f32_le(&p[20], pitchspeed);
  put_f32_le(&p[24], yawspeed);
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_ATTITUDE, p, sizeof(p));
}

size_t mavlink_v2_encode_global_position_int(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                             uint32_t time_boot_ms, int32_t lat_e7, int32_t lon_e7,
                                             int32_t alt_mm, int32_t rel_alt_mm,
                                             int16_t vx_cms, int16_t vy_cms, int16_t vz_cms,
                                             uint16_t hdg_cdeg) {
  uint8_t p[28];
  put_u32_le(&p[0], time_boot_ms);
  put_i32_le(&p[4], lat_e7);
  put_i32_le(&p[8], lon_e7);
  put_i32_le(&p[12], alt_mm);
  put_i32_le(&p[16], rel_alt_mm);
  put_i16_le(&p[20], vx_cms);
  put_i16_le(&p[22], vy_cms);
  put_i16_le(&p[24], vz_cms);
  put_u16_le(&p[26], hdg_cdeg);
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_GLOBAL_POSITION_INT, p, sizeof(p));
}

size_t mavlink_v2_encode_rc_channels(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                     uint32_t time_boot_ms, const uint16_t channels[16],
                                     uint8_t chancount, uint8_t rssi) {
  uint8_t p[42];
  put_u32_le(&p[0], time_boot_ms);
  for (uint8_t i = 0U; i < 16U; i++) {
    uint16_t val = (channels != NULL) ? channels[i] : 65535U;
    put_u16_le(&p[4U + i * 2U], val);
  }
  put_u16_le(&p[36], 65535U); /* chan17_raw unused */
  put_u16_le(&p[38], 65535U); /* chan18_raw unused */
  p[40] = chancount;
  p[41] = rssi;
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_RC_CHANNELS, p, sizeof(p));
}

size_t mavlink_v2_encode_vfr_hud(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                 float airspeed, float groundspeed, int16_t heading_deg,
                                 uint16_t throttle_pct, float alt_m, float climb_ms) {
  uint8_t p[20];
  put_f32_le(&p[0], airspeed);
  put_f32_le(&p[4], groundspeed);
  put_f32_le(&p[8], alt_m);
  put_f32_le(&p[12], climb_ms);
  put_i16_le(&p[16], heading_deg);
  put_u16_le(&p[18], throttle_pct);
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_VFR_HUD, p, sizeof(p));
}

size_t mavlink_v2_encode_param_value(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                     const char *param_id, float param_value, uint8_t param_type,
                                     uint16_t param_count, uint16_t param_index) {
  uint8_t p[25];
  memset(p, 0, sizeof(p));
  put_f32_le(&p[0], param_value);
  put_u16_le(&p[4], param_count);
  put_u16_le(&p[6], param_index);
  if (param_id != NULL) {
    for (uint8_t i = 0U; i < 16U && param_id[i] != '\0'; i++) {
      p[8U + i] = (uint8_t)param_id[i];
    }
  }
  p[24] = param_type;
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_PARAM_VALUE, p, sizeof(p));
}

size_t mavlink_v2_encode_command_ack(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                     uint16_t command, uint8_t result) {
  uint8_t p[10];
  memset(p, 0, sizeof(p));
  put_u16_le(&p[0], command);
  p[2] = result;
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_COMMAND_ACK, p, sizeof(p));
}

bool mavlink_v2_decode_param_set(const mavlink_v2_msg_t *msg, mavlink_param_set_t *out) {
  if (msg == NULL || out == NULL || msg->msgid != MAV_MSG_ID_PARAM_SET) {
    return false;
  }
  uint8_t padded[23];
  memset(padded, 0, sizeof(padded));
  uint8_t copy_len = (msg->len > sizeof(padded)) ? (uint8_t)sizeof(padded) : msg->len;
  memcpy(padded, msg->payload, copy_len);

  out->param_value      = get_f32_le(&padded[0]);
  out->target_system    = padded[4];
  out->target_component = padded[5];
  memcpy(out->param_id, &padded[6], 16U);
  out->param_id[16]     = '\0';
  out->param_type       = padded[22];
  return true;
}

bool mavlink_v2_decode_command_long(const mavlink_v2_msg_t *msg, mavlink_command_long_t *out) {
  if (msg == NULL || out == NULL || msg->msgid != MAV_MSG_ID_COMMAND_LONG) {
    return false;
  }
  uint8_t padded[33];
  memset(padded, 0, sizeof(padded));
  uint8_t copy_len = (msg->len > sizeof(padded)) ? (uint8_t)sizeof(padded) : msg->len;
  memcpy(padded, msg->payload, copy_len);

  for (uint8_t i = 0U; i < 7U; i++) {
    out->param[i] = get_f32_le(&padded[i * 4U]);
  }
  out->command          = get_u16_le(&padded[28]);
  out->target_system    = padded[30];
  out->target_component = padded[31];
  out->confirmation     = padded[32];
  return true;
}

size_t mavlink_v2_encode_attitude_target(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                         uint32_t time_boot_ms, const float q[4],
                                         float roll_rate, float pitch_rate, float yaw_rate,
                                         float thrust) {
  uint8_t p[37];
  memset(p, 0, sizeof(p));
  memcpy(&p[0], &time_boot_ms, 4);
  memcpy(&p[4], q, 16);
  memcpy(&p[20], &roll_rate, 4);
  memcpy(&p[24], &pitch_rate, 4);
  memcpy(&p[28], &yaw_rate, 4);
  memcpy(&p[32], &thrust, 4);
  p[36] = 0U; /* type_mask: all fields valid */
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_ATTITUDE_TARGET, p, sizeof(p));
}

size_t mavlink_v2_encode_servo_output_raw(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                          uint32_t time_usec, const uint16_t servo[4]) {
  uint8_t p[21];
  memset(p, 0, sizeof(p));
  memcpy(&p[0], &time_usec, 4);
  memcpy(&p[4], servo, 8);   /* servo1..4_raw; servo5..8 left 0 */
  p[20] = 0U;                /* port */
  return mavlink_v2_pack(out, sysid, compid, seq, MAV_MSG_ID_SERVO_OUTPUT_RAW, p, sizeof(p));
}
