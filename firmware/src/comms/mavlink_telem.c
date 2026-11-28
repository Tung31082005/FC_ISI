/**
 * @file    mavlink_telem.c
 * @brief   MAVLink v2 Telemetry & Hot-Tuning Implementation over TELEM1 (USART2).
 */

#include "mavlink_telem.h"
#include "param_mgr.h"
#include <string.h>
#include <math.h>

/* MAVLink v2 Framing Constants */
#define MAVLINK_STX_V2              0xFDU
#define MAVLINK_HEADER_LEN_V2       10U
#define MAVLINK_MAX_PAYLOAD_LEN     255U

/* Supported MAVLink v2 Message IDs */
#define MAVLINK_MSG_ID_HEARTBEAT            0U
#define MAVLINK_MSG_ID_SYS_STATUS           1U
#define MAVLINK_MSG_ID_PARAM_REQUEST_READ   20U
#define MAVLINK_MSG_ID_PARAM_REQUEST_LIST   21U
#define MAVLINK_MSG_ID_PARAM_VALUE          22U
#define MAVLINK_MSG_ID_PARAM_SET            23U
#define MAVLINK_MSG_ID_RAW_IMU              27U
#define MAVLINK_MSG_ID_SERVO_OUTPUT_RAW     36U
#define MAVLINK_MSG_ID_SCALED_PRESSURE      29U
#define MAVLINK_MSG_ID_ATTITUDE             30U
#define MAVLINK_MSG_ID_RC_CHANNELS          65U
#define MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE 70U
#define MAVLINK_MSG_ID_VFR_HUD              74U
#define MAVLINK_MSG_ID_COMMAND_LONG         76U
#define MAVLINK_MSG_ID_COMMAND_ACK          77U
#define MAVLINK_MSG_ID_ATTITUDE_TARGET      83U

/* Verified CRC_EXTRA bytes matching common_msg_entries.h (fmav_c_lib_v2) */
#define MAV_CRC_EXTRA_HEARTBEAT             50U
#define MAV_CRC_EXTRA_SYS_STATUS            124U
#define MAV_CRC_EXTRA_PARAM_REQUEST_READ    214U
#define MAV_CRC_EXTRA_PARAM_REQUEST_LIST    159U
#define MAV_CRC_EXTRA_PARAM_VALUE           220U
#define MAV_CRC_EXTRA_PARAM_SET             168U
#define MAV_CRC_EXTRA_RAW_IMU               144U
#define MAV_CRC_EXTRA_SERVO_OUTPUT_RAW      222U
#define MAV_CRC_EXTRA_SCALED_PRESSURE       115U
#define MAV_CRC_EXTRA_ATTITUDE              39U
#define MAV_CRC_EXTRA_RC_CHANNELS           118U
#define MAV_CRC_EXTRA_RC_CHANNELS_OVERRIDE  124U
#define MAV_CRC_EXTRA_VFR_HUD               20U
#define MAV_CRC_EXTRA_COMMAND_LONG          152U
#define MAV_CRC_EXTRA_COMMAND_ACK           143U
#define MAV_CRC_EXTRA_ATTITUDE_TARGET       22U

/* MAVLink enums */
#define MAV_TYPE_QUADROTOR                  2U
#define MAV_AUTOPILOT_GENERIC               0U
#define MAV_MODE_FLAG_CUSTOM_MODE_ENABLED   1U
#define MAV_MODE_FLAG_STABILIZE_ENABLED     16U
#define MAV_MODE_FLAG_MANUAL_INPUT_ENABLED  64U
#define MAV_MODE_FLAG_SAFETY_ARMED          128U
#define MAV_STATE_STANDBY                   3U
#define MAV_STATE_ACTIVE                    4U
#define MAV_PARAM_TYPE_REAL32               9U
#define MAV_CMD_PREFLIGHT_STORAGE           245U
#define MAV_CMD_COMPONENT_ARM_DISARM        400U
#define MAV_RESULT_ACCEPTED                 0U
#define MAV_RESULT_DENIED                   2U
#define MAV_RESULT_UNSUPPORTED              3U
#define MAV_RESULT_FAILED                   4U

#define DEG2RAD_F                           0.0174532925f
#define RAD2DEG_F                           57.295779513f
#define RC_OVERRIDE_TIMEOUT_MS              1500U

/* USART2 Configuration: 57600 8N1 for ESP32S DroneBridge */
static const SerialConfig telem1_cfg = {
  TELEM1_BAUDRATE,
  0,
  USART_CR2_STOP1_BITS,
  0
};

/* Shared State & Diagnostics */
static telem_state_t shared_state;
static telem_stats_t link_stats;
static uint8_t tx_seq = 0;
static volatile bool vehicle_armed = false;
_Static_assert(PARAM_COUNT <= 64, "changed_params bitmask holds at most 64 parameters");
static uint64_t changed_params = 0U;
static volatile bool disarm_requested = false;

/* Parameter list streaming cursor (-1 = idle) */
static volatile int16_t param_stream_idx = -1;

/* RC Override state from ESP32S / GCS */
static uint16_t rc_channels[8] = {1500U, 1500U, 1000U, 1500U, 1000U, 1000U, 1000U, 1000U};
static systime_t last_rc_override_time = 0;
static bool rc_override_valid = false;
static float target_yaw_accum_rad = 0.0f;

/* RX Parser State */
typedef enum {
  RX_STATE_IDLE = 0,
  RX_STATE_LEN,
  RX_STATE_INCOMPAT,
  RX_STATE_COMPAT,
  RX_STATE_SEQ,
  RX_STATE_SYSID,
  RX_STATE_COMPID,
  RX_STATE_MSGID_0,
  RX_STATE_MSGID_1,
  RX_STATE_MSGID_2,
  RX_STATE_PAYLOAD,
  RX_STATE_CRC1,
  RX_STATE_CRC2
} rx_parse_state_t;

static struct {
  rx_parse_state_t state;
  uint8_t  len;
  uint8_t  incompat;
  uint8_t  compat;
  uint8_t  seq;
  uint8_t  sysid;
  uint8_t  compid;
  uint32_t msgid;
  uint8_t  payload[MAVLINK_MAX_PAYLOAD_LEN];
  uint8_t  idx;
  uint8_t  crc_lo;
} rx_parser;

static THD_WORKING_AREA(waTelemetryThread, 2048);

/**
 * @brief   Accumulates one byte into an X.25 CRC16 checksum.
 * @param[in] data  Input byte.
 * @param[in] crc   Current CRC accumulator.
 * @return  Updated CRC16 value.
 */
static inline uint16_t crc_accumulate(uint8_t data, uint16_t crc) {
  uint8_t tmp = data ^ (uint8_t)(crc & 0xFFU);
  tmp ^= (uint8_t)(tmp << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

/**
 * @brief   Looks up the MAVLink CRC_EXTRA byte for supported incoming messages.
 * @param[in] msgid  24-bit MAVLink message ID.
 * @return  CRC_EXTRA byte, or -1 if message ID is unsupported.
 */
static int16_t get_rx_crc_extra(uint32_t msgid) {
  switch (msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:            return MAV_CRC_EXTRA_HEARTBEAT;
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:   return MAV_CRC_EXTRA_PARAM_REQUEST_READ;
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:   return MAV_CRC_EXTRA_PARAM_REQUEST_LIST;
    case MAVLINK_MSG_ID_PARAM_SET:            return MAV_CRC_EXTRA_PARAM_SET;
    case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE: return MAV_CRC_EXTRA_RC_CHANNELS_OVERRIDE;
    case MAVLINK_MSG_ID_COMMAND_LONG:         return MAV_CRC_EXTRA_COMMAND_LONG;
    default:                                  return -1;
  }
}

/**
 * @brief   Encodes and transmits a MAVLink v2 packet over TELEM1 (SD2).
 * @param[in] msgid      24-bit MAVLink message ID.
 * @param[in] payload    Pointer to wire-ordered payload bytes.
 * @param[in] len        Maximum payload length before MAVLink v2 zero-trimming.
 * @param[in] crc_extra  Message-specific CRC_EXTRA seed byte.
 */
static void mavlink_send_msg(uint32_t msgid, const uint8_t *payload, uint8_t len, uint8_t crc_extra) {
  uint8_t buf[MAVLINK_HEADER_LEN_V2 + MAVLINK_MAX_PAYLOAD_LEN + 2U];

  /* MAVLink v2 trailing-zero truncation (keep at least 1 byte) */
  uint8_t trimmed_len = len;
  while (trimmed_len > 1U && payload[trimmed_len - 1U] == 0U) {
    trimmed_len--;
  }

  buf[0] = MAVLINK_STX_V2;
  buf[1] = trimmed_len;
  buf[2] = 0U; /* incompat_flags */
  buf[3] = 0U; /* compat_flags */
  buf[4] = tx_seq++;
  buf[5] = MAV_SYS_ID;
  buf[6] = MAV_COMP_ID_AUTOPILOT1;
  buf[7] = (uint8_t)(msgid & 0xFFU);
  buf[8] = (uint8_t)((msgid >> 8) & 0xFFU);
  buf[9] = (uint8_t)((msgid >> 16) & 0xFFU);

  memcpy(&buf[MAVLINK_HEADER_LEN_V2], payload, trimmed_len);

  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 1U; i < (uint16_t)(MAVLINK_HEADER_LEN_V2 + trimmed_len); i++) {
    crc = crc_accumulate(buf[i], crc);
  }
  crc = crc_accumulate(crc_extra, crc);

  buf[MAVLINK_HEADER_LEN_V2 + trimmed_len]      = (uint8_t)(crc & 0xFFU);
  buf[MAVLINK_HEADER_LEN_V2 + trimmed_len + 1U] = (uint8_t)((crc >> 8) & 0xFFU);

  size_t total = (size_t)(MAVLINK_HEADER_LEN_V2 + trimmed_len + 2U);

  /*
   * Never write a partial frame. At 57600 baud the link moves only ~115 bytes per
   * 20 ms tick; the old code used sdWriteTimeout(10 ms), which returned after a
   * partial write whenever the 256-byte TX queue was full (e.g. during the
   * parameter list burst). The ESP32S then received truncated frames, lost sync
   * and dropped/garbled everything that followed. Now a frame is either queued
   * completely or skipped and counted in tx_dropped.
   */
  chSysLock();
  size_t room = (size_t)oqGetEmptyI(&SD2.oqueue);
  chSysUnlock();
  if (room < total) {
    link_stats.tx_dropped++;
    tx_seq--; /* frame not sent: reuse its sequence number */
    return;
  }
  /* tx_seq only advances for frames really sent, so the receiver sees no false gaps */
  (void)sdWriteTimeout(&SD2, buf, total, TIME_MS2I(5));
  link_stats.tx_packets++;
}

/**
 * @brief   Converts Euler angles (roll, pitch, yaw) to a unit quaternion [w, x, y, z].
 * @param[in]  roll   Roll angle [rad].
 * @param[in]  pitch  Pitch angle [rad].
 * @param[in]  yaw    Yaw angle [rad].
 * @param[out] q      Output quaternion [w, x, y, z].
 */
static void euler_to_quat(float roll, float pitch, float yaw, float q[4]) {
  float cr = cosf(roll * 0.5f);
  float sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f);
  float sp = sinf(pitch * 0.5f);
  float cy = cosf(yaw * 0.5f);
  float sy = sinf(yaw * 0.5f);

  q[0] = cr * cp * cy + sr * sp * sy;
  q[1] = sr * cp * cy - cr * sp * sy;
  q[2] = cr * sp * cy + sr * cp * sy;
  q[3] = cr * cp * sy - sr * sp * cy;
}

/**
 * @brief   Sends MAVLink HEARTBEAT (#0) message.
 * @param[in] armed  Current vehicle armed state.
 */
static void send_heartbeat(const telem_state_t *st) {
  uint8_t p[9];
  bool armed = st->armed;
  uint32_t custom_mode = (uint32_t)st->flight_mode;
  uint8_t base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                      MAV_MODE_FLAG_MANUAL_INPUT_ENABLED |
                      ((st->flight_mode != 2U) ? MAV_MODE_FLAG_STABILIZE_ENABLED : 0U) |
                      (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0U);
  uint8_t sys_status = armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;

  memcpy(&p[0], &custom_mode, 4);
  p[4] = MAV_TYPE_QUADROTOR;
  p[5] = MAV_AUTOPILOT_GENERIC;
  p[6] = base_mode;
  p[7] = sys_status;
  p[8] = 3U; /* mavlink_version */

  mavlink_send_msg(MAVLINK_MSG_ID_HEARTBEAT, p, sizeof(p), MAV_CRC_EXTRA_HEARTBEAT);
}

/**
 * @brief   Sends MAVLink SYS_STATUS (#1) message with sensor health and battery voltage.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_sys_status(const telem_state_t *s) {
  uint8_t p[43];
  memset(p, 0, sizeof(p));

  /* MAV_SYS_STATUS_SENSOR: 1=gyro 2=accel 4=mag 8=abs_pressure 0x10000=RC */
  uint32_t present = 0x0FU | 0x10000U;
  uint32_t enabled = present;
  uint32_t health = (s->imu_healthy ? 0x03U : 0U) |
                    (s->mag_healthy ? 0x04U : 0U) |
                    (s->baro_healthy ? 0x08U : 0U) |
                    (s->rc_active ? 0x10000U : 0U);
  uint16_t load = 150U; /* 15.0% */
  uint16_t vbat = (s->battery_mv > 0U) ? s->battery_mv : UINT16_MAX;
  int16_t ibat = s->battery_current_ca;
  uint16_t drop = (uint16_t)(link_stats.rx_crc_errors & 0xFFFFU);

  memcpy(&p[0], &present, 4);
  memcpy(&p[4], &enabled, 4);
  memcpy(&p[8], &health, 4);
  memcpy(&p[12], &load, 2);
  memcpy(&p[14], &vbat, 2);
  memcpy(&p[16], &ibat, 2);
  memcpy(&p[18], &drop, 2);
  p[30] = (uint8_t)s->battery_remaining; /* battery_remaining (-1 = unknown) */

  mavlink_send_msg(MAVLINK_MSG_ID_SYS_STATUS, p, sizeof(p), MAV_CRC_EXTRA_SYS_STATUS);
}

/**
 * @brief   Sends MAVLink ATTITUDE (#30) message with actual Roll, Pitch, Yaw and rates.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_attitude(const telem_state_t *s) {
  uint8_t p[28];
  memcpy(&p[0],  &s->time_boot_ms, 4);
  memcpy(&p[4],  &s->roll_rad, 4);
  memcpy(&p[8],  &s->pitch_rad, 4);
  memcpy(&p[12], &s->yaw_rad, 4);
  memcpy(&p[16], &s->rollspeed_rad_s, 4);
  memcpy(&p[20], &s->pitchspeed_rad_s, 4);
  memcpy(&p[24], &s->yawspeed_rad_s, 4);

  mavlink_send_msg(MAVLINK_MSG_ID_ATTITUDE, p, sizeof(p), MAV_CRC_EXTRA_ATTITUDE);
}

/**
 * @brief   Sends MAVLink ATTITUDE_TARGET (#83) message with RC-commanded target Roll/Pitch/Yaw.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_attitude_target(const telem_state_t *s) {
  uint8_t p[37];
  float q[4];
  euler_to_quat(s->target_roll_rad, s->target_pitch_rad, s->target_yaw_rad, q);

  memcpy(&p[0],  &s->time_boot_ms, 4);
  memcpy(&p[4],  q, 16);
  memcpy(&p[20], &s->target_roll_rate, 4);
  memcpy(&p[24], &s->target_pitch_rate, 4);
  memcpy(&p[28], &s->target_yaw_rate, 4);
  memcpy(&p[32], &s->throttle_norm, 4);
  p[36] = 0U; /* type_mask: all fields valid */

  mavlink_send_msg(MAVLINK_MSG_ID_ATTITUDE_TARGET, p, sizeof(p), MAV_CRC_EXTRA_ATTITUDE_TARGET);
}

/**
 * @brief   Clamps a float to int16_t range [-32767, 32767].
 * @param[in] val  Input float value.
 * @return  Clamped int16_t value.
 */
static inline int16_t clamp_i16(float val) {
  if (val > 32767.0f) return 32767;
  if (val < -32767.0f) return -32767;
  return (int16_t)val;
}

/**
 * @brief   Sends MAVLink RAW_IMU (#27) message with actual scaled IMU sensor values.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_raw_imu(const telem_state_t *s) {
  uint8_t p[29];
  uint64_t time_usec = (uint64_t)s->time_boot_ms * 1000ULL;
  /* Standard MAVLink RAW_IMU units: mg (milli-g), mrad/s, mgauss */
  int16_t xacc = clamp_i16(s->accel_m_s2[0] * (1000.0f / 9.80665f));
  int16_t yacc = clamp_i16(s->accel_m_s2[1] * (1000.0f / 9.80665f));
  int16_t zacc = clamp_i16(s->accel_m_s2[2] * (1000.0f / 9.80665f));
  int16_t xgyro = clamp_i16(s->gyro_rad_s[0] * 1000.0f);
  int16_t ygyro = clamp_i16(s->gyro_rad_s[1] * 1000.0f);
  int16_t zgyro = clamp_i16(s->gyro_rad_s[2] * 1000.0f);
  int16_t xmag = clamp_i16(s->mag_gauss[0] * 1000.0f);
  int16_t ymag = clamp_i16(s->mag_gauss[1] * 1000.0f);
  int16_t zmag = clamp_i16(s->mag_gauss[2] * 1000.0f);
  int16_t temp = clamp_i16(s->imu_temp_c * 100.0f);

  memcpy(&p[0],  &time_usec, 8);
  memcpy(&p[8],  &xacc, 2);
  memcpy(&p[10], &yacc, 2);
  memcpy(&p[12], &zacc, 2);
  memcpy(&p[14], &xgyro, 2);
  memcpy(&p[16], &ygyro, 2);
  memcpy(&p[18], &zgyro, 2);
  memcpy(&p[20], &xmag, 2);
  memcpy(&p[22], &ymag, 2);
  memcpy(&p[24], &zmag, 2);
  p[26] = 0U; /* id */
  memcpy(&p[27], &temp, 2);

  mavlink_send_msg(MAVLINK_MSG_ID_RAW_IMU, p, sizeof(p), MAV_CRC_EXTRA_RAW_IMU);
}

/**
 * @brief   Sends MAVLink SCALED_PRESSURE (#29) message with Baro pressure and temperature.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_scaled_pressure(const telem_state_t *s) {
  uint8_t p[16];
  float press_diff = 0.0f;
  int16_t temp = (int16_t)(s->baro_temp_c * 100.0f);
  int16_t temp_diff = 0;

  memcpy(&p[0],  &s->time_boot_ms, 4);
  memcpy(&p[4],  &s->pressure_hpa, 4);
  memcpy(&p[8],  &press_diff, 4);
  memcpy(&p[12], &temp, 2);
  memcpy(&p[14], &temp_diff, 2);

  mavlink_send_msg(MAVLINK_MSG_ID_SCALED_PRESSURE, p, sizeof(p), MAV_CRC_EXTRA_SCALED_PRESSURE);
}

/**
 * @brief   Sends MAVLink RC_CHANNELS (#65) message with PWM channels 1..8.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_rc_channels(const telem_state_t *s) {
  uint8_t p[42];
  memset(p, 0xFF, sizeof(p)); /* Unused channels = UINT16_MAX */

  memcpy(&p[0], &s->time_boot_ms, 4);
  for (uint8_t i = 0U; i < 8U; i++) {
    memcpy(&p[4U + (i * 2U)], &s->rc_chan[i], 2);
  }
  p[40] = 8U;         /* chancount */
  p[41] = s->rc_rssi; /* rssi */

  mavlink_send_msg(MAVLINK_MSG_ID_RC_CHANNELS, p, sizeof(p), MAV_CRC_EXTRA_RC_CHANNELS);
}

/**
 * @brief   Sends MAVLink SERVO_OUTPUT_RAW (#36) with motor outputs M1..M4.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_servo_output_raw(const telem_state_t *s) {
  uint8_t p[21];
  memset(p, 0, sizeof(p));
  uint32_t time_usec = s->time_boot_ms * 1000U;
  memcpy(&p[0], &time_usec, 4);
  for (uint8_t i = 0U; i < 4U; i++) {
    memcpy(&p[4U + (i * 2U)], &s->motor_pwm[i], 2);
  }
  p[20] = 0U; /* port */
  mavlink_send_msg(MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, p, sizeof(p), MAV_CRC_EXTRA_SERVO_OUTPUT_RAW);
}

/**
 * @brief   Sends MAVLink VFR_HUD (#74) message with altitude, heading, throttle, and climb rate.
 * @param[in] s  Pointer to current telemetry state.
 */
static void send_vfr_hud(const telem_state_t *s) {
  uint8_t p[20];
  float airspeed = 0.0f;
  float groundspeed = 0.0f;
  float heading_f = s->yaw_rad * RAD2DEG_F;
  if (heading_f < 0.0f) {
    heading_f += 360.0f;
  }
  int16_t heading = (int16_t)heading_f;
  uint16_t throttle = (uint16_t)(s->throttle_norm * 100.0f);

  memcpy(&p[0],  &airspeed, 4);
  memcpy(&p[4],  &groundspeed, 4);
  memcpy(&p[8],  &s->altitude_m, 4);
  memcpy(&p[12], &s->climb_rate_m_s, 4);
  memcpy(&p[16], &heading, 2);
  memcpy(&p[18], &throttle, 2);

  mavlink_send_msg(MAVLINK_MSG_ID_VFR_HUD, p, sizeof(p), MAV_CRC_EXTRA_VFR_HUD);
}

/**
 * @brief   Sends a numeric parameter as MAVLink PARAM_VALUE (#22).
 * @param[in] id  Parameter identifier in param_mgr.
 */
static void send_param_value(param_id_t id) {
  if (id >= PARAM_COUNT) {
    return;
  }

  uint8_t p[25];
  memset(p, 0, sizeof(p));

  float val = param_get(id);
  uint16_t count = PARAM_COUNT;
  uint16_t index = (uint16_t)id;
  const char *name = param_get_name(id);

  memcpy(&p[0], &val, 4);
  memcpy(&p[4], &count, 2);
  memcpy(&p[6], &index, 2);
  strncpy((char *)&p[8], name, 16);
  p[24] = MAV_PARAM_TYPE_REAL32;

  mavlink_send_msg(MAVLINK_MSG_ID_PARAM_VALUE, p, sizeof(p), MAV_CRC_EXTRA_PARAM_VALUE);
}

/**
 * @brief   Sends a MAVLink COMMAND_ACK (#77) response.
 * @param[in] cmd     Command ID being acknowledged.
 * @param[in] result  MAV_RESULT code.
 */
static void send_command_ack(uint16_t cmd, uint8_t result) {
  uint8_t p[10];
  memset(p, 0, sizeof(p));
  memcpy(&p[0], &cmd, 2);
  p[2] = result;
  mavlink_send_msg(MAVLINK_MSG_ID_COMMAND_ACK, p, sizeof(p), MAV_CRC_EXTRA_COMMAND_ACK);
}

/**
 * @brief   Finds a parameter ID by its 16-char MAVLink param_id string.
 * @param[in] name  16-byte parameter name buffer (may not be null-terminated).
 * @return  Matching param_id_t, or PARAM_COUNT if not found.
 */
static param_id_t find_param_by_name(const char *name) {
  char buf[17];
  memcpy(buf, name, 16);
  buf[16] = '\0';

  for (int i = 0; i < PARAM_COUNT; i++) {
    if (strncmp(buf, param_get_name((param_id_t)i), 16) == 0) {
      return (param_id_t)i;
    }
  }
  return PARAM_COUNT;
}

/**
 * @brief   Dispatches a validated incoming MAVLink v2 packet.
 * @param[in] msgid    24-bit message ID.
 * @param[in] payload  Zero-padded payload buffer.
 */
static void handle_rx_packet(uint32_t msgid, const uint8_t *payload) {
  link_stats.rx_packets++;

  switch (msgid) {
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
      param_stream_idx = 0;
      break;
    }

    case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
      int16_t idx;
      memcpy(&idx, &payload[0], 2);
      if (idx >= 0 && idx < PARAM_COUNT) {
        send_param_value((param_id_t)idx);
      } else {
        param_id_t id = find_param_by_name((const char *)&payload[4]);
        if (id < PARAM_COUNT) {
          send_param_value(id);
        }
      }
      break;
    }

    case MAVLINK_MSG_ID_PARAM_SET: {
      float new_val;
      uint8_t target_sys = payload[4];
      if (target_sys != 0U && target_sys != MAV_SYS_ID) {
        break;
      }
      memcpy(&new_val, &payload[0], 4);
      if (!isfinite(new_val)) {
        break;
      }
      param_id_t id = find_param_by_name((const char *)&payload[6]);
      if (id < PARAM_COUNT) {
        param_set(id, new_val);
        param_save_all(); /* Persist hot-tuned PID parameter to FRAM */
        chSysLock();
        changed_params |= (1ULL << (uint32_t)id); /* applied by main loop (cli_apply_param) */
        chSysUnlock();
        link_stats.param_updates++;
        send_param_value(id);
      }
      break;
    }

    case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE: {
      /* Wire order: chan1..chan8 (uint16_t each at offset 0..15) */
      chSysLock();
      for (uint8_t i = 0U; i < 8U; i++) {
        uint16_t ch;
        memcpy(&ch, &payload[i * 2U], 2);
        if (ch >= 800U && ch <= 2200U) {
          rc_channels[i] = ch;
        }
      }
      last_rc_override_time = chVTGetSystemTime();
      rc_override_valid = true;
      link_stats.rc_override_active = true;
      chSysUnlock();
      break;
    }

    case MAVLINK_MSG_ID_COMMAND_LONG: {
      float param1;
      uint16_t cmd;
      memcpy(&param1, &payload[0], 4);
      memcpy(&cmd, &payload[28], 2);

      if (cmd == MAV_CMD_PREFLIGHT_STORAGE) {
        bool ok = ((int)param1 == 1) ? param_save_all() : true;
        send_command_ack(cmd, ok ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED);
      } else if (cmd == MAV_CMD_COMPONENT_ARM_DISARM) {
        /*
         * Arming stays on the RC transmitter (pre-arm checks + physical switch).
         * DISARM over the WiFi/BT link is accepted as an emergency motor stop.
         */
        if (param1 < 0.5f) {
          disarm_requested = true;
          send_command_ack(cmd, MAV_RESULT_ACCEPTED);
        } else {
          send_command_ack(cmd, MAV_RESULT_DENIED);
        }
      } else {
        send_command_ack(cmd, MAV_RESULT_UNSUPPORTED);
      }
      break;
    }

    default:
      break;
  }
}

/**
 * @brief   Feeds one byte from USART2 into the MAVLink v2 parser state machine.
 * @param[in] byte  Received UART byte.
 */
static void rx_parse_byte(uint8_t byte) {
  switch (rx_parser.state) {
    case RX_STATE_IDLE:
      if (byte == MAVLINK_STX_V2) {
        rx_parser.state = RX_STATE_LEN;
      }
      break;
    case RX_STATE_LEN:
      rx_parser.len = byte;
      rx_parser.state = RX_STATE_INCOMPAT;
      break;
    case RX_STATE_INCOMPAT:
      rx_parser.incompat = byte;
      rx_parser.state = RX_STATE_COMPAT;
      break;
    case RX_STATE_COMPAT:
      rx_parser.compat = byte;
      rx_parser.state = RX_STATE_SEQ;
      break;
    case RX_STATE_SEQ:
      rx_parser.seq = byte;
      rx_parser.state = RX_STATE_SYSID;
      break;
    case RX_STATE_SYSID:
      rx_parser.sysid = byte;
      rx_parser.state = RX_STATE_COMPID;
      break;
    case RX_STATE_COMPID:
      rx_parser.compid = byte;
      rx_parser.state = RX_STATE_MSGID_0;
      break;
    case RX_STATE_MSGID_0:
      rx_parser.msgid = (uint32_t)byte;
      rx_parser.state = RX_STATE_MSGID_1;
      break;
    case RX_STATE_MSGID_1:
      rx_parser.msgid |= ((uint32_t)byte << 8);
      rx_parser.state = RX_STATE_MSGID_2;
      break;
    case RX_STATE_MSGID_2:
      rx_parser.msgid |= ((uint32_t)byte << 16);
      rx_parser.idx = 0U;
      memset(rx_parser.payload, 0, sizeof(rx_parser.payload));
      rx_parser.state = (rx_parser.len > 0U) ? RX_STATE_PAYLOAD : RX_STATE_CRC1;
      break;
    case RX_STATE_PAYLOAD:
      rx_parser.payload[rx_parser.idx++] = byte;
      if (rx_parser.idx >= rx_parser.len) {
        rx_parser.state = RX_STATE_CRC1;
      }
      break;
    case RX_STATE_CRC1:
      rx_parser.crc_lo = byte;
      rx_parser.state = RX_STATE_CRC2;
      break;
    case RX_STATE_CRC2: {
      uint16_t rx_crc = (uint16_t)rx_parser.crc_lo | ((uint16_t)byte << 8);
      int16_t crc_extra = get_rx_crc_extra(rx_parser.msgid);
      if (crc_extra >= 0) {
        uint16_t calc_crc = 0xFFFFU;
        calc_crc = crc_accumulate(rx_parser.len, calc_crc);
        calc_crc = crc_accumulate(rx_parser.incompat, calc_crc);
        calc_crc = crc_accumulate(rx_parser.compat, calc_crc);
        calc_crc = crc_accumulate(rx_parser.seq, calc_crc);
        calc_crc = crc_accumulate(rx_parser.sysid, calc_crc);
        calc_crc = crc_accumulate(rx_parser.compid, calc_crc);
        calc_crc = crc_accumulate((uint8_t)(rx_parser.msgid & 0xFFU), calc_crc);
        calc_crc = crc_accumulate((uint8_t)((rx_parser.msgid >> 8) & 0xFFU), calc_crc);
        calc_crc = crc_accumulate((uint8_t)((rx_parser.msgid >> 16) & 0xFFU), calc_crc);
        for (uint8_t i = 0U; i < rx_parser.len; i++) {
          calc_crc = crc_accumulate(rx_parser.payload[i], calc_crc);
        }
        calc_crc = crc_accumulate((uint8_t)crc_extra, calc_crc);

        if (calc_crc == rx_crc) {
          handle_rx_packet(rx_parser.msgid, rx_parser.payload);
        } else {
          link_stats.rx_crc_errors++;
        }
      }
      rx_parser.state = RX_STATE_IDLE;
      break;
    }
    default:
      rx_parser.state = RX_STATE_IDLE;
      break;
  }
}

/**
 * @brief   Autonomous 50 Hz Telemetry TX/RX thread on TELEM1 (USART2).
 */
static THD_FUNCTION(TelemetryThread, arg) {
  (void)arg;
  chRegSetThreadName("telem1_mav");

  uint32_t tick = 0U;

  while (true) {
    /* 1. Drain all pending RX bytes from ESP32S without blocking */
    while (true) {
      msg_t c = sdGetTimeout(&SD2, TIME_IMMEDIATE);
      if (c < Q_OK) {
        break;
      }
      rx_parse_byte((uint8_t)c);
    }

    /* 2. Copy latest flight state atomically */
    telem_state_t snap;
    chSysLock();
    snap = shared_state;
    chSysUnlock();

    /*
     * Link budget @ 57600 baud = ~5760 B/s (frame = payload + 12 bytes):
     *   25 Hz ATTITUDE(40) + ATTITUDE_TARGET(49)          ~2225 B/s
     *   10 Hz RAW_IMU(41) + RC_CHANNELS(54) + VFR_HUD(32)  ~1270 B/s
     *    5 Hz SCALED_PRESSURE(28) + SERVO_OUTPUT_RAW(33)    ~305 B/s
     *    1 Hz HEARTBEAT(21) + SYS_STATUS(55)                  ~76 B/s
     *   param list: 1 PARAM_VALUE(37) per tick (50 Hz)    ~1850 B/s (only while listing)
     *   total ~5730 B/s worst case; anything that would not fit is skipped whole.
     */
    /* 3. Heartbeat first so the bridge/GCS always sees the vehicle (1 Hz) */
    if ((tick % 50U) == 0U) {
      send_heartbeat(&snap);
      send_sys_status(&snap);
    }

    /* 4. High-rate streams (25 Hz = every 2nd 50 Hz tick) */
    if ((tick % 2U) == 0U) {
      send_attitude(&snap);
      send_attitude_target(&snap);
    }

    /* 5. Medium-rate streams (10 Hz = every 5th tick, phase-shifted from 25 Hz bursts) */
    if ((tick % 5U) == 1U) {
      send_raw_imu(&snap);
      send_rc_channels(&snap);
      send_vfr_hud(&snap);
    }

    /* 6. Low-rate streams (5 Hz) */
    if ((tick % 10U) == 3U) {
      send_scaled_pressure(&snap);
      send_servo_output_raw(&snap);
    }

    /* 7. Stream queued parameter list (1 per tick, only when the TX queue has room) */
    if (param_stream_idx >= 0) {
      if (param_stream_idx < PARAM_COUNT) {
        uint32_t dropped_before = link_stats.tx_dropped;
        send_param_value((param_id_t)param_stream_idx);
        if (link_stats.tx_dropped == dropped_before) {
          param_stream_idx++; /* advance only if it was actually queued */
        }
      } else {
        param_stream_idx = -1;
      }
    }

    tick++;
    chThdSleepMilliseconds(20); /* 50 Hz cycle */
  }
}

void mavlink_telem_init(void) {
  memset(&shared_state, 0, sizeof(shared_state));
  memset(&link_stats, 0, sizeof(link_stats));
  memset(&rx_parser, 0, sizeof(rx_parser));

  sdStart(&SD2, &telem1_cfg);
}

void mavlink_telem_start_thread(void) {
  chThdCreateStatic(waTelemetryThread, sizeof(waTelemetryThread),
                    NORMALPRIO, TelemetryThread, NULL);
}

void mavlink_telem_update_state(const telem_state_t *state) {
  if (state == NULL) {
    return;
  }
  chSysLock();
  shared_state = *state;
  chSysUnlock();
  vehicle_armed = state->armed;
}

void mavlink_telem_get_rc_setpoints(float *roll_rad, float *pitch_rad, float *yaw_rad,
                                    float *throttle_norm, uint16_t rc_raw[8]) {
  chSysLock();
  if (rc_override_valid &&
      chTimeDiffX(last_rc_override_time, chVTGetSystemTime()) > TIME_MS2I(RC_OVERRIDE_TIMEOUT_MS)) {
    rc_override_valid = false;
    link_stats.rc_override_active = false;
    rc_channels[0] = 1500U;
    rc_channels[1] = 1500U;
    rc_channels[2] = 1000U;
    rc_channels[3] = 1500U;
  }

  uint16_t ch1 = rc_channels[0];
  uint16_t ch2 = rc_channels[1];
  uint16_t ch3 = rc_channels[2];
  uint16_t ch4 = rc_channels[3];
  if (rc_raw != NULL) {
    memcpy(rc_raw, rc_channels, sizeof(uint16_t) * 8U);
  }
  chSysUnlock();

  float max_ang_rad = param_get(PARAM_MC_MAX_ANGLE_DEG) * DEG2RAD_F;
  float deadband = param_get(PARAM_RC_DEADBAND);

  float norm_r = ((float)ch1 - 1500.0f) / 500.0f;
  float norm_p = ((float)ch2 - 1500.0f) / 500.0f;
  float norm_y = ((float)ch4 - 1500.0f) / 500.0f;
  float thr    = ((float)ch3 - 1000.0f) / 1000.0f;

  if (fabsf(norm_r) < deadband) norm_r = 0.0f;
  if (fabsf(norm_p) < deadband) norm_p = 0.0f;
  if (fabsf(norm_y) < deadband) norm_y = 0.0f;
  if (thr < 0.0f) thr = 0.0f;
  if (thr > 1.0f) thr = 1.0f;

  /* Integrate yaw stick into target yaw angle (dt = 0.02s at 50Hz) */
  float max_yaw_rate_rad = param_get(PARAM_MC_YAWRATE_MAX) * DEG2RAD_F;
  target_yaw_accum_rad += norm_y * max_yaw_rate_rad * 0.02f;
  if (target_yaw_accum_rad > 3.14159265f)  target_yaw_accum_rad -= 6.28318530f;
  if (target_yaw_accum_rad < -3.14159265f) target_yaw_accum_rad += 6.28318530f;

  if (roll_rad != NULL)      *roll_rad      = norm_r * max_ang_rad;
  if (pitch_rad != NULL)     *pitch_rad     = norm_p * max_ang_rad;
  if (yaw_rad != NULL)       *yaw_rad       = target_yaw_accum_rad;
  if (throttle_norm != NULL) *throttle_norm = thr;
}

bool mavlink_telem_is_armed(void) {
  return vehicle_armed;
}

uint64_t mavlink_telem_take_param_changes(void) {
  chSysLock();
  uint64_t c = changed_params;
  changed_params = 0U;
  chSysUnlock();
  return c;
}

bool mavlink_telem_take_disarm_request(void) {
  bool r = disarm_requested;
  disarm_requested = false;
  return r;
}

void mavlink_telem_get_stats(telem_stats_t *out_stats) {
  if (out_stats == NULL) {
    return;
  }
  chSysLock();
  *out_stats = link_stats;
  chSysUnlock();
}
