/**
 * @file    mavlink_service.c
 * @brief   MAVLink v2 Telemetry & Command Service Implementation (Zero-Heap, Non-Blocking).
 */

#include "mavlink_service.h"
#include "mavlink_v2.h"
#include "telemetry.h"
#include "param_mgr.h"
#include "safety.h"
#include "flight_controller.h"
#include "mahony_ahrs.h"
#include "altitude_kf.h"
#include "gps.h"
#include "battery.h"
#include "rc_input.h"
#include <math.h>
#include <string.h>

#define MAV_SYS_ID          1U
#define MAV_COMP_ID         1U
#define PARAMS_PER_CYCLE    4U

static mavlink_v2_parser_t parser;
static uint8_t             tx_seq = 0U;
static uint32_t            tick_50hz = 0U;
static uint32_t            tx_pkt_count = 0U;
static bool                param_stream_active = false;
static uint16_t            param_stream_idx = 0U;

static void send_pkt(const uint8_t *buf, size_t len) {
  if (len > 0U) {
    telemetry_write(TELEM_PORT_1, buf, len);
    tx_pkt_count++;
  }
}

static void handle_param_set(const mavlink_v2_msg_t *msg) {
  mavlink_param_set_t ps;
  if (!mavlink_v2_decode_param_set(msg, &ps)) {
    return;
  }
  if (!isfinite(ps.param_value)) {
    return;
  }

  for (uint16_t i = 0U; i < (uint16_t)PARAM_COUNT; i++) {
    const param_entry_t *entry = param_get_entry((param_id_t)i);
    if (entry == NULL || entry->name == NULL) continue;

    if (strncmp(entry->name, ps.param_id, 16U) == 0) {
      float v = ps.param_value;
      if (v < entry->min_val) v = entry->min_val;
      if (v > entry->max_val) v = entry->max_val;

      param_set((param_id_t)i, v);
      flight_controller_sync_params();

      uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];
      size_t n = mavlink_v2_encode_param_value(
          tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
          entry->name, param_get((param_id_t)i), MAV_PARAM_TYPE_REAL32,
          (uint16_t)PARAM_COUNT, i);
      send_pkt(tx_buf, n);
      break;
    }
  }
}

static void handle_command_long(const mavlink_v2_msg_t *msg) {
  mavlink_command_long_t cmd;
  if (!mavlink_v2_decode_command_long(msg, &cmd)) {
    return;
  }

  uint8_t result = MAV_RESULT_UNSUPPORTED;

  if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM) {
    if (cmd.param[0] > 0.5f) {
      safety_prearm_error_t err = PREARM_OK;
      if (safety_arm(&err)) {
        result = MAV_RESULT_ACCEPTED;
      } else {
        result = MAV_RESULT_TEMPORARILY_REJECTED;
      }
    } else {
      safety_disarm();
      result = MAV_RESULT_ACCEPTED;
    }
  }

  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];
  size_t n = mavlink_v2_encode_command_ack(
      tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, cmd.command, result);
  send_pkt(tx_buf, n);
}

static void process_rx(void) {
  uint8_t rx_buf[64];
  size_t n = telemetry_read(TELEM_PORT_1, rx_buf, sizeof(rx_buf), TIME_IMMEDIATE);
  mavlink_v2_msg_t msg;

  for (size_t i = 0U; i < n; i++) {
    if (mavlink_v2_parse_char(&parser, rx_buf[i], &msg)) {
      if (msg.msgid == MAV_MSG_ID_PARAM_REQUEST_LIST) {
        param_stream_active = true;
        param_stream_idx = 0U;
      } else if (msg.msgid == MAV_MSG_ID_PARAM_SET) {
        handle_param_set(&msg);
      } else if (msg.msgid == MAV_MSG_ID_COMMAND_LONG) {
        handle_command_long(&msg);
      }
    }
  }
}

static void step_param_stream(void) {
  if (!param_stream_active) return;

  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];
  for (uint8_t k = 0U; k < PARAMS_PER_CYCLE; k++) {
    if (param_stream_idx >= (uint16_t)PARAM_COUNT) {
      param_stream_active = false;
      break;
    }
    const param_entry_t *entry = param_get_entry((param_id_t)param_stream_idx);
    if (entry != NULL && entry->name != NULL) {
      size_t n = mavlink_v2_encode_param_value(
          tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
          entry->name, entry->val, MAV_PARAM_TYPE_REAL32,
          (uint16_t)PARAM_COUNT, param_stream_idx);
      send_pkt(tx_buf, n);
    }
    param_stream_idx++;
    if (param_stream_idx >= (uint16_t)PARAM_COUNT) {
      param_stream_active = false;
      break;
    }
  }
}

void mavlink_service_init(void) {
  mavlink_v2_parser_init(&parser);
  tx_seq = 0U;
  tick_50hz = 0U;
  tx_pkt_count = 0U;
  param_stream_active = false;
  param_stream_idx = 0U;
}

void mavlink_service_poll_50hz(uint32_t uptime_ms) {
  uint8_t tx_buf[MAVLINK_V2_MAX_PACKET_LEN];

  /* 1. Non-blocking RX & Command handling */
  process_rx();

  /* 2. Paced Parameter Streaming (2 params / 20ms) */
  step_param_stream();

  /* 3. Tiered Rate Scheduler (Staggered phases to avoid UART TX bursts @ 57600 bps) */
  /* 1 Hz: HEARTBEAT (#0) */
  if ((tick_50hz % 50U) == 0U) {
    flight_controller_status_t fc;
    rc_input_data_t rc;
    flight_controller_get_status(&fc);
    rc_input_get_data(&rc);
    uint8_t base_mode = MAV_MODE_FLAG_CUSTOM_MODE_EN |
                        (rc.active ? MAV_MODE_FLAG_MANUAL_INPUT_EN : 0U) |
                        (fc.is_armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0U);
    uint8_t sys_state = fc.is_armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
    size_t n = mavlink_v2_encode_heartbeat(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        (uint32_t)fc.mode, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
        base_mode, sys_state);
    send_pkt(tx_buf, n);
  }

  /* 50 Hz: ATTITUDE (#30) */
  {
    ahrs_state_t ahrs;
    if (mahony_ahrs_get_state(&ahrs)) {
      size_t n = mavlink_v2_encode_attitude(
          tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, uptime_ms,
          ahrs.euler.roll, ahrs.euler.pitch, ahrs.euler.yaw,
          ahrs.rates_body[0], ahrs.rates_body[1], ahrs.rates_body[2]);
      send_pkt(tx_buf, n);
    }
  }

  /* 10 Hz (staggered phase 1): GLOBAL_POSITION_INT (#33) */
  if ((tick_50hz % 5U) == 1U) {
    gps_data_t gps;
    ahrs_state_t ahrs;
    altitude_state_t alt;
    gps_get_data(&gps);
    bool have_ahrs = mahony_ahrs_get_state(&ahrs);
    bool have_alt = altitude_kf_get_state(&alt);
    float hdg = have_ahrs ? ahrs.yaw_deg : 0.0f;
    while (hdg < 0.0f) hdg += 360.0f;
    while (hdg >= 360.0f) hdg -= 360.0f;
    uint16_t hdg_cdeg = have_ahrs ? (uint16_t)(hdg * 100.0f) : 65535U;
    int32_t rel_mm = have_alt ? (int32_t)(alt.height_m * 1000.0f) : 0;
    size_t n = mavlink_v2_encode_global_position_int(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq, uptime_ms,
        gps.lat_raw_1e7, gps.lon_raw_1e7,
        (int32_t)(gps.altitude_msl_m * 1000.0f), rel_mm,
        (int16_t)(gps.vel_ned[0] * 100.0f),
        (int16_t)(gps.vel_ned[1] * 100.0f),
        (int16_t)(gps.vel_ned[2] * 100.0f),
        hdg_cdeg);
    send_pkt(tx_buf, n);
  }

  /* 10 Hz (staggered phase 3): VFR_HUD (#74) */
  if ((tick_50hz % 5U) == 3U) {
    ahrs_state_t ahrs;
    altitude_state_t alt;
    gps_data_t gps;
    rc_input_data_t rc;
    bool have_ahrs = mahony_ahrs_get_state(&ahrs);
    bool have_alt = altitude_kf_get_state(&alt);
    gps_get_data(&gps);
    rc_input_get_data(&rc);
    float hdg = have_ahrs ? ahrs.yaw_deg : 0.0f;
    if (hdg < 0.0f) hdg += 360.0f;
    uint16_t thr_pct = rc.active ? (uint16_t)(rc.throttle * 100.0f) : 0U;
    if (thr_pct > 100U) thr_pct = 100U;
    size_t n = mavlink_v2_encode_vfr_hud(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        0.0f, gps.ground_speed_m_s, (int16_t)hdg, thr_pct,
        have_alt ? alt.height_m : 0.0f,
        have_alt ? alt.climb_rate_ms : 0.0f);
    send_pkt(tx_buf, n);
  }

  /* 2 Hz (staggered phase 3): SYS_STATUS (#1) */
  if ((tick_50hz % 25U) == 3U) {
    battery_data_t batt;
    battery_get_data(&batt);
    float v_clamped = (batt.voltage_v > 0.0f) ? batt.voltage_v : 0.0f;
    uint16_t mv = batt.connected ? (uint16_t)(v_clamped * 1000.0f) : 0U;
    int16_t ca = batt.connected ? (int16_t)(batt.current_a * 100.0f) : -1;
    int8_t rem = batt.connected ? (int8_t)batt.percentage : -1;
    uint32_t sens_mask = 0x07U; /* Gyro + Accel + Mag */
    size_t n = mavlink_v2_encode_sys_status(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        sens_mask, sens_mask, sens_mask, 200U, mv, ca, rem);
    send_pkt(tx_buf, n);
  }

  /* 10 Hz (staggered phase 4): RC_CHANNELS (#65) */
  if ((tick_50hz % 5U) == 4U) {
    rc_input_data_t rc;
    rc_input_get_data(&rc);
    uint8_t rssi = (rc.rssi > 254U) ? 254U : (uint8_t)rc.rssi;
    size_t n = mavlink_v2_encode_rc_channels(
        tx_buf, MAV_SYS_ID, MAV_COMP_ID, &tx_seq,
        uptime_ms, rc.raw_pwm, rc.channel_count, rssi);
    send_pkt(tx_buf, n);
  }

  tick_50hz++;
}

void mavlink_service_get_stats(mavlink_service_stats_t *out) {
  if (out == NULL) return;
  out->tx_packets          = tx_pkt_count;
  out->rx_packets          = parser.rx_ok_count;
  out->rx_crc_errors       = parser.rx_crc_err_count;
  out->param_stream_active = param_stream_active;
}
