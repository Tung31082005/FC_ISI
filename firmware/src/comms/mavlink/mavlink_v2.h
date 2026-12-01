/**
 * @file    mavlink_v2.h
 * @brief   Minimal Zero-Heap MAVLink v2 Protocol Core (Encoder & Byte-by-Byte Parser).
 * @details Designed for STM32F427VIT6 @ 168MHz (ChibiOS RTOS) over TELEM1 (USART2 @ 57600 bps).
 *          Implements MAVLink v2 wire format (0xFD, trailing-zero trimming, X.25 CRC-16 + CRC_EXTRA).
 */

#ifndef MAVLINK_V2_H
#define MAVLINK_V2_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAVLINK_V2_STX              0xFDU
#define MAVLINK_V2_HEADER_LEN       10U
#define MAVLINK_V2_CHECKSUM_LEN     2U
#define MAVLINK_V2_MAX_PAYLOAD_LEN  64U
#define MAVLINK_V2_MAX_PACKET_LEN   (MAVLINK_V2_HEADER_LEN + MAVLINK_V2_MAX_PAYLOAD_LEN + MAVLINK_V2_CHECKSUM_LEN)

/* Core Message IDs */
#define MAV_MSG_ID_HEARTBEAT            0U
#define MAV_MSG_ID_SYS_STATUS           1U
#define MAV_MSG_ID_PARAM_REQUEST_LIST   21U
#define MAV_MSG_ID_PARAM_VALUE          22U
#define MAV_MSG_ID_PARAM_SET            23U
#define MAV_MSG_ID_ATTITUDE             30U
#define MAV_MSG_ID_GLOBAL_POSITION_INT  33U
#define MAV_MSG_ID_SERVO_OUTPUT_RAW     36U
#define MAV_MSG_ID_RC_CHANNELS          65U
#define MAV_MSG_ID_VFR_HUD              74U
#define MAV_MSG_ID_COMMAND_LONG         76U
#define MAV_MSG_ID_COMMAND_ACK          77U
#define MAV_MSG_ID_ATTITUDE_TARGET      83U

/* Common Enumerations */
#define MAV_TYPE_QUADROTOR              2U
#define MAV_AUTOPILOT_GENERIC           0U
#define MAV_MODE_FLAG_CUSTOM_MODE_EN    0x01U
#define MAV_MODE_FLAG_MANUAL_INPUT_EN   0x40U
#define MAV_MODE_FLAG_SAFETY_ARMED      0x80U
#define MAV_STATE_STANDBY               3U
#define MAV_STATE_ACTIVE                4U
#define MAV_STATE_CRITICAL              5U
#define MAV_PARAM_TYPE_REAL32           9U
#define MAV_CMD_NAV_LAND                21U
#define MAV_CMD_PREFLIGHT_STORAGE       245U
#define MAV_CMD_COMPONENT_ARM_DISARM    400U
#define MAV_RESULT_ACCEPTED             0U
#define MAV_RESULT_TEMPORARILY_REJECTED 1U
#define MAV_RESULT_DENIED               2U
#define MAV_RESULT_UNSUPPORTED          3U
#define MAV_RESULT_FAILED               4U

typedef struct {
  uint8_t  len;
  uint8_t  incompat_flags;
  uint8_t  compat_flags;
  uint8_t  seq;
  uint8_t  sysid;
  uint8_t  compid;
  uint32_t msgid;
  uint8_t  payload[MAVLINK_V2_MAX_PAYLOAD_LEN];
} mavlink_v2_msg_t;

typedef enum {
  MAV_PARSE_IDLE = 0,
  MAV_PARSE_LEN,
  MAV_PARSE_INCOMPAT,
  MAV_PARSE_COMPAT,
  MAV_PARSE_SEQ,
  MAV_PARSE_SYSID,
  MAV_PARSE_COMPID,
  MAV_PARSE_MSGID_0,
  MAV_PARSE_MSGID_1,
  MAV_PARSE_MSGID_2,
  MAV_PARSE_PAYLOAD,
  MAV_PARSE_CRC_L,
  MAV_PARSE_CRC_H
} mavlink_parse_state_t;

typedef struct {
  mavlink_parse_state_t state;
  uint8_t               payload_idx;
  uint16_t              crc_calc;
  uint8_t               crc_l;
  uint32_t              rx_ok_count;
  uint32_t              rx_crc_err_count;
  mavlink_v2_msg_t      msg;
} mavlink_v2_parser_t;

typedef struct {
  float    param_value;
  uint16_t command; /* unused, kept clear */
  uint8_t  target_system;
  uint8_t  target_component;
  char     param_id[17]; /* null-terminated copy */
  uint8_t  param_type;
} mavlink_param_set_t;

typedef struct {
  float    param[7];
  uint16_t command;
  uint8_t  target_system;
  uint8_t  target_component;
  uint8_t  confirmation;
} mavlink_command_long_t;

void mavlink_v2_parser_init(mavlink_v2_parser_t *p);
bool mavlink_v2_parse_char(mavlink_v2_parser_t *p, uint8_t b, mavlink_v2_msg_t *out_msg);
uint8_t mavlink_v2_crc_extra(uint32_t msgid);

/* Generic MAVLink v2 Packet Serializer (returns total packet bytes) */
size_t mavlink_v2_pack(uint8_t *out_buf,
                       uint8_t sysid,
                       uint8_t compid,
                       uint8_t *seq,
                       uint32_t msgid,
                       const uint8_t *payload,
                       uint8_t full_payload_len);

/* Typed Encoders */
/** ATTITUDE_TARGET (#83): q = setpoint attitude, body rates = rate setpoint [rad/s], thrust [0..1] */
size_t mavlink_v2_encode_attitude_target(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                         uint32_t time_boot_ms, const float q[4],
                                         float roll_rate, float pitch_rate, float yaw_rate,
                                         float thrust);
/** SERVO_OUTPUT_RAW (#36): motor outputs [us] on channels 1..4 (others 0) */
size_t mavlink_v2_encode_servo_output_raw(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                          uint32_t time_usec, const uint16_t servo[4]);
size_t mavlink_v2_encode_heartbeat(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                   uint32_t custom_mode, uint8_t type, uint8_t autopilot,
                                   uint8_t base_mode, uint8_t system_status);

size_t mavlink_v2_encode_sys_status(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                    uint32_t sensors_present, uint32_t sensors_enabled,
                                    uint32_t sensors_health, uint16_t load_permill,
                                    uint16_t voltage_mv, int16_t current_ca,
                                    int8_t battery_remaining);

size_t mavlink_v2_encode_attitude(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                  uint32_t time_boot_ms, float roll, float pitch, float yaw,
                                  float rollspeed, float pitchspeed, float yawspeed);

size_t mavlink_v2_encode_global_position_int(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                             uint32_t time_boot_ms, int32_t lat_e7, int32_t lon_e7,
                                             int32_t alt_mm, int32_t rel_alt_mm,
                                             int16_t vx_cms, int16_t vy_cms, int16_t vz_cms,
                                             uint16_t hdg_cdeg);

size_t mavlink_v2_encode_rc_channels(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                     uint32_t time_boot_ms, const uint16_t channels[16],
                                     uint8_t chancount, uint8_t rssi);

size_t mavlink_v2_encode_vfr_hud(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                 float airspeed, float groundspeed, int16_t heading_deg,
                                 uint16_t throttle_pct, float alt_m, float climb_ms);

size_t mavlink_v2_encode_param_value(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                     const char *param_id, float param_value, uint8_t param_type,
                                     uint16_t param_count, uint16_t param_index);

size_t mavlink_v2_encode_command_ack(uint8_t *out, uint8_t sysid, uint8_t compid, uint8_t *seq,
                                     uint16_t command, uint8_t result);

/* Typed Decoders (handle MAVLink v2 trailing-zero trimmed payloads safely) */
bool mavlink_v2_decode_param_set(const mavlink_v2_msg_t *msg, mavlink_param_set_t *out);
bool mavlink_v2_decode_command_long(const mavlink_v2_msg_t *msg, mavlink_command_long_t *out);

#ifdef __cplusplus
}
#endif

#endif /* MAVLINK_V2_H */
