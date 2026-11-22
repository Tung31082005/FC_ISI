/**
 * @file    rc_input.h
 * @brief   RC Input (Receiver & Pilot Commands) Processing Module.
 *          Decodes raw pulses from PX4IO (PPM/SBUS/DSM), provides normalized
 *          control sticks (Roll, Pitch, Yaw [-1..1], Throttle [0..1]),
 *          debounced switch positions, signal loss detection, and failsafe.
 */

#ifndef RC_INPUT_H
#define RC_INPUT_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RC_MAX_CHANNELS             16U

/*
 * Standard AETR Channel Mapping
 */
#define RC_CHAN_ROLL                0U  /* Ch 1: Roll / Aileron */
#define RC_CHAN_PITCH               1U  /* Ch 2: Pitch / Elevator */
#define RC_CHAN_THROTTLE            2U  /* Ch 3: Throttle */
#define RC_CHAN_YAW                 3U  /* Ch 4: Yaw / Rudder */
#define RC_CHAN_ARM                 4U  /* Ch 5 (Aux 1): Arm Switch */
#define RC_CHAN_MODE                5U  /* Ch 6 (Aux 2): Flight Mode Switch */
#define RC_CHAN_AUX3                6U  /* Ch 7 (Aux 3) */
#define RC_CHAN_AUX4                7U  /* Ch 8 (Aux 4) */

/*
 * Pulse Width Bounds & Deadbands (microseconds)
 */
#define RC_PWM_MIN                  1000U
#define RC_PWM_MID                  1500U
#define RC_PWM_MAX                  2000U
#define RC_STICK_DEADBAND_US        20U   /* ±20µs deadband around center */
#define RC_THROTTLE_DEADBAND_US     50U   /* Bottom deadband: 1000-1050µs = 0% */

/* Switch Position Thresholds */
#define RC_SWITCH_LOW_THRESH        1300U
#define RC_SWITCH_HIGH_THRESH       1700U

/* Signal Loss Timeout */
#define RC_TIMEOUT_MS               500U

/* Switch States */
typedef enum {
  RC_SWITCH_LOW   = 0,
  RC_SWITCH_MID   = 1,
  RC_SWITCH_HIGH  = 2
} rc_switch_state_t;

/* RC Link Status */
typedef enum {
  RC_STATUS_DISCONNECTED = 0, /* No receiver detected */
  RC_STATUS_OK,               /* Receiving valid frames */
  RC_STATUS_FAILSAFE,         /* Receiver reports failsafe */
  RC_STATUS_TIMEOUT           /* Signal lost (timeout > 500ms) */
} rc_status_t;

/*
 * Normalized RC Data Snapshot
 */
typedef struct {
  rc_status_t       status;
  bool              active;             /* true if receiver online and valid */
  bool              failsafe;           /* true if receiver reports failsafe */
  uint8_t           channel_count;      /* Number of valid channels */
  uint8_t           protocol;           /* 0: None, 1: PPM, 2: DSM, 3: SBUS */
  uint16_t          rssi;               /* Normalized RSSI (0..255) */
  uint32_t          frame_count;        /* Total frames received */
  uint32_t          lost_frame_count;   /* Total dropped frames */
  uint32_t          last_frame_ms;      /* Timestamp of last valid frame */
  uint16_t          raw_pwm[RC_MAX_CHANNELS]; /* Raw PWM pulses (microseconds) */

  /* Normalized Stick Commands */
  float             roll;               /* -1.0 (Left) to +1.0 (Right) */
  float             pitch;              /* -1.0 (Down/Back) to +1.0 (Up/Fwd) */
  float             yaw;                /* -1.0 (CCW) to +1.0 (CW) */
  float             throttle;           /* 0.0 (0%) to 1.0 (100%) */

  /* Decoded Auxiliary Switches */
  rc_switch_state_t arm_switch;         /* LOW = Disarm, HIGH = Arm */
  rc_switch_state_t mode_switch;        /* LOW / MID / HIGH */
  rc_switch_state_t aux3_switch;        /* LOW / MID / HIGH */
  rc_switch_state_t aux4_switch;        /* LOW / MID / HIGH */
} rc_input_data_t;

/*
 * Public API Functions
 */
void rc_input_init(void);
void rc_input_update(void);
void rc_input_get_data(rc_input_data_t *out);
bool rc_input_is_active(void);
bool rc_input_is_armed(void);
const char *rc_input_get_protocol_name(uint8_t protocol);
const char *rc_input_get_status_name(rc_status_t status);

#ifdef __cplusplus
}
#endif

#endif /* RC_INPUT_H */
