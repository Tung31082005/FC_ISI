/**
 * @file    mavlink_service.h
 * @brief   MAVLink v2 Telemetry & Command Service for TELEM1 (57600 bps).
 * @details Implements:
 *            - Tiered Rate Scheduler (1Hz Heartbeat, ~16.7Hz Attitude, 5Hz GPS/HUD, 2Hz Sys/RC)
 *            - Paced Parameter Streaming (2 params / 20ms cycle for PARAM_REQUEST_LIST)
 *            - Safety-gated PARAM_SET (isfinite + clamp) & COMMAND_LONG (safety_arm/disarm)
 */

#ifndef MAVLINK_SERVICE_H
#define MAVLINK_SERVICE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t tx_packets;
  uint32_t rx_packets;
  uint32_t rx_crc_errors;
  bool     param_stream_active;
} mavlink_service_stats_t;

/**
 * @brief Initialize MAVLink v2 service state.
 */
void mavlink_service_init(void);

/**
 * @brief Run one 50Hz (20ms) service iteration: non-blocking RX parse, paced param stream, and rate-scheduled TX.
 * @param uptime_ms System uptime in milliseconds.
 */
void mavlink_service_poll_50hz(uint32_t uptime_ms);

/**
 * @brief Retrieve diagnostic counters for CLI/debug inspection.
 */
void mavlink_service_get_stats(mavlink_service_stats_t *out);

#ifdef __cplusplus
}
#endif

#endif /* MAVLINK_SERVICE_H */
