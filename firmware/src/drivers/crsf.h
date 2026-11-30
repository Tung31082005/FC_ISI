/**
 * @file    crsf.h
 * @brief   CRSF (ExpressLRS 3.x / TBS Crossfire) Receiver Protocol Driver.
 * @details Pure C99 parser (CRC-8 DVB-S2 0xD5 + 11-bit packed 16-channel decoder)
 *          running over Pixhawk TELEM2 (USART3 @ 420000 bps).
 */

#ifndef CRSF_H
#define CRSF_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CRSF_BAUDRATE                 420000U
#define CRSF_MAX_FRAME_SIZE           64U
#define CRSF_MAX_CHANNELS             16U

#define CRSF_SYNC_BYTE                0xC8U
#define CRSF_FRAMETYPE_GPS            0x02U
#define CRSF_FRAMETYPE_VARIO          0x07U
#define CRSF_FRAMETYPE_BATTERY        0x08U
#define CRSF_FRAMETYPE_BARO_ALT       0x09U
#define CRSF_FRAMETYPE_LINK_STATS     0x14U
#define CRSF_FRAMETYPE_RC_CHANNELS    0x16U
#define CRSF_FRAMETYPE_ATTITUDE       0x1EU
#define CRSF_FRAMETYPE_FLIGHT_MODE    0x21U

#define CRSF_RC_PAYLOAD_LEN           22U
#define CRSF_LINK_STATS_PAYLOAD_LEN   10U

typedef struct {
  uint16_t pwm[CRSF_MAX_CHANNELS];    /**< Decoded channel pulses [900..2100] us */
  uint8_t  channel_count;             /**< 16 when valid CRSF RC frame received */
  uint8_t  link_quality;              /**< Uplink LQ 0..100 % */
  int8_t   rssi_dbm;                  /**< Uplink RSSI in dBm (negative) */
  int8_t   snr_db;                    /**< Uplink SNR in dB */
  uint32_t frame_count;               /**< Total valid RC frames decoded */
  uint32_t crc_error_count;           /**< Total frames rejected by CRC-8 */
  uint32_t last_frame_ms;             /**< Timestamp of last valid RC frame */
  bool     link_up;                   /**< True if valid RC frames received recently */
} crsf_state_t;

void crsf_init(void);

/**
 * @brief Feed raw bytes (e.g. from TELEM2 UART or unit test) into the CRSF parser.
 */
void crsf_parse_bytes(const uint8_t *buf, size_t len, uint32_t now_ms);

/**
 * @brief Poll TELEM2 (USART3) non-blockingly and update CRSF state.
 */
void crsf_poll(void);

/**
 * @brief Get snapshot of latest CRSF receiver state.
 */
void crsf_get_state(crsf_state_t *out);

/**
 * @brief Compute CRSF CRC-8 (DVB-S2 polynomial 0xD5).
 */
uint8_t crsf_crc8(const uint8_t *data, size_t len);

/* CRSF Telemetry Frame Encoders (returns total frame bytes, 0 on error) */
size_t crsf_encode_attitude(uint8_t *out, float pitch_rad, float roll_rad, float yaw_rad);
size_t crsf_encode_battery(uint8_t *out, float voltage_v, float current_a, uint32_t mah, uint8_t pct);
size_t crsf_encode_vario(uint8_t *out, float vz_ms);
size_t crsf_encode_baro_alt(uint8_t *out, float alt_m);
size_t crsf_encode_flight_mode(uint8_t *out, const char *mode_str);
size_t crsf_encode_gps(uint8_t *out, int32_t lat_1e7, int32_t lon_1e7,
                       float speed_ms, float heading_deg, float alt_m, uint8_t sats);

/**
 * @brief Staggered 50Hz CRSF Telemetry TX scheduler over TELEM2 (USART3).
 */
void crsf_send_telemetry_50hz(void);

#ifdef __cplusplus
}
#endif

#endif /* CRSF_H */
