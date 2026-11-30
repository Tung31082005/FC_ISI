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
#define CRSF_FRAMETYPE_LINK_STATS     0x14U
#define CRSF_FRAMETYPE_RC_CHANNELS    0x16U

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

#ifdef __cplusplus
}
#endif

#endif /* CRSF_H */
