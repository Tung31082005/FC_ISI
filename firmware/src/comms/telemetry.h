/**
 * @file    telemetry.h
 * @brief   Telemetry Ports (TELEM1 / USART2 & TELEM2 / USART3) Hardware Driver Header.
 *          Provides pure, lightweight UART communication and stream interfaces.
 */

#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "ch.h"
#include "hal.h"
#include "telem1_link.h"   /* shared TELEM1 <-> ESP32 link speed (repo /shared) */
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Telemetry Port Identifiers
 */
#define TELEM_PORT_1                1U  /* TELEM1 (USART2): PD5 TX, PD6 RX, PD3 CTS, PD4 RTS */
#define TELEM_PORT_2                2U  /* TELEM2 (USART3): PD8 TX, PD9 RX, PD11 CTS, PD12 RTS */

/*
 * Default Baud Rates
 */
#define TELEM1_DEFAULT_BAUD         ((uint32_t)TELEM1_LINK_BAUD)  /* shared/telem1_link.h: same value as ESP32 */
#define TELEM2_DEFAULT_BAUD         420000U  /* ELRS CRSF Receiver baud rate (USART3) */

/*
 * Telemetry Subsystem Statistics
 */
typedef struct {
  uint32_t baudrate_telem1;
  uint32_t baudrate_telem2;
  uint32_t tx_bytes_telem1;
  uint32_t rx_bytes_telem1;
  uint32_t tx_bytes_telem2;
  uint32_t rx_bytes_telem2;
  bool     active_telem1;
  bool     active_telem2;
} telemetry_stats_t;

/*
 * Public API Functions
 */
bool telemetry_init(void);

bool telemetry_set_baudrate(uint8_t port, uint32_t baud);
uint32_t telemetry_get_baudrate(uint8_t port);

size_t telemetry_write(uint8_t port, const uint8_t *data, size_t len);
size_t telemetry_read(uint8_t port, uint8_t *buffer, size_t max_len, sysinterval_t timeout);
size_t telemetry_print(uint8_t port, const char *str);

BaseSequentialStream *telemetry_get_stream(uint8_t port);
void telemetry_get_stats(telemetry_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
