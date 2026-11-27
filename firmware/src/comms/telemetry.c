/**
 * @file    telemetry.c
 * @brief   Telemetry Ports (TELEM1 / USART2 & TELEM2 / USART3) Hardware Driver Implementation.
 *          Provides pure, lightweight UART communication and stream interfaces.
 */

#include "telemetry.h"
#include "board.h"
#include <string.h>

/*
 * Serial Configurations for USART2 and USART3
 */
static SerialConfig telem1_cfg = {
  .speed = TELEM1_DEFAULT_BAUD,
  .cr1   = 0,
  .cr2   = USART_CR2_STOP1_BITS,
  .cr3   = 0
};

static SerialConfig telem2_cfg = {
  .speed = TELEM2_DEFAULT_BAUD,
  .cr1   = 0,
  .cr2   = USART_CR2_STOP1_BITS,
  .cr3   = 0
};

static mutex_t telem_mutex;
static telemetry_stats_t telem_stats;
static bool telem_initialized = false;

bool telemetry_init(void) {
  chMtxObjectInit(&telem_mutex);
  memset(&telem_stats, 0, sizeof(telem_stats));

  telem_stats.baudrate_telem1 = TELEM1_DEFAULT_BAUD;
  telem_stats.baudrate_telem2 = TELEM2_DEFAULT_BAUD;
  telem_stats.active_telem1   = true;
  telem_stats.active_telem2   = true;

  /* Start ChibiOS Serial Driver SD2 on TELEM1 (USART2) */
  sdStart(&SD2, &telem1_cfg);

  /* Start ChibiOS Serial Driver SD3 on TELEM2 (USART3) */
  sdStart(&SD3, &telem2_cfg);

  telem_initialized = true;
  return true;
}

bool telemetry_set_baudrate(uint8_t port, uint32_t baud) {
  if (baud < 9600 || baud > 1500000) {
    return false;
  }

  chMtxLock(&telem_mutex);
  if (port == TELEM_PORT_1) {
    sdStop(&SD2);
    telem1_cfg.speed = baud;
    sdStart(&SD2, &telem1_cfg);
    chSysLock();
    telem_stats.baudrate_telem1 = baud;
    chSysUnlock();
  } else if (port == TELEM_PORT_2) {
    sdStop(&SD3);
    telem2_cfg.speed = baud;
    sdStart(&SD3, &telem2_cfg);
    chSysLock();
    telem_stats.baudrate_telem2 = baud;
    chSysUnlock();
  } else {
    chMtxUnlock(&telem_mutex);
    return false;
  }
  chMtxUnlock(&telem_mutex);
  return true;
}

uint32_t telemetry_get_baudrate(uint8_t port) {
  uint32_t baud = 0;
  chSysLock();
  if (port == TELEM_PORT_1) baud = telem_stats.baudrate_telem1;
  else if (port == TELEM_PORT_2) baud = telem_stats.baudrate_telem2;
  chSysUnlock();
  return baud;
}

size_t telemetry_write(uint8_t port, const uint8_t *data, size_t len) {
  if (data == NULL || len == 0) return 0;

  size_t written = 0;
  if (port == TELEM_PORT_1) {
    written = chnWriteTimeout(&SD2, data, len, TIME_MS2I(20));
    chSysLock();
    telem_stats.tx_bytes_telem1 += (uint32_t)written;
    chSysUnlock();
  } else if (port == TELEM_PORT_2) {
    written = chnWriteTimeout(&SD3, data, len, TIME_MS2I(20));
    chSysLock();
    telem_stats.tx_bytes_telem2 += (uint32_t)written;
    chSysUnlock();
  }
  return written;
}

size_t telemetry_read(uint8_t port, uint8_t *buffer, size_t max_len, sysinterval_t timeout) {
  if (buffer == NULL || max_len == 0) return 0;

  size_t bytes_read = 0;
  SerialDriver *sd = (port == TELEM_PORT_1) ? &SD2 : ((port == TELEM_PORT_2) ? &SD3 : NULL);
  if (sd == NULL) return 0;

  while (bytes_read < max_len) {
    msg_t c = chnGetTimeout(sd, timeout);
    if (c < Q_OK) break;
    buffer[bytes_read++] = (uint8_t)c;
  }

  if (bytes_read > 0) {
    chSysLock();
    if (port == TELEM_PORT_1) {
      telem_stats.rx_bytes_telem1 += (uint32_t)bytes_read;
    } else {
      telem_stats.rx_bytes_telem2 += (uint32_t)bytes_read;
    }
    chSysUnlock();
  }
  return bytes_read;
}

size_t telemetry_print(uint8_t port, const char *str) {
  if (str == NULL) return 0;
  return telemetry_write(port, (const uint8_t *)str, strlen(str));
}

BaseSequentialStream *telemetry_get_stream(uint8_t port) {
  if (port == TELEM_PORT_1) {
    return (BaseSequentialStream *)&SD2;
  } else if (port == TELEM_PORT_2) {
    return (BaseSequentialStream *)&SD3;
  }
  return NULL;
}

void telemetry_get_stats(telemetry_stats_t *out_stats) {
  if (out_stats != NULL) {
    chSysLock();
    memcpy(out_stats, &telem_stats, sizeof(telemetry_stats_t));
    chSysUnlock();
  }
}
