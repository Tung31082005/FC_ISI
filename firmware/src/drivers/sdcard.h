/**
 * @file    sdcard.h
 * @brief   MicroSD Card Driver and FatFS Integration for Pixhawk 2.4.8.
 *
 * Characteristics:
 * - Interface: STM32F427 SDIO (4-bit Bus Width @ 24.0 MHz)
 * - DMA: DMA2 Stream 6 (Channel 4)
 * - File System: FatFS R0.13c (ChaN) with FAT16/FAT32 support
 * - Fail-safe: Non-blocking card detection, graceful degradation when card absent.
 */

#ifndef SDCARD_H
#define SDCARD_H

#include "ch.h"
#include "hal.h"
#include "ff.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  bool     is_inserted;
  bool     is_mounted;
  uint32_t total_mb;
  uint32_t free_mb;
  uint32_t capacity_blocks;
  uint16_t block_size;
  char     fs_type[8];
} sdcard_info_t;

/**
 * @brief   Initializes the SDIO peripheral, connects to the card, and mounts FatFS.
 * @return  MSG_OK if mounted successfully, MSG_RESET if no card or mount error.
 */
msg_t sdcard_init(void);

/**
 * @brief   Returns true if the MicroSD card is mounted and ready for I/O.
 */
bool sdcard_is_mounted(void);

/**
 * @brief   Retrieves information about the mounted card and filesystem.
 */
const sdcard_info_t* sdcard_get_info(void);

/**
 * @brief   Performs a safe test write to /LOGS/BOOT.TXT to verify write integrity.
 * @return  MSG_OK on success, MSG_RESET on failure.
 */
msg_t sdcard_test_write(void);

#ifdef __cplusplus
}
#endif

#endif /* SDCARD_H */
