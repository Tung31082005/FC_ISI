/**
 * @file    bouncebuffer.h
 * @brief   DMA Bounce Buffer abstraction for STM32 SDIO Driver.
 *
 * Provides safe DMA transfers for unaligned buffers or non-DMA memory regions (e.g. CCM RAM).
 */

#ifndef BOUNCEBUFFER_H
#define BOUNCEBUFFER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief   Bounce buffer descriptor structure.
 */
struct bouncebuffer_t {
  uint8_t   *dma_buf;   /* Pointer to 32-bit aligned DMA-safe buffer */
  size_t    size;       /* Buffer capacity in bytes (typically 512 to 4096 bytes) */
  uint8_t   *orig_buf;  /* Pointer to user's original unaligned buffer */
  bool      busy;       /* Active transfer flag */
};

/**
 * @brief   Verifies if a pointer is 32-bit aligned and resides in DMA-capable SRAM.
 *
 * On STM32F427:
 * - SRAM1 (112 KB): 0x20000000 - 0x2001BFFF (DMA2 accessible)
 * - SRAM2 (16 KB):  0x2001C000 - 0x2001FFFF (DMA2 accessible)
 * - CCM RAM (64 KB):0x10000000 - 0x1000FFFF (CPU ONLY - NO DMA ACCESS!)
 */
static inline bool is_dma_capable(const void *ptr) {
  uintptr_t addr = (uintptr_t)ptr;
  return (((addr & 0x03U) == 0U) && (addr >= 0x20000000U) && (addr < 0x20030000U));
}

/**
 * @brief   Prepares buffer for SDIO DMA read.
 */
static inline bool bouncebuffer_setup_read(struct bouncebuffer_t *bounce, uint8_t **buf, size_t size) {
  if (bounce == NULL || is_dma_capable(*buf)) {
    return true; /* Pointer is already 4-byte aligned and inside DMA-capable SRAM */
  }
  if (size > bounce->size) {
    return false; /* Buffer too small */
  }
  bounce->orig_buf = *buf;
  *buf = bounce->dma_buf;
  return true;
}

/**
 * @brief   Finalizes SDIO DMA read and copies data back to user buffer if bounced.
 */
static inline void bouncebuffer_finish_read(struct bouncebuffer_t *bounce, uint8_t *buf, size_t size) {
  if (bounce != NULL && bounce->orig_buf != NULL && buf == bounce->dma_buf) {
    memcpy(bounce->orig_buf, bounce->dma_buf, size);
    bounce->orig_buf = NULL;
  }
}

/**
 * @brief   Prepares buffer for SDIO DMA write.
 */
static inline bool bouncebuffer_setup_write(struct bouncebuffer_t *bounce, const uint8_t **buf, size_t size) {
  if (bounce == NULL || is_dma_capable(*buf)) {
    return true; /* Pointer is already 4-byte aligned and inside DMA-capable SRAM */
  }
  if (size > bounce->size) {
    return false; /* Buffer too small */
  }
  bounce->orig_buf = (uint8_t *)*buf;
  memcpy(bounce->dma_buf, *buf, size);
  *buf = bounce->dma_buf;
  return true;
}

/**
 * @brief   Finalizes SDIO DMA write.
 */
static inline void bouncebuffer_finish_write(struct bouncebuffer_t *bounce, const uint8_t *buf) {
  if (bounce != NULL && buf == bounce->dma_buf) {
    bounce->orig_buf = NULL;
  }
}

#endif /* BOUNCEBUFFER_H */
