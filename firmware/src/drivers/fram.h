/**
 * @file    fram.h
 * @brief   Driver for Ramtron/Cypress FM25V02A / FM25V01 SPI F-RAM on Pixhawk 2.4.8.
 * @details Implements non-volatile ferroelectric RAM communication over SPI4.
 *          Used for persistent parameter and calibration storage.
 *
 * Hardware Configuration:
 *   - Bus:  SPI2 (STM32F427 APB1 @ 42MHz)
 *   - SCK:  PB13 (AF5)
 *   - MISO: PB14 (AF5, Pull-up)
 *   - MOSI: PB15 (AF5)
 *   - CS:   PD10 (Active LOW GPIO Output)
 */

#ifndef FRAM_H
#define FRAM_H

#include <ch.h>
#include <hal.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* FM25V02A Opcode definitions */
#define FRAM_OPCODE_WREN        0x06U   /* Set Write Enable Latch */
#define FRAM_OPCODE_WRDI        0x04U   /* Reset Write Enable Latch */
#define FRAM_OPCODE_RDSR        0x05U   /* Read Status Register */
#define FRAM_OPCODE_WRSR        0x01U   /* Write Status Register */
#define FRAM_OPCODE_READ        0x03U   /* Read Memory Data */
#define FRAM_OPCODE_FSTRD       0x0BU   /* Fast Read Memory Data */
#define FRAM_OPCODE_WRITE       0x02U   /* Write Memory Data */
#define FRAM_OPCODE_RDID        0x9FU   /* Read Device ID (9 bytes) */
#define FRAM_OPCODE_SNR         0xC3U   /* Read Serial Number (8 bytes) */

/* Status Register Bit Masks */
#define FRAM_SR_WEL             0x02U   /* Write Enable Latch bit */
#define FRAM_SR_BP0             0x04U   /* Block Protect 0 */
#define FRAM_SR_BP1             0x08U   /* Block Protect 1 */
#define FRAM_SR_WPEN            0x80U   /* Write Protect Enable */

/* Standard Capacity */
#define FRAM_SIZE_FM25V02A      32768U  /* 256 Kbit = 32 KByte (0x0000 - 0x7FFF) */
#define FRAM_SIZE_FM25V01       16384U  /* 128 Kbit = 16 KByte (0x0000 - 0x3FFF) */

/**
 * @brief   Initialize the FRAM driver on SPI4 and probe the chip.
 * @return  true if a valid FRAM chip is detected and verified, false otherwise.
 */
bool fram_init(void);

/**
 * @brief   Check if FRAM hardware is present and operational.
 */
bool fram_is_present(void);

/**
 * @brief   Get the capacity of the detected FRAM chip in bytes.
 */
uint32_t fram_get_size(void);

/**
 * @brief   Get descriptive chip identification string.
 */
const char* fram_get_name(void);

/**
 * @brief   Get the 9-byte raw JEDEC Device ID read during probe.
 * @param[out] id_out  Buffer of at least 9 bytes.
 */
void fram_get_id_raw(uint8_t id_out[9]);

/**
 * @brief   Read data from FRAM.
 * @param[in]  address  Start address (0 to fram_get_size() - 1).
 * @param[out] buffer   Destination memory buffer.
 * @param[in]  length   Number of bytes to read.
 * @return  true on success, false on invalid address/length or bus error.
 */
bool fram_read(uint16_t address, void *buffer, size_t length);

/**
 * @brief   Write data to FRAM.
 * @details Writes immediately at bus speed without internal write-cycle delay.
 * @param[in]  address  Start address (0 to fram_get_size() - 1).
 * @param[in]  buffer   Source memory buffer.
 * @param[in]  length   Number of bytes to write.
 * @return  true on success, false on invalid address/length or bus error.
 */
bool fram_write(uint16_t address, const void *buffer, size_t length);

#ifdef __cplusplus
}
#endif

#endif /* FRAM_H */
