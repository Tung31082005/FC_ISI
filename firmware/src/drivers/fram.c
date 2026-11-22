/**
 * @file    fram.c
 * @brief   Driver implementation for Ramtron/Cypress FM25V02A SPI F-RAM on Pixhawk 2.4.8.
 * @details On standard Pixhawk FMUv2/v3 (PX4FMUv2.4.5), the onboard FRAM IC (U9)
 *          is connected to SPI2:
 *            - SCK:  PB13 (AF5)
 *            - MISO: PB14 (AF5, Pull-up)
 *            - MOSI: PB15 (AF5)
 *            - CS:   PD10 (Active LOW GPIO Output)
 */

#include "fram.h"
#include <string.h>

/* SPI2 Configuration:
 * APB1 Clock = 42 MHz.
 * Prescaler: BR_0 (div 4) -> 10.5 MHz.
 * Mode 3: CPOL = 1, CPHA = 1.
 * 8-bit data transfer, MSB first.
 */
static const SPIConfig spi2_cfg = {
  false,                          /* Circular buffer disabled */
  NULL,                           /* Operation complete callback */
  NULL,                           /* Chip select port (manual control) */
  0,                              /* Chip select pad (manual control) */
  SPI_CR1_BR_0 | SPI_CR1_CPOL | SPI_CR1_CPHA,
  0
};

static bool     fram_present = false;
static uint32_t fram_capacity = 0;
static char     fram_chip_name[32] = "Unknown/DNP";
static uint8_t  fram_raw_id[9] = {0};

/* Private helper: Assert Chip Select (Active LOW) */
static inline void fram_cs_assert(void) {
  palClearLine(LINE_SPI2_CS_FRAM);
}

/* Private helper: De-assert Chip Select (HIGH) */
static inline void fram_cs_deassert(void) {
  palSetLine(LINE_SPI2_CS_FRAM);
}

/* Private helper: Enable write operations (WREN) */
static bool fram_write_enable(void) {
  uint8_t cmd = FRAM_OPCODE_WREN;
  fram_cs_assert();
  spiSend(&SPID2, 1, &cmd);
  fram_cs_deassert();

  /* Verify WEL bit in Status Register */
  uint8_t rdsr = FRAM_OPCODE_RDSR;
  uint8_t sr = 0;
  fram_cs_assert();
  spiSend(&SPID2, 1, &rdsr);
  spiReceive(&SPID2, 1, &sr);
  fram_cs_deassert();

  return (sr & FRAM_SR_WEL) != 0;
}

bool fram_init(void) {
  /* Ensure CS starts de-asserted (HIGH) */
  palSetLineMode(LINE_SPI2_CS_FRAM, PAL_MODE_OUTPUT_PUSHPULL);
  fram_cs_deassert();

  /* Start SPI2 peripheral */
  spiStart(&SPID2, &spi2_cfg);

  chThdSleepMilliseconds(5);

  /* Step 1: Probe Device ID via RDID (0x9F) */
  uint8_t cmd_rdid = FRAM_OPCODE_RDID;
  memset(fram_raw_id, 0, sizeof(fram_raw_id));

  spiAcquireBus(&SPID2);
  fram_cs_assert();
  spiSend(&SPID2, 1, &cmd_rdid);
  spiReceive(&SPID2, 9, fram_raw_id);
  fram_cs_deassert();
  spiReleaseBus(&SPID2);

  /* Step 2: Test Write Enable Latch (WREN/WRDI) logic */
  spiAcquireBus(&SPID2);
  bool wel_ok = fram_write_enable();

  /* Disable write again (WRDI) */
  uint8_t cmd_wrdi = FRAM_OPCODE_WRDI;
  fram_cs_assert();
  spiSend(&SPID2, 1, &cmd_wrdi);
  fram_cs_deassert();

  /* Verify WEL cleared */
  uint8_t cmd_rdsr = FRAM_OPCODE_RDSR;
  uint8_t sr_after = 0xFF;
  fram_cs_assert();
  spiSend(&SPID2, 1, &cmd_rdsr);
  spiReceive(&SPID2, 1, &sr_after);
  fram_cs_deassert();
  spiReleaseBus(&SPID2);

  bool wrdi_ok = ((sr_after & FRAM_SR_WEL) == 0);

  /* Step 3: Analyze Identification */
  /* If lines returned all 0xFF or all 0x00, hardware is unpopulated (DNP) or disconnected */
  bool all_ff = true;
  bool all_00 = true;
  for (int i = 0; i < 9; i++) {
    if (fram_raw_id[i] != 0xFF) all_ff = false;
    if (fram_raw_id[i] != 0x00) all_00 = false;
  }

  if (all_ff || all_00) {
    fram_present = false;
    fram_capacity = 0;
    strncpy(fram_chip_name, "DNP (Not Populated)", sizeof(fram_chip_name) - 1);
    return false;
  }

  /* Check Ramtron / Cypress Manufacturer signature:
   * Standard FM25V02A JEDEC sequence: 0x7F 0x7F 0x7F 0x7F 0x7F 0x7F 0xC2 0x22 0x08
   */
  if (fram_raw_id[6] == 0xC2) {
    if (fram_raw_id[7] == 0x22) {
      fram_capacity = FRAM_SIZE_FM25V02A; /* 32KB */
      strncpy(fram_chip_name, "FM25V02A (32KB)", sizeof(fram_chip_name) - 1);
      fram_present = true;
    } else if (fram_raw_id[7] == 0x21) {
      fram_capacity = FRAM_SIZE_FM25V01;  /* 16KB */
      strncpy(fram_chip_name, "FM25V01 (16KB)", sizeof(fram_chip_name) - 1);
      fram_present = true;
    } else {
      fram_capacity = FRAM_SIZE_FM25V02A;
      strncpy(fram_chip_name, "Cypress F-RAM", sizeof(fram_chip_name) - 1);
      fram_present = true;
    }
  } else if (wel_ok && wrdi_ok) {
    /* Unknown JEDEC manufacturer, but responds validly to WREN/WRDI/SR */
    fram_capacity = FRAM_SIZE_FM25V02A;
    strncpy(fram_chip_name, "Generic F-RAM (32KB)", sizeof(fram_chip_name) - 1);
    fram_present = true;
  } else {
    fram_present = false;
    fram_capacity = 0;
    strncpy(fram_chip_name, "Unknown SPI Slave", sizeof(fram_chip_name) - 1);
    return false;
  }

  /* Step 4: Non-destructive write/read test on scratch address */
  if (fram_present && fram_capacity > 0) {
    uint16_t test_addr = (uint16_t)(fram_capacity - 4);
    uint32_t original_val = 0;
    uint32_t test_val = 0x50583446; /* "PX4F" */
    uint32_t readback_val = 0;

    fram_read(test_addr, &original_val, sizeof(original_val));
    fram_write(test_addr, &test_val, sizeof(test_val));
    fram_read(test_addr, &readback_val, sizeof(readback_val));
    fram_write(test_addr, &original_val, sizeof(original_val)); /* Restore */

    if (readback_val != test_val) {
      /* Write failed or cells read-only */
      fram_present = false;
      strncpy(fram_chip_name, "F-RAM Write Fault", sizeof(fram_chip_name) - 1);
      return false;
    }
  }

  return fram_present;
}

bool fram_is_present(void) {
  return fram_present;
}

uint32_t fram_get_size(void) {
  return fram_capacity;
}

const char* fram_get_name(void) {
  return fram_chip_name;
}

void fram_get_id_raw(uint8_t id_out[9]) {
  if (id_out != NULL) {
    memcpy(id_out, fram_raw_id, 9);
  }
}

bool fram_read(uint16_t address, void *buffer, size_t length) {
  if (!fram_present || buffer == NULL || length == 0) {
    return false;
  }
  if ((uint32_t)address + length > fram_capacity) {
    return false;
  }

  uint8_t cmd[3];
  cmd[0] = FRAM_OPCODE_READ;
  cmd[1] = (uint8_t)((address >> 8) & 0xFF);
  cmd[2] = (uint8_t)(address & 0xFF);

  spiAcquireBus(&SPID2);
  fram_cs_assert();
  spiSend(&SPID2, 3, cmd);
  spiReceive(&SPID2, length, buffer);
  fram_cs_deassert();
  spiReleaseBus(&SPID2);

  return true;
}

bool fram_write(uint16_t address, const void *buffer, size_t length) {
  if (!fram_present || buffer == NULL || length == 0) {
    return false;
  }
  if ((uint32_t)address + length > fram_capacity) {
    return false;
  }

  uint8_t cmd[3];
  cmd[0] = FRAM_OPCODE_WRITE;
  cmd[1] = (uint8_t)((address >> 8) & 0xFF);
  cmd[2] = (uint8_t)(address & 0xFF);

  spiAcquireBus(&SPID2);

  /* Send WREN before write operation */
  if (!fram_write_enable()) {
    spiReleaseBus(&SPID2);
    return false;
  }

  fram_cs_assert();
  spiSend(&SPID2, 3, cmd);
  spiSend(&SPID2, length, buffer);
  fram_cs_deassert();

  spiReleaseBus(&SPID2);
  return true;
}
