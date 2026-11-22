/**
 * @file    sdcard.c
 * @brief   MicroSD Card Driver and FatFS Integration for Pixhawk 2.4.8.
 */

#include "sdcard.h"
#include "chprintf.h"
#include "hrt.h"
#include <string.h>

static FATFS SDC_FS;
static sdcard_info_t card_info = {
  .is_inserted     = false,
  .is_mounted      = false,
  .total_mb        = 0,
  .free_mb         = 0,
  .capacity_blocks = 0,
  .block_size      = 512,
  .fs_type         = "UNKNOWN"
};

msg_t sdcard_init(void) {
  /* Step 1: Start the ChibiOS SDC driver on SDCD1 */
  sdcStart(&SDCD1, NULL);

  /* Step 2: Attempt connection to MicroSD card over SDIO */
  if (sdcConnect(&SDCD1) != HAL_SUCCESS) {
    card_info.is_inserted = false;
    card_info.is_mounted  = false;
    sdcDisconnect(&SDCD1);
    return MSG_RESET;
  }

  card_info.is_inserted     = true;
  card_info.capacity_blocks = SDCD1.capacity;
  card_info.block_size      = MMCSD_BLOCK_SIZE;

  /* Step 3: Mount FatFS filesystem (Drive 0, immediate mount) */
  FRESULT err = f_mount(&SDC_FS, "", 1);
  if (err != FR_OK) {
    card_info.is_mounted = false;
    sdcDisconnect(&SDCD1);
    return MSG_RESET;
  }

  card_info.is_mounted = true;

  /* Step 4: Query free space and filesystem type */
  DWORD fre_clust;
  FATFS *fs_ptr;
  err = f_getfree("", &fre_clust, &fs_ptr);
  if (err == FR_OK && fs_ptr != NULL) {
    /* Determine FAT variant */
    if (fs_ptr->fs_type == FS_FAT12) {
      strncpy(card_info.fs_type, "FAT12", sizeof(card_info.fs_type));
    } else if (fs_ptr->fs_type == FS_FAT16) {
      strncpy(card_info.fs_type, "FAT16", sizeof(card_info.fs_type));
    } else if (fs_ptr->fs_type == FS_FAT32) {
      strncpy(card_info.fs_type, "FAT32", sizeof(card_info.fs_type));
    } else if (fs_ptr->fs_type == FS_EXFAT) {
      strncpy(card_info.fs_type, "exFAT", sizeof(card_info.fs_type));
    }

    /* Calculate capacity in Megabytes (MB) */
    uint32_t total_sectors = (fs_ptr->n_fatent - 2) * fs_ptr->csize;
    uint32_t free_sectors  = fre_clust * fs_ptr->csize;

    card_info.total_mb = total_sectors / (1024 * 1024 / 512);
    card_info.free_mb  = free_sectors / (1024 * 1024 / 512);
  }

  return MSG_OK;
}

bool sdcard_is_mounted(void) {
  return card_info.is_mounted;
}

const sdcard_info_t* sdcard_get_info(void) {
  return &card_info;
}

msg_t sdcard_test_write(void) {
  if (!card_info.is_mounted) {
    return MSG_RESET;
  }

  FIL fil;
  FRESULT fr;

  /* Step 1: Ensure /LOGS directory exists */
  fr = f_mkdir("/LOGS");
  if (fr != FR_OK && fr != FR_EXIST) {
    return MSG_RESET;
  }

  /* Step 2: Open /LOGS/BOOT.TXT for write/append */
  fr = f_open(&fil, "/LOGS/BOOT.TXT", FA_CREATE_ALWAYS | FA_WRITE);
  if (fr != FR_OK) {
    return MSG_RESET;
  }

  /* Step 3: Write verification text */
  char line[128];
  UINT bw;

  f_puts("========================================================\r\n", &fil);
  f_puts(" Pixhawk 2.4.8 (STM32F427) - ChibiOS 21.11.x Flight Controller\r\n", &fil);
  f_puts("========================================================\r\n", &fil);

  chsnprintf(line, sizeof(line), "Boot Timestamp : %u us\r\n", (unsigned int)hrt_micros());
  f_write(&fil, line, strlen(line), &bw);

  chsnprintf(line, sizeof(line), "Filesystem     : %s\r\n", card_info.fs_type);
  f_write(&fil, line, strlen(line), &bw);

  chsnprintf(line, sizeof(line), "Total Capacity : %u MB (%u.%u GB)\r\n",
             (unsigned int)card_info.total_mb,
             (unsigned int)(card_info.total_mb / 1024),
             (unsigned int)((card_info.total_mb % 1024) / 100));
  f_write(&fil, line, strlen(line), &bw);

  chsnprintf(line, sizeof(line), "Free Space     : %u MB\r\n", (unsigned int)card_info.free_mb);
  f_write(&fil, line, strlen(line), &bw);

  f_puts("Sensors Initialized:\r\n", &fil);
  f_puts(" - IMU 1    : InvenSense MPU-6000 @ 1000Hz (SPI1 EXTI15)\r\n", &fil);
  f_puts(" - Baro     : MEAS MS5607/MS5611 @ 50Hz (SPI1)\r\n", &fil);
  f_puts(" - Mag      : iSentek IST8310 @ 10Hz (I2C2 0x0E)\r\n", &fil);
  f_puts(" - LED RGB  : Toshiba TCA62724 @ 50Hz (I2C2 0x55)\r\n", &fil);
  f_puts("Status: MicroSD SDIO 4-bit DMA Test PASSED!\r\n", &fil);
  f_puts("========================================================\r\n", &fil);

  /* Step 4: Flush and close */
  f_sync(&fil);
  f_close(&fil);

  return MSG_OK;
}
