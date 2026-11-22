/**
 * @file    cli.c
 * @brief   Mini-CLI Command Handler implementation over USB CDC.
 */

#include "cli.h"
#include "sdcard.h"
#include "logger.h"
#include "param_mgr.h"
#include "usbcfg.h"
#include "chprintf.h"
#include <string.h>
#include <ctype.h>

#define CLI_BUFFER_SIZE     64

static char     cmd_buf[CLI_BUFFER_SIZE];
static uint8_t  cmd_idx = 0;
static bool     dump_active = false;

/* Static sector buffer for log dump (512 bytes aligned for DMA) */
static uint8_t  dump_sector[512] __attribute__((aligned(4)));
static FILINFO  cli_fno;

bool cli_is_dumping(void) {
  return dump_active;
}

void cli_init(void) {
  memset(cmd_buf, 0, sizeof(cmd_buf));
  cmd_idx = 0;
  dump_active = false;
}

static void print_help(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Pixhawk 2.4.8 CLI Commands ================\r\n");
  chprintf(chp, "  help                  : Show this command list\r\n");
  chprintf(chp, "  sd_info               : Show MicroSD card & filesystem details\r\n");
  chprintf(chp, "  log_list              : List all flight logs in /LOGS/\r\n");
  chprintf(chp, "  log_dump <filename>   : Stream binary log file over USB\r\n");
  chprintf(chp, "  log_delete <filename> : Delete a log file from MicroSD\r\n");
  chprintf(chp, "  boot_info             : Show persistent boot count from FRAM\r\n");
  chprintf(chp, "  param_list            : Display all flight parameters\r\n");
  chprintf(chp, "============================================================\r\n\r\n");
}

static void cmd_sd_info(BaseSequentialStream *chp) {
  if (!sdcard_is_mounted()) {
    chprintf(chp, "[SD] No MicroSD card mounted.\r\n");
    return;
  }

  const sdcard_info_t *info = sdcard_get_info();
  chprintf(chp, "\r\n--- MicroSD Card Information ---\r\n");
  chprintf(chp, "  Filesystem     : %s\r\n", info->fs_type);
  chprintf(chp, "  Total Capacity : %u MB (%u.%u GB)\r\n",
           (unsigned int)info->total_mb,
           (unsigned int)(info->total_mb / 1024),
           (unsigned int)((info->total_mb % 1024) / 100));
  chprintf(chp, "  Free Space     : %u MB\r\n", (unsigned int)info->free_mb);
  chprintf(chp, "  Sector Size    : %u bytes\r\n", (unsigned int)info->block_size);
  chprintf(chp, "--------------------------------\r\n\r\n");
}

static void cmd_log_list(BaseSequentialStream *chp) {
  if (!sdcard_is_mounted()) {
    chprintf(chp, "[SD] No MicroSD card mounted.\r\n");
    return;
  }

  chprintf(chp, "\r\n--- Flight Logs in /LOGS/ ---\r\n");
  char path[32];
  uint32_t count = 0;
  uint32_t total_bytes = 0;

  for (uint16_t i = 1; i <= 9999; i++) {
    chsnprintf(path, sizeof(path), "/LOGS/LOG%04u.BIN", (unsigned int)i);
    FRESULT fr = f_stat(path, &cli_fno);
    if (fr == FR_OK) {
      chprintf(chp, "  LOG%04u.BIN  : %8u bytes (%u KB)\r\n",
               (unsigned int)i,
               (unsigned int)cli_fno.fsize,
               (unsigned int)(cli_fno.fsize / 1024));
      count++;
      total_bytes += cli_fno.fsize;
    }
  }

  if (count == 0) {
    chprintf(chp, "  (No log files found)\r\n");
  } else {
    chprintf(chp, "Total: %u logs, %u KB (%u.%u MB)\r\n",
             (unsigned int)count,
             (unsigned int)(total_bytes / 1024),
             (unsigned int)(total_bytes / (1024 * 1024)),
             (unsigned int)((total_bytes % (1024 * 1024)) / 100000));
  }
  chprintf(chp, "-----------------------------\r\n\r\n");
}

static void normalize_log_path(const char *arg, char *out_path, size_t max_len) {
  /* If argument already starts with '/', copy directly */
  if (arg[0] == '/') {
    strncpy(out_path, arg, max_len - 1);
    out_path[max_len - 1] = '\0';
    return;
  }

  /* Prepend /LOGS/ and ensure .BIN extension */
  char filename[32];
  if (strstr(arg, ".BIN") == NULL && strstr(arg, ".bin") == NULL) {
    chsnprintf(filename, sizeof(filename), "%s.BIN", arg);
  } else {
    strncpy(filename, arg, sizeof(filename) - 1);
    filename[sizeof(filename) - 1] = '\0';
  }

  chsnprintf(out_path, max_len, "/LOGS/%s", filename);
}

static void cmd_log_dump(BaseSequentialStream *chp, const char *arg) {
  if (!sdcard_is_mounted()) {
    chprintf(chp, "[ERROR] MicroSD not mounted\r\n");
    return;
  }

  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "[ERROR] Usage: log_dump <filename>\r\n");
    return;
  }

  char full_path[48];
  normalize_log_path(arg, full_path, sizeof(full_path));

  /* Flush pending logger writes */
  logger_flush();

  FIL f;
  FRESULT fr = f_open(&f, full_path, FA_READ);
  if (fr != FR_OK) {
    chprintf(chp, "[ERROR] File not found: %s (code %d)\r\n", full_path, (int)fr);
    return;
  }

  uint32_t file_size = f_size(&f);

  /* Pause routine telemetry */
  dump_active = true;
  chThdSleepMilliseconds(50); /* Allow pending USB frame to clear */

  /* Output Header Frame */
  chprintf(chp, "\r\n>>>START_DUMP:%s:%u<<<\r\n", full_path, (unsigned int)file_size);

  /* Stream file blocks over USB CDC */
  UINT bytes_read = 0;
  while (true) {
    fr = f_read(&f, dump_sector, sizeof(dump_sector), &bytes_read);
    if (fr != FR_OK || bytes_read == 0) {
      break;
    }
    chnWriteTimeout(&SDU1, dump_sector, bytes_read, TIME_MS2I(200));
  }

  f_close(&f);

  /* Output Footer Frame */
  chprintf(chp, "\r\n>>>END_DUMP<<<\r\n");

  /* Resume routine telemetry */
  dump_active = false;
}

static void cmd_log_delete(BaseSequentialStream *chp, const char *arg) {
  if (!sdcard_is_mounted()) {
    chprintf(chp, "[ERROR] MicroSD not mounted\r\n");
    return;
  }

  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "[ERROR] Usage: log_delete <filename>\r\n");
    return;
  }

  char full_path[48];
  normalize_log_path(arg, full_path, sizeof(full_path));

  FRESULT fr = f_unlink(full_path);
  if (fr == FR_OK) {
    chprintf(chp, "[OK] File deleted: %s\r\n", full_path);
  } else {
    chprintf(chp, "[ERROR] Failed to delete %s (code %d)\r\n", full_path, (int)fr);
  }
}

static void cmd_boot_info(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n--- System Boot Information ---\r\n");
  chprintf(chp, "  FRAM Hardware   : %s\r\n", param_mgr_is_healthy() ? "ONLINE" : "FAULT");
  chprintf(chp, "  Boot Count      : %u\r\n", (unsigned int)param_mgr_get_boot_count());
  chprintf(chp, "-------------------------------\r\n\r\n");
}

static void cmd_param_list(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n--- Flight Parameters (In-RAM & FRAM) ---\r\n");
  for (int i = 0; i < PARAM_COUNT; i++) {
    chprintf(chp, "  [%02d] %-16s = %9.4f\r\n", i, param_get_name((param_id_t)i), param_get((param_id_t)i));
  }
  chprintf(chp, "-----------------------------------------\r\n\r\n");
}

static void execute_command(char *cmd) {
  BaseSequentialStream *chp = (BaseSequentialStream *)&SDU1;

  /* Trim leading spaces */
  while (*cmd == ' ' || *cmd == '\t') cmd++;

  /* Separate command and argument */
  char *arg = strchr(cmd, ' ');
  if (arg != NULL) {
    *arg = '\0';
    arg++;
    while (*arg == ' ' || *arg == '\t') arg++;
  }

  if (strlen(cmd) == 0) {
    return;
  }

  if (strcasecmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
    print_help(chp);
  } else if (strcasecmp(cmd, "sd_info") == 0) {
    cmd_sd_info(chp);
  } else if (strcasecmp(cmd, "log_list") == 0 || strcasecmp(cmd, "ls") == 0) {
    cmd_log_list(chp);
  } else if (strcasecmp(cmd, "log_dump") == 0 || strcasecmp(cmd, "dump") == 0) {
    cmd_log_dump(chp, arg);
  } else if (strcasecmp(cmd, "log_delete") == 0 || strcasecmp(cmd, "rm") == 0) {
    cmd_log_delete(chp, arg);
  } else if (strcasecmp(cmd, "boot_info") == 0) {
    cmd_boot_info(chp);
  } else if (strcasecmp(cmd, "param_list") == 0) {
    cmd_param_list(chp);
  } else {
    chprintf(chp, "[CLI] Unknown command: '%s'. Type 'help' for command list.\r\n", cmd);
  }
}

void cli_poll(void) {
  if (SDU1.config->usbp->state != USB_ACTIVE) {
    return;
  }

  /* Non-blocking read from USB CDC stream */
  while (true) {
    msg_t c = chnGetTimeout(&SDU1, TIME_IMMEDIATE);
    if (c < Q_OK) {
      break; /* No data waiting in queue */
    }

    uint8_t byte = (uint8_t)c;

    if (byte == '\r' || byte == '\n') {
      if (cmd_idx > 0) {
        cmd_buf[cmd_idx] = '\0';
        execute_command(cmd_buf);
        cmd_idx = 0;
      }
    } else if (byte == '\b' || byte == 0x7F) {
      /* Handle backspace */
      if (cmd_idx > 0) {
        cmd_idx--;
      }
    } else if (cmd_idx < (CLI_BUFFER_SIZE - 1)) {
      /* Printable characters */
      if (isprint(byte)) {
        cmd_buf[cmd_idx++] = (char)byte;
      }
    }
  }
}
