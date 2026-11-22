/**
 * @file    cli.c
 * @brief   Mini-CLI Command Handler implementation over USB CDC.
 */

#include "cli.h"
#include "sdcard.h"
#include "logger.h"
#include "param_mgr.h"
#include "usbcfg.h"
#include "px4io.h"
#include "pwm_aux.h"
#include "telemetry.h"
#include "rc_input.h"
#include "battery.h"
#include "gps.h"
#include "buzzer.h"
#include "safety.h"
#include "chprintf.h"
#include <string.h>
#include <ctype.h>

static int parse_int(const char *s) {
  int val = 0;
  while (*s == ' ' || *s == '\t') s++;
  while (*s >= '0' && *s <= '9') {
    if (val > 100000) break; /* Guard against 32-bit integer overflow */
    val = val * 10 + (*s - '0');
    s++;
  }
  return val;
}

static float parse_float(const char *s) {
  float val = 0.0f;
  float factor = 1.0f;
  bool decimal = false;
  while (*s == ' ' || *s == '\t') s++;
  while (*s) {
    if (*s >= '0' && *s <= '9') {
      if (!decimal) {
        val = val * 10.0f + (float)(*s - '0');
      } else {
        factor *= 0.1f;
        val += (float)(*s - '0') * factor;
      }
    } else if (*s == '.') {
      decimal = true;
    } else {
      break;
    }
    s++;
  }
  return val;
}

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
  chprintf(chp, "  io_info               : Display PX4IO coprocessor status (USART6)\r\n");
  chprintf(chp, "  safety_on             : Lock PX4IO safety switch\r\n");
  chprintf(chp, "  safety_off            : Force unlock PX4IO safety switch\r\n");
  chprintf(chp, "  aux_test <ch> <0.0-1> : Test PWM pulse on AUX OUT channel (1-6)\r\n");
  chprintf(chp, "  main_test <ch> <0-1>  : Test PWM pulse on MAIN OUT channel (1-8)\r\n");
  chprintf(chp, "  telem_info            : Show TELEM1 (USART2) & TELEM2 (USART3) stats\r\n");
  chprintf(chp, "  telem_test <1|2> <msg>: Send test message over TELEM port\r\n");
  chprintf(chp, "  telem_baud <1|2> <spd>: Set baud rate for TELEM1/TELEM2\r\n");
  chprintf(chp, "  reboot                : Reboot FMU into bootloader\r\n");
  chprintf(chp, "  rc_info               : Display RC receiver channels and normalized sticks\r\n");
  chprintf(chp, "  batt_info             : Display LiPo battery voltage, current, and health\r\n");
  chprintf(chp, "  gps_info              : Display GPS navigation fix, coordinates, and stats\r\n");
  chprintf(chp, "  gps_baud <spd>        : Set baud rate for GPS UART4 port\r\n");
  chprintf(chp, "  buzzer <freq> <dur>   : Play tone on piezo buzzer (PA15)\r\n");
  chprintf(chp, "  tone <tune_name>      : Play UAV tune (startup|armed|disarmed|ready|error|battery|beep)\r\n");
  chprintf(chp, "  safety                : Display safety supervisor, arming & pre-arm status\r\n");
  chprintf(chp, "  arm [force]           : Arm system (enables motor PWM outputs)\r\n");
  chprintf(chp, "  disarm                : Disarm system (clamps outputs to 900 us)\r\n");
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

static void cmd_io_info(BaseSequentialStream *chp) {
  px4io_status_t io;
  px4io_get_status(&io);

  chprintf(chp, "\r\n--- PX4IO Coprocessor Status (USART6 @ 1.5 Mbps) ---\r\n");
  if (!io.online) {
    chprintf(chp, "  Status          : OFFLINE / DISCONNECTED\r\n");
    chprintf(chp, "  Note            : No response from STM32F100 on PC6/PC7\r\n");
  } else {
    chprintf(chp, "  Status          : ONLINE (Connected)\r\n");
    chprintf(chp, "  Protocol Version: v%u.%u\r\n", (unsigned int)io.protocol_version, (unsigned int)io.protocol_version2);
    chprintf(chp, "  Safety Switch   : %s\r\n", io.safety_off ? "UNLOCKED (ARMED)" : "LOCKED (SAFE)");
    chprintf(chp, "  Update Thread   : %u Hz (Period: 20 ms)\r\n", (unsigned int)io.rate_hz);
    chprintf(chp, "  Servo Rail VDD  : %u.%03u V\r\n", (unsigned int)(io.vservo_mv / 1000), (unsigned int)(io.vservo_mv % 1000));
    chprintf(chp, "  Comm Packets    : %u (Errors: %u)\r\n", (unsigned int)io.total_pkts, (unsigned int)io.num_errors);
    chprintf(chp, "  RC Receiver     : %s (Proto: %u, Chans: %u, Failsafe: %s)\r\n",
             io.rc_ok ? "OK" : "NO_SIGNAL",
             (unsigned int)io.rc_protocol,
             (unsigned int)io.rc_count,
             io.rc_failsafe ? "YES" : "NO");
    if (io.rc_ok && io.rc_count > 0) {
      chprintf(chp, "  RC Channels PWM : ");
      for (uint8_t i = 0; i < io.rc_count && i < 8; i++) {
        chprintf(chp, "CH%u:%4u ", i + 1, (unsigned int)io.rc_pwm[i]);
      }
      chprintf(chp, "\r\n");
    }
    chprintf(chp, "  MAIN Outputs PWM: ");
    for (uint8_t i = 0; i < 8; i++) {
      chprintf(chp, "M%u:%4u ", i + 1, (unsigned int)io.main_pwm[i]);
    }
    chprintf(chp, "\r\n");
  }
  chprintf(chp, "----------------------------------------------------\r\n\r\n");
}

static void cmd_safety_on(BaseSequentialStream *chp) {
  if (px4io_force_safety_on()) {
    chprintf(chp, "[IO] Safety forced ON (Outputs LOCKED)\r\n");
  } else {
    chprintf(chp, "[ERROR] Failed to send safety_on to PX4IO\r\n");
  }
}

static void cmd_safety_off(BaseSequentialStream *chp) {
  if (px4io_force_safety_off()) {
    chprintf(chp, "[IO] Safety forced OFF (Outputs UNLOCKED / ARMED)\r\n");
  } else {
    chprintf(chp, "[ERROR] Failed to send safety_off to PX4IO\r\n");
  }
}

static void cmd_aux_test(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: aux_test <channel 1-6> <throttle 0.0 - 1.0>\r\n");
    chprintf(chp, "Example: aux_test 1 0.1   (Sets AUX1 to 1100us for 3 seconds)\r\n");
    return;
  }

  int ch = parse_int(arg);
  const char *throttle_str = strchr(arg, ' ');
  float throttle = 0.0f;
  if (throttle_str != NULL) {
    throttle = parse_float(throttle_str + 1);
  }

  if (ch < 1 || ch > 6) {
    chprintf(chp, "[ERROR] Invalid AUX channel %d (must be 1-6)\r\n", ch);
    return;
  }
  if (throttle < 0.0f || throttle > 0.3f) {
    chprintf(chp, "[SAFETY LIMIT] For bench testing, throttle must be between 0.0 and 0.3 (30%%)!\r\n");
    return;
  }

  uint16_t pulse = (uint16_t)(1000 + throttle * 1000.0f);
  chprintf(chp, "[AUX TEST] Setting AUX%d to %u us (%.1f%% throttle) for 3 seconds...\r\n",
           ch, (unsigned int)pulse, throttle * 100.0f);
  pwm_aux_set_pulse((uint8_t)ch, pulse);
  chThdSleepMilliseconds(3000);
  pwm_aux_set_pulse((uint8_t)ch, 900);
  chprintf(chp, "[AUX TEST] Finished! AUX%d disarmed to 900 us.\r\n", ch);
}

static void cmd_main_test(BaseSequentialStream *chp, const char *arg) {
  px4io_status_t io;
  px4io_get_status(&io);
  if (!io.online) {
    chprintf(chp, "[ERROR] PX4IO is offline. Cannot output to MAIN OUT!\r\n");
    return;
  }

  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: main_test <channel 1-8> <throttle 0.0 - 1.0>\r\n");
    chprintf(chp, "Example: main_test 1 0.1   (Sets MAIN1 to 1100us for 3 seconds)\r\n");
    return;
  }

  int ch = parse_int(arg);
  const char *throttle_str = strchr(arg, ' ');
  float throttle = 0.0f;
  if (throttle_str != NULL) {
    throttle = parse_float(throttle_str + 1);
  }

  if (ch < 1 || ch > 8) {
    chprintf(chp, "[ERROR] Invalid MAIN channel %d (must be 1-8)\r\n", ch);
    return;
  }
  if (throttle < 0.0f || throttle > 0.3f) {
    chprintf(chp, "[SAFETY LIMIT] For bench testing, throttle must be between 0.0 and 0.3 (30%%)!\r\n");
    return;
  }

  /* Force safety off if locked */
  if (!io.safety_off) {
    chprintf(chp, "[IO] Safety switch was locked. Forcing Safety OFF...\r\n");
    px4io_force_safety_off();
    chThdSleepMilliseconds(50);
  }

  uint16_t pulse = (uint16_t)(1000 + throttle * 1000.0f);
  chprintf(chp, "[MAIN TEST] Outputting %u us on MAIN%d for 3 seconds...\r\n", (unsigned int)pulse, ch);
  px4io_set_channel((uint8_t)ch, pulse);
  chThdSleepMilliseconds(3000);
  px4io_set_channel((uint8_t)ch, 900);
  chprintf(chp, "[MAIN TEST] Finished! MAIN%d disarmed to 900 us.\r\n", ch);
}

static void cmd_telem_info(BaseSequentialStream *chp) {
  telemetry_stats_t s;
  telemetry_get_stats(&s);

  chprintf(chp, "\r\n--- Telemetry UART Ports Status ---\r\n");
  chprintf(chp, "  TELEM1 (USART2): %u bps (8N1) | TX: %u B | RX: %u B\r\n",
           (unsigned int)s.baudrate_telem1,
           (unsigned int)s.tx_bytes_telem1, (unsigned int)s.rx_bytes_telem1);
  chprintf(chp, "  TELEM2 (USART3): %u bps (8N1) | TX: %u B | RX: %u B\r\n",
           (unsigned int)s.baudrate_telem2,
           (unsigned int)s.tx_bytes_telem2, (unsigned int)s.rx_bytes_telem2);
  chprintf(chp, "  Mode           : Pure Hardware UART Stream (Raw Bytes / Text / Telemetry)\r\n");
  chprintf(chp, "-----------------------------------\r\n\r\n");
}

static void cmd_telem_test(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: telem_test <port 1|2> <message>\r\n");
    return;
  }
  int port = parse_int(arg);
  const char *msg = strchr(arg, ' ');
  if (port != 1 && port != 2) {
    chprintf(chp, "[ERROR] Invalid port %d (must be 1 or 2)\r\n", port);
    return;
  }
  if (msg == NULL) {
    msg = "HELLO FROM PIXHAWK TELEMETRY PORT!";
  } else {
    while (*msg == ' ') msg++;
  }
  size_t sent = telemetry_print((uint8_t)port, msg);
  telemetry_print((uint8_t)port, "\r\n");
  chprintf(chp, "[TELEM%d] Transmitted %u bytes: \"%s\"\r\n", port, (unsigned int)sent, msg);
}

static void cmd_telem_baud(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: telem_baud <port 1|2> <baudrate>\r\n");
    chprintf(chp, "Common bauds: 57600, 115200, 460800, 921600\r\n");
    return;
  }
  int port = parse_int(arg);
  const char *baud_str = strchr(arg, ' ');
  if ((port != 1 && port != 2) || baud_str == NULL) {
    chprintf(chp, "[ERROR] Usage: telem_baud <1|2> <baud>\r\n");
    return;
  }
  while (*baud_str == ' ') baud_str++;
  int baud = parse_int(baud_str);
  if (telemetry_set_baudrate((uint8_t)port, (uint32_t)baud)) {
    chprintf(chp, "[TELEM%d] Baud rate updated to %d bps\r\n", port, baud);
  } else {
    chprintf(chp, "[ERROR] Failed to set baud rate for TELEM%d\r\n", port);
  }
}

static void cmd_reboot(BaseSequentialStream *chp) {
  chprintf(chp, "[SYSTEM] Rebooting into Bootloader...\r\n");
  chThdSleepMilliseconds(100);
  NVIC_SystemReset();
}

static void cmd_rc_info(BaseSequentialStream *chp) {
  rc_input_data_t rc;
  rc_input_get_data(&rc);

  chprintf(chp, "\r\n--- RC Receiver Status (RC IN via PX4IO) ---\r\n");
  chprintf(chp, "  Link Status    : %s\r\n", rc_input_get_status_name(rc.status));
  chprintf(chp, "  Protocol       : %s (ID:%u)\r\n", rc_input_get_protocol_name(rc.protocol), (unsigned int)rc.protocol);
  chprintf(chp, "  Valid Channels : %u\r\n", (unsigned int)rc.channel_count);
  chprintf(chp, "  Failsafe Active: %s\r\n", rc.failsafe ? "YES (SIGNAL LOST)" : "NO");
  chprintf(chp, "  RSSI           : %u / 255\r\n", (unsigned int)rc.rssi);
  chprintf(chp, "  Frames (Rx/Drop): %u / %u\r\n", (unsigned int)rc.frame_count, (unsigned int)rc.lost_frame_count);

  chprintf(chp, "  Normalized Sticks:\r\n");
  chprintf(chp, "    Roll     : %+5.2f (-1.0 Left .. +1.0 Right)\r\n", rc.roll);
  chprintf(chp, "    Pitch    : %+5.2f (-1.0 Down .. +1.0 Up)\r\n", rc.pitch);
  chprintf(chp, "    Throttle : %5.2f (0.0 Idle .. 1.0 Full)\r\n", rc.throttle);
  chprintf(chp, "    Yaw      : %+5.2f (-1.0 CCW .. +1.0 CW)\r\n", rc.yaw);

  const char *sw_name[] = {"LOW", "MID", "HIGH"};
  chprintf(chp, "  Decoded Switches:\r\n");
  chprintf(chp, "    Arm Switch  (CH5): %s (%s)\r\n", sw_name[rc.arm_switch], rc.arm_switch == RC_SWITCH_HIGH ? "ARMED" : "DISARMED");
  chprintf(chp, "    Mode Switch (CH6): %s (Pos %u)\r\n", sw_name[rc.mode_switch], (unsigned int)rc.mode_switch);
  chprintf(chp, "    Aux 3       (CH7): %s\r\n", sw_name[rc.aux3_switch]);
  chprintf(chp, "    Aux 4       (CH8): %s\r\n", sw_name[rc.aux4_switch]);

  chprintf(chp, "  Raw Channel Pulses (us):\r\n    ");
  for (uint8_t i = 0; i < rc.channel_count && i < 16; i++) {
    chprintf(chp, "CH%u:%4u ", (unsigned int)(i + 1), (unsigned int)rc.raw_pwm[i]);
    if ((i + 1) % 8 == 0 && (i + 1) < rc.channel_count) {
      chprintf(chp, "\r\n    ");
    }
  }
  chprintf(chp, "\r\n--------------------------------------------\r\n");
}

static void cmd_batt_info(BaseSequentialStream *chp) {
  battery_data_t batt;
  battery_get_data(&batt);

  chprintf(chp, "\r\n--- Battery & Power Module Status (POWER Port) ---\r\n");
  chprintf(chp, "  Connection     : %s\r\n", batt.connected ? "CONNECTED" : "DISCONNECTED (USB Power Only)");
  chprintf(chp, "  Status         : %s\r\n", battery_get_status_name(batt.status));
  chprintf(chp, "  Pack Voltage   : %5.2f V\r\n", batt.voltage_v);
  chprintf(chp, "  Discharge Curr : %5.2f A\r\n", batt.current_a);
  chprintf(chp, "  5V Rail (Brick): %5.2f V\r\n", batt.vdd_5v);
  if (batt.connected && batt.cell_count > 0) {
    chprintf(chp, "  Detected Cells : %u S\r\n", (unsigned int)batt.cell_count);
    chprintf(chp, "  Cell Voltage   : %5.2f V / cell\r\n", batt.cell_voltage_v);
    chprintf(chp, "  State of Charge: %u %%\r\n", (unsigned int)batt.percentage);
  } else {
    chprintf(chp, "  Detected Cells : N/A (Pack < 4.0V)\r\n");
  }
  chprintf(chp, "  Consumed Energy: %5.1f mAh\r\n", batt.mah_consumed);
  chprintf(chp, "  Raw 12-bit ADC : Volt(PA2)=%u, Curr(PA3)=%u, 5V(PA4)=%u\r\n",
           (unsigned int)batt.raw_adc_volt,
           (unsigned int)batt.raw_adc_curr,
           (unsigned int)batt.raw_adc_5v);
  chprintf(chp, "---------------------------------------------------\r\n");
}

static void cmd_gps_info(BaseSequentialStream *chp) {
  gps_data_t gps;
  gps_get_data(&gps);

  chprintf(chp, "\r\n--- GPS / GNSS Receiver Status (UART4 @ %u bps) ---\r\n", (unsigned int)gps.baudrate);
  chprintf(chp, "  Link Status    : %s\r\n", gps.connected ? "CONNECTED (Receiving Data)" : "DISCONNECTED / NO SIGNAL");
  chprintf(chp, "  Protocol       : %s\r\n", gps_get_proto_name(gps.protocol));
  chprintf(chp, "  Fix Status     : %s (%s)\r\n", gps_get_fix_name(gps.fix_type), gps.fix_ok ? "FIX OK" : "NO FIX");
  chprintf(chp, "  Satellites     : %u in solution\r\n", (unsigned int)gps.satellites_used);

  if (gps.fix_ok) {
    chprintf(chp, "  Latitude       : %11.7f deg\r\n", gps.latitude_deg);
    chprintf(chp, "  Longitude      : %11.7f deg\r\n", gps.longitude_deg);
    chprintf(chp, "  Altitude (MSL) : %6.2f m\r\n", gps.altitude_msl_m);
    chprintf(chp, "  Altitude (Ell) : %6.2f m\r\n", gps.altitude_ellip_m);
    chprintf(chp, "  Ground Speed   : %5.2f m/s (%.1f km/h)\r\n", gps.ground_speed_m_s, gps.ground_speed_m_s * 3.6f);
    chprintf(chp, "  Heading (2D)   : %5.1f deg\r\n", gps.heading_deg);
    chprintf(chp, "  NED Velocity   : [%+5.2f, %+5.2f, %+5.2f] m/s\r\n",
             gps.vel_ned[0], gps.vel_ned[1], gps.vel_ned[2]);
    chprintf(chp, "  Accuracy Est.  : Horiz=%.2fm, Vert=%.2fm, Speed=%.2fm/s\r\n",
             gps.hacc_m, gps.vacc_m, gps.sacc_m_s);
    chprintf(chp, "  Dilution (DOP) : pDOP=%.2f, hDOP=%.2f\r\n", gps.pdop, gps.hdop);
  } else {
    chprintf(chp, "  Position       : Waiting for 3D satellite lock...\r\n");
  }

  if (gps.year > 2000) {
    chprintf(chp, "  UTC Date & Time: %04u-%02u-%02u %02u:%02u:%02u (iTOW: %u ms)\r\n",
             (unsigned int)gps.year, (unsigned int)gps.month, (unsigned int)gps.day,
             (unsigned int)gps.hour, (unsigned int)gps.min, (unsigned int)gps.sec,
             (unsigned int)gps.itow_ms);
  }

  chprintf(chp, "  Statistics     : Rate=%u Hz | Packets=%u | Checksum Errs=%u\r\n",
           (unsigned int)gps.rate_hz,
           (unsigned int)gps.packets_received,
           (unsigned int)gps.checksum_errors);
  chprintf(chp, "-------------------------------------------------------\r\n");
}

static void cmd_gps_baud(BaseSequentialStream *chp, char *arg) {
  if (arg == NULL || *arg == '\0') {
    chprintf(chp, "[GPS] Usage: gps_baud <speed> (e.g. 9600, 38400, 57600, 115200)\r\n");
    return;
  }
  uint32_t baud = 0;
  const char *p = arg;
  while (*p >= '0' && *p <= '9') {
    baud = baud * 10U + (uint32_t)(*p - '0');
    p++;
  }
  if (gps_set_baudrate(baud)) {
    chprintf(chp, "[GPS] UART4 baud rate switched to %u bps.\r\n", (unsigned int)baud);
  } else {
    chprintf(chp, "[GPS] Invalid baud rate: %u. Supported: 4800 .. 921600.\r\n", (unsigned int)baud);
  }
}

static void cmd_buzzer(BaseSequentialStream *chp, char *arg) {
  if (arg == NULL || *arg == '\0') {
    chprintf(chp, "[BUZZER] Usage: buzzer <freq_hz> <duration_ms> (e.g. buzzer 2000 200)\r\n");
    return;
  }
  int freq = parse_int(arg);
  char *p = strchr(arg, ' ');
  int dur = 200;
  if (p != NULL) {
    dur = parse_int(p + 1);
  }
  if (freq < 50 || freq > 10000 || dur <= 0 || dur > 5000) {
    chprintf(chp, "[BUZZER] Invalid parameters. Freq: 50..10000 Hz, Duration: 1..5000 ms\r\n");
    return;
  }
  chprintf(chp, "[BUZZER] Playing %d Hz for %d ms on PA15...\r\n", freq, dur);
  buzzer_play_tone((uint16_t)freq, (uint16_t)dur);
}

static void cmd_tone(BaseSequentialStream *chp, char *arg) {
  if (arg == NULL || *arg == '\0') {
    chprintf(chp, "[TONE] Usage: tone <startup|armed|disarmed|ready|error|battery|beep>\r\n");
    return;
  }
  if (strcasecmp(arg, "startup") == 0) {
    buzzer_play_tune(BUZZER_TUNE_STARTUP);
  } else if (strcasecmp(arg, "armed") == 0) {
    buzzer_play_tune(BUZZER_TUNE_ARMED);
  } else if (strcasecmp(arg, "disarmed") == 0) {
    buzzer_play_tune(BUZZER_TUNE_DISARMED);
  } else if (strcasecmp(arg, "ready") == 0) {
    buzzer_play_tune(BUZZER_TUNE_READY);
  } else if (strcasecmp(arg, "error") == 0) {
    buzzer_play_tune(BUZZER_TUNE_ERROR);
  } else if (strcasecmp(arg, "battery") == 0) {
    buzzer_play_tune(BUZZER_TUNE_BATTERY_LOW);
  } else if (strcasecmp(arg, "beep") == 0) {
    buzzer_play_tune(BUZZER_TUNE_BEEP);
  } else {
    chprintf(chp, "[TONE] Unknown tune '%s'. Options: startup, armed, disarmed, ready, error, battery, beep\r\n", arg);
    return;
  }
  chprintf(chp, "[TONE] Queued tune: %s\r\n", arg);
}

static void cmd_safety(BaseSequentialStream *chp) {
  safety_status_t s;
  safety_get_status(&s);

  px4io_status_t io;
  px4io_get_status(&io);

  rc_input_data_t rc;
  rc_input_get_data(&rc);

  chprintf(chp, "\r\n----------- Pixhawk 2.4.8 Flight Safety Status -----------\r\n");
  chprintf(chp, "  System State   : %s (%s)\r\n",
           safety_get_state_name(s.state),
           s.is_armed ? "ARMED - MOTORS LIVE" : "DISARMED - SAFE");
  chprintf(chp, "  Physical Switch: %s (PX4IO Status: %s)\r\n",
           s.safety_switch_off ? "SAFETY OFF (UNLOCKED)" : "SAFETY ON (LOCKED)",
           io.online ? (io.safety_off ? "UNLOCKED" : "LOCKED") : "OFFLINE");
  chprintf(chp, "  RC Arm Switch  : Ch5=%s (Throttle=%.1f%%)\r\n",
           rc.arm_switch == RC_SWITCH_HIGH ? "HIGH (ARM)" : (rc.arm_switch == RC_SWITCH_MID ? "MID" : "LOW (DISARM)"),
           rc.throttle * 100.0f);
  chprintf(chp, "  Pre-arm Status : Last Check = %s\r\n",
           safety_get_prearm_error_name(s.last_prearm_error));
  if (s.is_armed) {
    chprintf(chp, "  Armed Duration : %u.%u s\r\n",
             (unsigned int)(s.armed_time_ms / 1000U),
             (unsigned int)((s.armed_time_ms % 1000U) / 100U));
  }
  chprintf(chp, "----------------------------------------------------------\r\n");
}

static void cmd_arm(BaseSequentialStream *chp, char *arg) {
  if (arg != NULL && strncasecmp(arg, "force", 5) == 0) {
    safety_force_arm();
    chprintf(chp, "[ARM] System FORCE ARMED! (Pre-arm checks bypassed).\r\n");
    return;
  }

  safety_prearm_error_t err = PREARM_OK;
  if (safety_arm(&err)) {
    chprintf(chp, "[ARM] System ARMED successfully! Motors live.\r\n");
  } else {
    chprintf(chp, "[ARM] Arming REJECTED! Reason: %s\r\n", safety_get_prearm_error_name(err));
  }
}

static void cmd_disarm(BaseSequentialStream *chp) {
  safety_disarm();
  chprintf(chp, "[DISARM] System DISARMED. Outputs clamped to 900 us.\r\n");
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
  } else if (strcasecmp(cmd, "io_info") == 0 || strcasecmp(cmd, "io") == 0) {
    cmd_io_info(chp);
  } else if (strcasecmp(cmd, "safety_on") == 0) {
    cmd_safety_on(chp);
  } else if (strcasecmp(cmd, "safety_off") == 0) {
    cmd_safety_off(chp);
  } else if (strcasecmp(cmd, "aux_test") == 0) {
    cmd_aux_test(chp, arg);
  } else if (strcasecmp(cmd, "main_test") == 0) {
    cmd_main_test(chp, arg);
  } else if (strcasecmp(cmd, "reboot") == 0) {
    cmd_reboot(chp);
  } else if (strcasecmp(cmd, "telem_info") == 0 || strcasecmp(cmd, "telem") == 0) {
    cmd_telem_info(chp);
  } else if (strcasecmp(cmd, "telem_test") == 0) {
    cmd_telem_test(chp, arg);
  } else if (strcasecmp(cmd, "telem_baud") == 0) {
    cmd_telem_baud(chp, arg);
  } else if (strcasecmp(cmd, "rc_info") == 0 || strcasecmp(cmd, "rc") == 0) {
    cmd_rc_info(chp);
  } else if (strcasecmp(cmd, "batt_info") == 0 || strcasecmp(cmd, "batt") == 0) {
    cmd_batt_info(chp);
  } else if (strcasecmp(cmd, "gps_info") == 0 || strcasecmp(cmd, "gps") == 0) {
    cmd_gps_info(chp);
  } else if (strcasecmp(cmd, "gps_baud") == 0) {
    cmd_gps_baud(chp, arg);
  } else if (strcasecmp(cmd, "buzzer") == 0) {
    cmd_buzzer(chp, arg);
  } else if (strcasecmp(cmd, "tone") == 0) {
    cmd_tone(chp, arg);
  } else if (strcasecmp(cmd, "safety") == 0) {
    cmd_safety(chp);
  } else if (strcasecmp(cmd, "arm") == 0) {
    cmd_arm(chp, arg);
  } else if (strcasecmp(cmd, "disarm") == 0) {
    cmd_disarm(chp);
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
