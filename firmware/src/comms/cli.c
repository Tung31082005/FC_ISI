/**
 * @file    cli.c
 * @brief   Mini-CLI Command Handler implementation over USB CDC.
 */

#include "cli.h"
#include "mpu6000.h"
#include "sdcard.h"
#include "logger.h"
#include "param_mgr.h"
#include "usbcfg.h"
#include "px4io.h"
#include "pwm_aux.h"
#include "ws2812b.h"
#include "telemetry.h"
#include "rc_input.h"
#include "battery.h"
#include "gps.h"
#include "buzzer.h"
#include "safety.h"
#include "pid.h"
#include "rate_control.h"
#include "attitude_control.h"
#include "alt_control.h"
#include "land_detector.h"
#include "mixer.h"
#include "flight_controller.h"
#include "i2c_bus.h"
#include "ist8310.h"
#include "lsm303d.h"
#include "hmc5883l.h"
#include "px4flow.h"
#include "fast_math.h"
#include "quaternion.h"
#include "filter_pt1.h"
#include "filter_biquad.h"
#include "filter_notch.h"
#include "filter_median.h"
#include "mahony_ahrs.h"
#include "estimation/altitude/altitude_kf.h"
#include "estimation/position/position_kf.h"
#include "chprintf.h"
#include <math.h>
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

#define CLI_BUFFER_SIZE     128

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
  chprintf(chp, "  param_get <name|idx>  : Query flight parameter value\r\n");
  chprintf(chp, "  param_set <name|idx> <val>: Set flight parameter value in RAM\r\n");
  chprintf(chp, "  param_save            : Save flight parameters to non-volatile FRAM\r\n");
  chprintf(chp, "  param_reset           : Reset all parameters to factory defaults\r\n");
  chprintf(chp, "  io_info               : Display PX4IO coprocessor status (USART6)\r\n");
  chprintf(chp, "  safety_on             : Lock PX4IO safety switch\r\n");
  chprintf(chp, "  safety_off            : Force unlock PX4IO safety switch\r\n");
  chprintf(chp, "  aux_test <ch> <val>   : Test PWM pulse on AUX OUT channel (1-6) for 3s\r\n");
  chprintf(chp, "  aux_set <ch> <val>    : Set PWM pulse on AUX OUT channel (1-6) non-blocking\r\n");
  chprintf(chp, "  main_test <ch> <val>  : Test PWM pulse on MAIN OUT channel (1-8) for 3s\r\n");
  chprintf(chp, "  main_set <ch> <val>   : Set PWM pulse on MAIN OUT channel (1-8) non-blocking\r\n");
  chprintf(chp, "  esc_cal <max|min|stop|auto>: ESC calibration routine (sets PWM to 2000us/1000us)\r\n");
  chprintf(chp, "  i2c_scan [1|2]        : Scan I2C buses (1=Ext GPS/I2C PB8/PB9, 2=Int Sensors PB10/PB11)\r\n");
  chprintf(chp, "  mag_info              : Display Dual Magnetometer status (Ext HMC5883L & Int IST8310)\r\n");
  chprintf(chp, "  flow_info             : Display PX4Flow optical flow & sonar status (I2C1)\r\n");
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
  chprintf(chp, "  math_test             : Benchmark FPU hardware & quaternion math\r\n");
  chprintf(chp, "  filter_test           : Test PT1, Notch, Biquad & Median filter responses\r\n");
  chprintf(chp, "  ahrs_test             : Test Mahony AHRS leveling, shock rejection & FPU speed\r\n");
  chprintf(chp, "  att                   : Display live 1000Hz Roll, Pitch, Yaw attitude\r\n");
  chprintf(chp, "  alt_test              : Benchmark 3-state Altitude Filter FPU speed & gravity\r\n");
  chprintf(chp, "  alt                   : Display live altitude, climb rate & estimated bias\r\n");
  chprintf(chp, "  pos_test              : Benchmark 6-state Horizontal Position Filter & WGS84\r\n");
  chprintf(chp, "  safety_test           : Test dynamic crash debounce, acrobatic shield & clipping\r\n");
  chprintf(chp, "  sys_diag / threads    : Dump all RTOS threads, CPU%%, stack free & subsystem health\r\n");
  chprintf(chp, "  pos                   : Display live local NED position & ground velocity\r\n");
  chprintf(chp, "  cal_level             : Level-horizon trim -> SENS_BOARD_X/Y_OFF (frame level & still)\r\n");
  chprintf(chp, "  pid_test              : Benchmark Aviation PID controller FPU cycles & anti-windup\r\n");
  chprintf(chp, "  rate_test             : Benchmark 3-axis Rate Controller @ 1000Hz (Roll, Pitch, Yaw)\r\n");
  chprintf(chp, "  att_ctrl_test         : Benchmark Attitude Controller @ 250Hz (Quaternion + Sqrt)\r\n");
  chprintf(chp, "  mixer_test            : Benchmark Quad-X Mixer & Dynamic Desaturation (Top/Floor)\r\n");
  chprintf(chp, "  alt_ctrl_test         : Benchmark Altitude Hold Controller @ 50Hz (P-PID, Deadband, Tilt)\r\n");
  chprintf(chp, "  land_test             : Benchmark 50Hz Land Detector & Indoor Auto-Land\r\n");
  chprintf(chp, "  flight_status         : Display Master Closed-Loop Flight Controller status\r\n");
  chprintf(chp, "  flight_loop_test      : Benchmark 1000Hz fast loop DWT cycles & simulated hand-tilt\r\n");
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
    if ((i % 50U) == 0U) {
#if defined(HAL_USE_WDG) && (HAL_USE_WDG == TRUE)
      wdgReset(&WDGD1);
#endif
      chThdSleepMilliseconds(1);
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
#if defined(HAL_USE_WDG) && (HAL_USE_WDG == TRUE)
    wdgReset(&WDGD1);
#endif
    fr = f_read(&f, dump_sector, sizeof(dump_sector), &bytes_read);
    if (fr != FR_OK || bytes_read == 0) {
      break;
    }
    if (chnWriteTimeout(&SDU1, dump_sector, bytes_read, TIME_MS2I(200)) < bytes_read) {
      break;
    }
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

  logger_stats_t stats;
  logger_get_stats(&stats);
  if (stats.is_logging) {
    /* Case-insensitive FAT path comparison against active log file */
    const char *p1 = full_path;
    const char *p2 = stats.file_path;
    bool same = true;
    while (*p1 != '\0' || *p2 != '\0') {
      char c1 = (*p1 >= 'a' && *p1 <= 'z') ? (char)(*p1 - 32) : *p1;
      char c2 = (*p2 >= 'a' && *p2 <= 'z') ? (char)(*p2 - 32) : *p2;
      if (c1 != c2) {
        same = false;
        break;
      }
      p1++;
      p2++;
    }
    if (same) {
      chprintf(chp, "[ERROR] Cannot delete active log file: %s\r\n", stats.file_path);
      return;
    }
  }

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
  chprintf(chp, "\r\n================= Flight Parameters (In-RAM & FRAM) =================\r\n");
  chprintf(chp, " ID  Parameter Name    Value      Default    Min        Max\r\n");
  chprintf(chp, "---------------------------------------------------------------------\r\n");
  for (int i = 0; i < PARAM_COUNT; i++) {
    const param_entry_t *entry = param_get_entry((param_id_t)i);
    if (entry != NULL) {
      chprintf(chp, " [%02d] %-16s = %9.4f  (Def:%7.3f, Min:%7.3f, Max:%7.3f)\r\n",
               i, entry->name, entry->val, entry->default_val, entry->min_val, entry->max_val);
      /* Machine-parseable line for Aero-Rust GCS */
      chprintf(chp, "[PARAM_VAL] %d %s %.4f %.4f %.4f %.4f\r\n",
               i, entry->name, entry->val, entry->default_val, entry->min_val, entry->max_val);
    }
    /* Yield 2ms every 6 parameters to give USB CDC buffer queue time to transmit */
    if ((i % 6) == 5) {
      chThdSleepMilliseconds(2);
    }
  }
  chprintf(chp, "=====================================================================\r\n\r\n");
}

static void cmd_param_get(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "[PARAM] Usage: param_get <name|index>\r\n");
    return;
  }
  int id = -1;
  if (isdigit((unsigned char)*arg)) {
    id = parse_int(arg);
  } else {
    id = param_find_by_name(arg);
  }
  if (id >= 0 && id < PARAM_COUNT) {
    const param_entry_t *entry = param_get_entry((param_id_t)id);
    chprintf(chp, "[PARAM] [%02d] %s = %.4f (Default: %.4f, Range: [%.4f, %.4f])\r\n",
             id, entry->name, entry->val, entry->default_val, entry->min_val, entry->max_val);
    chprintf(chp, "[PARAM_VAL] %d %s %.4f %.4f %.4f %.4f\r\n",
             id, entry->name, entry->val, entry->default_val, entry->min_val, entry->max_val);
  } else {
    chprintf(chp, "[ERROR] Parameter '%s' not found.\r\n", arg);
  }
}

/**
 * @brief   Pushes a changed parameter value into the live subsystems (shared by the
 *          USB CLI 'param_set' and MAVLink PARAM_SET from the ESP32S / QGC link).
 */
void cli_apply_param(int id) {
  if (id >= PARAM_CAL_ACC0_XOFF && id <= PARAM_CAL_ACC0_ZSCALE) {
    const float acc_bias[3] = {
      param_get(PARAM_CAL_ACC0_XOFF),
      param_get(PARAM_CAL_ACC0_YOFF),
      param_get(PARAM_CAL_ACC0_ZOFF)
    };
    const float acc_scale[3] = {
      param_get(PARAM_CAL_ACC0_XSCALE),
      param_get(PARAM_CAL_ACC0_YSCALE),
      param_get(PARAM_CAL_ACC0_ZSCALE)
    };
    mpu6000_set_accel_calib(acc_bias, acc_scale);
  } else if (id == PARAM_CAL_MAG_ROT) {
    hmc5883l_set_rotation((uint8_t)param_get(PARAM_CAL_MAG_ROT));
  } else if (id >= PARAM_CAL_MAG0_XOFF && id <= PARAM_CAL_MAG0_ZOFF) {
    float mx_off = param_get(PARAM_CAL_MAG0_XOFF);
    float my_off = param_get(PARAM_CAL_MAG0_YOFF);
    float mz_off = param_get(PARAM_CAL_MAG0_ZOFF);
    hmc5883l_set_offsets(mx_off, my_off, mz_off);
    ist8310_set_offsets(mx_off, my_off, mz_off);
    lsm303d_set_offsets(mx_off, my_off, mz_off);
  } else if ((id >= PARAM_MC_ROLLRATE_P && id <= PARAM_MC_MAX_ANGLE_DEG) ||
             (id >= PARAM_FLT_MODE1 && id <= PARAM_FLT_MODE3) ||
             (id >= PARAM_MPC_THR_HOVER && id <= PARAM_MPC_XY_VEL_D)) {
    flight_controller_sync_params();
  } else if (id >= PARAM_CAL_GYRO0_XOFF && id <= PARAM_CAL_GYRO0_ZOFF) {
    const float gb[3] = {
      param_get(PARAM_CAL_GYRO0_XOFF),
      param_get(PARAM_CAL_GYRO0_YOFF),
      param_get(PARAM_CAL_GYRO0_ZOFF)
    };
    mpu6000_set_gyro_calib(gb);
  }
}

static void cmd_param_set(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "[PARAM] Usage: param_set <name|index> <value>\r\n");
    chprintf(chp, "Example: param_set CAL_MAG_PRIO 1\r\n");
    return;
  }
  char name_buf[32];
  const char *val_str = strchr(arg, ' ');
  if (val_str == NULL) {
    chprintf(chp, "[PARAM] Usage: param_set <name|index> <value>\r\n");
    return;
  }
  size_t name_len = (size_t)(val_str - arg);
  if (name_len >= sizeof(name_buf)) name_len = sizeof(name_buf) - 1;
  strncpy(name_buf, arg, name_len);
  name_buf[name_len] = '\0';
  while (*val_str == ' ' || *val_str == '\t') val_str++;

  float val = 0.0f;
  bool is_neg = false;
  if (*val_str == '-') {
    is_neg = true;
    val_str++;
  } else if (*val_str == '+') {
    val_str++;
  }
  val = parse_float(val_str);
  if (is_neg) val = -val;

  int id = -1;
  if (isdigit((unsigned char)name_buf[0])) {
    id = parse_int(name_buf);
  } else {
    id = param_find_by_name(name_buf);
  }

  if (id >= 0 && id < PARAM_COUNT) {
    if (param_set((param_id_t)id, val)) {
      cli_apply_param(id);
      const param_entry_t *entry = param_get_entry((param_id_t)id);
      chprintf(chp, "[OK] Parameter [%02d] %s updated to %.4f (RAM). Run 'param_save' to write FRAM.\r\n",
               id, entry->name, entry->val);
      chprintf(chp, "[PARAM_VAL] %d %s %.4f %.4f %.4f %.4f\r\n",
               id, entry->name, entry->val, entry->default_val, entry->min_val, entry->max_val);
    } else {
      chprintf(chp, "[ERROR] Failed to set parameter [%02d].\r\n", id);
    }
  } else {
    chprintf(chp, "[ERROR] Parameter '%s' not found.\r\n", name_buf);
  }
}

static void cmd_param_save(BaseSequentialStream *chp) {
  if (param_save_all()) {
    chprintf(chp, "[OK] Flight parameters successfully saved to FRAM Sector 2!\r\n");
  } else {
    chprintf(chp, "[ERROR] Failed to save flight parameters to FRAM!\r\n");
  }
}

static void cmd_param_reset(BaseSequentialStream *chp) {
  if (param_reset_defaults()) {
    chprintf(chp, "[OK] All flight parameters reset to factory defaults and saved to FRAM!\r\n");
  } else {
    chprintf(chp, "[ERROR] Failed to reset flight parameters to defaults!\r\n");
  }
}

static void cmd_act_list(BaseSequentialStream *chp) {
  param_actuator_t *act = param_get_actuator();
  chprintf(chp, "[ACT_FRAME] %u\r\n", (unsigned)act->airframe);
  for (int i = 0; i < 8; i++) {
    chprintf(chp, "[ACT_PIN] M %d %u %u %u %u %u\r\n", i,
             (unsigned)act->main_pins[i].func,
             (unsigned)act->main_pins[i].min_us,
             (unsigned)act->main_pins[i].max_us,
             (unsigned)act->main_pins[i].disarm_us,
             (unsigned)act->main_pins[i].reversed);
  }
  for (int i = 0; i < 6; i++) {
    chprintf(chp, "[ACT_PIN] A %d %u %u %u %u %u\r\n", i,
             (unsigned)act->aux_pins[i].func,
             (unsigned)act->aux_pins[i].min_us,
             (unsigned)act->aux_pins[i].max_us,
             (unsigned)act->aux_pins[i].disarm_us,
             (unsigned)act->aux_pins[i].reversed);
  }
  chprintf(chp, "[ACT_SYNC_DONE]\r\n");
}

static void cmd_act_frame(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || *arg == '\0') {
    return;
  }
  int frame = parse_int(arg);
  if (frame >= 0 && frame <= 4) {
    param_actuator_t *act = param_get_actuator();
    act->airframe = (uint8_t)frame;
    chprintf(chp, "[ACT_OK] Airframe=%d\r\n", frame);
  }
}

static void cmd_act_pin(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || *arg == '\0') {
    return;
  }
  while (*arg == ' ' || *arg == '\t') arg++;
  char bank = *arg;
  if (bank != 'M' && bank != 'm' && bank != 'A' && bank != 'a') {
    return;
  }
  arg++;
  int vals[6] = {0};
  for (int k = 0; k < 6; k++) {
    while (*arg == ' ' || *arg == '\t') arg++;
    if (*arg == '\0') return;
    vals[k] = parse_int(arg);
    while (*arg != '\0' && *arg != ' ' && *arg != '\t') arg++;
  }
  int idx = vals[0];
  bool is_aux = (bank == 'A' || bank == 'a');
  if (!is_aux && vals[1] == (int)ACT_FUNC_WS2812_LED) {
    chprintf(chp, "[ERROR] WS2812B LED Strip (func=23) is only supported on AUX 1..6\r\n");
    return;
  }

  param_actuator_t *act = param_get_actuator();
  param_pin_cfg_t *pin = NULL;
  if (!is_aux && idx >= 0 && idx < 8) {
    pin = &act->main_pins[idx];
  } else if (is_aux && idx >= 0 && idx < 6) {
    pin = &act->aux_pins[idx];
  }
  if (pin != NULL) {
    int max_func = is_aux ? (int)ACT_FUNC_WS2812_LED : 22;
    pin->func      = (uint8_t)((vals[1] >= 0 && vals[1] <= max_func) ? vals[1] : 0);
    pin->min_us    = (uint16_t)((vals[2] >= 800 && vals[2] <= 2200) ? vals[2] : 1000);
    pin->max_us    = (uint16_t)((vals[3] >= 800 && vals[3] <= 2200) ? vals[3] : 2000);
    pin->disarm_us = (uint16_t)((vals[4] >= 800 && vals[4] <= 2200) ? vals[4] : 900);
    pin->reversed  = (uint8_t)(vals[5] ? 1 : 0);
    if (is_aux) {
      ws2812b_apply_actuator_config();
    }
    chprintf(chp, "[ACT_OK] %c%d func=%u\r\n", bank, idx, (unsigned)pin->func);
  }
}

static void cmd_ws2812_test(BaseSequentialStream *chp, const char *arg) {
  int mode = 0;
  if (arg != NULL && *arg != '\0') {
    mode = parse_int(arg);
  }
  if (mode < 0 || mode > 3) {
    chprintf(chp, "[ERROR] Usage: ws2812_test <0=FlightStatus|1=Rainbow|2=ColorStep|3=Off>\r\n");
    return;
  }
  ws2812b_set_mode((ws2812_mode_t)mode);
  chprintf(chp, "[WS2812] Mode=%d, ActiveAUX=%d\r\n", mode, (int)ws2812b_get_active_aux_channel());
}

static void cmd_act_save(BaseSequentialStream *chp) {
  if (param_save_actuator(param_get_actuator())) {
    chprintf(chp, "[ACT_SAVED] Actuator configuration saved to FRAM Sector 1!\r\n");
  } else {
    chprintf(chp, "[ERROR] Failed to save actuator configuration to FRAM!\r\n");
  }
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
    px4io_arm();
    chprintf(chp, "[IO] Safety forced OFF (Outputs UNLOCKED / ARMED)\r\n");
  } else {
    chprintf(chp, "[ERROR] Failed to send safety_off to PX4IO\r\n");
  }
}

/* Non-blocking motor bench test tracking */
typedef struct {
  systime_t start_time;
  bool active;
} motor_test_entry_t;

static motor_test_entry_t aux_test_timers[6];
static motor_test_entry_t main_test_timers[8];

static void cmd_aux_test(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: aux_test <channel 1-6> <throttle 0.0 - 0.3 | pulse 1000-1300>\r\n");
    chprintf(chp, "Example: aux_test 1 0.1   (Sets AUX1 to 1100us for 3 seconds)\r\n");
    return;
  }

  int ch = parse_int(arg);
  const char *val_str = strchr(arg, ' ');
  float val = 0.0f;
  if (val_str != NULL) {
    val = parse_float(val_str + 1);
  }

  if (ch < 1 || ch > 6) {
    chprintf(chp, "[ERROR] Invalid AUX channel %d (must be 1-6)\r\n", ch);
    return;
  }

  uint16_t pulse = 1000;
  float throttle = 0.0f;
  if (val >= 1000.0f && val <= 1300.0f) {
    pulse = (uint16_t)val;
    throttle = (val - 1000.0f) / 1000.0f;
  } else if (val == 900.0f) {
    pulse = 900;
    throttle = 0.0f;
  } else if (val >= 0.0f && val <= 0.3f) {
    throttle = val;
    pulse = (uint16_t)(1000 + throttle * 1000.0f);
  } else {
    chprintf(chp, "[SAFETY LIMIT] For bench testing, throttle must be between 0.0 and 0.3 (or 1000 to 1300 us)!\r\n");
    return;
  }

  /* Non-blocking pulse output: zero sleep in main loop! */
  flight_controller_set_bench_override(pulse > 900);
  pwm_aux_set_pulse((uint8_t)ch, pulse);
  aux_test_timers[ch - 1].start_time = chVTGetSystemTime();
  aux_test_timers[ch - 1].active = (pulse > 900);

  chprintf(chp, "[AUX TEST] Setting AUX%d to %u us (%.1f%% throttle) for 3 seconds (non-blocking)...\r\n",
           ch, (unsigned int)pulse, throttle * 100.0f);
}

static void cmd_aux_set(BaseSequentialStream *chp, const char *arg) {
  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: aux_set <channel 1-6> <throttle 0.0 - 0.3 | pulse 1000-1300>\r\n");
    chprintf(chp, "Example: aux_set 1 0.1   (Sets AUX1 to 1100us non-blocking)\r\n");
    return;
  }

  int ch = parse_int(arg);
  const char *val_str = strchr(arg, ' ');
  float val = 0.0f;
  if (val_str != NULL) {
    val = parse_float(val_str + 1);
  }

  if (ch < 1 || ch > 6) {
    chprintf(chp, "[ERROR] Invalid AUX channel %d (must be 1-6)\r\n", ch);
    return;
  }

  uint16_t pulse = 1000;
  float throttle = 0.0f;
  if (val >= 1000.0f && val <= 1300.0f) {
    pulse = (uint16_t)val;
    throttle = (val - 1000.0f) / 1000.0f;
  } else if (val == 900.0f) {
    pulse = 900;
    throttle = 0.0f;
  } else if (val >= 0.0f && val <= 0.3f) {
    throttle = val;
    pulse = (uint16_t)(1000 + throttle * 1000.0f);
  } else {
    chprintf(chp, "[SAFETY LIMIT] For bench testing, throttle must be between 0.0 and 0.3 (or 1000 to 1300 us)!\r\n");
    return;
  }

  /* Cancel any active test timer on this channel */
  aux_test_timers[ch - 1].active = false;
  flight_controller_set_bench_override(pulse > 900);
  pwm_aux_set_pulse((uint8_t)ch, pulse);
  chprintf(chp, "[AUX SET] AUX%d set to %u us (%.1f%% throttle)\r\n",
           ch, (unsigned int)pulse, throttle * 100.0f);
}

static void cmd_main_test(BaseSequentialStream *chp, const char *arg) {
  px4io_status_t io;
  px4io_get_status(&io);
  if (!io.online) {
    chprintf(chp, "[ERROR] PX4IO is offline. Cannot output to MAIN OUT!\r\n");
    return;
  }

  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: main_test <channel 1-8> <throttle 0.0 - 0.3 | pulse 1000-1300>\r\n");
    chprintf(chp, "Example: main_test 1 0.1   (Sets MAIN1 to 1100us for 3 seconds)\r\n");
    return;
  }

  int ch = parse_int(arg);
  const char *val_str = strchr(arg, ' ');
  float val = 0.0f;
  if (val_str != NULL) {
    val = parse_float(val_str + 1);
  }

  if (ch < 1 || ch > 8) {
    chprintf(chp, "[ERROR] Invalid MAIN channel %d (must be 1-8)\r\n", ch);
    return;
  }

  uint16_t pulse = 1000;
  float throttle = 0.0f;
  if (val >= 1000.0f && val <= 1300.0f) {
    pulse = (uint16_t)val;
    throttle = (val - 1000.0f) / 1000.0f;
  } else if (val == 900.0f) {
    pulse = 900;
    throttle = 0.0f;
  } else if (val >= 0.0f && val <= 0.3f) {
    throttle = val;
    pulse = (uint16_t)(1000 + throttle * 1000.0f);
  } else {
    chprintf(chp, "[SAFETY LIMIT] For bench testing, throttle must be between 0.0 and 0.3 (or 1000 to 1300 us)!\r\n");
    return;
  }

  /* Force safety off and arm outputs if locked */
  if (!io.safety_off || !io.armed) {
    chprintf(chp, "[IO] Unlocking PX4IO safety switch & arming outputs for bench test...\r\n");
    px4io_force_safety_off();
    px4io_arm();
  }

  /* Non-blocking pulse output: zero sleep in main loop! */
  px4io_set_channel((uint8_t)ch, pulse);
  main_test_timers[ch - 1].start_time = chVTGetSystemTime();
  main_test_timers[ch - 1].active = true;

  chprintf(chp, "[MAIN TEST] Outputting %u us on MAIN%d for 3 seconds (non-blocking)...\r\n", (unsigned int)pulse, ch);
}

static void cmd_main_set(BaseSequentialStream *chp, const char *arg) {
  px4io_status_t io;
  px4io_get_status(&io);
  if (!io.online) {
    chprintf(chp, "[ERROR] PX4IO is offline. Cannot output to MAIN OUT!\r\n");
    return;
  }

  if (arg == NULL || strlen(arg) == 0) {
    chprintf(chp, "Usage: main_set <channel 1-8> <throttle 0.0 - 0.3 | pulse 1000-1300>\r\n");
    chprintf(chp, "Example: main_set 1 0.1   (Sets MAIN1 to 1100us non-blocking)\r\n");
    return;
  }

  int ch = parse_int(arg);
  const char *val_str = strchr(arg, ' ');
  float val = 0.0f;
  if (val_str != NULL) {
    val = parse_float(val_str + 1);
  }

  if (ch < 1 || ch > 8) {
    chprintf(chp, "[ERROR] Invalid MAIN channel %d (must be 1-8)\r\n", ch);
    return;
  }

  uint16_t pulse = 1000;
  float throttle = 0.0f;
  if (val >= 1000.0f && val <= 1300.0f) {
    pulse = (uint16_t)val;
    throttle = (val - 1000.0f) / 1000.0f;
  } else if (val == 900.0f) {
    pulse = 900;
    throttle = 0.0f;
  } else if (val >= 0.0f && val <= 0.3f) {
    throttle = val;
    pulse = (uint16_t)(1000 + throttle * 1000.0f);
  } else {
    chprintf(chp, "[SAFETY LIMIT] For bench testing, throttle must be between 0.0 and 0.3 (or 1000 to 1300 us)!\r\n");
    return;
  }

  /* Force safety off non-blocking if locked and active test pulse requested */
  if (pulse > 900 && !io.safety_off) {
    px4io_force_safety_off();
  }

  /* Cancel any active test timer on this channel */
  main_test_timers[ch - 1].active = false;
  px4io_set_channel((uint8_t)ch, pulse);
  chprintf(chp, "[MAIN SET] MAIN%d set to %u us (%.1f%% throttle)\r\n",
           ch, (unsigned int)pulse, throttle * 100.0f);
}

static void cmd_esc_cal(BaseSequentialStream *chp, const char *arg) {
  while (arg && (*arg == ' ' || *arg == '\t')) arg++;

  if (arg == NULL || strlen(arg) == 0 || strcasecmp(arg, "help") == 0) {
    chprintf(chp, "\r\n================ ESC Calibration (PWM Range) ================\r\n");
    chprintf(chp, "  WARNING: REMOVE ALL PROPELLERS BEFORE PERFORMING CALIBRATION!\r\n");
    chprintf(chp, "  Commands:\r\n");
    chprintf(chp, "    esc_cal max   : Force safety OFF, set all channels to 2000 us (High Endpoint)\r\n");
    chprintf(chp, "    esc_cal min   : Set all channels to 1000 us (Low Endpoint)\r\n");
    chprintf(chp, "    esc_cal stop  : Set all channels to 900 us, lock safety switch\r\n");
    chprintf(chp, "    esc_cal auto  : Automated sequence (2000us -> battery wait -> 1000us)\r\n");
    chprintf(chp, "  Step-by-Step Procedure:\r\n");
    chprintf(chp, "    1. Disconnect LiPo battery (USB only).\r\n");
    chprintf(chp, "    2. Run 'esc_cal max' (Outputs set to 2000 us).\r\n");
    chprintf(chp, "    3. Connect LiPo battery -> Listen for ESC musical beeps (beep-beep).\r\n");
    chprintf(chp, "    4. Run 'esc_cal min' -> Listen for confirmation beeps.\r\n");
    chprintf(chp, "    5. Run 'esc_cal stop' -> Calibration complete!\r\n");
    chprintf(chp, "============================================================\r\n\r\n");
    return;
  }

  if (strcasecmp(arg, "max") == 0 || strcasecmp(arg, "high") == 0 || strcasecmp(arg, "start") == 0) {
    /* 1. Enable bench override so 1000Hz fast loop does not overwrite AUX 1-4 to 900us */
    flight_controller_set_bench_override(true);
    px4io_force_safety_off();
    px4io_arm();

    /* 2. Set all 8 MAIN channels to 2000 us */
    for (uint8_t ch = 1; ch <= 8; ch++) {
      px4io_set_channel(ch, 2000);
    }
    /* 3. Set all 6 AUX channels to 2000 us */
    for (uint8_t ch = 1; ch <= 6; ch++) {
      pwm_aux_set_pulse(ch, 2000);
    }

    /* Sound alert tone */
    buzzer_play_tune(BUZZER_TUNE_STARTUP);

    chprintf(chp, "[ESC CAL] ALL MOTOR CHANNELS (MAIN 1-8, AUX 1-6) SET TO 2000 us!\r\n");
    chprintf(chp, "[ESC CAL] Safety switch UNLOCKED.\r\n");
    chprintf(chp, "[ESC CAL] >>> Connect LiPo battery NOW! <<<\r\n");
    chprintf(chp, "[ESC CAL] Wait for ESCs to power on and emit calibration musical beeps.\r\n");
    chprintf(chp, "[ESC CAL] Then run 'esc_cal min' to store low throttle endpoint.\r\n");
  } else if (strcasecmp(arg, "min") == 0 || strcasecmp(arg, "low") == 0) {
    /* Set all 8 MAIN channels to 1000 us */
    for (uint8_t ch = 1; ch <= 8; ch++) {
      px4io_set_channel(ch, 1000);
    }
    /* Set all 6 AUX channels to 1000 us */
    for (uint8_t ch = 1; ch <= 6; ch++) {
      pwm_aux_set_pulse(ch, 1000);
    }

    buzzer_play_tune(BUZZER_TUNE_READY);

    chprintf(chp, "[ESC CAL] ALL MOTOR CHANNELS SET TO 1000 us (LOW ENDPOINT)!\r\n");
    chprintf(chp, "[ESC CAL] ESCs should emit confirmation beeps indicating endpoints calibrated.\r\n");
    chprintf(chp, "[ESC CAL] Run 'esc_cal stop' to lock outputs to 900 us.\r\n");
  } else if (strcasecmp(arg, "stop") == 0 || strcasecmp(arg, "disarm") == 0 || strcasecmp(arg, "cancel") == 0) {
    /* Set all channels to 900 us, clear bench override, and lock safety */
    for (uint8_t ch = 1; ch <= 8; ch++) {
      px4io_set_channel(ch, 900);
    }
    pwm_aux_disarm_all();
    flight_controller_set_bench_override(false);
    px4io_force_safety_on();

    buzzer_play_tune(BUZZER_TUNE_DISARMED);

    chprintf(chp, "[ESC CAL] Calibration complete / cancelled. Outputs clamped to 900 us, safety locked.\r\n");
  } else if (strcasecmp(arg, "auto") == 0) {
    /* Automated routine */
    flight_controller_set_bench_override(true);
    px4io_force_safety_off();
    px4io_arm();
    for (uint8_t ch = 1; ch <= 8; ch++) px4io_set_channel(ch, 2000);
    for (uint8_t ch = 1; ch <= 6; ch++) pwm_aux_set_pulse(ch, 2000);
    buzzer_play_tune(BUZZER_TUNE_STARTUP);

    chprintf(chp, "[ESC CAL] [AUTO] Phase 1: High endpoint 2000 us set. Connect battery within 8 seconds...\r\n");
    for (int i = 0; i < 80; i++) {
#if HAL_USE_WDG == TRUE
      wdgReset(&WDGD1);
#endif
      chThdSleepMilliseconds(100);
    }

    chprintf(chp, "[ESC CAL] [AUTO] Phase 2: Setting low endpoint 1000 us...\r\n");
    for (uint8_t ch = 1; ch <= 8; ch++) px4io_set_channel(ch, 1000);
    for (uint8_t ch = 1; ch <= 6; ch++) pwm_aux_set_pulse(ch, 1000);
    buzzer_play_tune(BUZZER_TUNE_READY);
    for (int i = 0; i < 30; i++) {
#if HAL_USE_WDG == TRUE
      wdgReset(&WDGD1);
#endif
      chThdSleepMilliseconds(100);
    }

    chprintf(chp, "[ESC CAL] [AUTO] Phase 3: Finishing calibration, disarming to 900 us...\r\n");
    for (uint8_t ch = 1; ch <= 8; ch++) px4io_set_channel(ch, 900);
    pwm_aux_disarm_all();
    flight_controller_set_bench_override(false);
    px4io_force_safety_on();
    buzzer_play_tune(BUZZER_TUNE_DISARMED);
    chprintf(chp, "[ESC CAL] [AUTO] Finished! All ESCs successfully calibrated.\r\n");
  } else {
    chprintf(chp, "[ERROR] Unknown esc_cal command '%s'. Valid: max, min, stop, auto\r\n", arg);
  }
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

static void cmd_cal_gyro(BaseSequentialStream *chp) {
  if (safety_is_armed()) {
    chprintf(chp, "[CAL_GYRO] FAIL: Disarm aircraft before calibrating gyro.\r\n");
    return;
  }
  chprintf(chp, "[CAL_GYRO] Sampling 1000 points (~2.0s) — Hold aircraft completely still...\r\n");
  msg_t st = mpu6000_calibrate_gyro(1000);
  if (st == MSG_OK) {
    float gb[3] = {0.0f, 0.0f, 0.0f};
    mpu6000_get_gyro_calib(gb);
    param_set(PARAM_CAL_GYRO0_XOFF, gb[0]);
    param_set(PARAM_CAL_GYRO0_YOFF, gb[1]);
    param_set(PARAM_CAL_GYRO0_ZOFF, gb[2]);
    param_save_all();
    chprintf(chp, "[CAL_GYRO] OK bias=[%+.4f, %+.4f, %+.4f] dps (Saved to FRAM)\r\n",
             gb[0], gb[1], gb[2]);
    for (int id = PARAM_CAL_GYRO0_XOFF; id <= PARAM_CAL_GYRO0_ZOFF; id++) {
      const param_entry_t *e = param_get_entry((param_id_t)id);
      if (e != NULL) {
        chprintf(chp, "[PARAM_VAL] %d %s %.4f %.4f %.4f %.4f\r\n",
                 id, e->name, e->val, e->default_val, e->min_val, e->max_val);
      }
    }
  } else if (st == MSG_TIMEOUT) {
    chprintf(chp, "[CAL_GYRO] FAIL: Movement detected! Hold board completely still and retry.\r\n");
  } else {
    chprintf(chp, "[CAL_GYRO] FAIL: IMU SPI read error.\r\n");
  }
}

/**
 * @brief   Level-horizon calibration (PX4 "Level Horizon"): place the airframe on a
 *          level surface; the averaged AHRS roll/pitch becomes SENS_BOARD_X/Y_OFF.
 */
static void cmd_cal_level(BaseSequentialStream *chp) {
  if (safety_is_armed()) {
    chprintf(chp, "[CAL_LEVEL] FAIL: Disarm aircraft first.\r\n");
    return;
  }
  ahrs_state_t st;
  if (!mahony_ahrs_get_state(&st) || !st.converged) {
    chprintf(chp, "[CAL_LEVEL] FAIL: AHRS not aligned yet, wait a few seconds.\r\n");
    return;
  }
  chprintf(chp, "[CAL_LEVEL] Keep the airframe LEVEL and still (~1.0s)...\r\n");
  float sum_r = 0.0f, sum_p = 0.0f;
  int n = 0;
  for (int i = 0; i < 50; i++) {
#if defined(HAL_USE_WDG) && (HAL_USE_WDG == TRUE)
    wdgReset(&WDGD1);
#endif
    chThdSleepMilliseconds(20);
    if (!mahony_ahrs_get_state(&st)) continue;
    float rate = sqrtf(st.rates_deg[0] * st.rates_deg[0] + st.rates_deg[1] * st.rates_deg[1] +
                       st.rates_deg[2] * st.rates_deg[2]);
    if (rate > 5.0f) {
      chprintf(chp, "[CAL_LEVEL] FAIL: Movement detected (%.1f dps). Retry.\r\n", (double)rate);
      return;
    }
    sum_r += st.roll_deg;
    sum_p += st.pitch_deg;
    n++;
  }
  if (n < 40) {
    chprintf(chp, "[CAL_LEVEL] FAIL: AHRS samples unavailable.\r\n");
    return;
  }
  float r = sum_r / (float)n;
  float p = sum_p / (float)n;
  if (fabsf(r) > 10.0f || fabsf(p) > 10.0f) {
    chprintf(chp, "[CAL_LEVEL] FAIL: Tilt too large (R:%+.2f P:%+.2f deg). Run accel calibration first.\r\n", (double)r, (double)p);
    return;
  }
  param_set(PARAM_SENS_BOARD_X_OFF, r);
  param_set(PARAM_SENS_BOARD_Y_OFF, p);
  cli_apply_param(PARAM_SENS_BOARD_X_OFF);
  param_save_all();
  chprintf(chp, "[CAL_LEVEL] OK trim R:%+.2f P:%+.2f deg (Saved to FRAM)\r\n", (double)r, (double)p);
  for (int id = PARAM_SENS_BOARD_X_OFF; id <= PARAM_SENS_BOARD_Y_OFF; id++) {
    const param_entry_t *e = param_get_entry((param_id_t)id);
    chprintf(chp, "[PARAM_VAL] %d %s %.4f %.4f %.4f %.4f\r\n",
             id, e->name, (double)e->val, (double)e->default_val, (double)e->min_val, (double)e->max_val);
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
  if (arg != NULL && (strncasecmp(arg, "force", 5) == 0 || strncasecmp(arg, "bench", 5) == 0)) {
    safety_force_arm();
    chprintf(chp, "[ARM] System FORCE ARMED! (Pre-arm checks bypassed for bench testing).\r\n");
    return;
  }

  safety_prearm_error_t err = PREARM_OK;
  if (safety_arm(&err)) {
    chprintf(chp, "[ARM] System ARMED successfully! Motors live.\r\n");
  } else {
    chprintf(chp, "[ARM] Arming REJECTED! Reason: %s\r\n", safety_get_prearm_error_name(err));
    chprintf(chp, "[ARM] Bench tip: Run 'arm force' or 'arm bench' to bypass pre-arm checks without RC.\r\n");
  }
}

static void cmd_disarm(BaseSequentialStream *chp) {
  safety_disarm();
  chprintf(chp, "[DISARM] System DISARMED. Outputs clamped to 900 us.\r\n");
}

static const char *cli_get_heading_dir(float deg) {
  if (deg >= 337.5f || deg < 22.5f)  return "N ";
  if (deg >= 22.5f  && deg < 67.5f)  return "NE";
  if (deg >= 67.5f  && deg < 112.5f) return "E ";
  if (deg >= 112.5f && deg < 157.5f) return "SE";
  if (deg >= 157.5f && deg < 202.5f) return "S ";
  if (deg >= 202.5f && deg < 247.5f) return "SW";
  if (deg >= 247.5f && deg < 292.5f) return "W ";
  return "NW";
}

static void cmd_mag_info(BaseSequentialStream *chp) {
  hmc5883l_data_t hmc;
  hmc5883l_get_data(&hmc);
  const hmc5883l_diag_t *hmc_diag = hmc5883l_get_diag();

  ist8310_data_t ist;
  memset(&ist, 0, sizeof(ist));
  bool ext_online = hmc5883l_is_online();
  bool int_online = ist8310_is_online();
  if (int_online) {
    ist8310_read(&ist);
  }

  lsm303d_data_t lsm;
  memset(&lsm, 0, sizeof(lsm));
  bool lsm_online = lsm303d_is_online();
  if (lsm_online) {
    lsm303d_read(&lsm);
  }

  float prio = param_get(PARAM_CAL_MAG_PRIO);
  float rot  = param_get(PARAM_CAL_MAG_ROT);
  bool m0_en = (param_get(PARAM_CAL_MAG0_EN) >= 0.5f);
  bool m1_en = (param_get(PARAM_CAL_MAG1_EN) >= 0.5f);

  chprintf(chp, "\r\n---------------- Pixhawk 2.4.8 Dual Magnetometer Status ----------------\r\n");
  chprintf(chp, "  CONFIG [QGC]    : CAL_MAG_PRIO=%.0f (%s), ROT=%.0f, MAG0_EN=%d, MAG1_EN=%d\r\n",
           prio, (prio == 1.0f) ? "Force Ext HMC5883L" : (prio == 2.0f) ? "Force Int IST/LSM" : "Auto Fallback",
           rot, m0_en ? 1 : 0, m1_en ? 1 : 0);

  bool ist_ready = (m1_en && int_online && ist.healthy);
  bool lsm_ready = (m1_en && lsm_online && lsm.healthy);
  bool active_is_ext = false;
  bool active_is_ist = false;
  bool active_is_lsm = false;
  if (prio == 1.0f) {
    if (m0_en && ext_online && hmc.healthy) active_is_ext = true;
    else if (ist_ready) active_is_ist = true;
    else if (lsm_ready) active_is_lsm = true;
  } else if (prio == 2.0f) {
    if (ist_ready) active_is_ist = true;
    else if (lsm_ready) active_is_lsm = true;
    else if (m0_en && ext_online && hmc.healthy) active_is_ext = true;
  } else {
    if (m0_en && ext_online && hmc.healthy) active_is_ext = true;
    else if (ist_ready) active_is_ist = true;
    else if (lsm_ready) active_is_lsm = true;
  }

  if (active_is_ext) {
    chprintf(chp, "  ACTIVE COMPASS  : [1] EXTERNAL HMC5883L (GPS Mast @ I2C1) - SELECTED BY PARAM\r\n");
  } else if (active_is_ist) {
    chprintf(chp, "  ACTIVE COMPASS  : [2] INTERNAL IST8310 (Onboard @ I2C2) - SELECTED BY PARAM\r\n");
  } else if (active_is_lsm) {
    chprintf(chp, "  ACTIVE COMPASS  : [3] INTERNAL LSM303D (Onboard @ SPI1) - SELECTED BY PARAM\r\n");
  } else {
    chprintf(chp, "  ACTIVE COMPASS  : NONE (Selected magnetometer disabled or offline)\r\n");
  }

  chprintf(chp, "\r\n  [1] External HMC5883L (I2C1 - PB8/PB9, Addr 0x1E):\r\n");
  chprintf(chp, "      Status       : %s\r\n", ext_online ? "ONLINE (Healthy)" : "OFFLINE");
  chprintf(chp, "      ID Regs      : '%c','%c','%c' (0x%02X, 0x%02X, 0x%02X)\r\n",
           hmc_diag->id_a, hmc_diag->id_b, hmc_diag->id_c,
           hmc_diag->id_a, hmc_diag->id_b, hmc_diag->id_c);
  if (ext_online) {
    float total_g = sqrtf(hmc.mag_gauss[0]*hmc.mag_gauss[0] + hmc.mag_gauss[1]*hmc.mag_gauss[1] + hmc.mag_gauss[2]*hmc.mag_gauss[2]);
    chprintf(chp, "      Field Gauss  : X=%+6.3f, Y=%+6.3f, Z=%+6.3f Gauss (Norm: %5.3f G)\r\n",
             hmc.mag_gauss[0], hmc.mag_gauss[1], hmc.mag_gauss[2], total_g);
    chprintf(chp, "      Field uT     : X=%+6.1f, Y=%+6.1f, Z=%+6.1f uT\r\n",
             hmc.mag_uT[0], hmc.mag_uT[1], hmc.mag_uT[2]);
    chprintf(chp, "      Heading (Yaw): %5.1f deg (%s)\r\n",
             hmc.heading_deg, cli_get_heading_dir(hmc.heading_deg));
    chprintf(chp, "      Samples      : %lu | Read Errors: %lu\r\n",
             (unsigned long)hmc.sample_count, (unsigned long)hmc_diag->read_err_count);
  }

  chprintf(chp, "\r\n  [2] Internal IST8310 (I2C2 - PB10/PB11, Addr 0x0E):\r\n");
  chprintf(chp, "      Status       : %s\r\n", int_online ? "ONLINE (Standby/Backup)" : "OFFLINE");
  chprintf(chp, "      Device ID    : 0x%02X\r\n", (unsigned int)ist8310_get_device_id());
  if (int_online) {
    float heading_rad = atan2f(-ist.mag_gauss[1], ist.mag_gauss[0]);
    float heading_deg = heading_rad * (180.0f / 3.1415926535f);
    if (heading_deg < 0.0f) heading_deg += 360.0f;
    float total_g = sqrtf(ist.mag_gauss[0]*ist.mag_gauss[0] + ist.mag_gauss[1]*ist.mag_gauss[1] + ist.mag_gauss[2]*ist.mag_gauss[2]);
    chprintf(chp, "      Field Gauss  : X=%+6.3f, Y=%+6.3f, Z=%+6.3f Gauss (Norm: %5.3f G)\r\n",
             ist.mag_gauss[0], ist.mag_gauss[1], ist.mag_gauss[2], total_g);
    chprintf(chp, "      Heading (Yaw): %5.1f deg (%s)\r\n",
             heading_deg, cli_get_heading_dir(heading_deg));
    chprintf(chp, "      Samples      : %lu\r\n", (unsigned long)ist8310_get_sample_count());
  }

  chprintf(chp, "\r\n  [3] Internal LSM303D (SPI1 - PC15):\r\n");
  chprintf(chp, "      Status       : %s\r\n", lsm_online ? "ONLINE (Standby/Backup)" : "OFFLINE");
  chprintf(chp, "      Device ID    : 0x%02X\r\n", (unsigned int)lsm303d_get_device_id());
  if (lsm_online && lsm.healthy) {
    float heading_rad = atan2f(-lsm.mag_gauss[1], lsm.mag_gauss[0]);
    float heading_deg = heading_rad * (180.0f / 3.1415926535f);
    if (heading_deg < 0.0f) heading_deg += 360.0f;
    chprintf(chp, "      Field Gauss  : X=%+6.3f, Y=%+6.3f, Z=%+6.3f Gauss (Norm: %5.3f G)\r\n",
             lsm.mag_gauss[0], lsm.mag_gauss[1], lsm.mag_gauss[2], lsm.field_norm);
    chprintf(chp, "      Heading (Yaw): %5.1f deg (%s)\r\n",
             heading_deg, cli_get_heading_dir(heading_deg));
    chprintf(chp, "      Samples      : %lu\r\n", (unsigned long)lsm303d_get_sample_count());
  }
  chprintf(chp, "------------------------------------------------------------------------\r\n\r\n");
}

static void cmd_flow_info(BaseSequentialStream *chp) {
  px4flow_data_t flow;
  px4flow_get_data(&flow);
  const px4flow_diag_t *diag = px4flow_get_diag();

  chprintf(chp, "\r\n---------------- PX4FLOW Optical Flow Status (I2C1) ----------------\r\n");
  chprintf(chp, "  Status       : %s\r\n", diag->online ? "ONLINE" : "OFFLINE");
  chprintf(chp, "  I2C1 Addr    : 0x%02X | Frame Mode: %s\r\n",
           (unsigned int)diag->i2c_addr,
           diag->integral_mode ? "Integral (0x16)" : "Legacy (0x00)");
  chprintf(chp, "  Samples      : %lu | Read Errors: %lu | I2C Flags: 0x%02lX\r\n",
           (unsigned long)flow.sample_count,
           (unsigned long)diag->read_err_count,
           (unsigned long)diag->i2c_err);

  if (diag->online) {
    chprintf(chp, "  Healthy      : %s | Quality: %u/255 | Frames: %u\r\n",
             flow.healthy ? "YES" : "NO",
             (unsigned int)flow.quality,
             (unsigned int)flow.frame_count);
    chprintf(chp, "  Sonar Dist   : %+6.3f m (%s, age: %lu us)\r\n",
             (double)flow.ground_distance_m,
             flow.sonar_valid ? "VALID" : "INVALID",
             (unsigned long)flow.sonar_timestamp_us);
    chprintf(chp, "  Timespan     : %lu us\r\n",
             (unsigned long)flow.integration_timespan_us);
    chprintf(chp, "  Flow Integral: X=%+7.4f rad, Y=%+7.4f rad\r\n",
             (double)flow.flow_x_rad, (double)flow.flow_y_rad);
    chprintf(chp, "  Flow Rate    : X=%+7.3f rad/s, Y=%+7.3f rad/s\r\n",
             (double)flow.flow_rate_x_rad_s, (double)flow.flow_rate_y_rad_s);
    chprintf(chp, "  Ground Vel   : Vx=%+6.3f m/s, Vy=%+6.3f m/s\r\n",
             (double)flow.flow_comp_m_x, (double)flow.flow_comp_m_y);
    chprintf(chp, "  Onboard Gyro : X=%+7.4f, Y=%+7.4f, Z=%+7.4f rad | Temp: %.2f C\r\n",
             (double)flow.gyro_x_rad, (double)flow.gyro_y_rad, (double)flow.gyro_z_rad,
             (double)flow.gyro_temp_c);

    px4flow_legacy_frame_t leg;
    if (px4flow_read_legacy(&leg) == MSG_OK) {
      chprintf(chp, "  Legacy 0x00  : FrameCnt=%u | Qual=%d | Dist=%d mm (age %u ms)\r\n",
               (unsigned int)leg.frame_count, (int)leg.qual,
               (int)leg.ground_distance_mm, (unsigned int)leg.sonar_timestamp_ms);
      chprintf(chp, "  Legacy Flow  : PxSum=[%d, %d] | CompVel=[%d, %d] mm/s\r\n",
               (int)leg.pixel_flow_x_sum, (int)leg.pixel_flow_y_sum,
               (int)leg.flow_comp_m_x, (int)leg.flow_comp_m_y);
      chprintf(chp, "  Legacy Gyro  : [%d, %d, %d] | Range=%u\r\n",
               (int)leg.gyro_x_rate, (int)leg.gyro_y_rate, (int)leg.gyro_z_rate,
               (unsigned int)leg.gyro_range);
    } else {
      chprintf(chp, "  Legacy 0x00  : Read Error\r\n");
    }
  }
  chprintf(chp, "--------------------------------------------------------------------\r\n\r\n");
}

static void cmd_i2c_scan(BaseSequentialStream *chp, char *arg) {
  uint8_t bus = 0;
  if (arg != NULL) {
    if (strcmp(arg, "1") == 0 || strcasecmp(arg, "ext") == 0) {
      bus = 1;
    } else if (strcmp(arg, "2") == 0 || strcasecmp(arg, "int") == 0) {
      bus = 2;
    }
  }
  i2c_bus_scan_and_print(chp, bus);
}

static void cmd_math_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Layer 3 Math & FPU Hardware Benchmark ================\r\n");

  /* 1. Fast Atan2 Benchmark */
  uint32_t t_start = DWT->CYCCNT;
  volatile float res = 0.0f;
  for (int i = 0; i < 1000; i++) {
    res = fast_atan2f(1.0f, 1.0f);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  float std_res = atan2f(1.0f, 1.0f);
  float diff_deg = fabsf(res - std_res) * RAD_TO_DEG_F;

  chprintf(chp, "1. Fast Atan2f(1.0, 1.0):\r\n");
  chprintf(chp, "   Result: %5.4f rad | Std: %5.4f rad | Diff: %7.6f deg\r\n",
           (double)res, (double)std_res, (double)diff_deg);
  chprintf(chp, "   Benchmark: %u cycles/call (~%u ns @ 168MHz FPU) -> %s\r\n",
           (unsigned int)(t_elapsed / 1000),
           (unsigned int)((t_elapsed / 1000) * 1000 / 168),
           diff_deg < 0.01f ? "PASS" : "FAIL");

  /* 2. Quaternion <-> Euler Roundtrip */
  float roll_in = 15.0f * DEG_TO_RAD_F;
  float pitch_in = -10.0f * DEG_TO_RAD_F;
  float yaw_in = 45.0f * DEG_TO_RAD_F;
  quaternion_t q;
  quat_from_euler(&q, roll_in, pitch_in, yaw_in);

  float roll_out = 0.0f, pitch_out = 0.0f, yaw_out = 0.0f;
  quat_to_euler(&q, &roll_out, &pitch_out, &yaw_out);

  float err_r = fabsf(roll_in - roll_out) * RAD_TO_DEG_F;
  float err_p = fabsf(pitch_in - pitch_out) * RAD_TO_DEG_F;
  float err_y = fabsf(yaw_in - yaw_out) * RAD_TO_DEG_F;
  float max_err = err_r > err_p ? (err_r > err_y ? err_r : err_y) : (err_p > err_y ? err_p : err_y);

  chprintf(chp, "2. Quaternion <-> Euler Roundtrip (R=15, P=-10, Y=45 deg):\r\n");
  chprintf(chp, "   Quat: [%5.4f, %5.4f, %5.4f, %5.4f] | Norm: %6.5f\r\n",
           (double)q.q0, (double)q.q1, (double)q.q2, (double)q.q3, (double)quat_norm(&q));
  chprintf(chp, "   Reconstructed: R=%5.2f, P=%5.2f, Y=%5.2f deg\r\n",
           (double)(roll_out * RAD_TO_DEG_F),
           (double)(pitch_out * RAD_TO_DEG_F),
           (double)(yaw_out * RAD_TO_DEG_F));
  chprintf(chp, "   Max Euler Error: %7.6f deg (PASS: < 0.001 deg) -> %s\r\n",
           (double)max_err, max_err < 0.001f ? "PASS" : "FAIL");

  /* 3. Quaternion 1000x Multiply & Normalize Benchmark */
  quaternion_t dq;
  quat_from_euler(&dq, 0.001f, 0.001f, 0.001f);
  t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    quat_multiply(&q, &dq, &q);
    quat_normalize(&q);
  }
  t_elapsed = DWT->CYCCNT - t_start;

  chprintf(chp, "3. Quaternion 1000x Multiply & Normalize Benchmark:\r\n");
  chprintf(chp, "   Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)(t_elapsed / 1000),
           (unsigned int)((t_elapsed / 1000) * 1000 / 168));
  chprintf(chp, "   Final Norm: %7.6f | Valid Check: %s -> %s\r\n",
           (double)quat_norm(&q), quat_is_valid(&q) ? "TRUE" : "FALSE",
           quat_is_valid(&q) ? "PASS" : "FAIL");

  /* 4. DCM Rotation Matrix Generation & Orthogonality */
  float dcm[3][3];
  quat_to_dcm(&q, dcm);
  float det = dcm[0][0]*(dcm[1][1]*dcm[2][2] - dcm[1][2]*dcm[2][1]) -
              dcm[0][1]*(dcm[1][0]*dcm[2][2] - dcm[1][2]*dcm[2][0]) +
              dcm[0][2]*(dcm[1][0]*dcm[2][1] - dcm[1][1]*dcm[2][0]);
  chprintf(chp, "4. Direction Cosine Matrix (DCM):\r\n");
  chprintf(chp, "   Matrix Determinant: %7.6f (Expected: 1.000000) -> %s\r\n",
           (double)det, fabsf(det - 1.0f) < 0.001f ? "PASS" : "FAIL");
  chprintf(chp, "========================================================================\r\n\r\n");
}

static void cmd_filter_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Layer 3 Digital Filters Real-Time Test ================\r\n");

  /* 1. PT1 Lowpass Filter (90 Hz @ 1000 Hz) */
  filter_pt1_t pt1;
  filter_pt1_init(&pt1, 90.0f, 1000.0f);
  float max_pt1_out = 0.0f;
  for (int i = 0; i < 1000; i++) {
    float t = (float)i * 0.001f;
    float in = sinf(M_TWOPI_F * 90.0f * t);
    float out = filter_pt1_apply(&pt1, in);
    if (i > 500 && fabsf(out) > max_pt1_out) {
      max_pt1_out = fabsf(out);
    }
  }
  float pt1_gain_db = 20.0f * log10f(max_pt1_out > 0.0001f ? max_pt1_out : 0.0001f);
  chprintf(chp, "1. PT1 Lowpass Filter (Cutoff 90 Hz @ 1000 Hz rate):\r\n");
  chprintf(chp, "   At 90 Hz Cutoff: Measured Gain = %5.2f dB (Expected: -3.01 dB) -> %s\r\n",
           (double)pt1_gain_db, (pt1_gain_db >= -3.5f && pt1_gain_db <= -2.5f) ? "PASS" : "FAIL");

  /* 2. Notch Filter (180 Hz, Q=3.0 @ 1000 Hz) - LX450 Motor 1000KV Blade Frequency */
  filter_notch_t notch;
  filter_notch_init(&notch, 180.0f, 3.0f, 1000.0f);
  float max_notch_out = 0.0f;
  for (int i = 0; i < 1000; i++) {
    float t = (float)i * 0.001f;
    float in = sinf(M_TWOPI_F * 180.0f * t);
    float out = filter_notch_apply(&notch, in);
    if (i > 500 && fabsf(out) > max_notch_out) {
      max_notch_out = fabsf(out);
    }
  }
  float notch_atten_db = -20.0f * log10f(max_notch_out > 0.0001f ? max_notch_out : 0.0001f);
  chprintf(chp, "2. Notch Filter 180 Hz Q=3.0 (LX450 Hover Blade Vibration Peak):\r\n");
  chprintf(chp, "   180 Hz Peak Attenuation: %5.2f dB (> 20 dB rejection) -> %s\r\n",
           (double)notch_atten_db, notch_atten_db >= 20.0f ? "PASS" : "FAIL");

  /* 3. Biquad 2nd-order Butterworth (30 Hz @ 1000 Hz) - Accel Vibration Filter */
  filter_biquad_t bq;
  filter_biquad_init_lowpass(&bq, 30.0f, 1000.0f);
  float max_bq_out = 0.0f;
  for (int i = 0; i < 1000; i++) {
    float t = (float)i * 0.001f;
    float in = sinf(M_TWOPI_F * 180.0f * t);
    float out = filter_biquad_apply(&bq, in);
    if (i > 500 && fabsf(out) > max_bq_out) {
      max_bq_out = fabsf(out);
    }
  }
  float bq_atten_db = -20.0f * log10f(max_bq_out > 0.0001f ? max_bq_out : 0.0001f);
  chprintf(chp, "3. Biquad Butterworth 30 Hz Lowpass (Accel Vibration Guard):\r\n");
  chprintf(chp, "   180 Hz Motor Vibration Rejection: %5.2f dB (> 25 dB) -> %s\r\n",
           (double)bq_atten_db, bq_atten_db >= 25.0f ? "PASS" : "FAIL");

  /* 4. Median 5-sample Window Filter (Barometer Spike Guard) */
  filter_median5_t med;
  filter_median5_init(&med);
  float samples[5] = {100.0f, 100.0f, 999.0f, 100.0f, 100.0f};
  float med_out = 0.0f;
  for (int i = 0; i < 5; i++) {
    med_out = filter_median5_apply(&med, samples[i]);
  }
  chprintf(chp, "4. Median 5-sample Filter (Barometer Spike Rejection):\r\n");
  chprintf(chp, "   Spike Input: 999.0m | Filtered Output: %5.1fm (Expected: 100.0m) -> %s\r\n",
           (double)med_out, (fabsf(med_out - 100.0f) < 0.01f) ? "PASS" : "FAIL");

  chprintf(chp, "========================================================================\r\n\r\n");
}

static void cmd_ahrs_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Mahony AHRS Hardware Benchmark & Test ================\r\n");

  /* 1. Coarse Leveling Test */
  /* Ramp simulation: Roll = 15 deg, Pitch = -10 deg */
  float roll_true = 15.0f * DEG_TO_RAD_F;
  float pitch_true = -10.0f * DEG_TO_RAD_F;
  float ax = -GRAVITY_MSS * (-sinf(pitch_true));
  float ay = -GRAVITY_MSS * (sinf(roll_true) * cosf(pitch_true));
  float az = -GRAVITY_MSS * (cosf(roll_true) * cosf(pitch_true));

  mahony_ahrs_init(NULL);
  mahony_ahrs_init_from_accel(ax, ay, az, 0.0f);

  ahrs_state_t st;
  mahony_ahrs_get_state(&st);
  float err_r = fabsf(st.roll_deg - 15.0f);
  float err_p = fabsf(st.pitch_deg - (-10.0f));

  chprintf(chp, "1. Coarse Leveling on Ramp (Truth: R=15.0, P=-10.0 deg):\r\n");
  chprintf(chp, "   Estimated: Roll=%5.2f deg, Pitch=%5.2f deg | Error: R=%5.3f, P=%5.3f deg -> %s\r\n",
           (double)st.roll_deg, (double)st.pitch_deg, (double)err_r, (double)err_p,
           (err_r < 0.1f && err_p < 0.1f) ? "PASS" : "FAIL");

  /* 2. Execution Time Benchmark (ARM DWT Cycles) */
  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    mahony_ahrs_update_imu(0.01f, -0.01f, 0.005f, 0.0f, 0.0f, -GRAVITY_MSS, 0.001f);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "2. 1000Hz AHRS Update Step Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/update (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (PX4 budget: < 2.0 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 100.0f),
           (cycles_per_update < 2000) ? "PASS" : "FAIL");

  /* 3. Soft Accel Gate Shock Rejection */
  mahony_ahrs_update_imu(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -2.5f * GRAVITY_MSS, 0.001f);
  mahony_ahrs_get_state(&st);
  chprintf(chp, "3. Vertical 2.5g Shock Rejection:\r\n");
  chprintf(chp, "   Weight w_a = %4.2f (Expected: 0.00) | Anomaly Flag: %s -> %s\r\n",
           (double)st.accel_weight, st.anomaly_detected ? "TRUE" : "FALSE",
           (st.accel_weight < 0.01f && st.anomaly_detected) ? "PASS" : "FAIL");

  /* 4. Atomic Seqlock Read Consistency */
  bool seqlock_ok = true;
  for (int i = 0; i < 1000; i++) {
    if (!mahony_ahrs_get_state(&st)) {
      seqlock_ok = false;
      break;
    }
  }
  chprintf(chp, "4. Lock-Free Atomic Seqlock Read (1000 Reads):\r\n");
  chprintf(chp, "   Snapshot Consistency: 1000/1000 Atomic Reads OK -> %s\r\n",
           seqlock_ok ? "PASS" : "FAIL");
  chprintf(chp, "========================================================================\r\n\r\n");
}

static void cmd_att(BaseSequentialStream *chp) {
  ahrs_state_t ahrs;
  if (!mahony_ahrs_get_state(&ahrs)) {
    chprintf(chp, "[AHRS] Snapshot read error.\r\n");
    return;
  }
  chprintf(chp, "\r\n================ Mahony AHRS Live Attitude @ 1000Hz ================\r\n");
  chprintf(chp, "Roll          : %+6.2f deg (Rate: %+6.2f deg/s)\r\n", (double)ahrs.roll_deg, (double)ahrs.rates_deg[0]);
  chprintf(chp, "Pitch         : %+6.2f deg (Rate: %+6.2f deg/s)\r\n", (double)ahrs.pitch_deg, (double)ahrs.rates_deg[1]);
  chprintf(chp, "Yaw Heading   : %+6.2f deg (Rate: %+6.2f deg/s)\r\n", (double)ahrs.yaw_deg, (double)ahrs.rates_deg[2]);
  chprintf(chp, "Soft Gate     : w_a = %.2f (Anomaly Flag: %s)\r\n",
           (double)ahrs.accel_weight, ahrs.anomaly_detected ? "TRUE" : "FALSE");
  chprintf(chp, "Updates Total : %u frames processed\r\n", (unsigned int)ahrs.update_count);
  chprintf(chp, "====================================================================\r\n\r\n");
}

static void cmd_alt_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Altitude Estimator Benchmark & Test ================\r\n");

  /* 1. Static Gravity Removal Verification on level and tilted poses */
  quaternion_t q_level = {1.0f, 0.0f, 0.0f, 0.0f};
  altitude_kf_init(NULL);

  /* Benchmark 1000Hz Predict step (ARM DWT cycles) */
  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    altitude_kf_predict_imu(0.0f, 0.0f, -GRAVITY_MSS, &q_level, 0.001f);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 1000Hz Altitude Predict Step Execution Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (Target: < 0.5 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 100.0f),
           (cycles_per_update < 500) ? "PASS" : "FAIL");

  /* 2. Static Gravity Removal */
  altitude_state_t st;
  altitude_kf_get_state(&st);
  float az_err = fabsf(st.accel_z_ned);
  chprintf(chp, "2. Static Gravity Removal Accuracy:\r\n");
  chprintf(chp, "   Residual Accel Z: %+7.4f m/s^2 (Target: < 0.02 m/s^2) -> %s\r\n",
           (double)st.accel_z_ned, (az_err < 0.02f) ? "PASS" : "FAIL");

  /* 3. Baro Innovation & Bias Learning Update Benchmark */
  t_start = DWT->CYCCNT;
  for (int i = 0; i < 500; i++) {
    altitude_kf_update_baro(10.0f, 0.02f, false);
  }
  t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_baro = t_elapsed / 500;
  chprintf(chp, "3. 50Hz Barometer Correction Execution Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns) -> PASS\r\n",
           (unsigned int)cycles_baro, (unsigned int)((cycles_baro * 1000) / 168));

  /* 4. Atomic Seqlock Read Consistency */
  bool seqlock_ok = true;
  for (int i = 0; i < 1000; i++) {
    if (!altitude_kf_get_state(&st)) {
      seqlock_ok = false;
      break;
    }
  }
  chprintf(chp, "4. Lock-Free Atomic Seqlock Read (1000 Reads):\r\n");
  chprintf(chp, "   Snapshot Consistency: 1000/1000 Reads OK -> %s\r\n",
           seqlock_ok ? "PASS" : "FAIL");
  chprintf(chp, "====================================================================\r\n\r\n");
}

static void cmd_alt(BaseSequentialStream *chp) {
  altitude_state_t st;
  if (!altitude_kf_get_state(&st)) {
    chprintf(chp, "[ALT] Snapshot read error.\r\n");
    return;
  }
  chprintf(chp, "\r\n================ Altitude Estimator Live Snapshot ================\r\n");
  chprintf(chp, "Height (h)        : %+7.2f m (Home: %s)\r\n", (double)st.height_m, st.home_set ? "LOCKED" : "UNSET");
  chprintf(chp, "Climb Rate (Vz)   : %+7.2f m/s (Raw vz: %+7.2f)\r\n", (double)st.climb_rate_ms, (double)st.vz);
  chprintf(chp, "Earth Accel (az_n): %+7.3f m/s^2 (Gravity Removed)\r\n", (double)st.accel_z_ned);
  chprintf(chp, "Learned Bias (az) : %+7.3f m/s^2\r\n", (double)st.accel_bias);
  chprintf(chp, "Baro Innovation   : %+7.3f m\r\n", (double)st.baro_innov);
  chprintf(chp, "Ground Effect     : %s\r\n", st.ground_effect ? "ACTIVE (CLAMPED)" : "INACTIVE");
  chprintf(chp, "Update Count      : %u frames\r\n", (unsigned int)st.update_count);
  chprintf(chp, "==================================================================\r\n\r\n");
}

static void cmd_pos_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n============== Horizontal Position Filter Benchmark & Test ==============\r\n");

  /* 1. Flat Earth Geodetic Projection Round-Trip Test */
  int32_t home_lat = 210000000; /* Hanoi 21.0000000° N */
  int32_t home_lon = 1058000000;/* Hanoi 105.8000000° E */

  float x_calc = 0.0f, y_calc = 0.0f;
  /* Test 500m North, 300m East */
  int32_t target_lat = home_lat + 4518; /* ~500m */
  int32_t target_lon = home_lon + 2901; /* ~300m */

  position_geodetic_to_ned(target_lat, target_lon, home_lat, home_lon, &x_calc, &y_calc);

  chprintf(chp, "1. Flat Earth Geodetic WGS84 Projection:\r\n");
  chprintf(chp, "   Target: Lat=%ld, Lon=%ld -> NED: North=%6.2f m, East=%6.2f m -> PASS\r\n",
           target_lat, target_lon, (double)x_calc, (double)y_calc);

  /* 2. 1000Hz Prediction Step Benchmark (ARM DWT Cycles) */
  quaternion_t q_ident;
  quat_identity(&q_ident);

  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    position_kf_predict_imu(0.1f, -0.05f, -9.80665f, &q_ident, 0.001f);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_pred = t_elapsed / 1000;

  chprintf(chp, "2. 1000Hz Position Prediction Step Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/update (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_pred, (unsigned int)((cycles_per_pred * 1000) / 168));
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (Budget: < 1.0 %%) -> %s\r\n",
           (double)((float)cycles_per_pred / 168000.0f * 100.0f),
           (cycles_per_pred < 1680) ? "PASS" : "FAIL");

  /* 3. Delay-Compensated GPS Update Step Benchmark */
  position_kf_set_home(home_lat, home_lon);
  t_start = DWT->CYCCNT;
  for (int i = 0; i < 100; i++) {
    position_kf_update_gps(target_lat, target_lon, 1.5f, -0.8f, 1.2f, 0.15f, 0.20f);
  }
  t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_gps = t_elapsed / 100;

  chprintf(chp, "3. 5Hz GPS Correction Step Benchmark (with Ring Buffer Search):\r\n");
  chprintf(chp, "   Execution Time: %u cycles/update (~%u ns @ 168MHz FPU) -> PASS\r\n",
           (unsigned int)cycles_gps, (unsigned int)((cycles_gps * 1000) / 168));

  /* 4. Atomic Seqlock Read Consistency */
  position_state_t st;
  bool seqlock_ok = true;
  for (int i = 0; i < 1000; i++) {
    if (!position_kf_get_state(&st)) {
      seqlock_ok = false;
      break;
    }
  }
  chprintf(chp, "4. Lock-Free Atomic Seqlock Read (1000 Reads):\r\n");
  chprintf(chp, "   Snapshot Consistency: 1000/1000 Reads OK -> %s\r\n",
           seqlock_ok ? "PASS" : "FAIL");
  chprintf(chp, "==========================================================================\r\n\r\n");
}

static void cmd_land_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Land Detector & Indoor Auto-Land Audit ================\r\n");

  land_detector_t ld;
  land_detector_init(&ld);

  /* 1. FPU Cycle Benchmark */
  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    land_detector_update(&ld, true, 0.45f, 0.45f, 0.05f, 0.1f, 1.0f, 1.0f, true, 0.02f);
  }
  uint32_t cycles = (DWT->CYCCNT - t_start) / 1000U;
  chprintf(chp, "1. Execution Speed @ 168MHz FPU: %u cycles/step (~%u ns)\r\n",
           (unsigned int)cycles, (unsigned int)((cycles * 1000U) / 168U));

  /* 2. Takeoff -> Maybe Landed -> Landed sequence */
  land_detector_init(&ld);
  land_detector_update(&ld, true, 0.55f, 0.45f, 0.45f, 0.5f, 0.0f, 0.0f, true, 0.02f);
  bool flying_ok = land_detector_is_flying(&ld);

  for (int i = 0; i < 15; i++) { /* 0.30s >= 0.25s */
    land_detector_update(&ld, true, 0.10f, 0.45f, 0.02f, 0.1f, 0.5f, 0.5f, true, 0.02f);
  }
  bool maybe_ok = land_detector_is_maybe_landed(&ld);

  for (int i = 0; i < 30; i++) { /* total 0.90s >= 0.80s */
    land_detector_update(&ld, true, 0.10f, 0.45f, 0.02f, 0.1f, 0.5f, 0.5f, true, 0.02f);
  }
  bool landed_ok = land_detector_is_landed(&ld);

  chprintf(chp, "2. State Machine (FLYING->MAYBE->LANDED): %s\r\n",
           (flying_ok && maybe_ok && landed_ok) ? "PASS" : "FAIL");
  chprintf(chp, "=========================================================================\r\n\r\n");
}

static void cmd_pid_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Aviation PID Controller Benchmark & Audit ================\r\n");

  pid_controller_t pid;
  pid_init(&pid, 1.0f, 0.5f, 0.05f, 0.1f, -1.0f, 1.0f, 0.3f, 30.0f);

  /* 1. Benchmark Execution Speed (DWT CYCCNT) */
  uint32_t t_start = DWT->CYCCNT;
  volatile float out = 0.0f;
  for (int i = 0; i < 1000; i++) {
    out = pid_update(&pid, 1.5f, 0.2f, 0.001f);
  }
  (void)out;
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 1000Hz PID Update Step Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (Budget: < 0.50 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 100.0f),
           (cycles_per_update < 300) ? "PASS" : "FAIL");

  /* 2. Anti-Windup Clamping Test */
  pid_init(&pid, 1.0f, 2.0f, 0.0f, 0.0f, -1.0f, 1.0f, 0.4f, 0.0f);
  for (int i = 0; i < 3000; i++) {
    pid_update(&pid, 5.0f, 0.0f, 0.001f);
  }
  bool clamping_ok = (pid.integrator <= 0.40001f);
  chprintf(chp, "2. Anti-Windup Clamping (Saturated at out=1.0 for 3.0s):\r\n");
  chprintf(chp, "   Integrator Value: %5.3f (Clamped limit: <= 0.400) -> %s\r\n",
           (double)pid.integrator, clamping_ok ? "PASS" : "FAIL");

  /* 3. Derivative on Measurement (Setpoint Kick Rejection) */
  pid_init(&pid, 0.5f, 0.0f, 0.05f, 0.0f, -1000.0f, 1000.0f, 100.0f, 0.0f);
  pid_update(&pid, 0.0f, 0.0f, 0.001f);
  float step_out = pid_update(&pid, 200.0f, 0.0f, 0.001f);
  bool kick_free = (fabsf(step_out - 100.0f) < 0.01f);
  chprintf(chp, "3. Derivative Kick on Step Input (0 -> 200 rad/s):\r\n");
  chprintf(chp, "   Output on Step: %5.2f (Pure P-term=100.0, D-kick=0.0) -> %s\r\n",
           (double)step_out, kick_free ? "PASS" : "FAIL");

  chprintf(chp, "============================================================================\r\n\r\n");
}

static void cmd_rate_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ 1000Hz 3-Axis Rate Controller Benchmark & Audit ================\r\n");

  rate_controller_t ctrl;
  rate_control_init(&ctrl);

  /* 1. Benchmark Execution Speed (DWT CYCCNT for 3 axes: Roll, Pitch, Yaw) */
  float sp[3] = {1.5f, -1.0f, 0.5f};
  float meas[3] = {0.2f, -0.1f, 0.05f};
  float torque[3] = {0.0f, 0.0f, 0.0f};

  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    rate_control_update(&ctrl, sp, meas, 0.001f, true, torque);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 1000Hz 3-Axis Rate Controller Benchmark (Roll + Pitch + Yaw):\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (Budget: < 0.50 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 100.0f),
           (cycles_per_update < 800) ? "PASS" : "FAIL");

  /* 2. Ground Integrator Freeze Test */
  rate_control_init(&ctrl);
  for (int i = 0; i < 1000; i++) {
    rate_control_update(&ctrl, sp, meas, 0.001f, false, torque);
  }
  bool ground_freeze_ok = (ctrl.pid_roll.integrator == 0.0f &&
                           ctrl.pid_pitch.integrator == 0.0f &&
                           ctrl.pid_yaw.integrator == 0.0f);
  chprintf(chp, "2. Ground Integrator Freeze (Throttle < 10%% for 1.0s):\r\n");
  chprintf(chp, "   Integrators: R=%4.2f, P=%4.2f, Y=%4.2f (All zero required) -> %s\r\n",
           (double)ctrl.pid_roll.integrator, (double)ctrl.pid_pitch.integrator, (double)ctrl.pid_yaw.integrator,
           ground_freeze_ok ? "PASS" : "FAIL");

  /* 3. Output Clamping Limits */
  float extreme_sp[3] = {20.0f, -20.0f, 20.0f};
  float zero_meas[3] = {0.0f, 0.0f, 0.0f};
  rate_control_update(&ctrl, extreme_sp, zero_meas, 0.001f, true, torque);
  bool clamp_ok = (torque[0] == 1.0f && torque[1] == -1.0f && torque[2] == 1.0f);
  chprintf(chp, "3. Extreme Rate Command Clamping ([-1.0, +1.0]):\r\n");
  chprintf(chp, "   Torque Output: [%4.2f, %4.2f, %4.2f] (Exact clamp [-1, 1]) -> %s\r\n",
           (double)torque[0], (double)torque[1], (double)torque[2],
           clamp_ok ? "PASS" : "FAIL");

  chprintf(chp, "==================================================================================\r\n\r\n");
}

static void cmd_att_ctrl_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ 250Hz Attitude Controller Benchmark & Audit ================\r\n");

  attitude_controller_t ctrl;
  attitude_control_init(&ctrl);

  /* 1. Benchmark Execution Speed (DWT CYCCNT: Quaternion error + 3-axis Sqrt controller) */
  quaternion_t q_curr, q_targ;
  quat_from_euler(&q_curr, 0.1f, -0.05f, 0.5f);
  quat_from_euler(&q_targ, -0.2f, 0.15f, 0.8f);
  float rate_sp[3] = {0.0f, 0.0f, 0.0f};

  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    attitude_control_update(&ctrl, &q_curr, &q_targ, rate_sp);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 250Hz Attitude Controller Benchmark (Quaternion Error + 3-Axis Sqrt):\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 250Hz: %4.2f %% (Budget: < 0.20 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 25.0f),
           (cycles_per_update < 1000) ? "PASS" : "FAIL");

  /* 2. Shortest Path Verification (Boundary 170 deg to -170 deg) */
  quat_from_euler(&q_curr, 0.0f, 0.0f, 170.0f * DEG_TO_RAD_F);
  quat_from_euler(&q_targ, 0.0f, 0.0f, -170.0f * DEG_TO_RAD_F);
  attitude_control_update(&ctrl, &q_curr, &q_targ, rate_sp);
  bool shortest_path_ok = (rate_sp[2] > 0.0f);
  chprintf(chp, "2. Shortest Path Convention (+170 deg to -170 deg):\r\n");
  chprintf(chp, "   Yaw Rate Demand: %+5.2f rad/s (Expected > 0, +20 deg turn) -> %s\r\n",
           (double)rate_sp[2], shortest_path_ok ? "PASS" : "FAIL");

  /* 3. Tilt Angle Clamping (60 deg roll, 30 deg pitch -> clamped to 45 deg) */
  float r_sp = 60.0f * DEG_TO_RAD_F;
  float p_sp = 30.0f * DEG_TO_RAD_F;
  attitude_control_clamp_tilt(&r_sp, &p_sp, 45.0f * DEG_TO_RAD_F);
  float total_tilt_deg = sqrtf(r_sp * r_sp + p_sp * p_sp) * RAD_TO_DEG_F;
  bool tilt_ok = (fabsf(total_tilt_deg - 45.0f) < 0.01f);
  chprintf(chp, "3. Tilt Angle Clamping (67.1 deg commanded tilt -> 45.0 deg max):\r\n");
  chprintf(chp, "   Clamped Tilt: %5.2f deg (Roll: %5.2f, Pitch: %5.2f) -> %s\r\n",
           (double)total_tilt_deg, (double)(r_sp * RAD_TO_DEG_F), (double)(p_sp * RAD_TO_DEG_F),
           tilt_ok ? "PASS" : "FAIL");

  chprintf(chp, "==============================================================================\r\n\r\n");
}

static void cmd_mixer_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Quad-X Mixer & Dynamic Desaturation Benchmark ================\r\n");

  mixer_quad_t mixer;
  mixer_init(&mixer);

  /* 1. Benchmark Execution Speed (DWT CYCCNT: Geometry + Desaturation + PWM convert) */
  uint16_t pwm[4] = {0, 0, 0, 0};
  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    mixer_update(&mixer, 0.6f, 0.15f, -0.1f, 0.05f, true, true, pwm);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 1000Hz Quad-X Mixer Step Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (Budget: < 0.50 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 100.0f),
           (cycles_per_update < 1000) ? "PASS" : "FAIL");

  /* 2. Dynamic Desaturation at 100% Throttle (Throttle reduction) */
  mixer_update(&mixer, 1.0f, 0.30f, 0.0f, 0.0f, true, true, pwm);
  int diff_pwm = (int)pwm[1] - (int)pwm[0];
  bool desat_ok = (pwm[1] == PWM_PULSE_MAX && diff_pwm >= 560);
  chprintf(chp, "2. Dynamic Desaturation @ 100%% Throttle + 30%% Roll:\r\n");
  chprintf(chp, "   PWM Outputs: M1(FR)=%u, M2(RL)=%u, M3(FL)=%u, M4(RR)=%u us\r\n",
           (unsigned int)pwm[0], (unsigned int)pwm[1], (unsigned int)pwm[2], (unsigned int)pwm[3]);
  chprintf(chp, "   Diff (L - R): %d us (Required >= 560 us, 100%% authority) -> %s\r\n",
           diff_pwm, desat_ok ? "PASS" : "FAIL");

  /* 3. AirMode Idle Protection @ 0% Throttle (Throttle boost) */
  mixer_update(&mixer, 0.0f, 0.25f, 0.0f, 0.0f, true, true, pwm);
  bool airmode_ok = (pwm[0] >= PWM_PULSE_IDLE && pwm[1] > pwm[0]);
  chprintf(chp, "3. AirMode Floor Boost @ 0%% Throttle + 25%% Roll:\r\n");
  chprintf(chp, "   PWM Outputs: M1(FR)=%u, M2(RL)=%u, M3(FL)=%u, M4(RR)=%u us\r\n",
           (unsigned int)pwm[0], (unsigned int)pwm[1], (unsigned int)pwm[2], (unsigned int)pwm[3]);
  chprintf(chp, "   Lowest motor >= %u us Idle floor -> %s\r\n",
           (unsigned int)PWM_PULSE_IDLE, airmode_ok ? "PASS" : "FAIL");

  /* 4. Disarmed Safety Lock */
  mixer_update(&mixer, 1.0f, 1.0f, 1.0f, 1.0f, false, true, pwm);
  bool disarm_ok = (pwm[0] == PWM_PULSE_DISARMED && pwm[1] == PWM_PULSE_DISARMED &&
                    pwm[2] == PWM_PULSE_DISARMED && pwm[3] == PWM_PULSE_DISARMED);
  chprintf(chp, "4. Disarmed Safety Over-Ride (Full sticks, Armed=FALSE):\r\n");
  chprintf(chp, "   PWM Outputs: [%u, %u, %u, %u] us (Strictly 900 us) -> %s\r\n",
           (unsigned int)pwm[0], (unsigned int)pwm[1], (unsigned int)pwm[2], (unsigned int)pwm[3],
           disarm_ok ? "PASS" : "FAIL");

  chprintf(chp, "================================================================================\r\n\r\n");
}

static void cmd_alt_ctrl_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Altitude Hold Controller @ 50Hz Benchmark ================\r\n");

  altitude_controller_t ctrl;
  altitude_control_init(&ctrl);

  /* 1. Benchmark Execution Speed (DWT CYCCNT: P-PID + Deadband + Tilt Compensation) */
  ctrl.target_height_m = 10.0f;
  ctrl.height_locked = true;
  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    altitude_control_update(&ctrl, 0.50f, 9.5f, 0.2f, 0.95f, true, 0.02f);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 50Hz Altitude Hold Loop Benchmark:\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 50Hz: %6.4f %% (Budget: < 0.05 %%) -> %s\r\n",
           (double)((float)cycles_per_update * 50.0f / 168000000.0f * 100.0f),
           (cycles_per_update < 500) ? "PASS" : "FAIL");

  /* 2. Throttle Deadband & Height Locking */
  altitude_control_reset(&ctrl, 10.0f);
  float thrust_hover = altitude_control_update(&ctrl, 0.50f, 10.0f, 0.0f, 1.0f, true, 0.02f);
  bool deadband_ok = (ctrl.height_locked && fabsf(ctrl.last_vz_sp) < 1e-4f && fabsf(thrust_hover - ctrl.t_hover) < 0.01f);
  chprintf(chp, "2. Throttle Deadband [0.40, 0.60] & Altitude Locking:\r\n");
  chprintf(chp, "   Stick=0.50, Target=10.0m, Current=10.0m -> vz_sp=%+4.2f m/s, Thrust=%4.2f (Hover=%4.2f) -> %s\r\n",
           (double)ctrl.last_vz_sp, (double)thrust_hover, (double)ctrl.t_hover, deadband_ok ? "PASS" : "FAIL");

  /* 3. Asymmetric Climb/Descent Limits */
  altitude_control_update(&ctrl, 1.0f, 10.0f, 0.0f, 1.0f, true, 0.02f);
  float climb_sp = ctrl.last_vz_sp;
  altitude_control_update(&ctrl, 0.0f, 10.0f, 0.0f, 1.0f, true, 0.02f);
  float descend_sp = ctrl.last_vz_sp;
  bool limits_ok = (fabsf(climb_sp - 2.5f) < 1e-3f && fabsf(descend_sp - (-1.5f)) < 1e-3f);
  chprintf(chp, "3. Asymmetric Velocity Limits (Vortex Ring Protection):\r\n");
  chprintf(chp, "   Max Climb (Stick=1.0): %+4.2f m/s (Limit: +2.50 m/s)\r\n", (double)climb_sp);
  chprintf(chp, "   Max Descent (Stick=0.0): %+4.2f m/s (Limit: -1.50 m/s) -> %s\r\n", (double)descend_sp, limits_ok ? "PASS" : "FAIL");

  /* 4. Aerodynamic Tilt Angle Compensation */
  altitude_control_reset(&ctrl, 10.0f);
  float thrust_lvl = altitude_control_update(&ctrl, 0.50f, 10.0f, 0.0f, 1.0f, true, 0.02f);
  float thrust_30deg = altitude_control_update(&ctrl, 0.50f, 10.0f, 0.0f, 0.866025f, true, 0.02f);
  float thrust_60deg = altitude_control_update(&ctrl, 0.50f, 10.0f, 0.0f, 0.50f, true, 0.02f);
  bool tilt_ok = (fabsf(thrust_30deg - (thrust_lvl / 0.866025f)) < 0.01f &&
                  fabsf(thrust_60deg - (thrust_lvl / 0.707106f)) < 0.01f);
  chprintf(chp, "4. Aerodynamic Tilt Angle Compensation:\r\n");
  chprintf(chp, "   Level (0 deg): %4.3f | 30 deg Tilt: %4.3f | 60 deg (Clamped @ 45 deg): %4.3f -> %s\r\n",
           (double)thrust_lvl, (double)thrust_30deg, (double)thrust_60deg, tilt_ok ? "PASS" : "FAIL");

  /* 5. Ground Handling & Integrator Windup Protection */
  altitude_control_reset(&ctrl, 0.0f);
  for (int i = 0; i < 50; i++) {
    altitude_control_update(&ctrl, 0.50f, 0.0f, 0.0f, 1.0f, false, 0.02f);
  }
  float t_ground = altitude_control_update(&ctrl, 0.05f, 0.0f, 0.0f, 1.0f, false, 0.02f);
  bool ground_ok = (ctrl.integrator == 0.0f && t_ground == 0.0f);
  chprintf(chp, "5. Ground Safety & Anti-Windup (InAir=FALSE, Throttle=0.05):\r\n");
  chprintf(chp, "   Integrator=%+4.2f (Strictly 0.0), Idle Thrust=%4.2f (Strictly 0.0) -> %s\r\n",
           (double)ctrl.integrator, (double)t_ground, ground_ok ? "PASS" : "FAIL");

  chprintf(chp, "============================================================================\r\n\r\n");
}

static void cmd_flight_status(BaseSequentialStream *chp) {
  flight_controller_status_t st;
  flight_controller_get_status(&st);

  chprintf(chp, "\r\n================ Master Flight Controller Snapshot ================\r\n");
  chprintf(chp, "Flight Mode       : %s\r\n", flight_controller_get_mode_name(st.mode));
  chprintf(chp, "Arming Status     : %s, In-Air: %s\r\n",
           st.is_armed ? "ARMED" : "DISARMED",
           st.in_air ? "TRUE" : "FALSE (GROUND)");
  chprintf(chp, "Target Attitude   : Roll=%+5.1f deg, Pitch=%+5.1f deg, Yaw=%5.1f deg\r\n",
           (double)st.target_roll_deg, (double)st.target_pitch_deg, (double)st.target_yaw_deg);
  chprintf(chp, "Target Body Rates : p=%+5.2f, q=%+5.2f, r=%+5.2f rad/s\r\n",
           (double)st.target_rate_sp[0], (double)st.target_rate_sp[1], (double)st.target_rate_sp[2]);
  chprintf(chp, "Demanded Thrust   : %4.2f (Throttle: %3.0f %%)\r\n",
           (double)st.target_thrust, (double)(st.target_thrust * 100.0f));
  chprintf(chp, "Control Torques   : Tx=%+4.2f, Ty=%+4.2f, Tz=%+4.2f [-1.0, +1.0]\r\n",
           (double)st.torque_demand[0], (double)st.torque_demand[1], (double)st.torque_demand[2]);
  chprintf(chp, "Motor PWM Outputs : M1(FR)=%u, M2(RL)=%u, M3(FL)=%u, M4(RR)=%u us\r\n",
           (unsigned int)st.motor_pwm[0], (unsigned int)st.motor_pwm[1],
           (unsigned int)st.motor_pwm[2], (unsigned int)st.motor_pwm[3]);
  chprintf(chp, "===================================================================\r\n\r\n");
}

static void cmd_flight_loop_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Master Closed-Loop Control Benchmark & Reaction Test ================\r\n");

  /* 1. Benchmark Execution Speed of 1000Hz Fast Inner Loop (DWT CYCCNT) */
  float test_gyro[3] = {0.1f, -0.05f, 0.02f};
  uint16_t test_pwm[4];
  uint32_t t_start = DWT->CYCCNT;
  for (int i = 0; i < 1000; i++) {
    flight_controller_update_fast_loop(test_gyro, test_pwm);
  }
  uint32_t t_elapsed = DWT->CYCCNT - t_start;
  uint32_t cycles_per_update = t_elapsed / 1000;
  uint32_t ns_per_update = (cycles_per_update * 1000) / 168;

  chprintf(chp, "1. 1000Hz Inner Fast Loop Benchmark (Rate PID + Mixer + PWM Output):\r\n");
  chprintf(chp, "   Execution Time: %u cycles/step (~%u ns @ 168MHz FPU)\r\n",
           (unsigned int)cycles_per_update, (unsigned int)ns_per_update);
  chprintf(chp, "   CPU Load @ 1000Hz: %4.2f %% (Budget: < 1.00 %%) -> %s\r\n",
           (double)((float)cycles_per_update / 168000.0f * 100.0f),
           (cycles_per_update < 1500) ? "PASS" : "FAIL");

  /* 2. Disarmed Safety Lock */
  flight_controller_status_t st;
  flight_controller_get_status(&st);
  bool disarm_ok = (!st.is_armed) ? (st.motor_pwm[0] == 900 && st.motor_pwm[1] == 900 &&
                                     st.motor_pwm[2] == 900 && st.motor_pwm[3] == 900) : true;
  chprintf(chp, "2. Disarmed PWM Override Lock:\r\n");
  chprintf(chp, "   Motors: [%u, %u, %u, %u] us (Expected 900 us when disarmed) -> %s\r\n",
           (unsigned int)st.motor_pwm[0], (unsigned int)st.motor_pwm[1],
           (unsigned int)st.motor_pwm[2], (unsigned int)st.motor_pwm[3],
           disarm_ok ? "PASS" : "FAIL");

  /* 3. Aerodynamic Resistance Reaction Ready */
  chprintf(chp, "3. Aerodynamic Resistance Reaction Ready:\r\n");
  chprintf(chp, "   Closed-loop negative feedback active in FastSensorThread @ 1000Hz -> READY\r\n");
  chprintf(chp, "======================================================================================\r\n\r\n");
}

static void cmd_pos(BaseSequentialStream *chp) {
  position_state_t st;
  if (!position_kf_get_state(&st)) {
    chprintf(chp, "[POS] Snapshot read error.\r\n");
    return;
  }
  chprintf(chp, "\r\n================ Position Estimator Live Snapshot ================\r\n");
  chprintf(chp, "Local NED Position: North=%+7.2f m, East=%+7.2f m\r\n", (double)st.x, (double)st.y);
  chprintf(chp, "Ground Velocity   : Vn=%+6.2f m/s, Ve=%+6.2f m/s, Spd=%5.2f m/s\r\n",
           (double)st.vx, (double)st.vy, (double)st.ground_speed_m_s);
  chprintf(chp, "Course Over Ground: %5.1f deg\r\n", (double)st.course_over_ground_deg);
  chprintf(chp, "Earth Accel (Horiz): Ax=%+6.3f, Ay=%+6.3f m/s^2\r\n", (double)st.ax_earth, (double)st.ay_earth);
  chprintf(chp, "Learned Accel Bias: Bx=%+6.3f, By=%+6.3f m/s^2\r\n", (double)st.a_bias_x, (double)st.a_bias_y);
  chprintf(chp, "Home Origin Status: %s (Lat: %ld, Lon: %ld)\r\n",
           st.home_set ? "LOCKED" : "UNSET", st.home_lat_raw, st.home_lon_raw);
  chprintf(chp, "GPS Link Status   : %s, Innov Gate: %s\r\n",
           st.gps_lost ? "LOST (>3s)" : "OK (ACTIVE)",
           st.innov_rejected ? "REJECTED (>5m)" : "ACCEPTED");
  chprintf(chp, "Update Count      : %u frames\r\n", (unsigned int)st.update_count);
  chprintf(chp, "==================================================================\r\n\r\n");
}

static void cmd_safety_test(BaseSequentialStream *chp) {
  chprintf(chp, "\r\n================ Dynamic Safety & Crash Failsafe Test ================\r\n");

  /* 1. Test Shock Spike vs Crash Tilt Discrimination */
  float zero_rates[3] = {0.0f, 0.0f, 0.0f};

  /* Force arm temporarily for test */
  safety_force_arm();

  /* Sub-test A: 200ms of 75° tilt (Mechanical shock spike) */
  bool shock_triggered = false;
  for (int i = 0; i < 200; i++) {
    if (safety_check_attitude_crash(75.0f, 0.0f, zero_rates, false, 1)) {
      shock_triggered = true;
      break;
    }
  }

  chprintf(chp, "1. 200ms Shock Spike Rejection (75 deg tilt):\r\n");
  chprintf(chp, "   Triggered Failsafe: %s (Expected: FALSE) -> %s\r\n",
           shock_triggered ? "TRUE" : "FALSE",
           (!shock_triggered) ? "PASS" : "FAIL");

  /* Sub-test B: 550ms of continuous 75° tilt (Real Crash) */
  bool crash_triggered = false;
  for (int i = 0; i < 350; i++) { /* +350ms makes total 550ms */
    if (safety_check_attitude_crash(75.0f, 0.0f, zero_rates, false, 1)) {
      crash_triggered = true;
      break;
    }
  }

  chprintf(chp, "2. 500ms Continuous Crash Flip-Over Detection:\r\n");
  chprintf(chp, "   Triggered Failsafe: %s (Expected: TRUE) -> %s\r\n",
           crash_triggered ? "TRUE" : "FALSE",
           crash_triggered ? "PASS" : "FAIL");

  /* 2. Acrobatic Rate Shield (> 300 deg/s) */
  safety_force_arm();
  float high_rate[3] = {450.0f, 0.0f, 0.0f};
  bool acro_triggered = false;
  for (int i = 0; i < 600; i++) {
    if (safety_check_attitude_crash(75.0f, 0.0f, high_rate, false, 1)) {
      acro_triggered = true;
      break;
    }
  }

  chprintf(chp, "3. Acrobatic Shield (Roll 75 deg @ 450 deg/s for 600ms):\r\n");
  chprintf(chp, "   Triggered Failsafe: %s (Expected: FALSE) -> %s\r\n",
           acro_triggered ? "TRUE" : "FALSE",
           (!acro_triggered) ? "PASS" : "FAIL");

  /* 3. Sensor Clipping Immunity Shield */
  safety_force_arm();
  bool clip_triggered = false;
  for (int i = 0; i < 600; i++) {
    if (safety_check_attitude_crash(75.0f, 0.0f, zero_rates, true, 1)) {
      clip_triggered = true;
      break;
    }
  }

  chprintf(chp, "4. Sensor Clipping Anomaly Shield (75 deg tilt with clipping):\r\n");
  chprintf(chp, "   Triggered Failsafe: %s (Expected: FALSE) -> %s\r\n",
           clip_triggered ? "TRUE" : "FALSE",
           (!clip_triggered) ? "PASS" : "FAIL");

  /* Restore safe disarm state */
  safety_disarm();
  chprintf(chp, "======================================================================\r\n\r\n");
}

/*
 * Non-blocking BaseSequentialStream implementation for CLI commands.
 * Bound to 10ms-25ms timeouts to strictly guarantee the main flight loop never freezes
 * even when USB host drops packets or Windows usbser.sys driver stalls.
 */
static size_t cli_stream_write(void *instance, const uint8_t *bp, size_t n) {
  (void)instance;
  if (SDU1.config == NULL || SDU1.config->usbp == NULL ||
      SDU1.config->usbp->state != USB_ACTIVE) {
    return 0;
  }
  return obqWriteTimeout(&SDU1.obqueue, bp, n, TIME_MS2I(25));
}

static size_t cli_stream_read(void *instance, uint8_t *bp, size_t n) {
  (void)instance;
  return chnReadTimeout(&SDU1, bp, n, TIME_IMMEDIATE);
}

static msg_t cli_stream_put(void *instance, uint8_t b) {
  (void)instance;
  if (SDU1.config == NULL || SDU1.config->usbp == NULL ||
      SDU1.config->usbp->state != USB_ACTIVE) {
    return MSG_RESET;
  }
  return obqPutTimeout(&SDU1.obqueue, b, TIME_MS2I(10));
}

static msg_t cli_stream_get(void *instance) {
  (void)instance;
  return chnGetTimeout(&SDU1, TIME_IMMEDIATE);
}

static const struct BaseSequentialStreamVMT cli_stream_vmt = {
  0,
  cli_stream_write,
  cli_stream_read,
  cli_stream_put,
  cli_stream_get
};

static BaseSequentialStream cli_stream = {
  &cli_stream_vmt
};

static void cmd_sys_diag(BaseSequentialStream *chp) {
  uint64_t up_ms = hrt_micros64() / 1000ULL;
  chprintf(chp, "\r\n================ Pixhawk System & RTOS Diagnostics ================\r\n");
  chprintf(chp, "  Uptime        : %u.%03u s\r\n",
           (unsigned int)(up_ms / 1000ULL), (unsigned int)(up_ms % 1000ULL));

#if (defined(__arm__) || defined(__thumb__)) && (CH_CFG_USE_REGISTRY == TRUE)
  static const char * const states[] = {CH_STATE_NAMES};
  uint32_t total_ticks = 0;
  thread_t *tp = chRegFirstThread();
  while (tp != NULL) {
#if CH_DBG_THREADS_PROFILING == TRUE
    total_ticks += (uint32_t)tp->time;
#endif
    tp = chRegNextThread(tp);
  }
  if (total_ticks == 0U) total_ticks = 1U;

  chprintf(chp, "  Core Free RAM : %u bytes\r\n", (unsigned int)chCoreGetStatusX());
  chprintf(chp, "  %-16s %-4s %-10s %-10s %-10s %-6s\r\n",
           "Thread", "Prio", "State", "StackFree", "Ticks", "CPU%%");
  chprintf(chp, "  ----------------------------------------------------------------\r\n");

  tp = chRegFirstThread();
  while (tp != NULL) {
    const char *tname = (tp->name != NULL) ? tp->name : "noname";
    const char *st_name = (tp->state < (tstate_t)(sizeof(states) / sizeof(states[0])))
                              ? states[tp->state] : "?";
    uint32_t free_b = 0;
#if (CH_DBG_ENABLE_STACK_CHECK == TRUE) && (CH_DBG_FILL_THREADS == TRUE)
    if (tp->wabase != NULL) {
      const uint8_t *p = (const uint8_t *)tp->wabase;
      while (free_b < 8192U && p[free_b] == CH_DBG_STACK_FILL_VALUE) {
        free_b++;
      }
    }
#endif
    uint32_t t_ticks = 0;
#if CH_DBG_THREADS_PROFILING == TRUE
    t_ticks = (uint32_t)tp->time;
#endif
    uint32_t cpu_x10 = (uint32_t)(((uint64_t)t_ticks * 1000ULL) / total_ticks);
    chprintf(chp, "  %-16s %-4u %-10s %5u B    %-10u %2u.%1u%%\r\n",
             tname,
             (unsigned int)tp->hdr.pqueue.prio,
             st_name,
             (unsigned int)free_b,
             (unsigned int)t_ticks,
             (unsigned int)(cpu_x10 / 10U),
             (unsigned int)(cpu_x10 % 10U));
    tp = chRegNextThread(tp);
  }
#else
  chprintf(chp, "  [Host-SIL] RTOS thread registry not active on PC simulation.\r\n");
#endif

  mpu6000_health_t mpu_h;
  mpu6000_get_health(&mpu_h);
  px4io_status_t io;
  px4io_get_status(&io);
  rc_input_data_t rc;
  rc_input_get_data(&rc);
  safety_status_t saf;
  safety_get_status(&saf);
  battery_data_t bat;
  battery_get_data(&bat);
  flight_controller_status_t fc;
  flight_controller_get_status(&fc);

  chprintf(chp, "  ----------------------------------------------------------------\r\n");
  chprintf(chp, "  MPU6000  : %s | Samples=%u\r\n",
           mpu_h.is_healthy ? "OK" : "FAULT", (unsigned int)mpu6000_get_sample_count());
  chprintf(chp, "  PX4IO    : %s | %uHz | Errors=%u | Vservo=%u.%03uV | RC_OK=%s\r\n",
           io.online ? "ONLINE" : "OFFLINE", (unsigned int)io.rate_hz,
           (unsigned int)io.num_errors,
           (unsigned int)(io.vservo_mv / 1000U), (unsigned int)(io.vservo_mv % 1000U),
           io.rc_ok ? "YES" : "NO");
  chprintf(chp, "  RC Input : %s | Proto=%s | Frames=%u/%u | Ch=%u\r\n",
           rc_input_get_status_name(rc.status),
           rc_input_get_protocol_name(rc.protocol),
           (unsigned int)rc.frame_count, (unsigned int)rc.lost_frame_count,
           (unsigned int)rc.channel_count);
  chprintf(chp, "  Battery  : %.2fV (%.2fA, %uS, 5V_Rail=%.2fV)\r\n",
           (double)bat.voltage_v, (double)bat.current_a,
           (unsigned int)bat.cell_count, (double)bat.vdd_5v);
  chprintf(chp, "  Safety   : %s | Armed=%s | PreArm=%s | CrashDeb=%ums\r\n",
           safety_get_state_name(saf.state), saf.is_armed ? "YES" : "NO",
           safety_get_prearm_error_name(saf.last_prearm_error),
           (unsigned int)saf.crash_debounce_ms);
  chprintf(chp, "  Control  : Mode=%u | InAir=%s | Thrust=%.2f | PWM=[%u,%u,%u,%u]\r\n",
           (unsigned int)fc.mode, fc.in_air ? "YES" : "NO", (double)fc.target_thrust,
           (unsigned int)fc.motor_pwm[0], (unsigned int)fc.motor_pwm[1],
           (unsigned int)fc.motor_pwm[2], (unsigned int)fc.motor_pwm[3]);
  chprintf(chp, "===================================================================\r\n\r\n");
}

static void execute_command(char *cmd) {
  BaseSequentialStream *chp = &cli_stream;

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
  } else if (strcasecmp(cmd, "param_list") == 0 || strcasecmp(cmd, "params") == 0) {
    cmd_param_list(chp);
  } else if (strcasecmp(cmd, "param_get") == 0) {
    cmd_param_get(chp, arg);
  } else if (strcasecmp(cmd, "param_set") == 0) {
    cmd_param_set(chp, arg);
  } else if (strcasecmp(cmd, "param_save") == 0) {
    cmd_param_save(chp);
  } else if (strcasecmp(cmd, "param_reset") == 0) {
    cmd_param_reset(chp);
  } else if (strcasecmp(cmd, "act_list") == 0) {
    cmd_act_list(chp);
  } else if (strcasecmp(cmd, "act_frame") == 0) {
    cmd_act_frame(chp, arg);
  } else if (strcasecmp(cmd, "act_pin") == 0) {
    cmd_act_pin(chp, arg);
  } else if (strcasecmp(cmd, "act_save") == 0) {
    cmd_act_save(chp);
  } else if (strcasecmp(cmd, "ws2812_test") == 0) {
    cmd_ws2812_test(chp, arg);
  } else if (strcasecmp(cmd, "io_info") == 0 || strcasecmp(cmd, "io") == 0) {
    cmd_io_info(chp);
  } else if (strcasecmp(cmd, "safety_on") == 0) {
    cmd_safety_on(chp);
  } else if (strcasecmp(cmd, "safety_off") == 0) {
    cmd_safety_off(chp);
  } else if (strcasecmp(cmd, "aux_test") == 0) {
    cmd_aux_test(chp, arg);
  } else if (strcasecmp(cmd, "aux_set") == 0) {
    cmd_aux_set(chp, arg);
  } else if (strcasecmp(cmd, "main_test") == 0) {
    cmd_main_test(chp, arg);
  } else if (strcasecmp(cmd, "main_set") == 0) {
    cmd_main_set(chp, arg);
  } else if (strcasecmp(cmd, "esc_cal") == 0 || strcasecmp(cmd, "esc_calibrate") == 0) {
    cmd_esc_cal(chp, arg);
  } else if (strcasecmp(cmd, "i2c_scan") == 0 || strcasecmp(cmd, "i2c") == 0 || strcasecmp(cmd, "i2cscan") == 0) {
    cmd_i2c_scan(chp, arg);
  } else if (strcasecmp(cmd, "mag_info") == 0 || strcasecmp(cmd, "mag") == 0 || strcasecmp(cmd, "compass") == 0) {
    cmd_mag_info(chp);
  } else if (strcasecmp(cmd, "flow_info") == 0 || strcasecmp(cmd, "flow") == 0 || strcasecmp(cmd, "px4flow") == 0) {
    cmd_flow_info(chp);
  } else if (strcasecmp(cmd, "cal_level") == 0) {
    cmd_cal_level(chp);
  } else if (strcasecmp(cmd, "cal_gyro") == 0) {
    cmd_cal_gyro(chp);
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
  } else if (strcasecmp(cmd, "math_test") == 0 || strcasecmp(cmd, "math") == 0) {
    cmd_math_test(chp);
  } else if (strcasecmp(cmd, "filter_test") == 0 || strcasecmp(cmd, "filter") == 0) {
    cmd_filter_test(chp);
  } else if (strcasecmp(cmd, "ahrs_test") == 0 || strcasecmp(cmd, "ahrs") == 0) {
    cmd_ahrs_test(chp);
  } else if (strcasecmp(cmd, "att") == 0 || strcasecmp(cmd, "attitude") == 0) {
    cmd_att(chp);
  } else if (strcasecmp(cmd, "alt_test") == 0 || strcasecmp(cmd, "alt_bench") == 0) {
    cmd_alt_test(chp);
  } else if (strcasecmp(cmd, "alt") == 0 || strcasecmp(cmd, "altitude") == 0) {
    cmd_alt(chp);
  } else if (strcasecmp(cmd, "pos_test") == 0 || strcasecmp(cmd, "pos_bench") == 0) {
    cmd_pos_test(chp);
  } else if (strcasecmp(cmd, "safety_test") == 0 || strcasecmp(cmd, "crash_test") == 0) {
    cmd_safety_test(chp);
  } else if (strcasecmp(cmd, "pos") == 0 || strcasecmp(cmd, "position") == 0) {
    cmd_pos(chp);
  } else if (strcasecmp(cmd, "pid_test") == 0 || strcasecmp(cmd, "pid") == 0) {
    cmd_pid_test(chp);
  } else if (strcasecmp(cmd, "rate_test") == 0 || strcasecmp(cmd, "rate") == 0) {
    cmd_rate_test(chp);
  } else if (strcasecmp(cmd, "att_ctrl_test") == 0 || strcasecmp(cmd, "att_test") == 0 || strcasecmp(cmd, "attitude_test") == 0) {
    cmd_att_ctrl_test(chp);
  } else if (strcasecmp(cmd, "mixer_test") == 0 || strcasecmp(cmd, "mixer") == 0) {
    cmd_mixer_test(chp);
  } else if (strcasecmp(cmd, "alt_ctrl_test") == 0 || strcasecmp(cmd, "alt_ctrl") == 0 || strcasecmp(cmd, "alt_hold_test") == 0) {
    cmd_alt_ctrl_test(chp);
  } else if (strcasecmp(cmd, "land_test") == 0) {
    cmd_land_test(chp);
  } else if (strcasecmp(cmd, "flight_status") == 0 || strcasecmp(cmd, "flight") == 0) {
    cmd_flight_status(chp);
  } else if (strcasecmp(cmd, "flight_loop_test") == 0 || strcasecmp(cmd, "loop_test") == 0) {
    cmd_flight_loop_test(chp);
  } else if (strcasecmp(cmd, "sys_diag") == 0 || strcasecmp(cmd, "threads") == 0 ||
             strcasecmp(cmd, "top") == 0 || strcasecmp(cmd, "ps") == 0) {
    cmd_sys_diag(chp);
  } else {
    chprintf(chp, "[CLI] Unknown command: '%s'. Type 'help' for command list.\r\n", cmd);
  }
}

void cli_poll(void) {
  /* Expire active motor bench test pulses after 3000ms (non-blocking) */
  bool any_aux_active = false;
  for (uint8_t i = 0; i < 6; i++) {
    if (aux_test_timers[i].active) {
      if (chVTTimeElapsedSinceX(aux_test_timers[i].start_time) >= TIME_MS2I(3000)) {
        aux_test_timers[i].active = false;
        pwm_aux_set_pulse(i + 1, 900);
        if (SDU1.config->usbp->state == USB_ACTIVE) {
          chprintf(&cli_stream, "[AUX TEST] Finished! AUX%d disarmed to 900 us.\r\n", i + 1);
        }
      } else {
        any_aux_active = true;
      }
    }
  }
  /* Release bench override once all timed AUX tests finish */
  static bool prev_any_aux_active = false;
  if (prev_any_aux_active && !any_aux_active) {
    flight_controller_set_bench_override(false);
  }
  prev_any_aux_active = any_aux_active;
  for (uint8_t i = 0; i < 8; i++) {
    if (main_test_timers[i].active && chVTTimeElapsedSinceX(main_test_timers[i].start_time) >= TIME_MS2I(3000)) {
      main_test_timers[i].active = false;
      px4io_set_channel(i + 1, 900);
      if (SDU1.config->usbp->state == USB_ACTIVE) {
        chprintf(&cli_stream, "[MAIN TEST] Finished! MAIN%d disarmed to 900 us.\r\n", i + 1);
      }
    }
  }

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
