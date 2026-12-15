/**
 * @file    param_mgr.c
 * @brief   Non-volatile Parameter & Calibration Storage Manager implementation.
 */

#include "param_mgr.h"
#include "fram.h"
#include <string.h>

/* Parameter Table Storage Format in FRAM Sector 2 */
typedef struct __attribute__((packed)) {
  uint32_t  magic;                  /* PARAM_MAGIC_VAL */
  uint16_t  count;                  /* PARAM_COUNT */
  uint16_t  reserved;
  float     values[PARAM_COUNT];
  uint32_t  crc32;
} param_table_storage_t;

/* In-RAM State & Caches */
static param_sys_header_t   cached_header;
static param_calib_t        cached_calib;
static param_actuator_t     cached_actuator;
static bool                 param_healthy = false;

/* Parameter Descriptors Table (Default Values & Limits) */
static param_entry_t param_table[PARAM_COUNT] = {
  [PARAM_MC_ROLLRATE_P]     = {"MC_RR_P",      0.150f, 0.01f, 1.00f, 0.150f},
  [PARAM_MC_ROLLRATE_I]     = {"MC_RR_I",      0.050f, 0.00f, 0.50f, 0.050f},
  [PARAM_MC_ROLLRATE_D]     = {"MC_RR_D",      0.003f, 0.00f, 0.05f, 0.003f},
  [PARAM_MC_ROLLRATE_MAX]   = {"MC_RR_MAX",  220.000f, 50.0f, 500.0f, 220.0f},

  [PARAM_MC_PITCHRATE_P]    = {"MC_PR_P",      0.150f, 0.01f, 1.00f, 0.150f},
  [PARAM_MC_PITCHRATE_I]    = {"MC_PR_I",      0.050f, 0.00f, 0.50f, 0.050f},
  [PARAM_MC_PITCHRATE_D]    = {"MC_PR_D",      0.003f, 0.00f, 0.05f, 0.003f},
  [PARAM_MC_PITCHRATE_MAX]  = {"MC_PR_MAX",  220.000f, 50.0f, 500.0f, 220.0f},

  [PARAM_MC_YAWRATE_P]      = {"MC_YR_P",      0.200f, 0.01f, 1.00f, 0.200f},
  [PARAM_MC_YAWRATE_I]      = {"MC_YR_I",      0.100f, 0.00f, 0.50f, 0.100f},
  [PARAM_MC_YAWRATE_D]      = {"MC_YR_D",      0.000f, 0.00f, 0.05f, 0.000f},
  [PARAM_MC_YAWRATE_MAX]    = {"MC_YR_MAX",  180.000f, 50.0f, 360.0f, 180.0f},

  [PARAM_MC_ROLL_P]         = {"MC_ROLL_P",    6.500f, 1.00f, 15.00f, 6.500f},
  [PARAM_MC_PITCH_P]        = {"MC_PITCH_P",   6.500f, 1.00f, 15.00f, 6.500f},
  [PARAM_MC_YAW_P]          = {"MC_YAW_P",     2.500f, 0.50f, 10.00f, 2.500f},
  [PARAM_MC_MAX_ANGLE_DEG]  = {"MC_MAX_ANG",  35.000f, 10.0f, 60.00f, 35.0f},

  [PARAM_BAT_WARN_VOLT]     = {"BAT_WARN_V",  10.800f, 6.00f, 25.00f, 10.8f},
  [PARAM_BAT_CRIT_VOLT]     = {"BAT_CRIT_V",  10.200f, 6.00f, 25.00f, 10.2f},
  [PARAM_RC_DEADBAND]       = {"RC_DEADBAND",  0.040f, 0.01f, 0.15f, 0.040f},

  /* Compass / Magnetometer Configuration (QGC Style: 0=Auto, 1=Force Ext, 2=Force Int) */
  [PARAM_CAL_MAG_PRIO]      = {"CAL_MAG_PRIO",  0.000f, 0.00f, 2.00f, 0.000f},
  [PARAM_CAL_MAG_ROT]       = {"CAL_MAG_ROT",   1.000f, 0.00f, 5.00f, 1.000f},
  [PARAM_CAL_MAG0_EN]       = {"CAL_MAG0_EN",   1.000f, 0.00f, 1.00f, 1.000f},
  [PARAM_CAL_MAG1_EN]       = {"CAL_MAG1_EN",   1.000f, 0.00f, 1.00f, 1.000f},
  [PARAM_CAL_MAG0_XOFF]     = {"CAL_MAG0_XOFF", 0.000f, -2.00f, 2.00f, 0.000f},
  [PARAM_CAL_MAG0_YOFF]     = {"CAL_MAG0_YOFF", 0.000f, -2.00f, 2.00f, 0.000f},
  [PARAM_CAL_MAG0_ZOFF]     = {"CAL_MAG0_ZOFF", 0.000f, -2.00f, 2.00f, 0.000f},

  /* Accelerometer Calibration (SI units: m/s^2 & dimensionless scale) */
  [PARAM_CAL_ACC0_XOFF]     = {"CAL_ACC0_XOFF",   0.000f, -5.00f, 5.00f, 0.000f},
  [PARAM_CAL_ACC0_YOFF]     = {"CAL_ACC0_YOFF",   0.000f, -5.00f, 5.00f, 0.000f},
  [PARAM_CAL_ACC0_ZOFF]     = {"CAL_ACC0_ZOFF",   0.000f, -5.00f, 5.00f, 0.000f},
  [PARAM_CAL_ACC0_XSCALE]   = {"CAL_ACC0_XSCALE", 1.000f,  0.80f, 1.20f, 1.000f},
  [PARAM_CAL_ACC0_YSCALE]   = {"CAL_ACC0_YSCALE", 1.000f,  0.80f, 1.20f, 1.000f},
  [PARAM_CAL_ACC0_ZSCALE]   = {"CAL_ACC0_ZSCALE", 1.000f,  0.80f, 1.20f, 1.000f},

  /* Circuit Breakers (PX4 Standard) */
  [PARAM_CBRK_IO_SAFETY]    = {"CBRK_IO_SAFETY", 22027.000f, 0.00f, 22027.00f, 22027.000f},

  /* RC Channel Mapping (PX4 Standard: 1..16, 0=Disabled) */
  [PARAM_RC_MAP_ARM_SW]     = {"RC_MAP_ARM_SW",  5.000f, 0.00f, 16.00f, 5.000f},
  [PARAM_RC_MAP_MODE_SW]    = {"RC_MAP_MODE_SW", 6.000f, 0.00f, 16.00f, 6.000f},
  [PARAM_RC_MAP_RTL_SW]     = {"RC_MAP_RTL_SW",  7.000f, 0.00f, 16.00f, 7.000f},
  [PARAM_RC_MAP_KILL_SW]    = {"RC_MAP_KILL_SW", 8.000f, 0.00f, 16.00f, 8.000f},
  [PARAM_RC_MAP_BEEP_SW]    = {"RC_MAP_BEEP_SW", 9.000f, 0.00f, 16.00f, 9.000f},

  /* Gyroscope Calibration (deg/s) */
  [PARAM_CAL_GYRO0_XOFF]    = {"CAL_GYRO0_XOFF", 0.000f, -20.00f, 20.00f, 0.000f},
  [PARAM_CAL_GYRO0_YOFF]    = {"CAL_GYRO0_YOFF", 0.000f, -20.00f, 20.00f, 0.000f},
  [PARAM_CAL_GYRO0_ZOFF]    = {"CAL_GYRO0_ZOFF", 0.000f, -20.00f, 20.00f, 0.000f},

  /* Flight Mode Switch Slots (0=STABILIZE, 1=ALT_HOLD, 2=ACRO, 3=POS_HOLD) */
  [PARAM_FLT_MODE1]         = {"FLT_MODE1",      0.000f,   0.00f,  3.00f, 0.000f},
  [PARAM_FLT_MODE2]         = {"FLT_MODE2",      1.000f,   0.00f,  3.00f, 1.000f},
  [PARAM_FLT_MODE3]         = {"FLT_MODE3",      2.000f,   0.00f,  3.00f, 2.000f},

  /* Altitude Hold / Vertical Control */
  [PARAM_MPC_THR_HOVER]     = {"MPC_THR_HOVER",  0.450f,   0.15f,  0.80f, 0.450f},
  [PARAM_MPC_HOVER_LEARN]   = {"MPC_HOVER_LRN",  1.000f,   0.00f,  1.00f, 1.000f},
  [PARAM_MPC_THR_CURVE]     = {"MPC_THR_CURVE",  0.000f,   0.00f,  1.00f, 0.000f},
  [PARAM_MPC_Z_P]           = {"MPC_Z_P",        1.000f,   0.10f,  3.00f, 1.000f},
  [PARAM_MPC_Z_VEL_P]       = {"MPC_Z_VEL_P",    4.000f,   0.50f, 15.00f, 4.000f},
  [PARAM_MPC_Z_VEL_I]       = {"MPC_Z_VEL_I",    2.000f,   0.00f,  6.00f, 2.000f},
  [PARAM_MPC_Z_VEL_D]       = {"MPC_Z_VEL_D",    0.000f,   0.00f,  2.00f, 0.000f},

  /* Board Level Horizon Trim */
  [PARAM_SENS_BOARD_X_OFF]  = {"SENS_BOARD_X_OFF", 0.000f, -10.00f, 10.00f, 0.000f},
  [PARAM_SENS_BOARD_Y_OFF]  = {"SENS_BOARD_Y_OFF", 0.000f, -10.00f, 10.00f, 0.000f},

  /* Horizontal Position Hold / Loiter Control */
  [PARAM_MPC_XY_P]          = {"MPC_XY_P",       0.800f,   0.10f,  3.00f, 0.800f},
  [PARAM_MPC_XY_VEL_P]      = {"MPC_XY_VEL_P",   1.600f,   0.20f,  6.00f, 1.600f},
  [PARAM_MPC_XY_VEL_I]      = {"MPC_XY_VEL_I",   0.350f,   0.00f,  3.00f, 0.350f},
  [PARAM_MPC_XY_VEL_D]      = {"MPC_XY_VEL_D",   0.080f,   0.00f,  1.00f, 0.080f},
};

/**
 * @brief   Compute standard IEEE 802.3 CRC32.
 */
static uint32_t calc_crc32(const void *data, size_t len) {
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFU;

  for (size_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 1U) {
        crc = (crc >> 1U) ^ 0xEDB88320U;
      } else {
        crc >>= 1U;
      }
    }
  }

  return ~crc;
}

static void set_default_calib(void) {
  memset(&cached_calib, 0, sizeof(cached_calib));
  cached_calib.accel_scale[0] = 1.0f;
  cached_calib.accel_scale[1] = 1.0f;
  cached_calib.accel_scale[2] = 1.0f;

  /* Identity matrix for 3x3 Soft-Iron */
  cached_calib.mag_soft_iron[0][0] = 1.0f;
  cached_calib.mag_soft_iron[1][1] = 1.0f;
  cached_calib.mag_soft_iron[2][2] = 1.0f;

  cached_calib.baro_ground_press = 1013.25f;
}

static void set_default_params(void) {
  for (int i = 0; i < PARAM_COUNT; i++) {
    param_table[i].val = param_table[i].default_val;
  }
}

static void set_default_actuator(void) {
  memset(&cached_actuator, 0, sizeof(cached_actuator));
  cached_actuator.magic = PARAM_MAGIC_VAL;
  cached_actuator.airframe = 0; /* QuadX */
  for (int i = 0; i < 8; i++) {
    cached_actuator.main_pins[i].func = (i < 4) ? (uint8_t)(i + 1) : 0; /* Motor1..4 */
    cached_actuator.main_pins[i].min_us = 1000U;
    cached_actuator.main_pins[i].max_us = 2000U;
    cached_actuator.main_pins[i].disarm_us = 900U;
    cached_actuator.main_pins[i].reversed = 0U;
  }
  const uint8_t aux_defs[6] = { 9U, 10U, 21U, 18U, 0U, 0U }; /* Servo1, Servo2, CamTrig, RcPass6, Disabled, Disabled */
  for (int i = 0; i < 6; i++) {
    cached_actuator.aux_pins[i].func = aux_defs[i];
    cached_actuator.aux_pins[i].min_us = 1000U;
    cached_actuator.aux_pins[i].max_us = 2000U;
    cached_actuator.aux_pins[i].disarm_us = 900U;
    cached_actuator.aux_pins[i].reversed = 0U;
  }
}

/**
 * @brief   Loads the parameter table from FRAM into RAM.
 * @return  true if a valid (possibly older, shorter) table was found and loaded.
 */
static bool load_param_table(void) {
  /*
   * The stored table is laid out as {magic, count, reserved, values[count], crc32}.
   * New parameters are only ever APPENDED to param_id_t, so an older table with a
   * smaller count is migrated in place: existing values (PID gains, calibration
   * offsets, RC mapping) are kept and only the new trailing entries take defaults.
   */
  param_table_storage_t tbl;
  if (fram_read(FRAM_ADDR_PARAMS_TABLE, &tbl, sizeof(tbl))) {
    uint16_t stored_count = tbl.count;
    bool loaded = false;
    if (tbl.magic == PARAM_MAGIC_VAL && stored_count > 0U && stored_count <= PARAM_COUNT) {
      size_t body_len = 8U + ((size_t)stored_count * sizeof(float));
      uint32_t stored_crc;
      memcpy(&stored_crc, ((const uint8_t *)&tbl) + body_len, sizeof(stored_crc));
      if (stored_crc == calc_crc32(&tbl, body_len)) {
        set_default_params();
        for (int i = 0; i < (int)stored_count; i++) {
          param_table[i].val = tbl.values[i];
        }
        loaded = true;
        if (stored_count != PARAM_COUNT) {
          param_save_all(); /* Persist upgraded table with new defaults appended */
        }
      }
    }
    return loaded;
  }
  return false;
}

bool param_mgr_init(void) {
  if (!fram_is_present()) {
    param_healthy = false;
    return false;
  }

  /* Step 1: Read System Header from Sector 0 */
  param_sys_header_t hdr;
  if (!fram_read(FRAM_ADDR_SYS_HEADER, &hdr, sizeof(hdr))) {
    param_healthy = false;
    return false;
  }

  uint32_t expected_crc = calc_crc32(&hdr, sizeof(hdr) - sizeof(uint32_t));
  bool header_valid = (hdr.magic == PARAM_MAGIC_VAL) &&
                      (hdr.version == PARAM_VERSION_VAL) &&
                      (hdr.crc32 == expected_crc);

  if (!header_valid) {
    /* Fresh or unformatted FRAM detected -> Format with Factory Defaults */
    memset(&cached_header, 0, sizeof(cached_header));
    cached_header.magic = PARAM_MAGIC_VAL;
    cached_header.version = PARAM_VERSION_VAL;
    cached_header.header_size = sizeof(param_sys_header_t);
    cached_header.boot_count = 1;
    cached_header.clean_reboot_flag = 1;
    cached_header.crc32 = calc_crc32(&cached_header, sizeof(cached_header) - sizeof(uint32_t));

    set_default_calib();
    set_default_params();
    set_default_actuator();

    /* Write everything to FRAM */
    param_healthy = true;
    fram_write(FRAM_ADDR_SYS_HEADER, &cached_header, sizeof(cached_header));
    param_save_calib(&cached_calib);
    param_save_actuator(&cached_actuator);
    param_save_all();

    return true;
  }

  /* Header is valid -> Increment boot count and save */
  param_healthy = true;
  cached_header = hdr;
  cached_header.boot_count++;
  cached_header.crc32 = calc_crc32(&cached_header, sizeof(cached_header) - sizeof(uint32_t));
  fram_write(FRAM_ADDR_SYS_HEADER, &cached_header, sizeof(cached_header));

  /* Step 2: Read Calibration Sector */
  param_calib_t cal;
  if (fram_read(FRAM_ADDR_CALIB_DATA, &cal, sizeof(cal))) {
    uint32_t cal_crc = calc_crc32(&cal, sizeof(cal) - sizeof(uint32_t));
    if (cal.crc32 == cal_crc) {
      cached_calib = cal;
    } else {
      /* Calibration data corrupted -> restore defaults */
      set_default_calib();
      param_save_calib(&cached_calib);
    }
  } else {
    set_default_calib();
  }

  /* Step 3: Read Parameter Table Sector */
  /* Step 3: Read Parameter Table Sector (migrates older, shorter tables) */
  if (!load_param_table()) {
    set_default_params();
    param_save_all();
  }

  /* Step 4: Read Actuator & Pin Assignment Sector */
  param_actuator_t act;
  if (fram_read(FRAM_ADDR_ACTUATOR_CFG, &act, sizeof(act))) {
    uint32_t act_crc = calc_crc32(&act, sizeof(act) - sizeof(uint32_t));
    if (act.magic == PARAM_MAGIC_VAL && act.crc32 == act_crc) {
      cached_actuator = act;
    } else {
      set_default_actuator();
      param_save_actuator(&cached_actuator);
    }
  } else {
    set_default_actuator();
  }

  return true;
}

bool param_reload(void) {
  if (!param_healthy) {
    return false;
  }
  return load_param_table();
}

bool param_mgr_is_healthy(void) {
  return param_healthy;
}

uint32_t param_mgr_get_boot_count(void) {
  return cached_header.boot_count;
}

float param_get(param_id_t id) {
  if (id < PARAM_COUNT) {
    return param_table[id].val;
  }
  return 0.0f;
}

bool param_set(param_id_t id, float value) {
  if (id >= PARAM_COUNT) {
    return false;
  }
  /* Constrain within safety bounds */
  if (value < param_table[id].min_val) value = param_table[id].min_val;
  if (value > param_table[id].max_val) value = param_table[id].max_val;

  param_table[id].val = value;
  return true;
}

bool param_save_all(void) {
  if (!param_healthy) {
    return false;
  }

  param_table_storage_t tbl;
  tbl.magic = PARAM_MAGIC_VAL;
  tbl.count = PARAM_COUNT;
  tbl.reserved = 0;

  for (int i = 0; i < PARAM_COUNT; i++) {
    tbl.values[i] = param_table[i].val;
  }

  tbl.crc32 = calc_crc32(&tbl, sizeof(tbl) - sizeof(uint32_t));

  return fram_write(FRAM_ADDR_PARAMS_TABLE, &tbl, sizeof(tbl));
}

bool param_reset_defaults(void) {
  set_default_params();
  return param_save_all();
}

param_calib_t* param_get_calib(void) {
  return &cached_calib;
}

bool param_save_calib(const param_calib_t *calib) {
  if (!param_healthy || calib == NULL) {
    return false;
  }

  cached_calib = *calib;
  cached_calib.crc32 = calc_crc32(&cached_calib, sizeof(cached_calib) - sizeof(uint32_t));

  return fram_write(FRAM_ADDR_CALIB_DATA, &cached_calib, sizeof(cached_calib));
}

param_actuator_t* param_get_actuator(void) {
  return &cached_actuator;
}

bool param_save_actuator(const param_actuator_t *act) {
  if (!param_healthy || act == NULL) {
    return false;
  }

  cached_actuator = *act;
  cached_actuator.magic = PARAM_MAGIC_VAL;
  cached_actuator.crc32 = calc_crc32(&cached_actuator, sizeof(cached_actuator) - sizeof(uint32_t));

  return fram_write(FRAM_ADDR_ACTUATOR_CFG, &cached_actuator, sizeof(cached_actuator));
}

const char* param_get_name(param_id_t id) {
  if (id < PARAM_COUNT) {
    return param_table[id].name;
  }
  return "UNKNOWN";
}

int param_find_by_name(const char *name) {
  if (name == NULL || *name == '\0') {
    return -1;
  }
  for (int i = 0; i < PARAM_COUNT; i++) {
    if (strcasecmp(name, param_table[i].name) == 0) {
      return i;
    }
  }
  return -1;
}

const param_entry_t* param_get_entry(param_id_t id) {
  if (id < PARAM_COUNT) {
    return &param_table[id];
  }
  return NULL;
}
