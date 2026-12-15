/**
 * @file    param_mgr.h
 * @brief   Non-volatile Parameter & Calibration Storage Manager for Pixhawk 2.4.8.
 * @details Manages 32KB FRAM (FM25V02A) partition layout, CRC32 data integrity,
 *          boot counter tracking, sensor calibration persistence (Accel/Gyro/Mag/Baro),
 *          and flight control PID gains.
 *
 * Memory Map (FM25V02A - 32,768 Bytes):
 *   - Sector 0 [0x0000 - 0x00FF] (256 B): System Header & Boot Counter (CRC32 protected)
 *   - Sector 1 [0x0100 - 0x07FF] (1792 B): Sensor Calibration Data (CRC32 protected)
 *   - Sector 2 [0x0800 - 0x3FFF] (14 KB): Flight Parameters Table (CRC32 protected)
 *   - Sector 3 [0x4000 - 0x7FFF] (16 KB): Backup / Waypoints / Reserved
 */

#ifndef PARAM_MGR_H
#define PARAM_MGR_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PARAM_MAGIC_VAL         0x50583446U   /* "PX4F" (Pixhawk ChibiOS Flight) */
#define PARAM_VERSION_VAL       1U

/* Sector Boundaries */
#define FRAM_ADDR_SYS_HEADER    0x0000U
#define FRAM_ADDR_CALIB_DATA    0x0100U
#define FRAM_ADDR_ACTUATOR_CFG  0x0400U
#define FRAM_ADDR_PARAMS_TABLE  0x0800U
#define FRAM_ADDR_BACKUP_SECTOR 0x4000U

/**
 * @brief   Sensor Calibration Data Structure (Stored in FRAM Sector 1).
 */
typedef struct __attribute__((packed)) {
  float     accel_bias[3];          /* Accelerometer zero-g bias [m/s^2] (X, Y, Z) */
  float     accel_scale[3];         /* Accelerometer scale factor (default: 1.0, 1.0, 1.0) */
  float     gyro_bias[3];           /* Gyroscope zero-rate bias [rad/s] (X, Y, Z) */
  float     mag_offset[3];          /* Magnetometer Hard-Iron bias [Gauss] (X, Y, Z) */
  float     mag_soft_iron[3][3];    /* Magnetometer Soft-Iron 3x3 correction matrix */
  float     baro_ground_press;      /* Ground station reference pressure [hPa] */
  uint8_t   accel_calibrated;       /* 1 if calibrated, 0 otherwise */
  uint8_t   gyro_calibrated;        /* 1 if calibrated, 0 otherwise */
  uint8_t   mag_calibrated;         /* 1 if calibrated, 0 otherwise */
  uint8_t   reserved;               /* Alignment padding */
  uint32_t  calib_timestamp;        /* Timestamp of calibration */
  uint32_t  crc32;                  /* CRC32 of above fields */
} param_calib_t;

#define ACT_FUNC_WS2812_LED         23U

typedef struct __attribute__((packed)) {
  uint16_t  min_us;     /* Min active PWM pulse (us) - 2-byte aligned */
  uint16_t  max_us;     /* Max active PWM pulse (us) - 2-byte aligned */
  uint16_t  disarm_us;  /* Disarmed PWM pulse (us) - 2-byte aligned */
  uint8_t   func;       /* PinFunction ID (0=Disabled, 1..8=Motor1..8, 9..12=Servo1..4, 13..20=RcPass1..8, 21=Cam, 22=Gear, 23=WS2812_LED) */
  uint8_t   reversed;   /* 1 if reversed, 0 otherwise */
} param_pin_cfg_t;

typedef struct __attribute__((packed)) {
  uint32_t        magic;        /* PARAM_MAGIC_VAL */
  uint8_t         airframe;     /* 0=QuadX, 1=QuadPlus, 2=HexaX, 3=OctoX, 4=FixedWing */
  uint8_t         reserved[3];
  param_pin_cfg_t main_pins[8]; /* MAIN 1..8 (PX4IO) */
  param_pin_cfg_t aux_pins[6];  /* AUX 1..6 (FMU TIM1/TIM4) */
  uint32_t        crc32;        /* CRC32 of above fields */
} param_actuator_t;

/**
 * @brief   System Metadata Header (Stored in FRAM Sector 0).
 */
typedef struct __attribute__((packed)) {
  uint32_t  magic;                  /* PARAM_MAGIC_VAL (0x50583446) */
  uint16_t  version;                /* PARAM_VERSION_VAL */
  uint16_t  header_size;            /* Size of this header */
  uint32_t  boot_count;             /* Increments on every MCU boot */
  uint32_t  clean_reboot_flag;      /* 1 if clean shutdown, 0 if unexpected brownout */
  uint32_t  last_boot_time;         /* System tick at boot */
  uint8_t   reserved[32];           /* Future expansion */
  uint32_t  crc32;                  /* CRC32 of above fields */
} param_sys_header_t;

/**
 * @brief   Pre-defined Flight Control Parameter Identifiers.
 */
typedef enum {
  /* Rate PID - Roll */
  PARAM_MC_ROLLRATE_P = 0,
  PARAM_MC_ROLLRATE_I,
  PARAM_MC_ROLLRATE_D,
  PARAM_MC_ROLLRATE_MAX,

  /* Rate PID - Pitch */
  PARAM_MC_PITCHRATE_P,
  PARAM_MC_PITCHRATE_I,
  PARAM_MC_PITCHRATE_D,
  PARAM_MC_PITCHRATE_MAX,

  /* Rate PID - Yaw */
  PARAM_MC_YAWRATE_P,
  PARAM_MC_YAWRATE_I,
  PARAM_MC_YAWRATE_D,
  PARAM_MC_YAWRATE_MAX,

  /* Attitude Angle PID (Outer loop) */
  PARAM_MC_ROLL_P,
  PARAM_MC_PITCH_P,
  PARAM_MC_YAW_P,
  PARAM_MC_MAX_ANGLE_DEG,

  /* Battery & Safety Limits */
  PARAM_BAT_WARN_VOLT,
  PARAM_BAT_CRIT_VOLT,
  PARAM_RC_DEADBAND,

  /* Compass / Magnetometer Configuration (QGC Style) */
  PARAM_CAL_MAG_PRIO,       /* 1=Ext HMC5883L (Primary), 2=Int IST8310 (Secondary), 0=Auto */
  PARAM_CAL_MAG_ROT,        /* Rotation: 0=NONE, 1=ROLL_180 (GPS Mast), 2=ROLL_180_YAW_90, 3=YAW_90, 4=YAW_180, 5=YAW_270 */
  PARAM_CAL_MAG0_EN,        /* Mag 0 (External HMC5883L) Enable: 1=Enabled, 0=Disabled */
  PARAM_CAL_MAG1_EN,        /* Mag 1 (Internal IST8310) Enable: 1=Enabled, 0=Disabled */
  PARAM_CAL_MAG0_XOFF,      /* Mag 0 Hard-Iron X offset [Gauss] */
  PARAM_CAL_MAG0_YOFF,      /* Mag 0 Hard-Iron Y offset [Gauss] */
  PARAM_CAL_MAG0_ZOFF,      /* Mag 0 Hard-Iron Z offset [Gauss] */

  /* Accelerometer Calibration Parameters (SI units: m/s^2 & scale factor) */
  PARAM_CAL_ACC0_XOFF,      /* Accel 0 X-axis zero-g offset [m/s^2] */
  PARAM_CAL_ACC0_YOFF,      /* Accel 0 Y-axis zero-g offset [m/s^2] */
  PARAM_CAL_ACC0_ZOFF,      /* Accel 0 Z-axis zero-g offset [m/s^2] */
  PARAM_CAL_ACC0_XSCALE,    /* Accel 0 X-axis scale factor */
  PARAM_CAL_ACC0_YSCALE,    /* Accel 0 Y-axis scale factor */
  PARAM_CAL_ACC0_ZSCALE,    /* Accel 0 Z-axis scale factor */

  /* Circuit Breakers (PX4 Standard) */
  PARAM_CBRK_IO_SAFETY,     /* 22027=Disable physical safety button requirement */

  /* RC Channel Mapping (PX4 Standard, 1-based channel index: 1..16, 0=Disabled) */
  PARAM_RC_MAP_ARM_SW,      /* Default: 5 (CH5) */
  PARAM_RC_MAP_MODE_SW,     /* Default: 6 (CH6) */
  PARAM_RC_MAP_RTL_SW,      /* Default: 7 (CH7) */
  PARAM_RC_MAP_KILL_SW,     /* Default: 8 (CH8) */
  PARAM_RC_MAP_BEEP_SW,     /* Default: 9 (CH9) */

  /* Gyroscope Calibration Parameters (deg/s) */
  PARAM_CAL_GYRO0_XOFF,     /* Gyro 0 X-axis zero-rate offset [deg/s] */
  PARAM_CAL_GYRO0_YOFF,     /* Gyro 0 Y-axis zero-rate offset [deg/s] */
  PARAM_CAL_GYRO0_ZOFF,     /* Gyro 0 Z-axis zero-rate offset [deg/s] */

  /* Flight Mode Switch Slots (PX4 Standard: 0=STABILIZE, 1=ALT_HOLD, 2=ACRO, 3=POS_HOLD) */
  PARAM_FLT_MODE1,          /* Position 1 (< 1300us) */
  PARAM_FLT_MODE2,          /* Position 2 (1300..1700us) */
  PARAM_FLT_MODE3,          /* Position 3 (> 1700us) */

  /* Altitude Hold / Vertical Control (PX4 MPC_* naming, appended to keep FRAM indices stable) */
  PARAM_MPC_THR_HOVER,      /* Hover throttle [0..1], learned in flight & saved on disarm */
  PARAM_MPC_HOVER_LEARN,    /* 1 = learn hover throttle in flight, 0 = fixed MPC_THR_HOVER */
  PARAM_MPC_THR_CURVE,      /* 0 = STABILIZE stick mid (50%) maps to hover thrust, 1 = linear */
  PARAM_MPC_Z_P,            /* Height error -> climb rate gain [1/s] */
  PARAM_MPC_Z_VEL_P,        /* Climb rate error -> vertical accel P gain [(m/s^2)/(m/s)] */
  PARAM_MPC_Z_VEL_I,        /* Climb rate error -> vertical accel I gain [(m/s^2)/m] */
  PARAM_MPC_Z_VEL_D,        /* Climb rate error -> vertical accel D gain [m/s^2 / (m/s^2)] */

  /* Board Level Horizon Trim (PX4 SENS_BOARD_*_OFF): corrects drift from tilted FC mounting */
  PARAM_SENS_BOARD_X_OFF,   /* Roll trim [deg] (measured roll when airframe is level) */
  PARAM_SENS_BOARD_Y_OFF,   /* Pitch trim [deg] (measured pitch when airframe is level) */

  /* Horizontal Position Hold / Loiter Control (PX4 MPC_XY_*) */
  PARAM_MPC_XY_P,           /* Horizontal position error -> velocity gain [1/s] */
  PARAM_MPC_XY_VEL_P,       /* Horizontal velocity error -> accel P gain [(m/s^2)/(m/s)] */
  PARAM_MPC_XY_VEL_I,       /* Horizontal velocity error -> accel I gain [(m/s^2)/m] */
  PARAM_MPC_XY_VEL_D,       /* Horizontal velocity error -> accel D gain [(m/s^2)/(m/s^2)] */

  PARAM_COUNT
} param_id_t;

/**
 * @brief   Parameter Descriptor for In-RAM cache.
 */
typedef struct {
  const char *name;
  float       default_val;
  float       min_val;
  float       max_val;
  float       val;
} param_entry_t;

/**
 * @brief   Initialize the Parameter Manager.
 * @details Reads System Header and Calibration Data from FRAM.
 *          If CRC32 passes, increments boot_count and loads in-RAM cache.
 *          If FRAM is uninitialized or corrupt, automatically formats with defaults.
 * @return  true on success, false on hardware communication fault.
 */
bool param_mgr_init(void);

/**
 * @brief   Check if the Parameter Manager is operational and verified.
 */
bool param_mgr_is_healthy(void);

/**
 * @brief   Get total number of times the flight controller has booted.
 */
uint32_t param_mgr_get_boot_count(void);

/**
 * @brief   Get parameter value as float.
 */
float param_get(param_id_t id);

/**
 * @brief   Set parameter value (updates in-RAM cache and flags dirty).
 */
bool param_set(param_id_t id, float value);

/**
 * @brief   Save in-RAM parameter table to FRAM with updated CRC32.
 * @return  true on successful write and verification.
 */
bool param_save_all(void);

/**
 * @brief   Restore all parameters to factory defaults and write to FRAM.
 */
bool param_reset_defaults(void);

/**
 * @brief   Get pointer to sensor calibration cache.
 */
param_calib_t* param_get_calib(void);

/**
 * @brief   Save calibration data to FRAM with updated CRC32.
 */
bool param_save_calib(const param_calib_t *calib);

/**
 * @brief   Get pointer to actuator & pin mapping cache.
 */
param_actuator_t* param_get_actuator(void);

/**
 * @brief   Save actuator & pin mapping to FRAM with updated CRC32.
 */
bool param_save_actuator(const param_actuator_t *act);

/**
 * @brief   Get parameter name string by ID.
 */
const char* param_get_name(param_id_t id);

/**
 * @brief   Find parameter ID by string name (case-insensitive).
 * @return  param_id_t (>=0) if found, -1 if unknown.
 */
int param_find_by_name(const char *name);

/**
 * @brief   Get read-only pointer to in-RAM parameter entry descriptor.
 */
const param_entry_t* param_get_entry(param_id_t id);

/**
 * @brief   Re-reads the parameter table from FRAM, discarding unsaved RAM changes.
 * @return  true on success (valid CRC), false if FRAM is absent or the table is corrupt.
 */
bool param_reload(void);

#ifdef __cplusplus
}
#endif

#endif /* PARAM_MGR_H */
