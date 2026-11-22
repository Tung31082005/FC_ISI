/**
 * @file    rgbled.h
 * @brief   TCA62724FMG RGB LED Driver for Pixhawk 2.4.8 (STM32F427VIT6).
 *
 * Hardware Pinout:
 *   - Driver IC: Toshiba TCA62724FMG (U701 on Pixhawk FMUv2/v3 schematic)
 *   - Bus: Internal I2C2
 *   - SCL: PB10 (Alternate Function 4, Open-Drain, Pull-up)
 *   - SDA: PB11 (Alternate Function 4, Open-Drain, Pull-up)
 *   - I2C Slave Address: 0x55 (7-bit)
 *   - Channels:
 *       OUT0 -> Blue  (PWM0, Reg 0x81)
 *       OUT1 -> Green (PWM1, Reg 0x82)
 *       OUT2 -> Red   (PWM2, Reg 0x83)
 */

#ifndef RGBLED_H
#define RGBLED_H

#include "ch.h"
#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TCA62724 I2C Address and Sub-Addresses (Registers)
 */
#define TCA62724_I2C_ADDR           0x55U

#define TCA62724_SUB_ADDR_START     0x01U  /* Auto-increment base address (PWM0) */
#define TCA62724_REG_PWM0_BLUE      0x81U  /* Blue channel duty (0..15) without auto-increment */
#define TCA62724_REG_PWM1_GREEN     0x82U  /* Green channel duty (0..15) without auto-increment */
#define TCA62724_REG_PWM2_RED       0x83U  /* Red channel duty (0..15) without auto-increment */
#define TCA62724_REG_SETTINGS       0x84U  /* Control / Power settings */

#define TCA62724_SETTING_NOT_POWERSAVE  0x01U
#define TCA62724_SETTING_ENABLE         0x02U
#define TCA62724_ENABLE_NORMAL          (TCA62724_SETTING_ENABLE | TCA62724_SETTING_NOT_POWERSAVE) /* 0x03 */
#define TCA62724_DISABLE_OUTPUT         TCA62724_SETTING_NOT_POWERSAVE /* 0x01 */

/**
 * @brief Preset RGB Colors.
 */
typedef enum {
  RGBLED_COLOR_OFF = 0,
  RGBLED_COLOR_RED,
  RGBLED_COLOR_GREEN,
  RGBLED_COLOR_BLUE,
  RGBLED_COLOR_YELLOW,
  RGBLED_COLOR_PURPLE,
  RGBLED_COLOR_CYAN,
  RGBLED_COLOR_WHITE,
  RGBLED_COLOR_AMBER
} rgbled_color_t;

/**
 * @brief High-Level UAV Flight & Subsystem Notification Statuses.
 * Used by estimation, control, and safety modules to notify user without
 * touching low-level hardware or colors.
 */
typedef enum {
  RGBLED_STATUS_OFF = 0,
  RGBLED_STATUS_BOOTING,      /* Fast Blinking Blue (4Hz) - System init & USB enumeration */
  RGBLED_STATUS_CALIBRATING,  /* Fast Blinking Yellow (4Hz) - Sensor bias calibration */
  RGBLED_STATUS_DISARMED,     /* Smooth Breathing Cyan (2s) - Ready to Arm / Standby */
  RGBLED_STATUS_ARMED,        /* Solid Green - Flight Mode Active / Motors Armed */
  RGBLED_STATUS_FAILSAFE,     /* Fast Blinking Red (4Hz) - Warning / Critical Error */
  RGBLED_STATUS_DEMO          /* Hardware Test: Sequential RED -> GREEN -> BLUE -> WHITE */
} rgbled_status_t;

/**
 * @brief Animation Patterns.
 */
typedef enum {
  RGBLED_PATTERN_OFF = 0,
  RGBLED_PATTERN_SOLID,
  RGBLED_PATTERN_BLINK_SLOW,   /* 1 Hz (500ms on, 500ms off) */
  RGBLED_PATTERN_BLINK_FAST,   /* 4 Hz (125ms on, 125ms off) */
  RGBLED_PATTERN_BREATHE,      /* Smooth sinusoidal pulse (2s cycle) */
  RGBLED_PATTERN_RAINBOW,      /* Smooth color spectrum cycle */
  RGBLED_PATTERN_DEMO          /* Diagnostic 4-stage sequential cycle */
} rgbled_pattern_t;

/**
 * @brief Structure holding current RGB status.
 */
typedef struct {
  bool             initialized;
  bool             enabled;
  rgbled_status_t  status;
  rgbled_color_t   color;
  rgbled_pattern_t pattern;
  uint8_t          raw_r;
  uint8_t          raw_g;
  uint8_t          raw_b;
  float            brightness;     /* 0.0f to 1.0f */
} rgbled_state_t;

/*
 * Core Driver Functions
 */

/**
 * @brief  Initializes I2C2 and TCA62724 LED driver.
 * @return MSG_OK on success, MSG_RESET/MSG_TIMEOUT on bus error.
 */
msg_t rgbled_init(void);

/**
 * @brief  Directly sets raw RGB values (0..255 each).
 * @param  r Red (0..255)
 * @param  g Green (0..255)
 * @param  b Blue (0..255)
 * @return MSG_OK on success, or error code.
 */
msg_t rgbled_set_rgb(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief  Sets a predefined color.
 * @param  color Preset color enum.
 * @return MSG_OK on success.
 */
msg_t rgbled_set_color(rgbled_color_t color);

/**
 * @brief  Configures color and animation pattern.
 * @param  color Preset color.
 * @param  pattern Animation pattern.
 */
void rgbled_set_pattern(rgbled_color_t color, rgbled_pattern_t pattern);

/**
 * @brief  Sets global brightness scale (0.0f to 1.0f).
 * @param  brightness Brightness factor.
 */
void rgbled_set_brightness(float brightness);

/**
 * @brief  Enables or disables LED outputs.
 * @param  enable true to enable, false to turn off outputs.
 * @return MSG_OK on success.
 */
msg_t rgbled_enable(bool enable);

/**
 * @brief  Updates LED animation state (called by thread or main loop).
 */
void rgbled_update(void);

/**
 * @brief  Spawns background animation thread running at 50 Hz.
 */
void rgbled_start_thread(void);

/**
 * @brief  Sets flight status notification mode.
 * @param  status Flight status enum (BOOTING, CALIBRATING, DISARMED, ARMED, FAILSAFE, DEMO).
 */
void rgbled_set_status(rgbled_status_t status);

/**
 * @brief  Gets current flight status notification mode.
 */
rgbled_status_t rgbled_get_status(void);

/**
 * @brief  Returns human-readable string of the given status.
 */
const char* rgbled_get_status_string(rgbled_status_t status);

/**
 * @brief  Returns pointer to the current driver state.
 */
const rgbled_state_t* rgbled_get_state(void);

/**
 * @brief  Scans the I2C2 bus for responding slave addresses (0x08 - 0x77).
 * @param  addrs Array to store found 7-bit addresses.
 * @param  max_count Maximum number of addresses to store.
 * @return Number of responding devices found.
 */
uint8_t rgbled_scan_bus(uint8_t *addrs, uint8_t max_count);

#ifdef __cplusplus
}
#endif

#endif /* RGBLED_H */
