/**
 * @file    rgbled.c
 * @brief   TCA62724FMG RGB LED Driver Implementation for Pixhawk 2.4.8.
 *
 * Designed with pure integer arithmetic and hardware DMA for zero jitter
 * and ultra-low CPU overhead on ChibiOS RTOS.
 */

#include "rgbled.h"
#include "ws2812b.h"

/*
 * I2C2 configuration: 100kHz standard mode, 50% duty cycle
 */
static const I2CConfig i2c2_cfg = {
  OPMODE_I2C,
  100000,
  STD_DUTY_CYCLE
};

/*
 * Internal driver state
 */
static rgbled_state_t led_state = {
  .initialized = false,
  .enabled     = false,
  .status      = RGBLED_STATUS_OFF,
  .color       = RGBLED_COLOR_OFF,
  .pattern     = RGBLED_PATTERN_OFF,
  .raw_r       = 0,
  .raw_g       = 0,
  .raw_b       = 0,
  .brightness  = 1.0f
};

static uint8_t last_duty_r = 0xFF;
static uint8_t last_duty_g = 0xFF;
static uint8_t last_duty_b = 0xFF;

/*
 * Preset RGB lookup table
 */
static const struct {
  uint8_t r;
  uint8_t g;
  uint8_t b;
} color_palette[] = {
  [RGBLED_COLOR_OFF]    = {   0,   0,   0 },
  [RGBLED_COLOR_RED]    = { 255,   0,   0 },
  [RGBLED_COLOR_GREEN]  = {   0, 255,   0 },
  [RGBLED_COLOR_BLUE]   = {   0,   0, 255 },
  [RGBLED_COLOR_YELLOW] = { 255, 180,   0 },
  [RGBLED_COLOR_PURPLE] = { 200,   0, 255 },
  [RGBLED_COLOR_CYAN]   = {   0, 255, 255 },
  [RGBLED_COLOR_WHITE]  = { 255, 255, 255 },
  [RGBLED_COLOR_AMBER]  = { 255, 100,   0 }
};

/*
 * Smooth 32-point sinusoidal breathing table (scaled 20..255)
 */
static const uint8_t breathe_table[32] = {
   25,  28,  37,  52,  72,  97, 126, 155,
  184, 210, 231, 245, 253, 255, 253, 245,
  231, 210, 184, 155, 126,  97,  72,  52,
   37,  28,  25,  22,  20,  20,  20,  22
};

/*
 * Helper: Unstick I2C bus if a slave is holding SDA low
 */
static void i2c2_bus_clear(void) {
  /* Set SCL as GPIO Output Open-Drain */
  palSetPadMode(GPIOB, 10, PAL_MODE_OUTPUT_OPENDRAIN | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 11, PAL_MODE_INPUT_PULLUP);
  chThdSleepMilliseconds(2);

  /* Send 9 clock pulses on SCL */
  for (int i = 0; i < 9; i++) {
    palClearPad(GPIOB, 10);
    chThdSleepMicroseconds(5);
    palSetPad(GPIOB, 10);
    chThdSleepMicroseconds(5);
  }

  /* Restore Alternate Function 4 for I2C2 */
  palSetPadMode(GPIOB, 10, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                           PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 11, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                           PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
}

/*
 * Helper: Fast integer Hue (0..359) to RGB conversion
 */
static void hue_to_rgb(uint16_t hue, uint8_t *r, uint8_t *g, uint8_t *b) {
  hue %= 360U;
  uint8_t sector = (uint8_t)(hue / 60U);
  uint8_t offset = (uint8_t)(((hue % 60U) * 255U) / 60U);
  uint8_t inv_offset = 255U - offset;

  switch (sector) {
    case 0: *r = 255;        *g = offset;     *b = 0;          break;
    case 1: *r = inv_offset; *g = 255;        *b = 0;          break;
    case 2: *r = 0;          *g = 255;        *b = offset;     break;
    case 3: *r = 0;          *g = inv_offset; *b = 255;        break;
    case 4: *r = offset;     *g = 0;          *b = 255;        break;
    default:*r = 255;        *g = 0;          *b = inv_offset; break;
  }
}

/*
 * Initialize RGB LED
 */
msg_t rgbled_init(void) {
  /* Configure I2C2 pins PB10 (SCL) and PB11 (SDA) */
  palSetPadMode(GPIOB, 10, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                           PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);
  palSetPadMode(GPIOB, 11, PAL_MODE_ALTERNATE(4) | PAL_STM32_OTYPE_OPENDRAIN |
                           PAL_STM32_PUPDR_PULLUP | PAL_STM32_OSPEED_HIGHEST);

  /* Start ChibiOS I2C driver */
  i2cStart(&I2CD2, &i2c2_cfg);

  /* Prepare enable command for TCA62724: Reg 0x84, Value 0x03 */
  const uint8_t enable_cmd[2] = {
    TCA62724_REG_SETTINGS,
    TCA62724_ENABLE_NORMAL
  };

  i2cAcquireBus(&I2CD2);
  msg_t status = i2cMasterTransmitTimeout(&I2CD2, TCA62724_I2C_ADDR,
                                         enable_cmd, sizeof(enable_cmd),
                                         NULL, 0,
                                         TIME_MS2I(20));
  i2cReleaseBus(&I2CD2);

  /* Retry once with bus recovery if communication timed out */
  if (status != MSG_OK) {
    i2cStop(&I2CD2);
    i2c2_bus_clear();
    i2cStart(&I2CD2, &i2c2_cfg);

    i2cAcquireBus(&I2CD2);
    status = i2cMasterTransmitTimeout(&I2CD2, TCA62724_I2C_ADDR,
                                     enable_cmd, sizeof(enable_cmd),
                                     NULL, 0,
                                     TIME_MS2I(20));
    i2cReleaseBus(&I2CD2);
  }

  if (status == MSG_OK) {
    led_state.initialized = true;
    led_state.enabled     = true;
    /* Turn off outputs initially */
    rgbled_set_rgb(0, 0, 0);
  }

  return status;
}

/*
 * Directly sets raw RGB values (0..255 each)
 */
msg_t rgbled_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
  if (!led_state.initialized) {
    return MSG_RESET;
  }

  led_state.raw_r = r;
  led_state.raw_g = g;
  led_state.raw_b = b;

  /* Scale 0..255 RGB to 0..15 4-bit PWM duty cycle with brightness multiplier */
  uint32_t b_scale = (uint32_t)(led_state.brightness * 256.0f);
  uint8_t duty_r = (uint8_t)((((uint32_t)r * b_scale) >> 8) * 15U / 255U);
  uint8_t duty_g = (uint8_t)((((uint32_t)g * b_scale) >> 8) * 15U / 255U);
  uint8_t duty_b = (uint8_t)((((uint32_t)b * b_scale) >> 8) * 15U / 255U);

  if (duty_r > 15U) duty_r = 15U;
  if (duty_g > 15U) duty_g = 15U;
  if (duty_b > 15U) duty_b = 15U;

  /* If duty cycles have not changed, skip I2C transaction to eliminate bus traffic */
  if (duty_r == last_duty_r && duty_g == last_duty_g && duty_b == last_duty_b) {
    return MSG_OK;
  }

  /*
   * Official PX4 TCA62724 command packet (6 bytes):
   * Reg 0x81 -> Blue
   * Reg 0x82 -> Green
   * Reg 0x83 -> Red
   */
  const uint8_t msg[6] = {
    TCA62724_REG_PWM0_BLUE,  duty_b,
    TCA62724_REG_PWM1_GREEN, duty_g,
    TCA62724_REG_PWM2_RED,   duty_r
  };

  i2cAcquireBus(&I2CD2);
  msg_t status = i2cMasterTransmitTimeout(&I2CD2, TCA62724_I2C_ADDR,
                                         msg, sizeof(msg),
                                         NULL, 0,
                                         TIME_MS2I(10));
  i2cReleaseBus(&I2CD2);

  if (status == MSG_OK) {
    last_duty_r = duty_r;
    last_duty_g = duty_g;
    last_duty_b = duty_b;
  } else {
    last_duty_r = 0xFF;
    last_duty_g = 0xFF;
    last_duty_b = 0xFF;
  }

  return status;
}

/*
 * Sets a predefined color
 */
msg_t rgbled_set_color(rgbled_color_t color) {
  led_state.color = color;
  if (color >= (sizeof(color_palette) / sizeof(color_palette[0]))) {
    color = RGBLED_COLOR_OFF;
  }
  return rgbled_set_rgb(color_palette[color].r,
                        color_palette[color].g,
                        color_palette[color].b);
}

/*
 * Configures color and pattern
 */
void rgbled_set_pattern(rgbled_color_t color, rgbled_pattern_t pattern) {
  led_state.color   = color;
  led_state.pattern = pattern;
}

/*
 * Sets global brightness scale (0.0f to 1.0f)
 */
void rgbled_set_brightness(float brightness) {
  if (brightness < 0.0f) brightness = 0.0f;
  if (brightness > 1.0f) brightness = 1.0f;
  led_state.brightness = brightness;
}

/*
 * Enables or disables LED outputs
 */
msg_t rgbled_enable(bool enable) {
  if (!led_state.initialized) {
    return MSG_RESET;
  }

  led_state.enabled = enable;
  uint8_t cmd[2] = {
    TCA62724_REG_SETTINGS,
    enable ? TCA62724_ENABLE_NORMAL : TCA62724_DISABLE_OUTPUT
  };

  i2cAcquireBus(&I2CD2);
  msg_t status = i2cMasterTransmitTimeout(&I2CD2, TCA62724_I2C_ADDR,
                                         cmd, sizeof(cmd),
                                         NULL, 0,
                                         TIME_MS2I(10));
  i2cReleaseBus(&I2CD2);
  return status;
}

/*
 * Updates animation state (called periodically at ~50 Hz)
 */
void rgbled_update(void) {
  if (!led_state.initialized || !led_state.enabled) {
    return;
  }

  uint32_t now_ms = TIME_I2MS(chVTGetSystemTime());

  rgbled_color_t c = led_state.color;
  if (c >= (sizeof(color_palette) / sizeof(color_palette[0]))) {
    c = RGBLED_COLOR_OFF;
  }

  uint8_t base_r = color_palette[c].r;
  uint8_t base_g = color_palette[c].g;
  uint8_t base_b = color_palette[c].b;

  switch (led_state.pattern) {
    case RGBLED_PATTERN_OFF:
      rgbled_set_rgb(0, 0, 0);
      break;

    case RGBLED_PATTERN_SOLID:
      rgbled_set_rgb(base_r, base_g, base_b);
      break;

    case RGBLED_PATTERN_BLINK_SLOW: {
      /* 1 Hz: 500ms ON / 500ms OFF */
      bool on = (now_ms % 1000U) < 500U;
      if (on) {
        rgbled_set_rgb(base_r, base_g, base_b);
      } else {
        rgbled_set_rgb(0, 0, 0);
      }
      break;
    }

    case RGBLED_PATTERN_BLINK_FAST: {
      /* 4 Hz: 125ms ON / 125ms OFF */
      bool on = (now_ms % 250U) < 125U;
      if (on) {
        rgbled_set_rgb(base_r, base_g, base_b);
      } else {
        rgbled_set_rgb(0, 0, 0);
      }
      break;
    }

    case RGBLED_PATTERN_BREATHE: {
      /* Smooth sinusoidal pulse over 2000ms period via lookup table */
      uint32_t idx = ((now_ms % 2000U) * 32U) / 2000U;
      uint8_t factor = breathe_table[idx];
      uint8_t r = (uint8_t)(((uint16_t)base_r * factor) >> 8);
      uint8_t g = (uint8_t)(((uint16_t)base_g * factor) >> 8);
      uint8_t b = (uint8_t)(((uint16_t)base_b * factor) >> 8);
      rgbled_set_rgb(r, g, b);
      break;
    }

    case RGBLED_PATTERN_RAINBOW: {
      /* Full spectrum cycle over 3000ms */
      uint16_t hue = (uint16_t)(((now_ms % 3000U) * 360U) / 3000U);
      uint8_t r = 0, g = 0, b = 0;
      hue_to_rgb(hue, &r, &g, &b);
      rgbled_set_rgb(r, g, b);
      break;
    }

    case RGBLED_PATTERN_DEMO: {
      /* Diagnostic cycle: RED -> GREEN -> BLUE -> WHITE (held for 2000ms each) */
      uint32_t stage = (now_ms / 2000U) % 4U;
      switch (stage) {
        case 0: rgbled_set_rgb(255,   0,   0); break; /* Pure Red */
        case 1: rgbled_set_rgb(  0, 255,   0); break; /* Pure Green */
        case 2: rgbled_set_rgb(  0,   0, 255); break; /* Pure Blue */
        case 3: rgbled_set_rgb(255, 255, 255); break; /* Pure White */
        default: break;
      }
      break;
    }

    default:
      break;
  }
}

/*
 * Sets flight status notification mode
 */
void rgbled_set_status(rgbled_status_t status) {
  led_state.status = status;
  switch (status) {
    case RGBLED_STATUS_BOOTING:
      rgbled_set_pattern(RGBLED_COLOR_BLUE, RGBLED_PATTERN_BLINK_FAST);
      break;

    case RGBLED_STATUS_CALIBRATING:
      rgbled_set_pattern(RGBLED_COLOR_YELLOW, RGBLED_PATTERN_BLINK_FAST);
      break;

    case RGBLED_STATUS_DISARMED:
      rgbled_set_pattern(RGBLED_COLOR_CYAN, RGBLED_PATTERN_BREATHE);
      break;

    case RGBLED_STATUS_ARMED:
      rgbled_set_pattern(RGBLED_COLOR_GREEN, RGBLED_PATTERN_SOLID);
      break;

    case RGBLED_STATUS_FAILSAFE:
      rgbled_set_pattern(RGBLED_COLOR_RED, RGBLED_PATTERN_BLINK_FAST);
      break;

    case RGBLED_STATUS_DEMO:
      rgbled_set_pattern(RGBLED_COLOR_WHITE, RGBLED_PATTERN_DEMO);
      break;

    case RGBLED_STATUS_OFF:
    default:
      rgbled_set_pattern(RGBLED_COLOR_OFF, RGBLED_PATTERN_OFF);
      break;
  }
}

/*
 * Gets current flight status notification mode
 */
rgbled_status_t rgbled_get_status(void) {
  return led_state.status;
}

/*
 * Returns human-readable string of the given status
 */
const char* rgbled_get_status_string(rgbled_status_t status) {
  switch (status) {
    case RGBLED_STATUS_BOOTING:     return "BOOTING (Blinking Blue 4Hz)";
    case RGBLED_STATUS_CALIBRATING: return "CALIBRATING (Blinking Yellow 4Hz)";
    case RGBLED_STATUS_DISARMED:    return "DISARMED (Breathing Cyan)";
    case RGBLED_STATUS_ARMED:       return "ARMED (Solid Green)";
    case RGBLED_STATUS_FAILSAFE:    return "FAILSAFE (Blinking Red 4Hz)";
    case RGBLED_STATUS_DEMO:        return "DEMO (R->G->B->W 2s Cycle)";
    case RGBLED_STATUS_OFF:
    default:                        return "OFF";
  }
}

/*
 * Background thread for RGB LED animation (50 Hz)
 */
static THD_WORKING_AREA(waRgbLed, 1024);
static THD_FUNCTION(RgbLedThread, arg) {
  (void)arg;
  chRegSetThreadName("rgbled_anim");

  uint8_t ws2812_div = 0U;
  while (true) {
    rgbled_update();
    if (++ws2812_div >= 2U) {
      ws2812_div = 0U;
      if (ws2812b_is_initialized()) {
        ws2812b_update_20hz();
      }
    }
    chThdSleepMilliseconds(20); /* 50 Hz refresh (25 Hz WS2812B) */
  }
}

/*
 * Spawns the background animation thread
 */
void rgbled_start_thread(void) {
  chThdCreateStatic(waRgbLed, sizeof(waRgbLed), NORMALPRIO - 2, RgbLedThread, NULL);
}

/*
 * Returns pointer to the current driver state
 */
const rgbled_state_t* rgbled_get_state(void) {
  return &led_state;
}

/*
 * Scans the I2C2 bus for responding slave addresses (0x08 - 0x77).
 */
uint8_t rgbled_scan_bus(uint8_t *addrs, uint8_t max_count) {
  uint8_t count = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    uint8_t rx = 0;
    i2cAcquireBus(&I2CD2);
    msg_t st = i2cMasterReceiveTimeout(&I2CD2, a, &rx, 1, TIME_MS2I(3));
    i2cReleaseBus(&I2CD2);
    if (st == MSG_OK) {
      if (count < max_count) {
        addrs[count++] = a;
      }
    } else {
      i2cStop(&I2CD2);
      i2cStart(&I2CD2, &i2c2_cfg);
    }
  }
  return count;
}
