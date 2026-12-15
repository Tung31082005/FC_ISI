/**
 * @file    ws2812b.c
 * @brief   16-LED WS2812B Addressable RGB Strip Driver Implementation.
 * @details Uses STM32F427 DWT->CYCCNT @ 168 MHz (5.95 ns/tick) for deterministic
 *          800 kHz GRB signaling on any configured AUX OUT 1..6 pin.
 *          A 16-LED frame (384 bits) takes ~480 us under chSysLock(), which at
 *          20 Hz is < 1% duty cycle and safe for 1000 Hz IMU EXTI.
 */

#include "ws2812b.h"
#include "board.h"
#include "param_mgr.h"
#include "pwm_aux.h"
#include "rgbled.h"
#include "safety.h"
#include "flight_controller.h"
#include "battery.h"
#include <string.h>

/*
 * 800 kHz WS2812B timing at 168 MHz (1.25 us = 210 cycles/bit)
 */
#define WS2812_T0H_CYCLES   59U   /* ~0.35 us */
#define WS2812_T1H_CYCLES   126U  /* ~0.75 us */
#define WS2812_BIT_CYCLES   210U  /*  1.25 us */

typedef struct {
  stm32_gpio_t *port;
  uint8_t       pad;
} ws2812_pin_t;

static const ws2812_pin_t aux_pins_hw[PWM_AUX_CHANNELS] = {
  { GPIOE, GPIOE_TIM1_CH4 }, /* AUX 1: PE14 */
  { GPIOE, GPIOE_TIM1_CH3 }, /* AUX 2: PE13 */
  { GPIOE, GPIOE_TIM1_CH2 }, /* AUX 3: PE11 */
  { GPIOE, GPIOE_TIM1_CH1 }, /* AUX 4: PE9  */
  { GPIOD, GPIOD_TIM4_CH2 }, /* AUX 5: PD13 */
  { GPIOD, GPIOD_TIM4_CH3 }  /* AUX 6: PD14 */
};

static uint8_t grb_buf[WS2812_NUM_LEDS * 3U];
static volatile bool ws2812_initialized = false;
static volatile int8_t active_aux_idx = -1; /* 0..5, or -1 if none */
static volatile ws2812_mode_t current_mode = WS2812_MODE_FLIGHT_STATUS;
static uint32_t anim_tick = 0U;

static void hue_to_rgb(uint16_t hue, uint8_t *r, uint8_t *g, uint8_t *b) {
  hue %= 360U;
  uint8_t sector = (uint8_t)(hue / 60U);
  uint8_t offset = (uint8_t)(((hue % 60U) * 255U) / 60U);
  uint8_t inv_offset = (uint8_t)(255U - offset);

  switch (sector) {
    case 0: *r = 255U;       *g = offset;     *b = 0U;         break;
    case 1: *r = inv_offset; *g = 255U;       *b = 0U;         break;
    case 2: *r = 0U;         *g = 255U;       *b = offset;     break;
    case 3: *r = 0U;         *g = inv_offset; *b = 255U;       break;
    case 4: *r = offset;     *g = 0U;         *b = 255U;       break;
    default:*r = 255U;       *g = 0U;         *b = inv_offset; break;
  }
}

static void ws2812b_set_all(uint8_t r, uint8_t g, uint8_t b) {
  for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
    grb_buf[i * 3U + 0U] = g;
    grb_buf[i * 3U + 1U] = r;
    grb_buf[i * 3U + 2U] = b;
  }
}

static void ws2812b_set_pixel(uint32_t idx, uint8_t r, uint8_t g, uint8_t b) {
  if (idx >= WS2812_NUM_LEDS) {
    return;
  }
  grb_buf[idx * 3U + 0U] = g;
  grb_buf[idx * 3U + 1U] = r;
  grb_buf[idx * 3U + 2U] = b;
}

static void ws2812b_show(void) {
  int8_t idx = active_aux_idx;
  if (idx < 0 || idx >= (int8_t)PWM_AUX_CHANNELS) {
    return;
  }

  stm32_gpio_t *port = aux_pins_hw[idx].port;
  uint8_t pad = aux_pins_hw[idx].pad;
  const uint32_t total_bytes = WS2812_NUM_LEDS * 3U;

  /* Transmit entire 384-bit frame atomically so no >50 us reset gap occurs */
  chSysLock();
  for (uint32_t byte_i = 0U; byte_i < total_bytes; byte_i++) {
    uint8_t byte_val = grb_buf[byte_i];
    for (int bit = 7; bit >= 0; bit--) {
      uint32_t high_cycles = (byte_val & (1U << bit)) ? WS2812_T1H_CYCLES : WS2812_T0H_CYCLES;
      uint32_t t_start = DWT->CYCCNT;
      palSetPad(port, pad);
      while ((DWT->CYCCNT - t_start) < high_cycles) {
        /* busy wait for T0H/T1H */
      }
      palClearPad(port, pad);
      while ((DWT->CYCCNT - t_start) < WS2812_BIT_CYCLES) {
        /* busy wait for remainder of 1.25 us bit period */
      }
    }
  }
  chSysUnlock();
}

void ws2812b_init(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  memset(grb_buf, 0, sizeof(grb_buf));
  active_aux_idx = -1;
  current_mode = WS2812_MODE_FLIGHT_STATUS;
  anim_tick = 0U;
  ws2812b_apply_actuator_config();
  ws2812_initialized = true;
}

bool ws2812b_is_initialized(void) {
  return ws2812_initialized;
}

void ws2812b_apply_actuator_config(void) {
  const param_actuator_t *act = param_get_actuator();
  if (act == NULL) {
    return;
  }

  int8_t found = -1;
  for (uint8_t i = 0U; i < PWM_AUX_CHANNELS; i++) {
    bool is_led = (act->aux_pins[i].func == ACT_FUNC_WS2812_LED);
    pwm_aux_set_gpio_override((uint8_t)(i + 1U), is_led);
    if (is_led && found < 0) {
      found = (int8_t)i;
    }
  }
  active_aux_idx = found;
}

void ws2812b_set_mode(ws2812_mode_t mode) {
  current_mode = mode;
}

ws2812_mode_t ws2812b_get_mode(void) {
  return current_mode;
}

int8_t ws2812b_get_active_aux_channel(void) {
  return (active_aux_idx >= 0) ? (int8_t)(active_aux_idx + 1) : -1;
}

void ws2812b_update_20hz(void) {
  if (active_aux_idx < 0) {
    return;
  }

  anim_tick++;

  if (current_mode == WS2812_MODE_OFF) {
    ws2812b_set_all(0U, 0U, 0U);
    ws2812b_show();
    return;
  }

  if (current_mode == WS2812_MODE_RAINBOW) {
    uint16_t base_hue = (uint16_t)((anim_tick * 6U) % 360U);
    for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
      uint8_t r, g, b;
      hue_to_rgb((uint16_t)(base_hue + i * (360U / WS2812_NUM_LEDS)), &r, &g, &b);
      ws2812b_set_pixel(i, (uint8_t)(r / 3U), (uint8_t)(g / 3U), (uint8_t)(b / 3U));
    }
    ws2812b_show();
    return;
  }

  if (current_mode == WS2812_MODE_COLOR_STEP) {
    uint32_t phase = (anim_tick / 15U) % 4U;
    switch (phase) {
      case 0U: ws2812b_set_all(120U, 0U, 0U); break;
      case 1U: ws2812b_set_all(0U, 120U, 0U); break;
      case 2U: ws2812b_set_all(0U, 0U, 120U); break;
      default: ws2812b_set_all(90U, 90U, 90U); break;
    }
    ws2812b_show();
    return;
  }

  /* WS2812_MODE_FLIGHT_STATUS: 4-module x 4-LED (16-LED) drone-state effect suite */
  rgbled_status_t st = rgbled_get_status();
  safety_state_t safety_st = safety_get_state();

  if (safety_is_failsafe_landing() ||
      st == RGBLED_STATUS_FAILSAFE ||
      safety_st == SAFETY_STATE_FAILSAFE ||
      safety_st == SAFETY_STATE_FAILSAFE_LAND) {
    /* Priority 1: Emergency Beacon (~6.25 Hz alternating Red / Bright White Front vs Rear) */
    /* Physical arm order 2->3->1->4: Front = LED 4..11, Rear = LED 0..3 & 12..15 */
    bool phase = ((anim_tick / 2U) % 2U) == 0U;
    for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
      bool is_front = (i >= 4U && i < 12U);
      if (is_front == phase) {
        ws2812b_set_pixel(i, 255U, 0U, 0U);
      } else {
        ws2812b_set_pixel(i, 220U, 220U, 220U);
      }
    }
  } else if (st == RGBLED_STATUS_CALIBRATING) {
    /* Priority 2: Double Scanner (Amber/Yellow bouncing 0..15 with dim tail) */
    uint32_t cycle = anim_tick % 30U;
    uint32_t pos = (cycle < 16U) ? cycle : (30U - cycle);
    for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
      uint32_t dist = (i >= pos) ? (i - pos) : (pos - i);
      if (dist == 0U) {
        ws2812b_set_pixel(i, 255U, 160U, 0U);
      } else if (dist == 1U) {
        ws2812b_set_pixel(i, 90U, 56U, 0U);
      } else if (dist == 2U) {
        ws2812b_set_pixel(i, 25U, 16U, 0U);
      } else {
        ws2812b_set_pixel(i, 0U, 0U, 0U);
      }
    }
  } else if (st == RGBLED_STATUS_BOOTING) {
    /* Priority 3: Comet Spin (Cyan/Blue circling 0..15 with fading tail) */
    uint32_t head = anim_tick % WS2812_NUM_LEDS;
    for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
      uint32_t trail = (head + WS2812_NUM_LEDS - i) % WS2812_NUM_LEDS;
      if (trail == 0U) {
        ws2812b_set_pixel(i, 0U, 140U, 255U);
      } else if (trail == 1U) {
        ws2812b_set_pixel(i, 0U, 80U, 160U);
      } else if (trail == 2U) {
        ws2812b_set_pixel(i, 0U, 40U, 85U);
      } else if (trail == 3U) {
        ws2812b_set_pixel(i, 0U, 16U, 36U);
      } else if (trail == 4U) {
        ws2812b_set_pixel(i, 0U, 6U, 12U);
      } else {
        ws2812b_set_pixel(i, 0U, 0U, 0U);
      }
    }
  } else if (safety_is_armed() || st == RGBLED_STATUS_ARMED) {
    /* Priority 4: Armed — Battery warning override + 4-Arm Nav + Aviation Double-Strobe */
    battery_data_t batt;
    battery_get_data(&batt);
    bool batt_crit = (batt.connected && batt.percentage > 0U && batt.percentage < 10U);
    bool batt_low_flash = (batt.connected && batt.percentage > 0U && batt.percentage < 20U &&
                           (anim_tick % 25U) < 5U);

    if (batt_crit) {
      bool strobe = ((anim_tick / 2U) % 2U) == 0U;
      if (strobe) {
        ws2812b_set_all(255U, 0U, 0U);
      } else {
        ws2812b_set_all(255U, 180U, 0U);
      }
    } else if (batt_low_flash) {
      ws2812b_set_all(255U, 40U, 0U);
    } else {
      flight_mode_t mode = flight_controller_get_mode();
      uint8_t fr = 200U, fg = 240U, fb = 255U;
      uint8_t rr = 255U, rg = 0U,   rb = 0U;

      if (mode == FLIGHT_MODE_ALT_HOLD) {
        fr = 0U;   fg = 255U; fb = 80U;
        rr = 0U;   rg = 90U;  rb = 255U;
      } else if (mode == FLIGHT_MODE_ACRO) {
        fr = 220U; fg = 0U;   fb = 255U;
        rr = 255U; rg = 90U;  rb = 0U;
      }

      uint32_t strobe_phase = anim_tick % 30U; /* 1.2s @ 25Hz */
      bool tip_strobe = (strobe_phase == 0U || strobe_phase == 3U);

      for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
        bool is_tip = ((i % 4U) == 3U);
        bool is_front = (i >= 4U && i < 12U);
        if (tip_strobe && is_tip) {
          ws2812b_set_pixel(i, 255U, 255U, 255U);
        } else if (is_front) {
          ws2812b_set_pixel(i, fr, fg, fb);
        } else {
          ws2812b_set_pixel(i, rr, rg, rb);
        }
      }
    }
  } else if (st == RGBLED_STATUS_OFF) {
    ws2812b_set_all(0U, 0U, 0U);
  } else if (st == RGBLED_STATUS_DEMO) {
    uint32_t phase = (anim_tick / 15U) % 4U;
    if (phase == 0U) ws2812b_set_all(120U, 0U, 0U);
    else if (phase == 1U) ws2812b_set_all(0U, 120U, 0U);
    else if (phase == 2U) ws2812b_set_all(0U, 0U, 120U);
    else ws2812b_set_all(90U, 90U, 90U);
  } else if (safety_st == SAFETY_STATE_SAFE) {
    /* Priority 5a: Safety Switch Locked — Warm Amber Breathing */
    uint32_t step = anim_tick % 50U; /* 2.0s breathing cycle @ 25Hz */
    uint32_t tri = (step < 25U) ? step : (50U - step); /* 0..25 */
    uint8_t scale = (uint8_t)(30U + (tri * 225U) / 25U); /* 30..255 */
    uint8_t r = (uint8_t)((255U * scale) / 255U);
    uint8_t g = (uint8_t)((110U * scale) / 255U);
    ws2812b_set_all(r, g, 0U);
  } else {
    /* Priority 5b: READY / DISARMED — Synced Rainbow Fade */
    uint16_t base_hue = (uint16_t)((anim_tick * 4U) % 360U);
    for (uint32_t i = 0U; i < WS2812_NUM_LEDS; i++) {
      uint8_t r, g, b;
      hue_to_rgb((uint16_t)(base_hue + i * 8U), &r, &g, &b);
      ws2812b_set_pixel(i, (uint8_t)(r / 4U), (uint8_t)(g / 4U), (uint8_t)(b / 4U));
    }
  }

  ws2812b_show();
}
