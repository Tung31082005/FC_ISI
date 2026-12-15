/**
 * @file    ws2812b.h
 * @brief   16-LED WS2812B Addressable RGB Strip Driver (800 kHz DWT Bit-Bang on AUX 1..6).
 */

#ifndef WS2812B_H
#define WS2812B_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WS2812_NUM_LEDS     16U

typedef enum {
  WS2812_MODE_FLIGHT_STATUS = 0,
  WS2812_MODE_RAINBOW       = 1,
  WS2812_MODE_COLOR_STEP    = 2,
  WS2812_MODE_OFF           = 3
} ws2812_mode_t;

void ws2812b_init(void);
bool ws2812b_is_initialized(void);
void ws2812b_apply_actuator_config(void);
void ws2812b_set_mode(ws2812_mode_t mode);
ws2812_mode_t ws2812b_get_mode(void);
int8_t ws2812b_get_active_aux_channel(void);
void ws2812b_update_20hz(void);

#ifdef __cplusplus
}
#endif

#endif /* WS2812B_H */
