/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.
    Adapted for Pixhawk 2.4.8 (STM32F427VIT6).
*/

#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "usbcfg.h"

/*
 * FMU B/E LED Blinker Thread (PE12, Active LOW, Open-Drain).
 * Toggles at 1 Hz (500ms ON / 500ms OFF) to indicate system alive.
 */
static THD_WORKING_AREA(waBlinker, 256);
static THD_FUNCTION(BlinkerThread, arg) {
  (void)arg;
  chRegSetThreadName("blinker");

  while (true) {
    palSetLed();   /* Active LOW -> pulls pin LOW to turn LED ON */
    chThdSleepMilliseconds(500);
    palClearLed(); /* Pulls pin HIGH/Floating to turn LED OFF */
    chThdSleepMilliseconds(500);
  }
}

/*
 * Application entry point.
 */
int main(void) {
  uint32_t heartbeat_count = 0;

  /*
   * System initializations.
   * - halInit: Sets up clock tree (HSE 24MHz -> SYSCLK 168MHz, 48MHz USB)
   *   and initializes GPIO ports based on board.h.
   * - chSysInit: Initializes the ChibiOS/RT kernel and starts the scheduler.
   */
  halInit();
  chSysInit();

  /*
   * Start FMU B/E LED blinker thread immediately.
   */
  chThdCreateStatic(waBlinker, sizeof(waBlinker), NORMALPRIO + 10, BlinkerThread, NULL);

  /*
   * Initialize USB CDC ACM Serial Driver (SDU1 on OTG_FS PA11/PA12).
   */
  sduObjectInit(&SDU1);
  sduStart(&SDU1, &serusbcfg);

  /*
   * Force USB bus disconnection and reconnection so PC cleanly re-enumerates COM port.
   */
  usbDisconnectBus(serusbcfg.usbp);
  chThdSleepMilliseconds(1000);
  usbStart(serusbcfg.usbp, &usbcfg);
  usbConnectBus(serusbcfg.usbp);

  /*
   * Main thread loop: Streams periodic heartbeat messages over USB CDC.
   */
  while (true) {
    if (SDU1.config->usbp->state == USB_ACTIVE) {
      chprintf((BaseSequentialStream *)&SDU1,
               "[PIXHAWK CHIBIOS] Heartbeat #%u | Uptime: %u ms\r\n",
               (unsigned int)++heartbeat_count,
               (unsigned int)TIME_I2MS(chVTGetSystemTime()));
    }
    chThdSleepMilliseconds(1000);
  }

  return 0;
}
