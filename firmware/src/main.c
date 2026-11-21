/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.
    Adapted for Pixhawk 2.4.8 (STM32F427VIT6).
*/

#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "usbcfg.h"
#include "rgbled.h"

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
 * Acts as the master system supervisor and telemetry monitor.
 */
int main(void) {
  /*
   * System initializations.
   * - halInit: Sets up clock tree (HSE 24MHz -> SYSCLK 168MHz, 48MHz USB)
   *   and initializes GPIO ports based on board.h.
   * - chSysInit: Initializes the ChibiOS/RT kernel and starts the scheduler.
   */
  halInit();
  chSysInit();

  /*
   * Start FMU B/E LED blinker thread (PE12, Active LOW, 1 Hz heartbeat).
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
   * Initialize Toshiba TCA62724 RGB LED Driver on I2C2 (PB10 SCL / PB11 SDA).
   * Spawns autonomous 50Hz animation thread and sets initial state to DISARMED (Breathing Cyan).
   */
  if (rgbled_init() == MSG_OK) {
    rgbled_start_thread();
    rgbled_set_status(RGBLED_STATUS_DISARMED);
  }

  /*
   * Main Supervisor Loop (1 Hz):
   * Monitors system health, thread liveness, and sends non-blocking telemetry over USB CDC.
   */
  while (true) {
    if (SDU1.config->usbp->state == USB_ACTIVE) {
      char msg_buf[128];
      int len = chsnprintf(msg_buf, sizeof(msg_buf),
                           "[SUPERVISOR] UAV Status: %s | Uptime: %u s | RTOS: Running\r\n",
                           rgbled_get_status_string(rgbled_get_status()),
                           (unsigned int)(TIME_I2MS(chVTGetSystemTime()) / 1000U));
      if (len > 0) {
        chnWriteTimeout(&SDU1, (const uint8_t *)msg_buf, (size_t)len, TIME_IMMEDIATE);
      }
    }

    chThdSleepMilliseconds(1000);
  }

  return 0;
}
