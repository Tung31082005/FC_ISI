/**
 * @file    telem1_link.h
 * @brief   SINGLE SOURCE OF TRUTH for the Pixhawk TELEM1 <-> ESP32 MAVLink UART link.
 *
 * Included by:
 *   - firmware/src/comms/telemetry.h      (Pixhawk USART2 / SD2)
 *   - esp32_mavlink_wifi/src/main.cpp     (ESP32 WiFi/UDP bridge, UART2)
 *   - esp32_diag/src/main.cpp             (ESP32 USB diagnostic bridge, UART2)
 * Change the speed HERE only; both sides are rebuilt with the same value.
 *
 * Speed: 921600 (team standard, same as ArduPilot/PX4 for WiFi telemetry bridges).
 *   - Bandwidth: the MAVLink service needs ~5 kB/s (+3.7 kB/s while streaming
 *     the parameter list) -> < 10 % of 921600 (92 kB/s); plenty of headroom.
 *   - Clock error: STM32F427 USART2 on APB1 = 42 MHz, OVER8 = 0:
 *       921600 -> USARTDIV 2.875 -> 913043 bps (-0.93 %)  (< 2 % limit, OK)
 *       115200 -> USARTDIV 22.8125 -> 115068 bps (-0.11 %)
 *   - Hardware rules at 921600:
 *       * keep TELEM1 <-> ESP32 wires short (< 20 cm), twisted with GND;
 *       * the ESP32 bridge uses a 4 KB UART RX ring buffer so WiFi/web
 *         interrupts cannot overflow the 128-byte UART FIFO for long;
 *       * if CRC errors grow on long leads, set 115200 here and rebuild both sides.
 *
 * Safety net: the ESP32 bridge auto-detects the baud from valid MAVLink CRCs
 * (TELEM1_LINK_BAUD first, then the fallbacks) so a firmware changed at runtime
 * with `telem_baud 1 <speed>` or an older firmware still links up.
 */

#ifndef TELEM1_LINK_H
#define TELEM1_LINK_H

#define TELEM1_LINK_BAUD            921600UL

/* Candidates tried by the ESP32 auto-baud (first = TELEM1_LINK_BAUD) */
#define TELEM1_LINK_BAUD_CANDIDATES { TELEM1_LINK_BAUD, 115200UL, 57600UL, 230400UL }
#define TELEM1_LINK_BAUD_NUM        4

/* ESP32 UART2 default pins (Pixhawk TELEM1: pin2 TX -> RX pin, pin3 RX <- TX pin, pin6 GND) */
#define TELEM1_ESP32_RX_PIN         15
#define TELEM1_ESP32_TX_PIN         13

#endif /* TELEM1_LINK_H */
