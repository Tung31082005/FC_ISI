/**
 * @file    cli.h
 * @brief   Mini-CLI Command Handler over USB CDC for Pixhawk 2.4.8.
 * @details Implements interactive shell commands for MicroSD inspection,
 *          log file listing, deletion, actuator testing, parameter management,
 *          and telemetry over USB.
 */

#ifndef CLI_H
#define CLI_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   Initializes the CLI state.
 */
void cli_init(void);

/**
 * @brief   Polls incoming characters from USB CDC (SDU1) and parses commands.
 *          Non-blocking (< 1 µs if no data pending).
 */
void cli_poll(void);

/**
 * @brief   Returns true if a file dump is currently in progress.
 *          Used to pause routine telemetry output to prevent data mixing.
 */
bool cli_is_dumping(void);

#ifdef __cplusplus
}
#endif

#endif /* CLI_H */
