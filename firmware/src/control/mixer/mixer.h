/**
 * @file    mixer.h
 * @brief   Quad-X Multirotor Motor Mixer with Dynamic Desaturation.
 * @details Mixes normalized Throttle, Roll, Pitch, Yaw commands into 4 motor outputs.
 *          Applies dynamic desaturation to preserve 100% attitude control authority
 *          under high throttle (saturation) and zero throttle (AirMode).
 *          Cross-referenced against PX4 MultirotorMixer & ArduPilot AP_MotorsMatrix.
 *          Target MCU: STM32F427VIT6 @ 168MHz FPU (ChibiOS RTOS).
 */

#ifndef MIXER_H
#define MIXER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Hardware PWM Constants (in microseconds) */
#define PWM_PULSE_DISARMED  900   /**< Safe disarmed output (ESC completely stopped) */
#define PWM_PULSE_IDLE      1050  /**< Motor idle spin pulse when armed @ 0% throttle */
#define PWM_PULSE_MAX       2000  /**< Maximum 100% full throttle pulse */

/**
 * @brief Quad-X Mixer configuration and state struct.
 */
typedef struct {
  float idle_throttle;      /**< Minimum motor idle floor normalized [0.0, 1.0] (default: 0.05 ~ 1050us) */
  bool  airmode_enabled;    /**< AirMode flag: boosts floor when in_air == true at zero throttle */

  /* Diagnostic & Telemetry Outputs */
  float last_motor_norm[4]; /**< Last computed normalized motor outputs [M1, M2, M3, M4] in [0.0, 1.0] */
  uint16_t last_pwm[4];     /**< Last generated PWM pulse widths [M1, M2, M3, M4] in microseconds */
  float throttle_effective; /**< Throttle value after dynamic desaturation adjustment */
  float yaw_scale_applied;  /**< Yaw reduction scale applied when dual saturated [0.0, 1.0] */
} mixer_quad_t;

/**
 * @brief Initialize Quad-X Mixer with standard aviation parameters.
 * @param[out] mixer Pointer to mixer instance.
 */
void mixer_init(mixer_quad_t *mixer);

/**
 * @brief Compute motor outputs with Dynamic Desaturation.
 * @details Geometry for Quad-X airframe:
 *          M1: Front Right (CCW) -> Throttle - Roll + Pitch + Yaw
 *          M2: Rear Left   (CCW) -> Throttle + Roll - Pitch + Yaw
 *          M3: Front Left  (CW)  -> Throttle + Roll + Pitch - Yaw
 *          M4: Rear Right  (CW)  -> Throttle - Roll - Pitch - Yaw
 * @param[in,out] mixer     Pointer to mixer instance.
 * @param[in]     throttle  Commanded throttle [0.0, 1.0].
 * @param[in]     roll      Commanded roll torque [-1.0, +1.0] (Positive = Roll Right).
 * @param[in]     pitch     Commanded pitch torque [-1.0, +1.0] (Positive = Pitch Up).
 * @param[in]     yaw       Commanded yaw torque [-1.0, +1.0] (Positive = Yaw CW).
 * @param[in]     armed     Whether flight controller is armed.
 * @param[in]     in_air    Whether aircraft is in the air (activates AirMode).
 * @param[out]    pwm_out   Output array of 4 PWM values in microseconds [M1, M2, M3, M4].
 */
void mixer_update(mixer_quad_t *mixer,
                  float throttle,
                  float roll,
                  float pitch,
                  float yaw,
                  bool armed,
                  bool in_air,
                  uint16_t pwm_out[4]);

#ifdef __cplusplus
}
#endif

#endif /* MIXER_H */
