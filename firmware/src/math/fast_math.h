/**
 * @file    fast_math.h
 * @brief   Fast embedded math primitives and trigonometric helpers for UAV navigation.
 * @details Optimized for ARM Cortex-M4F Single-Precision Hardware FPU (fpv4-sp-d16).
 */

#ifndef FAST_MATH_H
#define FAST_MATH_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Mathematical Constants with strict float precision */
#define M_PI_F          3.14159265358979323846f
#define M_TWOPI_F       6.28318530717958647692f
#define M_HALFPI_F      1.57079632679489661923f
#define DEG_TO_RAD_F    0.01745329251994329577f
#define RAD_TO_DEG_F    57.2957795130823208768f
#define GRAVITY_MSS     9.80665f

/**
 * @brief  Clamp a float value within [min_val, max_val].
 */
static inline float constrain_float(float val, float min_val, float max_val) {
  if (val < min_val) {
    return min_val;
  }
  if (val > max_val) {
    return max_val;
  }
  return val;
}

/**
 * @brief  Square of a float value.
 */
static inline float sq(float x) {
  return x * x;
}

/**
 * @brief  Fast inverse square root: 1 / sqrt(x).
 * @note   On Cortex-M4F with -fno-math-errno, sqrtf() maps directly to VSQRT.F32 hardware instruction.
 */
static inline float inv_sqrtf(float x) {
  if (x <= 1e-12f) {
    return 0.0f;
  }
  return 1.0f / sqrtf(x);
}

/**
 * @brief  Wrap angle into [-PI, +PI].
 * @param  rad Angle in radians.
 * @return Wrapped angle in [-PI, +PI].
 */
float wrap_pi(float rad);

/**
 * @brief  Wrap angle into [0, 2*PI).
 * @param  rad Angle in radians.
 * @return Wrapped angle in [0, 2*PI).
 */
float wrap_2pi(float rad);

/**
 * @brief  Fast atan2 approximation using rational polynomial.
 * @details Maximum absolute error < 0.005 rad (< 0.03 deg) across full circle.
 *          Deterministic execution time without branch divergence.
 * @param   y  Numerator (sin component)
 * @param   x  Denominator (cos component)
 * @return  Angle in radians in range [-PI, +PI].
 */
float fast_atan2f(float y, float x);

#ifdef __cplusplus
}
#endif

#endif /* FAST_MATH_H */
