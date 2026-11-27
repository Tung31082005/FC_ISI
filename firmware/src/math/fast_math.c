/**
 * @file    fast_math.c
 * @brief   Implementation of fast math primitives and trigonometry for UAV flight.
 */

#include "fast_math.h"

float wrap_pi(float rad) {
  if (!isfinite(rad)) {
    return 0.0f;
  }
  if (rad >= -M_PI_F && rad <= M_PI_F) {
    return rad;
  }
  rad = fmodf(rad + M_PI_F, M_TWOPI_F);
  if (rad < 0.0f) {
    rad += M_TWOPI_F;
  }
  return rad - M_PI_F;
}

float wrap_2pi(float rad) {
  if (!isfinite(rad)) {
    return 0.0f;
  }
  if (rad >= 0.0f && rad < M_TWOPI_F) {
    return rad;
  }
  rad = fmodf(rad, M_TWOPI_F);
  if (rad < 0.0f) {
    rad += M_TWOPI_F;
  }
  if (rad >= M_TWOPI_F) {
    rad -= M_TWOPI_F;
  }
  return rad;
}

float fast_atan2f(float y, float x) {
  /* Handle degenerate case at origin */
  if (x == 0.0f && y == 0.0f) {
    return 0.0f;
  }

  float abs_y = fabsf(y);
  float abs_x = fabsf(x);

  /* Compute ratio r = min(|x|, |y|) / max(|x|, |y|) in range [0, 1] */
  float r;
  float angle;

  if (abs_x >= abs_y) {
    r = abs_y / abs_x;
  } else {
    r = abs_x / abs_y;
  }

  /* Hastings 7th-degree minimax polynomial for atan(r) on [0, 1]
   * Maximum absolute error < 0.000082 rad (< 0.0047 deg).
   * Computed via Horner's scheme with zero divisions.
   */
  const float c1 =  0.9992150f;
  const float c3 = -0.3211819f;
  const float c5 =  0.1462766f;
  const float c7 = -0.0389929f;

  float r2 = r * r;
  float atan_r = r * (c1 + r2 * (c3 + r2 * (c5 + r2 * c7)));

  if (abs_x >= abs_y) {
    angle = atan_r;
  } else {
    angle = M_HALFPI_F - atan_r;
  }

  /* Map to full 4 quadrants based on signs of x and y */
  if (x < 0.0f) {
    angle = M_PI_F - angle;
  }

  if (y < 0.0f) {
    angle = -angle;
  }

  return angle;
}
