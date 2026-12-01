/**
 * @file    imu_stream.c
 * @brief   Binary 6-axis IMU stream over micro-USB (see imu_stream.h for the wire format).
 */

#include "imu_stream.h"
#include <string.h>

/* ========================================================================== */
/* Pure helpers (also compiled on the host by tests/imu_stream_host_test.c)   */
/* ========================================================================== */

uint16_t imu_stream_crc16(const uint8_t *data, uint32_t len) {
  uint16_t crc = 0xFFFFU;
  for (uint32_t i = 0U; i < len; i++) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (uint8_t b = 0U; b < 8U; b++) {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static uint32_t finish_packet(uint8_t *out, uint8_t type, uint8_t payload_len) {
  out[0] = IMU_STREAM_SYNC0;
  out[1] = IMU_STREAM_SYNC1;
  out[2] = type;
  out[3] = payload_len;
  uint16_t crc = imu_stream_crc16(&out[2], 2U + (uint32_t)payload_len);
  out[4U + payload_len] = (uint8_t)(crc & 0xFFU);
  out[5U + payload_len] = (uint8_t)(crc >> 8);
  return 6U + (uint32_t)payload_len;
}

uint32_t imu_stream_encode_imu6(uint8_t *out, uint16_t seq, const imu_stream_sample_t *s) {
  uint8_t *p = &out[4];
  memcpy(&p[0], &seq, 2);
  p[2] = s->flags;
  p[3] = s->n_avg;
  memcpy(&p[4], &s->t_us, 8);
  memcpy(&p[12], s->acc, 12);
  memcpy(&p[24], s->gyr, 12);
  memcpy(&p[36], &s->temp_c, 4);
  memcpy(&p[40], s->att, 12);
  return finish_packet(out, IMU_STREAM_TYPE_IMU6, IMU_STREAM_IMU6_PAYLOAD);
}

uint32_t imu_stream_encode_status(uint8_t *out, const imu_stream_stats_t *st) {
  uint8_t *p = &out[4];
  uint16_t proto = IMU_STREAM_PROTO_VERSION;
  memcpy(&p[0], &st->produced, 4);
  memcpy(&p[4], &st->ring_overflow, 4);
  memcpy(&p[8], &st->usb_short_writes, 4);
  memcpy(&p[12], &st->rate_hz, 2);
  memcpy(&p[14], &proto, 2);
  return finish_packet(out, IMU_STREAM_TYPE_STATUS, IMU_STREAM_STATUS_PAYLOAD);
}

#ifndef IMU_STREAM_HOST_TEST
/* ========================================================================== */
/* ChibiOS runtime                                                            */
/* ========================================================================== */

#include "ch.h"
#include "hal.h"
#include "usbcfg.h"

#define RING_SIZE        128U            /* power of two */
#define TX_BATCH_MAX     16U             /* packets per USB write */
#define CLIP_SQ_M_S2     (147.0f * 147.0f) /* 15 g: MPU-6000 range is +-16 g */

/* ---- Producer state (FastSensorThread only) ---- */
static volatile uint16_t decim = 0U;     /* samples per output, 0 = off (written by CLI) */
static uint16_t  cur_decim = 0U;
static float     acc_sum[3], gyr_sum[3], temp_sum;
static uint16_t  n_sum = 0U;
static uint64_t  t_first64 = 0U;
static uint8_t   flags_and = 0xFFU, flags_or = 0U;
static float     att_mid[3];
static bool      att_mid_valid = false;
static uint32_t  last_t32 = 0U;
static uint64_t  t_hi = 0U;

/* ---- SPSC ring ---- */
static imu_stream_sample_t ring[RING_SIZE];
static volatile uint32_t   ring_head = 0U;   /* written by producer */
static volatile uint32_t   ring_tail = 0U;   /* written by consumer */

/* ---- Shared stats / control ---- */
static volatile uint32_t   st_produced = 0U, st_overflow = 0U, st_short = 0U;
static volatile systime_t  last_keepalive = 0;

static THD_WORKING_AREA(waImuStream, 1024);

static uint64_t extend_time(uint32_t t32) {
  if (t32 < last_t32) {
    t_hi += 0x100000000ULL;   /* 32-bit DWT microsecond counter wrapped (~71.6 min) */
  }
  last_t32 = t32;
  return t_hi | (uint64_t)t32;
}

void imu_stream_push(uint32_t t_us32, const float acc_frd[3], const float gyr_frd[3],
                     float temp_c, bool healthy, bool gyro_calibrated, const float att_rpy[3]) {
  uint64_t t64 = extend_time(t_us32);
  uint16_t d = decim;
  if (d == 0U) {
    cur_decim = 0U;
    n_sum = 0U;
    return;
  }
  if (d != cur_decim) {          /* rate changed: restart the averaging window */
    cur_decim = d;
    n_sum = 0U;
  }
  if (n_sum == 0U) {
    acc_sum[0] = acc_sum[1] = acc_sum[2] = 0.0f;
    gyr_sum[0] = gyr_sum[1] = gyr_sum[2] = 0.0f;
    temp_sum = 0.0f;
    t_first64 = t64;
    flags_and = 0xFFU;
    flags_or = 0U;
  }
  for (int i = 0; i < 3; i++) {
    acc_sum[i] += acc_frd[i];
    gyr_sum[i] += gyr_frd[i];
  }
  temp_sum += temp_c;
  uint8_t f = (uint8_t)((healthy ? 0x01U : 0U) | (gyro_calibrated ? 0x02U : 0U));
  float a2 = acc_frd[0] * acc_frd[0] + acc_frd[1] * acc_frd[1] + acc_frd[2] * acc_frd[2];
  flags_and &= f;                               /* healthy/calibrated only if ALL samples are */
  flags_or  |= (a2 > CLIP_SQ_M_S2) ? 0x04U : 0U; /* clipping if ANY sample is */
  n_sum++;
  if (n_sum == (uint16_t)((cur_decim + 1U) / 2U)) {   /* middle sample of the window */
    att_mid_valid = (att_rpy != NULL);
    if (att_mid_valid) {
      att_mid[0] = att_rpy[0];
      att_mid[1] = att_rpy[1];
      att_mid[2] = att_rpy[2];
    }
  }

  if (n_sum >= cur_decim) {
    uint32_t head = ring_head;
    if ((head - ring_tail) >= RING_SIZE) {
      st_overflow++;             /* consumer behind: drop this sample, keep the older ones */
    } else {
      imu_stream_sample_t *s = &ring[head & (RING_SIZE - 1U)];
      float inv = 1.0f / (float)n_sum;
      for (int i = 0; i < 3; i++) {
        s->acc[i] = acc_sum[i] * inv;
        s->gyr[i] = gyr_sum[i] * inv;
      }
      s->temp_c = temp_sum * inv;
      s->t_us = t_first64 + (t64 - t_first64) / 2U;   /* centre of the averaging window */
      s->n_avg = (uint8_t)(n_sum > 255U ? 255U : n_sum);
      s->flags = (uint8_t)((flags_and & 0x03U) | flags_or | (att_mid_valid ? 0x08U : 0U));
      for (int i = 0; i < 3; i++) {
        s->att[i] = att_mid_valid ? att_mid[i] : __builtin_nanf("");
      }
      __atomic_thread_fence(__ATOMIC_RELEASE);
      ring_head = head + 1U;
      st_produced++;
    }
    n_sum = 0U;
  }
}

bool imu_stream_set_rate(uint16_t hz) {
  uint16_t d;
  switch (hz) {
    case 0U:    d = 0U;  break;
    case 100U:  d = 10U; break;
    case 200U:  d = 5U;  break;
    case 250U:  d = 4U;  break;
    case 500U:  d = 2U;  break;
    case 1000U: d = 1U;  break;
    default:    return false;
  }
  last_keepalive = chVTGetSystemTimeX();
  decim = d;
  return true;
}

bool imu_stream_is_active(void) {
  return decim != 0U;
}

void imu_stream_get_stats(imu_stream_stats_t *out) {
  if (out == NULL) return;
  out->produced = st_produced;
  out->ring_overflow = st_overflow;
  out->usb_short_writes = st_short;
  uint16_t d = decim;
  out->rate_hz = (d == 0U) ? 0U : (uint16_t)(1000U / d);
}

static bool usb_ready(void) {
  return SDU1.config != NULL && SDU1.config->usbp != NULL &&
         SDU1.config->usbp->state == USB_ACTIVE;
}

static THD_FUNCTION(ImuStreamThread, arg) {
  (void)arg;
  chRegSetThreadName("imu_stream");
  static uint8_t txbuf[TX_BATCH_MAX * (6U + IMU_STREAM_IMU6_PAYLOAD) + 32U];
  uint16_t seq = 0U;
  systime_t last_status = chVTGetSystemTimeX();

  while (true) {
    chThdSleepMilliseconds(2);

    /* Host keep-alive: stop streaming if the Jetson stopped asking for it */
    if (decim != 0U &&
        chTimeDiffX(last_keepalive, chVTGetSystemTimeX()) > TIME_MS2I(IMU_STREAM_KEEPALIVE_MS)) {
      decim = 0U;
    }

    bool ready = usb_ready();
    uint32_t len = 0U;
    uint32_t n = 0U;
    while (ring_tail != ring_head && n < TX_BATCH_MAX) {
      __atomic_thread_fence(__ATOMIC_ACQUIRE);
      imu_stream_sample_t s = ring[ring_tail & (RING_SIZE - 1U)];
      ring_tail = ring_tail + 1U;
      if (ready) {
        len += imu_stream_encode_imu6(&txbuf[len], seq, &s);
      }
      seq++;                        /* gaps in seq tell the host how many samples it missed */
      n++;
    }

    if (decim != 0U && chTimeDiffX(last_status, chVTGetSystemTimeX()) >= TIME_MS2I(1000)) {
      last_status = chVTGetSystemTimeX();
      if (ready) {
        imu_stream_stats_t st;
        imu_stream_get_stats(&st);
        len += imu_stream_encode_status(&txbuf[len], &st);
      }
    }

    if (len > 0U) {
      size_t w = chnWriteTimeout(&SDU1, txbuf, len, TIME_MS2I(5));
      if (w < len) {
        st_short++;                 /* host not reading fast enough / unplugged */
      }
    }
  }
}

void imu_stream_init(void) {
  chThdCreateStatic(waImuStream, sizeof(waImuStream), NORMALPRIO + 1, ImuStreamThread, NULL);
}

#endif /* IMU_STREAM_HOST_TEST */
