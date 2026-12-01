/**
 * @file    imu_stream.h
 * @brief   Binary 6-axis IMU stream over the Pixhawk micro-USB port (USB CDC / SDU1)
 *          for a companion computer (Jetson) that replaces an Xsens MTi.
 *
 * Data path:
 *   MPU-6000 @ 1 kHz (DRDY EXTI, DWT timestamp)
 *     -> imu_stream_push()  [FastSensorThread, HIGHPRIO, lock-free, ~0.3 us]
 *     -> box-car average of N samples (anti-alias decimation 1000 Hz -> rate)
 *     -> SPSC ring (128 samples)
 *     -> ImuStreamThread -> packets -> SDU1 (micro-USB)
 *
 * Frame / units (identical to what Mahony AHRS & the flight controller use):
 *   body FRD (x forward, y right, z down), accel = specific force [m/s^2]
 *   (level & still -> az ~ -9.81), gyro [rad/s], calibrated (CAL_ACC0_*, CAL_GYRO0_*).
 *   The Jetson driver converts FRD -> FLU (Xsens / ROS REP-103) before publishing.
 *
 * Wire format (little-endian), one packet:
 *   [0]  0xA5  [1] 0x5A          sync
 *   [2]  type                    0x01 = IMU6, 0x02 = STATUS
 *   [3]  payload length N
 *   [4 .. 4+N-1] payload
 *   [4+N .. 5+N] CRC16-CCITT (init 0xFFFF, poly 0x1021) over bytes [2 .. 3+N]
 *
 * IMU6 payload (N = 52, protocol v2):
 *   u16 seq | u8 flags | u8 n_avg | u64 t_us | f32 ax ay az | f32 gx gy gz | f32 temp_c
 *   | f32 roll pitch yaw
 *   t_us = device time (us since boot, DWT/DRDY) at the CENTRE of the averaging window.
 *   roll/pitch/yaw = Mahony AHRS attitude [rad], body FRD w.r.t. NED (yaw from magnetometer),
 *   taken from the middle sample of the window (angles are not averaged: yaw wraps at +-pi).
 *   NaN when the AHRS is not converged (flags bit3 = 0).
 *   flags: bit0 IMU healthy, bit1 gyro calibrated, bit2 accel near clipping (|a| > 15 g),
 *          bit3 attitude valid
 *
 * STATUS payload (N = 16), 1 Hz:
 *   u32 produced | u32 ring_overflow | u32 usb_short_writes | u16 rate_hz | u16 fw_proto
 *
 * Control (USB CLI, text):  `imu_stream <hz>`   hz in {0 (off), 100, 200, 250, 500, 1000}
 * The host must repeat the command at least every IMU_STREAM_KEEPALIVE_MS, otherwise
 * streaming stops by itself so the port returns to the normal ASCII telemetry / GCS use.
 */

#ifndef IMU_STREAM_H
#define IMU_STREAM_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_STREAM_SYNC0            0xA5U
#define IMU_STREAM_SYNC1            0x5AU
#define IMU_STREAM_TYPE_IMU6        0x01U
#define IMU_STREAM_TYPE_STATUS      0x02U
#define IMU_STREAM_IMU6_PAYLOAD     52U
#define IMU_STREAM_STATUS_PAYLOAD   16U
#define IMU_STREAM_PROTO_VERSION    2U
#define IMU_STREAM_KEEPALIVE_MS     5000U

/** One averaged IMU sample (body FRD, SI units). */
typedef struct {
  uint64_t t_us;
  float    acc[3];
  float    gyr[3];
  float    temp_c;
  float    att[3];      /**< roll, pitch, yaw [rad] FRD->NED (NaN if invalid) */
  uint8_t  n_avg;
  uint8_t  flags;
} imu_stream_sample_t;

typedef struct {
  uint32_t produced;          /**< averaged samples produced */
  uint32_t ring_overflow;     /**< samples lost because the USB thread fell behind */
  uint32_t usb_short_writes;  /**< USB writes that timed out (host not reading) */
  uint16_t rate_hz;           /**< current output rate, 0 = off */
} imu_stream_stats_t;

/** Starts the USB writer thread (call once after sduStart). */
void imu_stream_init(void);

/** 1 kHz producer hook, called from the IMU thread for every valid sample. */
void imu_stream_push(uint32_t t_us32, const float acc_frd[3], const float gyr_frd[3],
                     float temp_c, bool healthy, bool gyro_calibrated,
                     const float att_rpy[3] /* NULL if AHRS not valid */);

/** Sets output rate (0 = off) and refreshes the host keep-alive. Returns false if invalid. */
bool imu_stream_set_rate(uint16_t hz);

/** True while binary streaming is active (main loop then mutes ASCII telemetry). */
bool imu_stream_is_active(void);

void imu_stream_get_stats(imu_stream_stats_t *out);

/* --- Pure helpers (host-testable, no ChibiOS dependency) --- */
uint16_t imu_stream_crc16(const uint8_t *data, uint32_t len);
/** Encodes an IMU6 packet into out (>= 58 bytes). Returns packet length. */
uint32_t imu_stream_encode_imu6(uint8_t *out, uint16_t seq, const imu_stream_sample_t *s);
/** Encodes a STATUS packet into out (>= 22 bytes). Returns packet length. */
uint32_t imu_stream_encode_status(uint8_t *out, const imu_stream_stats_t *st);

#ifdef __cplusplus
}
#endif

#endif /* IMU_STREAM_H */
