/**
 * @file    logger.h
 * @brief   High-Speed Blackbox Flight Logger on MicroSD for Pixhawk 2.4.8.
 * @details Implements asynchronous, non-blocking flight telemetry logging
 *          using a 16KB Lock-free Ring Buffer FIFO and a 50Hz consumer thread.
 *
 * Characteristics:
 * - Buffer: 16,384 bytes (16 KB) Circular Ring Buffer
 * - Concurrency: Lock-free SPSC / Interrupt-safe MPSC via atomic critical sections
 * - Producer Latency: < 0.5 µs (Non-blocking, drops packet if buffer full)
 * - Consumer: Autonomous 50 Hz LoggerThread (LOWPRIO + 1)
 * - Storage: MicroSD Card via FatFS R0.13c over SDIO 4-bit DMA (24 MHz)
 * - File Format: Compact 60-byte binary packets with XOR checksum & sync marker
 */

#ifndef LOGGER_H
#define LOGGER_H

#include "ch.h"
#include "hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOGGER_RING_BUF_SIZE    16384U  /* 16 KB Ring Buffer */
#define LOGGER_RING_BUF_MASK    (LOGGER_RING_BUF_SIZE - 1U)

#define LOG_PACKET_MAGIC0       0xBBU   /* 'B' for BlackBox */
#define LOG_PACKET_MAGIC1       0x58U   /* 'X' for BlackboX */

#define LOG_TYPE_SENSOR         0x01U   /* IMU + Baro + Mag snapshot */
#define LOG_TYPE_EVENT          0x02U   /* System text event string */
#define LOG_TYPE_FAST_IMU       0x03U   /* 1000Hz Dual Raw & Filtered Gyro for FFT analysis */

/**
 * @brief   Header at the start of each .BIN log file (256 bytes).
 */
typedef struct __attribute__((packed)) {
  char      magic[8];           /* "PX4_BBOX" */
  uint16_t  version;            /* 1 */
  uint16_t  header_size;        /* 256 */
  uint32_t  boot_count;         /* Persistent boot counter from FRAM */
  uint32_t  start_time_us;      /* System timestamp at log creation (µs) */
  char      board_name[32];     /* "Pixhawk 2.4.8 (STM32F427)" */
  char      firmware[32];       /* "ChibiOS-Flight 1.0" */
  uint8_t   reserved[172];      /* Alignment padding to 256 bytes */
} log_file_header_t;

/**
 * @brief   Compact 60-byte High-Speed Sensor Telemetry Packet.
 */
typedef struct __attribute__((packed)) {
  uint8_t   magic[2];           /* 0xBB, 0x58 */
  uint8_t   type;               /* LOG_TYPE_SENSOR (0x01) */
  uint8_t   length;             /* Size of payload (56 bytes) */
  uint32_t  timestamp_us;       /* Hardware timestamp in microseconds (hrt_micros) */
  float     accel[3];           /* Accelerometer X, Y, Z [m/s^2] */
  float     gyro[3];            /* Gyroscope X, Y, Z [rad/s] */
  float     mag[3];             /* Magnetometer X, Y, Z [Gauss] */
  float     pressure;           /* Barometric pressure [hPa] */
  float     altitude;           /* Barometric altitude [m] */
  float     temperature;        /* Sensor temperature [°C] */
  uint16_t  loop_rate_hz;       /* Instantaneous IMU sampling rate */
  uint16_t  dropped_count;      /* Dropped packet counter */
  uint8_t   reserved;           /* Reserved / Alignment */
  uint8_t   checksum;           /* XOR checksum of payload */
} log_sensor_packet_t;

/**
 * @brief   Compact 36-byte High-Rate 1000Hz Dual Raw & Filtered Gyro Packet for FFT analysis.
 */
typedef struct __attribute__((packed)) {
  uint8_t   magic[2];           /* 0xBB, 0x58 */
  uint8_t   type;               /* LOG_TYPE_FAST_IMU (0x03) */
  uint8_t   length;             /* Size of payload (32 bytes) */
  uint32_t  timestamp_us;       /* Hardware timestamp in microseconds */
  float     gyro_raw[3];        /* Unfiltered raw gyro [rad/s] */
  float     gyro_filtered[3];   /* Post-PT1/Notch filtered gyro [rad/s] */
  uint8_t   checksum;           /* XOR checksum of payload */
} log_fast_imu_packet_t;

/**
 * @brief   Blackbox Text/Event Packet (72 bytes).
 */
typedef struct __attribute__((packed)) {
  uint8_t   magic[2];           /* 0xBB, 0x58 */
  uint8_t   type;               /* LOG_TYPE_EVENT (0x02) */
  uint8_t   length;             /* Text length */
  uint32_t  timestamp_us;       /* Timestamp (µs) */
  char      text[63];           /* Null-terminated event string */
  uint8_t   checksum;           /* XOR checksum of payload */
} log_event_packet_t;

/**
 * @brief   Real-time Logging Diagnostics & Statistics.
 */
typedef struct {
  bool      is_logging;         /* True if currently logging to file */
  uint32_t  file_number;        /* Current file sequence number (e.g. 1 for LOG0001) */
  char      file_path[32];      /* Path on SD card (e.g. "/LOGS/LOG0001.BIN") */
  uint32_t  bytes_written;      /* Total bytes successfully written to SD card */
  uint32_t  packets_written;    /* Total packets successfully logged */
  uint32_t  dropped_packets;    /* Total packets dropped due to buffer full */
  uint32_t  dropped_bytes;      /* Total bytes dropped */
  uint32_t  write_errors;       /* Total disk I/O errors encountered */
  uint16_t  buffer_used_bytes;  /* Current bytes occupied in Ring Buffer */
  uint8_t   buffer_used_pct;    /* Buffer utilization percentage (0 - 100%) */
} logger_stats_t;

/**
 * @brief   Initializes the Blackbox Logger, scans /LOGS/ and creates the next .BIN file.
 * @return  true on successful initialization and file creation, false otherwise.
 */
bool logger_init(void);

/**
 * @brief   Starts the autonomous 50 Hz LoggerThread.
 */
void logger_start_thread(void);

/**
 * @brief   Pushes a 60-byte sensor packet into the 16KB Ring Buffer.
 * @details Thread-safe, non-blocking (< 0.5 µs execution time).
 *          If the buffer is full, the packet is safely dropped and tracked.
 * @return  true if queued, false if buffer full or not logging.
 */
bool logger_log_sensor(const log_sensor_packet_t *pkt);

/**
 * @brief   Pushes a 36-byte high-rate fast IMU packet (Raw + Filtered Gyro) into Ring Buffer.
 * @details Non-blocking execution time < 0.4 µs. Drops safely if buffer full.
 * @return  true if queued, false if buffer full or not logging.
 */
bool logger_log_fast_imu(const log_fast_imu_packet_t *pkt);

/**
 * @brief   Pushes an event string into the log.
 * @param[in] event_str  Null-terminated descriptive text.
 * @return  true if queued, false if buffer full.
 */
bool logger_log_event(const char *event_str);

/**
 * @brief   Flushes all pending Ring Buffer data to the SD card and syncs FAT table.
 */
void logger_flush(void);

/**
 * @brief   Stops logging and safely closes the active log file.
 */
void logger_stop(void);

/**
 * @brief   Check if logger is currently active and recording.
 */
bool logger_is_active(void);

/**
 * @brief   Retrieves an atomic snapshot of logger statistics.
 */
void logger_get_stats(logger_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* LOGGER_H */
