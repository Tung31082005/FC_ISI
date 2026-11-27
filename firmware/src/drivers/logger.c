/**
 * @file    logger.c
 * @brief   High-Speed Blackbox Flight Logger implementation.
 */

#include "logger.h"
#include "sdcard.h"
#include "param_mgr.h"
#include "hrt.h"
#include "chprintf.h"
#include <string.h>

/* Ring Buffer Definition */
static uint8_t ring_buf[LOGGER_RING_BUF_SIZE] __attribute__((aligned(4)));
static volatile uint32_t ring_head = 0;
static volatile uint32_t ring_tail = 0;

/* Static buffers to prevent stack exhaustion */
static FIL              log_file;
static volatile bool    file_is_open = false;
static volatile bool    flush_requested = false;
static logger_stats_t   stats;
static thread_t         *logger_tp = NULL;
static FILINFO          scan_fno;
static log_file_header_t log_hdr;

/* Working area for 50 Hz LoggerThread (4 KB stack for safe FatFS operations) */
static THD_WORKING_AREA(waLoggerThread, 4096);

/**
 * @brief   XOR Checksum calculation.
 */
static uint8_t calc_xor_checksum(const uint8_t *data, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) {
    cs ^= data[i];
  }
  return cs;
}

/**
 * @brief   Internal low-level push to ring buffer.
 *          Thread-safe and interrupt-safe via ChibiOS kernel lock.
 */
static bool ring_push(const void *data, size_t len) {
  if (data == NULL || len == 0 || len > LOGGER_RING_BUF_SIZE) {
    return false;
  }

  chSysLock();
  uint32_t occupied = ring_head - ring_tail;
  uint32_t free_space = LOGGER_RING_BUF_SIZE - occupied;

  if (len > free_space) {
    stats.dropped_packets++;
    stats.dropped_bytes += len;
    chSysUnlock();
    return false; /* Non-blocking drop on buffer full */
  }

  uint32_t head_idx = ring_head & LOGGER_RING_BUF_MASK;
  uint32_t to_end = LOGGER_RING_BUF_SIZE - head_idx;

  if (len <= to_end) {
    memcpy(&ring_buf[head_idx], data, len);
  } else {
    memcpy(&ring_buf[head_idx], data, to_end);
    memcpy(&ring_buf[0], (const uint8_t *)data + to_end, len - to_end);
  }

  ring_head += len;
  chSysUnlock();

  return true;
}

/**
 * @brief   Finds the next available log file sequence number using bounded stat probes.
 *          Deterministic, failsafe, and avoids directory iterator stack bloat.
 */
static uint16_t get_next_log_index(void) {
  char test_path[32];

  for (uint16_t i = 1; i <= 9999; i++) {
    chsnprintf(test_path, sizeof(test_path), "/LOGS/LOG%04u.BIN", (unsigned int)i);
    FRESULT fr = f_stat(test_path, &scan_fno);
    if (fr == FR_NO_FILE || fr == FR_NO_PATH) {
      return i; /* Found first unused slot! */
    }
  }

  return 1;
}

/**
 * @brief   Autonomous 50 Hz Logger Consumer Thread.
 *          Drains the 16KB Ring Buffer and executes batch multi-sector writes.
 */
static THD_FUNCTION(LoggerThread, arg) {
  (void)arg;
  chRegSetThreadName("logger_50hz");

  uint32_t sync_timer = 0;
  uint32_t last_sync_bytes = 0;

  while (!chThdShouldTerminateX()) {
    chThdSleepMilliseconds(20); /* 50 Hz consumer cycle */

    if (!stats.is_logging || !file_is_open || !sdcard_is_mounted()) {
      continue;
    }

    uint32_t head = ring_head;
    uint32_t tail = ring_tail;
    uint32_t available = head - tail;

    if (available == 0) {
      if (flush_requested) {
        f_sync(&log_file);
        sync_timer = 0;
        last_sync_bytes = stats.bytes_written;
        flush_requested = false;
      }
      continue;
    }

    /* Batch write up to 2048 bytes per cycle */
    uint32_t batch_size = available;
    if (batch_size > 2048) {
      batch_size = 2048;
    }

    uint32_t tail_idx = tail & LOGGER_RING_BUF_MASK;
    uint32_t to_end = LOGGER_RING_BUF_SIZE - tail_idx;
    UINT bw = 0;

    if (batch_size <= to_end) {
      FRESULT fr = f_write(&log_file, &ring_buf[tail_idx], batch_size, &bw);
      if (fr == FR_OK && bw > 0) {
        ring_tail += bw;
        stats.bytes_written += bw;
      } else if (fr != FR_OK) {
        stats.write_errors++;
        if (stats.write_errors >= 10) {
          ring_tail = ring_head; /* Purge ring buffer to prevent unbounded stalls on failing card */
        }
      }
    } else {
      /* Wrap-around: two sequential writes */
      UINT bw1 = 0, bw2 = 0;
      FRESULT fr1 = f_write(&log_file, &ring_buf[tail_idx], to_end, &bw1);
      if (fr1 == FR_OK && bw1 == to_end) {
        ring_tail += bw1;
        stats.bytes_written += bw1;

        uint32_t part2 = batch_size - to_end;
        FRESULT fr2 = f_write(&log_file, &ring_buf[0], part2, &bw2);
        if (fr2 == FR_OK && bw2 > 0) {
          ring_tail += bw2;
          stats.bytes_written += bw2;
        } else if (fr2 != FR_OK) {
          stats.write_errors++;
        }
      } else {
        stats.write_errors++;
      }
    }

    /* Periodic FAT table sync: every 1.0 second (50 cycles) or every 4KB written, or on explicit flush request */
    sync_timer++;
    if (flush_requested || sync_timer >= 50 || (stats.bytes_written - last_sync_bytes) >= 4096) {
      f_sync(&log_file);
      sync_timer = 0;
      last_sync_bytes = stats.bytes_written;
      flush_requested = false;
    }

    /* Safety fallback: if too many consecutive errors, halt logger */
    if (stats.write_errors >= 10) {
      stats.is_logging = false;
      f_close(&log_file);
      file_is_open = false;
    }
  }

  /* Thread terminating: flush and close file */
  if (file_is_open) {
    f_sync(&log_file);
    f_close(&log_file);
    file_is_open = false;
  }
}

bool logger_init(void) {
  memset(&stats, 0, sizeof(stats));
  ring_head = 0;
  ring_tail = 0;

  if (!sdcard_is_mounted()) {
    stats.is_logging = false;
    return false;
  }

  /* Step 1: Ensure /LOGS directory exists */
  FRESULT fr = f_mkdir("/LOGS");
  if (fr != FR_OK && fr != FR_EXIST) {
    stats.is_logging = false;
    return false;
  }

  /* Step 2: Determine next log file sequence number */
  uint16_t next_idx = get_next_log_index();
  stats.file_number = next_idx;
  chsnprintf(stats.file_path, sizeof(stats.file_path), "/LOGS/LOG%04u.BIN", (unsigned int)next_idx);

  /* Step 3: Create and open new log file */
  fr = f_open(&log_file, stats.file_path, FA_CREATE_ALWAYS | FA_WRITE);
  if (fr != FR_OK) {
    stats.is_logging = false;
    return false;
  }
  file_is_open = true;

  /* Step 4: Write standard 256-byte File Header using static buffer */
  memset(&log_hdr, 0, sizeof(log_hdr));
  memcpy(log_hdr.magic, "PX4_BBOX", 8);
  log_hdr.version = 1;
  log_hdr.header_size = sizeof(log_file_header_t);
  log_hdr.boot_count = param_mgr_is_healthy() ? param_mgr_get_boot_count() : 0;
  log_hdr.start_time_us = (uint32_t)hrt_micros();
  strncpy(log_hdr.board_name, "Pixhawk 2.4.8 (STM32F427)", sizeof(log_hdr.board_name));
  strncpy(log_hdr.firmware, "ChibiOS-Flight 1.0", sizeof(log_hdr.firmware));

  UINT bw;
  fr = f_write(&log_file, &log_hdr, sizeof(log_hdr), &bw);
  if (fr != FR_OK || bw != sizeof(log_hdr)) {
    f_close(&log_file);
    file_is_open = false;
    stats.is_logging = false;
    return false;
  }

  f_sync(&log_file);
  stats.bytes_written = bw;
  stats.is_logging = true;

  return true;
}

void logger_start_thread(void) {
  if (logger_tp == NULL) {
    logger_tp = chThdCreateStatic(waLoggerThread, sizeof(waLoggerThread),
                                  LOWPRIO + 1, LoggerThread, NULL);
  }
}

bool logger_log_sensor(const log_sensor_packet_t *pkt) {
  if (!stats.is_logging || pkt == NULL) {
    return false;
  }

  /* Make a mutable copy to populate checksum */
  log_sensor_packet_t p = *pkt;
  p.magic[0] = LOG_PACKET_MAGIC0;
  p.magic[1] = LOG_PACKET_MAGIC1;
  p.type = LOG_TYPE_SENSOR;
  p.length = sizeof(log_sensor_packet_t) - 4; /* Exclude sync, type, length */
  p.dropped_count = (uint16_t)stats.dropped_packets;

  /* Checksum excludes magic[2], type, length, and checksum itself */
  p.checksum = calc_xor_checksum((const uint8_t *)&p.timestamp_us,
                                  sizeof(log_sensor_packet_t) - 5);

  bool ok = ring_push(&p, sizeof(log_sensor_packet_t));
  if (ok) {
    stats.packets_written++;
  }
  return ok;
}

bool logger_log_fast_imu(const log_fast_imu_packet_t *pkt) {
  if (!stats.is_logging || pkt == NULL) {
    return false;
  }

  /* Make a mutable copy to populate header & checksum */
  log_fast_imu_packet_t p = *pkt;
  p.magic[0] = LOG_PACKET_MAGIC0;
  p.magic[1] = LOG_PACKET_MAGIC1;
  p.type = LOG_TYPE_FAST_IMU;
  p.length = sizeof(log_fast_imu_packet_t) - 4; /* Exclude sync, type, length */

  /* Checksum excludes magic[2], type, length, and checksum itself */
  p.checksum = calc_xor_checksum((const uint8_t *)&p.timestamp_us,
                                  sizeof(log_fast_imu_packet_t) - 5);

  bool ok = ring_push(&p, sizeof(log_fast_imu_packet_t));
  if (ok) {
    stats.packets_written++;
  }
  return ok;
}

bool logger_log_event(const char *event_str) {
  if (!stats.is_logging || event_str == NULL) {
    return false;
  }

  log_event_packet_t evt;
  memset(&evt, 0, sizeof(evt));
  evt.magic[0] = LOG_PACKET_MAGIC0;
  evt.magic[1] = LOG_PACKET_MAGIC1;
  evt.type = LOG_TYPE_EVENT;
  evt.timestamp_us = (uint32_t)hrt_micros();
  strncpy(evt.text, event_str, sizeof(evt.text) - 1);
  evt.length = (uint8_t)strlen(evt.text);

  evt.checksum = calc_xor_checksum((const uint8_t *)&evt.timestamp_us,
                                   sizeof(log_event_packet_t) - 5);

  return ring_push(&evt, sizeof(log_event_packet_t));
}

void logger_flush(void) {
  if (!file_is_open || !sdcard_is_mounted()) {
    return;
  }
  /* Signal LoggerThread (sole owner of FIL log_file) to execute f_sync safely */
  flush_requested = true;
  for (int i = 0; i < 40 && flush_requested && file_is_open; i++) {
    chThdSleepMilliseconds(5);
  }
}

void logger_stop(void) {
  if (file_is_open) {
    stats.is_logging = false;
    f_sync(&log_file);
    f_close(&log_file);
    file_is_open = false;
  }
}

bool logger_is_active(void) {
  return stats.is_logging;
}

void logger_get_stats(logger_stats_t *out_stats) {
  if (out_stats == NULL) {
    return;
  }

  *out_stats = stats;
  uint32_t occupied = ring_head - ring_tail;
  out_stats->buffer_used_bytes = (uint16_t)occupied;
  out_stats->buffer_used_pct = (uint8_t)((occupied * 100U) / LOGGER_RING_BUF_SIZE);
}
