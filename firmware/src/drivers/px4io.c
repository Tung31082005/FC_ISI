/**
 * @file    px4io.c
 * @brief   PX4IO Coprocessor (STM32F100) Serial Protocol Driver Implementation.
 *          Communicates with PX4IO over USART6 (SD6) at 1,500,000 bps.
 *          Features dedicated 50Hz ChibiOS thread for MAIN OUT PWM and RC input.
 */

#include "px4io.h"
#include "board.h"
#include <string.h>

/*
 * Static CRC-8 lookup table (Polynomial 0x07, Dallas/Maxim compatible)
 */
static const uint8_t crc8_table[256] = {
    0x00, 0x07, 0x0e, 0x09, 0x1c, 0x1b, 0x12, 0x15, 0x38, 0x3f, 0x36, 0x31,
    0x24, 0x23, 0x2a, 0x2d, 0x70, 0x77, 0x7e, 0x79, 0x6c, 0x6b, 0x62, 0x65,
    0x48, 0x4f, 0x46, 0x41, 0x54, 0x53, 0x5a, 0x5d, 0xe0, 0xe7, 0xee, 0xe9,
    0xfc, 0xfb, 0xf2, 0xf5, 0xd8, 0xdf, 0xd6, 0xd1, 0xc4, 0xc3, 0xca, 0xcd,
    0x90, 0x97, 0x9e, 0x99, 0x8c, 0x8b, 0x82, 0x85, 0xa8, 0xaf, 0xa6, 0xa1,
    0xb4, 0xb3, 0xba, 0xbd, 0xc7, 0xc0, 0xc9, 0xce, 0xdb, 0xdc, 0xd5, 0xd2,
    0xff, 0xf8, 0xf1, 0xf6, 0xe3, 0xe4, 0xed, 0xea, 0xb7, 0xb0, 0xb9, 0xbe,
    0xab, 0xac, 0xa5, 0xa2, 0x8f, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9d, 0x9a,
    0x27, 0x20, 0x29, 0x2e, 0x3b, 0x3c, 0x35, 0x32, 0x1f, 0x18, 0x11, 0x16,
    0x03, 0x04, 0x0d, 0x0a, 0x57, 0x50, 0x59, 0x5e, 0x4b, 0x4c, 0x45, 0x42,
    0x6f, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7d, 0x7a, 0x89, 0x8e, 0x87, 0x80,
    0x95, 0x92, 0x9b, 0x9c, 0xb1, 0xb6, 0xbf, 0xb8, 0xad, 0xaa, 0xa3, 0xa4,
    0xf9, 0xfe, 0xf7, 0xf0, 0xe5, 0xe2, 0xeb, 0xec, 0xc1, 0xc6, 0xcf, 0xc8,
    0xdd, 0xda, 0xd3, 0xd4, 0x69, 0x6e, 0x67, 0x60, 0x75, 0x72, 0x7b, 0x7c,
    0x51, 0x56, 0x5f, 0x58, 0x4d, 0x4a, 0x43, 0x44, 0x19, 0x1e, 0x17, 0x10,
    0x05, 0x02, 0x0b, 0x0c, 0x21, 0x26, 0x2f, 0x28, 0x3d, 0x3a, 0x33, 0x34,
    0x4e, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5c, 0x5b, 0x76, 0x71, 0x78, 0x7f,
    0x6a, 0x6d, 0x64, 0x63, 0x3e, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2c, 0x2b,
    0x06, 0x01, 0x08, 0x0f, 0x1a, 0x1d, 0x14, 0x13, 0xae, 0xa9, 0xa0, 0xa7,
    0xb2, 0xb5, 0xbc, 0xbb, 0x96, 0x91, 0x98, 0x9f, 0x8a, 0x8d, 0x84, 0x83,
    0xde, 0xd9, 0xd0, 0xd7, 0xc2, 0xc5, 0xcc, 0xcb, 0xe6, 0xe1, 0xe8, 0xef,
    0xfa, 0xfd, 0xf4, 0xf3
};

static uint8_t calc_crc8(const uint8_t *p, uint8_t len) {
  uint16_t crc = 0;
  while (len--) {
    uint16_t i = (crc ^ *p++) & 0xFF;
    crc = (crc8_table[i] ^ (crc << 8)) & 0xFF;
  }
  return (uint8_t)(crc & 0xFF);
}

/*
 * Serial Configuration for USART6 (1.5 Mbps, 8N1)
 */
static const SerialConfig px4io_serial_cfg = {
  .speed = 1500000,
  .cr1   = 0,
  .cr2   = USART_CR2_STOP1_BITS,
  .cr3   = 0
};

/*
 * Driver State & Mutexes
 */
static mutex_t io_mutex;
static mutex_t pwm_mutex;
static px4io_status_t io_status;
static uint16_t target_pwm[PX4IO_MAX_MAIN_CHANNELS];
static bool driver_initialized = false;
static bool is_armed = false;
static uint32_t io_sample_count = 0;
static uint32_t io_rate_hz = 0;

/*
 * Dedicated 50Hz Thread
 */
static THD_WORKING_AREA(waPX4IOThread, 1024);
static thread_t *px4io_thd = NULL;

/*
 * Low-level transaction: Drain RX queue
 */
static void drain_rx(void) {
  for (uint8_t i = 0; i < 64; i++) {
    if (chnGetTimeout(&SD6, TIME_IMMEDIATE) < Q_OK) {
      break;
    }
  }
}

/*
 * Low-level transaction: Execute register read/write
 */
static bool px4io_transaction(uint8_t code, uint8_t page, uint8_t offset,
                              uint8_t count, uint16_t *regs, bool is_write) {
  if (count > PX4IO_PKT_MAX_REGS) {
    return false;
  }

  px4io_packet_t pkt;
  memset(&pkt, 0, sizeof(pkt));

  pkt.code   = code;
  pkt.count  = count;
  pkt.page   = page;
  pkt.offset = offset;

  if (is_write && regs != NULL) {
    memcpy(pkt.regs, regs, count * sizeof(uint16_t));
  }

  /* Compute CRC on packet (with crc byte zeroed) */
  pkt.crc = 0;
  uint8_t tx_size = (uint8_t)(count * 2 + 4);
  pkt.crc = calc_crc8((const uint8_t *)&pkt, tx_size);

  chMtxLock(&io_mutex);

  /* Drain old unread bytes in buffer */
  drain_rx();

  /* Transmit packet */
  size_t written = chnWriteTimeout(&SD6, (const uint8_t *)&pkt, tx_size, TIME_MS2I(10));
  if (written != tx_size) {
    chMtxUnlock(&io_mutex);
    return false;
  }

  /* Read 4-byte response header */
  uint8_t rx_buf[sizeof(px4io_packet_t)];
  size_t bytes_read = 0;
  while (bytes_read < 4) {
    msg_t b = chnGetTimeout(&SD6, TIME_MS2I(5));
    if (b < Q_OK) {
      chMtxUnlock(&io_mutex);
      return false; /* Timeout */
    }
    rx_buf[bytes_read++] = (uint8_t)b;
  }

  uint8_t reply_count = rx_buf[0] & 0x3F;
  uint8_t reply_code  = (rx_buf[0] >> 6) & 0x03;
  uint8_t reply_crc   = rx_buf[1];

  if (reply_code != PX4IO_CODE_SUCCESS || reply_count > PX4IO_PKT_MAX_REGS) {
    chMtxUnlock(&io_mutex);
    return false;
  }

  /* Read the remaining payload (reply_count * 2 bytes) */
  size_t total_reply_len = reply_count * 2 + 4;
  while (bytes_read < total_reply_len) {
    msg_t b = chnGetTimeout(&SD6, TIME_MS2I(3));
    if (b < Q_OK) {
      chMtxUnlock(&io_mutex);
      return false; /* Timeout */
    }
    rx_buf[bytes_read++] = (uint8_t)b;
  }

  chMtxUnlock(&io_mutex);

  /* Verify CRC-8 on received packet */
  rx_buf[1] = 0; /* Clear CRC field for calculation */
  uint8_t expected_crc = calc_crc8(rx_buf, (uint8_t)total_reply_len);
  if (reply_crc != expected_crc) {
    return false;
  }

  /* Copy data back if caller requested read */
  if (!is_write && regs != NULL && reply_count > 0) {
    uint8_t copy_count = (reply_count < count) ? reply_count : count;
    memcpy(regs, &rx_buf[4], copy_count * sizeof(uint16_t));
  }

  return true;
}

bool px4io_read_registers(uint8_t page, uint8_t offset, uint8_t count, uint16_t *regs) {
  return px4io_transaction(PX4IO_CODE_READ, page, offset, count, regs, false);
}

bool px4io_write_registers(uint8_t page, uint8_t offset, uint8_t count, const uint16_t *regs) {
  return px4io_transaction(PX4IO_CODE_WRITE, page, offset, count, (uint16_t *)regs, true);
}

/*
 * Helper: Configure PX4IO hardware failsafe PWM (900 us on all MAIN 1-8)
 */
static void px4io_configure_failsafe(void) {
  uint16_t fs_pwm[PX4IO_MAX_MAIN_CHANNELS];
  for (uint8_t i = 0; i < PX4IO_MAX_MAIN_CHANNELS; i++) {
    fs_pwm[i] = PX4IO_PWM_DISARMED_US;
  }
  px4io_write_registers(PX4IO_PAGE_FAILSAFE_PWM, 0, PX4IO_MAX_MAIN_CHANNELS, fs_pwm);
}

/*
 * Helper: Read-Modify-Write PX4IO_P_SETUP_ARMING register
 */
static bool px4io_update_arming_bits(uint16_t set_bits, uint16_t clear_bits) {
  uint16_t arming = 0;
  if (!px4io_read_registers(PX4IO_PAGE_SETUP, PX4IO_P_SETUP_ARMING, 1, &arming)) {
    arming = 0; /* Fallback to safe baseline if read fails */
  }
  arming = (uint16_t)((arming | set_bits) & (uint16_t)(~clear_bits));
  return px4io_write_registers(PX4IO_PAGE_SETUP, PX4IO_P_SETUP_ARMING, 1, &arming);
}

/*
 * Force Safety State
 */
bool px4io_force_safety_off(void) {
  /* Unlock safety switch ONLY — never set FMU_ARMED here! */
  bool ok1 = px4io_update_arming_bits(PX4IO_ARMING_SAFETY_DISABLE_OFF,
                                      PX4IO_ARMING_SAFETY_DISABLE_ON);

  uint16_t magic = PX4IO_FORCE_SAFETY_MAGIC;
  bool ok2 = px4io_write_registers(PX4IO_PAGE_SETUP, PX4IO_P_SETUP_FORCE_SAFETY_OFF, 1, &magic);

  if (ok1 || ok2) {
    chSysLock();
    io_status.safety_off = true;
    chSysUnlock();
    return true;
  }
  return false;
}

bool px4io_force_safety_on(void) {
  bool ok1 = px4io_update_arming_bits(PX4IO_ARMING_SAFETY_DISABLE_ON,
                                      PX4IO_ARMING_SAFETY_DISABLE_OFF |
                                      PX4IO_ARMING_IO_ARM_OK |
                                      PX4IO_ARMING_FMU_ARMED);

  uint16_t magic = PX4IO_FORCE_SAFETY_MAGIC;
  bool ok2 = px4io_write_registers(PX4IO_PAGE_SETUP, PX4IO_P_SETUP_FORCE_SAFETY_ON, 1, &magic);

  if (ok1 || ok2) {
    chSysLock();
    io_status.safety_off = false;
    io_status.armed = false;
    is_armed = false;
    chSysUnlock();
    px4io_disarm_all();
    return true;
  }
  return false;
}

/*
 * Arming Control
 */
bool px4io_arm(void) {
  bool ok = px4io_update_arming_bits(PX4IO_ARMING_IO_ARM_OK | PX4IO_ARMING_FMU_ARMED, 0);
  if (ok) {
    chSysLock();
    is_armed = true;
    io_status.armed = true;
    chSysUnlock();
  }
  return ok;
}

bool px4io_disarm(void) {
  bool ok = px4io_update_arming_bits(0, PX4IO_ARMING_IO_ARM_OK | PX4IO_ARMING_FMU_ARMED);
  if (ok) {
    chSysLock();
    is_armed = false;
    io_status.armed = false;
    chSysUnlock();
    px4io_disarm_all();
  }
  return ok;
}

bool px4io_is_armed(void) {
  chSysLock();
  bool armed = is_armed;
  chSysUnlock();
  return armed;
}

/*
 * Non-blocking Actuator / PWM Setters & Getters (Cached in RAM)
 */
void px4io_set_pwm(const uint16_t *pwm8) {
  if (pwm8 == NULL) return;
  chMtxLock(&pwm_mutex);
  for (uint8_t i = 0; i < PX4IO_MAX_MAIN_CHANNELS; i++) {
    uint16_t p = pwm8[i];
    if (p > PX4IO_PWM_MAX_US) p = PX4IO_PWM_MAX_US;
    target_pwm[i] = p;
  }
  chMtxUnlock(&pwm_mutex);
}

void px4io_set_channel(uint8_t channel, uint16_t pulse_us) {
  if (channel == 0 || channel > PX4IO_MAX_MAIN_CHANNELS) return;
  if (pulse_us > PX4IO_PWM_MAX_US) pulse_us = PX4IO_PWM_MAX_US;
  chMtxLock(&pwm_mutex);
  target_pwm[channel - 1] = pulse_us;
  chMtxUnlock(&pwm_mutex);
}

void px4io_set_throttle(uint8_t channel, float throttle_0_to_1) {
  if (channel == 0 || channel > PX4IO_MAX_MAIN_CHANNELS) return;
  if (throttle_0_to_1 < 0.0f) throttle_0_to_1 = 0.0f;
  if (throttle_0_to_1 > 1.0f) throttle_0_to_1 = 1.0f;
  uint16_t pulse = (uint16_t)(PX4IO_PWM_MIN_US + throttle_0_to_1 * (PX4IO_PWM_MAX_US - PX4IO_PWM_MIN_US));
  px4io_set_channel(channel, pulse);
}

void px4io_disarm_all(void) {
  chMtxLock(&pwm_mutex);
  for (uint8_t i = 0; i < PX4IO_MAX_MAIN_CHANNELS; i++) {
    target_pwm[i] = PX4IO_PWM_DISARMED_US;
  }
  chMtxUnlock(&pwm_mutex);
}

uint16_t px4io_get_channel(uint8_t channel) {
  if (channel == 0 || channel > PX4IO_MAX_MAIN_CHANNELS) return 0;
  chMtxLock(&pwm_mutex);
  uint16_t val = target_pwm[channel - 1];
  chMtxUnlock(&pwm_mutex);
  return val;
}

/*
 * Helper: Validate whether a PX4IO RAW_RC_DATA protocol byte is a known ID
 */
static bool px4io_is_known_rc_proto(uint8_t proto) {
  return (proto == 1U || proto == 2U || proto == 3U ||
          proto == 4U || proto == 5U || proto == 33U);
}

/*
 * Synchronous update routine (called internally by thread, or manually if thread disabled)
 */
bool px4io_update(void) {
  if (!driver_initialized || !io_status.online) {
    return false;
  }

  /* Read PAGE_STATUS (9 defined registers: offset 0..8) */
  uint16_t status_regs[9];
  if (px4io_read_registers(PX4IO_PAGE_STATUS, 0, 9, status_regs)) {
    chSysLock();
    io_status.vservo_mv  = status_regs[PX4IO_P_STATUS_VSERVO];
    io_status.vrssi      = status_regs[PX4IO_P_STATUS_VRSSI];
    io_status.num_errors = status_regs[PX4IO_P_STATUS_PRXERR];
    io_status.total_pkts = io_sample_count;
    io_status.safety_off = ((status_regs[PX4IO_P_STATUS_FLAGS] & PX4IO_P_STATUS_FLAGS_SAFETY_OFF) != 0);
    chSysUnlock();
  }

  /* Read PAGE_RAW_RCIN (RC Receiver values, 22 registers) */
  uint16_t rc_regs[22];
  if (px4io_read_registers(PX4IO_PAGE_RAW_RCIN, 0, 22, rc_regs)) {
    uint16_t count = rc_regs[PX4IO_P_RAW_RC_COUNT];
    uint16_t flags = rc_regs[PX4IO_P_RAW_RC_FLAGS];
    uint8_t clamped_count = (count <= PX4IO_MAX_RC_CHANNELS) ? (uint8_t)count : PX4IO_MAX_RC_CHANNELS;
    uint8_t raw_proto = (uint8_t)(rc_regs[PX4IO_P_RAW_RC_DATA] & 0xFF);

    chSysLock();
    io_status.rc_count            = clamped_count;
    io_status.rc_frame_drop       = ((flags & PX4IO_P_RAW_RC_FLAGS_FRAME_DROP) != 0);
    io_status.rc_failsafe         = ((flags & PX4IO_P_RAW_RC_FLAGS_FAILSAFE) != 0);
    io_status.rc_ok               = ((flags & PX4IO_P_RAW_RC_FLAGS_RC_OK) != 0);
    io_status.rc_rssi             = rc_regs[PX4IO_P_RAW_RC_NRSSI];
    if (px4io_is_known_rc_proto(raw_proto) || io_status.rc_protocol == 0U) {
      io_status.rc_protocol       = raw_proto;
    }
    io_status.rc_frame_count      = rc_regs[PX4IO_P_RAW_FRAME_COUNT];
    io_status.rc_lost_frame_count = rc_regs[PX4IO_P_RAW_LOST_FRAME_COUNT];

    if (io_status.rc_ok && clamped_count > 0) {
      for (uint8_t i = 0; i < clamped_count; i++) {
        uint16_t pwm = rc_regs[PX4IO_P_RAW_RC_BASE + i];
        if (pwm >= 750U && pwm <= 2250U) {
          io_status.rc_pwm[i] = pwm;
        }
      }
    }
    chSysUnlock();
  }

  return true;
}

/*
 * Dedicated 50Hz PX4IO Autonomous Thread Function
 */
static THD_FUNCTION(PX4IOThread, arg) {
  (void)arg;
  chRegSetThreadName("px4io_50hz");

  systime_t prev_time = chVTGetSystemTime();
  uint8_t status_divider = 0;
  uint8_t reconnect_divider = 0;
  uint8_t consecutive_fails = 0;
  uint8_t rc_fail_count = 0;
  uint8_t rc_ok_loss_count = 0;
  systime_t last_rate_time = prev_time;
  uint32_t last_sample_count = 0;

  while (!chThdShouldTerminateX()) {
    systime_t next_time = chTimeAddX(prev_time, TIME_MS2I(20)); /* Strict 50 Hz (20ms interval) */

    bool online;
    chSysLock();
    online = io_status.online;
    chSysUnlock();

    if (!online) {
      /* Reconnect attempt every 1.0s (50 cycles) */
      if (++reconnect_divider >= 50) {
        reconnect_divider = 0;
        uint16_t cfg_regs[4];
        if (px4io_read_registers(PX4IO_PAGE_CONFIG, 0, 4, cfg_regs)) {
          chSysLock();
          io_status.online = true;
          io_status.protocol_version = cfg_regs[0];
          io_status.protocol_version2 = cfg_regs[1];
          chSysUnlock();
          consecutive_fails = 0;

          /* Re-apply failsafe PWM and arming state on reconnect */
          px4io_configure_failsafe();
          if (px4io_is_armed()) {
            px4io_arm();
          }
        }
      }
    } else {
      /*
       * 1. Output PWM pulses to PAGE_DIRECT_PWM (MAIN OUT 1-8) at 50 Hz
       */
      uint16_t tx_pwm[PX4IO_MAX_MAIN_CHANNELS];
      chMtxLock(&pwm_mutex);
      memcpy(tx_pwm, target_pwm, sizeof(tx_pwm));
      chMtxUnlock(&pwm_mutex);

      bool ok_pwm = px4io_write_registers(PX4IO_PAGE_DIRECT_PWM, 0, PX4IO_MAX_MAIN_CHANNELS, tx_pwm);

      /*
       * 2. Read RC input from PAGE_RAW_RCIN (22 registers) at 50 Hz
       */
      uint16_t rc_regs[22];
      bool ok_rc = px4io_read_registers(PX4IO_PAGE_RAW_RCIN, 0, 22, rc_regs);
      if (ok_rc) {
        rc_fail_count = 0;
        uint16_t count = rc_regs[PX4IO_P_RAW_RC_COUNT];
        uint16_t flags = rc_regs[PX4IO_P_RAW_RC_FLAGS];
        uint8_t clamped_count = (count <= PX4IO_MAX_RC_CHANNELS) ? (uint8_t)count : PX4IO_MAX_RC_CHANNELS;
        bool raw_rc_ok = ((flags & PX4IO_P_RAW_RC_FLAGS_RC_OK) != 0);
        bool raw_failsafe = ((flags & PX4IO_P_RAW_RC_FLAGS_FAILSAFE) != 0);
        uint8_t raw_proto = (uint8_t)(rc_regs[PX4IO_P_RAW_RC_DATA] & 0xFF);

        chSysLock();
        io_status.rc_frame_drop       = ((flags & PX4IO_P_RAW_RC_FLAGS_FRAME_DROP) != 0);
        io_status.rc_failsafe         = raw_failsafe;
        io_status.rc_rssi             = rc_regs[PX4IO_P_RAW_RC_NRSSI];
        io_status.rc_frame_count      = rc_regs[PX4IO_P_RAW_FRAME_COUNT];
        io_status.rc_lost_frame_count = rc_regs[PX4IO_P_RAW_LOST_FRAME_COUNT];

        if (raw_rc_ok && clamped_count >= 4U) {
          rc_ok_loss_count = 0;
          io_status.rc_ok = true;
          io_status.rc_count = clamped_count;
          if (px4io_is_known_rc_proto(raw_proto) || io_status.rc_protocol == 0U) {
            io_status.rc_protocol = raw_proto;
          }
          if (!raw_failsafe) {
            for (uint8_t i = 0; i < clamped_count; i++) {
              uint16_t pwm = rc_regs[PX4IO_P_RAW_RC_BASE + i];
              if (pwm >= 750U && pwm <= 2250U) {
                io_status.rc_pwm[i] = pwm;
              }
            }
          }
        } else if (raw_failsafe || ++rc_ok_loss_count >= 10U) {
          /* Report FAILSAFE immediately; debounce brief <200ms single-frame RC_OK dips */
          if (rc_ok_loss_count >= 10U) {
            rc_ok_loss_count = 10U;
          }
          io_status.rc_ok = false;
          io_status.rc_count = clamped_count;
          if (!raw_failsafe) {
            io_status.rc_protocol = 0U;
          }
        }
        chSysUnlock();
      } else if (++rc_fail_count >= 25) {
        /* 500 ms without a valid PAGE_RAW_RCIN reply: invalidate stale RC cache */
        rc_fail_count = 25;
        rc_ok_loss_count = 10U;
        chSysLock();
        io_status.rc_ok = false;
        io_status.rc_protocol = 0U;
        chSysUnlock();
      }

      /*
       * 3. Read System Status every 5 cycles (10 Hz)
       */
      bool ok_stat = true;
      if (++status_divider >= 5) {
        status_divider = 0;
        uint16_t status_regs[9];
        ok_stat = px4io_read_registers(PX4IO_PAGE_STATUS, 0, 9, status_regs);
        if (ok_stat) {
          chSysLock();
          io_status.vservo_mv  = status_regs[PX4IO_P_STATUS_VSERVO];
          io_status.vrssi      = status_regs[PX4IO_P_STATUS_VRSSI];
          io_status.num_errors = status_regs[PX4IO_P_STATUS_PRXERR];
          io_status.total_pkts = io_sample_count;
          io_status.safety_off = ((status_regs[PX4IO_P_STATUS_FLAGS] & PX4IO_P_STATUS_FLAGS_SAFETY_OFF) != 0);
          chSysUnlock();
        }
      }

      if (ok_pwm || ok_rc || ok_stat) {
        consecutive_fails = 0;
        io_sample_count++;
      } else {
        if (++consecutive_fails >= 10) { /* 200 ms of communication loss */
          consecutive_fails = 10;
          rc_fail_count = 0;
          rc_ok_loss_count = 0;
          chSysLock();
          io_status.online = false;
          io_status.rc_ok = false;
          io_status.rc_protocol = 0U;
          chSysUnlock();
        }
      }

      /* Update current commanded PWM in status */
      chSysLock();
      memcpy(io_status.main_pwm, tx_pwm, sizeof(tx_pwm));
      chSysUnlock();
    }

    /* Calculate rate in Hz once per second */
    systime_t now = chVTGetSystemTime();
    if (chTimeDiffX(last_rate_time, now) >= TIME_MS2I(1000)) {
      io_rate_hz = io_sample_count - last_sample_count;
      last_sample_count = io_sample_count;

      chSysLock();
      io_status.rate_hz = io_rate_hz;
      chSysUnlock();

      last_rate_time = now;
    }

    if (chTimeIsInRangeX(chVTGetSystemTime(), prev_time, next_time)) {
      chThdSleepUntilWindowed(prev_time, next_time);
      prev_time = next_time;
    } else {
      /* Deadline missed (e.g. UART timeout): yield briefly and resync without 32-bit timer wrap */
      chThdSleepMilliseconds(1);
      prev_time = chVTGetSystemTime();
    }
  }
}

/*
 * Driver Initialization
 */
bool px4io_init(void) {
  chMtxObjectInit(&io_mutex);
  chMtxObjectInit(&pwm_mutex);

  memset(&io_status, 0, sizeof(io_status));
  for (uint8_t i = 0; i < PX4IO_MAX_MAIN_CHANNELS; i++) {
    target_pwm[i] = PX4IO_PWM_DISARMED_US;
    io_status.main_pwm[i] = PX4IO_PWM_DISARMED_US;
  }

  /* Start ChibiOS Serial Driver SD6 on USART6 */
  sdStart(&SD6, &px4io_serial_cfg);

  /* Allow IO coprocessor UART transceiver to settle */
  chThdSleepMilliseconds(50);

  /* Try up to 5 times to read PAGE_CONFIG (Trang 0) */
  uint16_t config_regs[4];
  for (int retry = 0; retry < 5; retry++) {
    if (px4io_read_registers(PX4IO_PAGE_CONFIG, 0, 4, config_regs)) {
      io_status.online            = true;
      io_status.protocol_version  = config_regs[0];
      io_status.protocol_version2 = config_regs[1];
      break;
    }
    chThdSleepMilliseconds(20);
  }

  driver_initialized = true;

  if (io_status.online) {
    /* Configure hardware failsafe PWM (900 us) on MAIN 1-8 and read initial status */
    px4io_configure_failsafe();
    px4io_update();
    return true;
  }

  return false;
}

/*
 * Start Dedicated 50Hz Worker Thread
 */
void px4io_start_thread(void) {
  if (px4io_thd == NULL && driver_initialized) {
    px4io_thd = chThdCreateStatic(waPX4IOThread, sizeof(waPX4IOThread),
                                  NORMALPRIO + 2, PX4IOThread, NULL);
  }
}

bool px4io_is_online(void) {
  return io_status.online;
}

uint32_t px4io_get_rate_hz(void) {
  return io_rate_hz;
}

void px4io_get_status(px4io_status_t *out_status) {
  if (out_status != NULL) {
    chSysLock();
    memcpy(out_status, &io_status, sizeof(px4io_status_t));
    chSysUnlock();
  }
}

bool px4io_get_rc(uint16_t *rc_out, uint8_t *num_channels) {
  chSysLock();
  if (!io_status.online || !io_status.rc_ok) {
    chSysUnlock();
    return false;
  }
  if (num_channels != NULL) {
    *num_channels = io_status.rc_count;
  }
  if (rc_out != NULL && io_status.rc_count > 0) {
    memcpy(rc_out, io_status.rc_pwm, io_status.rc_count * sizeof(uint16_t));
  }
  chSysUnlock();
  return true;
}
