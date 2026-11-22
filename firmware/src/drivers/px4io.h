/**
 * @file    px4io.h
 * @brief   PX4IO Coprocessor (STM32F100) Serial Protocol Driver Header.
 *          Communicates with PX4IO over USART6 at 1.5 Mbps.
 *          Implements an autonomous 50Hz ChibiOS thread for MAIN OUT 1-8
 *          PWM streaming, RC receiver input, and coprocessor telemetry.
 */

#ifndef PX4IO_H
#define PX4IO_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Maximum number of 16-bit registers in a single transaction
 */
#define PX4IO_PKT_MAX_REGS              22U

/*
 * Transaction Codes (pkt.code)
 */
#define PX4IO_CODE_READ                 0x00U /* FMU -> IO read transaction */
#define PX4IO_CODE_WRITE                0x01U /* FMU -> IO write transaction */
#define PX4IO_CODE_NOOP                 0x02U /* FMU -> IO no-op / ping */

/*
 * Reply Codes from IO
 */
#define PX4IO_CODE_SUCCESS              0x00U /* IO -> FMU success */
#define PX4IO_CODE_CORRUPT              0x01U /* IO -> FMU corrupt packet */
#define PX4IO_CODE_ERROR                0x02U /* IO -> FMU register operation error */

/*
 * IO Register Page IDs
 */
#define PX4IO_PAGE_CONFIG               0U    /* Hardware / protocol version */
#define PX4IO_PAGE_STATUS               1U    /* System status, vservo, safety */
#define PX4IO_PAGE_ACTUATORS            2U    /* Actuator controls */
#define PX4IO_PAGE_SERVOS               3U    /* Current servo values */
#define PX4IO_PAGE_RAW_RCIN             4U    /* Raw RC input channels */
#define PX4IO_PAGE_RCIN                 5U    /* Scaled RC input */
#define PX4IO_PAGE_RAW_ADC              6U    /* Raw ADC readings */
#define PX4IO_PAGE_PWM_INFO             7U    /* PWM channel capabilities */
#define PX4IO_PAGE_SETUP                50U   /* System setup and arming */
#define PX4IO_PAGE_DIRECT_PWM           54U   /* Direct PWM output (MAIN 1-8) */
#define PX4IO_PAGE_FAILSAFE_PWM         55U   /* Failsafe PWM output */

/*
 * Dynamic Status Page Register Offsets & Flags (Page 1: PX4IO_PAGE_STATUS)
 */
#define PX4IO_P_STATUS_FREECPU          0U
#define PX4IO_P_STATUS_FREEMEM          1U
#define PX4IO_P_STATUS_FLAGS            2U
#define PX4IO_P_STATUS_ALARMS           3U
#define PX4IO_P_STATUS_VBATT            4U
#define PX4IO_P_STATUS_IBATT            5U
#define PX4IO_P_STATUS_VSERVO           6U
#define PX4IO_P_STATUS_VRSSI            7U
#define PX4IO_P_STATUS_PRXERR           8U

#define PX4IO_P_STATUS_FLAGS_OUTPUTS_ARMED (1U << 0)
#define PX4IO_P_STATUS_FLAGS_OVERRIDE      (1U << 1)
#define PX4IO_P_STATUS_FLAGS_RC_OK         (1U << 2)
#define PX4IO_P_STATUS_FLAGS_ARM_SYNC      (1U << 3)
#define PX4IO_P_STATUS_FLAGS_INIT_OK       (1U << 10)
#define PX4IO_P_STATUS_FLAGS_FAILSAFE      (1U << 11)
#define PX4IO_P_STATUS_FLAGS_SAFETY_OFF    (1U << 12)

/*
 * Setup Page Register Offsets & Constants
 */
#define PX4IO_P_SETUP_ARMING            1U
#define PX4IO_ARMING_IO_ARM_OK          (1U << 0)
#define PX4IO_ARMING_FMU_ARMED          (1U << 1)
#define PX4IO_ARMING_RC_HANDLING_DIS    (1U << 6)
#define PX4IO_ARMING_SAFETY_DISABLE_ON  (1U << 11)
#define PX4IO_ARMING_SAFETY_DISABLE_OFF (1U << 12)

#define PX4IO_P_SETUP_FORCE_SAFETY_OFF  12U
#define PX4IO_P_SETUP_FORCE_SAFETY_ON   14U
#define PX4IO_FORCE_SAFETY_MAGIC        22027U
#define PX4IO_REBOOT_BL_MAGIC           14662U

/*
 * Raw RC Input Page Register Offsets & Flags (Page 4: PX4IO_PAGE_RAW_RCIN)
 */
#define PX4IO_P_RAW_RC_COUNT            0U    /* Number of valid channels */
#define PX4IO_P_RAW_RC_FLAGS            1U    /* RC detail status flags */
#define PX4IO_P_RAW_RC_FLAGS_FRAME_DROP (1U << 0) /* Single frame drop */
#define PX4IO_P_RAW_RC_FLAGS_FAILSAFE   (1U << 1) /* Receiver is in failsafe mode */
#define PX4IO_P_RAW_RC_FLAGS_RC_DSM11   (1U << 2) /* DSM decoding is 11 bit mode */
#define PX4IO_P_RAW_RC_FLAGS_MAPPING_OK (1U << 3) /* Channel mapping is ok */
#define PX4IO_P_RAW_RC_FLAGS_RC_OK      (1U << 4) /* RC reception ok */
#define PX4IO_P_RAW_RC_NRSSI            2U    /* Normalized RSSI value (0-255) */
#define PX4IO_P_RAW_RC_DATA             3U    /* Details about the RC source */
#define PX4IO_P_RAW_FRAME_COUNT         4U    /* Total received frames counter */
#define PX4IO_P_RAW_LOST_FRAME_COUNT    5U    /* Total dropped frames counter */
#define PX4IO_P_RAW_RC_BASE             6U    /* RC channel values start from here */

/*
 * Maximum number of channels
 */
#define PX4IO_MAX_MAIN_CHANNELS         8U
#define PX4IO_MAX_RC_CHANNELS           16U

/*
 * Default PWM Limits (microseconds)
 */
#define PX4IO_PWM_DISARMED_US           900U
#define PX4IO_PWM_MIN_US                1000U
#define PX4IO_PWM_MAX_US                2000U

/*
 * PX4IO Serial Packet Layout (Binary structure over UART)
 */
typedef struct __attribute__((packed)) {
  uint8_t   count:6;            /* [Bits 0-5]: Number of 16-bit registers (0-22) */
  uint8_t   code:2;             /* [Bits 6-7]: Operation code / Reply code */
  uint8_t   crc;                /* CRC-8 checksum */
  uint8_t   page;               /* Page ID */
  uint8_t   offset;             /* Register offset in page */
  uint16_t  regs[PX4IO_PKT_MAX_REGS]; /* Register payload */
} px4io_packet_t;

/*
 * PX4IO Coprocessor Status Snapshot
 */
typedef struct {
  bool      online;             /* true if IO coprocessor responded */
  bool      armed;              /* true if FMU arming bit is active */
  uint16_t  protocol_version;   /* e.g. 5 */
  uint16_t  protocol_version2;  /* e.g. 2 */
  uint16_t  vservo_mv;          /* Servo rail voltage in millivolts */
  uint16_t  vrssi;              /* Analog RSSI */
  uint32_t  total_pkts;         /* Total packets processed by IO */
  uint32_t  num_errors;         /* Comm errors reported by IO */
  bool      safety_off;         /* true = Safety unlocked (Armed), false = Locked */
  bool      rc_ok;              /* true if valid RC receiver detected */
  bool      rc_failsafe;        /* true if RC failsafe active */
  bool      rc_frame_drop;      /* true if frame dropped */
  uint8_t   rc_protocol;        /* 0: None, 1: PPM, 2: DSM, 3: SBUS, etc. */
  uint8_t   rc_count;           /* Number of active RC channels */
  uint16_t  rc_rssi;            /* Normalized RSSI (0..255) */
  uint16_t  rc_frame_count;     /* Received frame counter */
  uint16_t  rc_lost_frame_count;/* Lost frame counter */
  uint16_t  rc_pwm[PX4IO_MAX_RC_CHANNELS];     /* RC Pulse widths in microseconds */
  uint16_t  main_pwm[PX4IO_MAX_MAIN_CHANNELS]; /* Commanded PWM on MAIN 1-8 */
  uint32_t  rate_hz;            /* Actual IO update loop rate in Hz */
} px4io_status_t;

/*
 * Public API Functions
 */
bool px4io_init(void);
void px4io_start_thread(void);
bool px4io_is_online(void);
uint32_t px4io_get_rate_hz(void);

/* Actuator / PWM Output (Non-blocking, cached in RAM, pushed at 50Hz) */
void px4io_set_pwm(const uint16_t *pwm8);
void px4io_set_channel(uint8_t channel, uint16_t pulse_us);
void px4io_set_throttle(uint8_t channel, float throttle_0_to_1);
void px4io_disarm_all(void);
uint16_t px4io_get_channel(uint8_t channel);

/* Arming and Safety Switch Control */
bool px4io_arm(void);
bool px4io_disarm(void);
bool px4io_is_armed(void);
bool px4io_force_safety_off(void);
bool px4io_force_safety_on(void);

/* Status & RC Input (Non-blocking atomic snapshot retrieval) */
void px4io_get_status(px4io_status_t *out_status);
bool px4io_get_rc(uint16_t *rc_out, uint8_t *num_channels);

/* Synchronous manual update (fallback if thread not running) */
bool px4io_update(void);

/* Low-level register access (Protected by io_mutex) */
bool px4io_read_registers(uint8_t page, uint8_t offset, uint8_t count, uint16_t *regs);
bool px4io_write_registers(uint8_t page, uint8_t offset, uint8_t count, const uint16_t *regs);

#ifdef __cplusplus
}
#endif

#endif /* PX4IO_H */
