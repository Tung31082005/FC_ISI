/**
 * @file    gps.h
 * @brief   GPS / GNSS Receiver Driver Header for Pixhawk 2.4.8 (STM32F427).
 *          Communicates via UART4 (PA0 TX / PA1 RX) using ChibiOS Serial Driver SD4.
 *          Supports dual UBX (UBX-NAV-PVT, NAV-POSLLH, NAV-STATUS) and NMEA (GGA, RMC)
 *          with automatic baud rate detection (38400 -> 9600 -> 115200 -> 57600).
 */

#ifndef GPS_H
#define GPS_H

#include "ch.h"
#include "hal.h"
#include <stdbool.h>
#include <stdint.h>

#define GPS_DEFAULT_BAUD        38400U
#define GPS_TIMEOUT_MS          2500U

/**
 * @brief GPS Navigation Fix Types.
 */
typedef enum {
  GPS_FIX_NONE        = 0,  /* No Fix */
  GPS_FIX_DEAD_RECKON = 1,  /* Dead Reckoning only */
  GPS_FIX_2D          = 2,  /* 2D Fix (>= 3 satellites) */
  GPS_FIX_3D          = 3,  /* 3D Fix (>= 4 satellites) */
  GPS_FIX_DGPS        = 4,  /* Differential GPS (SBAS / DGPS) */
  GPS_FIX_RTK_FLOAT   = 5,  /* RTK Float (decimeter accuracy) */
  GPS_FIX_RTK_FIXED   = 6   /* RTK Fixed (centimeter accuracy) */
} gps_fix_type_t;

/**
 * @brief Detected GNSS Protocol.
 */
typedef enum {
  GPS_PROTO_NONE = 0,
  GPS_PROTO_UBX  = 1,
  GPS_PROTO_NMEA = 2
} gps_protocol_t;

/**
 * @brief Complete GPS Telemetry & Navigation State Structure.
 */
typedef struct {
  bool            connected;          /* True if valid packets received within last 2.5s */
  bool            fix_ok;             /* True if valid 2D/3D fix acquired */
  gps_fix_type_t  fix_type;           /* Fix status */
  gps_protocol_t  protocol;           /* UBX or NMEA */
  uint8_t         satellites_used;    /* Number of satellites in navigation solution */

  /* Geodetic Coordinates */
  double          latitude_deg;       /* Latitude (-90.0 .. +90.0 degrees) */
  double          longitude_deg;      /* Longitude (-180.0 .. +180.0 degrees) */
  int32_t         lat_raw_1e7;        /* Deg * 1e7 */
  int32_t         lon_raw_1e7;        /* Deg * 1e7 */

  /* Altitude & Motion */
  float           altitude_msl_m;     /* Height above Mean Sea Level (meters) */
  float           altitude_ellip_m;   /* Height above WGS84 Ellipsoid (meters) */
  float           ground_speed_m_s;   /* Ground speed 2D (m/s) */
  float           heading_deg;        /* Heading of motion (0.0 .. 360.0 degrees) */
  float           vel_ned[3];         /* NED Velocity: [0] North, [1] East, [2] Down (m/s) */

  /* Quality & Accuracy Estimates */
  float           hacc_m;             /* Horizontal accuracy estimate (meters) */
  float           vacc_m;             /* Vertical accuracy estimate (meters) */
  float           sacc_m_s;           /* Speed accuracy estimate (m/s) */
  float           pdop;               /* Position Dilution of Precision */
  float           hdop;               /* Horizontal Dilution of Precision */

  /* UTC Time */
  uint16_t        year;               /* Year (e.g. 2026) */
  uint8_t         month;              /* Month (1..12) */
  uint8_t         day;                /* Day of month (1..31) */
  uint8_t         hour;               /* UTC Hour (0..23) */
  uint8_t         min;                /* UTC Minute (0..59) */
  uint8_t         sec;                /* UTC Second (0..59) */
  uint32_t        itow_ms;            /* GPS Time of Week (ms) */

  /* Performance & Diagnostics */
  uint32_t        baudrate;           /* Current UART4 baud rate */
  uint32_t        packets_received;   /* Total valid packets parsed */
  uint32_t        checksum_errors;    /* Total CRC / checksum errors */
  uint16_t        rate_hz;            /* Measured update rate (Hz) */
  systime_t       last_packet_time;   /* ChibiOS system time of last valid frame */
} gps_data_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initializes UART4, starts the GPS thread, and begins stream decoding.
 * @return true on success.
 */
bool gps_init(void);

/**
 * @brief  Thread-safe atomic snapshot retrieval of current GPS telemetry.
 * @param  dest Pointer to destination structure.
 */
void gps_get_data(gps_data_t *dest);

/**
 * @brief  Dynamically reconfigures the UART4 baud rate.
 * @param  baud Desired baud rate (e.g. 9600, 38400, 57600, 115200).
 * @return true if baud rate is supported and applied.
 */
bool gps_set_baudrate(uint32_t baud);

/**
 * @brief  Converts fix type to a human-readable text string.
 */
const char *gps_get_fix_name(gps_fix_type_t fix);

/**
 * @brief  Converts protocol to a human-readable text string.
 */
const char *gps_get_proto_name(gps_protocol_t proto);

#ifdef __cplusplus
}
#endif

#endif /* GPS_H */
