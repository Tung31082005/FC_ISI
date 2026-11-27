/**
 * @file    gps.c
 * @brief   GPS / GNSS Receiver Driver Implementation for Pixhawk 2.4.8 (STM32F427).
 *          Communicates over UART4 (PA0 TX / PA1 RX) using ChibiOS Serial Driver SD4.
 *          Implements concurrent high-speed UBX binary & NMEA-0183 ASCII decoding
 *          with automatic baud rate detection and plug-and-play configuration.
 */

#include "gps.h"
#include "board.h"
#include "estimation/position/position_kf.h"
#include "hrt.h"
#include <string.h>
#include <math.h>

/**
 * @brief Lightweight, zero-allocation ASCII string parsers (no newlib dependency).
 */
static double parse_double(const char *p) {
  while (*p == ' ' || *p == '\t') p++;
  double res = 0.0;
  double sign = 1.0;
  if (*p == '-') {
    sign = -1.0;
    p++;
  } else if (*p == '+') {
    p++;
  }
  while (*p >= '0' && *p <= '9') {
    res = res * 10.0 + (double)(*p - '0');
    p++;
  }
  if (*p == '.') {
    p++;
    double div = 10.0;
    while (*p >= '0' && *p <= '9') {
      res += (double)(*p - '0') / div;
      div *= 10.0;
      p++;
    }
  }
  return res * sign;
}

static uint32_t parse_u32(const char *p) {
  while (*p == ' ' || *p == '\t') p++;
  uint32_t val = 0;
  while (*p >= '0' && *p <= '9') {
    val = val * 10U + (uint32_t)(*p - '0');
    p++;
  }
  return val;
}

static uint8_t parse_hex2(const char *p) {
  uint8_t val = 0;
  for (int i = 0; i < 2; i++) {
    char c = p[i];
    val <<= 4;
    if (c >= '0' && c <= '9') val |= (uint8_t)(c - '0');
    else if (c >= 'A' && c <= 'F') val |= (uint8_t)(c - 'A' + 10);
    else if (c >= 'a' && c <= 'f') val |= (uint8_t)(c - 'a' + 10);
  }
  return val;
}

/*
 * UBX Constants
 */
#define UBX_SYNC1               0xB5
#define UBX_SYNC2               0x62
#define UBX_CLASS_NAV           0x01
#define UBX_NAV_POSLLH          0x02
#define UBX_NAV_STATUS          0x03
#define UBX_NAV_PVT             0x07

#define UBX_MAX_PAYLOAD         128U
#define NMEA_MAX_LINE           128U

/*
 * Auto-baud rate sequence
 */
static const uint32_t baud_table[] = {38400U, 9600U, 115200U, 57600U};
#define BAUD_TABLE_SIZE         (sizeof(baud_table) / sizeof(baud_table[0]))

/*
 * UBX Parser State Machine
 */
typedef enum {
  UBX_STATE_IDLE = 0,
  UBX_STATE_SYNC2,
  UBX_STATE_CLASS,
  UBX_STATE_ID,
  UBX_STATE_LEN_L,
  UBX_STATE_LEN_H,
  UBX_STATE_PAYLOAD,
  UBX_STATE_CK_A,
  UBX_STATE_CK_B
} ubx_state_t;

/*
 * Driver State Variables
 */
static SerialConfig gps_serial_cfg = {
  .speed = GPS_DEFAULT_BAUD,
  .cr1   = 0,
  .cr2   = USART_CR2_STOP1_BITS,
  .cr3   = 0
};

static mutex_t      gps_mutex;
static gps_data_t   gps_state;
static bool         gps_initialized = false;
static uint8_t      baud_index = 0;

/* Parser buffers & states */
static ubx_state_t  ubx_state = UBX_STATE_IDLE;
static uint8_t      ubx_class = 0;
static uint8_t      ubx_id = 0;
static uint16_t     ubx_len = 0;
static uint16_t     ubx_idx = 0;
static uint8_t      ubx_ck_a = 0;
static uint8_t      ubx_ck_b = 0;
static uint8_t      ubx_payload[UBX_MAX_PAYLOAD];
static bool         has_nav_pvt = false;

static char         nmea_line[NMEA_MAX_LINE];
static uint16_t     nmea_idx = 0;
static bool         nmea_collecting = false;

/* Performance counters */
static uint32_t     rate_packet_count = 0;
static systime_t    rate_last_time = 0;

/*
 * Thread working area
 */
static THD_WORKING_AREA(waGPSThread, 1024);

/* Forward declarations */
static void gps_parse_byte(uint8_t c);
static void gps_send_ubx_cfg(void);

/**
 * @brief Helper to compute Fletcher checksum for UBX message.
 */
static void ubx_checksum(uint8_t byte, uint8_t *ck_a, uint8_t *ck_b) {
  *ck_a = *ck_a + byte;
  *ck_b = *ck_b + *ck_a;
}

/**
 * @brief Sends a raw UBX packet with computed checksum to UART4.
 */
static void gps_send_ubx_packet(uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, uint16_t len) {
  uint8_t header[6];
  header[0] = UBX_SYNC1;
  header[1] = UBX_SYNC2;
  header[2] = msg_class;
  header[3] = msg_id;
  header[4] = (uint8_t)(len & 0xFF);
  header[5] = (uint8_t)((len >> 8) & 0xFF);

  uint8_t ck_a = 0, ck_b = 0;
  for (uint8_t i = 2; i < 6; i++) {
    ubx_checksum(header[i], &ck_a, &ck_b);
  }
  for (uint16_t i = 0; i < len; i++) {
    ubx_checksum(payload[i], &ck_a, &ck_b);
  }

  /* Transmit packet */
  chnWriteTimeout(&SD4, header, 6, TIME_MS2I(20));
  if (len > 0 && payload != NULL) {
    chnWriteTimeout(&SD4, payload, len, TIME_MS2I(50));
  }
  uint8_t footer[2] = {ck_a, ck_b};
  chnWriteTimeout(&SD4, footer, 2, TIME_MS2I(10));
}

/**
 * @brief Configures U-blox module for 5Hz rate and NAV-PVT output.
 */
static void gps_send_ubx_cfg(void) {
  /* UBX-CFG-RATE: 200ms measRate (5Hz), 1 navRate, GPS timeRef */
  const uint8_t cfg_rate[] = {
    0xC8, 0x00, /* 200 ms */
    0x01, 0x00, /* 1 cycle */
    0x01, 0x00  /* GPS time */
  };
  gps_send_ubx_packet(0x06, 0x08, cfg_rate, sizeof(cfg_rate));
  chThdSleepMilliseconds(10);

  /* UBX-CFG-MSG: Enable UBX-NAV-PVT on current port */
  const uint8_t cfg_msg_pvt[] = {
    UBX_CLASS_NAV, UBX_NAV_PVT, 0x01
  };
  gps_send_ubx_packet(0x06, 0x01, cfg_msg_pvt, sizeof(cfg_msg_pvt));
  chThdSleepMilliseconds(10);

  /* UBX-CFG-MSG: Enable UBX-NAV-POSLLH */
  const uint8_t cfg_msg_posllh[] = {
    UBX_CLASS_NAV, UBX_NAV_POSLLH, 0x01
  };
  gps_send_ubx_packet(0x06, 0x01, cfg_msg_posllh, sizeof(cfg_msg_posllh));
  chThdSleepMilliseconds(10);

  /* UBX-CFG-MSG: Enable UBX-NAV-STATUS */
  const uint8_t cfg_msg_status[] = {
    UBX_CLASS_NAV, UBX_NAV_STATUS, 0x01
  };
  gps_send_ubx_packet(0x06, 0x01, cfg_msg_status, sizeof(cfg_msg_status));
}

static inline uint32_t unpack_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int32_t unpack_i32(const uint8_t *p) {
  return (int32_t)unpack_u32(p);
}

static inline uint16_t unpack_u16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
 * @brief Parses decoded UBX-NAV-PVT message (92 bytes).
 */
static void parse_ubx_nav_pvt(const uint8_t *p) {
  chMtxLock(&gps_mutex);

  gps_state.itow_ms          = unpack_u32(&p[0]);
  gps_state.year             = unpack_u16(&p[4]);
  gps_state.month            = p[6];
  gps_state.day              = p[7];
  gps_state.hour             = p[8];
  gps_state.min              = p[9];
  gps_state.sec              = p[10];

  uint8_t fix_type_raw       = p[20];
  uint8_t flags              = p[21];
  gps_state.satellites_used  = p[23];

  int32_t lon_raw            = unpack_i32(&p[24]);
  int32_t lat_raw            = unpack_i32(&p[28]);
  int32_t height_raw         = unpack_i32(&p[32]);
  int32_t hmsl_raw           = unpack_i32(&p[36]);
  uint32_t hacc_raw          = unpack_u32(&p[40]);
  uint32_t vacc_raw          = unpack_u32(&p[44]);
  int32_t veln_raw           = unpack_i32(&p[48]);
  int32_t vele_raw           = unpack_i32(&p[52]);
  int32_t veld_raw           = unpack_i32(&p[56]);
  int32_t gspeed_raw         = unpack_i32(&p[60]);
  int32_t headmot_raw        = unpack_i32(&p[64]);
  uint32_t sacc_raw          = unpack_u32(&p[68]);
  uint16_t pdop_raw          = unpack_u16(&p[76]);

  gps_state.lat_raw_1e7      = lat_raw;
  gps_state.lon_raw_1e7      = lon_raw;
  gps_state.latitude_deg     = (double)lat_raw * 1e-7;
  gps_state.longitude_deg    = (double)lon_raw * 1e-7;
  gps_state.altitude_ellip_m = (float)height_raw * 0.001f;
  gps_state.altitude_msl_m   = (float)hmsl_raw * 0.001f;
  gps_state.hacc_m           = (float)hacc_raw * 0.001f;
  gps_state.vacc_m           = (float)vacc_raw * 0.001f;
  gps_state.vel_ned[0]       = (float)veln_raw * 0.001f;
  gps_state.vel_ned[1]       = (float)vele_raw * 0.001f;
  gps_state.vel_ned[2]       = (float)veld_raw * 0.001f;
  gps_state.ground_speed_m_s = (float)gspeed_raw * 0.001f;
  float heading              = (float)headmot_raw * 1e-5f;
  if (heading < 0.0f) {
    heading += 360.0f;
  } else if (heading >= 360.0f) {
    heading -= 360.0f;
  }
  gps_state.heading_deg      = heading;
  gps_state.sacc_m_s         = (float)sacc_raw * 0.001f;
  gps_state.pdop             = (float)pdop_raw * 0.01f;

  /* Fix classification */
  gps_state.fix_ok = (flags & 0x01) ? true : false;
  switch (fix_type_raw) {
    case 2: gps_state.fix_type = GPS_FIX_2D; break;
    case 3: gps_state.fix_type = GPS_FIX_3D; break;
    case 4: gps_state.fix_type = GPS_FIX_DGPS; break;
    case 1: gps_state.fix_type = GPS_FIX_DEAD_RECKON; break;
    default: gps_state.fix_type = GPS_FIX_NONE; break;
  }

  /* Check for RTK flags */
  uint8_t carr_soln = (flags >> 6) & 0x03;
  if (carr_soln == 1) {
    gps_state.fix_type = GPS_FIX_RTK_FLOAT;
  } else if (carr_soln == 2) {
    gps_state.fix_type = GPS_FIX_RTK_FIXED;
  }

  gps_state.protocol         = GPS_PROTO_UBX;
  gps_state.connected        = true;
  gps_state.packets_received++;
  gps_state.last_packet_time = chVTGetSystemTime();
  rate_packet_count++;

  /* Pass high-precision PVT data into Position Kalman Filter (5Hz) */
  static uint32_t last_pvt_us = 0;
  uint32_t now_pvt_us = hrt_micros();
  float dt_pvt = (last_pvt_us > 0) ? ((float)(now_pvt_us - last_pvt_us) * 1e-6f) : 0.20f;
  if (dt_pvt <= 0.0f || dt_pvt > 1.0f) {
    dt_pvt = 0.20f;
  }
  last_pvt_us = now_pvt_us;

  if (gps_state.fix_ok && (gps_state.fix_type >= GPS_FIX_3D)) {
    /* Auto-set Home on initial good 3D fix with hAcc < 2.5m */
    position_state_t cur_pos;
    if (position_kf_get_state(&cur_pos)) {
      if (!cur_pos.home_set && gps_state.hacc_m < 2.5f) {
        position_kf_set_home(gps_state.lat_raw_1e7, gps_state.lon_raw_1e7);
      }
    }
    position_kf_update_gps(gps_state.lat_raw_1e7, gps_state.lon_raw_1e7,
                           gps_state.vel_ned[0], gps_state.vel_ned[1],
                           gps_state.hacc_m, gps_state.sacc_m_s,
                           dt_pvt);
  }

  chMtxUnlock(&gps_mutex);
}

/**
 * @brief Parses decoded UBX-NAV-POSLLH message (28 bytes).
 */
static void parse_ubx_nav_posllh(const uint8_t *p) {
  chMtxLock(&gps_mutex);

  gps_state.itow_ms          = unpack_u32(&p[0]);
  int32_t lon_raw            = unpack_i32(&p[4]);
  int32_t lat_raw            = unpack_i32(&p[8]);
  int32_t height_raw         = unpack_i32(&p[12]);
  int32_t hmsl_raw           = unpack_i32(&p[16]);
  uint32_t hacc_raw          = unpack_u32(&p[20]);
  uint32_t vacc_raw          = unpack_u32(&p[24]);

  gps_state.lat_raw_1e7      = lat_raw;
  gps_state.lon_raw_1e7      = lon_raw;
  gps_state.latitude_deg     = (double)lat_raw * 1e-7;
  gps_state.longitude_deg    = (double)lon_raw * 1e-7;
  gps_state.altitude_ellip_m = (float)height_raw * 0.001f;
  gps_state.altitude_msl_m   = (float)hmsl_raw * 0.001f;
  gps_state.hacc_m           = (float)hacc_raw * 0.001f;
  gps_state.vacc_m           = (float)vacc_raw * 0.001f;

  gps_state.protocol         = GPS_PROTO_UBX;
  gps_state.connected        = true;
  gps_state.packets_received++;
  gps_state.last_packet_time = chVTGetSystemTime();
  rate_packet_count++;

  /* Pass high-precision PVT data into Position Kalman Filter (5Hz) */
  static uint32_t last_pvt_us = 0;
  uint32_t now_pvt_us = hrt_micros();
  float dt_pvt = (last_pvt_us > 0) ? ((float)(now_pvt_us - last_pvt_us) * 1e-6f) : 0.20f;
  if (dt_pvt <= 0.0f || dt_pvt > 1.0f) {
    dt_pvt = 0.20f;
  }
  last_pvt_us = now_pvt_us;

  if (gps_state.fix_ok && (gps_state.fix_type >= GPS_FIX_3D)) {
    /* Auto-set Home on initial good 3D fix with hAcc < 2.5m */
    position_state_t cur_pos;
    if (position_kf_get_state(&cur_pos)) {
      if (!cur_pos.home_set && gps_state.hacc_m < 2.5f) {
        position_kf_set_home(gps_state.lat_raw_1e7, gps_state.lon_raw_1e7);
      }
    }
    position_kf_update_gps(gps_state.lat_raw_1e7, gps_state.lon_raw_1e7,
                           gps_state.vel_ned[0], gps_state.vel_ned[1],
                           gps_state.hacc_m, gps_state.sacc_m_s,
                           dt_pvt);
  }

  chMtxUnlock(&gps_mutex);
}

/**
 * @brief Parses decoded UBX-NAV-STATUS message (16 bytes).
 */
static void parse_ubx_nav_status(const uint8_t *p) {
  chMtxLock(&gps_mutex);

  uint8_t fix_type_raw = p[4];
  uint8_t flags        = p[5];

  gps_state.fix_ok = (flags & 0x01) ? true : false;
  switch (fix_type_raw) {
    case 2: gps_state.fix_type = GPS_FIX_2D; break;
    case 3: gps_state.fix_type = GPS_FIX_3D; break;
    case 4: gps_state.fix_type = GPS_FIX_DGPS; break;
    case 1: gps_state.fix_type = GPS_FIX_DEAD_RECKON; break;
    default: gps_state.fix_type = GPS_FIX_NONE; break;
  }

  chMtxUnlock(&gps_mutex);
}

/**
 * @brief Dispatches a fully validated UBX frame.
 */
static void dispatch_ubx_frame(uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, uint16_t len) {
  if (msg_class == UBX_CLASS_NAV) {
    if (msg_id == UBX_NAV_PVT && len >= 92) {
      has_nav_pvt = true;
      parse_ubx_nav_pvt(payload);
    } else if (msg_id == UBX_NAV_POSLLH && len >= 28) {
      if (!has_nav_pvt) {
        parse_ubx_nav_posllh(payload);
      }
    } else if (msg_id == UBX_NAV_STATUS && len >= 16) {
      if (!has_nav_pvt) {
        parse_ubx_nav_status(payload);
      }
    }
  }
}

/**
 * @brief Parses a complete NMEA line ($GPGGA, $GNGGA, $GPRMC, $GNRMC).
 */
static void parse_nmea_sentence(char *line) {
  /* Fast sanity check: line must start with a valid NMEA GNSS talker ID */
  if (strncmp(line, "$GP", 3) != 0 && strncmp(line, "$GN", 3) != 0 &&
      strncmp(line, "$GL", 3) != 0 && strncmp(line, "$GA", 3) != 0 &&
      strncmp(line, "$GB", 3) != 0 && strncmp(line, "$BD", 3) != 0) {
    return; /* Not a recognized GNSS sentence or noise from binary stream */
  }

  /* Verify checksum if present */
  char *star = strchr(line, '*');
  if (star != NULL) {
    uint8_t calc_crc = 0;
    for (char *c = line + 1; c < star; c++) {
      calc_crc ^= (uint8_t)(*c);
    }
    uint8_t recv_crc = parse_hex2(star + 1);
    if (calc_crc != recv_crc) {
      gps_state.checksum_errors++;
      return;
    }
    *star = '\0'; /* Terminate payload before checksum */
  }

  /* Tokenize fields by comma */
  char *tokens[20];
  uint8_t token_count = 0;
  char *ptr = line;

  while (token_count < 20) {
    tokens[token_count++] = ptr;
    char *comma = strchr(ptr, ',');
    if (comma == NULL) {
      break;
    }
    *comma = '\0';
    ptr = comma + 1;
  }

  if (token_count < 3) {
    return;
  }

  /* $..GGA: Global Positioning System Fix Data */
  if (strstr(tokens[0], "GGA") != NULL && token_count >= 10) {
    chMtxLock(&gps_mutex);

    /* Token 1: UTC Time hhmmss.sss */
    if (strlen(tokens[1]) >= 6) {
      gps_state.hour = (uint8_t)((tokens[1][0] - '0') * 10 + (tokens[1][1] - '0'));
      gps_state.min  = (uint8_t)((tokens[1][2] - '0') * 10 + (tokens[1][3] - '0'));
      gps_state.sec  = (uint8_t)((tokens[1][4] - '0') * 10 + (tokens[1][5] - '0'));
    }

    /* Token 2: Lat ddmm.mmmm & Token 3: N/S */
    if (strlen(tokens[2]) >= 4) {
      double raw_lat = parse_double(tokens[2]);
      int deg = (int)(raw_lat / 100.0);
      double min = raw_lat - (deg * 100.0);
      double lat = deg + (min / 60.0);
      if (tokens[3][0] == 'S') lat = -lat;
      gps_state.latitude_deg = lat;
      gps_state.lat_raw_1e7 = (int32_t)(lat * 1e7);
    }

    /* Token 4: Lon dddmm.mmmm & Token 5: E/W */
    if (strlen(tokens[4]) >= 5) {
      double raw_lon = parse_double(tokens[4]);
      int deg = (int)(raw_lon / 100.0);
      double min = raw_lon - (deg * 100.0);
      double lon = deg + (min / 60.0);
      if (tokens[5][0] == 'W') lon = -lon;
      gps_state.longitude_deg = lon;
      gps_state.lon_raw_1e7 = (int32_t)(lon * 1e7);
    }

    /* Token 6: Fix Quality */
    uint8_t fix_q = (uint8_t)parse_u32(tokens[6]);
    switch (fix_q) {
      case 1: gps_state.fix_type = GPS_FIX_3D; gps_state.fix_ok = true; break;
      case 2: gps_state.fix_type = GPS_FIX_DGPS; gps_state.fix_ok = true; break;
      case 4: gps_state.fix_type = GPS_FIX_RTK_FIXED; gps_state.fix_ok = true; break;
      case 5: gps_state.fix_type = GPS_FIX_RTK_FLOAT; gps_state.fix_ok = true; break;
      default: gps_state.fix_type = GPS_FIX_NONE; gps_state.fix_ok = false; break;
    }

    /* Token 7: Satellites in view */
    gps_state.satellites_used = (uint8_t)parse_u32(tokens[7]);

    /* Token 8: HDOP */
    gps_state.hdop = (float)parse_double(tokens[8]);

    /* Token 9: Altitude MSL */
    gps_state.altitude_msl_m = (float)parse_double(tokens[9]);

    gps_state.protocol = GPS_PROTO_NMEA;
    gps_state.connected = true;
    gps_state.packets_received++;
    gps_state.last_packet_time = chVTGetSystemTime();
    rate_packet_count++;

    static uint32_t last_gga_us = 0;
    uint32_t now_gga_us = hrt_micros();
    float dt_gga = (last_gga_us > 0U) ? ((float)(now_gga_us - last_gga_us) * 1e-6f) : 0.20f;
    if (dt_gga <= 0.0f || dt_gga > 1.0f) dt_gga = 0.20f;
    last_gga_us = now_gga_us;

    if (gps_state.fix_ok && (gps_state.fix_type >= GPS_FIX_3D)) {
      float est_hacc = (gps_state.hdop > 0.1f) ? (gps_state.hdop * 1.5f) : 2.0f;
      position_state_t cur_pos;
      if (position_kf_get_state(&cur_pos) && !cur_pos.home_set && est_hacc < 6.0f) {
        position_kf_set_home(gps_state.lat_raw_1e7, gps_state.lon_raw_1e7);
      }
      float hdg_rad = gps_state.heading_deg * (3.14159265f / 180.0f);
      float vn = gps_state.ground_speed_m_s * cosf(hdg_rad);
      float ve = gps_state.ground_speed_m_s * sinf(hdg_rad);
      position_kf_update_gps(gps_state.lat_raw_1e7, gps_state.lon_raw_1e7,
                             vn, ve, est_hacc, 0.5f, dt_gga);
    }

    chMtxUnlock(&gps_mutex);
  }
  /* $..RMC: Recommended Minimum Specific GNSS Data */
  else if (strstr(tokens[0], "RMC") != NULL && token_count >= 9) {
    chMtxLock(&gps_mutex);

    /* Token 2: Status 'A' = Valid, 'V' = Warning / Void */
    if (tokens[2][0] == 'A') {
      gps_state.fix_ok = true;
      if (gps_state.fix_type == GPS_FIX_NONE) {
        gps_state.fix_type = GPS_FIX_2D;
      }
    } else if (tokens[2][0] == 'V') {
      gps_state.fix_ok = false;
      gps_state.fix_type = GPS_FIX_NONE;
    }

    /* Token 7: Speed over ground in knots (1 knot = 0.514444 m/s) */
    gps_state.ground_speed_m_s = (float)parse_double(tokens[7]) * 0.514444f;

    /* Token 8: Track angle in degrees */
    float heading = (float)parse_double(tokens[8]);
    if (heading < 0.0f) {
      heading += 360.0f;
    } else if (heading >= 360.0f) {
      heading -= 360.0f;
    }
    gps_state.heading_deg = heading;

    /* Token 9: Date ddmmyy */
    if (token_count >= 10 && strlen(tokens[9]) >= 6) {
      gps_state.day   = (uint8_t)((tokens[9][0] - '0') * 10 + (tokens[9][1] - '0'));
      gps_state.month = (uint8_t)((tokens[9][2] - '0') * 10 + (tokens[9][3] - '0'));
      gps_state.year  = (uint16_t)(2000 + (tokens[9][4] - '0') * 10 + (tokens[9][5] - '0'));
    }

    gps_state.protocol = GPS_PROTO_NMEA;
    gps_state.connected = true;
    gps_state.last_packet_time = chVTGetSystemTime();

    chMtxUnlock(&gps_mutex);
  }
}

/**
 * @brief Streams individual byte into dual UBX / NMEA parsers.
 */
static void gps_parse_byte(uint8_t c) {
  /*
   * 1. NMEA ASCII Stream Processing
   */
  if (c == '$') {
    nmea_idx = 0;
    nmea_line[nmea_idx++] = (char)c;
    nmea_collecting = true;
  } else if (nmea_collecting) {
    if (c == '\r' || c == '\n') {
      if (nmea_idx > 4 && nmea_idx < NMEA_MAX_LINE) {
        nmea_line[nmea_idx] = '\0';
        parse_nmea_sentence(nmea_line);
      }
      nmea_collecting = false;
    } else {
      if (nmea_idx < (NMEA_MAX_LINE - 1)) {
        nmea_line[nmea_idx++] = (char)c;
      } else {
        nmea_collecting = false; /* Overflow */
      }
    }
  }

  /*
   * 2. UBX Binary Stream Processing
   */
  switch (ubx_state) {
    case UBX_STATE_IDLE:
      if (c == UBX_SYNC1) {
        ubx_state = UBX_STATE_SYNC2;
      }
      break;

    case UBX_STATE_SYNC2:
      if (c == UBX_SYNC2) {
        ubx_state = UBX_STATE_CLASS;
        ubx_ck_a = 0;
        ubx_ck_b = 0;
      } else if (c != UBX_SYNC1) {
        ubx_state = UBX_STATE_IDLE;
      }
      break;

    case UBX_STATE_CLASS:
      ubx_class = c;
      ubx_checksum(c, &ubx_ck_a, &ubx_ck_b);
      ubx_state = UBX_STATE_ID;
      break;

    case UBX_STATE_ID:
      ubx_id = c;
      ubx_checksum(c, &ubx_ck_a, &ubx_ck_b);
      ubx_state = UBX_STATE_LEN_L;
      break;

    case UBX_STATE_LEN_L:
      ubx_len = c;
      ubx_checksum(c, &ubx_ck_a, &ubx_ck_b);
      ubx_state = UBX_STATE_LEN_H;
      break;

    case UBX_STATE_LEN_H:
      ubx_len |= ((uint16_t)c << 8);
      ubx_checksum(c, &ubx_ck_a, &ubx_ck_b);
      ubx_idx = 0;
      if (ubx_len > UBX_MAX_PAYLOAD) {
        ubx_state = UBX_STATE_IDLE; /* Payload exceeds buffer */
      } else if (ubx_len == 0) {
        ubx_state = UBX_STATE_CK_A;
      } else {
        ubx_state = UBX_STATE_PAYLOAD;
      }
      break;

    case UBX_STATE_PAYLOAD:
      ubx_payload[ubx_idx++] = c;
      ubx_checksum(c, &ubx_ck_a, &ubx_ck_b);
      if (ubx_idx >= ubx_len) {
        ubx_state = UBX_STATE_CK_A;
      }
      break;

    case UBX_STATE_CK_A:
      if (c == ubx_ck_a) {
        ubx_state = UBX_STATE_CK_B;
      } else {
        gps_state.checksum_errors++;
        ubx_state = UBX_STATE_IDLE;
      }
      break;

    case UBX_STATE_CK_B:
      if (c == ubx_ck_b) {
        dispatch_ubx_frame(ubx_class, ubx_id, ubx_payload, ubx_len);
      } else {
        gps_state.checksum_errors++;
      }
      ubx_state = UBX_STATE_IDLE;
      break;

    default:
      ubx_state = UBX_STATE_IDLE;
      break;
  }
}

/**
 * @brief GPS Background Decoder & Auto-Baud Detection Thread.
 */
static THD_FUNCTION(GPS_Thread, arg) {
  (void)arg;
  chRegSetThreadName("gps_decoder");

  uint32_t last_packets = 0;
  systime_t last_baud_check = chVTGetSystemTime();
  rate_last_time = chVTGetSystemTime();

  /* Send initial configuration */
  gps_send_ubx_cfg();

  while (!chThdShouldTerminateX()) {
    /* Efficiently drain up to 256 incoming bytes per wakeup from UART4 queue */
    uint16_t rx_budget = 256U;
    msg_t c = chnGetTimeout(&SD4, TIME_MS2I(20));
    while (c >= Q_OK && rx_budget > 0U) {
      gps_parse_byte((uint8_t)c);
      rx_budget--;
      if (rx_budget > 0U) {
        c = chnGetTimeout(&SD4, TIME_IMMEDIATE);
      }
    }
    if (rx_budget == 0U) {
      /* Yield to lower-priority threads (main/IWDG) if UART4 RX is flooded */
      chThdSleepMilliseconds(1);
    }

    systime_t now = chVTGetSystemTime();

    /* 1. Calculate measurement update rate (Hz) every 1 second */
    if (chVTTimeElapsedSinceX(rate_last_time) >= TIME_MS2I(1000)) {
      chMtxLock(&gps_mutex);
      gps_state.rate_hz = (uint16_t)rate_packet_count;
      rate_packet_count = 0;
      rate_last_time = now;

      /* Link timeout check */
      if (chVTTimeElapsedSinceX(gps_state.last_packet_time) > TIME_MS2I(GPS_TIMEOUT_MS)) {
        gps_state.connected = false;
        gps_state.fix_ok = false;
      }
      chMtxUnlock(&gps_mutex);
    }

    /* 2. Auto-baud detection: If no valid packets in 3 seconds, cycle baud rate */
    if (chVTTimeElapsedSinceX(last_baud_check) >= TIME_MS2I(3000)) {
      last_baud_check = now;

      chMtxLock(&gps_mutex);
      uint32_t current_packets = gps_state.packets_received;
      chMtxUnlock(&gps_mutex);

      if (current_packets == last_packets) {
        /* No packets received on current baud rate -> switch to next */
        baud_index = (baud_index + 1) % BAUD_TABLE_SIZE;
        gps_set_baudrate(baud_table[baud_index]);
        gps_send_ubx_cfg();
      }
      last_packets = current_packets;
    }
  }
}

/*
 * Public API Functions
 */

bool gps_init(void) {
  chMtxObjectInit(&gps_mutex);
  memset(&gps_state, 0, sizeof(gps_state));

  gps_state.baudrate = GPS_DEFAULT_BAUD;
  gps_state.protocol = GPS_PROTO_NONE;
  gps_state.fix_type = GPS_FIX_NONE;

  /* Start ChibiOS Serial Driver SD4 on UART4 (PA0 TX / PA1 RX) */
  sdStart(&SD4, &gps_serial_cfg);

  /* Start background GPS thread */
  chThdCreateStatic(waGPSThread, sizeof(waGPSThread), NORMALPRIO + 3, GPS_Thread, NULL);

  gps_initialized = true;
  return true;
}

void gps_get_data(gps_data_t *dest) {
  if (dest == NULL) return;

  chMtxLock(&gps_mutex);
  memcpy(dest, &gps_state, sizeof(gps_data_t));
  chMtxUnlock(&gps_mutex);
}

bool gps_set_baudrate(uint32_t baud) {
  if (baud < 4800 || baud > 921600) {
    return false;
  }

  chMtxLock(&gps_mutex);
  sdStop(&SD4);
  gps_serial_cfg.speed = baud;
  sdStart(&SD4, &gps_serial_cfg);
  gps_state.baudrate = baud;

  /* Keep auto-baud index synchronized with active rate */
  for (uint8_t i = 0; i < BAUD_TABLE_SIZE; i++) {
    if (baud_table[i] == baud) {
      baud_index = i;
      break;
    }
  }
  chMtxUnlock(&gps_mutex);

  return true;
}

const char *gps_get_fix_name(gps_fix_type_t fix) {
  switch (fix) {
    case GPS_FIX_NONE:        return "NO_FIX";
    case GPS_FIX_DEAD_RECKON: return "DR_ONLY";
    case GPS_FIX_2D:          return "2D_FIX";
    case GPS_FIX_3D:          return "3D_FIX";
    case GPS_FIX_DGPS:        return "DGPS_3D";
    case GPS_FIX_RTK_FLOAT:   return "RTK_FLOAT";
    case GPS_FIX_RTK_FIXED:   return "RTK_FIXED";
    default:                  return "UNKNOWN";
  }
}

const char *gps_get_proto_name(gps_protocol_t proto) {
  switch (proto) {
    case GPS_PROTO_UBX:  return "UBX";
    case GPS_PROTO_NMEA: return "NMEA";
    default:             return "NONE";
  }
}
