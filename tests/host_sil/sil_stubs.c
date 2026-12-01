#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "usbcfg.h"
#include "fram.h"
#include "px4io.h"
#include "pwm_aux.h"
#include "mpu6000.h"
#include "battery.h"
#include "buzzer.h"
#include "rgbled.h"
#include "logger.h"
#include "sdcard.h"
#include "gps.h"
#include "telemetry.h"
#include "i2c_bus.h"
#include "ist8310.h"
#include "hmc5883l.h"
#include "hrt.h"
#include "mahony_ahrs.h"
#include "ms5611.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/* -------------------------------------------------------------------------
 * Simulated Time & HRT & DWT
 * ------------------------------------------------------------------------- */
uint32_t sil_sim_time_ms = 0;
uint64_t sil_sim_time_us = 0;
DWT_Type sil_dwt = { 0 };

void NVIC_SystemReset(void) {}

void sil_advance_time_ms(uint32_t ms) {
  sil_sim_time_ms += ms;
  sil_sim_time_us += (uint64_t)ms * 1000ULL;
  sil_dwt.CYCCNT += ms * 168000U;
}

void hrt_init(void) {}
uint32_t hrt_micros(void) { return (uint32_t)sil_sim_time_us; }
uint64_t hrt_micros64(void) { return sil_sim_time_us; }
uint32_t hrt_micros_isr(void) { return (uint32_t)sil_sim_time_us; }

/* -------------------------------------------------------------------------
 * Simulated USB CDC & chprintf
 * ------------------------------------------------------------------------- */
static USBDriver sil_usbd = { USB_ACTIVE };
const USBConfig usbcfg = { 0 };
SerialUSBConfig serusbcfg = { &sil_usbd };
SerialUSBDriver SDU1 = { NULL, &serusbcfg, {0}, {0} };

bool sil_usb_stalled = false;
char sil_usb_tx_buf[65536];
size_t sil_usb_tx_len = 0;

static char sil_usb_rx_buf[4096];
static size_t sil_usb_rx_head = 0;
static size_t sil_usb_rx_tail = 0;

void sil_usb_reset_io(void) {
  sil_usb_tx_len = 0;
  sil_usb_tx_buf[0] = '\0';
  sil_usb_rx_head = 0;
  sil_usb_rx_tail = 0;
  sil_usb_stalled = false;
  sil_usbd.state = USB_ACTIVE;
}

void sil_usb_rx_push(const char *str) {
  while (*str) {
    size_t next = (sil_usb_rx_head + 1) % sizeof(sil_usb_rx_buf);
    if (next != sil_usb_rx_tail) {
      sil_usb_rx_buf[sil_usb_rx_head] = *str++;
      sil_usb_rx_head = next;
    } else {
      break;
    }
  }
}

msg_t obqPutTimeout(output_queue_t *oqp, uint8_t b, sysinterval_t timeout) {
  (void)oqp; (void)timeout;
  if (sil_usb_stalled) return Q_TIMEOUT;
  if (sil_usb_tx_len + 1 < sizeof(sil_usb_tx_buf)) {
    sil_usb_tx_buf[sil_usb_tx_len++] = (char)b;
    sil_usb_tx_buf[sil_usb_tx_len] = '\0';
  }
  return Q_OK;
}

size_t obqWriteTimeout(output_queue_t *oqp, const uint8_t *bp, size_t n, sysinterval_t timeout) {
  (void)oqp; (void)timeout;
  if (sil_usb_stalled) return 0;
  size_t avail = sizeof(sil_usb_tx_buf) - 1 - sil_usb_tx_len;
  size_t copy = (n < avail) ? n : avail;
  if (copy > 0) {
    memcpy(&sil_usb_tx_buf[sil_usb_tx_len], bp, copy);
    sil_usb_tx_len += copy;
    sil_usb_tx_buf[sil_usb_tx_len] = '\0';
  }
  return copy;
}

msg_t chnGetTimeout(void *ip, sysinterval_t timeout) {
  (void)ip; (void)timeout;
  if (sil_usb_rx_tail == sil_usb_rx_head) return Q_TIMEOUT;
  uint8_t b = (uint8_t)sil_usb_rx_buf[sil_usb_rx_tail];
  sil_usb_rx_tail = (sil_usb_rx_tail + 1) % sizeof(sil_usb_rx_buf);
  return (msg_t)b;
}

size_t chnReadTimeout(void *ip, uint8_t *bp, size_t n, sysinterval_t timeout) {
  (void)ip; (void)timeout;
  size_t count = 0;
  while (count < n && sil_usb_rx_tail != sil_usb_rx_head) {
    bp[count++] = (uint8_t)sil_usb_rx_buf[sil_usb_rx_tail];
    sil_usb_rx_tail = (sil_usb_rx_tail + 1) % sizeof(sil_usb_rx_buf);
  }
  return count;
}

size_t chnWriteTimeout(void *ip, const uint8_t *bp, size_t n, sysinterval_t timeout) {
  (void)ip;
  return obqWriteTimeout(NULL, bp, n, timeout);
}

int chprintf(BaseSequentialStream *chp, const char *fmt, ...) {
  char tmp[1024];
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  if (len > 0 && chp && chp->vmt && chp->vmt->write) {
    chp->vmt->write(chp, (const uint8_t *)tmp, (size_t)len);
  } else if (len > 0) {
    obqWriteTimeout(NULL, (const uint8_t *)tmp, (size_t)len, TIME_IMMEDIATE);
  }
  return len;
}

int chsnprintf(char *str, size_t size, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(str, size, fmt, ap);
  va_end(ap);
  return len;
}

/* -------------------------------------------------------------------------
 * Simulated 32KB FRAM (FM25V02A)
 * ------------------------------------------------------------------------- */
uint8_t sil_fram_mem[32768];
bool sil_fram_ok = true;

void sil_fram_reset(void) {
  memset(sil_fram_mem, 0xFF, sizeof(sil_fram_mem));
  sil_fram_ok = true;
}

bool fram_init(void) { return sil_fram_ok; }
bool fram_is_healthy(void) { return sil_fram_ok; }
bool fram_is_present(void) { return sil_fram_ok; }
bool fram_read(uint16_t addr, void *buf, size_t len) {
  if (!sil_fram_ok || !buf || (uint32_t)addr + len > sizeof(sil_fram_mem)) return false;
  memcpy(buf, &sil_fram_mem[addr], len);
  return true;
}
bool fram_write(uint16_t addr, const void *buf, size_t len) {
  if (!sil_fram_ok || !buf || (uint32_t)addr + len > sizeof(sil_fram_mem)) return false;
  memcpy(&sil_fram_mem[addr], buf, len);
  return true;
}
bool fram_verify_id(void) { return sil_fram_ok; }

/* -------------------------------------------------------------------------
 * Simulated PX4IO Coprocessor
 * ------------------------------------------------------------------------- */
px4io_status_t sil_io_status;
uint16_t sil_io_pwm[8] = {900, 900, 900, 900, 900, 900, 900, 900};

void px4io_get_status(px4io_status_t *out) {
  if (out) memcpy(out, &sil_io_status, sizeof(px4io_status_t));
}
void px4io_set_pwm(const uint16_t *pwm8) {
  if (pwm8) memcpy(sil_io_pwm, pwm8, sizeof(sil_io_pwm));
}
void px4io_set_channel(uint8_t ch, uint16_t pulse_us) {
  if (ch >= 1 && ch <= 8) sil_io_pwm[ch - 1] = pulse_us;
}
bool px4io_arm(void) { sil_io_status.armed = true; return true; }
bool px4io_disarm(void) {
  sil_io_status.armed = false;
  for (int i = 0; i < 8; i++) sil_io_pwm[i] = 900;
  return true;
}
bool px4io_force_safety_off(void) { sil_io_status.safety_off = true; return true; }
bool px4io_force_safety_on(void) { sil_io_status.safety_off = false; sil_io_status.armed = false; return true; }
bool px4io_is_armed(void) { return sil_io_status.armed; }
void px4io_disarm_all(void) { for (int i = 0; i < 8; i++) sil_io_pwm[i] = 900; }

/* -------------------------------------------------------------------------
 * Simulated PWM AUX
 * ------------------------------------------------------------------------- */
uint16_t sil_aux_pwm[6] = {900, 900, 900, 900, 900, 900};
void pwm_aux_set_all(const uint16_t *pwm6) { if (pwm6) memcpy(sil_aux_pwm, pwm6, sizeof(sil_aux_pwm)); }
void pwm_aux_set_channel(uint8_t ch, uint16_t pulse_us) { if (ch >= 1 && ch <= 6) sil_aux_pwm[ch - 1] = pulse_us; }
void pwm_aux_set_pulse(uint8_t ch, uint16_t pulse_us) { if (ch >= 1 && ch <= 6) sil_aux_pwm[ch - 1] = pulse_us; }
void pwm_aux_disarm_all(void) { for (int i = 0; i < 6; i++) sil_aux_pwm[i] = 900; }
void pwm_aux_get_all(uint16_t *pwm6) { if (pwm6) memcpy(pwm6, sil_aux_pwm, sizeof(sil_aux_pwm)); }

/* -------------------------------------------------------------------------
 * Simulated MPU-6000
 * ------------------------------------------------------------------------- */
mpu6000_health_t sil_mpu_health = { .is_healthy = true };
uint32_t sil_mpu_samples = 1000;
mpu6000_data_t sil_mpu_data;

void mpu6000_get_health(mpu6000_health_t *out) { if (out) memcpy(out, &sil_mpu_health, sizeof(mpu6000_health_t)); }
uint32_t mpu6000_get_sample_count(void) { return sil_mpu_samples; }
void mpu6000_set_accel_calib(const float bias[3], const float scale[3]) { (void)bias; (void)scale; }
void mpu6000_set_gyro_calib(const float bias_dps[3]) { (void)bias_dps; }
void mpu6000_get_gyro_calib(float bias_dps[3]) { if (bias_dps) { bias_dps[0] = 0.0f; bias_dps[1] = 0.0f; bias_dps[2] = 0.0f; } }
msg_t mpu6000_calibrate_gyro(uint16_t num_samples) { (void)num_samples; return MSG_OK; }
void mpu6000_get_data(mpu6000_data_t *out) { if (out) memcpy(out, &sil_mpu_data, sizeof(mpu6000_data_t)); }

/* -------------------------------------------------------------------------
 * Simulated Battery, Buzzer, RGBLED, Logger, SDCard, GPS, Telem, Mag
 * ------------------------------------------------------------------------- */
bool sil_batt_critical = false;
battery_data_t sil_batt_data = { .connected = true, .voltage_v = 16.2f, .cell_count = 4, .percentage = 90 };
bool battery_is_critical(void) { return sil_batt_critical; }
void battery_get_data(battery_data_t *out) { if (out) memcpy(out, &sil_batt_data, sizeof(battery_data_t)); }
const char *battery_get_status_name(battery_status_t st) { (void)st; return "OK"; }

void buzzer_play_tone(uint16_t freq_hz, uint16_t duration_ms) { (void)freq_hz; (void)duration_ms; }
void buzzer_play_tune(buzzer_tune_t tune) { (void)tune; }
void buzzer_stop(void) {}
void rgbled_set_status(rgbled_status_t status) { (void)status; }

void logger_start_new_log(void) {}
void logger_stop(void) {}
bool logger_is_logging(void) { return false; }
void logger_get_stats(logger_stats_t *out) { if (out) memset(out, 0, sizeof(logger_stats_t)); }
bool logger_log_event(const char *event_str) { (void)event_str; return true; }
void logger_flush(void) {}

static sdcard_info_t sil_sd_info = {0};
bool sdcard_is_mounted(void) { return false; }
const sdcard_info_t* sdcard_get_info(void) { return &sil_sd_info; }
void sdcard_list_files(BaseSequentialStream *chp) { (void)chp; }
bool sdcard_delete_file(const char *name) { (void)name; return false; }

void gps_get_data(gps_data_t *out) { if (out) memset(out, 0, sizeof(gps_data_t)); }
const char *gps_get_fix_name(gps_fix_type_t fix) { (void)fix; return "NO_FIX"; }
const char *gps_get_proto_name(gps_protocol_t proto) { (void)proto; return "UBX"; }
bool gps_set_baudrate(uint32_t baud) { (void)baud; return true; }

void telemetry_get_stats(telemetry_stats_t *out) { if (out) memset(out, 0, sizeof(telemetry_stats_t)); }
bool telemetry_set_baudrate(uint8_t port, uint32_t baud) { (void)port; (void)baud; return true; }
void telemetry_send_test(uint8_t port) { (void)port; }
size_t telemetry_print(uint8_t port, const char *str) { (void)port; return str ? strlen(str) : 0; }

void i2c_bus_scan_external(BaseSequentialStream *chp) { (void)chp; }
void i2c_bus_scan_and_print(BaseSequentialStream *chp, uint8_t bus_num) { (void)chp; (void)bus_num; }
void ist8310_set_offsets(float x, float y, float z) { (void)x; (void)y; (void)z; }
void hmc5883l_set_offsets(float x, float y, float z) { (void)x; (void)y; (void)z; }
void hmc5883l_set_rotation(uint8_t rot) { (void)rot; }
bool ist8310_is_healthy(void) { return true; }
bool ist8310_is_online(void) { return true; }
uint8_t ist8310_get_device_id(void) { return 0x10; }
uint32_t ist8310_get_sample_count(void) { return 100; }
msg_t ist8310_read(ist8310_data_t *data) { if (data) memset(data, 0, sizeof(*data)); return MSG_OK; }
bool hmc5883l_is_healthy(void) { return false; }
bool hmc5883l_is_online(void) { return false; }
static hmc5883l_diag_t sil_hmc_diag = {0};
const hmc5883l_diag_t *hmc5883l_get_diag(void) { return &sil_hmc_diag; }
void ist8310_get_data(ist8310_data_t *out) { if (out) memset(out, 0, sizeof(ist8310_data_t)); }
void hmc5883l_get_data(hmc5883l_data_t *out) { if (out) memset(out, 0, sizeof(hmc5883l_data_t)); }

void ms5611_get_data(ms5611_data_t *out) { if (out) memset(out, 0, sizeof(ms5611_data_t)); }
const char *ms5611_get_type_name(void) { return "MS5611"; }

/* ---- TELEM1 loopback for MAVLink service tests ---- */
SerialDriver SD2 = { { 256U } };
uint8_t sil_telem_rx[2048]; size_t sil_telem_rx_len = 0, sil_telem_rx_pos = 0;
uint8_t sil_telem_tx[16384]; size_t sil_telem_tx_len = 0;
size_t telemetry_read(uint8_t port, uint8_t *buffer, size_t max_len, sysinterval_t timeout) {
  (void)port; (void)timeout; size_t n = 0;
  while (n < max_len && sil_telem_rx_pos < sil_telem_rx_len) buffer[n++] = sil_telem_rx[sil_telem_rx_pos++];
  return n;
}
size_t telemetry_write(uint8_t port, const uint8_t *data, size_t len) {
  (void)port; if (sil_telem_tx_len + len > sizeof(sil_telem_tx)) sil_telem_tx_len = 0;
  memcpy(&sil_telem_tx[sil_telem_tx_len], data, len); sil_telem_tx_len += len; return len;
}

/* ---- imu_stream (companion USB IMU stream) stubs: CLI links against these ---- */
#include "imu_stream.h"
static uint16_t sil_imu_stream_rate = 0;
bool imu_stream_set_rate(uint16_t hz) {
  if (hz != 0 && hz != 100 && hz != 200 && hz != 250 && hz != 500 && hz != 1000) return false;
  sil_imu_stream_rate = hz; return true;
}
bool imu_stream_is_active(void) { return sil_imu_stream_rate != 0; }
void imu_stream_get_stats(imu_stream_stats_t *out) {
  if (out) { memset(out, 0, sizeof(*out)); out->rate_hz = sil_imu_stream_rate; }
}
