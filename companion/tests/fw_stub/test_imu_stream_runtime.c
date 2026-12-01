/* Host test of the REAL firmware imu_stream.c runtime (producer + USB thread loop body). */
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "imu_stream.h"
#include "hal.h"
systime_t stub_now_ms = 1;
static USBDriver usb = { USB_ACTIVE };
static const SerialUSBConfig cfg = { &usb };
SerialUSBDriver SDU1 = { &cfg };
static uint8_t out[1 << 20]; static size_t out_len = 0;
size_t chnWriteTimeout(SerialUSBDriver *d, const uint8_t *b, size_t n, sysinterval_t t) {
  (void)d; (void)t; memcpy(&out[out_len], b, n); out_len += n; return n; }
static void (*thread_fn)(void *) = 0;
static jmp_buf escape; static int sleeps_left = 0;
void stub_sleep_ms(uint32_t ms) { stub_now_ms += ms; if (--sleeps_left < 0) longjmp(escape, 1); }
void *chThdCreateStatic(void *wa, size_t sz, int p, void (*fn)(void *), void *a) {
  (void)wa; (void)sz; (void)p; (void)a; thread_fn = fn; return 0; }
static void run_thread_steps(int n) { sleeps_left = n; if (!setjmp(escape)) thread_fn(0); }
int main(void) {
  imu_stream_init();
  float g[3] = {0.1f, 0.2f, 0.3f};
  /* off: pushes are ignored */
  for (int i = 0; i < 10; i++) { float a[3] = {0, 0, -9.8f}; imu_stream_push(1000u * i, a, g, 30, true, true, NULL); }
  run_thread_steps(2);
  if (out_len != 0) { printf("FAIL off\n"); return 1; }
  /* 200 Hz = average of 5 samples; time crosses the 32-bit microsecond wrap */
  if (!imu_stream_set_rate(200) || imu_stream_set_rate(300)) { printf("FAIL rate\n"); return 1; }
  uint32_t t = 0xFFFFFFFFu - 2500u;
  for (int i = 0; i < 20; i++) {
    float a[3] = {(float)i, 0, -9.8f};
    float att[3] = {0.1f, -0.2f, 0.01f * (float)i};
    imu_stream_push(t, a, g, 30, true, true, att);
    t += 1000u;
  }
  run_thread_steps(2);
  fwrite(out, 1, out_len, stdout);
  /* keep-alive: after > 5 s without imu_stream_set_rate the stream must stop */
  run_thread_steps(2700);
  if (imu_stream_is_active()) { fprintf(stderr, "FAIL keepalive\n"); return 1; }
  return 0;
}
