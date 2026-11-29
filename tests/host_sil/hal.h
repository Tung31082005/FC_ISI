#ifndef HOST_SIL_HAL_H
#define HOST_SIL_HAL_H

#include "ch.h"

struct BaseSequentialStreamVMT {
  size_t instance_offset;
  size_t (*write)(void *instance, const uint8_t *bp, size_t n);
  size_t (*read)(void *instance, uint8_t *bp, size_t n);
  msg_t  (*put)(void *instance, uint8_t b);
  msg_t  (*get)(void *instance);
};

typedef struct {
  const struct BaseSequentialStreamVMT *vmt;
} BaseSequentialStream;

#define USB_UNINIT  0
#define USB_STOP    1
#define USB_READY   2
#define USB_SELECTED 3
#define USB_ACTIVE  4

typedef struct {
  int state;
} USBDriver;

typedef struct {
  int dummy;
} USBConfig;

typedef struct {
  USBDriver *usbp;
} SerialUSBConfig;

typedef struct {
  uint8_t dummy;
} output_queue_t;

typedef struct {
  const struct BaseSequentialStreamVMT *vmt;
  const SerialUSBConfig *config;
  output_queue_t obqueue;
  output_queue_t ibqueue;
} SerialUSBDriver;

/* Minimal SerialDriver for TELEM1 (SD2) output-queue room checks */
typedef struct { size_t empty; } sil_oqueue_t;
typedef struct { sil_oqueue_t oqueue; } SerialDriver;
extern SerialDriver SD2;
static inline size_t oqGetEmptyI(sil_oqueue_t *q) { return q->empty; }

typedef struct { int dummy; } I2CDriver;
typedef struct { int dummy; } SPIDriver;
typedef uint32_t i2cflags_t;

typedef struct { uint32_t CYCCNT; } DWT_Type;
extern DWT_Type sil_dwt;
#define DWT (&sil_dwt)
void NVIC_SystemReset(void);
#define HAL_USE_WDG 0

msg_t obqPutTimeout(output_queue_t *oqp, uint8_t b, sysinterval_t timeout);
size_t obqWriteTimeout(output_queue_t *oqp, const uint8_t *bp, size_t n, sysinterval_t timeout);
msg_t chnGetTimeout(void *ip, sysinterval_t timeout);
size_t chnReadTimeout(void *ip, uint8_t *bp, size_t n, sysinterval_t timeout);
size_t chnWriteTimeout(void *ip, const uint8_t *bp, size_t n, sysinterval_t timeout);

#endif /* HOST_SIL_HAL_H */
