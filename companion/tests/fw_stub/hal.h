#pragma once
#include "ch.h"
#define USB_ACTIVE 4
typedef struct { int state; } USBDriver;
typedef struct { USBDriver *usbp; } SerialUSBConfig;
typedef struct { const SerialUSBConfig *config; } SerialUSBDriver;
extern SerialUSBDriver SDU1;
size_t chnWriteTimeout(SerialUSBDriver *d, const uint8_t *b, size_t n, sysinterval_t t);
