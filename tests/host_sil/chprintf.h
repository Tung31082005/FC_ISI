#ifndef HOST_SIL_CHPRINTF_H
#define HOST_SIL_CHPRINTF_H

#include "hal.h"
#include <stdarg.h>

int chprintf(BaseSequentialStream *chp, const char *fmt, ...);
int chsnprintf(char *str, size_t size, const char *fmt, ...);

#endif /* HOST_SIL_CHPRINTF_H */
