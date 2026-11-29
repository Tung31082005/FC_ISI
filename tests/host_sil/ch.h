#ifndef HOST_SIL_CH_H
#define HOST_SIL_CH_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#ifndef FALSE
#define FALSE 0
#endif
#ifndef TRUE
#define TRUE 1
#endif

typedef uint32_t systime_t;
typedef uint32_t sysinterval_t;
typedef int32_t  msg_t;
typedef int      mutex_t;

#define MSG_OK       (msg_t)0
#define MSG_TIMEOUT  (msg_t)-1
#define MSG_RESET    (msg_t)-2

#define Q_OK         MSG_OK
#define Q_TIMEOUT    MSG_TIMEOUT
#define Q_RESET      MSG_RESET

#define TIME_IMMEDIATE  ((sysinterval_t)0)
#define TIME_INFINITE   ((sysinterval_t)-1)

#define TIME_MS2I(ms)   ((sysinterval_t)(ms))
#define TIME_US2I(us)   ((sysinterval_t)((us) / 1000U))
#define TIME_I2MS(t)    ((uint32_t)(t))
#define TIME_I2US(t)    ((uint32_t)(t) * 1000U)

#define CH_CFG_ST_FREQUENCY 1000U

/* Simulated system tick in ms */
extern uint32_t sil_sim_time_ms;
void sil_advance_time_ms(uint32_t ms);

static inline systime_t chVTGetSystemTime(void) { return sil_sim_time_ms; }
static inline systime_t chVTGetSystemTimeX(void) { return sil_sim_time_ms; }
static inline sysinterval_t chVTTimeElapsedSinceX(systime_t start) { return (sysinterval_t)(sil_sim_time_ms - start); }
static inline void chMtxObjectInit(mutex_t *mp) { if (mp) *mp = 0; }
static inline void chMtxLock(mutex_t *mp) { if (mp) (*mp)++; }
static inline void chMtxUnlock(mutex_t *mp) { if (mp && *mp > 0) (*mp)--; }
static inline void chThdSleepMilliseconds(uint32_t ms) { sil_advance_time_ms(ms); }
static inline void chThdSleepMicroseconds(uint32_t us) { (void)us; }
static inline systime_t chTimeAddX(systime_t t, sysinterval_t i) { return (systime_t)(t + i); }
static inline sysinterval_t chTimeDiffX(systime_t a, systime_t b) { return (sysinterval_t)(b - a); }
static inline void chSysLock(void) {}
static inline void chSysUnlock(void) {}

#endif /* HOST_SIL_CH_H */
