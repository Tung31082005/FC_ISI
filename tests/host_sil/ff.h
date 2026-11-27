#ifndef HOST_SIL_FF_H
#define HOST_SIL_FF_H
#include <stdint.h>
typedef unsigned int UINT;
typedef uint32_t FSIZE_t;
typedef struct { FSIZE_t fsize; } FIL;
typedef struct { int dummy; } FATFS;
typedef struct { FSIZE_t fsize; } FILINFO;
typedef int FRESULT;
#define FR_OK 0
#define FR_NO_FILE 4
#define FA_READ 0x01
static inline FRESULT f_stat(const char *p, FILINFO *fno) { (void)p; if (fno) fno->fsize = 0; return FR_NO_FILE; }
static inline FRESULT f_open(FIL *fp, const char *p, uint8_t m) { (void)fp; (void)p; (void)m; return FR_NO_FILE; }
static inline FRESULT f_read(FIL *fp, void *b, UINT br, UINT *read) { (void)fp; (void)b; (void)br; if (read) *read = 0; return FR_OK; }
static inline FRESULT f_close(FIL *fp) { (void)fp; return FR_OK; }
static inline FRESULT f_unlink(const char *p) { (void)p; return FR_NO_FILE; }
static inline FSIZE_t f_size(FIL *fp) { return fp ? fp->fsize : 0; }
#endif
