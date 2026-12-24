#ifndef SCE_LIBCDVD_H
#define SCE_LIBCDVD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCECdINIT       0
#define SCECdINITnoD    1
#define SCECdEXIT       5
#define SCECdComplete   2
#define SCECdNotReady   6

#define SCECdSpinMax    0
#define SCECdSpinNom    1
#define SCECdSecS2048   0

typedef struct {
    uint8_t trycount;
    uint8_t spindlctrl;
    uint8_t datapattern;
    uint8_t pad;
} sceCdRMode;

typedef struct {
    uint32_t lsn;
    uint32_t size;
    char     name[16];
    uint8_t  date[8];
} sceCdlFILE;

int sceCdInit(int init_mode);
int sceCdDiskReady(int mode);
int sceCdSearchFile(sceCdlFILE *fp, const char *name);
int sceCdRead(uint32_t lsn, uint32_t sectors, void *buf, sceCdRMode *mode);
int sceCdSync(int mode);
int sceCdGetError(void);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBCDVD_H */
