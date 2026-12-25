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
#define SCECdSpinStm    0
#define SCECdSecS2048   0

#define SCECdCD         1
#define SCECdDVD        2

#define SCECdNODISC     0x00
#define SCECdDETCT      0x01
#define SCECdDETCTCD    0x02
#define SCECdDETCTDVDS  0x03
#define SCECdPSCD       0x10
#define SCECdPSCDDA     0x11
#define SCECdPS2CD      0x12
#define SCECdPS2CDDA    0x13
#define SCECdPS2DVD     0x14
#define SCECdCDDA       0xFD
#define SCECdDVDV       0xFE
#define SCECdIllgalMedia 0xFF
#define SCECdUNKNOWN    0x05

#define SCECdStatShellOpen 0x01
#define SCECdStatStop      0x00
#define SCECdStatSpin      0x02
#define SCECdStatRead      0x06
#define SCECdStatPause     0x0A

#define SCECdTrayOpen   0
#define SCECdTrayClose  1
#define SCECdTrayCheck  2

#define SCECdErNO       0x00
#define SCECdErFAIL     -1
#define SCECdErNODISC   0x13
#define SCECdErOPENS    0x14
#define SCECdErEOM      0x32
#define SCECdErTRMOPN   0x31
#define SCECdErREAD     0x30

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

typedef struct {
    uint8_t stat;
    uint8_t second;
    uint8_t minute;
    uint8_t hour;
    uint8_t pad;
    uint8_t day;
    uint8_t month;
    uint8_t year;
} sceCdCLOCK;

int sceCdInit(int init_mode);
int sceCdMmode(int media);
int sceCdDiskReady(int mode);
int sceCdGetDiskType(void);
int sceCdStatus(void);
int sceCdTrayReq(int param, uint32_t *traychk);
int sceCdReadClock(sceCdCLOCK *rtc);
int sceCdSearchFile(sceCdlFILE *fp, const char *name);
int sceCdRead(uint32_t lsn, uint32_t sectors, void *buf, sceCdRMode *mode);
int sceCdReadIOPm(uint32_t lsn, uint32_t sectors, void *buf, sceCdRMode *mode);
int sceCdSync(int mode);
int sceCdGetError(void);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBCDVD_H */
