#ifndef SCE_LIBPAD_H
#define SCE_LIBPAD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define scePadStateDiscon    0
#define scePadStateFindPad   1
#define scePadStateFindCTP1  2
#define scePadStateExecCmd   5
#define scePadStateStable    6
#define scePadStateError     7

#define scePadDmaBufferMax   16

int scePadInit(int mode);
int scePadEnd(void);
int scePadPortOpen(int port, int slot, void *data);
int scePadPortClose(int port, int slot);
int scePadGetState(int port, int slot);
int scePadRead(int port, int slot, unsigned char *rdata);
int scePadSetActDirect(int port, int slot, const unsigned char *data);
int scePadInfoPressMode(int port, int slot);
int scePadEnterPressMode(int port, int slot);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBPAD_H */
