#ifndef SCE_LIBSDR_H
#define SCE_LIBSDR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Standard Sony PS2 SPU2 reverb effect presets */
#define SD_REV_MODE_OFF       0
#define SD_REV_MODE_ROOM      1
#define SD_REV_MODE_STUDIO_A  2
#define SD_REV_MODE_STUDIO_B  3
#define SD_REV_MODE_STUDIO_C  4
#define SD_REV_MODE_HALL      5
#define SD_REV_MODE_SPACE     6
#define SD_REV_MODE_ECHO      7
#define SD_REV_MODE_DELAY     8
#define SD_REV_MODE_PIPE      9

typedef struct {
    int core;
    int mode;
    int16_t depth_L;
    int16_t depth_R;
    int delay;
    int feedback;
} sceSdEffectAttr;

int sceSdRemoteInit(void);
int sceSdRemote(int arg, ...);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBSDR_H */
