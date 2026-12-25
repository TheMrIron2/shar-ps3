#ifndef SCE_LIBDEV_H
#define SCE_LIBDEV_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal clean-room Sony dev console display declarations (used by radtextdisplay). */
void sceDevConsInit(void);
void sceDevVif0Reset(void);
void sceDevVif1Reset(void);
void sceDevVu0Reset(void);
void sceDevVu1Reset(void);
void sceDevGifReset(void);
int  sceDevConsOpen(int x, int y, int w, int h);
void sceDevConsClose(int cd);
void sceDevConsClear(int cd);
void sceDevConsClearBox(int cd, int x, int y, int w, int h);
void sceDevConsLocate(int cd, int x, int y);
void sceDevConsPut(int cd, int c);
void sceDevConsPrintf(int cd, const char *fmt, ...);
void sceDevConsDraw(int cd);
void sceDevConsDrawS(int cd);
void sceDevConsSetColor(int cd, int fg, int r, int g, int b);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBDEV_H */
