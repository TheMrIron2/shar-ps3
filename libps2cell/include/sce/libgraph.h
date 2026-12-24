#ifndef SCE_LIBGRAPH_H
#define SCE_LIBGRAPH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCE_GS_INTERLACE     1
#define SCE_GS_NOINTERLACE   0
#define SCE_GS_NTSC          2
#define SCE_GS_PAL           3
#define SCE_GS_DTV480P       0x50
#define SCE_GS_FIELD         1
#define SCE_GS_FRAME         2

#define SCE_GS_PSMCT32       0
#define SCE_GS_PSMCT24       1
#define SCE_GS_PSMCT16       2
#define SCE_GS_PSMCT16S      10
#define SCE_GS_PSMT8         19
#define SCE_GS_PSMT4         20
#define SCE_GS_PSMZ32        48
#define SCE_GS_PSMZ24        49
#define SCE_GS_PSMZ16        50

#define SCE_GS_SET_PMODE(en1, en2, crtmd, mmod, amod, slbg, alp) \
    (((uint64_t)(en1) & 1ULL) | (((uint64_t)(en2) & 1ULL) << 1) | \
     (((uint64_t)(crtmd) & 7ULL) << 2) | (((uint64_t)(mmod) & 1ULL) << 5) | \
     (((uint64_t)(amod) & 1ULL) << 6) | (((uint64_t)(slbg) & 1ULL) << 7) | \
     (((uint64_t)(alp) & 0xFFULL) << 8))

extern volatile uint64_t *ps2cell_gs_pmode_reg(void);
#define GS_PMODE (ps2cell_gs_pmode_reg())

void sceGsResetGraph(int16_t mode, int16_t inter, int16_t omode, int16_t ffmode);
void sceGsResetPath(void);
int  sceGsSyncV(int mode);
int  sceGsSyncPath(int mode, uint16_t timeout);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBGRAPH_H */
