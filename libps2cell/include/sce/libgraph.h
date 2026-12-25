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

#define SCE_GS_ZNEVER        0
#define SCE_GS_ZALWAYS       1
#define SCE_GS_ZGEQUAL       2
#define SCE_GS_ZGREATER      3

#define SCE_GS_NOCLEAR       0
#define SCE_GS_CLEAR         1

#define SCE_GS_SET_PMODE(en1, en2, crtmd, mmod, amod, slbg, alp) \
    (((uint64_t)(en1) & 1ULL) | (((uint64_t)(en2) & 1ULL) << 1) | \
     (((uint64_t)(crtmd) & 7ULL) << 2) | (((uint64_t)(mmod) & 1ULL) << 5) | \
     (((uint64_t)(amod) & 1ULL) << 6) | (((uint64_t)(slbg) & 1ULL) << 7) | \
     (((uint64_t)(alp) & 0xFFULL) << 8))

#define SCE_GIF_SET_TAG(nloop, eop, pre, prim, flg, nreg) \
    (((uint64_t)(nloop) & 0x7FFFULL) | (((uint64_t)(eop) & 1ULL) << 15) | \
     (((uint64_t)(pre) & 1ULL) << 46) | (((uint64_t)(prim) & 0x7FFULL) << 47) | \
     (((uint64_t)(flg) & 3ULL) << 58) | (((uint64_t)(nreg) & 0xFULL) << 60))

typedef struct {
    uint64_t pmode;
    uint64_t smode2;
    uint64_t dispfb;
    uint64_t display;
    uint64_t bgcolor;
} sceGsDispEnv;

typedef struct {
    uint64_t frame1;
    uint64_t zbuf1;
    uint64_t xyoffset1;
    uint64_t scissor1;
} sceGsDrawEnv1;

typedef struct {
    struct {
        uint8_t R, G, B, A;
        float   Q;
    } rgbaq;
} sceGsClear;

typedef struct {
    sceGsDispEnv  disp[2];
    sceGsDrawEnv1 draw0;
    sceGsDrawEnv1 draw1;
    sceGsClear    clear0;
    sceGsClear    clear1;
} sceGsDBuff;

typedef struct {
    uint64_t alpha1;
    uint64_t alpha1addr;
    uint64_t pabe;
    uint64_t pabeaddr;
    uint64_t texa;
    uint64_t texaaddr;
    uint64_t fba1;
    uint64_t fba1addr;
    uint64_t alpha2;
    uint64_t alpha2addr;
    uint64_t fba2;
    uint64_t fba2addr;
} sceGsAlphaEnv;

extern volatile uint64_t *ps2cell_gs_pmode_reg(void);
#define GS_PMODE (ps2cell_gs_pmode_reg())

void sceGsResetGraph(int16_t mode, int16_t inter, int16_t omode, int16_t ffmode);
void sceGsResetPath(void);
int  sceGsSyncV(int mode);
int  sceGsSyncPath(int mode, uint16_t timeout);
int  sceGsSetHalfOffset(sceGsDrawEnv1 *draw, int16_t centerx, int16_t centery, int16_t halfoffset);
void sceGsSetDefDBuff(sceGsDBuff *db, int16_t psm, int16_t w, int16_t h,
                      int16_t ztest, int16_t zpsm, int16_t clear);
void sceGsSwapDBuff(sceGsDBuff *db, int id);
int  sceGsSetDefAlphaEnv(sceGsAlphaEnv *ae, int16_t pabe);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBGRAPH_H */
