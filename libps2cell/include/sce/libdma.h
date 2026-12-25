#ifndef SCE_LIBDMA_H
#define SCE_LIBDMA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCE_DMA_VIF0     0
#define SCE_DMA_VIF1     1
#define SCE_DMA_GIF      2
#define SCE_DMA_fromIPU  3
#define SCE_DMA_toIPU    4
#define SCE_DMA_SIF0     5
#define SCE_DMA_SIF1     6
#define SCE_DMA_SIF2     7
#define SCE_DMA_fromSPR  8
#define SCE_DMA_toSPR    9

typedef struct _sceDmaTag {
    uint16_t          qwc;
    uint8_t           mark;
    uint8_t           id;
    struct _sceDmaTag *next;
    uint32_t          p[2];
} sceDmaTag __attribute__((aligned(16)));

typedef struct _sceDmaChcr {
    uint32_t DIR : 1;
    uint32_t _r0 : 1;
    uint32_t MOD : 2;
    uint32_t ASP : 2;
    uint32_t TTE : 1;
    uint32_t TIE : 1;
    uint32_t STR : 1;
    uint32_t _r1 : 7;
    uint32_t TAG : 16;
} sceDmaChcr;

typedef struct _sceDmaEnv {
    uint8_t notify;
    uint8_t sts;
    uint8_t std;
    uint8_t mfd;
    uint8_t rcycle;
    uint16_t pce;
    uint8_t _pad;
} sceDmaEnv;

typedef struct _sceDmaChan {
    sceDmaChcr chcr;
    uint32_t   channel_id;
    void      *tadr;
    void      *madr;
    uint32_t   qwc;
} sceDmaChan;

int         sceDmaReset(int mode);
sceDmaEnv  *sceDmaGetEnv(sceDmaEnv *env);
int         sceDmaPutEnv(sceDmaEnv *env);
sceDmaChan *sceDmaGetChan(int id);
void        sceDmaSend(sceDmaChan *d, void *tag);
void        sceDmaSendN(sceDmaChan *d, void *addr, int size);
int         sceDmaSync(sceDmaChan *d, int mode, int timeout);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBDMA_H */
