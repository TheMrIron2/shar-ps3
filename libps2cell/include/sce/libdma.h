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

typedef struct _sceDmaChan {
    uint32_t channel_id;
    void    *tadr;
    void    *madr;
    uint32_t qwc;
} sceDmaChan;

int         sceDmaReset(int mode);
sceDmaChan *sceDmaGetChan(int id);
void        sceDmaSend(sceDmaChan *d, void *tag);
void        sceDmaSendN(sceDmaChan *d, void *addr, int size);
int         sceDmaSync(sceDmaChan *d, int mode, int timeout);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBDMA_H */
