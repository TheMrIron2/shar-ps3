#ifndef SCE_SIF_H
#define SCE_SIF_H

#include <stdint.h>
#include "sifrpc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SIF_DMA_INT_I  0x02u
#define SIF_DMA_INT_O  0x04u
#define SIF_DMA_SPR    0x08u
#define SIF_DMA_BSN    0x10u
#define SIF_DMA_TAG    0x20u

/* Exact Sony EE SDK field names: data (src EA), addr (dst EA), size, mode */
typedef struct _sif_dma_transfer {
    unsigned int data;
    unsigned int addr;
    unsigned int size;
    unsigned int mode;
} sceSifDmaData;

typedef struct _sif_receive_data {
    sceSifRpcHeader rpcd;
    void           *src;
    void           *dest;
    int             size;
} sceSifReceiveData;

unsigned int sceSifSetDma(sceSifDmaData *sdd, int len);
int          sceSifDmaStat(unsigned int id);
int          sceSifGetOtherData(sceSifReceiveData *rd, void *src, void *dest,
                                int size, unsigned int mode);

#ifdef __cplusplus
}
#endif

#endif /* SCE_SIF_H */
