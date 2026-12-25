#ifndef SCE_LIBPKT_H
#define SCE_LIBPKT_H

#include <stddef.h>
#include <stdint.h>
#include "eetypes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t *pCurrent;
    uint32_t *pBase;
    uint32_t *pDmaTag;
    uint32_t *pVifCode;
    uint32_t *pGifTag;
} sceVif1Packet;

typedef struct {
    uint32_t *pCurrent;
    uint32_t *pBase;
    uint32_t *pDmaTag;
    uint32_t *pGifTag;
} sceGifPacket;

static inline void sceVif1PkInit(sceVif1Packet *pk, u_long128 *pBase) {
    pk->pBase = pk->pCurrent = (uint32_t *)pBase;
    pk->pDmaTag = NULL;
    pk->pVifCode = NULL;
    pk->pGifTag = NULL;
}

static inline void sceVif1PkReset(sceVif1Packet *pk) {
    pk->pCurrent = pk->pBase;
    pk->pDmaTag = NULL;
    pk->pVifCode = NULL;
    pk->pGifTag = NULL;
}

static inline void sceVif1PkCnt(sceVif1Packet *pk, uint32_t flag) {
    (void)flag;
    pk->pDmaTag = pk->pCurrent;
    pk->pCurrent[0] = 0x10000000u; /* DMA CNT tag */
    pk->pCurrent[1] = 0;
    pk->pCurrent[2] = 0;
    pk->pCurrent[3] = 0;
    pk->pCurrent += 4;
}

static inline void sceVif1PkEnd(sceVif1Packet *pk, uint32_t flag) {
    (void)flag;
    pk->pDmaTag = pk->pCurrent;
    pk->pCurrent[0] = 0x70000000u; /* DMA END tag */
    pk->pCurrent[1] = 0;
    pk->pCurrent[2] = 0;
    pk->pCurrent[3] = 0;
    pk->pCurrent += 4;
}

static inline uint32_t *sceVif1PkTerminate(sceVif1Packet *pk) {
    return pk->pBase;
}

static inline void sceVif1PkOpenDirectCode(sceVif1Packet *pk, int flg) {
    (void)flg;
    pk->pVifCode = pk->pCurrent;
    *pk->pCurrent++ = 0x50000000u; /* VIF1 DIRECT */
}

static inline void sceVif1PkCloseDirectCode(sceVif1Packet *pk) {
    if (pk->pVifCode) {
        uint32_t qwc = (uint32_t)((pk->pCurrent - (pk->pVifCode + 1)) / 4);
        *pk->pVifCode = 0x50000000u | (qwc & 0xFFFFu);
        pk->pVifCode = NULL;
    }
}

static inline void sceVif1PkOpenGifTag(sceVif1Packet *pk, u_long128 giftag) {
    pk->pGifTag = pk->pCurrent;
    *(u_long128 *)pk->pCurrent = giftag;
    pk->pCurrent += 4;
}

static inline void sceVif1PkCloseGifTag(sceVif1Packet *pk) {
    pk->pGifTag = NULL;
}

static inline uint32_t *sceVif1PkReserve(sceVif1Packet *pk, uint32_t count) {
    uint32_t *ret = pk->pCurrent;
    pk->pCurrent += count;
    return ret;
}

static inline void sceGifPkInit(sceGifPacket *pk, u_long128 *pBase) {
    pk->pBase = pk->pCurrent = (uint32_t *)pBase;
    pk->pDmaTag = NULL;
    pk->pGifTag = NULL;
}

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBPKT_H */
