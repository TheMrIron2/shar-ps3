#ifndef SCE_SIFRPC_H
#define SCE_SIFRPC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SIF_RPCM_NOWAIT   0x01u
#define SIF_RPCM_NOWBDC   0x02u

typedef struct _sif_rpc_header {
    void    *pkt_addr;
    uint32_t rpc_id;
    int      sema_id;
    uint32_t mode;
} sceSifRpcHeader;

typedef sceSifRpcHeader sceSifRpcData;

typedef struct _sif_client_data {
    sceSifRpcHeader rpcd;
    uint32_t        command;
    void           *buff;
    void           *cbuff;
    void          (*func)(void *);
    void           *para;
    void           *serve;
    uint32_t        ps2cell_sid;
} sceSifClientData;

void sceSifInitRpc(uint32_t mode);
void sceSifExitRpc(void);
int  sceSifBindRpc(sceSifClientData *cd, uint32_t sid, uint32_t mode);
int  sceSifCallRpc(sceSifClientData *cd, uint32_t fno, uint32_t mode,
                   void *send, int ssize, void *recv, int rsize,
                   void (*end_func)(void *), void *end_para);
int  sceSifCheckStatRpc(sceSifRpcData *bd);

void     sceSifInitIopHeap(void);
void    *sceSifAllocIopHeap(uint32_t size);
int      sceSifFreeIopHeap(void *addr);
uint32_t sceSifQueryMaxFreeMemSize(void);
uint32_t sceSifQueryTotalFreeMemSize(void);
uint32_t sceSifQueryMemSize(void);
void     sceSifLoadFileReset(void);
void     sceFsReset(void);

#ifdef __cplusplus
}
#endif

#endif /* SCE_SIFRPC_H */
