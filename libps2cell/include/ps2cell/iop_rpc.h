#ifndef PS2CELL_IOP_RPC_H
#define PS2CELL_IOP_RPC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Generic HLE handler for a PS2 IOP SIF RPC server (standard Sony IRXs or custom
 * game IRXs such as Radical's RADSOUND.IRX, CRI ADX, Miles, etc.).
 * Returns 0 on success or negative SCE error code. */
typedef int (*ps2cell_iop_rpc_fn)(
    uint32_t sid,
    uint32_t fno,
    void    *send_buf,
    int      send_size,
    void    *recv_buf,
    int      recv_size,
    void    *userdata
);

/* Optional hook invoked when sceSifLoadModule() is called for a named .IRX. */
typedef int (*ps2cell_iop_module_fn)(
    const char *path,
    int         arg_len,
    const char *args,
    void       *userdata
);

#define PS2_IOP_RAM_SIZE (2u * 1024u * 1024u)

void     ps2cell_iop_init(void);
void     ps2cell_iop_shutdown(void);

/* 2 MB virtual IOP RAM arena (backing EE->IOP sceSifSetDma & custom IRX transfer buffers). */
uint8_t *ps2cell_iop_ram_base(void);
uint32_t ps2cell_iop_alloc(uint32_t bytes);

int  ps2cell_iop_register_rpc(uint32_t sid, const char *name,
                              ps2cell_iop_rpc_fn fn, void *userdata);
int  ps2cell_iop_unregister_rpc(uint32_t sid);
int  ps2cell_iop_call_rpc_by_sid(uint32_t sid, uint32_t fno,
                                 void *send_buf, int send_size,
                                 void *recv_buf, int recv_size);

int  ps2cell_iop_register_module_hook(const char *irx_basename,
                                      ps2cell_iop_module_fn fn, void *userdata);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_IOP_RPC_H */
