#include "ps2cell/iop_rpc.h"
#include "ps2cell/ps2cell.h"
#include "sce/sifcmd.h"
#include "sce/sifdev.h"
#include "sce/sifrpc.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#define MAX_RPC_SERVERS   32
#define MAX_MODULE_HOOKS  32
#define IOP_HEAP_SIZE     (2u * 1024u * 1024u)

typedef struct {
    uint32_t           sid;
    char               name[32];
    ps2cell_iop_rpc_fn fn;
    void              *userdata;
    int                used;
} rpc_slot_t;

typedef struct {
    char                  basename[32];
    ps2cell_iop_module_fn fn;
    void                 *userdata;
    int                   used;
} mod_hook_t;

static rpc_slot_t g_rpc_slots[MAX_RPC_SERVERS];
static mod_hook_t g_mod_hooks[MAX_MODULE_HOOKS];
static uint32_t   g_iop_used = 0;

static int str_ieq(const char *a, const char *b) {
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) {
            return 0;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

static const char *extract_basename(const char *path) {
    const char *base = path;
    for (const char *p = path; *p; ++p) {
        if (*p == '/' || *p == '\\' || *p == ':') {
            base = p + 1;
        }
    }
    return base;
}

void ps2cell_iop_init(void) {
    memset(g_rpc_slots, 0, sizeof(g_rpc_slots));
    memset(g_mod_hooks, 0, sizeof(g_mod_hooks));
    g_iop_used = 0;
}

void ps2cell_iop_shutdown(void) {
    memset(g_rpc_slots, 0, sizeof(g_rpc_slots));
    memset(g_mod_hooks, 0, sizeof(g_mod_hooks));
    g_iop_used = 0;
}

int ps2cell_iop_register_rpc(uint32_t sid, const char *name,
                             ps2cell_iop_rpc_fn fn, void *userdata) {
    if (!fn) {
        return -1;
    }
    for (int i = 0; i < MAX_RPC_SERVERS; ++i) {
        if (g_rpc_slots[i].used && g_rpc_slots[i].sid == sid) {
            g_rpc_slots[i].fn = fn;
            g_rpc_slots[i].userdata = userdata;
            if (name) {
                strncpy(g_rpc_slots[i].name, name, sizeof(g_rpc_slots[i].name) - 1);
                g_rpc_slots[i].name[sizeof(g_rpc_slots[i].name) - 1] = '\0';
            }
            return 0;
        }
    }
    for (int i = 0; i < MAX_RPC_SERVERS; ++i) {
        if (!g_rpc_slots[i].used) {
            g_rpc_slots[i].used = 1;
            g_rpc_slots[i].sid = sid;
            g_rpc_slots[i].fn = fn;
            g_rpc_slots[i].userdata = userdata;
            strncpy(g_rpc_slots[i].name, name ? name : "unnamed", sizeof(g_rpc_slots[i].name) - 1);
            g_rpc_slots[i].name[sizeof(g_rpc_slots[i].name) - 1] = '\0';
            return 0;
        }
    }
    return -1;
}

int ps2cell_iop_unregister_rpc(uint32_t sid) {
    for (int i = 0; i < MAX_RPC_SERVERS; ++i) {
        if (g_rpc_slots[i].used && g_rpc_slots[i].sid == sid) {
            memset(&g_rpc_slots[i], 0, sizeof(g_rpc_slots[i]));
            return 0;
        }
    }
    return -1;
}

int ps2cell_iop_register_module_hook(const char *irx_basename,
                                     ps2cell_iop_module_fn fn, void *userdata) {
    if (!irx_basename || !fn) {
        return -1;
    }
    for (int i = 0; i < MAX_MODULE_HOOKS; ++i) {
        if (!g_mod_hooks[i].used) {
            g_mod_hooks[i].used = 1;
            strncpy(g_mod_hooks[i].basename, irx_basename, sizeof(g_mod_hooks[i].basename) - 1);
            g_mod_hooks[i].basename[sizeof(g_mod_hooks[i].basename) - 1] = '\0';
            g_mod_hooks[i].fn = fn;
            g_mod_hooks[i].userdata = userdata;
            return 0;
        }
    }
    return -1;
}

/* ---------------- Tier 1 SCE SIF API ---------------- */

void sceSifInitRpc(uint32_t mode) { (void)mode; }
void sceSifExitRpc(void) {}
void sceSifInitCmd(void) {}
void sceSifExitCmd(void) {}

int sceSifBindRpc(sceSifClientData *cd, uint32_t sid, uint32_t mode) {
    (void)mode;
    if (!cd) {
        return -1;
    }
    memset(cd, 0, sizeof(*cd));
    for (int i = 0; i < MAX_RPC_SERVERS; ++i) {
        if (g_rpc_slots[i].used && g_rpc_slots[i].sid == sid) {
            cd->serve = &g_rpc_slots[i];
            cd->ps2cell_sid = sid;
            return 0;
        }
    }
    return -1;
}

int sceSifCallRpc(sceSifClientData *cd, uint32_t fno, uint32_t mode,
                  void *send, int ssize, void *recv, int rsize,
                  void (*end_func)(void *), void *end_para) {
    (void)mode;
    if (!cd || !cd->serve) {
        return -1;
    }
    rpc_slot_t *slot = (rpc_slot_t *)cd->serve;
    if (!slot->used || !slot->fn) {
        return -1;
    }
    int r = slot->fn(slot->sid, fno, send, ssize, recv, rsize, slot->userdata);
    if (end_func) {
        end_func(end_para);
    }
    return r;
}

int sceSifCheckStatRpc(sceSifClientData *cd) {
    (void)cd;
    return 0; /* Synchronous HLE RPC completes immediately */
}

int sceSifLoadModule(const char *filename, int args, const char *argp) {
    if (!filename) {
        return -1;
    }
    const char *base = extract_basename(filename);
    /* Strip trailing ISO9660 ";1" version tag for matching */
    char clean[64];
    size_t n = 0;
    while (base[n] && base[n] != ';' && n < sizeof(clean) - 1) {
        clean[n] = base[n];
        ++n;
    }
    clean[n] = '\0';

    for (int i = 0; i < MAX_MODULE_HOOKS; ++i) {
        if (g_mod_hooks[i].used && str_ieq(g_mod_hooks[i].basename, clean)) {
            return g_mod_hooks[i].fn(filename, args, argp, g_mod_hooks[i].userdata);
        }
    }
    /* Standard Sony IRXs (PADMAN, MCMAN, LIBSD, etc.) are already HLE-backed. */
    ps2cell_log("ps2cell_iop: HLE module load '%s' (clean='%s')\n", filename, clean);
    return 1;
}

int sceSifLoadModuleBuffer(void *addr, int args, const char *argp) {
    (void)addr;
    (void)args;
    (void)argp;
    return 1;
}

int sceSifRebootIop(const char *img) {
    ps2cell_log("ps2cell_iop: HLE reboot IOP '%s'\n", img ? img : "(null)");
    return 1;
}

int sceSifSyncIop(void) {
    return 1;
}

void *sceSifAllocIopHeap(uint32_t size) {
    void *p = calloc(1, size);
    if (p) {
        g_iop_used += size;
    }
    return p;
}

int sceSifFreeIopHeap(void *addr) {
    free(addr);
    return 0;
}

uint32_t sceSifQueryMaxFreeMemSize(void) {
    return (g_iop_used < IOP_HEAP_SIZE) ? (IOP_HEAP_SIZE - g_iop_used) : 0u;
}

uint32_t sceSifQueryTotalFreeMemSize(void) {
    return sceSifQueryMaxFreeMemSize();
}

uint32_t sceSifQueryMemSize(void) {
    return IOP_HEAP_SIZE;
}
