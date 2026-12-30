/* libps2cell Tier 1B — Clean-Room Sony PS2 SIF RPC & Standard IOP Server HLE.
 *
 * By intercepting ONLY the 8 universal Sony libsif client functions (auto-detected
 * by ps2recomp_cell from standard SIF hardware constants 0x1000C000 & 0x80000008..c),
 * EVERY PS2 game's own recompiled libcdvd, libpad, libmc, libmtap, libsdr, fileio,
 * loadfile, and custom game .IRX RPC clients route cleanly into libps2cell's
 * native PS3 ISO9660/CDVD, DualShock 3, virtual Memory Card, SPU2, and custom IOP
 * RPC plugin engines! */

#include "ps2cell/cdvd.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "sce/eekernel.h"
#include "sce/libcdvd.h"
#include "sce/libmc.h"
#include "sce/libpad.h"
#include "sce/sifrpc.h"

#include <stdlib.h>
#include <string.h>
#if defined(PS2CELL_PS3)
#include <sys/mutex.h>
static sys_mutex_t g_sif_lock;
static sys_mutex_t g_sif_io_lock;
static int g_sif_lock_inited = 0;
static void sif_init_locks(void) {
    if (!g_sif_lock_inited) {
        sys_mutex_attr_t a; sysMutexAttrInitialize(a);
        sysMutexCreate(&g_sif_lock, &a);
        sysMutexCreate(&g_sif_io_lock, &a);
        g_sif_lock_inited = 1;
    }
}
static void sif_lock(void)      { sif_init_locks(); sysMutexLock(g_sif_lock, 0); }
static void sif_unlock(void)    { sysMutexUnlock(g_sif_lock); }
static void sif_io_lock(void)   { sif_init_locks(); sysMutexLock(g_sif_io_lock, 0); }
static void sif_io_unlock(void) { sysMutexUnlock(g_sif_io_lock); }
#else
#include <pthread.h>
static pthread_mutex_t g_sif_lock    = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_sif_io_lock = PTHREAD_MUTEX_INITIALIZER;
static void sif_lock(void)      { pthread_mutex_lock(&g_sif_lock); }
static void sif_unlock(void)    { pthread_mutex_unlock(&g_sif_lock); }
static void sif_io_lock(void)   { pthread_mutex_lock(&g_sif_io_lock); }
static void sif_io_unlock(void) { pthread_mutex_unlock(&g_sif_io_lock); }
#endif

/* Standard Sony PS2 IOP SIF RPC Server IDs (public PS2SDK specification) */
#define SIF_SID_FILEIO          0x80000001u
#define SIF_SID_IOPHEAP         0x80000003u
#define SIF_SID_LOADFILE        0x80000006u
#define SIF_SID_PADMAN_0        0x80000100u
#define SIF_SID_PADMAN_1        0x80000101u
#define SIF_SID_MCMAN           0x80000400u
#define SIF_SID_CDVD_INIT       0x80000592u
#define SIF_SID_CDVD_SCMD       0x80000593u
#define SIF_SID_CDVD_NCMD       0x80000595u
#define SIF_SID_CDVD_SEARCHFILE 0x80000597u
#define SIF_SID_CDVD_DISKREADY  0x8000059Au
#define SIF_SID_SDR             0x80000701u
#define SIF_SID_MTAP_BASE       0x80000900u
#define SIF_SID_LGDEV           0x046D046Du /* Logitech USB Wheel/Device IOP driver */

#define IOP_HEAP_BASE   0x00100000u
#define IOP_HEAP_LIMIT  0x001FE000u
#define IOP_HEAP_MAX_BLKS 64

typedef struct {
    uint32_t addr;
    uint32_t size;
    int      used;
} iop_heap_blk_t;

static uint32_t       g_next_mod_id = 16u;
static iop_heap_blk_t g_iop_heap_blks[IOP_HEAP_MAX_BLKS];
static uint32_t       g_iop_heap_count = 0u;
static uint32_t       g_rpc_log_count = 0u;
static uint32_t g_pad_dma_ea[2][4];
#if defined(PS2CELL_PS3)
static uint8_t  g_pad_last_raw[2][32];
static int      g_pad_last_valid[2] = { 0, 0 };
#endif
static uint32_t g_pad_frame_seq = 1u;

static void read_guest_cstr(const uint8_t *mem, uint32_t ea, char *out, size_t max_len) {
    if (!out || max_len == 0) return;
    size_t i = 0;
    for (; i + 1 < max_len; ++i) {
        uint8_t ch = ps2_ee_rd8(mem, ea + (uint32_t)i);
        out[i] = (char)ch;
        if (ch == 0) break;
    }
    out[i] = '\0';
}

/* ---------------- Standard IOP RPC Server HLE Implementations ---------------- */

static void iop_heap_reset(void) {
    memset(g_iop_heap_blks, 0, sizeof(g_iop_heap_blks));
    g_iop_heap_blks[0].addr = IOP_HEAP_BASE;
    g_iop_heap_blks[0].size = IOP_HEAP_LIMIT - IOP_HEAP_BASE;
    g_iop_heap_blks[0].used = 0;
    g_iop_heap_count = 1u;
}

static uint32_t iop_heap_alloc(uint32_t sz) {
    if (g_iop_heap_count == 0u) iop_heap_reset();
    sz = (sz + 63u) & ~63u;
    if (sz == 0u) sz = 64u;
    for (uint32_t i = 0; i < g_iop_heap_count; ++i) {
        if (!g_iop_heap_blks[i].used && g_iop_heap_blks[i].size >= sz) {
            uint32_t addr = g_iop_heap_blks[i].addr;
            uint32_t rem  = g_iop_heap_blks[i].size - sz;
            if (rem >= 64u && g_iop_heap_count < IOP_HEAP_MAX_BLKS) {
                for (uint32_t j = g_iop_heap_count; j > i + 1u; --j) {
                    g_iop_heap_blks[j] = g_iop_heap_blks[j - 1u];
                }
                g_iop_heap_blks[i + 1u].addr = addr + sz;
                g_iop_heap_blks[i + 1u].size = rem;
                g_iop_heap_blks[i + 1u].used = 0;
                g_iop_heap_blks[i].size = sz;
                g_iop_heap_count++;
            }
            g_iop_heap_blks[i].used = 1;
            return addr;
        }
    }
    return 0u;
}

static void iop_heap_free(uint32_t addr) {
    for (uint32_t i = 0; i < g_iop_heap_count; ++i) {
        if (g_iop_heap_blks[i].used && g_iop_heap_blks[i].addr == addr) {
            g_iop_heap_blks[i].used = 0;
            /* Coalesce with next free block */
            if (i + 1u < g_iop_heap_count && !g_iop_heap_blks[i + 1u].used) {
                g_iop_heap_blks[i].size += g_iop_heap_blks[i + 1u].size;
                for (uint32_t j = i + 1u; j + 1u < g_iop_heap_count; ++j) {
                    g_iop_heap_blks[j] = g_iop_heap_blks[j + 1u];
                }
                g_iop_heap_count--;
            }
            /* Coalesce with previous free block */
            if (i > 0u && !g_iop_heap_blks[i - 1u].used) {
                g_iop_heap_blks[i - 1u].size += g_iop_heap_blks[i].size;
                for (uint32_t j = i; j + 1u < g_iop_heap_count; ++j) {
                    g_iop_heap_blks[j] = g_iop_heap_blks[j + 1u];
                }
                g_iop_heap_count--;
            }
            return;
        }
    }
}

static uint32_t iop_heap_free_bytes(int max_block) {
    if (g_iop_heap_count == 0u) iop_heap_reset();
    uint32_t total = 0u, largest = 0u;
    for (uint32_t i = 0; i < g_iop_heap_count; ++i) {
        if (!g_iop_heap_blks[i].used) {
            total += g_iop_heap_blks[i].size;
            if (g_iop_heap_blks[i].size > largest) largest = g_iop_heap_blks[i].size;
        }
    }
    return max_block ? largest : total;
}

static int hle_rpc_iopheap(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                           void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)user;
    uint32_t res = 0u;
    switch (fno) {
        case 1u: { /* AllocIopHeap(size) */
            uint32_t sz = (send_buf && send_size >= 4) ? ps2_rd_le32(send_buf) : 0u;
            res = iop_heap_alloc(sz);
            break;
        }
        case 2u: { /* FreeIopHeap(addr) */
            uint32_t addr = (send_buf && send_size >= 4) ? ps2_rd_le32(send_buf) : 0u;
            iop_heap_free(addr);
            res = 0u;
            break;
        }
        case 3u: /* LoadIopHeap */
            res = 0u;
            break;
        case 4u: /* QueryMaxFreeMemSize */
            res = iop_heap_free_bytes(1);
            break;
        case 5u: /* QueryTotalFreeMemSize */
            res = iop_heap_free_bytes(0);
            break;
        default:
            res = 0u;
            break;
    }
    if (recv_buf && recv_size >= 4) {
        ps2_wr_le32(recv_buf, res);
    }
    return 0;
}

static int hle_rpc_loadfile(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                            void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)user;
    uint32_t mod_id = g_next_mod_id++;
    if (send_buf && send_size >= 16) {
        /* fno 0 = LoadModule: path starts at offset 8 in standard LOADFILE packet */
        const char *path = (const char *)send_buf + 8;
        ps2cell_log("ps2cell_sif_hle: LOADFILE '%.*s' -> id=%u\n",
                    (send_size > 8) ? (send_size - 8 < 64 ? send_size - 8 : 64) : 0,
                    path, mod_id);
    }
    if (recv_buf && recv_size >= 4) {
        ps2_wr_le32(recv_buf, mod_id);
        if (recv_size >= 8) ps2_wr_le32((uint8_t *)recv_buf + 4, 0u); /* result = RESIDENT_END */
    }
    return 0;
}

static int hle_rpc_fileio(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                          void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)send_buf; (void)send_size; (void)user;
    if (g_rpc_log_count < 40u) {
        g_rpc_log_count++;
        ps2cell_log("ps2cell_sif_hle: FILEIO fno=%u send=%d recv=%d\n", fno, send_size, recv_size);
    }
    if (recv_buf && recv_size >= 4) {
        ps2_wr_le32(recv_buf, 0u);
    }
    return 0;
}

static int hle_rpc_cdvd_init(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                             void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)fno; (void)send_buf; (void)send_size; (void)user;
    if (recv_buf && recv_size >= 4) ps2_wr_le32(recv_buf, 1u);
    return 0;
}

static int hle_rpc_cdvd_searchfile(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                                   void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)fno; (void)user;
    if (!send_buf || send_size < 40 || !recv_buf || recv_size < 4) return 0;

    /* Standard CDVD_SEARCHFILE send packet: [0..35] = sceCdlFILE placeholder, [36..] = path */
    const char *path = (const char *)send_buf + 36;
    ps2cell_cd_file_t found;
    int ok = ps2cell_cdvd_search_file(&found, path);
    ps2cell_log("ps2cell_sif_hle: CDVD_SEARCHFILE '%s' -> %s (lsn=%u, size=%u)\n",
                path, ok == 1 ? "FOUND" : "MISSING", found.lsn, found.size);

    /* Recv buffer begins with sceCdlFILE (36 bytes) or status word depending on SDK version;
     * standard EE SDK 2.x writes sceCdlFILE at recv[0..35] and status at recv[36] (or recv[0] if 4 B). */
    if (recv_size >= 40) {
        memset(recv_buf, 0, (size_t)recv_size);
        if (ok == 1) {
            ps2_wr_le32((uint8_t *)recv_buf + 0, found.lsn);
            ps2_wr_le32((uint8_t *)recv_buf + 4, found.size);
            size_t nlen = strlen(found.name);
            if (nlen > 15u) nlen = 15u;
            memcpy((uint8_t *)recv_buf + 8, found.name, nlen);
            ps2_wr_le32((uint8_t *)recv_buf + 36, 1u);
        }
    } else {
        ps2_wr_le32(recv_buf, (ok == 1) ? 1u : 0u);
    }
    return 0;
}

static int hle_rpc_cdvd_diskready(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                                  void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)fno; (void)send_buf; (void)send_size; (void)user;
    if (recv_buf && recv_size >= 4) {
        ps2_wr_le32(recv_buf, 2u); /* SCECdComplete = 2 */
    }
    return 0;
}

static int hle_rpc_cdvd_scmd(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                             void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)send_buf; (void)send_size; (void)user;
    if (!recv_buf || recv_size < 4) return 0;
    memset(recv_buf, 0, (size_t)recv_size);

    /* Standard Sony EE SDK 2.x CDVD S-command IDs */
    switch (fno) {
        case 0x01u: /* ReadClock */
            ps2_wr_le32(recv_buf, 1u);
            if (recv_size >= 12) {
                sceCdCLOCK clk;
                sceCdReadClock(&clk);
                memcpy((uint8_t *)recv_buf + 4, &clk, sizeof(clk));
            }
            break;
        case 0x03u: /* GetDiskType -> SCECdPS2DVD (0x14) */
            ps2_wr_le32(recv_buf, (uint32_t)SCECdPS2DVD);
            break;
        case 0x04u: /* GetError (alt) -> 0 (SCECdErNO) */
        case 0x0Cu: /* GetError (SDK 2.x) -> 0 (SCECdErNO) */
            ps2_wr_le32(recv_buf, 0u);
            break;
        case 0x05u: /* TrayReq(SCECdTrayCheck) -> ok=1, tray_changed=0 */
            ps2_wr_le32(recv_buf, 1u);
            if (recv_size >= 8) ps2_wr_le32((uint8_t *)recv_buf + 4, 0u);
            break;
        case 0x0Bu: /* Status -> SCECdStatPause (0x02) */
            ps2_wr_le32(recv_buf, 0x02u);
            break;
        case 0x17u: /* DiskReady -> SCECdComplete (2) */
            ps2_wr_le32(recv_buf, 2u);
            break;
        default:
            ps2_wr_le32(recv_buf, 1u);
            break;
    }
    return 0;
}

static int hle_rpc_cdvd_ncmd(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                             void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)user;
#ifdef PS2CELL_RECOMP_TRACE
    static uint32_t ncmd_log = 0;
    if (ncmd_log < 30u) {
        ncmd_log++;
        ps2cell_log("  [CDVD_NCMD #%u] fno=%u send_sz=%d recv_sz=%d w0=0x%x w1=0x%x w2=0x%x\n",
                    ncmd_log, fno, send_size, recv_size,
                    (send_buf && send_size >= 4) ? ps2_rd_le32((const uint8_t *)send_buf + 0) : 0u,
                    (send_buf && send_size >= 8) ? ps2_rd_le32((const uint8_t *)send_buf + 4) : 0u,
                    (send_buf && send_size >= 12) ? ps2_rd_le32((const uint8_t *)send_buf + 8) : 0u);
    }
#endif
    if ((fno == 0x01u || fno == 0x0Du) && send_buf && send_size >= 16) {
        /* Standard CDVD N-command Read:
         *   fno 0x01 (sceCdRead)     -> EE RAM destination
         *   fno 0x0D (sceCdReadIOPm) -> IOP RAM destination (streaming VAG music/audio!)
         * Packet: [0]=lsn, [4]=sectors, [8]=dst_addr */
        uint32_t lsn     = ps2_rd_le32((const uint8_t *)send_buf + 0);
        uint32_t sectors = ps2_rd_le32((const uint8_t *)send_buf + 4);
        uint32_t dst_ea  = ps2_rd_le32((const uint8_t *)send_buf + 8);
        uint32_t bytes   = sectors * PS2_CDVD_SECTOR_SIZE;
        if (fno == 0x0Du) {
            uint8_t *iop_ram = ps2cell_iop_ram_base();
            uint32_t iop_off = dst_ea & (PS2_IOP_RAM_SIZE - 1u);
            if (iop_ram && bytes > 0u && iop_off + bytes <= PS2_IOP_RAM_SIZE) {
                ps2cell_cdvd_read_sectors(lsn, sectors, iop_ram + iop_off);
            }
            static uint32_t cd_iop_count = 0;
            cd_iop_count++;
            if (cd_iop_count <= 10u || (cd_iop_count % 50u) == 0u) {
                ps2cell_log("ps2cell_sif_hle: CDVD_READ_IOP #%u lsn=%u sectors=%u (%u KB) -> iop=0x%08x\n",
                            cd_iop_count, lsn, sectors, (sectors * 2u), dst_ea);
            }
        } else {
            uint8_t *tmp = (uint8_t *)malloc(bytes);
            if (tmp) {
                int got = ps2cell_cdvd_read_sectors(lsn, sectors, tmp);
                if (got > 0) {
                    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
                    mem += ps2cell_ee_ram_size();
#endif
                    ps2cell_recomp_mem_write(mem, dst_ea, tmp, (size_t)got * PS2_CDVD_SECTOR_SIZE);
                }
                free(tmp);
            }
            static uint32_t cd_read_count = 0;
            cd_read_count++;
            if (cd_read_count <= 20u || (cd_read_count % 50u) == 0u) {
                ps2cell_log("ps2cell_sif_hle: CDVD_READ #%u lsn=%u sectors=%u (%u KB) -> ee=0x%08x\n",
                            cd_read_count, lsn, sectors, (sectors * 2u), dst_ea);
            }
        }
    }
    if (recv_buf && recv_size >= 4) ps2_wr_le32(recv_buf, 1u);
    return 0;
}

static void pad_write_dma_state(uint32_t port, uint32_t slot, uint32_t dma_ea) {
    if (dma_ea < 0x00100000u || dma_ea >= ps2cell_ee_ram_size() - 256u) return;
    uint8_t pad_frame[128];
    memset(pad_frame, 0, sizeof(pad_frame));

    int connected = (port == 0u && slot == 0u);
    int live = 0;
#if defined(PS2CELL_PS3)
    if (slot == 0u && port < 2u) {
        if (scePadGetState((int)port, 0) == scePadStateStable) {
            connected = 1;
            uint8_t raw[32];
            if (scePadRead((int)port, 0, raw) > 0) {
                memcpy(g_pad_last_raw[port], raw, 32u);
                g_pad_last_valid[port] = 1;
            }
            if (g_pad_last_valid[port]) {
                memcpy(pad_frame, g_pad_last_raw[port], 32u);
                live = 1;
            }
        } else {
            connected = (port == 0u);
            g_pad_last_valid[port] = 0;
        }
    }
#endif
    if (!live) {
        pad_frame[0] = 0x00u; /* ok */
        pad_frame[1] = 0x79u; /* DualShock 2 analog + pressure mode */
        pad_frame[2] = 0xFFu; /* buttons lo (active-low: all released) */
        pad_frame[3] = 0xFFu; /* buttons hi (active-low: all released) */
        pad_frame[4] = 0x7Fu; /* RX center */
        pad_frame[5] = 0x7Fu; /* RY center */
        pad_frame[6] = 0x7Fu; /* LX center */
        pad_frame[7] = 0x7Fu; /* LY center */
#if !defined(PS2CELL_PS3)
        const char *auto_x = getenv("SHAR_AUTO_PRESS_X");
        if (auto_x && port == 0u && slot == 0u) {
            uint32_t f0 = (uint32_t)atoi(auto_x);
            if (f0 > 0u && g_pad_frame_seq >= f0 && g_pad_frame_seq < f0 + 10u) {
                pad_frame[3] &= (uint8_t)~0x40u; /* Cross pressed */
                pad_frame[14] = 0xFFu;
            }
        }
        const char *auto_st = getenv("SHAR_AUTO_PRESS_START");
        if (auto_st && port == 0u && slot == 0u) {
            uint32_t f0 = (uint32_t)atoi(auto_st);
            if (f0 > 0u && g_pad_frame_seq >= f0 && g_pad_frame_seq < f0 + 15u) {
                pad_frame[2] &= (uint8_t)~0x08u; /* Start pressed */
            }
        }
#endif
    }
    if (connected) {
        /* Exact Sony PADMAN v4.0 (libpad v2.5) 128-byte padDmaBuffer layout */
        pad_frame[0x30u] = 1u; pad_frame[0x31u] = 1u; pad_frame[0x32u] = 1u; pad_frame[0x33u] = 1u; /* actData[0] */
        pad_frame[0x34u] = 1u; pad_frame[0x35u] = 1u; pad_frame[0x36u] = 1u; pad_frame[0x37u] = 1u; /* actData[1] */
        pad_frame[0x50u] = 4u; pad_frame[0x51u] = 0u; /* modeTable[0] = Digital */
        pad_frame[0x52u] = 7u; pad_frame[0x53u] = 0u; /* modeTable[1] = DualShock 2 */
        pad_frame[0x79u] = 0xFFu;           /* buttonInfo[0..3] = 0x0003FFFF (pressure supported) */
        pad_frame[0x7Au] = 0xFFu;
        pad_frame[0x7Bu] = 0x03u;
        pad_frame[0x7Cu] = 0x00u;
    }
    ps2_wr_le32(pad_frame + 0x58u, g_pad_frame_seq);   /* frame */
    ps2_wr_le32(pad_frame + 0x60u, 32u);               /* length = 32 bytes */
    pad_frame[0x64u] = connected ? 2u    : 0u;         /* modeConfig (>=2: DS2 configured) */
    pad_frame[0x65u] = connected ? 0x79u : 0x00u;      /* modeCurId (>>4 == 7: DualShock 2) */
    pad_frame[0x66u] = connected ? 2u    : 0u;         /* model (>=2: DualShock 2) */
    pad_frame[0x68u] = connected ? 2u    : 0u;         /* nrOfModes */
    pad_frame[0x69u] = connected ? 1u    : 0u;         /* modeCurOffs (index 1 -> 7) */
    pad_frame[0x6Au] = connected ? 2u    : 0u;         /* nrOfActuators */
    pad_frame[0x70u] = connected ? 6u    : 0u;         /* state: 6=Stable, 0=Discon */
    pad_frame[0x71u] = 0u;                             /* reqState: 0=Complete */
    pad_frame[0x72u] = connected ? 1u    : 0u;         /* ok */

    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif
    ps2cell_recomp_mem_write(mem, dma_ea + 0u,   pad_frame, 128u);
    ps2cell_recomp_mem_write(mem, dma_ea + 128u, pad_frame, 128u);
}

void ps2cell_hle_pad_poll_frame(void) {
    g_pad_frame_seq++;
    for (uint32_t p = 0; p < 2u; ++p) {
        for (uint32_t s = 0; s < 4u; ++s) {
            if (g_pad_dma_ea[p][s] != 0u) {
                pad_write_dma_state(p, s, g_pad_dma_ea[p][s]);
            }
        }
    }
}

static int hle_rpc_padman(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                          void *recv_buf, int recv_size, void *user) {
    (void)fno; (void)user;
    uint32_t cmd = 0u, port = 0u, slot = 0u, dma_ea = 0u;
    if ((sid == SIF_SID_PADMAN_0 || sid == SIF_SID_PADMAN_1) && send_buf && send_size >= 4) {
        cmd = ps2_rd_le32((const uint8_t *)send_buf + 0);
        if (send_size >= 12) {
            port = ps2_rd_le32((const uint8_t *)send_buf + 4);
            slot = ps2_rd_le32((const uint8_t *)send_buf + 8);
        }
        if (cmd == 0x00000001u && send_size >= 20) {
            dma_ea = ps2_rd_le32((const uint8_t *)send_buf + 16);
            if (port < 2u && slot < 4u) {
                g_pad_dma_ea[port][slot] = dma_ea;
                if (port == 0u && slot == 0u) {
                    ps2cell_log("ps2cell_sif_hle: PADMAN open(port=0, slot=0, dma=0x%08x)\n", dma_ea);
                }
            }
            pad_write_dma_state(port, slot, dma_ea);
        } else if (cmd == 0x00000005u && port < 2u && slot == 0u && send_size >= 22) {
            /* PAD_RPCCMD_SET_ACTDIRECT -> DualShock 3 rumble */
            scePadSetActDirect((int)port, (int)slot, (const unsigned char *)send_buf + 16);
        }
    }
    if (recv_buf && recv_size >= 4) {
        memset(recv_buf, 0, (size_t)recv_size);
        if (cmd == 18u) {
            /* PAD_RPCCMD_GET_MODVER: libpad v2.5 requires (ver >> 8) == 4 */
            ps2_wr_le32(recv_buf, 0x0400u);
            if (recv_size >= 16) ps2_wr_le32((uint8_t *)recv_buf + 12, 0x0400u);
        } else if (cmd == 1u) {
            /* PAD_RPCCMD_OPEN: [12]=1 (ok), [20]=IOP actuator/state buffer address */
            uint32_t iop_buf = 0x00020000u + ((port & 1u) * 4u + (slot & 3u)) * 256u;
            ps2_wr_le32(recv_buf, 1u);
            if (recv_size >= 16) ps2_wr_le32((uint8_t *)recv_buf + 12, 1u);
            if (recv_size >= 24) ps2_wr_le32((uint8_t *)recv_buf + 20, iop_buf);
        } else {
            /* Standard PADMAN commands read status at +12, +16 (cmd 10), or +20 (cmd 6/8) */
            ps2_wr_le32(recv_buf, 1u);
            if (recv_size >= 16) ps2_wr_le32((uint8_t *)recv_buf + 12, 1u);
            if (recv_size >= 20) ps2_wr_le32((uint8_t *)recv_buf + 16, 1u);
            if (recv_size >= 24) ps2_wr_le32((uint8_t *)recv_buf + 20, 1u);
        }
    }
    return 0;
}

static int hle_rpc_mcman(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                         void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)user;
    const uint8_t *in = (const uint8_t *)send_buf;
    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif
    int res = sceMcResSucceed;

    if (recv_buf && recv_size > 0) {
        memset(recv_buf, 0, (size_t)recv_size);
    }

    switch (fno) {
        case 0x70u: /* MCSERV INIT */
        case 0xFEu: /* XMCSERV INIT */
            sceMcInit();
            res = 0;
            if (recv_buf && recv_size >= 12) {
                ps2_wr_le32((uint8_t *)recv_buf + 0, 0u);
                ps2_wr_le32((uint8_t *)recv_buf + 4, 0x0300u); /* mcserv_version >= 0x20A (SDK 2.5+) */
                ps2_wr_le32((uint8_t *)recv_buf + 8, 0x0300u); /* mcman_version  >= 0x20E (SDK 2.5+) */
                return 0;
            }
            break;

        case 0x78u: /* MCSERV GET_INFO */
        case 0x01u: /* XMCSERV GET_INFO */
            if (in && send_size >= 32) {
                int port = (int)ps2_rd_le32(in + 4);
                int slot = (int)ps2_rd_le32(in + 8);
                uint32_t param_ea = ps2_rd_le32(in + 28);
                int type = 0, free_c = 0, fmt = 0;
                sceMcGetInfo(port, slot, &type, &free_c, &fmt);
                sceMcSync(0, NULL, &res);
                if (port != 0 || slot != 0) {
                    res = -10; /* PS2 no card */
                }
                if (param_ea >= 0x00100000u && param_ea < ps2cell_ee_ram_size() - 192u) {
                    uint8_t ep[192];
                    memset(ep, 0, sizeof(ep));
                    ps2_wr_le32(ep + 0, (uint32_t)type);
                    ps2_wr_le32(ep + 4, (uint32_t)free_c);
                    ps2_wr_le32(ep + 144, (uint32_t)fmt);
                    ps2cell_recomp_mem_write(mem, param_ea, ep, (fno == 0x01u) ? 192u : 64u);
                }
                static uint32_t mc_info_log = 0u;
                if (mc_info_log < 4u) {
                    mc_info_log++;
                    ps2cell_log("ps2cell_sif_hle: MCMAN GetInfo(port=%d, slot=%d) -> type=%d free=%d fmt=%d res=%d\n",
                                port, slot, type, free_c, fmt, res);
                }
            }
            break;

        case 0x71u: /* MCSERV OPEN (also MKDIR when flags == 0x40) */
        case 0x02u: /* XMCSERV OPEN */
            if (in && send_size >= 24) {
                int port  = (int)ps2_rd_le32(in + 0);
                int slot  = (int)ps2_rd_le32(in + 4);
                int flags = (int)ps2_rd_le32(in + 8);
                char path[256];
                size_t maxn = (size_t)(send_size - 20);
                if (maxn >= sizeof(path)) maxn = sizeof(path) - 1u;
                memcpy(path, in + 20, maxn);
                path[maxn] = '\0';
                if (flags == sceMcFileCreateDir) {
                    sceMcMkdir(port, slot, path);
                } else {
                    sceMcOpen(port, slot, path, flags);
                }
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x72u: /* MCSERV CLOSE */
        case 0x03u: /* XMCSERV CLOSE */
            if (in && send_size >= 4) {
                sceMcClose((int)ps2_rd_le32(in + 0));
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x75u: /* MCSERV SEEK */
        case 0x04u: /* XMCSERV SEEK */
            if (in && send_size >= 24) {
                int fd     = (int)ps2_rd_le32(in + 0);
                int offset = (int)ps2_rd_le32(in + 16);
                int origin = (int)ps2_rd_le32(in + 20);
                sceMcSeek(fd, offset, origin);
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x73u: /* MCSERV READ */
        case 0x05u: /* XMCSERV READ */
            if (in && send_size >= 32) {
                int fd            = (int)ps2_rd_le32(in + 0);
                int size          = (int)ps2_rd_le32(in + 12);
                uint32_t buf_ea   = ps2_rd_le32(in + 24);
                uint32_t param_ea = ps2_rd_le32(in + 28);
                if (size > 0 && size <= 4 * 1024 * 1024 && buf_ea >= 0x00100000u) {
                    uint8_t *tmp = (uint8_t *)malloc((size_t)size);
                    if (tmp) {
                        sceMcRead(fd, tmp, size);
                        sceMcSync(0, NULL, &res);
                        if (res > 0) {
                            ps2cell_recomp_mem_write(mem, buf_ea, tmp, (size_t)res);
                        }
                        free(tmp);
                    }
                }
                /* Zero mcEndParam size1/size2 so EE post-DMA align fixup doesn't clobber buffer */
                if (param_ea >= 0x00100000u && param_ea < ps2cell_ee_ram_size() - 64u) {
                    uint8_t z[16];
                    memset(z, 0, sizeof(z));
                    ps2cell_recomp_mem_write(mem, param_ea, z, sizeof(z));
                }
            }
            break;

        case 0x74u: /* MCSERV WRITE */
        case 0x06u: /* XMCSERV WRITE */
            if (in && send_size >= 48) {
                int fd          = (int)ps2_rd_le32(in + 0);
                int size        = (int)ps2_rd_le32(in + 12);
                int head_len    = (int)ps2_rd_le32(in + 20);
                uint32_t buf_ea = ps2_rd_le32(in + 24);
                int total = 0;
                if (head_len > 0 && head_len <= 16) {
                    sceMcWrite(fd, in + 32, head_len);
                    sceMcSync(0, NULL, &res);
                    if (res > 0) total += res;
                }
                if (size > 0 && size <= 4 * 1024 * 1024 && buf_ea >= 0x00100000u) {
                    uint8_t *tmp = (uint8_t *)malloc((size_t)size);
                    if (tmp) {
                        ps2cell_recomp_mem_read(mem, buf_ea, tmp, (size_t)size);
                        sceMcWrite(fd, tmp, size);
                        sceMcSync(0, NULL, &res);
                        if (res > 0) total += res;
                        free(tmp);
                    }
                }
                res = (total > 0 || (head_len == 0 && size == 0)) ? total : res;
            }
            break;

        case 0x7Au: /* MCSERV FLUSH */
        case 0x0Au: /* XMCSERV FLUSH */
            if (in && send_size >= 4) {
                int fd = (int)ps2_rd_le32(in + 0);
                if (fd < 0) {
                    res = sceMcResDeniedPermit;
                } else {
                    sceMcFlush(fd);
                    sceMcSync(0, NULL, &res);
                }
            }
            break;

        case 0x7Bu: /* MCSERV CH_DIR */
        case 0x0Cu: /* XMCSERV CH_DIR */
            if (in && send_size >= 24) {
                int port           = (int)ps2_rd_le32(in + 0);
                int slot           = (int)ps2_rd_le32(in + 4);
                uint32_t curdir_ea = ps2_rd_le32(in + 16);
                char path[256], pwd[256];
                size_t maxn = (size_t)(send_size - 20);
                if (maxn >= sizeof(path)) maxn = sizeof(path) - 1u;
                memcpy(path, in + 20, maxn);
                path[maxn] = '\0';
                pwd[0] = '\0';
                sceMcChdir(port, slot, path, pwd);
                sceMcSync(0, NULL, &res);
                if (curdir_ea >= 0x00100000u && curdir_ea < ps2cell_ee_ram_size() - 256u) {
                    ps2cell_recomp_mem_write(mem, curdir_ea, pwd, strlen(pwd) + 1u);
                }
            }
            break;

        case 0x76u: /* MCSERV GET_DIR */
        case 0x0Du: /* XMCSERV GET_DIR */
            if (in && send_size >= 24) {
                int port         = (int)ps2_rd_le32(in + 0);
                int slot         = (int)ps2_rd_le32(in + 4);
                unsigned mode    = ps2_rd_le32(in + 8);
                int maxent       = (int)ps2_rd_le32(in + 12);
                uint32_t mct_ea  = ps2_rd_le32(in + 16);
                char path[256];
                size_t maxn = (size_t)(send_size - 20);
                if (maxn >= sizeof(path)) maxn = sizeof(path) - 1u;
                memcpy(path, in + 20, maxn);
                path[maxn] = '\0';

                int alloc_ent = (maxent < 0) ? 1 : (maxent > 256 ? 256 : maxent);
                if (alloc_ent > 0) {
                    sceMcTblGetDir *tbl = (sceMcTblGetDir *)calloc((size_t)alloc_ent, sizeof(sceMcTblGetDir));
                    if (tbl) {
                        sceMcGetDir(port, slot, path, mode, maxent, tbl);
                        sceMcSync(0, NULL, &res);
                        int copy_cnt = (maxent < 0) ? ((res > 0) ? 1 : 0) : ((res < alloc_ent) ? res : alloc_ent);
                        if (copy_cnt > 0 && mct_ea >= 0x00100000u && mct_ea < ps2cell_ee_ram_size() - 64u) {
                            for (int i = 0; i < copy_cnt; ++i) {
                                uint8_t ent[64];
                                memset(ent, 0, sizeof(ent));
                                ent[0] = tbl[i]._Create.Resv2; ent[1] = tbl[i]._Create.Sec;
                                ent[2] = tbl[i]._Create.Min;   ent[3] = tbl[i]._Create.Hour;
                                ent[4] = tbl[i]._Create.Day;   ent[5] = tbl[i]._Create.Month;
                                ent[6] = (uint8_t)(tbl[i]._Create.Year & 0xFFu);
                                ent[7] = (uint8_t)(tbl[i]._Create.Year >> 8);
                                ent[8] = tbl[i]._Modify.Resv2; ent[9] = tbl[i]._Modify.Sec;
                                ent[10] = tbl[i]._Modify.Min;  ent[11] = tbl[i]._Modify.Hour;
                                ent[12] = tbl[i]._Modify.Day;  ent[13] = tbl[i]._Modify.Month;
                                ent[14] = (uint8_t)(tbl[i]._Modify.Year & 0xFFu);
                                ent[15] = (uint8_t)(tbl[i]._Modify.Year >> 8);
                                ps2_wr_le32(ent + 16, tbl[i].FileSizeByte);
                                ent[20] = (uint8_t)(tbl[i].AttrFile & 0xFFu);
                                ent[21] = (uint8_t)(tbl[i].AttrFile >> 8);
                                memcpy(ent + 32, tbl[i].EntryName, 32u);
                                ps2cell_recomp_mem_write(mem, mct_ea + (uint32_t)i * 64u, ent, 64u);
                            }
                        }
                        free(tbl);
                    }
                } else {
                    res = 0;
                }
                static uint32_t mc_dir_log = 0u;
                if (mc_dir_log < 16u) {
                    mc_dir_log++;
                    ps2cell_log("ps2cell_sif_hle: MCMAN GetDir(p=%d s=%d mode=%u max=%d '%s') -> %d\n",
                                port, slot, mode, maxent, path, res);
                }
            }
            break;

        case 0x7Cu: /* MCSERV SET_INFO (also sceMcRename when flags & 0x10!) */
        case 0x0Eu: /* XMCSERV SET_INFO */
            res = sceMcResSucceed;
            if (in && send_size >= 24) {
                int port        = (int)ps2_rd_le32(in + 0);
                int slot        = (int)ps2_rd_le32(in + 4);
                uint32_t valid  = ps2_rd_le32(in + 8);
                uint32_t mct_ea = ps2_rd_le32(in + 16);
                if ((valid & 0x10u) != 0u && mct_ea >= 0x00100000u && mct_ea < ps2cell_ee_ram_size() - 64u) {
                    char old_path[256];
                    char new_name[36];
                    size_t maxn = (size_t)(send_size - 20);
                    if (maxn >= sizeof(old_path)) maxn = sizeof(old_path) - 1u;
                    memcpy(old_path, in + 20, maxn);
                    old_path[maxn] = '\0';
                    memset(new_name, 0, sizeof(new_name));
                    ps2cell_recomp_mem_read(mem, mct_ea + 32u, new_name, 32u);
                    new_name[32] = '\0';
                    sceMcRename(port, slot, old_path, new_name);
                    sceMcSync(0, NULL, &res);
                    ps2cell_log("ps2cell_sif_hle: MCMAN Rename('%s' -> '%s') -> %d\n", old_path, new_name, res);
                }
            }
            break;

        case 0x79u: /* MCSERV DELETE */
        case 0x0Fu: /* XMCSERV DELETE */
            if (in && send_size >= 24) {
                int port = (int)ps2_rd_le32(in + 0);
                int slot = (int)ps2_rd_le32(in + 4);
                char path[256];
                size_t maxn = (size_t)(send_size - 20);
                if (maxn >= sizeof(path)) maxn = sizeof(path) - 1u;
                memcpy(path, in + 20, maxn);
                path[maxn] = '\0';
                sceMcDelete(port, slot, path);
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x77u: /* MCSERV FORMAT */
        case 0x10u: /* XMCSERV FORMAT */
            if (in && send_size >= 12) {
                sceMcFormat((int)ps2_rd_le32(in + 4), (int)ps2_rd_le32(in + 8));
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x80u: /* MCSERV UNFORMAT */
        case 0x11u: /* XMCSERV UNFORMAT */
            if (in && send_size >= 12) {
                sceMcUnformat((int)ps2_rd_le32(in + 4), (int)ps2_rd_le32(in + 8));
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x12u: /* XMCSERV GET_ENT_SPACE */
            if (in && send_size >= 24) {
                sceMcGetEntSpace((int)ps2_rd_le32(in + 0), (int)ps2_rd_le32(in + 4), "");
                sceMcSync(0, NULL, &res);
            }
            break;

        case 0x15u: /* XMCSERV GET_SLOT_MAX (sceMcGetSlotMax) */
            if (in && send_size >= 8) {
                int port = (int)ps2_rd_le32(in + 4);
                res = (port == 0) ? 1 : 0; /* 1 virtual Memory Card slot on Port 1 */
            } else {
                res = 1;
            }
            break;

        default:
            res = sceMcResSucceed;
            break;
    }

    if (recv_buf && recv_size >= 4) {
        ps2_wr_le32(recv_buf, (uint32_t)res);
    }
    return 0;
}

static int hle_rpc_sdr(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                       void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)fno; (void)send_buf; (void)send_size; (void)user;
    if (recv_buf && recv_size >= 4) ps2_wr_le32(recv_buf, 0u);
    return 0;
}

static int hle_rpc_lgdev(uint32_t sid, uint32_t fno, void *send_buf, int send_size,
                         void *recv_buf, int recv_size, void *user) {
    (void)sid; (void)send_buf; (void)send_size; (void)user;
    if (recv_buf && recv_size >= 4) {
        memset(recv_buf, 0, (size_t)recv_size);
        if (fno == 12u) { /* LGDEV_CMD_INIT / GetVersion: report 1.08 (0x0108), 0 wheels attached */
            ps2_wr_le32((uint8_t *)recv_buf + 0, 0u);
            if (recv_size >= 8) ps2_wr_le32((uint8_t *)recv_buf + 4, 0x0108u);
        } else {
            /* Report LGDEV_ERR_NO_MORE_DEVICES (-1 / error) so game uses standard DualShock */
            ps2_wr_le32((uint8_t *)recv_buf + 0, 0x80000001u);
        }
    }
    return 0;
}

void ps2cell_hle_sif_init(void) {
#if defined(PS2CELL_PS3)
    sif_init_locks();
#endif
    g_next_mod_id = 16u;
    iop_heap_reset();
    g_rpc_log_count = 0u;
    memset(g_pad_dma_ea, 0, sizeof(g_pad_dma_ea));
#if defined(PS2CELL_PS3)
    g_pad_last_valid[0] = g_pad_last_valid[1] = 0;
#endif
    g_pad_frame_seq = 1u;
    ps2cell_iop_register_rpc(SIF_SID_FILEIO,          "FILEIO",          hle_rpc_fileio,          NULL);
    ps2cell_iop_register_rpc(SIF_SID_IOPHEAP,         "IOPHEAP",         hle_rpc_iopheap,         NULL);
    ps2cell_iop_register_rpc(SIF_SID_LOADFILE,        "LOADFILE",        hle_rpc_loadfile,        NULL);
    ps2cell_iop_register_rpc(SIF_SID_PADMAN_0,        "PADMAN_0",        hle_rpc_padman,          NULL);
    ps2cell_iop_register_rpc(SIF_SID_PADMAN_1,        "PADMAN_1",        hle_rpc_padman,          NULL);
    ps2cell_iop_register_rpc(SIF_SID_MCMAN,           "MCMAN",           hle_rpc_mcman,           NULL);
    ps2cell_iop_register_rpc(SIF_SID_CDVD_INIT,       "CDVD_INIT",       hle_rpc_cdvd_init,       NULL);
    ps2cell_iop_register_rpc(SIF_SID_CDVD_SCMD,       "CDVD_SCMD",       hle_rpc_cdvd_scmd,       NULL);
    ps2cell_iop_register_rpc(SIF_SID_CDVD_NCMD,       "CDVD_NCMD",       hle_rpc_cdvd_ncmd,       NULL);
    ps2cell_iop_register_rpc(SIF_SID_CDVD_SEARCHFILE, "CDVD_SEARCHFILE", hle_rpc_cdvd_searchfile, NULL);
    ps2cell_iop_register_rpc(SIF_SID_CDVD_DISKREADY,  "CDVD_DISKREADY",  hle_rpc_cdvd_diskready,  NULL);
    ps2cell_iop_register_rpc(SIF_SID_SDR,             "SDRDRV",          hle_rpc_sdr,             NULL);
    for (uint32_t i = 1; i <= 5; ++i) {
        ps2cell_iop_register_rpc(SIF_SID_MTAP_BASE + i, "MTAPMAN", hle_rpc_padman, NULL);
    }
    ps2cell_iop_register_rpc(SIF_SID_LGDEV,           "LGDEV",           hle_rpc_lgdev,           NULL);
}

/* ---------------- Guest MIPS EABI64 libsif HLE Entry Points ---------------- */

void ps2cell_hle_sceSifInitCmd(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)mem;
    ctx->r[2] = 0ULL;
}

void ps2cell_hle_sceSifInitRpc(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)mem;
    ctx->r[2] = 0ULL;
}

void ps2cell_hle_sceSifBindRpc(ps2_cpu_t *ctx, uint8_t *mem) {
    uint32_t cd_ea = (uint32_t)ctx->r[4];
    uint32_t sid   = (uint32_t)ctx->r[5];
    if (cd_ea != 0u) {
        ps2_ee_wr32(mem, cd_ea + 0x00u, 0u);   /* rpcd.paddr = 0 (idle) */
        ps2_ee_wr32(mem, cd_ea + 0x24u, sid);  /* serve = sid (non-zero => bound!) */
    }
    if (g_rpc_log_count < 40u) {
        g_rpc_log_count++;
        ps2cell_log("ps2cell_sif_hle: sceSifBindRpc(cd=0x%08x, sid=0x%08x) -> OK\n", cd_ea, sid);
    }
    ctx->r[2] = 0ULL;
}

uint64_t g_prof_sif_us = 0ULL;

void ps2cell_hle_sceSifCallRpc(ps2_cpu_t *ctx, uint8_t *mem) {
    int is_main = (GetThreadId() == 1);
    uint64_t tr0 = is_main ? ps2cell_time_us() : 0ULL;
    uint32_t cd_ea     = (uint32_t)ctx->r[4];
    uint32_t fno       = (uint32_t)ctx->r[5];
    uint32_t mode      = (uint32_t)ctx->r[6];
    uint32_t send_ea   = (uint32_t)ctx->r[7];
    int32_t  send_size = (int32_t)ctx->r[8];
    uint32_t recv_ea   = (uint32_t)ctx->r[9];
    int32_t  recv_size = (int32_t)ctx->r[10];
    uint32_t end_func  = (uint32_t)ctx->r[11];
    uint32_t end_para  = ps2_ee_rd32(mem, (uint32_t)ctx->r[29]);
    (void)mode;

    uint32_t sid = (cd_ea != 0u) ? ps2_ee_rd32(mem, cd_ea + 0x24u) : 0u;
#ifdef PS2CELL_RECOMP_TRACE
    if (sid != SIF_SID_SDR && sid != SIF_SID_IOPHEAP && g_rpc_log_count < 200u) {
        g_rpc_log_count++;
        ps2cell_log("ps2cell_sif_hle: CallRpc(sid=0x%08x, fno=%u, send=0x%x/%d, recv=0x%x/%d, cb=0x%x)\n",
                    sid, fno, send_ea, send_size, recv_ea, recv_size, end_func);
    }
#endif

    uint8_t stack_send[256];
    uint8_t stack_recv[256];
    uint8_t *sbuf = NULL;
    uint8_t *rbuf = NULL;
    if (send_ea && send_size > 0) {
        sbuf = (send_size <= (int32_t)sizeof(stack_send)) ? stack_send : (uint8_t *)malloc((size_t)send_size);
        if (sbuf) ps2cell_recomp_mem_read(mem, send_ea, sbuf, (size_t)send_size);
    }
    if (recv_ea && recv_size > 0) {
        if (recv_size <= (int32_t)sizeof(stack_recv)) {
            rbuf = stack_recv;
            memset(rbuf, 0, (size_t)recv_size);
        } else {
            rbuf = (uint8_t *)calloc(1, (size_t)recv_size);
        }
    }

    extern volatile uint32_t g_ps2cell_last_rpc_sid;
    extern volatile uint32_t g_ps2cell_last_rpc_fno;
    g_ps2cell_last_rpc_sid = sid;
    g_ps2cell_last_rpc_fno = fno;
    /* Release EE single-core execution lock around slow blocking host I/O (CDVD/MC)
     * and serialize slow I/O on a separate mutex so tid=1 PADMAN/RADSOUND RPCs never
     * stall waiting for background ISO/HDD reads! */
    int slow_io = (sid == SIF_SID_CDVD_NCMD || sid == SIF_SID_CDVD_SEARCHFILE || sid == SIF_SID_MCMAN);
    int ee_d = slow_io ? ps2cell_ee_cpu_release_all() : 0;
    if (slow_io) sif_io_lock(); else sif_lock();
    int rc = ps2cell_iop_call_rpc_by_sid(sid, fno, sbuf, send_size, rbuf, recv_size);
    if (slow_io) sif_io_unlock(); else sif_unlock();
    if (ee_d > 0) ps2cell_ee_cpu_reacquire(ee_d);
    if (rc < 0 && g_rpc_log_count < 80u) {
        g_rpc_log_count++;
        ps2cell_log("ps2cell_sif_hle: unhandled custom RPC sid=0x%08x fno=%u send=%d recv=%d\n",
                    sid, fno, send_size, recv_size);
    }

    if (rbuf && recv_ea && recv_size > 0) {
        ps2cell_recomp_mem_write(mem, recv_ea, rbuf, (size_t)recv_size);
    }
    if (sbuf && sbuf != stack_send) free(sbuf);
    if (rbuf && rbuf != stack_recv) free(rbuf);
    if (is_main) g_prof_sif_us += (ps2cell_time_us() - tr0);

    if (cd_ea != 0u) {
        ps2_ee_wr32(mem, cd_ea + 0x00u, 0u); /* rpcd.paddr = 0 (completed) */
    }

    /* Invoke optional guest async completion callback end_func(end_para) */
    if (end_func != 0u) {
        uint64_t saved_r[32];
        memcpy(saved_r, ctx->r, sizeof(saved_r));
        ctx->r[4] = (uint64_t)end_para;
        ps2cell_recomp_call(ctx, mem, end_func);
        memcpy(ctx->r, saved_r, sizeof(saved_r));
    }

    ctx->r[2] = 0ULL;
}

void ps2cell_hle_sceSifCheckStatRpc(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)mem;
    ctx->r[2] = 0ULL; /* 0 = completed/idle */
}

void ps2cell_hle_sceSifGetOtherData(ps2_cpu_t *ctx, uint8_t *mem) {
    /* int sceSifGetOtherData(sceSifReceiveData *rd, void *src_iop, void *dst_ee, int size, int mode) */
    uint32_t rd_ea   = (uint32_t)ctx->r[4];
    uint32_t src_iop = (uint32_t)ctx->r[5];
    uint32_t dst_ee  = (uint32_t)ctx->r[6];
    int32_t  size    = (int32_t)ctx->r[7];
    uint8_t *iop_ram = ps2cell_iop_ram_base();

    if (iop_ram && dst_ee != 0u && size > 0 && size <= (int32_t)PS2_IOP_RAM_SIZE) {
        uint32_t src_off = src_iop & (PS2_IOP_RAM_SIZE - 1u);
        uint32_t copy_n  = (uint32_t)size;
        if (src_off + copy_n > PS2_IOP_RAM_SIZE) {
            copy_n = PS2_IOP_RAM_SIZE - src_off;
        }
        ps2cell_recomp_mem_write(mem, dst_ee, iop_ram + src_off, (size_t)copy_n);
        static uint32_t s_god_log = 0u;
        if (s_god_log < 4u) {
            s_god_log++;
            ps2cell_log("ps2cell_sif_hle: sceSifGetOtherData #%u iop=0x%08x -> ee=0x%08x (%u B)\n",
                        s_god_log, src_iop, dst_ee, copy_n);
        }
    }
    if (rd_ea != 0u) {
        ps2_ee_wr32(mem, rd_ea + 0u, 0u); /* rpcd.paddr = 0 (transfer complete) */
    }
    ctx->r[2] = 0ULL;
}

void ps2cell_hle_sceSifRebootIop(ps2_cpu_t *ctx, uint8_t *mem) {
    uint32_t img_ea = (uint32_t)ctx->r[4];
    char img[128] = { 0 };
    if (img_ea) read_guest_cstr(mem, img_ea, img, sizeof(img));
    ps2cell_log("ps2cell_sif_hle: sceSifRebootIop('%s') -> OK\n", img);
    ctx->r[2] = 1ULL;
}

void ps2cell_hle_sceSifSyncIop(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)mem;
    ctx->r[2] = 1ULL; /* 1 = IOP reboot completed */
}
