/* libps2cell Tier 1B — Clean-Room PS2 Hardware MMIO Register Decoder.
 * Routes guest writes to 0x10000000-0x12001080 directly into libps2cell's
 * shared DMAC, VIF1, GIF, GS, Timers, INTC, and SIF engines. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "sce/eekernel.h"
#include "sce/eeregs.h"
#include "sce/libdma.h"

#include <string.h>

typedef struct ps2_dmac_chan_regs {
    uint32_t chcr;
    uint32_t madr;
    uint32_t qwc;
    uint32_t tadr;
    uint32_t asr0;
    uint32_t asr1;
    uint32_t sadr;
} ps2_dmac_chan_regs_t;

static ps2_dmac_chan_regs_t g_dmac[10];
static uint32_t g_dmac_ctrl   = 0;
static uint32_t g_dmac_stat   = 0;
static uint32_t g_dmac_pcr    = 0;
static uint32_t g_dmac_sqwc   = 0;
static uint32_t g_dmac_rbsr   = 0;
static uint32_t g_dmac_rbor   = 0;
static uint32_t g_dmac_enabler = 0;

static uint32_t g_intc_stat   = 0;
static uint32_t g_intc_mask   = 0;

/* SIF registers (0x1000F200-0x1000F260): SMFLAG bit 17+18 indicate IOP ready */
static uint32_t g_sif_mscom   = 0;
static uint32_t g_sif_smcom   = 0;
static uint32_t g_sif_msflg   = 0;
static uint32_t g_sif_smflg   = 0x00060000u; /* SIF_STAT_SIFINIT | SIF_STAT_BOOTEND */
static uint32_t g_sif_ctrl    = 0;

/* GS Privileged registers (0x12000000-0x12001080) */
static uint64_t g_gs_pmode    = 0;
static uint64_t g_gs_smode2   = 0;
static uint64_t g_gs_dispfb1  = 0;
static uint64_t g_gs_display1 = 0;
static uint64_t g_gs_dispfb2  = 0;
static uint64_t g_gs_display2 = 0;
static uint64_t g_gs_bgcolor  = 0;
static uint64_t g_gs_csr      = 0x0000000000000008ULL; /* VSINT bit */
static uint64_t g_gs_imr      = 0x0000FF00ULL;
static uint64_t g_gs_busdir   = 0;
static uint64_t g_gs_siglblid = 0;

void ps2cell_mmio_reset(void) {
    memset(g_dmac, 0, sizeof(g_dmac));
    g_dmac_ctrl = 0;
    g_dmac_stat = 0;
    g_dmac_pcr  = 0;
    g_dmac_sqwc = 0;
    g_dmac_rbsr = 0;
    g_dmac_rbor = 0;
    g_dmac_enabler = 0;
    g_intc_stat = 0;
    g_intc_mask = 0;
    g_sif_mscom = 0;
    g_sif_smcom = 0;
    g_sif_msflg = 0;
    g_sif_smflg = 0x00060000u;
    g_sif_ctrl  = 0;
    g_gs_pmode  = 0;
    g_gs_smode2 = 0;
    g_gs_dispfb1 = g_gs_display1 = 0;
    g_gs_dispfb2 = g_gs_display2 = 0;
    g_gs_bgcolor = 0;
    g_gs_csr    = 0x00000008ULL;
    g_gs_imr    = 0x0000FF00ULL;
    g_gs_busdir = 0;
    g_gs_siglblid = 0;
}

static int dmac_addr_to_chan(uint32_t addr, uint32_t *reg_off) {
    uint32_t base = addr & 0xFFFFFF00u;
    *reg_off = addr & 0xFFu;
    switch (base) {
        case 0x10008000u: return SCE_DMA_VIF0;
        case 0x10009000u: return SCE_DMA_VIF1;
        case 0x1000A000u: return SCE_DMA_GIF;
        case 0x1000B000u: return SCE_DMA_fromIPU;
        case 0x1000B400u: return SCE_DMA_toIPU;
        case 0x1000C000u: return SCE_DMA_SIF0;
        case 0x1000C400u: return SCE_DMA_SIF1;
        case 0x1000C800u: return SCE_DMA_SIF2;
        case 0x1000D000u: return SCE_DMA_fromSPR;
        case 0x1000D400u: return SCE_DMA_toSPR;
        default: return -1;
    }
}

static void dmac_kick_channel(int ch) {
    ps2_dmac_chan_regs_t *r = &g_dmac[ch];
    uint32_t mode = (r->chcr >> 2) & 3u;  /* 0=Normal, 1=Chain, 2=Interleave */
    bool     tte  = ((r->chcr >> 6) & 1u) != 0u;

    if (ch == SCE_DMA_VIF1 || ch == SCE_DMA_GIF) {
        if (mode == 0u) {
            void *src = ps2cell_ee_to_host(r->madr);
            if (src && r->qwc > 0u) {
                ps2_dmac_send_normal(ch, src, r->qwc);
            }
            r->madr += r->qwc * 16u;
            r->qwc = 0u;
        } else {
            void *tag = ps2cell_ee_to_host(r->tadr);
            if (tag) {
                ps2_dmac_send_chain(ch, tag, tte);
            }
            r->qwc = 0u;
        }
    } else if (ch == SCE_DMA_fromSPR || ch == SCE_DMA_toSPR) {
        uint8_t *spr = ps2cell_scratchpad_base();
        void    *ram = ps2cell_ee_to_host(r->madr);
        uint32_t bytes = r->qwc * 16u;
        if (spr && ram && bytes > 0u && (r->sadr & 0x3FFFu) + bytes <= PS2_SCRATCHPAD_SIZE) {
            if (ch == SCE_DMA_fromSPR) {
                memcpy(ram, spr + (r->sadr & 0x3FFFu), bytes);
            } else {
                memcpy(spr + (r->sadr & 0x3FFFu), ram, bytes);
            }
        }
        r->madr += bytes;
        r->sadr = (r->sadr + bytes) & 0x3FFFu;
        r->qwc  = 0u;
    }

    /* Clear STR bit (transfer finished synchronously) and latch CIS bit in D_STAT */
    r->chcr &= ~(1u << 8);
    g_dmac_stat |= (1u << (uint32_t)ch);
}

static uint32_t g_mmio_trace_cnt = 0;

uint32_t ps2cell_mmio_rd32(uint32_t addr) {
    if (g_mmio_trace_cnt < 40u) {
        g_mmio_trace_cnt++;
        ps2cell_log("  [MMIO RD32 #%u] addr=0x%08x\n", g_mmio_trace_cnt, addr);
    }
    /* Timers T0..T3 (0x10000000..0x10001830) */
    if (addr >= 0x10000000u && addr < 0x10002000u) {
        uint32_t idx = (addr - 0x10000000u) >> 11;
        uint32_t reg = addr & 0xFFu;
        if (idx < 4u) {
            if (reg == 0x00u) {
                switch (idx) {
                    case 0: return DGET_T0_COUNT();
                    case 1: return DGET_T1_COUNT();
                    case 2: return DGET_T2_COUNT();
                    default: return DGET_T3_COUNT();
                }
            } else if (reg == 0x10u) {
                switch (idx) {
                    case 0: return DGET_T0_MODE();
                    case 1: return DGET_T1_MODE();
                    case 2: return DGET_T2_MODE();
                    default: return DGET_T3_MODE();
                }
            } else if (reg == 0x20u) {
                switch (idx) {
                    case 0: return DGET_T0_COMP();
                    case 1: return DGET_T1_COMP();
                    case 2: return DGET_T2_COMP();
                    default: return DGET_T3_COMP();
                }
            }
        }
        return 0u;
    }

    /* DMAC channel registers */
    uint32_t off = 0;
    int ch = dmac_addr_to_chan(addr, &off);
    if (ch >= 0) {
        switch (off) {
            case 0x00u: return g_dmac[ch].chcr;
            case 0x10u: return g_dmac[ch].madr;
            case 0x20u: return g_dmac[ch].qwc;
            case 0x30u: return g_dmac[ch].tadr;
            case 0x40u: return g_dmac[ch].asr0;
            case 0x50u: return g_dmac[ch].asr1;
            case 0x80u: return g_dmac[ch].sadr;
            default:    return 0u;
        }
    }

    /* DMAC global registers */
    switch (addr) {
        case 0x1000E000u: return g_dmac_ctrl;
        case 0x1000E010u: return g_dmac_stat;
        case 0x1000E020u: return g_dmac_pcr;
        case 0x1000E030u: return g_dmac_sqwc;
        case 0x1000E040u: return g_dmac_rbsr;
        case 0x1000E050u: return g_dmac_rbor;
        case 0x1000F520u: return g_dmac_enabler;
        /* INTC */
        case 0x1000F000u: return g_intc_stat;
        case 0x1000F010u: return g_intc_mask;
        /* SIF */
        case 0x1000F200u: return g_sif_mscom;
        case 0x1000F210u: return g_sif_smcom;
        case 0x1000F220u: return g_sif_msflg;
        case 0x1000F230u: return g_sif_smflg;
        case 0x1000F240u: return g_sif_ctrl;
        /* VIF1 / GIF status (always idle/ready) */
        case 0x10003020u: return 0u; /* GIF_STAT */
        case 0x10003C00u: return 0u; /* VIF1_STAT */
        default: break;
    }

    if (addr >= 0x12000000u && addr < 0x12002000u) {
        uint64_t v64 = ps2cell_mmio_rd64(addr & ~7u);
        return (addr & 4u) ? (uint32_t)(v64 >> 32) : (uint32_t)(v64 & 0xFFFFFFFFu);
    }
    return 0u;
}

uint64_t ps2cell_mmio_rd64(uint32_t addr) {
    switch (addr) {
        case 0x12000000u: return g_gs_pmode;
        case 0x12000020u: return g_gs_smode2;
        case 0x12000070u: return g_gs_dispfb1;
        case 0x12000080u: return g_gs_display1;
        case 0x12000090u: return g_gs_dispfb2;
        case 0x120000A0u: return g_gs_display2;
        case 0x120000E0u: return g_gs_bgcolor;
        case 0x12001000u: {
            /* Toggle FIELD bit (bit 13) and assert VSINT (bit 3) so VSync polls advance */
            g_gs_csr ^= (1ULL << 13);
            g_gs_csr |= (1ULL << 3);
            return g_gs_csr;
        }
        case 0x12001010u: return g_gs_imr;
        case 0x12001040u: return g_gs_busdir;
        case 0x12001080u: return g_gs_siglblid;
        default:
            return (uint64_t)ps2cell_mmio_rd32(addr);
    }
}

void ps2cell_mmio_wr32(uint32_t addr, uint32_t val) {
    /* Timers T0..T3 */
    if (addr >= 0x10000000u && addr < 0x10002000u) {
        uint32_t idx = (addr - 0x10000000u) >> 11;
        uint32_t reg = addr & 0xFFu;
        if (idx < 4u) {
            if (reg == 0x00u) {
                switch (idx) {
                    case 0: DPUT_T0_COUNT(val); break;
                    case 1: DPUT_T1_COUNT(val); break;
                    case 2: DPUT_T2_COUNT(val); break;
                    default: DPUT_T3_COUNT(val); break;
                }
            } else if (reg == 0x10u) {
                switch (idx) {
                    case 0: DPUT_T0_MODE(val); break;
                    case 1: DPUT_T1_MODE(val); break;
                    case 2: DPUT_T2_MODE(val); break;
                    default: DPUT_T3_MODE(val); break;
                }
            } else if (reg == 0x20u) {
                switch (idx) {
                    case 0: DPUT_T0_COMP(val); break;
                    case 1: DPUT_T1_COMP(val); break;
                    case 2: DPUT_T2_COMP(val); break;
                    default: DPUT_T3_COMP(val); break;
                }
            }
        }
        return;
    }

    /* DMAC channel registers */
    uint32_t off = 0;
    int ch = dmac_addr_to_chan(addr, &off);
    if (ch >= 0) {
        switch (off) {
            case 0x00u:
                g_dmac[ch].chcr = val;
                if (val & (1u << 8)) {
                    dmac_kick_channel(ch);
                }
                break;
            case 0x10u: g_dmac[ch].madr = val; break;
            case 0x20u: g_dmac[ch].qwc  = val & 0xFFFFu; break;
            case 0x30u: g_dmac[ch].tadr = val; break;
            case 0x40u: g_dmac[ch].asr0 = val; break;
            case 0x50u: g_dmac[ch].asr1 = val; break;
            case 0x80u: g_dmac[ch].sadr = val & 0x3FFFu; break;
            default: break;
        }
        return;
    }

    switch (addr) {
        case 0x1000E000u: g_dmac_ctrl = val; return;
        case 0x1000E010u:
            /* D_STAT: low 16 bits W1C, high 16 bits toggle */
            g_dmac_stat &= ~(val & 0x0000FFFFu);
            g_dmac_stat ^=  (val & 0xFFFF0000u);
            return;
        case 0x1000E020u: g_dmac_pcr  = val; return;
        case 0x1000E030u: g_dmac_sqwc = val; return;
        case 0x1000E040u: g_dmac_rbsr = val; return;
        case 0x1000E050u: g_dmac_rbor = val; return;
        case 0x1000F590u: g_dmac_enabler = val; return;
        /* INTC: STAT is W1C, MASK is write-1-to-toggle */
        case 0x1000F000u: g_intc_stat &= ~val; return;
        case 0x1000F010u: g_intc_mask ^=  val; return;
        /* SIF */
        case 0x1000F200u: g_sif_mscom = val; return;
        case 0x1000F220u: g_sif_msflg |= val; return;
        case 0x1000F230u: g_sif_smflg &= ~val; return;
        case 0x1000F240u: g_sif_ctrl  = val; return;
        default: break;
    }

    if (addr >= 0x12000000u && addr < 0x12002000u) {
        ps2cell_mmio_wr64(addr & ~7u, (uint64_t)val);
    }
}

void ps2cell_mmio_wr64(uint32_t addr, uint64_t val) {
    switch (addr) {
        case 0x12000000u: g_gs_pmode    = val; return;
        case 0x12000020u: g_gs_smode2   = val; return;
        case 0x12000070u: g_gs_dispfb1  = val; return;
        case 0x12000080u: g_gs_display1 = val; return;
        case 0x12000090u: g_gs_dispfb2  = val; return;
        case 0x120000A0u: g_gs_display2 = val; return;
        case 0x120000E0u: g_gs_bgcolor  = val; return;
        case 0x12001000u:
            /* GS_CSR: low 5 bits W1C; bit 9 = reset */
            if (val & (1ULL << 9)) {
                g_gs_csr = 0x00000008ULL;
            } else {
                g_gs_csr &= ~(val & 0x1FULL);
            }
            return;
        case 0x12001010u: g_gs_imr      = val; return;
        case 0x12001040u: g_gs_busdir   = val; return;
        case 0x12001080u: g_gs_siglblid = val; return;
        default:
            ps2cell_mmio_wr32(addr, (uint32_t)(val & 0xFFFFFFFFu));
            return;
    }
}

void ps2cell_mmio_wr128(uint32_t addr, uint64_t lo, uint64_t hi) {
    uint32_t qw_le[4];
    ps2_wr_le32(&qw_le[0], (uint32_t)(lo & 0xFFFFFFFFu));
    ps2_wr_le32(&qw_le[1], (uint32_t)(lo >> 32));
    ps2_wr_le32(&qw_le[2], (uint32_t)(hi & 0xFFFFFFFFu));
    ps2_wr_le32(&qw_le[3], (uint32_t)(hi >> 32));

    if (addr >= 0x10005000u && addr < 0x10006000u) {
        /* Direct VIF1 FIFO write */
        ps2_vif1_t *vif = ps2cell_get_vif1();
        if (vif) ps2_vif1_feed(vif, qw_le, 4u);
    } else if (addr >= 0x10006000u && addr < 0x10007000u) {
        /* Direct GIF FIFO write (PATH3) */
        ps2_gs_t *gs = ps2cell_get_gs();
        if (gs) ps2_gs_feed_gif(gs, qw_le, 1u);
    } else {
        ps2cell_mmio_wr64(addr, lo);
    }
}
