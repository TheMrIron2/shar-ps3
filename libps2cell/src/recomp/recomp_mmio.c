/* libps2cell Tier 1B — Clean-Room PS2 Hardware MMIO Register Decoder.
 * Routes guest writes to 0x10000000-0x12001080 directly into libps2cell's
 * shared DMAC, VIF1, GIF, GS, Timers, INTC, and SIF engines. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/ipu.h"
#include "ps2cell/mem.h"
#include "ps2cell/overlay.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "ps2cell/spu2.h"
#include "sce/eekernel.h"
#include "sce/eeregs.h"
#include "sce/libdma.h"

#include <stdlib.h>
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
static int      g_mfifo_armed  = 0;

static inline uint32_t mfifo_wrap(uint32_t addr) {
    return g_dmac_rbor | (addr & g_dmac_rbsr);
}

static inline int dmac_is_mfifo_chan(int ch) {
    uint32_t mfd = (g_dmac_ctrl >> 2) & 3u;
    if (mfd == 2u && ch == SCE_DMA_VIF1) return 1;
    if (mfd == 3u && ch == SCE_DMA_GIF)  return 1;
    return 0;
}

static uint64_t g_prof_dmac_copy_us = 0ULL;

static inline void dmac_read_bus(const uint8_t *mem, uint32_t bus_addr, void *dst, uint32_t len) {
    uint64_t tc0 = (len >= 64u) ? ps2cell_time_us() : 0ULL;
    if ((bus_addr & 0x80000000u) != 0u || (bus_addr & 0xF0000000u) == 0x70000000u) {
        const uint8_t *spr = ps2cell_scratchpad_base();
        uint32_t off = bus_addr & 0x3FFFu;
        if (spr && off + len <= PS2_SCRATCHPAD_SIZE) {
            memcpy(dst, spr + off, len);
        } else {
            memset(dst, 0, len);
        }
    } else {
        ps2cell_recomp_mem_read(mem, bus_addr & 0x1FFFFFFFu, dst, len);
    }
    if (tc0) g_prof_dmac_copy_us += (ps2cell_time_us() - tc0);
}

static inline void dmac_read_mfifo_ring(const uint8_t *mem, uint32_t ring_addr, void *dst, uint32_t len) {
    uint64_t tc0 = (len >= 64u) ? ps2cell_time_us() : 0ULL;
    uint8_t *out = (uint8_t *)dst;
    uint32_t ring_size = g_dmac_rbsr + 16u;
    if (ring_size == 0u || (ring_size & (ring_size - 1u)) != 0u) {
        ps2cell_recomp_mem_read(mem, ring_addr, out, len);
        if (tc0) g_prof_dmac_copy_us += (ps2cell_time_us() - tc0);
        return;
    }
    uint32_t cur = mfifo_wrap(ring_addr);
    while (len > 0u) {
        uint32_t end_ring = g_dmac_rbor + ring_size;
        uint32_t chunk = end_ring - cur;
        if (chunk > len) chunk = len;
        ps2cell_recomp_mem_read(mem, cur, out, chunk);
        out += chunk;
        len -= chunk;
        cur = mfifo_wrap(cur + chunk);
    }
    if (tc0) g_prof_dmac_copy_us += (ps2cell_time_us() - tc0);
}

static inline void dmac_push_vif1_bus_spu(const uint8_t *mem, uint32_t bus_addr, uint32_t len, int allow_zero_copy) {
#if PS2CELL_RECOMP_REV_MEM
    /* Zero-copy SPE 1 direct reversed-RAM REF fetch: PPU pushes a 16-byte descriptor
     * instead of byte-reversing megabytes of static mesh/texture buffers on PPU! */
    if (allow_zero_copy && len >= 64u && (bus_addr & 0x80000000u) == 0u &&
        (bus_addr & 0xF0000000u) != 0x70000000u)
    {
        uint32_t masked = bus_addr & 0x1FFFFFFFu;
        if (ps2_addr_is_ram(masked)) {
            uint32_t off = masked & PS2_EE_RAM_MASK;
            uint32_t ram_sz = ps2cell_ee_ram_size();
            if ((off & 15u) == 0u && (len & 15u) == 0u && off + len <= ram_sz) {
                ps2cell_vif_spu_push_rev_ref_deferred(off, len);
                return;
            }
        }
    }
#else
    (void)allow_zero_copy;
#endif
    uint32_t rem = len;
    uint32_t ea  = bus_addr;
    while (rem > 0u) {
        uint32_t chunk = 0u;
        uint8_t *dst = ps2cell_vif_spu_reserve_in(rem, &chunk);
        dmac_read_bus(mem, ea, dst, chunk);
        ps2cell_vif_spu_commit_in_deferred(chunk);
        ea  += chunk;
        rem -= chunk;
    }
}

static inline void dmac_push_vif1_mfifo_spu(const uint8_t *mem, uint32_t ring_addr, uint32_t len) {
    uint32_t rem = len;
    uint32_t cur = mfifo_wrap(ring_addr);
    while (rem > 0u) {
        uint32_t chunk = 0u;
        uint8_t *dst = ps2cell_vif_spu_reserve_in(rem, &chunk);
        dmac_read_mfifo_ring(mem, cur, dst, chunk);
        ps2cell_vif_spu_commit_in_deferred(chunk);
        cur = mfifo_wrap(cur + chunk);
        rem -= chunk;
    }
}

/* Zero-double-byte-reverse fast path for fromSPR -> MFIFO -> VIF1 on SPE 1:
 * When the MFIFO ring is caught up (VIF1.tadr == fromSPR.madr) and all DMA tags
 * in the Scratchpad transfer are self-contained (CNT/REF/REFS/REFE/END within
 * [0, bytes]), stream directly from L1-cached forward-LE Scratchpad into SPE 1's
 * input ring — eliminating BOTH the Scratchpad->reversed-RAM write AND the
 * reversed-RAM->LE-ring read on every single MFIFO packet! */
static int dmac_try_direct_spr_mfifo_vif1(const uint8_t *mem, const uint8_t *spr_chunk, uint32_t bytes) {
    uint32_t pos = 0u;
    int saw_end = 0;
    while (pos < bytes) {
        if (pos + 16u > bytes) return 0;
        uint32_t w0  = ps2_rd_le32(spr_chunk + pos);
        uint32_t qwc = w0 & 0xFFFFu;
        uint32_t id  = (w0 >> 28) & 7u;
        uint32_t pay = qwc * 16u;
        if (id == 1u) { /* CNT */
            if (pos + 16u + pay > bytes) return 0;
            pos += 16u + pay;
        } else if (id == 3u || id == 4u) { /* REF / REFS */
            pos += 16u;
        } else if (id == 0u) { /* REFE */
            pos += 16u;
            saw_end = 1;
            break;
        } else if (id == 7u) { /* END */
            if (pos + 16u + pay > bytes) return 0;
            pos += 16u + pay;
            saw_end = 1;
            break;
        } else {
            return 0; /* NEXT/CALL/RET: fall back to EE-RAM ring */
        }
    }
    if (pos != bytes) return 0;

    ps2_dmac_chan_regs_t *vr = &g_dmac[SCE_DMA_VIF1];
    bool tte = ((vr->chcr >> 6) & 1u) != 0u;
    pos = 0u;
    while (pos < bytes) {
        uint32_t w0  = ps2_rd_le32(spr_chunk + pos);
        uint32_t w1  = ps2_rd_le32(spr_chunk + pos + 4u);
        uint32_t qwc = w0 & 0xFFFFu;
        uint32_t id  = (w0 >> 28) & 7u;
        uint32_t pay = qwc * 16u;

        if (tte) {
            ps2cell_vif_spu_push_words_deferred(spr_chunk + pos + 8u, 2u);
        }
        if (id == 0u || id == 3u || id == 4u) {
            if (pay > 0u) {
                dmac_push_vif1_bus_spu(mem, w1, pay, 1);
            }
            pos += 16u;
        } else {
            if (pay > 0u) {
                const uint8_t *src = spr_chunk + pos + 16u;
                uint32_t rem = pay;
                while (rem > 0u) {
                    uint32_t chunk = 0u;
                    uint8_t *dst = ps2cell_vif_spu_reserve_in(rem, &chunk);
                    memcpy(dst, src, chunk);
                    ps2cell_vif_spu_commit_in_deferred(chunk);
                    src += chunk;
                    rem -= chunk;
                }
            }
            pos += 16u + pay;
        }
        if (id == 0u || id == 7u) break;
    }
    if (saw_end) {
        g_mfifo_armed = 0;
        vr->chcr &= ~(1u << 8);
    }
    ps2cell_vif_spu_flush_in();
    return 1;
}

static void dmac_drain_mfifo(int ch, const uint8_t *mem) {
    ps2_dmac_chan_regs_t *r = &g_dmac[ch];
    bool tte = ((r->chcr >> 6) & 1u) != 0u;
    const int use_spu = (ch == SCE_DMA_VIF1 && ps2cell_vif_spu_active());
    uint32_t write_ptr = mfifo_wrap(g_dmac[SCE_DMA_fromSPR].madr);
    uint32_t cur = mfifo_wrap(r->tadr);
    uint32_t call_stk[2] = { 0, 0 };
    int asp = 0;

    static uint8_t s_mfifo_buf[131072] __attribute__((aligned(16)));
    for (uint32_t steps = 0; steps < 65536u && cur != write_ptr; ++steps) {
        uint32_t w0 = ps2_ram_rd32(mem, cur + 0u);
        uint32_t w1 = ps2_ram_rd32(mem, cur + 4u);
        uint32_t qwc = w0 & 0xFFFFu;
        uint32_t id  = (w0 >> 28) & 7u;
        uint32_t addr32 = w1; /* bit 31 = SPR flag */

        if (tte && ch == SCE_DMA_VIF1) {
            uint8_t tte_raw[8];
            ps2_wr_le32(tte_raw + 0, ps2_ram_rd32(mem, cur + 8u));
            ps2_wr_le32(tte_raw + 4, ps2_ram_rd32(mem, cur + 12u));
            if (use_spu) {
                ps2cell_vif_spu_push_words_deferred(tte_raw, 2u);
            } else {
                ps2_vif1_t *vif = ps2cell_get_vif1();
                if (vif) {
                    uint32_t tte_words[2];
                    memcpy(tte_words, tte_raw, 8u);
                    ps2_vif1_feed(vif, tte_words, 2u);
                }
            }
        }

        uint32_t after_tag = mfifo_wrap(cur + 16u);
        uint32_t bytes = qwc * 16u;
        if (bytes > 0u) {
            if (use_spu) {
                if (id == 0u || id == 3u || id == 4u) {
                    dmac_push_vif1_bus_spu(mem, addr32, bytes, 1);
                } else {
                    dmac_push_vif1_mfifo_spu(mem, after_tag, bytes);
                }
            } else {
                uint8_t *tmp = (bytes <= sizeof(s_mfifo_buf)) ? s_mfifo_buf : (uint8_t *)malloc(bytes);
                if (tmp) {
                    if (id == 0u || id == 3u || id == 4u) {
                        /* REFE / REF / REFS: source is external EE RAM or Scratchpad */
                        dmac_read_bus(mem, addr32, tmp, bytes);
                    } else {
                        /* CNT / NEXT / CALL / RET / END: payload lives inside MFIFO ring */
                        dmac_read_mfifo_ring(mem, after_tag, tmp, bytes);
                    }
                    ps2_dmac_send_normal(ch, tmp, qwc);
                    if (tmp != s_mfifo_buf) free(tmp);
                }
            }
        }

        uint32_t next_seq = mfifo_wrap(after_tag + bytes);
        if (id == 0u || id == 7u) {
            cur = (id == 7u) ? next_seq : after_tag;
            g_mfifo_armed = 0;
            r->chcr &= ~(1u << 8);
            break;
        } else if (id == 1u) {
            cur = next_seq;
        } else if (id == 2u) {
            cur = mfifo_wrap(addr32);
        } else if (id == 3u || id == 4u) {
            cur = after_tag;
        } else if (id == 5u) {
            if (asp < 2) call_stk[asp++] = next_seq;
            cur = mfifo_wrap(addr32);
        } else if (id == 6u) {
            if (asp > 0) cur = call_stk[--asp];
            else { cur = next_seq; break; }
        }
    }
    r->tadr = cur;
    r->qwc  = 0u;
    if (use_spu) {
        ps2cell_vif_spu_flush_in();
    }
}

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
static uint64_t g_gs_csr      = 0x000000000000400AULL; /* FIFO=01 (empty) | VSINT | FINISH */
static uint64_t g_gs_imr      = 0x0000FF00ULL;
static uint64_t g_gs_busdir   = 0;
static uint64_t g_gs_siglblid = 0;

/* Heartbeat / live XMB exit state (defined in eekernel.c) */
extern volatile uint64_t g_ps2cell_last_flip_us;
extern volatile uint64_t g_ps2cell_last_poll_us;
static uint64_t g_prof_dmac_us = 0ULL;
static uint64_t g_prof_flip_us = 0ULL;

extern void ps2cell_dmac_raise(int ch);

static void ipu_bus_read(void *user, uint32_t ee_addr, uint8_t *dst, uint32_t len) {
    (void)user;
    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif
    ps2cell_recomp_mem_read(mem, ee_addr & 0x1FFFFFFFu, dst, len);
}

static void ipu_bus_write(void *user, uint32_t ee_addr, const uint8_t *src, uint32_t len) {
    (void)user;
    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif
    ps2cell_recomp_mem_write(mem, ee_addr & 0x1FFFFFFFu, src, len);
}

static void ipu_bus_dma_done(void *user, int ch, uint32_t final_madr) {
    (void)user;
    if (ch >= 0 && ch < 10) {
        g_dmac[ch].madr  = final_madr;
        g_dmac[ch].qwc   = 0u;
        g_dmac[ch].chcr &= ~(1u << 8);
        g_dmac_stat     |= (1u << (uint32_t)ch);
        if (ch == SCE_DMA_fromIPU) {
            ps2cell_dmac_raise(ch);
        }
    }
}

void ps2cell_mmio_reset(void) {
    memset(g_dmac, 0, sizeof(g_dmac));
    g_dmac_ctrl = 0;
    g_dmac_stat = 0;
    g_dmac_pcr  = 0;
    g_dmac_sqwc = 0;
    g_dmac_rbsr = 0;
    g_dmac_rbor = 0;
    g_dmac_enabler = 0;
    g_mfifo_armed  = 0;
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
    g_gs_csr    = 0x000000000000400AULL;
    g_gs_imr    = 0x0000FF00ULL;
    g_gs_busdir = 0;
    g_gs_siglblid = 0;
    ps2cell_ipu_bind_bus(ipu_bus_read, ipu_bus_write, ipu_bus_dma_done, NULL);
    ps2cell_ipu_reset();
    g_prof_dmac_us = 0ULL;
    g_prof_vif_sync_us = 0ULL;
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
    uint8_t *mem  = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif

    uint64_t t_dmac0 = ps2cell_time_us();
    uint32_t prev_prof_state = g_prof_main_state;
    g_prof_main_state = PS2_PROF_STATE_DMAC;
    if (ch == SCE_DMA_VIF0 || ch == SCE_DMA_VIF1 || ch == SCE_DMA_GIF) {
        const int use_spu = (ch == SCE_DMA_VIF1 && ps2cell_vif_spu_active());
        if (ch == SCE_DMA_GIF && ps2cell_vif_spu_active() && !ps2cell_vif_spu_in_drain()) {
            /* Strict PATH1/2 -> PATH3 ordering before GIF DMA overwrites textures/state */
            uint64_t ts0 = ps2cell_time_us();
            g_prof_main_state = PS2_PROF_STATE_SYNC;
            ps2cell_vif_spu_sync();
            g_prof_main_state = PS2_PROF_STATE_DMAC;
            uint64_t dt = ps2cell_time_us() - ts0;
            g_prof_vif_sync_us += dt;
            t_dmac0 += dt;
        }
#ifdef PS2CELL_RECOMP_TRACE
        static uint32_t dmac_gfx_kicks = 0;
        if (dmac_gfx_kicks < 30u) {
            dmac_gfx_kicks++;
            ps2cell_log("  [DMAC KICK #%u] ch=%d (%s) mode=%u tte=%d madr=0x%08x qwc=%u tadr=0x%08x (mfd=%u)\n",
                        dmac_gfx_kicks, ch, (ch == SCE_DMA_VIF0) ? "VIF0" : ((ch == SCE_DMA_VIF1) ? "VIF1" : "GIF"),
                        mode, (int)tte, r->madr, r->qwc, r->tadr, (g_dmac_ctrl >> 2) & 3u);
        }
#endif
        static uint8_t s_dmac_buf[131072] __attribute__((aligned(16)));
        if (mode == 0u) {
            uint32_t bytes = r->qwc * 16u;
            if (bytes > 0u) {
                if (use_spu) {
                    dmac_push_vif1_bus_spu(mem, r->madr, bytes, 0);
                } else {
                    int handled_rev = 0;
#if PS2CELL_RECOMP_REV_MEM
                    if (ch == SCE_DMA_GIF && (r->madr & 0x80000000u) == 0u &&
                        (r->madr & 0xF0000000u) != 0x70000000u) {
                        uint32_t masked = r->madr & 0x1FFFFFFFu;
                        if (ps2_addr_is_ram(masked)) {
                            uint32_t off = masked & PS2_EE_RAM_MASK;
                            uint32_t ram_sz = ps2cell_ee_ram_size();
                            if ((off & 15u) == 0u && off + bytes <= ram_sz) {
                                handled_rev = ps2_gs_feed_gif_rev_ram(ps2cell_get_gs(), mem - (off + bytes), bytes);
                            }
                        }
                    }
#endif
                    if (!handled_rev) {
                        uint8_t *tmp = (bytes <= sizeof(s_dmac_buf)) ? s_dmac_buf : (uint8_t *)malloc(bytes);
                        if (tmp) {
                            dmac_read_bus(mem, r->madr, tmp, bytes);
                            ps2_dmac_send_normal(ch, tmp, r->qwc);
                            if (tmp != s_dmac_buf) free(tmp);
                        }
                    }
                }
            }
            r->madr += bytes;
            r->qwc = 0u;
        } else if (dmac_is_mfifo_chan(ch) && g_dmac_rbsr != 0u) {
            g_mfifo_armed = 1;
            dmac_drain_mfifo(ch, mem);
        } else {
            /* Generic EE RAM + Scratchpad (bit 31) DMAC source-chain walker */
            uint32_t cur = r->tadr;
            uint32_t call_stk[2] = { 0, 0 };
            int asp = 0;
            for (uint32_t steps = 0; steps < 100000u; ++steps) {
                uint8_t tag_raw[16];
                dmac_read_bus(mem, cur, tag_raw, 16u);
                uint32_t w0     = ps2_rd_le32(tag_raw + 0);
                uint32_t w1     = ps2_rd_le32(tag_raw + 4);
                uint32_t qwc    = w0 & 0xFFFFu;
                uint32_t id     = (w0 >> 28) & 7u;
                uint32_t addr32 = w1; /* bit 31 = SPR */
                if (tte && (ch == SCE_DMA_VIF0 || ch == SCE_DMA_VIF1)) {
                    if (use_spu) {
                        ps2cell_vif_spu_push_words_deferred(tag_raw + 8, 2u);
                    } else {
                        ps2_vif1_t *vif = (ch == SCE_DMA_VIF0) ? ps2cell_get_vif0() : ps2cell_get_vif1();
                        if (vif) {
                            uint32_t tte_words[2];
                            memcpy(tte_words, tag_raw + 8, 8u);
                            ps2_vif1_feed(vif, tte_words, 2u);
                        }
                    }
                }
                uint32_t src_ea = (id == 0u || id == 3u || id == 4u) ? addr32 : (cur + 16u);
                if (qwc > 0u) {
                    uint32_t bytes = qwc * 16u;
                    if (use_spu) {
                        dmac_push_vif1_bus_spu(mem, src_ea, bytes, (id == 0u || id == 3u || id == 4u));
                    } else {
                        int handled_rev = 0;
#if PS2CELL_RECOMP_REV_MEM
                        if (ch == SCE_DMA_GIF && (src_ea & 0x80000000u) == 0u &&
                            (src_ea & 0xF0000000u) != 0x70000000u) {
                            uint32_t masked = src_ea & 0x1FFFFFFFu;
                            if (ps2_addr_is_ram(masked)) {
                                uint32_t off = masked & PS2_EE_RAM_MASK;
                                uint32_t ram_sz = ps2cell_ee_ram_size();
                                if ((off & 15u) == 0u && off + bytes <= ram_sz) {
                                    handled_rev = ps2_gs_feed_gif_rev_ram(ps2cell_get_gs(), mem - (off + bytes), bytes);
                                }
                            }
                        }
#endif
                        if (!handled_rev) {
                            uint8_t *tmp = (bytes <= sizeof(s_dmac_buf)) ? s_dmac_buf : (uint8_t *)malloc(bytes);
                            if (tmp) {
                                dmac_read_bus(mem, src_ea, tmp, bytes);
                                ps2_dmac_send_normal(ch, tmp, qwc);
                                if (tmp != s_dmac_buf) free(tmp);
                            }
                        }
                    }
                }
                uint32_t next_seq = cur + 16u + qwc * 16u;
                if (id == 0u || id == 7u) { cur = (id == 7u) ? next_seq : (cur + 16u); break; }
                else if (id == 1u) cur = next_seq;
                else if (id == 2u) { cur = addr32; if (!cur) break; }
                else if (id == 3u || id == 4u) cur += 16u;
                else if (id == 5u) { if (asp < 2) call_stk[asp++] = next_seq; cur = addr32; if (!cur) break; }
                else if (id == 6u) { if (asp > 0) cur = call_stk[--asp]; else break; }
            }
            r->tadr = cur;
            r->qwc  = 0u;
        }
        if (use_spu) {
            ps2cell_vif_spu_flush_in();
        }
        if (ch == SCE_DMA_GIF && ps2cell_vif_spu_active() && !ps2cell_vif_spu_in_drain()) {
            ps2cell_vif_spu_sync_gs_state(ps2cell_get_gs());
        }
    } else if (ch == SCE_DMA_fromSPR || ch == SCE_DMA_toSPR) {
        uint8_t *spr = ps2cell_scratchpad_base();
        uint32_t bytes = r->qwc * 16u;
        if (spr && bytes > 0u) {
            uint32_t mfd = (g_dmac_ctrl >> 2) & 3u;
            if (ch == SCE_DMA_fromSPR && (mfd == 2u || mfd == 3u) && g_dmac_rbsr != 0u) {
                uint32_t ring_size = g_dmac_rbsr + 16u;
                uint32_t cur  = mfifo_wrap(r->madr);
                uint32_t soff = r->sadr & 0x3FFFu;
                /* Fast path: stream self-contained fromSPR -> MFIFO -> VIF1 directly from
                 * L1-cached forward-LE Scratchpad into SPE 1's input ring (0 EE-RAM round-trip!) */
                if (mfd == 2u && g_mfifo_armed && ps2cell_vif_spu_active() &&
                    (ring_size & (ring_size - 1u)) == 0u &&
                    mfifo_wrap(g_dmac[SCE_DMA_VIF1].tadr) == cur &&
                    soff + bytes <= PS2_SCRATCHPAD_SIZE &&
                    dmac_try_direct_spr_mfifo_vif1(mem, spr + soff, bytes))
                {
                    uint32_t next_madr = mfifo_wrap(cur + bytes);
                    r->madr = next_madr;
                    r->sadr = (soff + bytes) & 0x3FFFu;
                    r->qwc  = 0u;
                    g_dmac[SCE_DMA_VIF1].tadr = next_madr;
                    g_dmac[SCE_DMA_VIF1].qwc  = 0u;
                } else {
                    /* Write into MFIFO ring buffer with wrap-around */
                    uint32_t rem = bytes;
                    while (rem > 0u) {
                        uint32_t chunk = (g_dmac_rbor + ring_size) - cur;
                        if (chunk > rem) chunk = rem;
                        if (soff + chunk <= PS2_SCRATCHPAD_SIZE) {
                            ps2cell_recomp_mem_write(mem, cur, spr + soff, chunk);
                        }
                        cur  = mfifo_wrap(cur + chunk);
                        soff = (soff + chunk) & 0x3FFFu;
                        rem -= chunk;
                    }
                    r->madr = cur;
                    r->sadr = soff;
                    r->qwc  = 0u;
                    if (g_mfifo_armed) {
                        dmac_drain_mfifo((mfd == 2u) ? SCE_DMA_VIF1 : SCE_DMA_GIF, mem);
                    }
                }
            } else {
                if ((r->sadr & 0x3FFFu) + bytes <= PS2_SCRATCHPAD_SIZE) {
                    if (ch == SCE_DMA_fromSPR) {
                        ps2cell_recomp_mem_write(mem, r->madr, spr + (r->sadr & 0x3FFFu), bytes);
                    } else {
                        ps2cell_recomp_mem_read(mem, r->madr, spr + (r->sadr & 0x3FFFu), bytes);
                    }
                }
                r->madr += bytes;
                r->sadr = (r->sadr + bytes) & 0x3FFFu;
                r->qwc  = 0u;
            }
        } else {
            r->qwc = 0u;
        }
    } else if (ch == SCE_DMA_fromIPU) {
        /* Keep STR=1 until IPU IDEC produces bytes; ipu_bus_dma_done clears STR & raises IRQ */
        ps2cell_ipu_kick_from_dma(r->madr, r->qwc);
        g_prof_main_state = prev_prof_state;
        g_prof_dmac_us += (ps2cell_time_us() - t_dmac0);
        return;
    } else if (ch == SCE_DMA_toIPU) {
        /* Stream bitstream into IPU FIFO; ipu_bus_dma_done clears STR when fully accepted */
        ps2cell_ipu_kick_to_dma(r->madr, r->qwc);
        g_prof_main_state = prev_prof_state;
        g_prof_dmac_us += (ps2cell_time_us() - t_dmac0);
        return;
    }

    /* Clear STR bit (transfer finished synchronously) and latch CIS bit in D_STAT */
    r->chcr &= ~(1u << 8);
    g_dmac_stat |= (1u << (uint32_t)ch);
    g_prof_main_state = prev_prof_state;
    g_prof_dmac_us += (ps2cell_time_us() - t_dmac0);
    if (ch == SCE_DMA_fromIPU) {
        ps2cell_dmac_raise(ch);
    }
}

uint32_t ps2cell_mmio_rd32(uint32_t addr) {
#ifdef PS2CELL_RECOMP_TRACE
    static uint32_t g_mmio_trace_cnt = 0;
    if (g_mmio_trace_cnt < 40u) {
        g_mmio_trace_cnt++;
        ps2cell_log("  [MMIO RD32 #%u] addr=0x%08x\n", g_mmio_trace_cnt, addr);
    }
#endif
    /* Hot path #1: DMAC channel registers (D1_TADR, D8_MADR, D8_CHCR, etc. in MFIFO loops) */
    if (__builtin_expect((addr & 0xFFFF8000u) == 0x10008000u && addr < 0x1000E000u, 1)) {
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
    }

    if (__builtin_expect(g_ps2cell_ee_cpu_waiters != 0u, 0)) {
        ps2cell_ee_cpu_yield_if_wanted();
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

    /* DMAC global registers */
    switch (addr) {
        case 0x1000E000u: return g_dmac_ctrl;
        case 0x1000E010u: return g_dmac_stat;
        case 0x1000E020u: return g_dmac_pcr;
        case 0x1000E030u: return g_dmac_sqwc;
        case 0x1000E040u: return g_dmac_rbsr;
        case 0x1000E050u: return g_dmac_rbor;
        case 0x1000F520u: return g_dmac_enabler;
        /* INTC: assert VBlank Start/End (bits 2 & 3) when polled so sceGsSyncV advances */
        case 0x1000F000u: {
            uint32_t v = g_intc_stat | 0x0Cu;
            g_intc_stat = v;
            return v;
        }
        case 0x1000F010u: return g_intc_mask;
        /* SIF */
        case 0x1000F200u: return g_sif_mscom;
        case 0x1000F210u: return g_sif_smcom;
        case 0x1000F220u: return g_sif_msflg;
        case 0x1000F230u: return g_sif_smflg;
        case 0x1000F240u: return g_sif_ctrl;
        /* VIF1 / GIF status & MARK register */
        case 0x10003020u: /* GIF_STAT */
        case 0x10003C00u: /* VIF1_STAT */
            if (ps2cell_vif_spu_active() && !ps2cell_vif_spu_in_drain()) {
                uint64_t ts0 = ps2cell_time_us();
                uint32_t prev_st = g_prof_main_state;
                g_prof_main_state = PS2_PROF_STATE_SYNC;
                ps2cell_vif_spu_sync();
                g_prof_main_state = prev_st;
                g_prof_vif_sync_us += (ps2cell_time_us() - ts0);
            }
            return 0u;
        case 0x10003C30u: {
            if (ps2cell_vif_spu_active()) return ps2cell_vif_spu_get_mark();
            ps2_vif1_t *vif = ps2cell_get_vif1();
            return vif ? vif->mark : 0u;
        }
        /* PS2 IPU MPEG-2 Hardware Registers (0x10002000-0x10002030) */
        case 0x10002000u: return (uint32_t)(ps2cell_ipu_read_cmd() & 0xFFFFFFFFu);
        case 0x10002004u: return (uint32_t)(ps2cell_ipu_read_cmd() >> 32);
        case 0x10002010u: return ps2cell_ipu_read_ctrl();
        case 0x10002020u: return ps2cell_ipu_read_bp();
        case 0x10002030u: return (uint32_t)(ps2cell_ipu_read_top() & 0xFFFFFFFFu);
        case 0x10002034u: return (uint32_t)(ps2cell_ipu_read_top() >> 32);
        default: break;
    }

    if (addr >= 0x11000000u && addr < 0x11010000u) {
        ps2_vu1_t *vu = (addr < 0x11008000u) ? ps2cell_get_vu0() : ps2cell_get_vu1();
        if (!vu) return 0u;
        uint32_t off = addr & 0x7FFFu;
        if (off < 0x4000u) {
            uint32_t idx = (off >> 3) & ((addr < 0x11008000u) ? 0x1FFu : 0x7FFu);
            return (off & 4u) ? (uint32_t)(vu->code[idx] >> 32) : (uint32_t)(vu->code[idx] & 0xFFFFFFFFu);
        } else {
            uint32_t doff = off - 0x4000u;
            uint32_t qw   = (doff >> 4) & ((addr < 0x11008000u) ? 0xFFu : 0x3FFu);
            return vu->data[qw].u[(doff >> 2) & 3u];
        }
    }

    if (addr >= 0x12000000u && addr < 0x12002000u) {
        uint64_t v64 = ps2cell_mmio_rd64(addr & ~7u);
        return (addr & 4u) ? (uint32_t)(v64 >> 32) : (uint32_t)(v64 & 0xFFFFFFFFu);
    }
    return 0u;
}

uint64_t ps2cell_mmio_rd64(uint32_t addr) {
    switch (addr) {
        case 0x10002000u: return ps2cell_ipu_read_cmd();
        case 0x10002010u: return (uint64_t)ps2cell_ipu_read_ctrl();
        case 0x10002020u: return (uint64_t)ps2cell_ipu_read_bp();
        case 0x10002030u: return ps2cell_ipu_read_top();
        case 0x12000000u: return g_gs_pmode;
        case 0x12000020u: return g_gs_smode2;
        case 0x12000070u: return g_gs_dispfb1;
        case 0x12000080u: return g_gs_display1;
        case 0x12000090u: return g_gs_dispfb2;
        case 0x120000A0u: return g_gs_display2;
        case 0x120000E0u: return g_gs_bgcolor;
        case 0x12001000u: {
            /* Toggle FIELD (bit 13), keep FIFO=01 (empty, 0x4000), assert VSINT (bit 3) & FINISH (bit 1) */
            g_gs_csr ^= (1ULL << 13);
            g_gs_csr = (g_gs_csr & ~0xC000ULL) | 0x400AULL;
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
#ifdef PS2CELL_RECOMP_TRACE
    static uint32_t wr_trace_cnt = 0;
    if (wr_trace_cnt < 40u) {
        wr_trace_cnt++;
        ps2cell_log("  [MMIO WR32 #%u] addr=0x%08x val=0x%08x\n", wr_trace_cnt, addr, val);
    }
#endif
    /* Hot path #1: DMAC channel registers (D8_SADR/QWC/CHCR in MFIFO loops) */
    if (__builtin_expect((addr & 0xFFFF8000u) == 0x10008000u && addr < 0x1000E000u, 1)) {
        uint32_t off = 0;
        int ch = dmac_addr_to_chan(addr, &off);
        if (ch >= 0) {
            switch (off) {
                case 0x00u:
                    g_dmac[ch].chcr = val;
                    if (val & (1u << 8)) {
                        dmac_kick_channel(ch);
                    } else if (ch == SCE_DMA_fromIPU || ch == SCE_DMA_toIPU) {
                        ps2cell_ipu_stop_dma(ch);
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
    }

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

    switch (addr) {
        case 0x1000E000u: g_dmac_ctrl = val; return;
        case 0x1000E010u:
            /* D_STAT: low 16 bits W1C, high 16 bits toggle CIM[9:0] */
            g_dmac_stat &= ~(val & 0x0000FFFFu);
            g_dmac_stat ^=  (val & 0xFFFF0000u);
            if (val & 0x03FF0000u) {
                for (int c = 0; c < 10; ++c) {
                    if (val & (1u << (16u + (uint32_t)c))) {
                        if (g_dmac_stat & (1u << (16u + (uint32_t)c))) EnableDmac(c);
                        else DisableDmac(c);
                    }
                }
            }
            return;
        case 0x1000E020u: g_dmac_pcr  = val; return;
        case 0x1000E030u: g_dmac_sqwc = val; return;
        case 0x1000E040u: g_dmac_rbsr = val; return;
        case 0x1000E050u: g_dmac_rbor = val; return;
        case 0x1000F590u: g_dmac_enabler = val; return;
        /* INTC: STAT is W1C, MASK is write-1-to-toggle */
        case 0x1000F000u: g_intc_stat &= ~val; return;
        case 0x1000F010u: g_intc_mask ^=  val; return;
        case 0x10003C30u: {
            if (ps2cell_vif_spu_active()) ps2cell_vif_spu_set_mark(val & 0xFFFFu);
            ps2_vif1_t *vif = ps2cell_get_vif1();
            if (vif) vif->mark = val & 0xFFFFu;
            return;
        }
        /* PS2 IPU MPEG-2 Registers */
        case 0x10002000u:
            ps2cell_ipu_write_cmd(val);
            return;
        case 0x10002010u:
            ps2cell_ipu_write_ctrl(val);
            return;
        /* SIF */
        case 0x1000F200u: g_sif_mscom = val; return;
        case 0x1000F220u: g_sif_msflg |= val; return;
        case 0x1000F230u: g_sif_smflg &= ~val; return;
        case 0x1000F240u: g_sif_ctrl  = val; return;
        default: break;
    }

    if (addr >= 0x11000000u && addr < 0x11010000u) {
        ps2_vu1_t *vu = (addr < 0x11008000u) ? ps2cell_get_vu0() : ps2cell_get_vu1();
        if (!vu) return;
        uint32_t off = addr & 0x7FFFu;
        if (off < 0x4000u) {
            uint32_t idx = (off >> 3) & ((addr < 0x11008000u) ? 0x1FFu : 0x7FFu);
            if (off & 4u) vu->code[idx] = (vu->code[idx] & 0x00000000FFFFFFFFULL) | ((uint64_t)val << 32);
            else          vu->code[idx] = (vu->code[idx] & 0xFFFFFFFF00000000ULL) | (uint64_t)val;
            vu->code_dirty = 1u;
        } else {
            uint32_t doff = off - 0x4000u;
            uint32_t qw   = (doff >> 4) & ((addr < 0x11008000u) ? 0xFFu : 0x3FFu);
            vu->data[qw].u[(doff >> 2) & 3u] = val;
        }
        return;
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
        case 0x12000090u: {
            g_gs_dispfb2 = val;
            static uint32_t g_frame_flips = 0;
            static uint64_t g_last_fps_us = 0;
            static uint64_t g_last_spu_busy_us = 0;
            static uint64_t g_last_spu_vu1_us = 0, g_last_spu_unp_us = 0, g_last_spu_xg_us = 0, g_last_spu_wait_us = 0;
            g_frame_flips++;
            ps2_gs_t *gs = ps2cell_get_gs();
            ps2_vu1_t *vu1 = ps2cell_get_vu1();
            /* Drain async SPE 1 VIF1+VU1+XGKICK pipeline before flipping RSX frame! */
            if (ps2cell_vif_spu_active()) {
                uint64_t ts0 = ps2cell_time_us();
                uint32_t prev_st = g_prof_main_state;
                g_prof_main_state = PS2_PROF_STATE_SYNC;
                ps2cell_vif_spu_sync();
                g_prof_main_state = prev_st;
                g_prof_vif_sync_us += (ps2cell_time_us() - ts0);
            }
            if (g_frame_flips <= 10u || (g_frame_flips % 60u) == 0u) {
                uint64_t now_us = ps2cell_time_us();
                uint64_t spu_insns = 0ULL, spu_busy_total = 0ULL;
                uint64_t spu_vu1_tot = 0ULL, spu_unp_tot = 0ULL, spu_xg_tot = 0ULL, spu_wait_tot = 0ULL;
                uint32_t spu_xg = 0u;
                ps2cell_vif_spu_get_stats(&spu_insns, &spu_xg, &spu_busy_total);
                ps2cell_vif_spu_get_prof_us(&spu_vu1_tot, &spu_unp_tot, &spu_xg_tot, &spu_wait_tot);
                uint32_t spu_ms_x10 = 0, spu_v_x10 = 0, spu_u_x10 = 0, spu_x_x10 = 0, spu_w_x10 = 0;
                uint32_t fps_x10 = 0;
                uint32_t dmac_ms_x10 = 0;
                uint32_t vu1_ms_x10 = 0;
                uint32_t img_ms_x10 = 0;
                uint32_t cpy_ms_x10 = 0;
                uint32_t dir_ms_x10 = 0;
                uint32_t flip_ms_x10 = 0;
                uint32_t sys_ms_x10 = 0;
                uint32_t sif_ms_x10 = 0;
                uint32_t cpu_ms_x10 = 0;
                uint32_t sync_ms_x10 = 0;
                uint32_t vpf_report = 0;
                uint32_t slow_cnt = 0;
                extern uint64_t g_prof_vu1_us;
                extern uint64_t g_prof_xgkick_us;
                extern uint64_t g_prof_gif_img_us;
                extern uint64_t g_prof_gif_feed_us;
                extern uint64_t g_prof_vif_unpack_us;
                extern uint32_t g_prof_vif_slow_cnt;
                extern uint64_t g_prof_sys_us;
                extern uint64_t g_prof_sif_us;
                if (g_frame_flips >= 60u && g_last_fps_us != 0ULL && now_us > g_last_fps_us) {
                    uint64_t total_us = now_us - g_last_fps_us;
                    fps_x10 = (uint32_t)((60ULL * 10000000ULL) / total_us);
                    uint64_t pure_vu1 = (g_prof_vu1_us > g_prof_xgkick_us) ? (g_prof_vu1_us - g_prof_xgkick_us) : 0ULL;
                    uint64_t pure_dir = (g_prof_gif_feed_us > g_prof_gif_img_us) ? (g_prof_gif_feed_us - g_prof_gif_img_us) : 0ULL;
                    uint64_t dmac_and_sync = g_prof_dmac_us + g_prof_vif_sync_us;
                    uint64_t non_dmac = (total_us > dmac_and_sync) ? (total_us - dmac_and_sync) : 0ULL;
                    uint64_t spu_delta = (spu_busy_total > g_last_spu_busy_us) ? (spu_busy_total - g_last_spu_busy_us) : 0ULL;
                    uint64_t spu_v_d = (spu_vu1_tot > g_last_spu_vu1_us) ? (spu_vu1_tot - g_last_spu_vu1_us) : 0ULL;
                    uint64_t spu_u_d = (spu_unp_tot > g_last_spu_unp_us) ? (spu_unp_tot - g_last_spu_unp_us) : 0ULL;
                    uint64_t spu_x_d = (spu_xg_tot  > g_last_spu_xg_us)  ? (spu_xg_tot  - g_last_spu_xg_us)  : 0ULL;
                    uint64_t spu_w_d = (spu_wait_tot > g_last_spu_wait_us) ? (spu_wait_tot - g_last_spu_wait_us) : 0ULL;
                    dmac_ms_x10 = (uint32_t)((g_prof_dmac_us * 10ULL) / (60ULL * 1000ULL));
                    sync_ms_x10 = (uint32_t)((g_prof_vif_sync_us * 10ULL) / (60ULL * 1000ULL));
                    vu1_ms_x10  = (uint32_t)((pure_vu1 * 10ULL) / (60ULL * 1000ULL));
                    img_ms_x10  = (uint32_t)((g_prof_gif_img_us * 10ULL) / (60ULL * 1000ULL));
                    cpy_ms_x10  = (uint32_t)((g_prof_dmac_copy_us * 10ULL) / (60ULL * 1000ULL));
                    dir_ms_x10  = (uint32_t)((pure_dir * 10ULL) / (60ULL * 1000ULL));
                    cpu_ms_x10  = (uint32_t)((non_dmac * 10ULL) / (60ULL * 1000ULL));
                    flip_ms_x10 = (uint32_t)((g_prof_flip_us * 10ULL) / (60ULL * 1000ULL));
                    sys_ms_x10  = (uint32_t)((g_prof_sys_us * 10ULL) / (60ULL * 1000ULL));
                    sif_ms_x10  = (uint32_t)((g_prof_sif_us * 10ULL) / (60ULL * 1000ULL));
                    spu_ms_x10  = (uint32_t)((spu_delta * 10ULL) / (60ULL * 1000ULL));
                    spu_v_x10   = (uint32_t)((spu_v_d * 10ULL) / (60ULL * 1000ULL));
                    spu_u_x10   = (uint32_t)((spu_u_d * 10ULL) / (60ULL * 1000ULL));
                    spu_x_x10   = (uint32_t)((spu_x_d * 10ULL) / (60ULL * 1000ULL));
                    spu_w_x10   = (uint32_t)((spu_w_d * 10ULL) / (60ULL * 1000ULL));
                    slow_cnt    = g_prof_vif_slow_cnt;
                    static uint64_t g_last_verts_kicked = 0ULL;
                    uint64_t cur_v = gs ? gs->verts_kicked : 0ULL;
                    uint32_t vpf = (cur_v >= g_last_verts_kicked) ? (uint32_t)((cur_v - g_last_verts_kicked) / 60ULL) : 0u;
                    g_last_verts_kicked = cur_v;
                    vpf_report = vpf;
                    ps2cell_perf_stats_t ps;
                    memset(&ps, 0, sizeof(ps));
                    ps.fps_x10         = fps_x10;
                    ps.cpu_ms_x10      = cpu_ms_x10;
                    ps.dmac_ms_x10     = dmac_ms_x10 + sync_ms_x10;
                    ps.spu_ms_x10      = spu_ms_x10;
                    ps.flip_ms_x10     = flip_ms_x10;
                    ps.verts_per_frame = vpf;
                    ps2cell_overlay_set_frame_stats(&ps);
                }
                if (g_frame_flips == 1u || (g_frame_flips % 60u) == 0u) {
                    g_last_fps_us = now_us;
                    g_last_spu_busy_us = spu_busy_total;
                    g_last_spu_vu1_us  = spu_vu1_tot;
                    g_last_spu_unp_us  = spu_unp_tot;
                    g_last_spu_xg_us   = spu_xg_tot;
                    g_last_spu_wait_us = spu_wait_tot;
                    g_prof_dmac_us = 0ULL;
                    g_prof_vif_sync_us = 0ULL;
                    g_prof_vu1_us = 0ULL;
                    g_prof_xgkick_us = 0ULL;
                    g_prof_gif_img_us = 0ULL;
                    g_prof_gif_feed_us = 0ULL;
                    g_prof_dmac_copy_us = 0ULL;
                    g_prof_vif_unpack_us = 0ULL;
                    g_prof_vif_slow_cnt = 0u;
                    g_prof_flip_us = 0ULL;
                    g_prof_sys_us = 0ULL;
                    g_prof_sif_us = 0ULL;
                }
                uint64_t total_vu1_insns = (vu1 ? vu1->insns_executed : 0ULL) + spu_insns;
                ps2cell_log("  [GS FRAME FLIP #%u] fps=%u.%u dmac=%u.%ums sync=%u.%ums (spu=%u.%u[v=%u.%u u=%u.%u x=%u.%u w=%u.%u] img=%u.%u cpy=%u.%u dir=%u.%u slow=%u) cpu=%u.%ums (flip=%u.%u sys=%u.%u sif=%u.%u) (giftags=%llu verts=%llu prims=%llu vram_up=%llu B vu1_insns=%llu)\n",
                            g_frame_flips, fps_x10 / 10u, fps_x10 % 10u,
                            dmac_ms_x10 / 10u, dmac_ms_x10 % 10u,
                            sync_ms_x10 / 10u, sync_ms_x10 % 10u,
                            spu_ms_x10 / 10u, spu_ms_x10 % 10u,
                            spu_v_x10 / 10u, spu_v_x10 % 10u,
                            spu_u_x10 / 10u, spu_u_x10 % 10u,
                            spu_x_x10 / 10u, spu_x_x10 % 10u,
                            spu_w_x10 / 10u, spu_w_x10 % 10u,
                            img_ms_x10 / 10u, img_ms_x10 % 10u,
                            cpy_ms_x10 / 10u, cpy_ms_x10 % 10u,
                            dir_ms_x10 / 10u, dir_ms_x10 % 10u, slow_cnt,
                            cpu_ms_x10 / 10u, cpu_ms_x10 % 10u,
                            flip_ms_x10 / 10u, flip_ms_x10 % 10u,
                            sys_ms_x10 / 10u, sys_ms_x10 % 10u,
                            sif_ms_x10 / 10u, sif_ms_x10 % 10u,
                            gs ? (unsigned long long)gs->giftags_parsed : 0ULL,
                            gs ? (unsigned long long)gs->verts_kicked : 0ULL,
                            gs ? (unsigned long long)gs->prims_drawn : 0ULL,
                            gs ? (unsigned long long)gs->vram_bytes_uploaded : 0ULL,
                            (unsigned long long)total_vu1_insns);
                if (g_frame_flips >= 60u && (g_frame_flips % 60u) == 0u) {
                    extern void ps2_vu1_prof_dump_and_reset(uint32_t frame_num, int do_print);
                    ps2_vu1_prof_dump_and_reset(g_frame_flips, vu1_ms_x10 >= 50u);
                    ps2cell_recomp_prof_on_frame(g_frame_flips, vpf_report, cpu_ms_x10, sync_ms_x10);
                }
            }
            if (gs) {
                uint64_t tf0 = ps2cell_time_us();
                uint32_t prev_st = g_prof_main_state;
                g_prof_main_state = PS2_PROF_STATE_FLIP;
                gs->disp_fbp = (uint32_t)(val & 0x1FFu);
                ps2_gs_flush_batch(gs);
                int ee_d = ps2cell_ee_cpu_release_all();
                ps2cell_rsx_end_frame_and_flip();
                ps2cell_ee_cpu_reacquire(ee_d);
                g_ps2cell_last_flip_us = ps2cell_time_us();
                g_ps2cell_last_poll_us = g_ps2cell_last_flip_us;
                if (!ps2cell_poll_system()) {
                    ps2cell_recomp_prof_stop();
                    ps2cell_vif_spu_shutdown();
                    ps2cell_rsx_shutdown();
                    ps2cell_spu2_shutdown();
                    ps2cell_shutdown();
                    exit(0);
                }
                ps2cell_hle_pad_poll_frame();
                ps2cell_rsx_begin_frame(0xFF000000u);
                g_prof_main_state = prev_st;
                g_prof_flip_us += (ps2cell_time_us() - tf0);
            }
            return;
        }
        case 0x120000A0u: g_gs_display2 = val; return;
        case 0x120000E0u: g_gs_bgcolor  = val; return;
        case 0x12001000u:
            /* GS_CSR: low 5 bits W1C; bit 9 = reset */
            if (val & (1ULL << 9)) {
                g_gs_csr = 0x000000000000400AULL;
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

    if (addr >= 0x10004000u && addr < 0x10005000u) {
        /* Direct VIF0 FIFO write */
        ps2_vif1_t *vif0 = ps2cell_get_vif0();
        if (vif0) ps2_vif1_feed(vif0, qw_le, 4u);
    } else if (addr >= 0x10005000u && addr < 0x10006000u) {
        /* Direct VIF1 FIFO write */
        if (ps2cell_vif_spu_active()) {
            ps2cell_vif_spu_push_words(qw_le, 4u);
        } else {
            ps2_vif1_t *vif = ps2cell_get_vif1();
            if (vif) ps2_vif1_feed(vif, qw_le, 4u);
        }
    } else if (addr >= 0x10006000u && addr < 0x10007000u) {
        /* Direct GIF FIFO write (PATH3) */
        const int sync_spu = ps2cell_vif_spu_active() && !ps2cell_vif_spu_in_drain();
        if (sync_spu) ps2cell_vif_spu_sync();
        ps2_gs_t *gs = ps2cell_get_gs();
        if (gs) {
            ps2_gs_feed_gif(gs, qw_le, 1u);
            if (sync_spu) ps2cell_vif_spu_sync_gs_state(gs);
        }
    } else if (addr >= 0x11000000u && addr < 0x11010000u) {
        ps2cell_mmio_wr32(addr + 0u,  (uint32_t)(lo & 0xFFFFFFFFu));
        ps2cell_mmio_wr32(addr + 4u,  (uint32_t)(lo >> 32));
        ps2cell_mmio_wr32(addr + 8u,  (uint32_t)(hi & 0xFFFFFFFFu));
        ps2cell_mmio_wr32(addr + 12u, (uint32_t)(hi >> 32));
    } else {
        ps2cell_mmio_wr64(addr, lo);
    }
}
