/* SPE 1 — Dedicated Tier 1 Async VIF1 + SPU-AOT VU1 + SPU-SIMD XGKICK Engine.
 *
 * Clean-room, game-agnostic Cell SPE processor:
 *   - Permanently pins VU1 16 KB Code Mem + 16 KB Data Mem in 6-cycle Local Store.
 *   - Double-buffers VIF1 LE input chunks (2 x 8 KB) via async MFC DMA while
 *     running full PS2 VIF1 command/UNPACK parsing (shared dmac_vif.c) +
 *     128-register SPU-AOT VU1 microcode.
 *   - Packs 3-register STQ+RGBAQ+XYZ(F)2 XGKICK geometry into ready-to-draw
 *     32-byte ps2_gs_vertex_t batches using pure SPU SIMD (spu_convtf/spu_shuffle)
 *     and streams them to XDR via double-buffered async MFC DMA (2 x 16 KB).
 *   - Games optionally link an auto-lifted SPU-AOT VU1 object defining the
 *     strong symbol ps2_spu_vu1_register_aot(); libps2cell itself stays 100%
 *     game-agnostic via a weak default stub. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/vif_shared.h"

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <sys/spu_thread.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define DMA_TAG_IN0   0u
#define DMA_TAG_IN1   1u
#define DMA_TAG_OUT0  2u
#define DMA_TAG_OUT1  3u
#define DMA_TAG_CTRL  4u

#define SPU_TICKS_PER_US  80u
#define IN_CHUNK_BYTES    8192u
#define OUT_BUF_BYTES     16384u
#define OUT_MAX_VERTS     504u  /* 504 * 32 + 16 = 16144 <= 16384, divisible by 3 */
#define OUT_MAX_GIF_QWS   1023u /* 1023 * 16 + 16 = 16384 */

_Static_assert(sizeof(ps2_gs_vertex_t) == 32u, "ps2_gs_vertex_t must be 32 B");
_Static_assert(offsetof(ps2_vif_shared_t, in_tail) == 128u, "SPE-owned cache line must sit at +128");

/* Weak hook overridden by game-specific SPU-AOT VU1 objects (e.g. recomp_vu1_spu.o) */
__attribute__((weak)) void ps2_spu_vu1_register_aot(void) {}

static uint64_t         g_shared_ea = 0ULL;
static ps2_vif_shared_t g_sh __attribute__((aligned(128)));
static ps2_vu1_t        g_vu1 __attribute__((aligned(128)));
static ps2_vif1_t       g_vif1 __attribute__((aligned(128)));

/* Double-buffered 128-byte-aligned input, command & output DMA buffers in Local Store */
static uint8_t g_cmd_buf[IN_CHUNK_BYTES + 64u]    __attribute__((aligned(128)));
static uint8_t g_in_buf[2][IN_CHUNK_BYTES + 64u]  __attribute__((aligned(128)));
static uint8_t g_out_buf[2][OUT_BUF_BYTES]        __attribute__((aligned(128)));
static ps2_vif_out_hdr_t g_wrap_hdr               __attribute__((aligned(16)));

static uint32_t g_out_slot          = 0u;
static uint32_t g_out_pos           = 0u;
static uint32_t g_out_inflight_mask = 0u;
static uint32_t g_out_slot_end[2]   = { 0u, 0u };
static uint32_t g_local_out_head    = 0u;
static uint32_t g_published_out_head= 0u;
static uint32_t g_consumed_in_tail  = 0u;
static uint32_t g_last_gs_sync_seq  = 0u;
static uint32_t g_xgkicks_done      = 0u;
static uint64_t g_spu_busy_ticks    = 0ULL;
uint64_t        g_spu_vu1_ticks     = 0ULL;
uint64_t        g_spu_unp_ticks     = 0ULL;
static uint64_t g_spu_xg_ticks      = 0ULL;
static uint64_t g_spu_wait_ticks    = 0ULL;

/* Minimal GS state shadow on SPE 1 (kept synced with PATH2 DIRECT & PATH3) */
typedef struct spu_gs_shadow {
    uint64_t prim;
    uint64_t prmode;
    uint64_t xyoffset[2];
    uint32_t prmodecont;
    uint8_t  fog;
    uint8_t  snoop_active;
    uint8_t  snoop_flg;
    uint8_t  snoop_nreg;
    uint8_t  snoop_reg_idx;
    uint32_t snoop_loop_rem;
    uint64_t snoop_regs;
    vector unsigned char vq_lo[3];
    vector unsigned char vq_hi[3];
    uint32_t vq_count;
} spu_gs_shadow_t;

static spu_gs_shadow_t g_sgs __attribute__((aligned(16)));

static inline void mfc_wait_tag(uint32_t tag) {
    mfc_write_tag_mask(1u << tag);
    mfc_read_tag_status_all();
}

static inline void spu_wait_ticks(uint32_t ticks) {
    uint32_t start = spu_read_decrementer();
    while ((start - spu_read_decrementer()) < ticks) {
        /* Low-bus-traffic local decrementer spin */
    }
}

static void spu_refresh_ppu_hdr(void) {
    /* Read ONLY PPU-owned cache line (bytes 0..127) */
    mfc_get(&g_sh, g_shared_ea, 128u, DMA_TAG_CTRL, 0, 0);
    mfc_wait_tag(DMA_TAG_CTRL);
}

static void spu_publish_status(void) {
    g_sh.in_tail        = g_consumed_in_tail;
    g_sh.out_head       = g_published_out_head;
    g_sh.vif_mark       = g_vif1.mark;
    g_sh.xgkicks_done   = g_xgkicks_done;
    g_sh.vu1_insns      = g_vu1.insns_executed;
    g_sh.spu_busy_ticks = g_spu_busy_ticks;
    g_sh.spu_vu1_ticks  = (g_spu_vu1_ticks > g_spu_xg_ticks) ? (g_spu_vu1_ticks - g_spu_xg_ticks) : 0ULL;
    g_sh.spu_unp_ticks  = g_spu_unp_ticks;
    g_sh.spu_xg_ticks   = g_spu_xg_ticks;
    g_sh.spu_wait_ticks = g_spu_wait_ticks;
    /* Write ONLY SPE-owned cache line (bytes 128..255) — zero false sharing! */
    mfc_put((uint8_t *)&g_sh + 128u, g_shared_ea + 128ULL, 128u, DMA_TAG_CTRL, 0, 0);
    mfc_wait_tag(DMA_TAG_CTRL);
}

static void spu_out_complete_other(uint32_t slot) {
    if (g_out_inflight_mask & (1u << slot)) {
        mfc_wait_tag(DMA_TAG_OUT0 + slot);
        g_out_inflight_mask &= ~(1u << slot);
        g_published_out_head = g_out_slot_end[slot];
    }
}

static void spu_out_flush(int publish_now) {
    if (g_out_pos == 0u) {
        if (publish_now) {
            spu_out_complete_other(0u);
            spu_out_complete_other(1u);
            spu_publish_status();
        }
        return;
    }

    uint32_t cur   = g_out_slot;
    uint32_t other = cur ^ 1u;
    uint32_t osize = g_sh.out_ring_size;
    uint32_t omask = osize - 1u;

    uint32_t tw0 = spu_read_decrementer();
    /* Complete prior in-flight buffer first -> preserves strict FIFO out_head ordering
     * while overlapping XDR DMA of `other` with SPE filling `cur`! */
    if (g_out_inflight_mask & (1u << other)) {
        spu_out_complete_other(other);
        spu_publish_status();
    }

    uint32_t ring_ofs = g_local_out_head & omask;
    if (ring_ofs + g_out_pos > osize) {
        uint32_t wrap_sz = osize - ring_ofs;
        /* Ensure room for wrap marker */
        while ((g_local_out_head + wrap_sz - g_sh.out_tail) > (osize - 64u)) {
            spu_publish_status();
            spu_wait_ticks(4u * SPU_TICKS_PER_US);
            spu_refresh_ppu_hdr();
            if (g_sh.shutdown_req) return;
        }
        g_wrap_hdr.type   = PS2_VIF_OUT_WRAP;
        g_wrap_hdr.size   = wrap_sz;
        g_wrap_hdr.param0 = 0u;
        g_wrap_hdr.param1 = 0u;
        mfc_put(&g_wrap_hdr, g_sh.out_ring_ea + ring_ofs, 16u, DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);
        g_local_out_head += wrap_sz;
        ring_ofs = 0u;
    }

    /* Wait if output ring is nearly full (PPU drains out_tail concurrently) */
    while ((g_local_out_head + g_out_pos - g_sh.out_tail) > (osize - 128u)) {
        spu_publish_status();
        spu_wait_ticks(4u * SPU_TICKS_PER_US);
        spu_refresh_ppu_hdr();
        if (g_sh.shutdown_req) return;
    }
    g_spu_wait_ticks += (uint64_t)(tw0 - spu_read_decrementer());

    mfc_put(g_out_buf[cur], g_sh.out_ring_ea + ring_ofs, g_out_pos, DMA_TAG_OUT0 + cur, 0, 0);
    g_local_out_head += g_out_pos;
    g_out_slot_end[cur] = g_local_out_head;
    g_out_inflight_mask |= (1u << cur);

    g_out_slot = other;
    g_out_pos  = 0u;

    if (publish_now) {
        spu_out_complete_other(cur);
        spu_publish_status();
    }
}

static uint8_t *spu_out_alloc(uint32_t bytes) {
    if (g_out_pos + bytes > OUT_BUF_BYTES) {
        spu_out_flush(0);
    }
    uint8_t *p = &g_out_buf[g_out_slot][g_out_pos];
    g_out_pos += bytes;
    return p;
}

static void spu_out_emit_set_prim(uint64_t prim) {
    ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)spu_out_alloc(16u);
    h->type   = PS2_VIF_OUT_SET_PRIM;
    h->size   = 16u;
    h->param0 = (uint32_t)(prim & 0xFFFFFFFFu);
    h->param1 = (uint32_t)(prim >> 32);
}

void spu_vif_set_mark(uint32_t mark) {
    ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)spu_out_alloc(16u);
    h->type   = PS2_VIF_OUT_MARK;
    h->size   = 16u;
    h->param0 = mark & 0xFFFFu;
    h->param1 = 0u;
}

void spu_vif_raise_irq(uint32_t mark) {
    ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)spu_out_alloc(16u);
    h->type   = PS2_VIF_OUT_IRQ;
    h->size   = 16u;
    h->param0 = mark & 0xFFFFu;
    h->param1 = 0u;
}

/* ---------------- Lightweight GS Register Shadow Snooping ---------------- */

static inline void spu_sgs_write_reg(uint8_t reg, uint64_t val) {
    switch (reg) {
        case 0x00u: g_sgs.prim        = val; g_sgs.vq_count = 0u; break;
        case 0x0Au: g_sgs.fog         = (uint8_t)((val >> 56) & 0xFFu); break;
        case 0x18u: g_sgs.xyoffset[0] = val; break;
        case 0x19u: g_sgs.xyoffset[1] = val; break;
        case 0x1Au: g_sgs.prmodecont  = (uint32_t)(val & 1u); break;
        case 0x1Bu: g_sgs.prmode      = val; break;
        default: break;
    }
}

static void spu_sgs_snoop_le_gif(const uint8_t *p, uint32_t qwc) {
    uint32_t q = 0u;
    while (q < qwc) {
        if (!g_sgs.snoop_active) {
            uint64_t tag_lo = ps2_rd_le64(p + q * 16u);
            uint64_t tag_hi = ps2_rd_le64(p + q * 16u + 8u);
            q++;
            uint32_t nloop = (uint32_t)(tag_lo & 0x7FFFu);
            uint32_t pre   = (uint32_t)((tag_lo >> 46) & 1u);
            uint32_t prim  = (uint32_t)((tag_lo >> 47) & 0x7FFu);
            uint8_t  flg   = (uint8_t)((tag_lo >> 58) & 3u);
            uint8_t  nreg  = (uint8_t)((tag_lo >> 60) & 0xFu);
            if (nreg == 0u) nreg = 16u;
            if ((flg == 0u || flg == 1u) && pre) {
                spu_sgs_write_reg(0x00u, (uint64_t)prim);
            }
            if (nloop == 0u) continue;
            g_sgs.snoop_active   = 1u;
            g_sgs.snoop_flg      = flg;
            g_sgs.snoop_nreg     = nreg;
            g_sgs.snoop_reg_idx  = 0u;
            g_sgs.snoop_loop_rem = (flg == 1u) ? (nloop * (uint32_t)nreg) : nloop;
            g_sgs.snoop_regs     = tag_hi;
            continue;
        }
        if (g_sgs.snoop_flg >= 2u) { /* IMAGE: skip in O(1)! */
            uint32_t take = qwc - q;
            if (take > g_sgs.snoop_loop_rem) take = g_sgs.snoop_loop_rem;
            q += take;
            g_sgs.snoop_loop_rem -= take;
            if (g_sgs.snoop_loop_rem == 0u) g_sgs.snoop_active = 0u;
        } else if (g_sgs.snoop_flg == 0u) { /* PACKED */
            uint8_t desc = (uint8_t)((g_sgs.snoop_regs >> (g_sgs.snoop_reg_idx * 4u)) & 0xFu);
            if (desc == 0x0u) {
                spu_sgs_write_reg(0x00u, ps2_rd_le64(p + q * 16u));
            } else if (desc == 0xEu) {
                uint8_t reg = p[q * 16u + 8u];
                if (reg == 0x00u || reg == 0x0Au || reg == 0x18u || reg == 0x19u || reg == 0x1Au || reg == 0x1Bu) {
                    spu_sgs_write_reg(reg, ps2_rd_le64(p + q * 16u));
                }
            }
            q++;
            if (++g_sgs.snoop_reg_idx >= g_sgs.snoop_nreg) {
                g_sgs.snoop_reg_idx = 0u;
                if (--g_sgs.snoop_loop_rem == 0u) g_sgs.snoop_active = 0u;
            }
        } else { /* REGLIST */
            for (int half = 0; half < 2 && g_sgs.snoop_loop_rem > 0u; ++half) {
                uint8_t desc = (uint8_t)((g_sgs.snoop_regs >> (g_sgs.snoop_reg_idx * 4u)) & 0xFu);
                if (desc == 0x00u || desc == 0x0Au) {
                    spu_sgs_write_reg(desc, ps2_rd_le64(p + q * 16u + (uint32_t)(half * 8)));
                }
                if (++g_sgs.snoop_reg_idx >= g_sgs.snoop_nreg) g_sgs.snoop_reg_idx = 0u;
                g_sgs.snoop_loop_rem--;
            }
            q++;
            if (g_sgs.snoop_loop_rem == 0u) g_sgs.snoop_active = 0u;
        }
    }
}

void spu_vif_direct_gif(const void *qwords_le, uint32_t qwc) {
    const uint8_t *p = (const uint8_t *)qwords_le;
    spu_sgs_snoop_le_gif(p, qwc);

    while (qwc > 0u) {
        uint32_t avail_bytes = OUT_BUF_BYTES - g_out_pos;
        if (avail_bytes < 32u) {
            spu_out_flush(0);
            avail_bytes = OUT_BUF_BYTES;
        }
        uint32_t max_q = (avail_bytes - 16u) >> 4;
        uint32_t take  = (qwc < max_q) ? qwc : max_q;
        if (take > OUT_MAX_GIF_QWS) take = OUT_MAX_GIF_QWS;

        uint32_t rec_sz = 16u + take * 16u;
        uint8_t *dst = spu_out_alloc(rec_sz);
        ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)dst;
        h->type   = PS2_VIF_OUT_DIRECT_GIF;
        h->size   = rec_sz;
        h->param0 = take;
        h->param1 = 0u;
        memcpy(dst + 16u, p, take * 16u);
        p   += take * 16u;
        qwc -= take;
    }
}

/* ---------------- SPU-SIMD XGKICK Geometry Vertex Packer ---------------- */

static void spu_emit_fallback_xgkick_tag(const ps2_vu1_qword_t *vdata, uint32_t start_qw, uint32_t nqws) {
    /* Byte-swap native BE VU1 data qwords -> LE GIF packet and emit as DIRECT_GIF */
    static const vector unsigned char k_bswap32 = {
        3,2,1,0, 7,6,5,4, 11,10,9,8, 15,14,13,12
    };
    uint32_t cur = start_qw & 0x3FFu;
    uint32_t rem = nqws;
    while (rem > 0u) {
        uint32_t avail_bytes = OUT_BUF_BYTES - g_out_pos;
        if (avail_bytes < 32u) {
            spu_out_flush(0);
            avail_bytes = OUT_BUF_BYTES;
        }
        uint32_t max_q = (avail_bytes - 16u) >> 4;
        uint32_t take  = (rem < max_q) ? rem : max_q;
        if (take > OUT_MAX_GIF_QWS) take = OUT_MAX_GIF_QWS;

        uint32_t rec_sz = 16u + take * 16u;
        uint8_t *dst = spu_out_alloc(rec_sz);
        ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)dst;
        h->type   = PS2_VIF_OUT_DIRECT_GIF;
        h->size   = rec_sz;
        h->param0 = take;
        h->param1 = 0u;
        vector unsigned char *od = (vector unsigned char *)(dst + 16u);
        for (uint32_t k = 0u; k < take; ++k) {
            vector unsigned char qv = *(const vector unsigned char *)vdata[cur].u;
            od[k] = spu_shuffle(qv, qv, k_bswap32);
            cur = (cur + 1u) & 0x3FFu;
        }
        rem -= take;
    }
}

static void spu_xgkick_cb(ps2_vu1_t *vu, uint32_t qword_addr, void *user) {
    (void)user;
    uint32_t tx0 = spu_read_decrementer();
    g_xgkicks_done++;

    const ps2_vu1_qword_t * const vdata = vu->data;
    uint32_t cur = qword_addr & 0x3FFu;
    uint32_t consumed = 0u;

    static const vector unsigned int  k_mask_xyzf2    = { 0xFFFFu, 0xFFFFu, 0x0FFFFFF0u, 0u };
    static const vector unsigned int  k_mask_xy       = { 0xFFFFu, 0xFFFFu, 0u, 0u };
    static const vector unsigned int  k_sel_w2        = { 0u, 0u, 0xFFFFFFFFu, 0u };
    static const vector unsigned char k_sel_w3        = { 0,0,0,0, 0,0,0,0, 0,0,0,0, 0xFF,0xFF,0xFF,0xFF };
    static const vector unsigned char k_perm_xyz_s    = { 0,1,2,3, 4,5,6,7, 8,9,10,11, 16,17,18,19 };
    static const vector unsigned char k_perm_tq_rgba  = { 4,5,6,7, 8,9,10,11, 19,23,27,31, 0,0,0,0 };
    static const vector unsigned char k_perm_fog_meta = { 0,0,0,0, 0,0,0,0, 0,0,0,0, 15, 29,30,31 };

    while (consumed < PS2_VU1_DATA_QWORDS) {
        uint32_t tag_start = cur;
        const ps2_vu1_qword_t *tag = &vdata[cur];
        uint32_t w0 = tag->u[0];
        uint32_t w1 = tag->u[1];
        uint32_t w2 = tag->u[2];
        uint32_t w3 = tag->u[3];
        cur = (cur + 1u) & 0x3FFu;
        consumed++;

        uint32_t nloop = w0 & 0x7FFFu;
        uint32_t eop   = (w0 >> 15) & 1u;
        uint32_t pre   = (w1 >> 14) & 1u;
        uint32_t prim  = (w1 >> 15) & 0x7FFu;
        uint32_t flg   = (w1 >> 26) & 3u;
        uint32_t nreg  = (w1 >> 28) & 0xFu;
        if (nreg == 0u) nreg = 16u;
        uint64_t regs  = (uint64_t)w2 | ((uint64_t)w3 << 32);

        if (nloop == 0u) {
            if ((flg == 0u || flg == 1u) && pre) {
                g_sgs.prim = (uint64_t)prim;
                g_sgs.vq_count = 0u;
                spu_out_emit_set_prim(g_sgs.prim);
            }
            if (eop) break;
            continue;
        }

        uint64_t eff_prim = ((flg == 0u || flg == 1u) && pre) ? (uint64_t)prim : g_sgs.prim;
        uint64_t attr      = g_sgs.prmodecont ? eff_prim : g_sgs.prmode;
        uint8_t  prim_type = (uint8_t)(eff_prim & 7u);
        uint32_t fst       = (uint32_t)((attr >> 8) & 1u);

        /* Fast path: 3-register STQ(2) + RGBAQ(1) + XYZF2(4)/XYZ2(5) TRIANGLE/TRISTRIP */
        if (flg == 0u && nreg == 3u && (regs == 0x412ULL || regs == 0x512ULL) &&
            !fst && (prim_type == 3u || prim_type == 4u) &&
            consumed + nloop * 3u <= PS2_VU1_DATA_QWORDS)
        {
            if (pre) {
                g_sgs.prim = (uint64_t)prim;
                g_sgs.vq_count = 0u;
                spu_out_emit_set_prim(g_sgs.prim);
            }

            const int      is_xyzf2 = (regs == 0x412ULL);
            const uint8_t  ctxt     = (uint8_t)((attr >> 9) & 1u);
            const uint64_t xyofs    = g_sgs.xyoffset[ctxt];
            const uint32_t ofx      = (uint32_t)(xyofs & 0xFFFFu);
            const uint32_t ofy      = (uint32_t)((xyofs >> 32) & 0xFFFFu);
            const uint8_t  vflags   = (uint8_t)((((attr >> 4) & 1u) << 1) |
                                                (((attr >> 6) & 1u) << 2) |
                                                (((attr >> 3) & 1u) << 3));

            const vector unsigned int v_ofs = { ofx, ofy, 0u, 0u };
            const uint32_t meta_u = ((uint32_t)g_sgs.fog << 24) |
                                    ((uint32_t)prim_type << 16) |
                                    ((uint32_t)ctxt << 8) |
                                    (uint32_t)vflags;
            const vector unsigned char v_meta = (vector unsigned char)(vector unsigned int){ 0u, 0u, 0u, meta_u };

            vector unsigned char vq0_lo = g_sgs.vq_lo[0], vq0_hi = g_sgs.vq_hi[0];
            vector unsigned char vq1_lo = g_sgs.vq_lo[1], vq1_hi = g_sgs.vq_hi[1];
            vector unsigned char vq2_lo = g_sgs.vq_lo[2], vq2_hi = g_sgs.vq_hi[2];
            uint32_t vq_cnt = g_sgs.vq_count;

            /* Open a DRAW_VERTS batch inside g_out_buf[g_out_slot] */
            if (g_out_pos + 16u + 96u > OUT_BUF_BYTES) {
                spu_out_flush(0);
            }
            uint32_t rec_start = g_out_pos;
            uint32_t batch_verts = 0u;
            uint32_t max_verts = (OUT_BUF_BYTES - rec_start - 16u) >> 5;
            max_verts = (max_verts / 3u) * 3u;
            if (max_verts > OUT_MAX_VERTS) max_verts = OUT_MAX_VERTS;
            g_out_pos += 16u; /* reserve header */

            /* Fast specialized inner loop for non-wrapping XYZF2 TRISTRIP (95%+ of 3D geometry!):
             * Pre-chunks against max_verts so the inner loop has ZERO buffer-overflow checks,
             * ZERO & 0x3FFu ring wraps, ZERO is_xyzf2 checks, and ZERO prim_type checks! */
            if (__builtin_expect(is_xyzf2 && prim_type == 4u && (cur + nloop * 3u <= PS2_VU1_DATA_QWORDS), 1)) {
                const ps2_vu1_qword_t *vp = &vdata[cur];
                uint32_t rem = nloop;
                /* Prime first 0..2 vertices if vertex queue is not yet full */
                while (rem > 0u && vq_cnt < 2u) {
                    vector unsigned int v_qs = *(const vector unsigned int *)vp[0].u;
                    vector unsigned int v_qc = *(const vector unsigned int *)vp[1].u;
                    vector unsigned int v_qx = *(const vector unsigned int *)vp[2].u;
                    vp += 3; rem--;
                    vector signed int v_i = (vector signed int)spu_sub(spu_and(v_qx, k_mask_xyzf2), v_ofs);
                    vector float v_xyz = spu_convtf(v_i, 4);
                    vector unsigned char v_tq_rgba = spu_shuffle((vector unsigned char)v_qs,
                                                                 (vector unsigned char)v_qc, k_perm_tq_rgba);
                    vector unsigned char v_fm = spu_shuffle((vector unsigned char)spu_rlmask(v_qx, -4),
                                                            v_meta, k_perm_fog_meta);
                    vector unsigned char v_hi = spu_sel(v_tq_rgba, v_fm, k_sel_w3);
                    vector unsigned char v_lo = spu_shuffle((vector unsigned char)v_xyz,
                                                            (vector unsigned char)v_qs, k_perm_xyz_s);
                    vq0_lo = vq1_lo; vq0_hi = vq1_hi;
                    vq1_lo = vq2_lo; vq1_hi = vq2_hi;
                    vq2_lo = v_lo;   vq2_hi = v_hi;
                    vq_cnt++;
                }
                while (rem > 0u) {
                    uint32_t room_tris = (max_verts - batch_verts) / 3u;
                    if (__builtin_expect(room_tris == 0u, 0)) {
                        ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)&g_out_buf[g_out_slot][rec_start];
                        h->type   = PS2_VIF_OUT_DRAW_VERTS;
                        h->size   = 16u + batch_verts * 32u;
                        h->param0 = batch_verts;
                        h->param1 = prim_type;
                        spu_out_flush(0);
                        rec_start   = g_out_pos;
                        batch_verts = 0u;
                        max_verts   = OUT_MAX_VERTS;
                        g_out_pos  += 16u;
                        room_tris   = OUT_MAX_VERTS / 3u;
                    }
                    uint32_t chunk = (rem < room_tris) ? rem : room_tris;
                    vector unsigned char *dst = (vector unsigned char *)&g_out_buf[g_out_slot][g_out_pos];
                    uint32_t emitted = 0u;
                    for (uint32_t k = 0u; k < chunk; ++k, vp += 3) {
                        vector unsigned int v_qs = *(const vector unsigned int *)vp[0].u;
                        vector unsigned int v_qc = *(const vector unsigned int *)vp[1].u;
                        vector unsigned int v_qx = *(const vector unsigned int *)vp[2].u;
                        uint32_t xw3 = spu_extract(v_qx, 3);
                        vector signed int v_i = (vector signed int)spu_sub(spu_and(v_qx, k_mask_xyzf2), v_ofs);
                        vector float v_xyz = spu_convtf(v_i, 4);
                        vector unsigned char v_tq_rgba = spu_shuffle((vector unsigned char)v_qs,
                                                                     (vector unsigned char)v_qc, k_perm_tq_rgba);
                        vector unsigned char v_fm = spu_shuffle((vector unsigned char)spu_rlmask(v_qx, -4),
                                                                v_meta, k_perm_fog_meta);
                        vector unsigned char v_hi = spu_sel(v_tq_rgba, v_fm, k_sel_w3);
                        vector unsigned char v_lo = spu_shuffle((vector unsigned char)v_xyz,
                                                                (vector unsigned char)v_qs, k_perm_xyz_s);
                        vq0_lo = vq1_lo; vq0_hi = vq1_hi;
                        vq1_lo = vq2_lo; vq1_hi = vq2_hi;
                        vq2_lo = v_lo;   vq2_hi = v_hi;
                        if (__builtin_expect((xw3 & 0x8000u) == 0u, 1)) {
                            dst[0] = vq0_lo; dst[1] = vq0_hi;
                            dst[2] = vq1_lo; dst[3] = vq1_hi;
                            dst[4] = vq2_lo; dst[5] = vq2_hi;
                            dst += 6;
                            emitted += 3u;
                        }
                    }
                    vq_cnt = 3u;
                    g_out_pos   += emitted * 32u;
                    batch_verts += emitted;
                    rem -= chunk;
                }
                cur = (cur + nloop * 3u) & 0x3FFu;
            } else for (uint32_t vi = 0u; vi < nloop; ++vi) {
                const ps2_vu1_qword_t *qs = &vdata[cur];
                const ps2_vu1_qword_t *qc = &vdata[(cur + 1u) & 0x3FFu];
                const ps2_vu1_qword_t *qx = &vdata[(cur + 2u) & 0x3FFu];
                cur = (cur + 3u) & 0x3FFu;

                vector unsigned int v_qs = *(const vector unsigned int *)qs->u;
                vector unsigned int v_qc = *(const vector unsigned int *)qc->u;
                vector unsigned int v_qx = *(const vector unsigned int *)qx->u;
                uint32_t xw3 = spu_extract(v_qx, 3);

                vector float v_xyz;
                vector unsigned char v_hi;
                vector unsigned char v_tq_rgba = spu_shuffle((vector unsigned char)v_qs,
                                                             (vector unsigned char)v_qc,
                                                             k_perm_tq_rgba);
                if (is_xyzf2) {
                    vector signed int v_i = (vector signed int)spu_sub(spu_and(v_qx, k_mask_xyzf2), v_ofs);
                    v_xyz = spu_convtf(v_i, 4);
                    vector unsigned char v_fm = spu_shuffle((vector unsigned char)spu_rlmask(v_qx, -4),
                                                            v_meta, k_perm_fog_meta);
                    v_hi = spu_sel(v_tq_rgba, v_fm, k_sel_w3);
                } else {
                    vector float v_xy = spu_convtf((vector signed int)spu_sub(spu_and(v_qx, k_mask_xy), v_ofs), 4);
                    vector float v_zu = spu_convtf(v_qx, 0);
                    v_xyz = spu_sel(v_xy, v_zu, k_sel_w2);
                    v_hi = spu_sel(v_tq_rgba, v_meta, k_sel_w3);
                }
                vector unsigned char v_lo = spu_shuffle((vector unsigned char)v_xyz,
                                                        (vector unsigned char)v_qs,
                                                        k_perm_xyz_s);

                vq0_lo = vq1_lo; vq0_hi = vq1_hi;
                vq1_lo = vq2_lo; vq1_hi = vq2_hi;
                vq2_lo = v_lo;   vq2_hi = v_hi;
                if (vq_cnt < 3u) vq_cnt++;

                if (vq_cnt == 3u) {
                    if ((xw3 & 0x8000u) == 0u) {
                        if (batch_verts + 3u > max_verts) {
                            /* Finalize current DRAW_VERTS chunk & open fresh buffer */
                            ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)&g_out_buf[g_out_slot][rec_start];
                            h->type   = PS2_VIF_OUT_DRAW_VERTS;
                            h->size   = 16u + batch_verts * 32u;
                            h->param0 = batch_verts;
                            h->param1 = prim_type;
                            spu_out_flush(0);
                            rec_start = g_out_pos;
                            batch_verts = 0u;
                            max_verts = OUT_MAX_VERTS;
                            g_out_pos += 16u;
                        }
                        vector unsigned char *dst = (vector unsigned char *)&g_out_buf[g_out_slot][g_out_pos];
                        dst[0] = vq0_lo; dst[1] = vq0_hi;
                        dst[2] = vq1_lo; dst[3] = vq1_hi;
                        dst[4] = vq2_lo; dst[5] = vq2_hi;
                        g_out_pos += 96u;
                        batch_verts += 3u;
                    }
                    if (prim_type == 3u) {
                        vq_cnt = 0u;
                    }
                }
            }

            if (batch_verts > 0u) {
                ps2_vif_out_hdr_t *h = (ps2_vif_out_hdr_t *)&g_out_buf[g_out_slot][rec_start];
                h->type   = PS2_VIF_OUT_DRAW_VERTS;
                h->size   = 16u + batch_verts * 32u;
                h->param0 = batch_verts;
                h->param1 = prim_type;
            } else {
                g_out_pos = rec_start; /* reclaim empty header */
            }

            g_sgs.vq_lo[0] = vq0_lo; g_sgs.vq_hi[0] = vq0_hi;
            g_sgs.vq_lo[1] = vq1_lo; g_sgs.vq_hi[1] = vq1_hi;
            g_sgs.vq_lo[2] = vq2_lo; g_sgs.vq_hi[2] = vq2_hi;
            g_sgs.vq_count = vq_cnt;
            if (is_xyzf2) {
                uint32_t lcur = (cur - 1u) & 0x3FFu;
                g_sgs.fog = (uint8_t)((vdata[lcur].u[3] >> 4) & 0xFFu);
            }
            consumed += nloop * 3u;
        } else {
            /* Generic fallback: forward this GIFtag + payload verbatim to PPU ps2_gs_feed_gif */
            uint32_t payload_qws = (flg == 0u) ? (nloop * nreg)
                                 : ((flg == 1u) ? ((nloop * nreg + 1u) >> 1) : nloop);
            if (consumed + payload_qws > PS2_VU1_DATA_QWORDS) {
                payload_qws = PS2_VU1_DATA_QWORDS - consumed;
            }
            /* Update local shadow for any A+D / PRE register changes inside fallback XGKICK */
            if ((flg == 0u || flg == 1u) && pre) {
                spu_sgs_write_reg(0x00u, (uint64_t)prim);
            }
            if (flg == 0u) {
                uint32_t rc = cur;
                uint32_t ridx = 0u;
                for (uint32_t k = 0u; k < payload_qws; ++k) {
                    uint8_t desc = (uint8_t)((regs >> (ridx * 4u)) & 0xFu);
                    if (++ridx >= nreg) ridx = 0u;
                    const ps2_vu1_qword_t *q = &vdata[rc];
                    rc = (rc + 1u) & 0x3FFu;
                    if (desc == 0x0u) {
                        spu_sgs_write_reg(0x00u, (uint64_t)q->u[0] | ((uint64_t)q->u[1] << 32));
                    } else if (desc == 0xEu) {
                        uint8_t reg = (uint8_t)(q->u[2] & 0xFFu);
                        if (reg == 0x00u || reg == 0x0Au || reg == 0x18u || reg == 0x19u || reg == 0x1Au || reg == 0x1Bu) {
                            spu_sgs_write_reg(reg, (uint64_t)q->u[0] | ((uint64_t)q->u[1] << 32));
                        }
                    }
                }
            }
            spu_emit_fallback_xgkick_tag(vdata, tag_start, 1u + payload_qws);
            cur = (cur + payload_qws) & 0x3FFu;
            consumed += payload_qws;
        }

        if (eop) break;
    }
    g_spu_xg_ticks += (uint64_t)(tx0 - spu_read_decrementer());
}

/* ---------------- Framed Input Ring + Zero-Copy Reversed-RAM REF Engine ---------------- */

static void spu_rev_buf16(uint8_t *buf, uint32_t bytes) {
    static const vector unsigned char k_rev16 = {
        15,14,13,12, 11,10,9,8, 7,6,5,4, 3,2,1,0
    };
    vector unsigned char *v = (vector unsigned char *)buf;
    uint32_t n = bytes >> 4;
    for (uint32_t i = 0u, j = n - 1u; i < j; ++i, --j) {
        vector unsigned char a = v[i];
        vector unsigned char b = v[j];
        v[i] = spu_shuffle(b, b, k_rev16);
        v[j] = spu_shuffle(a, a, k_rev16);
    }
    if (n & 1u) {
        uint32_t m = n >> 1;
        vector unsigned char a = v[m];
        v[m] = spu_shuffle(a, a, k_rev16);
    }
}

static void spu_stream_rev_ref(uint32_t ee_off, uint32_t total_bytes) {
    uint64_t top_ea = g_sh.ee_ram_top_ea;
    uint32_t rem    = total_bytes;
    uint32_t off    = ee_off;
    uint32_t cur_slot = 0u;
    uint32_t cur_len  = (rem > IN_CHUNK_BYTES) ? IN_CHUNK_BYTES : rem;
    mfc_get(g_in_buf[cur_slot], top_ea - (uint64_t)off - (uint64_t)cur_len,
            cur_len, DMA_TAG_IN0 + cur_slot, 0, 0);
    off += cur_len;
    rem -= cur_len;

    while (cur_len > 0u) {
        uint32_t nxt_slot = cur_slot ^ 1u;
        uint32_t nxt_len  = (rem > IN_CHUNK_BYTES) ? IN_CHUNK_BYTES : rem;
        if (nxt_len > 0u) {
            mfc_get(g_in_buf[nxt_slot], top_ea - (uint64_t)off - (uint64_t)nxt_len,
                    nxt_len, DMA_TAG_IN0 + nxt_slot, 0, 0);
            off += nxt_len;
            rem -= nxt_len;
        }
        uint32_t tm0 = spu_read_decrementer();
        mfc_wait_tag(DMA_TAG_IN0 + cur_slot);
        g_spu_wait_ticks += (uint64_t)(tm0 - spu_read_decrementer());
        spu_rev_buf16(g_in_buf[cur_slot], cur_len);
        ps2_vif1_feed(&g_vif1, (const uint32_t *)g_in_buf[cur_slot], cur_len >> 2);
        cur_slot = nxt_slot;
        cur_len  = nxt_len;
    }
}

static void spu_stream_large_inline(uint64_t src_ea, uint32_t total_bytes) {
    uint32_t rem = total_bytes;
    uint64_t ea  = src_ea;
    uint32_t cur_slot = 0u;
    uint32_t cur_len  = (rem > IN_CHUNK_BYTES) ? IN_CHUNK_BYTES : rem;
    uint32_t cur_dma  = (cur_len + 15u) & ~15u;
    mfc_get(g_in_buf[cur_slot], ea, cur_dma, DMA_TAG_IN0 + cur_slot, 0, 0);
    ea  += cur_dma;
    rem -= cur_len;

    while (cur_len > 0u) {
        uint32_t nxt_slot = cur_slot ^ 1u;
        uint32_t nxt_len  = (rem > IN_CHUNK_BYTES) ? IN_CHUNK_BYTES : rem;
        if (nxt_len > 0u) {
            uint32_t nxt_dma = (nxt_len + 15u) & ~15u;
            mfc_get(g_in_buf[nxt_slot], ea, nxt_dma, DMA_TAG_IN0 + nxt_slot, 0, 0);
            ea  += nxt_dma;
            rem -= nxt_len;
        }
        uint32_t tm0 = spu_read_decrementer();
        mfc_wait_tag(DMA_TAG_IN0 + cur_slot);
        g_spu_wait_ticks += (uint64_t)(tm0 - spu_read_decrementer());
        ps2_vif1_feed(&g_vif1, (const uint32_t *)g_in_buf[cur_slot], cur_len >> 2);
        cur_slot = nxt_slot;
        cur_len  = nxt_len;
    }
}

int main(uint64_t arg0, uint64_t arg1, uint64_t arg2, uint64_t arg3) {
    (void)arg1; (void)arg2; (void)arg3;
    g_shared_ea = arg0;
    spu_write_decrementer(0xFFFFFFFFu);

    ps2_spu_vu1_register_aot();
    ps2_vu1_init(&g_vu1, spu_xgkick_cb, NULL);
    ps2_vif1_init(&g_vif1, &g_vu1, NULL);
    memset(&g_sgs, 0, sizeof(g_sgs));
    g_sgs.prmodecont = 1u;
    g_spu_busy_ticks = 1ULL; /* Boot heartbeat visible to PPU diagnostics */
    spu_publish_status();

    for (;;) {
        spu_refresh_ppu_hdr();
        if (g_sh.shutdown_req) {
            break;
        }

        if (g_sh.gs_sync_seq != g_last_gs_sync_seq) {
            g_sgs.prim        = g_sh.gs_prim;
            g_sgs.prmode      = g_sh.gs_prmode;
            g_sgs.prmodecont  = g_sh.gs_prmodecont;
            g_sgs.xyoffset[0] = g_sh.gs_xyoffset[0];
            g_sgs.xyoffset[1] = g_sh.gs_xyoffset[1];
            g_sgs.fog         = (uint8_t)(g_sh.gs_fog & 0xFFu);
            g_sgs.vq_count    = 0u;
            g_last_gs_sync_seq = g_sh.gs_sync_seq;
        }

        uint32_t head = g_sh.in_head;
        uint32_t avail = head - g_consumed_in_tail;
        if (avail < 16u) {
            spu_wait_ticks(2u * SPU_TICKS_PER_US);
            continue;
        }

        uint32_t t_busy0 = spu_read_decrementer();
        uint32_t isize   = g_sh.in_ring_size;
        uint32_t imask   = isize - 1u;

        while (avail >= 16u) {
            uint32_t ring_ofs = g_consumed_in_tail & imask;
            uint32_t to_end   = isize - ring_ofs;
            uint32_t fetch    = (avail < to_end) ? avail : to_end;
            if (fetch > IN_CHUNK_BYTES) fetch = IN_CHUNK_BYTES;
            fetch &= ~15u;
            if (fetch < 16u) break;

            uint32_t tm0 = spu_read_decrementer();
            mfc_get(g_cmd_buf, g_sh.in_ring_ea + ring_ofs, fetch, DMA_TAG_IN0, 0, 0);
            mfc_wait_tag(DMA_TAG_IN0);
            g_spu_wait_ticks += (uint64_t)(tm0 - spu_read_decrementer());

            uint32_t pos = 0u;
            while (pos + 16u <= fetch) {
                const ps2_vif_in_hdr_t *h = (const ps2_vif_in_hdr_t *)(g_cmd_buf + pos);
                if (h->type == PS2_VIF_IN_WRAP) {
                    g_consumed_in_tail += h->size;
                    break;
                } else if (h->type == PS2_VIF_IN_REV_REF) {
                    if (h->param1 > 0u) {
                        spu_stream_rev_ref(h->param0, h->param1);
                    }
                    pos += 16u;
                    g_consumed_in_tail += 16u;
                } else if (h->type == PS2_VIF_IN_INLINE) {
                    if (pos + h->size <= fetch) {
                        if (h->param0 >= 4u) {
                            ps2_vif1_feed(&g_vif1, (const uint32_t *)(g_cmd_buf + pos + 16u), h->param0 >> 2);
                        }
                        pos += h->size;
                        g_consumed_in_tail += h->size;
                    } else if (pos > 0u) {
                        /* Re-fetch aligned to this record's header on next iteration */
                        break;
                    } else {
                        /* Inline record larger than IN_CHUNK_BYTES: double-buffer from ring */
                        if (h->param0 >= 4u) {
                            spu_stream_large_inline(g_sh.in_ring_ea + ring_ofs + 16u, h->param0);
                        }
                        g_consumed_in_tail += h->size;
                        break;
                    }
                } else {
                    g_consumed_in_tail += 16u;
                    break;
                }
            }

            if ((uint32_t)(g_consumed_in_tail - g_sh.in_tail) >= 32768u) {
                spu_publish_status();
            }
            if (g_consumed_in_tail == head) {
                spu_refresh_ppu_hdr();
                head = g_sh.in_head;
            }
            avail = head - g_consumed_in_tail;
        }

        g_spu_busy_ticks += (uint64_t)(t_busy0 - spu_read_decrementer());
        spu_out_flush(1);
    }

    spu_out_flush(1);
    spu_thread_exit(0);
    return 0;
}
