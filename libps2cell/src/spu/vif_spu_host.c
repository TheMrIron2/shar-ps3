/* PPU Host/PS3 Driver for Dedicated SPE 1 Async VIF1 + SPU-AOT VU1 + XGKICK Engine.
 *
 * Strictly game-agnostic inside libps2cell:
 *   - On PS3 (PSL1GHT): allocates 4 MB VIF1 input ring + 8 MB GS output ring +
 *     128 B shared control block in DMA-reachable heap (< 0xC0000000) and launches
 *     the caller-provided SPE 1 ELF (or stock vif_vu1_spu_elf if NULL).
 *   - PPU appends raw LE VIF1 DMA streams into the 4 MB input ring and returns
 *     immediately to guest game logic while SPE 1 runs VIF1 UNPACK + SPU-AOT VU1
 *     + SPU-SIMD XGKICK in parallel!
 *   - PPU drains completed output records into ps2_gs_feed_gif() / rsx_draw_batch()
 *     opportunistically, on PATH3 GIF kicks, and on DISPFB2 frame flips. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/vif_shared.h"
#include "sce/eekernel.h"

#include <string.h>

#if defined(PS2CELL_PS3)
#include <lv2/spu.h>
#include <sys/spu.h>
#include <sys/thread.h>

extern const uint8_t vif_vu1_spu_elf[];

static ps2_vif_shared_t *g_sh       = NULL;
static uint8_t          *g_in_ring  = NULL;
static uint8_t          *g_out_ring = NULL;
static sysSpuImage       g_spu_img;
static sys_spu_group_t   g_spu_grp;
static sys_spu_thread_t  g_spu_thr;
static int               g_spu_active = 0;

static uint32_t          g_local_in_head  = 0u;
static uint32_t          g_local_out_tail = 0u;
static uint32_t          g_ppu_vif_mark   = 0u;
static int               g_in_drain       = 0;

int ps2cell_vif_spu_init(const void *spu_elf_image) {
    if (g_spu_active) return 0;

    g_sh       = (ps2_vif_shared_t *)ps2cell_dma_alloc(128u, sizeof(ps2_vif_shared_t));
    g_in_ring  = (uint8_t *)ps2cell_dma_alloc(128u, PS2_VIF_IN_RING_BYTES);
    g_out_ring = (uint8_t *)ps2cell_dma_alloc(128u, PS2_VIF_OUT_RING_BYTES);
    if (!g_sh || !g_in_ring || !g_out_ring) {
        ps2cell_vif_spu_shutdown();
        return -1;
    }

    memset(g_sh, 0, sizeof(*g_sh));
    g_sh->in_ring_ea    = (uint64_t)(uintptr_t)g_in_ring;
    g_sh->out_ring_ea   = (uint64_t)(uintptr_t)g_out_ring;
    g_sh->in_ring_size  = PS2_VIF_IN_RING_BYTES;
    g_sh->out_ring_size = PS2_VIF_OUT_RING_BYTES;
    g_sh->gs_prmodecont = 1u;
    if (ps2cell_ee_ram_base()) {
        g_sh->ee_ram_top_ea = (uint64_t)(uintptr_t)(ps2cell_ee_ram_base() + ps2cell_ee_ram_size());
        g_sh->ee_ram_size   = ps2cell_ee_ram_size();
    }
#if defined(PS2CELL_RECOMP_REV_MEM) && PS2CELL_RECOMP_REV_MEM
    g_sh->rev_mem_mode  = 1u;
#else
    g_sh->rev_mem_mode  = 0u;
#endif
    g_local_in_head     = 0u;
    g_local_out_tail    = 0u;
    g_ppu_vif_mark      = 0u;
    g_in_drain          = 0;
    __asm__ volatile("sync" ::: "memory");

    const void *elf = spu_elf_image ? spu_elf_image : (const void *)vif_vu1_spu_elf;
    sysSpuInitialize(6, 0);
    if (sysSpuImageImport(&g_spu_img, elf, SPU_IMAGE_PROTECT) != 0) {
        ps2cell_log("ps2cell_vif_spu: sysSpuImageImport failed\n");
        ps2cell_vif_spu_shutdown();
        return -1;
    }

    sysSpuThreadGroupAttribute gattr;
    sysSpuThreadAttribute      tattr;
    sysSpuThreadArgument       arg;
    sysSpuThreadGroupAttributeInitialize(gattr);
    sysSpuThreadGroupAttributeName(gattr, "ps2_vif1");
    sysSpuThreadAttributeInitialize(tattr);
    sysSpuThreadAttributeName(tattr, "ps2_vif1");
    sysSpuThreadArgumentInitialize(arg);
    arg.arg0 = (u64)(uintptr_t)g_sh;

    if (sysSpuThreadGroupCreate(&g_spu_grp, 1, 100, &gattr) == 0 &&
        sysSpuThreadInitialize(&g_spu_thr, g_spu_grp, 0, &g_spu_img, &tattr, &arg) == 0 &&
        sysSpuThreadGroupStart(g_spu_grp) == 0)
    {
        g_spu_active = 1;
        ps2cell_log("ps2cell_vif_spu: SPE 1 async VIF1+VU1+XGKICK active (in=%u KB, out=%u KB, sh=%p)\n",
                    PS2_VIF_IN_RING_BYTES / 1024u, PS2_VIF_OUT_RING_BYTES / 1024u, (void *)g_sh);
        return 0;
    }

    sysSpuImageClose(&g_spu_img);
    ps2cell_vif_spu_shutdown();
    return -1;
}

void ps2cell_vif_spu_shutdown(void) {
    if (g_spu_active && g_sh) {
        g_sh->shutdown_req = 1u;
        __asm__ volatile("sync" ::: "memory");
        u32 cause = 0, status = 0;
        sysSpuThreadGroupJoin(g_spu_grp, &cause, &status);
        sysSpuThreadGroupDestroy(g_spu_grp);
        sysSpuImageClose(&g_spu_img);
        g_spu_active = 0;
    }
    ps2cell_dma_free(g_out_ring);
    ps2cell_dma_free(g_in_ring);
    ps2cell_dma_free(g_sh);
    g_out_ring = NULL;
    g_in_ring  = NULL;
    g_sh       = NULL;
}

int ps2cell_vif_spu_active(void) {
    return g_spu_active;
}

int ps2cell_vif_spu_in_drain(void) {
    return g_in_drain != 0;
}

void ps2cell_vif_spu_drain_available(void) {
    if (!g_spu_active || g_in_drain) return;

    uint32_t head = g_sh->out_head;
    if (head == g_local_out_tail) return;
    __asm__ volatile("lwsync" ::: "memory");

    ps2_gs_t *gs = ps2cell_get_gs();
    const uint32_t omask = PS2_VIF_OUT_RING_BYTES - 1u;
    uint32_t tail = g_local_out_tail;

    while (tail != head) {
        uint32_t ofs = tail & omask;
        const ps2_vif_out_hdr_t *h = (const ps2_vif_out_hdr_t *)(g_out_ring + ofs);
        uint32_t rec_sz = h->size;
        if (rec_sz == 0u || (rec_sz & 15u) != 0u) {
            static uint32_t s_bad_rec = 0u;
            if (s_bad_rec < 4u) {
                s_bad_rec++;
                ps2cell_log("ps2cell_vif_spu: BAD out_ring rec at tail=0x%x ofs=0x%x head=0x%x type=%u size=%u p0=%u p1=%u\n",
                            tail, ofs, head, h->type, h->size, h->param0, h->param1);
            }
            break;
        }
        if ((uint32_t)(head - tail) < rec_sz) {
            break;
        }
        const uint8_t *payload = g_out_ring + ofs + 16u;

        switch (h->type) {
            case PS2_VIF_OUT_DIRECT_GIF:
                if (gs && h->param0 > 0u) {
                    ps2_gs_feed_gif(gs, payload, h->param0);
                }
                break;
            case PS2_VIF_OUT_DRAW_VERTS:
                if (gs && h->param0 > 0u) {
                    ps2_gs_submit_spu_verts(gs, (const ps2_gs_vertex_t *)payload,
                                            h->param0, (uint8_t)h->param1);
                }
                break;
            case PS2_VIF_OUT_SET_PRIM:
                if (gs) {
                    uint64_t new_prim = (uint64_t)h->param0 | ((uint64_t)h->param1 << 32);
                    if (gs->prim != new_prim && gs->batch_count > 0u) {
                        ps2_gs_flush_batch(gs);
                    }
                    gs->prim = new_prim;
                    gs->vq_count = 0u;
                }
                break;
            case PS2_VIF_OUT_MARK:
                g_ppu_vif_mark = h->param0 & 0xFFFFu;
                break;
            case PS2_VIF_OUT_IRQ:
                /* Commit prior draws and advance out_tail BEFORE invoking the guest
                 * INTC_VIF1 handler! Guest ISRs commonly read/write VIF1_MARK and kick
                 * PATH3 GIF texture uploads right at this exact stream point — advancing
                 * tail + guarding with g_in_drain guarantees exact causal ordering and
                 * prevents re-entrant recursion! */
                if (gs && gs->batch_count > 0u) {
                    ps2_gs_flush_batch(gs);
                }
                g_ppu_vif_mark = h->param0 & 0xFFFFu;
                tail += rec_sz;
                g_local_out_tail = tail;
                __asm__ volatile("lwsync" ::: "memory");
                g_sh->out_tail = tail;
                g_in_drain = 1;
                ps2cell_intc_raise(INTC_VIF1);
                g_in_drain = 0;
                head = g_sh->out_head;
                __asm__ volatile("lwsync" ::: "memory");
                continue;
            case PS2_VIF_OUT_WRAP:
            default:
                break;
        }
        tail += rec_sz;
    }

    if (tail != g_local_out_tail) {
        g_local_out_tail = tail;
        __asm__ volatile("lwsync" ::: "memory");
        g_sh->out_tail = tail;
    }
}

static void vif_spu_wait_in_space(uint32_t need) {
    const uint32_t isize = PS2_VIF_IN_RING_BYTES;
    uint64_t t_wait0 = 0ULL;
    while ((g_local_in_head + need - g_sh->in_tail) > (isize - 128u)) {
        ps2cell_vif_spu_drain_available();
        if (t_wait0 == 0ULL) t_wait0 = ps2cell_time_us();
        else if (ps2cell_time_us() - t_wait0 > 2000000ULL) {
            ps2cell_log("ps2cell_vif_spu: RESERVE_IN STALL >2s in_head=%u in_tail=%u out_head=%u out_tail=%u xg=%u vu1=%llu busy=%llu mark=0x%x\n",
                        g_local_in_head, g_sh->in_tail, g_sh->out_head, g_local_out_tail,
                        g_sh->xgkicks_done, (unsigned long long)g_sh->vu1_insns,
                        (unsigned long long)g_sh->spu_busy_ticks, g_sh->vif_mark);
            t_wait0 = ps2cell_time_us();
            if (!ps2cell_poll_system()) break;
        }
    }
}

static uint32_t vif_spu_prepare_in_rec(uint32_t rec_sz) {
    const uint32_t isize = PS2_VIF_IN_RING_BYTES;
    const uint32_t imask = isize - 1u;
    uint32_t ofs = g_local_in_head & imask;
    if (ofs + rec_sz > isize) {
        uint32_t wrap_sz = isize - ofs;
        vif_spu_wait_in_space(wrap_sz + rec_sz);
        ps2_vif_in_hdr_t *wh = (ps2_vif_in_hdr_t *)(g_in_ring + ofs);
        wh->type   = PS2_VIF_IN_WRAP;
        wh->size   = wrap_sz;
        wh->param0 = 0u;
        wh->param1 = 0u;
        g_local_in_head += wrap_sz;
        __asm__ volatile("lwsync" ::: "memory");
        g_sh->in_head = g_local_in_head;
        ofs = 0u;
    } else {
        vif_spu_wait_in_space(rec_sz);
    }
    return ofs;
}

static uint32_t g_pending_in_rec_sz = 0u;

uint8_t *ps2cell_vif_spu_reserve_in(uint32_t bytes, uint32_t *out_contig) {
    if (!g_spu_active || bytes == 0u) {
        if (out_contig) *out_contig = 0u;
        return NULL;
    }
    uint32_t want = (bytes > 65520u) ? 65520u : bytes;
    uint32_t rec_sz = 16u + ((want + 15u) & ~15u);
    uint32_t ofs = vif_spu_prepare_in_rec(rec_sz);
    ps2_vif_in_hdr_t *h = (ps2_vif_in_hdr_t *)(g_in_ring + ofs);
    h->type   = PS2_VIF_IN_INLINE;
    h->size   = rec_sz;
    h->param0 = want;
    h->param1 = 0u;
    g_pending_in_rec_sz = rec_sz;
    if (out_contig) *out_contig = want;
    return g_in_ring + ofs + 16u;
}

void ps2cell_vif_spu_commit_in(uint32_t bytes) {
    if (!g_spu_active || bytes == 0u) return;
    uint32_t rec_sz = g_pending_in_rec_sz ? g_pending_in_rec_sz : (16u + ((bytes + 15u) & ~15u));
    g_pending_in_rec_sz = 0u;
    g_local_in_head += rec_sz;
    __asm__ volatile("lwsync" ::: "memory");
    g_sh->in_head = g_local_in_head;
    /* Opportunistically drain if output ring is more than 25% full */
    if ((g_sh->out_head - g_local_out_tail) >= (PS2_VIF_OUT_RING_BYTES >> 2)) {
        ps2cell_vif_spu_drain_available();
    }
}

void ps2cell_vif_spu_push_rev_ref(uint32_t ee_off, uint32_t byte_len) {
    if (!g_spu_active || byte_len == 0u) return;
    uint32_t ofs = vif_spu_prepare_in_rec(16u);
    ps2_vif_in_hdr_t *h = (ps2_vif_in_hdr_t *)(g_in_ring + ofs);
    h->type   = PS2_VIF_IN_REV_REF;
    h->size   = 16u;
    h->param0 = ee_off;
    h->param1 = byte_len;
    g_local_in_head += 16u;
    __asm__ volatile("lwsync" ::: "memory");
    g_sh->in_head = g_local_in_head;
    if ((g_sh->out_head - g_local_out_tail) >= (PS2_VIF_OUT_RING_BYTES >> 2)) {
        ps2cell_vif_spu_drain_available();
    }
}

void ps2cell_vif_spu_push_words(const void *le_words, uint32_t word_count) {
    if (!g_spu_active || !le_words || word_count == 0u) return;
    const uint8_t *src = (const uint8_t *)le_words;
    uint32_t rem = word_count * 4u;
    while (rem > 0u) {
        uint32_t chunk = 0u;
        uint8_t *dst = ps2cell_vif_spu_reserve_in(rem, &chunk);
        memcpy(dst, src, chunk);
        ps2cell_vif_spu_commit_in(chunk);
        src += chunk;
        rem -= chunk;
    }
}

void ps2cell_vif_spu_sync(void) {
    if (!g_spu_active || g_in_drain) return;
    /* Publish latest head and drain output ring until SPE 1 finishes every input word */
    __asm__ volatile("lwsync" ::: "memory");
    g_sh->in_head = g_local_in_head;
    uint64_t t_wait0 = 0ULL;
    while (g_sh->in_tail != g_local_in_head || g_sh->out_head != g_local_out_tail) {
        ps2cell_vif_spu_drain_available();
        if (g_sh->in_tail != g_local_in_head || g_sh->out_head != g_local_out_tail) {
            if (t_wait0 == 0ULL) t_wait0 = ps2cell_time_us();
            else if (ps2cell_time_us() - t_wait0 > 2000000ULL) {
                uint32_t ofs = g_local_out_tail & (PS2_VIF_OUT_RING_BYTES - 1u);
                const ps2_vif_out_hdr_t *h = (const ps2_vif_out_hdr_t *)(g_out_ring + ofs);
                ps2cell_log("ps2cell_vif_spu: SYNC STALL >2s in_head=%u in_tail=%u out_head=%u out_tail=%u xg=%u vu1=%llu busy=%llu mark=0x%x next_hdr=(%u,%u,%u,%u)\n",
                            g_local_in_head, g_sh->in_tail, g_sh->out_head, g_local_out_tail,
                            g_sh->xgkicks_done, (unsigned long long)g_sh->vu1_insns,
                            (unsigned long long)g_sh->spu_busy_ticks, g_sh->vif_mark,
                            h->type, h->size, h->param0, h->param1);
                t_wait0 = ps2cell_time_us();
                if (!ps2cell_poll_system()) break;
            }
        }
    }
}

void ps2cell_vif_spu_sync_gs_state(const ps2_gs_t *gs) {
    if (!g_spu_active || !gs) return;
    g_sh->gs_prmodecont  = gs->prmodecont;
    g_sh->gs_fog         = gs->fog;
    g_sh->gs_prim        = gs->prim;
    g_sh->gs_prmode      = gs->prmode;
    g_sh->gs_xyoffset[0] = gs->xyoffset[0];
    g_sh->gs_xyoffset[1] = gs->xyoffset[1];
    __asm__ volatile("lwsync" ::: "memory");
    g_sh->gs_sync_seq++;
}

uint32_t ps2cell_vif_spu_get_mark(void) {
    if (!g_spu_active) return 0u;
    if (!g_in_drain) {
        ps2cell_vif_spu_sync();
    }
    return g_ppu_vif_mark;
}

void ps2cell_vif_spu_set_mark(uint32_t mark) {
    g_ppu_vif_mark = mark & 0xFFFFu;
}

void ps2cell_vif_spu_get_stats(uint64_t *vu1_insns, uint32_t *xgkicks, uint64_t *spu_busy_us) {
    if (!g_spu_active) {
        if (vu1_insns)   *vu1_insns   = 0ULL;
        if (xgkicks)     *xgkicks     = 0u;
        if (spu_busy_us) *spu_busy_us = 0ULL;
        return;
    }
    if (vu1_insns)   *vu1_insns   = g_sh->vu1_insns;
    if (xgkicks)     *xgkicks     = g_sh->xgkicks_done;
    /* SPU decrementer runs at 79.8 MHz -> ticks / 80 ~= microseconds */
    if (spu_busy_us) *spu_busy_us = g_sh->spu_busy_ticks / 80ULL;
}

void ps2cell_vif_spu_get_prof_us(uint64_t *vu1_us, uint64_t *unp_us, uint64_t *xg_us, uint64_t *wait_us) {
    if (!g_spu_active) {
        if (vu1_us)  *vu1_us  = 0ULL;
        if (unp_us)  *unp_us  = 0ULL;
        if (xg_us)   *xg_us   = 0ULL;
        if (wait_us) *wait_us = 0ULL;
        return;
    }
    if (vu1_us)  *vu1_us  = g_sh->spu_vu1_ticks  / 80ULL;
    if (unp_us)  *unp_us  = g_sh->spu_unp_ticks  / 80ULL;
    if (xg_us)   *xg_us   = g_sh->spu_xg_ticks   / 80ULL;
    if (wait_us) *wait_us = g_sh->spu_wait_ticks / 80ULL;
}

#else /* Host PPC64 QEMU fallback: keep synchronous PPU path */

int      ps2cell_vif_spu_init(const void *spu_elf_image) { (void)spu_elf_image; return 0; }
void     ps2cell_vif_spu_shutdown(void) {}
int      ps2cell_vif_spu_active(void) { return 0; }
int      ps2cell_vif_spu_in_drain(void) { return 0; }
void     ps2cell_vif_spu_push_words(const void *le_words, uint32_t word_count) { (void)le_words; (void)word_count; }
void     ps2cell_vif_spu_push_rev_ref(uint32_t ee_off, uint32_t byte_len) { (void)ee_off; (void)byte_len; }
uint8_t *ps2cell_vif_spu_reserve_in(uint32_t bytes, uint32_t *out_contig) { (void)bytes; if (out_contig) *out_contig = 0u; return NULL; }
void     ps2cell_vif_spu_commit_in(uint32_t bytes) { (void)bytes; }
void     ps2cell_vif_spu_drain_available(void) {}
void     ps2cell_vif_spu_sync(void) {}
void     ps2cell_vif_spu_sync_gs_state(const ps2_gs_t *gs) { (void)gs; }
uint32_t ps2cell_vif_spu_get_mark(void) { return 0u; }
void     ps2cell_vif_spu_set_mark(uint32_t mark) { (void)mark; }
void     ps2cell_vif_spu_get_stats(uint64_t *vu1_insns, uint32_t *xgkicks, uint64_t *spu_busy_us) {
    if (vu1_insns) *vu1_insns = 0ULL;
    if (xgkicks) *xgkicks = 0u;
    if (spu_busy_us) *spu_busy_us = 0ULL;
}
void ps2cell_vif_spu_get_prof_us(uint64_t *vu1_us, uint64_t *unp_us, uint64_t *xg_us, uint64_t *wait_us) {
    if (vu1_us)  *vu1_us  = 0ULL;
    if (unp_us)  *unp_us  = 0ULL;
    if (xg_us)   *xg_us   = 0ULL;
    if (wait_us) *wait_us = 0ULL;
}

#endif
