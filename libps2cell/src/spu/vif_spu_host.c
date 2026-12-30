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
#include <ppu-lv2.h>
#include <sys/cond.h>
#include <sys/mutex.h>
#include <sys/spu.h>
#include <sys/thread.h>
#include <unistd.h>
#include "ps2cell/recomp.h"

extern int ps2cell_ee_cpu_owner_tid(void);
extern int ps2cell_intr_enabled(void);

extern const uint8_t vif_vu1_spu_elf[];

static ps2_vif_shared_t *g_sh       = NULL;
static uint8_t          *g_in_ring  = NULL;
static uint8_t          *g_out_ring = NULL;
static sysSpuImage       g_spu_img;
static sys_spu_group_t   g_spu_grp;
static sys_spu_thread_t  g_spu_thr;
static int               g_spu_active = 0;

static uint32_t          g_local_in_head  = 0u;
static volatile uint32_t g_local_out_tail = 0u;
static volatile uint32_t g_ppu_vif_mark   = 0u;
static __thread int      g_in_drain       = 0;

/* Dedicated 2nd PPE Hardware Thread (SMT1) RSX & GS Submission Worker:
 * Streams SPE 1's 8 MB output ring -> Lazy GS TRXDIR -> RSX draw commands in
 * parallel with PPE Thread 0 (SMT0) executing recompiled MIPS game logic! */
static sys_ppu_thread_t  g_rsx_worker_thr;
static sys_mutex_t       g_rsx_worker_lock;
static sys_cond_t        g_rsx_worker_cv;
static volatile int      g_rsx_worker_active   = 0;
static volatile int      g_rsx_worker_stop     = 0;
static volatile int      g_rsx_worker_busy     = 0;
static volatile int      g_rsx_worker_stage    = 0;
static volatile uint32_t g_rsx_worker_sleeping = 0u;

/* Lock-free SPSC deferred VIF1 IRQ queue (SMT1 producer -> EE-lock-holder consumer).
 * Eliminates 500-900/frame g_ee_cpu_lock + sysThreadYield() stalls between SMT1 RSX
 * draining and SMT0 DI()/EI() texture binding! Dekker sync with ps2cell_ee_cpu_release_all()
 * guarantees zero lost wakeups when SMT0 sleeps in WaitSema or sync. */
#define VIF1_IRQ_RING_SZ 512u
static uint16_t          g_pending_vif1_marks[VIF1_IRQ_RING_SZ];
volatile uint32_t        g_ps2cell_vif1_irq_head = 0u;
volatile uint32_t        g_ps2cell_vif1_irq_tail = 0u;

void ps2cell_vif_spu_drain_pending_irqs_locked(void) {
    if (__builtin_expect(g_ps2cell_vif1_irq_head == g_ps2cell_vif1_irq_tail, 1)) {
        return;
    }
    __asm__ volatile("lwsync" ::: "memory");
    int prev_drain = g_in_drain;
    g_in_drain = 1;
    while (g_ps2cell_vif1_irq_tail != g_ps2cell_vif1_irq_head) {
        uint16_t mark = g_pending_vif1_marks[g_ps2cell_vif1_irq_tail & (VIF1_IRQ_RING_SZ - 1u)];
        __asm__ volatile("lwsync" ::: "memory");
        g_ps2cell_vif1_irq_tail++;
        g_ppu_vif_mark = mark;
        ps2cell_intc_raise(INTC_VIF1);
    }
    g_in_drain = prev_drain;
}

static void vif_spu_drain_impl(int from_worker);

static inline void rsx_worker_wake(void) {
    if (__builtin_expect(g_rsx_worker_sleeping != 0u, 0)) {
        sysMutexLock(g_rsx_worker_lock, 0);
        sysCondSignal(g_rsx_worker_cv);
        sysMutexUnlock(g_rsx_worker_lock);
    }
}

static void rsx_worker_entry(void *arg) {
    (void)arg;
    uint32_t idle_spins = 0u;
    int low_prio = 0;
    while (!g_rsx_worker_stop) {
        if (g_sh && g_sh->out_head != g_local_out_tail) {
            if (low_prio) {
                __asm__ volatile("or 2,2,2" ::: "memory");
                low_prio = 0;
            }
            g_rsx_worker_busy = 1;
            __asm__ volatile("lwsync" ::: "memory");
            vif_spu_drain_impl(1);
            __asm__ volatile("lwsync" ::: "memory");
            g_rsx_worker_busy = 0;
            idle_spins = 0u;
            continue;
        }
        /* While SPE 1 has in-flight input, stay at Cell HMT_LOW (`or 1,1,1`) so SMT0
         * (recompiled EE code) keeps ~85-90% of PPE issue slots, and yield via usleep
         * quickly instead of burning 2048 spin iterations at HMT_MEDIUM! */
        if (g_sh && g_sh->in_tail != g_sh->in_head) {
            if (!low_prio) {
                __asm__ volatile("or 1,1,1" ::: "memory");
                low_prio = 1;
            }
            idle_spins++;
            if (idle_spins >= 64u) {
                usleep(100);
                idle_spins = 0u;
            }
            continue;
        }
        if (idle_spins < 64u) {
            if (!low_prio) {
                __asm__ volatile("or 1,1,1" ::: "memory");
                low_prio = 1;
            }
            idle_spins++;
            continue;
        }
        if (low_prio) {
            __asm__ volatile("or 2,2,2" ::: "memory");
            low_prio = 0;
        }
        /* Completely idle (FMV / loading / pause): sleep on condvar for 0.0% PPE overhead */
        sysMutexLock(g_rsx_worker_lock, 0);
        g_rsx_worker_sleeping = 1u;
        __asm__ volatile("lwsync" ::: "memory");
        while (!g_rsx_worker_stop && g_sh &&
               g_sh->out_head == g_local_out_tail &&
               g_sh->in_tail == g_sh->in_head) {
            sysCondWait(g_rsx_worker_cv, 0);
        }
        g_rsx_worker_sleeping = 0u;
        sysMutexUnlock(g_rsx_worker_lock);
        idle_spins = 0u;
    }
    if (low_prio) __asm__ volatile("or 2,2,2" ::: "memory");
    sysThreadExit(0);
}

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
    g_ps2cell_vif1_irq_head = 0u;
    g_ps2cell_vif1_irq_tail = 0u;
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
        /* Launch dedicated PPE SMT1 RSX submission worker (prio 1010: above loader tid=3
         * 1031 & main tid=1 1064 so SMT1 RSX draining is never starved during sync!) */
        sys_mutex_attr_t ma;
        sys_cond_attr_t  ca;
        sysMutexAttrInitialize(ma);
        sysCondAttrInitialize(ca);
        g_rsx_worker_stop     = 0;
        g_rsx_worker_busy     = 0;
        g_rsx_worker_stage    = 0;
        g_rsx_worker_sleeping = 0u;
        if (sysMutexCreate(&g_rsx_worker_lock, &ma) == 0 &&
            sysCondCreate(&g_rsx_worker_cv, g_rsx_worker_lock, &ca) == 0 &&
            sysThreadCreate(&g_rsx_worker_thr, rsx_worker_entry, NULL, 1010, 262144,
                            THREAD_JOINABLE, (char *)"ps2_rsx_smt1") == 0)
        {
            g_rsx_worker_active = 1;
        }
        ps2cell_log("ps2cell_vif_spu: SPE 1 async VIF1+VU1+XGKICK active (in=%u KB, out=%u KB, smt1_rsx=%d, sh=%p)\n",
                    PS2_VIF_IN_RING_BYTES / 1024u, PS2_VIF_OUT_RING_BYTES / 1024u,
                    g_rsx_worker_active, (void *)g_sh);
        return 0;
    }

    sysSpuImageClose(&g_spu_img);
    ps2cell_vif_spu_shutdown();
    return -1;
}

void ps2cell_vif_spu_shutdown(void) {
    if (g_rsx_worker_active) {
        g_rsx_worker_stop = 1;
        __asm__ volatile("sync" ::: "memory");
        sysMutexLock(g_rsx_worker_lock, 0);
        sysCondBroadcast(g_rsx_worker_cv);
        sysMutexUnlock(g_rsx_worker_lock);
        u64 wret = 0;
        sysThreadJoin(g_rsx_worker_thr, &wret);
        sysCondDestroy(g_rsx_worker_cv);
        sysMutexDestroy(g_rsx_worker_lock);
        g_rsx_worker_active = 0;
    }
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

static void vif_spu_drain_impl(int from_worker) {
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
                if (from_worker) g_rsx_worker_stage = 1;
                if (gs && h->param0 > 0u) {
                    ps2_gs_feed_gif(gs, payload, h->param0);
                }
                break;
            case PS2_VIF_OUT_DRAW_VERTS:
                if (from_worker) g_rsx_worker_stage = 2;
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
                /* Commit prior draws and advance out_tail BEFORE queueing the guest INTC_VIF1
                 * handler. On SMT1, queue lock-free so SMT1 never blocks on g_ee_cpu_lock while
                 * SMT0 is actively running! If SMT0 is asleep (owner==0) or queue is nearly full,
                 * acquire g_ee_cpu_lock immediately to guarantee zero lost wakeups. */
                if (gs && gs->batch_count > 0u) {
                    ps2_gs_flush_batch(gs);
                }
                g_ppu_vif_mark = h->param0 & 0xFFFFu;
                tail += rec_sz;
                g_local_out_tail = tail;
                __asm__ volatile("lwsync" ::: "memory");
                g_sh->out_tail = tail;
                if (from_worker) {
                    if ((uint32_t)(g_ps2cell_vif1_irq_head - g_ps2cell_vif1_irq_tail) >= (VIF1_IRQ_RING_SZ - 2u)) {
                        g_rsx_worker_stage = 3;
                        ps2cell_ee_cpu_acquire();
                        g_rsx_worker_stage = 4;
                        ps2cell_vif_spu_drain_pending_irqs_locked();
                        ps2cell_ee_cpu_release();
                        g_rsx_worker_stage = 5;
                    }
                    g_pending_vif1_marks[g_ps2cell_vif1_irq_head & (VIF1_IRQ_RING_SZ - 1u)] =
                        (uint16_t)(h->param0 & 0xFFFFu);
                    __asm__ volatile("lwsync" ::: "memory");
                    g_ps2cell_vif1_irq_head++;
                    __asm__ volatile("sync" ::: "memory");
                    if (ps2cell_ee_cpu_owner_tid() == 0) {
                        g_rsx_worker_stage = 3;
                        ps2cell_ee_cpu_acquire();
                        g_rsx_worker_stage = 4;
                        ps2cell_vif_spu_drain_pending_irqs_locked();
                        ps2cell_ee_cpu_release();
                        g_rsx_worker_stage = 5;
                    }
                } else {
                    g_in_drain = 1;
                    ps2cell_intc_raise(INTC_VIF1);
                    g_in_drain = 0;
                }
                head = g_sh->out_head;
                __asm__ volatile("lwsync" ::: "memory");
                continue;
            case PS2_VIF_OUT_WRAP:
            default:
                break;
        }
        tail += rec_sz;
        /* Publish progress periodically on worker so SPE 1 never stalls on a full output ring */
        if (from_worker && (uint32_t)(tail - g_local_out_tail) >= 65536u) {
            g_local_out_tail = tail;
            __asm__ volatile("lwsync" ::: "memory");
            g_sh->out_tail = tail;
        }
    }

    if (tail != g_local_out_tail) {
        g_local_out_tail = tail;
        __asm__ volatile("lwsync" ::: "memory");
        g_sh->out_tail = tail;
    }
}

void ps2cell_vif_spu_drain_available(void) {
    if (g_rsx_worker_active) {
        rsx_worker_wake();
        return;
    }
    vif_spu_drain_impl(0);
}

static void vif_spu_wait_in_space(uint32_t need) {
    const uint32_t isize = PS2_VIF_IN_RING_BYTES;
    if ((g_local_in_head + need - g_sh->in_tail) <= (isize - 128u)) return;
    int ee_d = g_rsx_worker_active ? ps2cell_ee_cpu_release_all() : 0;
    uint64_t t_wait0 = 0ULL;
    while ((g_local_in_head + need - g_sh->in_tail) > (isize - 128u)) {
        ps2cell_vif_spu_drain_available();
        if (g_rsx_worker_active) {
            __asm__ volatile("or 1,1,1" ::: "memory");
            __asm__ volatile("or 2,2,2" ::: "memory");
        }
        if (t_wait0 == 0ULL) t_wait0 = ps2cell_time_us();
        else if (ps2cell_time_us() - t_wait0 > 2000000ULL) {
            ps2cell_log("ps2cell_vif_spu: RESERVE_IN STALL >2s in_head=%u in_tail=%u out_head=%u out_tail=%u xg=%u vu1=%llu busy=%llu mark=0x%x\n",
                        g_local_in_head, g_sh->in_tail, g_sh->out_head, (unsigned)g_local_out_tail,
                        g_sh->xgkicks_done, (unsigned long long)g_sh->vu1_insns,
                        (unsigned long long)g_sh->spu_busy_ticks, g_sh->vif_mark);
            t_wait0 = ps2cell_time_us();
            if (!ps2cell_poll_system()) break;
        }
    }
    if (ee_d > 0) ps2cell_ee_cpu_reacquire(ee_d);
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

void ps2cell_vif_spu_commit_in_deferred(uint32_t bytes) {
    if (!g_spu_active || bytes == 0u) return;
    uint32_t rec_sz = g_pending_in_rec_sz ? g_pending_in_rec_sz : (16u + ((bytes + 15u) & ~15u));
    g_pending_in_rec_sz = 0u;
    g_local_in_head += rec_sz;
}

void ps2cell_vif_spu_flush_in(void) {
    if (!g_spu_active) return;
    if (g_sh->in_head == g_local_in_head) return;
    __asm__ volatile("lwsync" ::: "memory");
    g_sh->in_head = g_local_in_head;
    if (g_rsx_worker_active) {
        rsx_worker_wake();
    } else if ((g_sh->out_head - g_local_out_tail) >= (PS2_VIF_OUT_RING_BYTES >> 2)) {
        ps2cell_vif_spu_drain_available();
    }
}

void ps2cell_vif_spu_commit_in(uint32_t bytes) {
    ps2cell_vif_spu_commit_in_deferred(bytes);
    ps2cell_vif_spu_flush_in();
}

void ps2cell_vif_spu_push_rev_ref_deferred(uint32_t ee_off, uint32_t byte_len) {
    if (!g_spu_active || byte_len == 0u) return;
    uint32_t ofs = vif_spu_prepare_in_rec(16u);
    ps2_vif_in_hdr_t *h = (ps2_vif_in_hdr_t *)(g_in_ring + ofs);
    h->type   = PS2_VIF_IN_REV_REF;
    h->size   = 16u;
    h->param0 = ee_off;
    h->param1 = byte_len;
    g_local_in_head += 16u;
}

void ps2cell_vif_spu_push_rev_ref(uint32_t ee_off, uint32_t byte_len) {
    ps2cell_vif_spu_push_rev_ref_deferred(ee_off, byte_len);
    ps2cell_vif_spu_flush_in();
}

void ps2cell_vif_spu_push_words_deferred(const void *le_words, uint32_t word_count) {
    if (!g_spu_active || !le_words || word_count == 0u) return;
    const uint8_t *src = (const uint8_t *)le_words;
    uint32_t rem = word_count * 4u;
    while (rem > 0u) {
        uint32_t chunk = 0u;
        uint8_t *dst = ps2cell_vif_spu_reserve_in(rem, &chunk);
        memcpy(dst, src, chunk);
        ps2cell_vif_spu_commit_in_deferred(chunk);
        src += chunk;
        rem -= chunk;
    }
}

void ps2cell_vif_spu_push_words(const void *le_words, uint32_t word_count) {
    ps2cell_vif_spu_push_words_deferred(le_words, word_count);
    ps2cell_vif_spu_flush_in();
}

void ps2cell_vif_spu_sync(void) {
    if (!g_spu_active || g_in_drain) return;
    /* Publish latest head and wait until SPE 1 AND SMT1 RSX worker finish every record */
    __asm__ volatile("lwsync" ::: "memory");
    g_sh->in_head = g_local_in_head;
    if (g_rsx_worker_active) {
        if (g_sh->in_tail == g_local_in_head && g_sh->out_head == g_local_out_tail && !g_rsx_worker_busy) {
            __asm__ volatile("lwsync" ::: "memory");
            ps2cell_vif_spu_drain_pending_irqs_locked();
            return;
        }
        rsx_worker_wake();
        /* Release EE single-core lock while waiting so SMT1 worker can service any
         * PS2_VIF_OUT_IRQ guest handler without deadlocking! */
        int ee_d = ps2cell_ee_cpu_release_all();
        uint64_t t_wait0 = 0ULL;
        uint32_t spins = 0u;
        while (g_sh->in_tail != g_local_in_head || g_sh->out_head != g_local_out_tail || g_rsx_worker_busy) {
            rsx_worker_wake();
            if (++spins < 128u) {
                __asm__ volatile("or 1,1,1" ::: "memory");
                __asm__ volatile("or 2,2,2" ::: "memory");
            } else {
                usleep(20);
                spins = 0u;
            }
            if (t_wait0 == 0ULL) t_wait0 = ps2cell_time_us();
            else if (ps2cell_time_us() - t_wait0 > 2000000ULL) {
                uint32_t ofs = g_local_out_tail & (PS2_VIF_OUT_RING_BYTES - 1u);
                const ps2_vif_out_hdr_t *h = (const ps2_vif_out_hdr_t *)(g_out_ring + ofs);
                ps2cell_log("ps2cell_vif_spu: SYNC(SMT1) STALL >2s in=%u/%u out=%u/%u busy=%d stg=%d ee_own=%d intr=%d xg=%u vu1=%llu mark=0x%x next=(%u,%u,%u,%u)\n",
                            g_local_in_head, g_sh->in_tail, g_sh->out_head, (unsigned)g_local_out_tail,
                            g_rsx_worker_busy, g_rsx_worker_stage, ps2cell_ee_cpu_owner_tid(), ps2cell_intr_enabled(),
                            g_sh->xgkicks_done, (unsigned long long)g_sh->vu1_insns,
                            g_sh->vif_mark, h->type, h->size, h->param0, h->param1);
                t_wait0 = ps2cell_time_us();
                if (!ps2cell_poll_system()) break;
            }
        }
        __asm__ volatile("lwsync" ::: "memory");
        ps2cell_ee_cpu_reacquire(ee_d);
        ps2cell_vif_spu_drain_pending_irqs_locked();
        return;
    }
    uint64_t t_wait0 = 0ULL;
    while (g_sh->in_tail != g_local_in_head || g_sh->out_head != g_local_out_tail) {
        ps2cell_vif_spu_drain_available();
        if (g_sh->in_tail != g_local_in_head || g_sh->out_head != g_local_out_tail) {
            if (t_wait0 == 0ULL) t_wait0 = ps2cell_time_us();
            else if (ps2cell_time_us() - t_wait0 > 2000000ULL) {
                uint32_t ofs = g_local_out_tail & (PS2_VIF_OUT_RING_BYTES - 1u);
                const ps2_vif_out_hdr_t *h = (const ps2_vif_out_hdr_t *)(g_out_ring + ofs);
                ps2cell_log("ps2cell_vif_spu: SYNC STALL >2s in_head=%u in_tail=%u out_head=%u out_tail=%u xg=%u vu1=%llu busy=%llu mark=0x%x next_hdr=(%u,%u,%u,%u)\n",
                            g_local_in_head, g_sh->in_tail, g_sh->out_head, (unsigned)g_local_out_tail,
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

volatile uint32_t g_ps2cell_vif1_irq_head = 0u;
volatile uint32_t g_ps2cell_vif1_irq_tail = 0u;
void     ps2cell_vif_spu_drain_pending_irqs_locked(void) {}

int      ps2cell_vif_spu_init(const void *spu_elf_image) { (void)spu_elf_image; return 0; }
void     ps2cell_vif_spu_shutdown(void) {}
int      ps2cell_vif_spu_active(void) { return 0; }
int      ps2cell_vif_spu_in_drain(void) { return 0; }
void     ps2cell_vif_spu_push_words(const void *le_words, uint32_t word_count) { (void)le_words; (void)word_count; }
void     ps2cell_vif_spu_push_rev_ref(uint32_t ee_off, uint32_t byte_len) { (void)ee_off; (void)byte_len; }
uint8_t *ps2cell_vif_spu_reserve_in(uint32_t bytes, uint32_t *out_contig) { (void)bytes; if (out_contig) *out_contig = 0u; return NULL; }
void     ps2cell_vif_spu_commit_in(uint32_t bytes) { (void)bytes; }
void     ps2cell_vif_spu_commit_in_deferred(uint32_t bytes) { (void)bytes; }
void     ps2cell_vif_spu_push_rev_ref_deferred(uint32_t ee_off, uint32_t byte_len) { (void)ee_off; (void)byte_len; }
void     ps2cell_vif_spu_push_words_deferred(const void *le_words, uint32_t word_count) { (void)le_words; (void)word_count; }
void     ps2cell_vif_spu_flush_in(void) {}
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
