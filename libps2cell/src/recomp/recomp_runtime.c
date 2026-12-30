/* libps2cell Tier 1B — Static Recompilation Dispatch, ELF Loader, EE BIOS
 * Syscall Dispatcher, Generic Address Hooks, and Real-PS3 Register/Memory
 * Microbenchmark (comparing ctx-> vs C-locals vs byte-reversed EE RAM). */

#define PS2CELL_RECOMP_RUNTIME_IMPL 1
#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "sce/eekernel.h"
#include "sce/sif.h"

#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#if defined(PS2CELL_PS3)
#include <sys/thread.h>
#endif
#if defined(__ALTIVEC__)
#include <altivec.h>
#undef vector
#undef pixel
#undef bool
#endif
extern void ps2cell_isr_lock(void);
extern void ps2cell_isr_unlock(void);
extern void ps2cell_isr_enter(void);
extern void ps2cell_isr_exit(void);
static inline void isr_lock(void)   { ps2cell_isr_lock(); }
static inline void isr_unlock(void) { ps2cell_isr_unlock(); }

#define MAX_GUEST_THREADS  64
#define MAX_GUEST_INTCS    32
#define MAX_GUEST_ALARMS   32

typedef struct {
    int      used;
    int      tid;
    uint32_t func;
    uint32_t stack;
    uint32_t stack_size;
    uint32_t gp;
    uint32_t start_arg;
} guest_thread_t;

typedef struct {
    int      used;
    int      cause;
    int      hid;
    uint32_t func;
    uint32_t arg;
} guest_intc_t;

typedef struct {
    int      used;
    int      aid;
    uint32_t func;
    uint32_t arg;
} guest_alarm_t;

static guest_thread_t g_guest_threads[MAX_GUEST_THREADS];
static guest_intc_t   g_guest_intcs[MAX_GUEST_INTCS];
static guest_intc_t   g_guest_dmacs[MAX_GUEST_INTCS];
static guest_alarm_t  g_guest_alarms[MAX_GUEST_ALARMS];
static uint32_t       g_main_gp = 0x004AD500u;

static inline uint8_t *recomp_mem_ptr(void) {
    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif
    return mem;
}

static void guest_thread_trampoline(void *p) {
    guest_thread_t *gt = (guest_thread_t *)p;
    if (!gt || !gt->func) return;
    uint8_t *mem = recomp_mem_ptr();
    ps2_cpu_t tctx;
    uint32_t sp_top = (gt->stack + gt->stack_size - 16u) & ~15u;
    if (sp_top < 0x00100000u || sp_top >= ps2cell_ee_ram_size()) {
        sp_top = 0x01FC0000u - (uint32_t)(gt->tid * 0x4000);
    }
    ps2cell_recomp_cpu_reset(&tctx, gt->func, sp_top, gt->gp ? gt->gp : g_main_gp);
    tctx.r[4] = (uint64_t)gt->start_arg;
    ps2cell_ee_cpu_acquire();
    ps2cell_recomp_call(&tctx, mem, gt->func);
    ps2cell_ee_cpu_release();
}

static int guest_intc_trampoline(int cause, void *arg, void *addr) {
    (void)addr;
    guest_intc_t *slot = (guest_intc_t *)arg;
    if (!slot || !slot->used || !slot->func) return 0;
    isr_lock();
    uint8_t *mem = recomp_mem_ptr();
    /* Reuse a 4-deep pre-initialized ISR ps2_cpu_t pool under isr_lock() to eliminate
     * 1,536-byte memset() per INTC_VIF1 while remaining 100% re-entrancy-safe. */
    static ps2_cpu_t s_ictx_pool[4];
    static uint8_t   s_ictx_inited[4];
    static uint32_t  s_ictx_depth = 0u;
    uint32_t d = s_ictx_depth;
    ps2_cpu_t stack_ctx;
    ps2_cpu_t *ictx;
    uint32_t sp = 0x01FE8000u - d * 0x1000u;
    if (__builtin_expect(d < 4u, 1)) {
        ictx = &s_ictx_pool[d];
        s_ictx_depth = d + 1u;
        if (__builtin_expect(!s_ictx_inited[d], 0)) {
            ps2cell_recomp_cpu_reset(ictx, slot->func, sp, g_main_gp);
            s_ictx_inited[d] = 1u;
        } else {
            ictx->pc          = slot->func;
            ictx->r[28]       = (uint64_t)g_main_gp;
            ictx->r[29]       = sp;
            ictx->r[31]       = 0u;
            ictx->cop0_status = 0x00010001u;
            ictx->halt        = 0u;
            ictx->vf[0].f[3]  = 1.0f;
        }
    } else {
        ictx = &stack_ctx;
        ps2cell_recomp_cpu_reset(ictx, slot->func, 0x01FE4000u, g_main_gp);
    }
    ictx->r[4] = (uint64_t)(uint32_t)cause;
    ictx->r[5] = (uint64_t)slot->arg;
    ps2cell_recomp_call(ictx, mem, slot->func);
    int r = (int)(int32_t)ictx->r[2];
    if (__builtin_expect(d < 4u, 1)) {
        s_ictx_depth = d;
    }
    isr_unlock();
    return r;
}

static int guest_dmac_trampoline(int ch, void *arg, void *addr) {
    (void)addr;
    static __thread uint32_t tls_dmac_depth = 0u;
    guest_intc_t *slot = (guest_intc_t *)arg;
    if (!slot || !slot->used || !slot->func || tls_dmac_depth >= 4u) return 0;
    uint32_t sp = 0x01FD8000u - tls_dmac_depth * 0x2000u;
    tls_dmac_depth++;
    ps2cell_isr_enter();
    uint8_t *mem = recomp_mem_ptr();
    ps2_cpu_t dctx;
    ps2cell_recomp_cpu_reset(&dctx, slot->func, sp, g_main_gp);
    dctx.r[4] = (uint64_t)(uint32_t)ch;
    dctx.r[5] = (uint64_t)slot->arg;
    ps2cell_recomp_call(&dctx, mem, slot->func);
    int r = (int)(int32_t)dctx.r[2];
    ps2cell_isr_exit();
    tls_dmac_depth--;
    return r;
}

static void guest_alarm_trampoline(int aid, uint16_t time_ticks, void *arg) {
    guest_alarm_t *slot = (guest_alarm_t *)arg;
    if (!slot || !slot->used || !slot->func) return;
    uint32_t fn = slot->func;
    uint32_t uarg = slot->arg;
    slot->used = 0;
    isr_lock();
    uint8_t *mem = recomp_mem_ptr();
    ps2_cpu_t actx;
    ps2cell_recomp_cpu_reset(&actx, fn, 0x01FE0000u, g_main_gp);
    actx.r[4] = (uint64_t)(uint32_t)aid;
    actx.r[5] = (uint64_t)time_ticks;
    actx.r[6] = (uint64_t)uarg;
    ps2cell_recomp_call(&actx, mem, fn);
    isr_unlock();
}

ps2_recomp_fast_fn_t *g_ps2_recomp_table = NULL;
uint32_t              g_ps2_recomp_base  = 0;
uint32_t              g_ps2_recomp_slots = 0;

/* Legacy (ctx, mem) hook/fn trampolines (supports up to 64 registered legacy hooks) */
#define MAX_LEGACY_HOOKS 64
static ps2_recomp_fn_t g_legacy_hooks[MAX_LEGACY_HOOKS];
static uint32_t        g_legacy_hook_pcs[MAX_LEGACY_HOOKS];
static uint32_t        g_legacy_hook_cnt = 0u;

#define DEFINE_LEGACY_TRAMP(N) \
    static uint64_t legacy_hook_tramp_##N(ps2_cpu_t *ctx, uint8_t *mem, \
                                          uint64_t a0, uint64_t a1, uint64_t a2, \
                                          uint64_t a3, uint64_t sp) { \
        ctx->r[4] = a0; ctx->r[5] = a1; ctx->r[6] = a2; ctx->r[7] = a3; ctx->r[29] = sp; \
        if (g_legacy_hooks[N]) g_legacy_hooks[N](ctx, mem); \
        return ctx->r[2]; \
    }

#define DEFINE_LEGACY_TRAMP_8(a,b,c,d,e,f,g,h) \
    DEFINE_LEGACY_TRAMP(a) DEFINE_LEGACY_TRAMP(b) DEFINE_LEGACY_TRAMP(c) DEFINE_LEGACY_TRAMP(d) \
    DEFINE_LEGACY_TRAMP(e) DEFINE_LEGACY_TRAMP(f) DEFINE_LEGACY_TRAMP(g) DEFINE_LEGACY_TRAMP(h)

DEFINE_LEGACY_TRAMP_8(0,1,2,3,4,5,6,7)
DEFINE_LEGACY_TRAMP_8(8,9,10,11,12,13,14,15)
DEFINE_LEGACY_TRAMP_8(16,17,18,19,20,21,22,23)
DEFINE_LEGACY_TRAMP_8(24,25,26,27,28,29,30,31)
DEFINE_LEGACY_TRAMP_8(32,33,34,35,36,37,38,39)
DEFINE_LEGACY_TRAMP_8(40,41,42,43,44,45,46,47)
DEFINE_LEGACY_TRAMP_8(48,49,50,51,52,53,54,55)
DEFINE_LEGACY_TRAMP_8(56,57,58,59,60,61,62,63)

static ps2_recomp_fast_fn_t const g_legacy_tramps[MAX_LEGACY_HOOKS] = {
    legacy_hook_tramp_0,  legacy_hook_tramp_1,  legacy_hook_tramp_2,  legacy_hook_tramp_3,
    legacy_hook_tramp_4,  legacy_hook_tramp_5,  legacy_hook_tramp_6,  legacy_hook_tramp_7,
    legacy_hook_tramp_8,  legacy_hook_tramp_9,  legacy_hook_tramp_10, legacy_hook_tramp_11,
    legacy_hook_tramp_12, legacy_hook_tramp_13, legacy_hook_tramp_14, legacy_hook_tramp_15,
    legacy_hook_tramp_16, legacy_hook_tramp_17, legacy_hook_tramp_18, legacy_hook_tramp_19,
    legacy_hook_tramp_20, legacy_hook_tramp_21, legacy_hook_tramp_22, legacy_hook_tramp_23,
    legacy_hook_tramp_24, legacy_hook_tramp_25, legacy_hook_tramp_26, legacy_hook_tramp_27,
    legacy_hook_tramp_28, legacy_hook_tramp_29, legacy_hook_tramp_30, legacy_hook_tramp_31,
    legacy_hook_tramp_32, legacy_hook_tramp_33, legacy_hook_tramp_34, legacy_hook_tramp_35,
    legacy_hook_tramp_36, legacy_hook_tramp_37, legacy_hook_tramp_38, legacy_hook_tramp_39,
    legacy_hook_tramp_40, legacy_hook_tramp_41, legacy_hook_tramp_42, legacy_hook_tramp_43,
    legacy_hook_tramp_44, legacy_hook_tramp_45, legacy_hook_tramp_46, legacy_hook_tramp_47,
    legacy_hook_tramp_48, legacy_hook_tramp_49, legacy_hook_tramp_50, legacy_hook_tramp_51,
    legacy_hook_tramp_52, legacy_hook_tramp_53, legacy_hook_tramp_54, legacy_hook_tramp_55,
    legacy_hook_tramp_56, legacy_hook_tramp_57, legacy_hook_tramp_58, legacy_hook_tramp_59,
    legacy_hook_tramp_60, legacy_hook_tramp_61, legacy_hook_tramp_62, legacy_hook_tramp_63
};

static ps2_recomp_fast_fn_t alloc_legacy_tramp(uint32_t guest_pc, ps2_recomp_fn_t fn) {
    if (!fn) return NULL;
    for (uint32_t i = 0u; i < g_legacy_hook_cnt; ++i) {
        if (g_legacy_hook_pcs[i] == guest_pc) {
            g_legacy_hooks[i] = fn;
            return g_legacy_tramps[i];
        }
    }
    if (g_legacy_hook_cnt >= MAX_LEGACY_HOOKS) return NULL;
    uint32_t s = g_legacy_hook_cnt++;
    g_legacy_hook_pcs[s] = guest_pc;
    g_legacy_hooks[s]    = fn;
    return g_legacy_tramps[s];
}

/* Track which slots have an installed native hook so bulk registration won't clobber them. */
static uint8_t  *g_hook_flags = NULL;
static uint32_t  g_sif_regs[32];
static uint32_t  g_heap_end   = 0x01F00000u;

int ps2cell_recomp_init(uint32_t text_base, uint32_t text_size) {
    ps2cell_recomp_shutdown();
    if (text_size == 0u || (text_base & 3u) != 0u) return -1;

    uint32_t slots = (text_size + 3u) >> 2;
    g_ps2_recomp_table = (ps2_recomp_fast_fn_t *)calloc(slots, sizeof(ps2_recomp_fast_fn_t));
    g_hook_flags       = (uint8_t *)calloc(slots, sizeof(uint8_t));
    if (!g_ps2_recomp_table || !g_hook_flags) {
        ps2cell_recomp_shutdown();
        return -1;
    }
    g_ps2_recomp_base  = text_base;
    g_ps2_recomp_slots = slots;
    g_legacy_hook_cnt  = 0u;
    memset(g_legacy_hooks, 0, sizeof(g_legacy_hooks));
    memset(g_legacy_hook_pcs, 0, sizeof(g_legacy_hook_pcs));
    memset(g_sif_regs, 0, sizeof(g_sif_regs));
    memset(g_guest_threads, 0, sizeof(g_guest_threads));
    memset(g_guest_intcs, 0, sizeof(g_guest_intcs));
    memset(g_guest_dmacs, 0, sizeof(g_guest_dmacs));
    memset(g_guest_alarms, 0, sizeof(g_guest_alarms));
    g_sif_regs[4] = 0x00060000u; /* SIF_REG_SMFLAG: IOP ready */
    ps2cell_mmio_reset();
    ps2cell_hle_sif_init();
    return 0;
}

void ps2cell_recomp_shutdown(void) {
    free(g_ps2_recomp_table);
    free(g_hook_flags);
    g_ps2_recomp_table = NULL;
    g_hook_flags       = NULL;
    g_ps2_recomp_base  = 0;
    g_ps2_recomp_slots = 0;
}

void ps2cell_recomp_cpu_reset(ps2_cpu_t *ctx, uint32_t entry_pc, uint32_t sp, uint32_t gp) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->pc          = entry_pc;
    ctx->r[28]       = (uint64_t)gp;
    ctx->r[29]       = (uint64_t)sp;
    ctx->r[31]       = 0u; /* RA=0 halts on top-level return */
    ctx->cop0_status = 0x00010001u; /* EIE + IE enabled */
    ctx->vf[0].f[3]  = 1.0f; /* VF00 = {0,0,0,1} */
    ctx->vu0_r       = 0x3F800000u;
    ctx->vu0_q       = 1.0f;
}

/* Clean-room statistical guest-PC profiler & slow-path telemetry */
volatile uint32_t g_prof_main_state = PS2_PROF_STATE_CODE;
uint64_t          g_prof_vif_sync_us = 0ULL;
static uint32_t   g_prof_slow_rd_ram  = 0u;
static uint32_t   g_prof_slow_rd_mmio = 0u;
static uint32_t   g_prof_slow_rd_spr  = 0u;
static uint32_t   g_prof_slow_wr_ram  = 0u;
static uint32_t   g_prof_slow_wr_mmio = 0u;
static uint32_t   g_prof_slow_wr_spr  = 0u;
static uint32_t   g_prof_sys_cnt      = 0u;

/* Out-of-line slow-path memory accessors for Scratchpad (0x7000xxxx), MMIO (0x10-0x12),
 * and rare uncached RAM reads (0x30xxxxxx).
 * Cell PPU Hot Architecture: Scratchpad is ~96% of all slow-path calls (150k-220k/frame),
 * so every ps2_ee_*_slow checks Scratchpad FIRST as a TRUE ZERO-STACK-FRAME LEAF accessing
 * g_ps2cell_scratchpad directly (zero nested bl, zero write-through counter LHS stalls!),
 * delegating rare MMIO/RAM accesses to static __attribute__((noinline, cold)) helpers! */

static __attribute__((noinline, cold)) uint8_t ps2_ee_rd8_other(const uint8_t *mem, uint32_t a) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_rd_mmio++; return (uint8_t)(ps2cell_mmio_rd32(a & ~3u) >> ((a & 3u) * 8u)); }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_rd_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd8(mem, off);
#else
        return mem[off];
#endif
    }
    return 0;
}

static __attribute__((noinline, cold)) uint16_t ps2_ee_rd16_other(const uint8_t *mem, uint32_t a) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_rd_mmio++; return (uint16_t)(ps2cell_mmio_rd32(a & ~3u) >> ((a & 2u) * 8u)); }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_rd_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd16(mem, off);
#else
        return ps2_raw_rd16_le(mem + off);
#endif
    }
    return 0;
}

static __attribute__((noinline, cold)) uint32_t ps2_ee_rd32_other(const uint8_t *mem, uint32_t a) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_rd_mmio++; return ps2cell_mmio_rd32(a); }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_rd_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd32(mem, off);
#else
        return ps2_raw_rd32_le(mem + off);
#endif
    }
    return 0;
}

static __attribute__((noinline, cold)) uint64_t ps2_ee_rd64_other(const uint8_t *mem, uint32_t a) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_rd_mmio++; return ps2cell_mmio_rd64(a); }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_rd_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd64(mem, off);
#else
        return ps2_raw_rd64_le(mem + off);
#endif
    }
    return 0;
}

static __attribute__((noinline, cold)) float ps2_ee_rdf32_other(const uint8_t *mem, uint32_t a) {
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_rd_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rdf32(mem, off);
#else
        uint32_t bits = ps2_raw_rd32_le(mem + off);
        float f; memcpy(&f, &bits, 4); return f;
#endif
    }
    uint32_t bits = ps2_ee_rd32_other(mem, a);
    float f; memcpy(&f, &bits, 4); return f;
}

static __attribute__((noinline, cold)) void ps2_ee_wr8_other(uint8_t *mem, uint32_t a, uint8_t v) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_wr_mmio++; ps2cell_mmio_wr32(a & ~3u, (uint32_t)v); return; }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_wr_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr8(mem, off, v);
#else
        mem[off] = v;
#endif
    }
}

static __attribute__((noinline, cold)) void ps2_ee_wr16_other(uint8_t *mem, uint32_t a, uint16_t v) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_wr_mmio++; ps2cell_mmio_wr32(a & ~3u, (uint32_t)v); return; }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_wr_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr16(mem, off, v);
#else
        ps2_raw_wr16_le(mem + off, v);
#endif
    }
}

static __attribute__((noinline, cold)) void ps2_ee_wr32_other(uint8_t *mem, uint32_t a, uint32_t v) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_wr_mmio++; ps2cell_mmio_wr32(a, v); return; }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_wr_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr32(mem, off, v);
#else
        ps2_raw_wr32_le(mem + off, v);
#endif
    }
}

static __attribute__((noinline, cold)) void ps2_ee_wr64_other(uint8_t *mem, uint32_t a, uint64_t v) {
    if (ps2_addr_is_mmio(a)) { g_prof_slow_wr_mmio++; ps2cell_mmio_wr64(a, v); return; }
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_wr_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr64(mem, off, v);
#else
        ps2_raw_wr64_le(mem + off, v);
#endif
    }
}

static __attribute__((noinline, cold)) void ps2_ee_wrf32_other(uint8_t *mem, uint32_t a, float v) {
    if (ps2_addr_is_ram(a)) {
        g_prof_slow_wr_ram++;
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wrf32(mem, off, v);
#else
        uint32_t bits; memcpy(&bits, &v, 4);
        ps2_raw_wr32_le(mem + off, bits);
#endif
        return;
    }
    uint32_t bits; memcpy(&bits, &v, 4);
    ps2_ee_wr32_other(mem, a, bits);
}

static __attribute__((noinline, cold)) void ps2_ee_wr128_other(uint8_t *mem, uint32_t qa, uint64_t lo, uint64_t hi) {
    if (ps2_addr_is_mmio(qa)) {
        g_prof_slow_wr_mmio++;
        ps2cell_mmio_wr128(qa, lo, hi);
        return;
    }
    ps2_ee_wr64_other(mem, qa, lo);
    ps2_ee_wr64_other(mem, qa + 8u, hi);
}

uint8_t ps2_ee_rd8_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        return g_ps2cell_scratchpad[a & 0x3FFFu];
    }
    return ps2_ee_rd8_other(mem, a);
}

uint16_t ps2_ee_rd16_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        return ps2_raw_rd16_le(g_ps2cell_scratchpad + (a & 0x3FFFu));
    }
    return ps2_ee_rd16_other(mem, a);
}

uint32_t ps2_ee_rd32_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        return ps2_raw_rd32_le(g_ps2cell_scratchpad + (a & 0x3FFFu));
    }
    return ps2_ee_rd32_other(mem, a);
}

uint64_t ps2_ee_rd64_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        return ps2_raw_rd64_le(g_ps2cell_scratchpad + (a & 0x3FFFu));
    }
    return ps2_ee_rd64_other(mem, a);
}

float ps2_ee_rdf32_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        uint32_t bits = ps2_raw_rd32_le(g_ps2cell_scratchpad + (a & 0x3FFFu));
        float f; memcpy(&f, &bits, 4); return f;
    }
    return ps2_ee_rdf32_other(mem, a);
}

void ps2_ee_rd128_slow(const uint8_t *mem, uint32_t qa, uint64_t *lo, uint64_t *hi) {
    if (__builtin_expect(ps2_addr_is_spr(qa), 1)) {
        const uint8_t *p = g_ps2cell_scratchpad + (qa & 0x3FF0u);
        *lo = ps2_raw_rd64_le(p);
        *hi = ps2_raw_rd64_le(p + 8u);
        return;
    }
    *lo = ps2_ee_rd64_other(mem, qa);
    *hi = ps2_ee_rd64_other(mem, qa + 8u);
}

void ps2_ee_wr8_slow(uint8_t *mem, uint32_t a, uint8_t v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        g_ps2cell_scratchpad[a & 0x3FFFu] = v;
        return;
    }
    ps2_ee_wr8_other(mem, a, v);
}

void ps2_ee_wr16_slow(uint8_t *mem, uint32_t a, uint16_t v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        ps2_raw_wr16_le(g_ps2cell_scratchpad + (a & 0x3FFFu), v);
        return;
    }
    ps2_ee_wr16_other(mem, a, v);
}

void ps2_ee_wr32_slow(uint8_t *mem, uint32_t a, uint32_t v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        ps2_raw_wr32_le(g_ps2cell_scratchpad + (a & 0x3FFFu), v);
        return;
    }
    ps2_ee_wr32_other(mem, a, v);
}

void ps2_ee_wr64_slow(uint8_t *mem, uint32_t a, uint64_t v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        ps2_raw_wr64_le(g_ps2cell_scratchpad + (a & 0x3FFFu), v);
        return;
    }
    ps2_ee_wr64_other(mem, a, v);
}

void ps2_ee_wrf32_slow(uint8_t *mem, uint32_t a, float v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        uint32_t bits; memcpy(&bits, &v, 4);
        ps2_raw_wr32_le(g_ps2cell_scratchpad + (a & 0x3FFFu), bits);
        return;
    }
    ps2_ee_wrf32_other(mem, a, v);
}

void ps2_ee_wr128_slow(uint8_t *mem, uint32_t qa, uint64_t lo, uint64_t hi) {
    if (__builtin_expect(ps2_addr_is_spr(qa), 1)) {
        uint8_t *p = g_ps2cell_scratchpad + (qa & 0x3FF0u);
        ps2_raw_wr64_le(p, lo);
        ps2_raw_wr64_le(p + 8u, hi);
        return;
    }
    ps2_ee_wr128_other(mem, qa, lo, hi);
}

uint32_t ps2_ee_rd32_u_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        return ps2_raw_rd32_le(g_ps2cell_scratchpad + (a & 0x3FFFu));
    }
    if (ps2_addr_is_ram(a)) {
        return ps2_ram_rd32_u(mem, a);
    }
    return ps2_ee_rd32_other(mem, a);
}

void ps2_ee_wr32_u_slow(uint8_t *mem, uint32_t a, uint32_t v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        ps2_raw_wr32_le(g_ps2cell_scratchpad + (a & 0x3FFFu), v);
        return;
    }
    if (ps2_addr_is_ram(a)) {
        ps2_ram_wr32_u(mem, a, v);
        return;
    }
    ps2_ee_wr32_other(mem, a, v);
}

uint64_t ps2_ee_rd64_u_slow(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        return ps2_raw_rd64_le(g_ps2cell_scratchpad + (a & 0x3FFFu));
    }
    if (ps2_addr_is_ram(a)) {
        return ps2_ram_rd64_u(mem, a);
    }
    return ps2_ee_rd64_other(mem, a);
}

void ps2_ee_wr64_u_slow(uint8_t *mem, uint32_t a, uint64_t v) {
    if (__builtin_expect(ps2_addr_is_spr(a), 1)) {
        ps2_raw_wr64_le(g_ps2cell_scratchpad + (a & 0x3FFFu), v);
        return;
    }
    if (ps2_addr_is_ram(a)) {
        ps2_ram_wr64_u(mem, a, v);
        return;
    }
    ps2_ee_wr64_other(mem, a, v);
}

/* Clean-Room Tier 1B Standard PS2 Libc Bulk Memory HLE (Fast-ABI).
 * On byte-reversed EE RAM (PS2CELL_RECOMP_REV_MEM == 1), guest range [a, a+n) maps
 * contiguously to host [mem - a - n, mem - a), so RAM-to-RAM memcpy and RAM memset
 * execute as a SINGLE native memmove()/memset() with ZERO byte-swapping! */
uint64_t ps2cell_hle_memcpy(ps2_cpu_t *ctx, uint8_t *mem, uint64_t dst_r, uint64_t src_r, uint64_t len_r) {
    (void)ctx;
    uint32_t dst = (uint32_t)dst_r;
    uint32_t src = (uint32_t)src_r;
    uint32_t n   = (uint32_t)len_r;
    if (__builtin_expect(n == 0u, 0)) return dst_r;

    if (__builtin_expect(ps2_addr_is_ram(dst) && ps2_addr_is_ram(src), 1)) {
        uint32_t doff = dst & PS2_EE_RAM_MASK;
        uint32_t soff = src & PS2_EE_RAM_MASK;
        uint32_t rsz  = ps2cell_ee_ram_size();
        if (__builtin_expect(doff + n <= rsz && soff + n <= rsz, 1)) {
#if PS2CELL_RECOMP_REV_MEM
            memmove(mem - doff - n, mem - soff - n, n);
#else
            memmove(mem + doff, mem + soff, n);
#endif
            return dst_r;
        }
    }
    if (ps2_addr_is_spr(dst) && ps2_addr_is_ram(src)) {
        uint32_t doff = dst & 0x3FFFu;
        if (doff + n <= PS2_SCRATCHPAD_SIZE) {
            ps2cell_recomp_mem_read(mem, src, g_ps2cell_scratchpad + doff, n);
            return dst_r;
        }
    } else if (ps2_addr_is_ram(dst) && ps2_addr_is_spr(src)) {
        uint32_t soff = src & 0x3FFFu;
        if (soff + n <= PS2_SCRATCHPAD_SIZE) {
            ps2cell_recomp_mem_write(mem, dst, g_ps2cell_scratchpad + soff, n);
            return dst_r;
        }
    } else if (ps2_addr_is_spr(dst) && ps2_addr_is_spr(src)) {
        uint32_t doff = dst & 0x3FFFu, soff = src & 0x3FFFu;
        if (doff + n <= PS2_SCRATCHPAD_SIZE && soff + n <= PS2_SCRATCHPAD_SIZE) {
            memmove(g_ps2cell_scratchpad + doff, g_ps2cell_scratchpad + soff, n);
            return dst_r;
        }
    }
    for (uint32_t i = 0u; i < n; ++i) {
        ps2_ee_wr8(mem, dst + i, ps2_ee_rd8(mem, src + i));
    }
    return dst_r;
}

uint64_t ps2cell_hle_memset(ps2_cpu_t *ctx, uint8_t *mem, uint64_t dst_r, uint64_t ch_r, uint64_t len_r) {
    (void)ctx;
    uint32_t dst = (uint32_t)dst_r;
    uint8_t  c   = (uint8_t)ch_r;
    uint32_t n   = (uint32_t)len_r;
    if (__builtin_expect(n == 0u, 0)) return dst_r;

    if (__builtin_expect(ps2_addr_is_ram(dst), 1)) {
        uint32_t doff = dst & PS2_EE_RAM_MASK;
        uint32_t rsz  = ps2cell_ee_ram_size();
        if (__builtin_expect(doff + n <= rsz, 1)) {
#if PS2CELL_RECOMP_REV_MEM
            memset(mem - doff - n, (int)c, n);
#else
            memset(mem + doff, (int)c, n);
#endif
            return dst_r;
        }
    }
    if (ps2_addr_is_spr(dst)) {
        uint32_t doff = dst & 0x3FFFu;
        if (doff + n <= PS2_SCRATCHPAD_SIZE) {
            memset(g_ps2cell_scratchpad + doff, (int)c, n);
            return dst_r;
        }
    }
    for (uint32_t i = 0u; i < n; ++i) {
        ps2_ee_wr8(mem, dst + i, c);
    }
    return dst_r;
}

void ps2cell_recomp_mem_write(uint8_t *mem, uint32_t ee_addr, const void *src, size_t len) {
    const uint8_t *s = (const uint8_t *)src;
    if (len == 0u) return;
#if PS2CELL_RECOMP_REV_MEM
    if (ps2_addr_is_ram(ee_addr)) {
        uint32_t off   = ee_addr & PS2_EE_RAM_MASK;
        uint32_t avail = ps2cell_ee_ram_size() - off;
        if (len > avail) len = avail;
        uint8_t *dst_top = mem - off;
        size_t i = 0;
#if defined(__ALTIVEC__)
        if (len >= 16u && (((uintptr_t)dst_top | (uintptr_t)s) & 15u) == 0u) {
            static const __vector unsigned char k_rev16 = {
                15,14,13,12, 11,10,9,8, 7,6,5,4, 3,2,1,0
            };
            while (i + 64u <= len) {
                __vector unsigned char v0 = vec_ld(0,  s + i);
                __vector unsigned char v1 = vec_ld(16, s + i);
                __vector unsigned char v2 = vec_ld(32, s + i);
                __vector unsigned char v3 = vec_ld(48, s + i);
                vec_st(vec_perm(v0, v0, k_rev16), 0, dst_top - i - 16u);
                vec_st(vec_perm(v1, v1, k_rev16), 0, dst_top - i - 32u);
                vec_st(vec_perm(v2, v2, k_rev16), 0, dst_top - i - 48u);
                vec_st(vec_perm(v3, v3, k_rev16), 0, dst_top - i - 64u);
                i += 64u;
            }
            while (i + 16u <= len) {
                __vector unsigned char v0 = vec_ld(0, s + i);
                vec_st(vec_perm(v0, v0, k_rev16), 0, dst_top - i - 16u);
                i += 16u;
            }
        }
#endif
        while (i + 4u <= len) {
            uint32_t w = ps2_rd_le32(s + i);
            memcpy(dst_top - i - 4u, &w, 4u);
            i += 4u;
        }
        while (i < len) {
            dst_top[-(ptrdiff_t)i - 1] = s[i];
            ++i;
        }
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        ps2_ee_wr8(mem, ee_addr + (uint32_t)i, s[i]);
    }
#else
    if (ps2_addr_is_ram(ee_addr)) {
        uint32_t off = ee_addr & PS2_EE_RAM_MASK;
        uint32_t avail = ps2cell_ee_ram_size() - off;
        if (len > avail) len = avail;
        memcpy(mem + off, s, len);
    } else {
        for (size_t i = 0; i < len; ++i) {
            ps2_ee_wr8(mem, ee_addr + (uint32_t)i, s[i]);
        }
    }
#endif
}

void ps2cell_recomp_mem_read(const uint8_t *mem, uint32_t ee_addr, void *dst, size_t len) {
    uint8_t *d = (uint8_t *)dst;
    if (len == 0u) return;
#if PS2CELL_RECOMP_REV_MEM
    if (ps2_addr_is_ram(ee_addr)) {
        uint32_t off   = ee_addr & PS2_EE_RAM_MASK;
        uint32_t avail = ps2cell_ee_ram_size() - off;
        if (len > avail) len = avail;
        const uint8_t *src_top = mem - off;
        size_t i = 0;
#if defined(__ALTIVEC__)
        if (len >= 32u) {
            static const __vector unsigned char k_rev16 = {
                15,14,13,12, 11,10,9,8, 7,6,5,4, 3,2,1,0
            };
            /* Peel leading bytes until destination `d + i` is 16-byte aligned */
            while ((((uintptr_t)(d + i)) & 15u) != 0u && i < len) {
                d[i] = src_top[-(ptrdiff_t)i - 1];
                ++i;
            }
            const uint8_t *p = src_top - i;
            uint32_t rem = (uint32_t)((uintptr_t)p & 15u);
            if (rem == 0u) {
                while (i + 64u <= len) {
                    __vector unsigned char v0 = vec_ld(0, src_top - i - 16u);
                    __vector unsigned char v1 = vec_ld(0, src_top - i - 32u);
                    __vector unsigned char v2 = vec_ld(0, src_top - i - 48u);
                    __vector unsigned char v3 = vec_ld(0, src_top - i - 64u);
                    vec_st(vec_perm(v0, v0, k_rev16), 0,  d + i);
                    vec_st(vec_perm(v1, v1, k_rev16), 16, d + i);
                    vec_st(vec_perm(v2, v2, k_rev16), 32, d + i);
                    vec_st(vec_perm(v3, v3, k_rev16), 48, d + i);
                    i += 64u;
                }
                while (i + 16u <= len) {
                    __vector unsigned char v0 = vec_ld(0, src_top - i - 16u);
                    vec_st(vec_perm(v0, v0, k_rev16), 0, d + i);
                    i += 16u;
                }
            } else if (i + 16u <= len) {
                /* Arbitrary source offset (e.g. 8-byte TTE misalignment): 1 vec_ld + 1 vec_perm + 1 vec_st / 16 B! */
                uint8_t perm_arr[16] __attribute__((aligned(16)));
                for (uint32_t k = 0u; k < 16u; ++k) {
                    perm_arr[k] = (uint8_t)((k < rem) ? (16u + (rem - 1u - k)) : (15u + rem - k));
                }
                __vector unsigned char vperm = vec_ld(0, perm_arr);
                const uint8_t *p_al = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
                __vector unsigned char vhi = vec_ld(0, p_al);
                while (i + 64u <= len) {
                    __vector unsigned char v0 = vec_ld(0, p_al - 16u);
                    __vector unsigned char v1 = vec_ld(0, p_al - 32u);
                    __vector unsigned char v2 = vec_ld(0, p_al - 48u);
                    __vector unsigned char v3 = vec_ld(0, p_al - 64u);
                    vec_st(vec_perm(v0, vhi, vperm), 0,  d + i);
                    vec_st(vec_perm(v1, v0,  vperm), 16, d + i);
                    vec_st(vec_perm(v2, v1,  vperm), 32, d + i);
                    vec_st(vec_perm(v3, v2,  vperm), 48, d + i);
                    vhi   = v3;
                    p_al -= 64u;
                    i    += 64u;
                }
                while (i + 16u <= len) {
                    __vector unsigned char vlo = vec_ld(0, p_al - 16u);
                    vec_st(vec_perm(vlo, vhi, vperm), 0, d + i);
                    vhi   = vlo;
                    p_al -= 16u;
                    i    += 16u;
                }
            }
        }
#endif
        while (i + 4u <= len) {
            uint32_t w = ps2_rd_le32(src_top - i - 4u);
            memcpy(d + i, &w, 4u);
            i += 4u;
        }
        while (i < len) {
            d[i] = src_top[-(ptrdiff_t)i - 1];
            ++i;
        }
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        d[i] = ps2_ee_rd8(mem, ee_addr + (uint32_t)i);
    }
#else
    if (ps2_addr_is_ram(ee_addr)) {
        uint32_t off = ee_addr & PS2_EE_RAM_MASK;
        uint32_t avail = ps2cell_ee_ram_size() - off;
        if (len > avail) len = avail;
        memcpy(d, mem + off, len);
    } else {
        for (size_t i = 0; i < len; ++i) {
            d[i] = ps2_ee_rd8(mem, ee_addr + (uint32_t)i);
        }
    }
#endif
}

int ps2cell_recomp_load_elf(const void *elf_bytes, size_t elf_size,
                            uint32_t *out_entry, uint32_t *out_end_addr) {
    if (!elf_bytes || elf_size < 52u) return -1;
    const uint8_t *b = (const uint8_t *)elf_bytes;
    if (b[0] != 0x7Fu || b[1] != 'E' || b[2] != 'L' || b[3] != 'F') return -1;
    if (b[4] != 1u || b[5] != 1u) return -1; /* ELF32 little-endian */

    uint32_t e_entry = ps2_rd_le32(b + 24);
    uint32_t e_phoff = ps2_rd_le32(b + 28);
    uint16_t e_phent = ps2_rd_le16(b + 42);
    uint16_t e_phnum = ps2_rd_le16(b + 44);

    uint8_t *mem = ps2cell_ee_ram_base();
    if (!mem) return -1;
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif

    uint32_t highest = 0;
    for (uint16_t i = 0; i < e_phnum; ++i) {
        size_t ph = (size_t)e_phoff + (size_t)i * e_phent;
        if (ph + 32u > elf_size) return -1;
        uint32_t p_type   = ps2_rd_le32(b + ph + 0);
        uint32_t p_offset = ps2_rd_le32(b + ph + 4);
        uint32_t p_vaddr  = ps2_rd_le32(b + ph + 8);
        uint32_t p_filesz = ps2_rd_le32(b + ph + 16);
        uint32_t p_memsz  = ps2_rd_le32(b + ph + 20);
        if (p_type != 1u) continue; /* PT_LOAD */
        if ((size_t)p_offset + (size_t)p_filesz > elf_size) return -1;

        ps2cell_recomp_mem_write(mem, p_vaddr, b + p_offset, p_filesz);
        if (p_memsz > p_filesz) {
            uint32_t bss_len = p_memsz - p_filesz;
#if PS2CELL_RECOMP_REV_MEM
            for (uint32_t z = 0; z < bss_len; ++z) {
                ps2_ee_wr8(mem, p_vaddr + p_filesz + z, 0);
            }
#else
            uint32_t off = (p_vaddr + p_filesz) & PS2_EE_RAM_MASK;
            if (off + bss_len <= ps2cell_ee_ram_size()) {
                memset(mem + off, 0, bss_len);
            }
#endif
        }
        if (p_vaddr + p_memsz > highest) highest = p_vaddr + p_memsz;
    }

    if (out_entry)    *out_entry = e_entry;
    if (out_end_addr) *out_end_addr = highest;
    g_heap_end = (highest + 0xFFFFu) & ~0xFFFFu;
    return 0;
}

int ps2cell_recomp_register_fast_fn(uint32_t guest_pc, ps2_recomp_fast_fn_t fn) {
    if (!g_ps2_recomp_table || (guest_pc & 3u) != 0u) return -1;
    uint32_t idx = (guest_pc - g_ps2_recomp_base) >> 2;
    if (idx >= g_ps2_recomp_slots) return -1;
    if (!g_hook_flags[idx]) {
        g_ps2_recomp_table[idx] = fn;
    }
    return 0;
}

int ps2cell_recomp_register_fn(uint32_t guest_pc, ps2_recomp_fn_t fn) {
    if (!g_ps2_recomp_table || (guest_pc & 3u) != 0u) return -1;
    uint32_t idx = (guest_pc - g_ps2_recomp_base) >> 2;
    if (idx >= g_ps2_recomp_slots) return -1;
    if (!g_hook_flags[idx]) {
        g_ps2_recomp_table[idx] = alloc_legacy_tramp(guest_pc, fn);
    }
    return 0;
}

int ps2cell_recomp_register_hook(uint32_t guest_pc, ps2_recomp_fn_t hook) {
    if (!g_ps2_recomp_table || (guest_pc & 3u) != 0u) return -1;
    uint32_t idx = (guest_pc - g_ps2_recomp_base) >> 2;
    if (idx >= g_ps2_recomp_slots) return -1;
    g_ps2_recomp_table[idx] = alloc_legacy_tramp(guest_pc, hook);
    g_hook_flags[idx]       = (hook != NULL) ? 1u : 0u;
    return 0;
}

void ps2cell_recomp_register_table(const ps2_recomp_entry_t *entries, size_t count) {
    if (!entries) return;
    for (size_t i = 0; i < count; ++i) {
        ps2cell_recomp_register_fn(entries[i].pc, entries[i].fn);
    }
}

void ps2cell_recomp_register_fast_table(const ps2_recomp_fast_entry_t *entries, size_t count) {
    if (!entries) return;
    for (size_t i = 0; i < count; ++i) {
        ps2cell_recomp_register_fast_fn(entries[i].pc, entries[i].fn);
    }
}

void ps2cell_recomp_call_slow(ps2_cpu_t *ctx, uint8_t *mem, uint32_t guest_pc) {
    (void)mem;
    if (guest_pc == 0u) {
        static uint32_t zero_call_log = 0u;
        if (zero_call_log < 8u) {
            zero_call_log++;
            ps2cell_log("ps2cell_recomp: ZERO indirect call #%u tid=%d prof_pc=0x%08x ra=0x%08x r4=0x%08x r16=0x%08x r17=0x%08x r18=0x%08x sp=0x%08x\n",
                        zero_call_log, GetThreadId(), ctx->prof_pc, (uint32_t)ctx->r[31], (uint32_t)ctx->r[4],
                        (uint32_t)ctx->r[16], (uint32_t)ctx->r[17], (uint32_t)ctx->r[18], (uint32_t)ctx->r[29]);
        }
        ctx->halt = 1u;
        return;
    }
    ps2cell_log("ps2cell_recomp: unregistered indirect call target 0x%08x (ra=0x%08x)\n",
                guest_pc, (uint32_t)ctx->r[31]);
    ctx->halt = 1u;
}

void ps2cell_recomp_vu0_callms(ps2_cpu_t *ctx, uint32_t start_pc) {
    ps2_vu1_t *vu0 = ps2cell_get_vu0();
    if (!ctx || !vu0) return;

    /* Fast path: direct VMX128 execution on ctx->vf[] for straight-line matrix/vector
     * microprograms (zero 1 KB copy, zero interpreter loop!), or exact touched-VF mask! */
    uint32_t rd_mask = 0xFFFFFFFFu;
    uint32_t wr_mask = 0xFFFFFFFEu;
    if (__builtin_expect(ps2_vu0_callms_fast(vu0, (uint16_t)(start_pc & 0x1FFu),
                                             ctx->vf, ctx->vu0_acc,
                                             &rd_mask, &wr_mask), 1)) {
        return;
    }

    /* Fallback: sync ONLY live VF registers (rd_mask) -> VU0 micro-mode state */
    uint32_t m = rd_mask;
    while (m) {
        int i = __builtin_ctz(m);
        m &= m - 1u;
        vu0->vf[i].u[0] = ctx->vf[i].u[0];
        vu0->vf[i].u[1] = ctx->vf[i].u[1];
        vu0->vf[i].u[2] = ctx->vf[i].u[2];
        vu0->vf[i].u[3] = ctx->vf[i].u[3];
    }
    memcpy(vu0->acc, ctx->vu0_acc, sizeof(vu0->acc));
    for (int i = 0; i < 16; ++i) {
        vu0->vi[i] = (uint16_t)(ctx->vi[i] & 0xFFFFu);
    }
    vu0->q            = ctx->vu0_q;
    vu0->p            = ctx->vu0_p;
    vu0->i_reg        = ctx->vu0_i;
    vu0->r_reg        = ctx->vu0_r;
    vu0->mac_flags    = (uint16_t)ctx->vu0_mac;
    vu0->status_flags = (uint16_t)ctx->vu0_status;
    vu0->clip_flags   = ctx->vu0_clip;

    ps2_vu1_run(vu0, (uint16_t)(start_pc & 0x1FFu), 65536u);

    /* Sync ONLY written VF registers (wr_mask) -> EE COP2 macro registers */
    m = wr_mask & 0xFFFFFFFEu;
    while (m) {
        int i = __builtin_ctz(m);
        m &= m - 1u;
        ctx->vf[i].u[0] = vu0->vf[i].u[0];
        ctx->vf[i].u[1] = vu0->vf[i].u[1];
        ctx->vf[i].u[2] = vu0->vf[i].u[2];
        ctx->vf[i].u[3] = vu0->vf[i].u[3];
    }
    memcpy(ctx->vu0_acc, vu0->acc, sizeof(ctx->vu0_acc));
    for (int i = 1; i < 16; ++i) {
        ctx->vi[i] = (uint32_t)vu0->vi[i];
    }
    ctx->vu0_q      = vu0->q;
    ctx->vu0_p      = vu0->p;
    ctx->vu0_i      = vu0->i_reg;
    ctx->vu0_r      = vu0->r_reg;
    ctx->vu0_mac    = vu0->mac_flags;
    ctx->vu0_status = vu0->status_flags;
    ctx->vu0_clip   = vu0->clip_flags;
}

/* ---------------- Clean-Room PS2 EE BIOS Syscall Dispatcher ----------------
 * Standard PS2 EE BIOS syscall numbers (v1 = num; negative numbers are ISR i* variants).
 * Arguments: a0=r[4], a1=r[5], a2=r[6], a3=r[7]; Return value: v0=r[2]. */

static uint32_t g_gs_imr_shadow = 0x0000FF00u;
extern volatile uint64_t g_ps2cell_last_flip_us;
extern volatile uint64_t g_ps2cell_last_poll_us;
extern volatile uint32_t g_ps2cell_tid1_pc;
extern volatile uint32_t g_ps2cell_tid1_ra;
extern volatile uint32_t g_ps2cell_tid1_sys;
extern void ps2cell_rsx_shutdown(void);
extern void ps2cell_spu2_shutdown(void);

static void recomp_main_thread_heartbeat(uint32_t pc, uint32_t ra, uint32_t sys_num, uint32_t a0) {
    static uint32_t hb_div = 0u;
    static uint64_t last_hb_log_us = 0ULL;
    if (GetThreadId() != 1) return;
    g_ps2cell_tid1_pc  = pc;
    g_ps2cell_tid1_ra  = ra;
    g_ps2cell_tid1_sys = sys_num;
    if ((++hb_div & 1023u) != 0u) return;
    uint64_t now = ps2cell_time_us();
    if (g_ps2cell_last_poll_us == 0ULL) {
        g_ps2cell_last_poll_us = now;
        g_ps2cell_last_flip_us = now;
        return;
    }
    if (now - g_ps2cell_last_poll_us >= 50000ULL) {
        g_ps2cell_last_poll_us = now;
        if (!ps2cell_poll_system()) {
            ps2cell_rsx_shutdown();
            ps2cell_spu2_shutdown();
            ps2cell_shutdown();
            exit(0);
        }
    }
    if (g_ps2cell_last_flip_us != 0ULL && now - g_ps2cell_last_flip_us >= 2000000ULL &&
        now - last_hb_log_us >= 2000000ULL) {
        last_hb_log_us = now;
        ps2cell_log("  [HEARTBEAT] tid=1 no-flip=%llu ms pc=0x%08x ra=0x%08x sys=0x%02x a0=0x%x\n",
                    (unsigned long long)((now - g_ps2cell_last_flip_us) / 1000ULL),
                    pc, ra, sys_num, a0);
    }
}

uint64_t g_prof_sys_us = 0ULL;

static void ps2cell_recomp_syscall_impl(ps2_cpu_t *ctx, uint8_t *mem, uint32_t raw_num);

void ps2cell_recomp_di(ps2_cpu_t *ctx) {
    ctx->cop0_status &= ~0x00010000u;
    DI();
}

void ps2cell_recomp_ei(ps2_cpu_t *ctx) {
    ctx->cop0_status |= 0x00010000u;
    EI();
    if (__builtin_expect(g_ps2cell_ee_cpu_waiters != 0u, 0)) {
        ps2cell_ee_cpu_yield_if_wanted();
    }
}

void ps2cell_recomp_syscall(ps2_cpu_t *ctx, uint8_t *mem, uint32_t raw_num) {
    int is_main = (GetThreadId() == 1);
    uint64_t ts0 = is_main ? ps2cell_time_us() : 0ULL;
    uint32_t prev_st = g_prof_main_state;
    if (is_main) {
        g_prof_sys_cnt++;
        g_prof_main_state = PS2_PROF_STATE_SYS;
    }
    ps2cell_recomp_syscall_impl(ctx, mem, raw_num);
    if (is_main) {
        g_prof_main_state = prev_st;
        g_prof_sys_us += (ps2cell_time_us() - ts0);
    }
    if (__builtin_expect(g_ps2cell_ee_cpu_waiters != 0u, 0)) {
        ps2cell_ee_cpu_yield_if_wanted();
    }
}

static void ps2cell_recomp_syscall_impl(ps2_cpu_t *ctx, uint8_t *mem, uint32_t raw_num) {
    ctx->syscalls_executed++;
    int32_t snum = (int32_t)(int16_t)(raw_num & 0xFFFFu);
    uint32_t num = (snum < 0) ? (uint32_t)(-snum) : (uint32_t)snum;

    uint32_t a0 = (uint32_t)ctx->r[4];
    uint32_t a1 = (uint32_t)ctx->r[5];
    uint32_t a2 = (uint32_t)ctx->r[6];
    uint32_t a3 = (uint32_t)ctx->r[7];
    int64_t  ret = 0;

    recomp_main_thread_heartbeat(ctx->pc, (uint32_t)ctx->r[31], num, a0);

#ifdef PS2CELL_RECOMP_TRACE
    if (ctx->syscalls_executed <= 120u ||
        num == 0x10u || num == 0x12u || num == 0x20u || num == 0x22u ||
        num == 0x32u || num == 0x44u) {
        static uint32_t interesting_log = 0;
        if (ctx->syscalls_executed <= 80u || (num != 0x44u && interesting_log < 60u)) {
            if (ctx->syscalls_executed > 80u) interesting_log++;
            ps2cell_log("  [SYS #%llu] pc=0x%08x num=0x%02x (raw=0x%x) a0=0x%x a1=0x%x a2=0x%x a3=0x%x\n",
                        (unsigned long long)ctx->syscalls_executed, ctx->pc, num, raw_num, a0, a1, a2, a3);
        }
    }
#endif

    switch (num) {
        case 0x02u: /* SetGsCrt(interlace, mode, ffmd) */
            ret = 0;
            break;
        case 0x04u: /* Exit(code) */
            ctx->halt = 1u;
            ret = (int32_t)a0;
            break;
        case 0x06u: /* LoadExecPS2 */
            ctx->halt = 1u;
            ret = 0;
            break;
        case 0x10u: { /* AddIntcHandler(cause, handler_pc, next) */
            int hid = -1;
            for (int i = 0; i < MAX_GUEST_INTCS; ++i) {
                if (!g_guest_intcs[i].used) {
                    g_guest_intcs[i].used  = 1;
                    g_guest_intcs[i].cause = (int)a0;
                    g_guest_intcs[i].func  = a1;
                    g_guest_intcs[i].arg   = a3;
                    hid = AddIntcHandler2((int)a0, guest_intc_trampoline, (int)a2, &g_guest_intcs[i]);
                    g_guest_intcs[i].hid   = hid;
                    break;
                }
            }
            ret = hid;
            break;
        }
        case 0x11u: { /* RemoveIntcHandler(cause, hid) */
            ret = RemoveIntcHandler((int)a0, (int)a1);
            for (int i = 0; i < MAX_GUEST_INTCS; ++i) {
                if (g_guest_intcs[i].used && g_guest_intcs[i].cause == (int)a0 && g_guest_intcs[i].hid == (int)a1) {
                    g_guest_intcs[i].used = 0;
                    break;
                }
            }
            break;
        }
        case 0x12u: { /* AddDmacHandler / AddDmacHandler2(ch, handler_pc, next, arg) */
            int hid = -1;
            for (int i = 0; i < MAX_GUEST_INTCS; ++i) {
                if (!g_guest_dmacs[i].used) {
                    g_guest_dmacs[i].used  = 1;
                    g_guest_dmacs[i].cause = (int)a0;
                    g_guest_dmacs[i].func  = a1;
                    g_guest_dmacs[i].arg   = a3;
                    hid = AddDmacHandler2((int)a0, guest_dmac_trampoline, (int)a2, &g_guest_dmacs[i]);
                    g_guest_dmacs[i].hid   = hid;
                    break;
                }
            }
            ret = hid;
            break;
        }
        case 0x13u: { /* RemoveDmacHandler(ch, hid) */
            ret = RemoveDmacHandler((int)a0, (int)a1);
            for (int i = 0; i < MAX_GUEST_INTCS; ++i) {
                if (g_guest_dmacs[i].used && g_guest_dmacs[i].cause == (int)a0 && g_guest_dmacs[i].hid == (int)a1) {
                    g_guest_dmacs[i].used = 0;
                    break;
                }
            }
            break;
        }
        case 0x14u: /* EnableIntc */
            ret = EnableIntc((int)a0);
            break;
        case 0x15u: /* DisableIntc */
            ret = DisableIntc((int)a0);
            break;
        case 0x16u: /* EnableDmac */
            ret = EnableDmac((int)a0);
            break;
        case 0x17u: /* DisableDmac */
            ret = DisableDmac((int)a0);
            break;
        case 0x20u: { /* CreateThread(ThreadParam *guest_tp) */
            struct ThreadParam tp;
            memset(&tp, 0, sizeof(tp));
            tp.entry        = guest_thread_trampoline;
            tp.initPriority = (int)ps2_ee_rd32(mem, a0 + 0x14u);
            int tid = CreateThread(&tp);
            if (tid > 1 && tid < MAX_GUEST_THREADS) {
                g_guest_threads[tid].used       = 1;
                g_guest_threads[tid].tid        = tid;
                g_guest_threads[tid].func       = ps2_ee_rd32(mem, a0 + 0x04u);
                g_guest_threads[tid].stack      = ps2_ee_rd32(mem, a0 + 0x08u);
                g_guest_threads[tid].stack_size = ps2_ee_rd32(mem, a0 + 0x0Cu);
                g_guest_threads[tid].gp         = ps2_ee_rd32(mem, a0 + 0x10u);
                g_guest_threads[tid].start_arg  = 0u;
                ps2cell_log("  [GUEST THREAD CREATE] tid=%d func=0x%08x sp=0x%08x+0x%x prio=%d\n",
                            tid, g_guest_threads[tid].func, g_guest_threads[tid].stack,
                            g_guest_threads[tid].stack_size, tp.initPriority);
            }
            ret = tid;
            break;
        }
        case 0x21u: /* DeleteThread */
            if (a0 > 1u && a0 < MAX_GUEST_THREADS) g_guest_threads[a0].used = 0;
            ret = DeleteThread((int)a0);
            break;
        case 0x22u: { /* StartThread(tid, arg) */
            int tid = (int)a0;
            if (tid > 1 && tid < MAX_GUEST_THREADS && g_guest_threads[tid].used) {
                g_guest_threads[tid].start_arg = a1;
                ps2cell_log("  [GUEST THREAD START] tid=%d func=0x%08x arg=0x%08x\n",
                            tid, g_guest_threads[tid].func, a1);
                ret = StartThread(tid, &g_guest_threads[tid]);
            } else {
                ret = -1;
            }
            break;
        }
        case 0x23u: /* ExitThread */
            ExitThread();
            ret = 0;
            break;
        case 0x24u: /* ExitDeleteThread */
            ExitDeleteThread();
            ret = 0;
            break;
        case 0x25u: /* TerminateThread */
            ret = TerminateThread((int)a0);
            break;
        case 0x29u: /* ChangeThreadPriority */
        case 0x2Au: /* iChangeThreadPriority */
            ret = ChangeThreadPriority((int)a0, (int)a1);
            break;
        case 0x2Bu: /* RotateThreadReadyQueue */
            ret = RotateThreadReadyQueue((int)a0);
            break;
        case 0x2Cu: /* iRotateThreadReadyQueue */
            ret = iRotateThreadReadyQueue((int)a0);
            break;
        case 0x2Fu: /* GetThreadId */
            ret = GetThreadId();
            break;
        case 0x30u: /* ReferThreadStatus(tid, ThreadParam *out) */
        case 0x31u: { /* iReferThreadStatus */
            struct ThreadParam tp;
            ret = ReferThreadStatus((int)a0, &tp);
            if (ret >= 0 && a1 != 0u) {
                ps2_ee_wr32(mem, a1 + 0x00u, (uint32_t)tp.status);
                ps2_ee_wr32(mem, a1 + 0x14u, (uint32_t)tp.initPriority);
                ps2_ee_wr32(mem, a1 + 0x18u, (uint32_t)tp.currentPriority);
                ps2_ee_wr32(mem, a1 + 0x2Cu, (uint32_t)tp.wakeupCount);
            }
            break;
        }
        case 0x32u: /* SleepThread */
            ret = SleepThread();
            break;
        case 0x33u: /* WakeupThread */
            ret = WakeupThread((int)a0);
            break;
        case 0x34u: /* iWakeupThread (ISR - never yield mid-ISR!) */
            ret = iWakeupThread((int)a0);
            break;
        case 0x35u: /* CancelWakeupThread */
        case 0x36u: /* iCancelWakeupThread */
            ret = CancelWakeupThread((int)a0);
            break;
        case 0x37u: /* SuspendThread */
        case 0x38u: /* iSuspendThread */
            ret = SuspendThread((int)a0);
            break;
        case 0x39u: /* ResumeThread */
        case 0x3Au: /* iResumeThread */
            ret = ResumeThread((int)a0);
            break;
        case 0x3Cu: /* InitMainThread(gp, stack, stack_size, args, root) -> stack_top */
            if (a0 != 0u) g_main_gp = a0;
            ret = (a1 != 0u && a1 != 0xFFFFFFFFu) ? (int64_t)(a1 + a2) : (int64_t)0x01FFF000u;
            break;
        case 0x3Du: /* InitHeap(heap, heap_size) -> heap_end */
            g_heap_end = (a1 == 0xFFFFFFFFu) ? 0x01F00000u : (a0 + a1);
            ret = (int64_t)g_heap_end;
            break;
        case 0x3Eu: /* EndOfHeap() */
            ret = (int64_t)g_heap_end;
            break;
        case 0x40u: { /* CreateSema(SemaParam *guest_sp): +0=curr, +4=max, +8=init */
            struct SemaParam sp;
            memset(&sp, 0, sizeof(sp));
            sp.maxCount  = (int)ps2_ee_rd32(mem, a0 + 4u);
            sp.initCount = (int)ps2_ee_rd32(mem, a0 + 8u);
            ret = CreateSema(&sp);
            break;
        }
        case 0x41u: /* DeleteSema */
            ret = DeleteSema((int)a0);
            break;
        case 0x42u: /* SignalSema */
            ret = SignalSema((int)a0);
            break;
        case 0x43u: /* iSignalSema (ISR - never yield mid-ISR!) */
            ret = iSignalSema((int)a0);
            break;
        case 0x44u: { /* WaitSema */
            int r = PollSema((int)a0);
            if (r < 0) {
                static uint32_t ws_log = 0;
                if (ws_log < 30u) {
                    ws_log++;
                    ps2cell_log("  [WaitSema SLEEP #%u] tid=%d sid=%u pc=0x%08x ra=0x%08x\n",
                                ws_log, GetThreadId(), a0, ctx->pc, (uint32_t)ctx->r[31]);
                }
                ret = WaitSema((int)a0);
            } else {
                ret = r;
            }
            break;
        }
        case 0x45u: /* PollSema */
        case 0x46u: /* iPollSema */
            ret = PollSema((int)a0);
            break;
        case 0x47u: /* ReferSemaStatus(sid, SemaParam *out) */
        case 0x48u: { /* iReferSemaStatus */
            struct SemaParam sp;
            ret = ReferSemaStatus((int)a0, &sp);
            if (ret >= 0 && a1 != 0u) {
                ps2_ee_wr32(mem, a1 + 0x00u, (uint32_t)sp.currentCount);
                ps2_ee_wr32(mem, a1 + 0x04u, (uint32_t)sp.maxCount);
                ps2_ee_wr32(mem, a1 + 0x08u, (uint32_t)sp.initCount);
                ps2_ee_wr32(mem, a1 + 0x0Cu, (uint32_t)sp.numWaitThreads);
            }
            break;
        }
        case 0xFCu: { /* SetAlarm(hsync_ticks, callback_pc, common_arg) */
            int aid = -1;
            for (int i = 0; i < MAX_GUEST_ALARMS; ++i) {
                if (!g_guest_alarms[i].used) {
                    g_guest_alarms[i].used = 1;
                    g_guest_alarms[i].func = a1;
                    g_guest_alarms[i].arg  = a2;
                    aid = SetAlarm((uint16_t)a0, guest_alarm_trampoline, &g_guest_alarms[i]);
                    g_guest_alarms[i].aid  = aid;
                    break;
                }
            }
            ret = aid;
            break;
        }
        case 0xFEu: { /* ReleaseAlarm(aid) */
            ret = ReleaseAlarm((int)a0);
            for (int i = 0; i < MAX_GUEST_ALARMS; ++i) {
                if (g_guest_alarms[i].used && g_guest_alarms[i].aid == (int)a0) {
                    g_guest_alarms[i].used = 0;
                    break;
                }
            }
            break;
        }
        case 0x64u: /* FlushCache(op) */
            FlushCache((int)a0);
            ret = 0;
            break;
        case 0x70u: /* GsGetIMR() */
            ret = (int64_t)g_gs_imr_shadow;
            break;
        case 0x71u: /* GsPutIMR(imr) */
            ret = (int64_t)g_gs_imr_shadow;
            g_gs_imr_shadow = a0;
            break;
        case 0x73u: /* SetVSyncFlag(ptr1, ptr2) */
            ret = 0;
            break;
        case 0x74u: /* SetSyscall(num, handler_addr) — Sony EE SDK kernel patcher */
            ret = 0;
            break;
        case 0x83u: { /* Sony EE SDK kpatch kernel-RAM signature probe (SetSyscall 0x83) */
            /* Return synthetic kseg0 addresses separated by 0xA4 (524 - 360) so EE SDK's
             * kernel-patch scan terminates immediately on HLE BIOSes without kernel RAM. */
            static uint32_t kpatch_probe_idx = 0;
            ret = (int64_t)((kpatch_probe_idx++ & 1u) ? (0x80001000u + 360u) : (0x80001000u + 524u));
            break;
        }
        case 0x77u: { /* sceSifSetDma(SifDmaTransfer *sdd, int len) */
            uint8_t *iop_ram = ps2cell_iop_ram_base();
            int32_t count = (int32_t)a1;
            if (iop_ram && a0 != 0u && count > 0 && count <= 64) {
                for (int32_t i = 0; i < count; ++i) {
                    uint32_t ent  = a0 + (uint32_t)i * 16u;
                    uint32_t src  = ps2_ee_rd32(mem, ent + 0u);  /* EE src EA */
                    uint32_t dst  = ps2_ee_rd32(mem, ent + 4u);  /* IOP dst addr */
                    uint32_t size = ps2_ee_rd32(mem, ent + 8u);  /* byte count */
                    uint32_t dst_off = dst & (PS2_IOP_RAM_SIZE - 1u);
                    if (src != 0u && size > 0u && dst_off + size <= PS2_IOP_RAM_SIZE) {
                        ps2cell_recomp_mem_read(mem, src, iop_ram + dst_off, (size_t)size);
                    }
                }
            }
            ret = 1; /* Completed transfer ID */
            break;
        }
        case 0x76u: /* sceSifDmaStat(id) -> -1 means transfer complete */
            ret = -1;
            break;
        case 0x79u: /* sceSifSetReg(reg, val) */
            if (a0 < 32u) g_sif_regs[a0] = a1;
            ret = 1;
            break;
        case 0x7Au: /* sceSifGetReg(reg) */
            ret = (a0 < 32u) ? (int64_t)g_sif_regs[a0] : 0;
            break;
        case 0x7Cu: /* Deci2Call — retail PS2 has no DECI2 devkit; return -1 so TTY doesn't block */
            ret = -1;
            break;
        case 0x7Fu: /* GetMemorySize() -> 32 MB */
            ret = (int64_t)ps2cell_ee_ram_size();
            break;
        default:
            (void)a2;
            (void)a3;
            ret = 0;
            break;
    }

    ctx->r[2] = (uint64_t)ret;
}

/* ---------------- Fast-ABI PS2 EE BIOS Syscall HLE Helpers ----------------
 * Auto-detected standard 3-4 insn PS2 BIOS syscall stubs (addiu v1, zero, IMM; syscall; jr ra)
 * route directly here in PPC64 hardware registers with ZERO ctx->r[] spills or LHS stalls,
 * and without poisoning caller interprocedural may_read/may_write bitmasks! */

uint64_t ps2cell_hle_get_thread_id(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)ctx; (void)mem;
    return (uint64_t)(int64_t)GetThreadId();
}

uint64_t ps2cell_hle_signal_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid) {
    (void)ctx; (void)mem;
    int r = SignalSema((int)(int32_t)sid);
    if (__builtin_expect(g_ps2cell_ee_cpu_waiters != 0u, 0)) {
        ps2cell_ee_cpu_yield_if_wanted();
    }
    return (uint64_t)(int64_t)r;
}

uint64_t ps2cell_hle_isignal_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid) {
    (void)ctx; (void)mem;
    return (uint64_t)(int64_t)iSignalSema((int)(int32_t)sid);
}

uint64_t ps2cell_hle_wait_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid) {
    (void)ctx; (void)mem;
    int r = PollSema((int)(int32_t)sid);
    if (__builtin_expect(r < 0, 0)) {
        int is_main = (GetThreadId() == 1);
        uint64_t ts0 = is_main ? ps2cell_time_us() : 0ULL;
        uint32_t prev_st = g_prof_main_state;
        if (is_main) {
            g_prof_sys_cnt++;
            g_prof_main_state = PS2_PROF_STATE_SYS;
        }
        r = WaitSema((int)(int32_t)sid);
        if (is_main) {
            g_prof_main_state = prev_st;
            g_prof_sys_us += (ps2cell_time_us() - ts0);
        }
    }
    if (__builtin_expect(g_ps2cell_ee_cpu_waiters != 0u, 0)) {
        ps2cell_ee_cpu_yield_if_wanted();
    }
    return (uint64_t)(int64_t)r;
}

uint64_t ps2cell_hle_poll_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid) {
    (void)ctx; (void)mem;
    return (uint64_t)(int64_t)PollSema((int)(int32_t)sid);
}

void ps2cell_hle_flush_cache(ps2_cpu_t *ctx, uint8_t *mem, uint64_t op) {
    (void)ctx; (void)mem;
    FlushCache((int)(int32_t)op);
}

uint64_t ps2cell_hle_gs_get_imr(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)ctx; (void)mem;
    return (uint64_t)(int64_t)g_gs_imr_shadow;
}

uint64_t ps2cell_hle_gs_put_imr(ps2_cpu_t *ctx, uint8_t *mem, uint64_t imr) {
    (void)ctx; (void)mem;
    uint32_t prev = g_gs_imr_shadow;
    g_gs_imr_shadow = (uint32_t)imr;
    return (uint64_t)(int64_t)prev;
}

/* ---------------- Real-PS3 & QEMU PPU Recompilation Microbenchmark ----------------
 * Directly measures the Section 9 open question from STATIC_RECOMP_FEASIBILITY.md:
 *   Variant A: Memory-backed ctx->r[] struct + forward LE byte-swapped RAM (PS2Recomp style)
 *   Variant B: C-local registers + forward LE byte-swapped RAM (lwbrx/stwbrx)
 *   Variant C: C-local registers + fully byte-reversed EE RAM (native BE float loads, zero LHS)
 * Workload: Mixed integer + single-precision float vector transform & memory read/write loop
 * (representative of hot PS2 EE game logic / physics / matrix traversal). */

static __attribute__((noinline)) uint32_t bench_ctx_le(ps2_cpu_t *ctx, uint8_t *mem, uint32_t n) {
    ctx->r[4] = 0x00010000u; /* src array */
    ctx->r[5] = 0x00014000u; /* dst array */
    ctx->r[6] = n;
    ctx->r[7] = 0;
    ctx->f[20] = 1.0001f;
    ctx->f[21] = 0.25f;
    for (uint32_t it = 0; it < ctx->r[6]; ++it) {
        uint32_t base_s = (uint32_t)ctx->r[4] + ((it & 255u) << 4);
        uint32_t base_d = (uint32_t)ctx->r[5] + ((it & 255u) << 4);
        uint32_t bits0 = ps2_raw_rd32_le(mem + base_s + 0u);
        uint32_t bits1 = ps2_raw_rd32_le(mem + base_s + 4u);
        uint32_t bits2 = ps2_raw_rd32_le(mem + base_s + 8u);
        uint32_t tag   = ps2_raw_rd32_le(mem + base_s + 12u);
        memcpy(&ctx->f[0], &bits0, 4);
        memcpy(&ctx->f[1], &bits1, 4);
        memcpy(&ctx->f[2], &bits2, 4);
        ctx->f[3] = ctx->f[0] * ctx->f[20] + ctx->f[1] * ctx->f[21] + ctx->f[2];
        ctx->r[8] = (tag ^ 0x9E3779B9u) + (uint32_t)ctx->r[7];
        ctx->r[7] = (ctx->r[8] << 5) ^ (ctx->r[8] >> 3);
        uint32_t out_bits;
        memcpy(&out_bits, &ctx->f[3], 4);
        ps2_raw_wr32_le(mem + base_d + 0u, out_bits);
        ps2_raw_wr32_le(mem + base_d + 4u, (uint32_t)ctx->r[7]);
    }
    return (uint32_t)ctx->r[7] ^ ps2_raw_rd32_le(mem + 0x00014000u);
}

static __attribute__((noinline)) uint32_t bench_local_le(ps2_cpu_t *ctx, uint8_t *mem, uint32_t n) {
    uint32_t r4 = 0x00010000u;
    uint32_t r5 = 0x00014000u;
    uint32_t r7 = 0;
    float    f20 = 1.0001f;
    float    f21 = 0.25f;
    for (uint32_t it = 0; it < n; ++it) {
        uint32_t base_s = r4 + ((it & 255u) << 4);
        uint32_t base_d = r5 + ((it & 255u) << 4);
        uint32_t bits0 = ps2_raw_rd32_le(mem + base_s + 0u);
        uint32_t bits1 = ps2_raw_rd32_le(mem + base_s + 4u);
        uint32_t bits2 = ps2_raw_rd32_le(mem + base_s + 8u);
        uint32_t tag   = ps2_raw_rd32_le(mem + base_s + 12u);
        float f0, f1, f2;
        memcpy(&f0, &bits0, 4);
        memcpy(&f1, &bits1, 4);
        memcpy(&f2, &bits2, 4);
        float f3 = f0 * f20 + f1 * f21 + f2;
        uint32_t r8 = (tag ^ 0x9E3779B9u) + r7;
        r7 = (r8 << 5) ^ (r8 >> 3);
        uint32_t out_bits;
        memcpy(&out_bits, &f3, 4);
        ps2_raw_wr32_le(mem + base_d + 0u, out_bits);
        ps2_raw_wr32_le(mem + base_d + 4u, r7);
    }
    ctx->r[7] = r7;
    return r7 ^ ps2_raw_rd32_le(mem + 0x00014000u);
}

static __attribute__((noinline)) uint32_t bench_local_rev(ps2_cpu_t *ctx, uint8_t *top, uint32_t n) {
    uint32_t r4 = 0x00010000u;
    uint32_t r5 = 0x00014000u;
    uint32_t r7 = 0;
    float    f20 = 1.0001f;
    float    f21 = 0.25f;
    for (uint32_t it = 0; it < n; ++it) {
        uint32_t base_s = r4 + ((it & 255u) << 4);
        uint32_t base_d = r5 + ((it & 255u) << 4);
        float    f0  = ps2_rev_rdf32(top, base_s + 0u);
        float    f1  = ps2_rev_rdf32(top, base_s + 4u);
        float    f2  = ps2_rev_rdf32(top, base_s + 8u);
        uint32_t tag = ps2_rev_rd32(top,  base_s + 12u);
        float f3 = f0 * f20 + f1 * f21 + f2;
        uint32_t r8 = (tag ^ 0x9E3779B9u) + r7;
        r7 = (r8 << 5) ^ (r8 >> 3);
        ps2_rev_wrf32(top, base_d + 0u, f3);
        ps2_rev_wr32(top,  base_d + 4u, r7);
    }
    ctx->r[7] = r7;
    return r7 ^ ps2_rev_rd32(top, 0x00014000u);
}

void ps2cell_recomp_run_microbench(uint32_t iterations, ps2_recomp_bench_result_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    uint8_t *mem = ps2cell_ee_ram_base();
    if (!mem || ps2cell_ee_ram_size() < 0x00040000u) return;

    ps2_cpu_t cpu;
    memset(&cpu, 0, sizeof(cpu));

    /* Seed 256 16-byte elements identically in forward LE memory */
    for (uint32_t i = 0; i < 256u; ++i) {
        float x = (float)(i + 1) * 0.5f;
        float y = (float)(i + 2) * 0.25f;
        float z = (float)(i + 3) * 0.125f;
        uint32_t bx, by, bz;
        memcpy(&bx, &x, 4); memcpy(&by, &y, 4); memcpy(&bz, &z, 4);
        ps2_raw_wr32_le(mem + 0x00010000u + i * 16u + 0u,  bx);
        ps2_raw_wr32_le(mem + 0x00010000u + i * 16u + 4u,  by);
        ps2_raw_wr32_le(mem + 0x00010000u + i * 16u + 8u,  bz);
        ps2_raw_wr32_le(mem + 0x00010000u + i * 16u + 12u, i * 2654435761u);
    }

    uint64_t t0 = ps2cell_ticks();
    out->checksum_ctx_le = bench_ctx_le(&cpu, mem, iterations);
    uint64_t t1 = ps2cell_ticks();
    out->ticks_ctx_le = t1 - t0;

    t0 = ps2cell_ticks();
    out->checksum_local_le = bench_local_le(&cpu, mem, iterations);
    t1 = ps2cell_ticks();
    out->ticks_local_le = t1 - t0;

    /* Populate identical data in byte-reversed region (top = mem + 0x00040000) */
    uint8_t *rev_top = mem + 0x00040000u;
    for (uint32_t i = 0; i < 256u; ++i) {
        ps2_rev_wrf32(rev_top, 0x00010000u + i * 16u + 0u,  (float)(i + 1) * 0.5f);
        ps2_rev_wrf32(rev_top, 0x00010000u + i * 16u + 4u,  (float)(i + 2) * 0.25f);
        ps2_rev_wrf32(rev_top, 0x00010000u + i * 16u + 8u,  (float)(i + 3) * 0.125f);
        ps2_rev_wr32(rev_top,  0x00010000u + i * 16u + 12u, i * 2654435761u);
    }

    t0 = ps2cell_ticks();
    out->checksum_local_rev = bench_local_rev(&cpu, rev_top, iterations);
    t1 = ps2cell_ticks();
    out->ticks_local_rev = t1 - t0;
}

/* ---------------- Clean-Room 2 kHz Statistical Guest-PC Profiler ---------------- */
#if defined(PS2CELL_PS3)
#define PROF_HT_SIZE 4096u
#define PROF_HT_MASK (PROF_HT_SIZE - 1u)

typedef struct {
    uint32_t pc;
    uint32_t hits;
} prof_bucket_t;

static prof_bucket_t      g_prof_ht[PROF_HT_SIZE];
static uint32_t           g_prof_state_hits[5];
static uint32_t           g_prof_total_samples = 0u;
static const ps2_cpu_t   *g_prof_main_ctx = NULL;
static sys_ppu_thread_t   g_prof_thr;
static volatile int       g_prof_active = 0;
static volatile int       g_prof_stop   = 0;
static volatile uint32_t  g_prof_dump_req = 0u;
static volatile uint32_t  g_prof_dump_frame = 0u;

static void prof_record_pc(uint32_t pc) {
    if (pc == 0u) return;
    uint32_t idx = ((pc >> 2) * 2654435761u) & PROF_HT_MASK;
    for (uint32_t p = 0u; p < 32u; ++p) {
        uint32_t s = (idx + p) & PROF_HT_MASK;
        if (g_prof_ht[s].pc == pc) {
            g_prof_ht[s].hits++;
            return;
        }
        if (g_prof_ht[s].pc == 0u) {
            g_prof_ht[s].pc   = pc;
            g_prof_ht[s].hits = 1u;
            return;
        }
    }
}

static void prof_dump_and_clear(uint32_t frame_num) {
    uint32_t tot = g_prof_total_samples;
    if (tot < 100u) {
        memset(g_prof_ht, 0, sizeof(g_prof_ht));
        memset(g_prof_state_hits, 0, sizeof(g_prof_state_hits));
        g_prof_total_samples = 0u;
        return;
    }
    prof_bucket_t top[16];
    memset(top, 0, sizeof(top));
    for (uint32_t i = 0u; i < PROF_HT_SIZE; ++i) {
        uint32_t h = g_prof_ht[i].hits;
        if (h == 0u) continue;
        if (h > top[15].hits) {
            top[15] = g_prof_ht[i];
            for (int j = 15; j > 0 && top[j].hits > top[j - 1].hits; --j) {
                prof_bucket_t tmp = top[j - 1];
                top[j - 1] = top[j];
                top[j] = tmp;
            }
        }
    }
    uint32_t code_tot = g_prof_state_hits[PS2_PROF_STATE_CODE];
    ps2cell_log("  [CPU HOTSPOTS #%u] samples=%u (code=%u%% dmac=%u%% sync=%u%% sys=%u%% flip=%u%%)\n",
                frame_num, tot,
                (g_prof_state_hits[PS2_PROF_STATE_CODE] * 100u) / tot,
                (g_prof_state_hits[PS2_PROF_STATE_DMAC] * 100u) / tot,
                (g_prof_state_hits[PS2_PROF_STATE_SYNC] * 100u) / tot,
                (g_prof_state_hits[PS2_PROF_STATE_SYS]  * 100u) / tot,
                (g_prof_state_hits[PS2_PROF_STATE_FLIP] * 100u) / tot);
    if (code_tot > 0u) {
        for (int i = 0; i < 15 && top[i].hits > 0u; ++i) {
            uint32_t pct_x10 = (top[i].hits * 1000u) / tot;
            uint32_t cpct_x10 = (top[i].hits * 1000u) / code_tot;
            ps2cell_log("    #%2d  0x%08x  %2u.%u%% total (%2u.%u%% code, %u hits)\n",
                        i + 1, top[i].pc,
                        pct_x10 / 10u, pct_x10 % 10u,
                        cpct_x10 / 10u, cpct_x10 % 10u,
                        top[i].hits);
        }
    }
    memset(g_prof_ht, 0, sizeof(g_prof_ht));
    memset(g_prof_state_hits, 0, sizeof(g_prof_state_hits));
    g_prof_total_samples = 0u;
}

static void prof_sampler_entry(void *arg) {
    (void)arg;
    while (!g_prof_stop) {
        usleep(500);
        if (g_prof_stop) break;
        if (g_prof_dump_req) {
            uint32_t fn = g_prof_dump_frame;
            g_prof_dump_req = 0u;
            prof_dump_and_clear(fn);
            continue;
        }
        uint32_t st = g_prof_main_state;
        if (st > PS2_PROF_STATE_FLIP) st = PS2_PROF_STATE_CODE;
        g_prof_state_hits[st]++;
        g_prof_total_samples++;
        if (st == PS2_PROF_STATE_CODE && g_prof_main_ctx) {
            prof_record_pc(g_prof_main_ctx->prof_pc);
        }
    }
    if (g_prof_total_samples >= 200u) {
        prof_dump_and_clear(g_prof_dump_frame);
    }
    sysThreadExit(0);
}
#endif

void ps2cell_recomp_prof_start(const ps2_cpu_t *main_ctx) {
#if defined(PS2CELL_PS3)
    if (g_prof_active || !main_ctx) return;
    g_prof_main_ctx = main_ctx;
    memset(g_prof_ht, 0, sizeof(g_prof_ht));
    memset(g_prof_state_hits, 0, sizeof(g_prof_state_hits));
    g_prof_total_samples = 0u;
    g_prof_stop = 0;
    g_prof_dump_req = 0u;
    if (sysThreadCreate(&g_prof_thr, prof_sampler_entry, NULL, 2000, 32768,
                        THREAD_JOINABLE, (char *)"ps2_pc_prof") == 0) {
        g_prof_active = 1;
    }
#else
    (void)main_ctx;
#endif
}

void ps2cell_recomp_prof_stop(void) {
#if defined(PS2CELL_PS3)
    if (!g_prof_active) return;
    g_prof_stop = 1;
    __asm__ volatile("sync" ::: "memory");
    u64 ret = 0;
    sysThreadJoin(g_prof_thr, &ret);
    g_prof_active = 0;
#endif
}

void ps2cell_recomp_prof_on_frame(uint32_t frame_num, uint32_t verts_per_frame,
                                  uint32_t pure_cpu_ms_x10, uint32_t sync_ms_x10) {
    uint32_t rd_ram  = g_prof_slow_rd_ram  / 60u;
    uint32_t rd_mmio = g_prof_slow_rd_mmio / 60u;
    uint32_t rd_spr  = g_prof_slow_rd_spr  / 60u;
    uint32_t wr_ram  = g_prof_slow_wr_ram  / 60u;
    uint32_t wr_mmio = g_prof_slow_wr_mmio / 60u;
    uint32_t wr_spr  = g_prof_slow_wr_spr  / 60u;
    uint32_t sysc    = g_prof_sys_cnt      / 60u;
    g_prof_slow_rd_ram = g_prof_slow_rd_mmio = g_prof_slow_rd_spr = 0u;
    g_prof_slow_wr_ram = g_prof_slow_wr_mmio = g_prof_slow_wr_spr = 0u;
    g_prof_sys_cnt = 0u;

    if (verts_per_frame >= 5000u || rd_ram > 10u || wr_ram > 10u) {
        ps2cell_log("  [CPU TELEM #%u] cpu=%u.%ums sync=%u.%ums slow_rd=(ram=%u mmio=%u spr=%u)/f slow_wr=(ram=%u mmio=%u spr=%u)/f sys=%u/f\n",
                    frame_num, pure_cpu_ms_x10 / 10u, pure_cpu_ms_x10 % 10u,
                    sync_ms_x10 / 10u, sync_ms_x10 % 10u,
                    rd_ram, rd_mmio, rd_spr, wr_ram, wr_mmio, wr_spr, sysc);
    }
#if defined(PS2CELL_PS3)
    if (g_prof_active && (frame_num % 300u) == 0u && verts_per_frame >= 5000u) {
        g_prof_dump_frame = frame_num;
        __asm__ volatile("lwsync" ::: "memory");
        g_prof_dump_req = 1u;
    }
#endif
}
