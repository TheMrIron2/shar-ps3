#ifndef PS2CELL_RECOMP_H
#define PS2CELL_RECOMP_H

/* ============================================================================
 * libps2cell Tier 1B — Hardware Boundary Runtime for Static Recompilation
 *
 * Clean-room, game-agnostic runtime layer enabling statically recompiled PS2
 * MIPS R5900 ELFs to run directly on Cell PPU + SPEs + RSX over libps2cell's
 * shared DMAC/VIF1/VU1/GIF/GS/RSX/SPU2/IPU/kernel engines.
 *
 * Cell-PPU Design Invariants:
 *   1. C-Local Register Model: inside recompiled functions, MIPS GPRs/FPRs
 *      live in C local variables (mapped to PPU's 32 GPRs & 32 FPRs) to avoid
 *      load-hit-store stalls on Cell's in-order PPU. ps2_cpu_t is only touched
 *      at function call/return boundaries and syscalls.
 *   2. Abstracted EE Memory Accessors: supports both forward little-endian EE
 *      RAM (lwbrx/lhbrx) and fully byte-reversed EE RAM (top - a - w, zero-LHS
 *      native float loads) via PS2CELL_RECOMP_REV_MEM for empirical PS3 tuning.
 *   3. Fast Direct-Indexed Indirect Dispatch + Generic Address Hooks (enabling
 *      per-game SIF/libc/engine hooks without touching libps2cell).
 * ============================================================================ */

#include "ps2cell/mem.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Set to 1 to store EE RAM fully byte-reversed (eliminates float LHS stalls on BE PPU). */
#ifndef PS2CELL_RECOMP_REV_MEM
#define PS2CELL_RECOMP_REV_MEM 0
#endif

/* 128-bit vector register union (EE MMI / VU0 macro) */
typedef union ps2_vec128 {
    float    f[4];
    uint32_t u[4];
    int32_t  s[4];
    uint64_t d[2];
    uint8_t  b[16];
} ps2_vec128_t;

/* Guest Emotion Engine (MIPS R5900 + COP1 FPU + COP2 VU0) state.
 * 128-byte aligned & cache-line packed for Cell PPU's 32 KB write-through L1D:
 *   Lines 0-1 (0..255)  : r[32]   (hot MIPS GPRs)
 *   Line  2   (256..383): f[32]   (hot COP1 FPRs)
 *   Line  3   (384..511): hi/lo/f_acc/fcr31/sa/pc/cop0/halt (hot scalars)
 *   Lines 4-5 (512..767): r_hi[32] (cold 128-bit MMI/LQ/SQ upper halves)
 *   Lines 6+  (768+)    : vf[32], vu0_* (cold COP2 VU0 macro state) */
typedef struct ps2_cpu {
    /* Cache lines 0-1 (256 B) */
    uint64_t     r[32];        /* Low 64 bits of MIPS GPRs r0..r31 (r[0] always 0) */
    /* Cache line 2 (128 B) */
    float        f[32];        /* COP1 single-precision FPU */
    /* Cache line 3 (<= 128 B) */
    uint64_t     hi;           /* Primary HI register (64-bit) */
    uint64_t     lo;           /* Primary LO register (64-bit) */
    uint64_t     hi1;          /* Secondary R5900 HI1 register (MULT1/DIV1/MADD1) */
    uint64_t     lo1;          /* Secondary R5900 LO1 register */
    float        f_acc;        /* R5900 FPU accumulator (ADDA.S/MULA.S/MADD.S/MSUB.S) */
    uint32_t     fcr31;        /* Bit 23 = FP condition flag (C) */
    uint32_t     sa;           /* R5900 funnel shift amount (MTSA/MFSA/QFSRV) */
    uint32_t     pc;           /* Current guest PC (for diagnostics / syscalls) */
    uint32_t     cop0_status;  /* COP0 Status (bit 16 = EIE, bit 0 = IE) */
    uint32_t     cop0_count;   /* COP0 Count cycle counter */
    uint32_t     halt;
    uint32_t     _pad0;
    uint64_t     syscalls_executed;
    uint64_t     indirect_calls;
    uint64_t     _pad_line3[6];

    /* Cache lines 4-5 (256 B, cold) */
    uint64_t     r_hi[32];     /* Upper 64 bits of R5900 128-bit GPRs (lq/sq/MMI) */

    /* Cache lines 6+ (cold COP2 VU0 Macro Mode) */
    ps2_vec128_t vf[32] __attribute__((aligned(16)));       /* VF00 = {0,0,0,1} */
    float        vu0_acc[4] __attribute__((aligned(16)));
    uint32_t     vi[16];       /* VI00 = 0 */
    float        vu0_q;
    float        vu0_p;
    uint32_t     vu0_i;
    uint32_t     vu0_r;
    uint32_t     vu0_mac;
    uint32_t     vu0_status;
    uint32_t     vu0_clip;
    uint32_t     vu0_cmsar0;

    /* Dedicated cache line for zero-LHS 2 kHz statistical PC profiling */
    uint32_t     prof_pc __attribute__((aligned(128)));
} __attribute__((aligned(128))) ps2_cpu_t;

/* Recompiled guest function / native hook signatures.
 * Legacy hooks use (ctx, mem); fast-indirect functions receive (a0..a3, sp) in PPC64
 * hardware registers r5..r9 and return v0 (r2) in r3, eliminating 5x 40-cycle Cell PPU
 * Load-Hit-Store stalls across ctx->r[] on every virtual JALR call! */
typedef void (*ps2_recomp_fn_t)(ps2_cpu_t *ctx, uint8_t *mem);
typedef uint64_t (*ps2_recomp_fast_fn_t)(ps2_cpu_t *ctx, uint8_t *mem,
                                         uint64_t a0, uint64_t a1,
                                         uint64_t a2, uint64_t a3, uint64_t sp);

/* ---------------- Tier 1B Runtime Lifecycle & Dispatch ---------------- */

/* Initialize Tier 1B runtime for a guest code range [text_base, text_base + text_size). */
int  ps2cell_recomp_init(uint32_t text_base, uint32_t text_size);
void ps2cell_recomp_shutdown(void);

/* Reset guest CPU registers to clean PS2 ELF boot state (VF00.w=1, FCR/COP0). */
void ps2cell_recomp_cpu_reset(ps2_cpu_t *ctx, uint32_t entry_pc, uint32_t sp, uint32_t gp);

/* Load a standard little-endian PS2 MIPS ELF32 directly into EE RAM. */
int  ps2cell_recomp_load_elf(const void *elf_bytes, size_t elf_size,
                             uint32_t *out_entry, uint32_t *out_end_addr);

/* Register a recompiled function (does not overwrite an installed native hook). */
int  ps2cell_recomp_register_fn(uint32_t guest_pc, ps2_recomp_fn_t fn);
int  ps2cell_recomp_register_fast_fn(uint32_t guest_pc, ps2_recomp_fast_fn_t fn);

/* Register a native C hook at guest_pc (overrides any recompiled function at that PC). */
int  ps2cell_recomp_register_hook(uint32_t guest_pc, ps2_recomp_fn_t hook);

/* Bulk register a static table of {guest_pc, fn} entries. */
typedef struct ps2_recomp_entry {
    uint32_t        pc;
    ps2_recomp_fn_t fn;
} ps2_recomp_entry_t;

typedef struct ps2_recomp_fast_entry {
    uint32_t             pc;
    ps2_recomp_fast_fn_t fn;
} ps2_recomp_fast_entry_t;

void ps2cell_recomp_register_table(const ps2_recomp_entry_t *entries, size_t count);
void ps2cell_recomp_register_fast_table(const ps2_recomp_fast_entry_t *entries, size_t count);

/* Fast direct-indexed dispatch table globals (for inline indirect calls). */
extern ps2_recomp_fast_fn_t *g_ps2_recomp_table;
extern uint32_t              g_ps2_recomp_base;
extern uint32_t              g_ps2_recomp_slots;

/* Out-of-line slow fallback when indirect target is outside table or unregistered. */
void ps2cell_recomp_call_slow(ps2_cpu_t *ctx, uint8_t *mem, uint32_t guest_pc) __attribute__((cold));

static inline uint64_t ps2cell_recomp_call_fast(ps2_cpu_t *ctx, uint8_t *mem, uint32_t guest_pc,
                                                uint64_t a0, uint64_t a1, uint64_t a2,
                                                uint64_t a3, uint64_t sp) {
#ifdef PS2CELL_RECOMP_TRACE
    ctx->indirect_calls++;
#endif
    uint32_t idx = (guest_pc - g_ps2_recomp_base) >> 2;
    if (__builtin_expect(idx < g_ps2_recomp_slots && ((guest_pc & 3u) == 0u), 1)) {
        ps2_recomp_fast_fn_t fn = g_ps2_recomp_table[idx];
        if (__builtin_expect(fn != NULL, 1)) {
            return fn(ctx, mem, a0, a1, a2, a3, sp);
        }
    }
    ctx->r[4] = a0; ctx->r[5] = a1; ctx->r[6] = a2; ctx->r[7] = a3; ctx->r[29] = sp;
    ps2cell_recomp_call_slow(ctx, mem, guest_pc);
    return ctx->r[2];
}

static inline void ps2cell_recomp_call(ps2_cpu_t *ctx, uint8_t *mem, uint32_t guest_pc) {
    ctx->r[2] = ps2cell_recomp_call_fast(ctx, mem, guest_pc,
                                         ctx->r[4], ctx->r[5], ctx->r[6],
                                         ctx->r[7], ctx->r[29]);
}

/* ---------------- EE BIOS Syscall, VU0 Micro-Mode, DI/EI & Hardware MMIO ---------------- */

void     ps2cell_recomp_syscall(ps2_cpu_t *ctx, uint8_t *mem, uint32_t num);
void     ps2cell_recomp_vu0_callms(ps2_cpu_t *ctx, uint32_t start_pc);
void     ps2cell_recomp_di(ps2_cpu_t *ctx);
void     ps2cell_recomp_ei(ps2_cpu_t *ctx);

/* PS2 Single-Core EE Execution Serialization (prevents concurrent SMT data races between
 * guest EE threads mutating single-core PS2 C++ heaps/DSG/refcounts during zone streaming!). */
void     ps2cell_ee_cpu_acquire(void);
void     ps2cell_ee_cpu_release(void);
int      ps2cell_ee_cpu_release_all(void);
void     ps2cell_ee_cpu_reacquire(int depth);
void     ps2cell_ee_cpu_yield_if_wanted(void);
int      ps2cell_ee_cpu_owner_tid(void);
int      ps2cell_intr_enabled(void);
extern volatile uint32_t g_ps2cell_ee_cpu_waiters;

uint32_t ps2cell_mmio_rd32(uint32_t addr);
uint64_t ps2cell_mmio_rd64(uint32_t addr);
void     ps2cell_mmio_wr32(uint32_t addr, uint32_t val);
void     ps2cell_mmio_wr64(uint32_t addr, uint64_t val);
void     ps2cell_mmio_wr128(uint32_t addr, uint64_t lo, uint64_t hi);
void     ps2cell_mmio_reset(void);

/* Direct guest-RAM bulk copy helpers (respects PS2CELL_RECOMP_REV_MEM layout). */
void     ps2cell_recomp_mem_write(uint8_t *mem, uint32_t ee_addr, const void *src, size_t len);
void     ps2cell_recomp_mem_read(const uint8_t *mem, uint32_t ee_addr, void *dst, size_t len);

/* Out-of-line slow-path accessors for uncached mirrors (0x20/0x30), Scratchpad (0x70), and MMIO (0x10-0x12).
 * Marking declarations __attribute__((cold)) in callers pushes slow-path call stubs into
 * .text.unlikely (preserving Cell PPU's 32 KB L1 I-cache), while recomp_runtime.c defines
 * PS2CELL_RECOMP_RUNTIME_IMPL so the Scratchpad leaf bodies themselves compile at full -O3! */
#ifdef PS2CELL_RECOMP_RUNTIME_IMPL
#define PS2_RECOMP_COLD_DECL
#else
#define PS2_RECOMP_COLD_DECL __attribute__((cold))
#endif

uint8_t  ps2_ee_rd8_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
uint16_t ps2_ee_rd16_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
uint32_t ps2_ee_rd32_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
uint64_t ps2_ee_rd64_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
float    ps2_ee_rdf32_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
void     ps2_ee_rd128_slow(const uint8_t *mem, uint32_t qa, uint64_t *lo, uint64_t *hi) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr8_slow(uint8_t *mem, uint32_t a, uint8_t v) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr16_slow(uint8_t *mem, uint32_t a, uint16_t v) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr32_slow(uint8_t *mem, uint32_t a, uint32_t v) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr64_slow(uint8_t *mem, uint32_t a, uint64_t v) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wrf32_slow(uint8_t *mem, uint32_t a, float v) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr128_slow(uint8_t *mem, uint32_t qa, uint64_t lo, uint64_t hi) PS2_RECOMP_COLD_DECL;
uint32_t ps2_ee_rd32_u_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr32_u_slow(uint8_t *mem, uint32_t a, uint32_t v) PS2_RECOMP_COLD_DECL;
uint64_t ps2_ee_rd64_u_slow(const uint8_t *mem, uint32_t a) PS2_RECOMP_COLD_DECL;
void     ps2_ee_wr64_u_slow(uint8_t *mem, uint32_t a, uint64_t v) PS2_RECOMP_COLD_DECL;

/* ---------------- Fast Inline Guest Memory Accessors ----------------
 * Address map (PS2 EE physical / KUSEG / uncached mirrors):
 *   0x00000000 - 0x01FFFFFF : 32 MB Main EE RAM (cached)
 *   0x20000000 - 0x21FFFFFF : 32 MB Main EE RAM (uncached mirror)
 *   0x30000000 - 0x31FFFFFF : 32 MB Main EE RAM (uncached accelerated mirror)
 *   0x70000000 - 0x70003FFF : 16 KB Scratchpad RAM
 *   0x10000000 - 0x12FFFFFF : Hardware MMIO (Timers, IPU, GIF, VIF, DMAC, INTC, SIF, GS)
 *
 * In forward mode (PS2CELL_RECOMP_REV_MEM == 0): `mem` points to base of EE RAM.
 * In reversed mode (PS2CELL_RECOMP_REV_MEM == 1): `mem` points to TOP (base + 32 MB),
 * so an access of width W at masked address `a` is a native BE access at `mem - a - W`!
 */

#define PS2_EE_RAM_MASK 0x01FFFFFFu

static inline bool ps2_addr_is_ram(uint32_t a) {
    /* True for 0x00000000-0x01FFFFFF, 0x20000000-0x21FFFFFF, 0x30000000-0x31FFFFFF;
     * strictly FALSE for MMIO (0x10xxxxxx-0x12xxxxxx) and Scratchpad (0x70xxxxxx). */
    return ((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u);
}

static inline bool ps2_addr_is_spr(uint32_t a) {
    return (a & 0xFFFFC000u) == PS2_SCRATCHPAD_VA;
}

static inline bool ps2_addr_is_mmio(uint32_t a) {
    return (a >= 0x10000000u && a < 0x13000000u);
}

/* Forward-mode LE helpers (single-cycle lhbrx/lwbrx/sthbrx/stwbrx on Cell PPU) */
static inline uint16_t ps2_raw_rd16_le(const uint8_t *p) {
    uint16_t v;
    memcpy(&v, p, 2);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap16(v);
#else
    return v;
#endif
}

static inline uint32_t ps2_raw_rd32_le(const uint8_t *p) {
    uint32_t v;
    memcpy(&v, p, 4);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap32(v);
#else
    return v;
#endif
}

static inline uint64_t ps2_raw_rd64_le(const uint8_t *p) {
    uint64_t v;
    memcpy(&v, p, 8);
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap64(v);
#else
    return v;
#endif
}

static inline void ps2_raw_wr16_le(uint8_t *p, uint16_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap16(v);
#endif
    memcpy(p, &v, 2);
}

static inline void ps2_raw_wr32_le(uint8_t *p, uint32_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap32(v);
#endif
    memcpy(p, &v, 4);
}

static inline void ps2_raw_wr64_le(uint8_t *p, uint64_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap64(v);
#endif
    memcpy(p, &v, 8);
}

/* Reversed-mode native BE helpers (zero byte-swap, zero float LHS on BE PPU!) */
static inline uint8_t ps2_rev_rd8(const uint8_t *top, uint32_t a) {
    return *(const uint8_t *)(top - a - 1u);
}
static inline uint16_t ps2_rev_rd16(const uint8_t *top, uint32_t a) {
    return *(const uint16_t *)(top - a - 2u);
}
static inline uint32_t ps2_rev_rd32(const uint8_t *top, uint32_t a) {
    return *(const uint32_t *)(top - a - 4u);
}
static inline uint64_t ps2_rev_rd64(const uint8_t *top, uint32_t a) {
    return *(const uint64_t *)(top - a - 8u);
}
static inline float ps2_rev_rdf32(const uint8_t *top, uint32_t a) {
    /* Direct aligned float load compiles to single lfsx on Cell PPU (zero stack LHS stall!). */
    return *(const float *)(top - a - 4u);
}
static inline void ps2_rev_wr8(uint8_t *top, uint32_t a, uint8_t v) {
    *(uint8_t *)(top - a - 1u) = v;
}
static inline void ps2_rev_wr16(uint8_t *top, uint32_t a, uint16_t v) {
    *(uint16_t *)(top - a - 2u) = v;
}
static inline void ps2_rev_wr32(uint8_t *top, uint32_t a, uint32_t v) {
    *(uint32_t *)(top - a - 4u) = v;
}
static inline void ps2_rev_wr64(uint8_t *top, uint32_t a, uint64_t v) {
    *(uint64_t *)(top - a - 8u) = v;
}
static inline void ps2_rev_wrf32(uint8_t *top, uint32_t a, float v) {
    /* Direct aligned float store compiles to single stfsx on Cell PPU (zero stack LHS stall!). */
    *(float *)(top - a - 4u) = v;
}

/* Unified Tier 1B Guest Memory Accessors (1-compare fast path for 0x00000000-0x01FFFFFF!) */
/* Single-instruction test covering BOTH cached (0x00xxxxxx) AND uncached (0x20xxxxxx)
 * Main EE RAM mirrors (bit 29 allowed, bits 31,30,28..25 must be 0 — strictly excludes
 * MMIO 0x10..0x12 and Scratchpad 0x70!). Eliminates out-of-line slow calls on 0x20xxxxxx! */
static inline uint8_t ps2_ee_rd8(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd8(mem, ma);
#else
        return mem[ma];
#endif
    }
    return ps2_ee_rd8_slow(mem, a);
}

static inline uint16_t ps2_ee_rd16(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd16(mem, ma);
#else
        return ps2_raw_rd16_le(mem + ma);
#endif
    }
    return ps2_ee_rd16_slow(mem, a);
}

static inline uint32_t ps2_ee_rd32(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd32(mem, ma);
#else
        return ps2_raw_rd32_le(mem + ma);
#endif
    }
    return ps2_ee_rd32_slow(mem, a);
}

static inline uint64_t ps2_ee_rd64(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd64(mem, ma);
#else
        return ps2_raw_rd64_le(mem + ma);
#endif
    }
    return ps2_ee_rd64_slow(mem, a);
}

static inline float ps2_ee_rdf32(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rdf32(mem, ma);
#else
        uint32_t bits = ps2_raw_rd32_le(mem + ma);
        float f;
        memcpy(&f, &bits, 4);
        return f;
#endif
    }
    return ps2_ee_rdf32_slow(mem, a);
}

static inline void ps2_ee_wr8(uint8_t *mem, uint32_t a, uint8_t v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr8(mem, ma, v);
#else
        mem[ma] = v;
#endif
        return;
    }
    ps2_ee_wr8_slow(mem, a, v);
}

static inline void ps2_ee_wr16(uint8_t *mem, uint32_t a, uint16_t v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr16(mem, ma, v);
#else
        ps2_raw_wr16_le(mem + ma, v);
#endif
        return;
    }
    ps2_ee_wr16_slow(mem, a, v);
}

static inline void ps2_ee_wr32(uint8_t *mem, uint32_t a, uint32_t v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr32(mem, ma, v);
#else
        ps2_raw_wr32_le(mem + ma, v);
#endif
        return;
    }
    ps2_ee_wr32_slow(mem, a, v);
}

static inline void ps2_ee_wr64(uint8_t *mem, uint32_t a, uint64_t v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr64(mem, ma, v);
#else
        ps2_raw_wr64_le(mem + ma, v);
#endif
        return;
    }
    ps2_ee_wr64_slow(mem, a, v);
}

static inline void ps2_ee_wrf32(uint8_t *mem, uint32_t a, float v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wrf32(mem, ma, v);
#else
        uint32_t bits;
        memcpy(&bits, &v, 4);
        ps2_raw_wr32_le(mem + ma, bits);
#endif
        return;
    }
    ps2_ee_wrf32_slow(mem, a, v);
}

static inline void ps2_ee_rd128(const uint8_t *mem, uint32_t a, uint64_t *lo, uint64_t *hi) {
    uint32_t qa = a & ~15u;
    if (__builtin_expect((qa & 0xDE000000u) == 0u, 1)) {
        uint32_t ma = qa & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        *lo = ps2_rev_rd64(mem, ma);
        *hi = ps2_rev_rd64(mem, ma + 8u);
#else
        *lo = ps2_raw_rd64_le(mem + ma);
        *hi = ps2_raw_rd64_le(mem + ma + 8u);
#endif
        return;
    }
    ps2_ee_rd128_slow(mem, qa, lo, hi);
}

static inline void ps2_ee_wr128(uint8_t *mem, uint32_t a, uint64_t lo, uint64_t hi) {
    uint32_t qa = a & ~15u;
    /* Handle cached (0x00), uncached (0x20), AND UCAB (0x30) MFIFO/DMA quadword writes inline! */
    if (__builtin_expect(((qa & 0xFE000000u) == 0u) || ((qa & 0xEE000000u) == 0x20000000u), 1)) {
        uint32_t ma = qa & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr64(mem, ma, lo);
        ps2_rev_wr64(mem, ma + 8u, hi);
#else
        ps2_raw_wr64_le(mem + ma, lo);
        ps2_raw_wr64_le(mem + ma + 8u, hi);
#endif
        return;
    }
    ps2_ee_wr128_slow(mem, qa, lo, hi);
}

/* Branchless Main-RAM-only accessors (for verified RAM-bound bases such as $sp/$gp).
 * Single rlwinm mask handles both cached 0x00000000-0x01FFFFFF and uncached 0x20/0x30
 * mirrors with zero branches and zero slow-path calls, keeping leaf functions true
 * zero-stack-frame leaves and dramatically shrinking L1 I-cache footprint! */
static inline uint8_t ps2_ram_rd8(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    return ps2_rev_rd8(mem, ma);
#else
    return mem[ma];
#endif
}
static inline uint16_t ps2_ram_rd16(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    return ps2_rev_rd16(mem, ma);
#else
    return ps2_raw_rd16_le(mem + ma);
#endif
}
static inline uint32_t ps2_ram_rd32(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    return ps2_rev_rd32(mem, ma);
#else
    return ps2_raw_rd32_le(mem + ma);
#endif
}
static inline uint64_t ps2_ram_rd64(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    return ps2_rev_rd64(mem, ma);
#else
    return ps2_raw_rd64_le(mem + ma);
#endif
}
static inline float ps2_ram_rdf32(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    return ps2_rev_rdf32(mem, ma);
#else
    uint32_t bits = ps2_raw_rd32_le(mem + ma);
    float f;
    memcpy(&f, &bits, 4);
    return f;
#endif
}
static inline void ps2_ram_rd128(const uint8_t *mem, uint32_t a, uint64_t *lo, uint64_t *hi) {
    uint32_t qa = a & (PS2_EE_RAM_MASK & ~15u);
#if PS2CELL_RECOMP_REV_MEM
    *lo = ps2_rev_rd64(mem, qa);
    *hi = ps2_rev_rd64(mem, qa + 8u);
#else
    *lo = ps2_raw_rd64_le(mem + qa);
    *hi = ps2_raw_rd64_le(mem + qa + 8u);
#endif
}
static inline void ps2_ram_wr8(uint8_t *mem, uint32_t a, uint8_t v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    ps2_rev_wr8(mem, ma, v);
#else
    mem[ma] = v;
#endif
}
static inline void ps2_ram_wr16(uint8_t *mem, uint32_t a, uint16_t v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    ps2_rev_wr16(mem, ma, v);
#else
    ps2_raw_wr16_le(mem + ma, v);
#endif
}
static inline void ps2_ram_wr32(uint8_t *mem, uint32_t a, uint32_t v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    ps2_rev_wr32(mem, ma, v);
#else
    ps2_raw_wr32_le(mem + ma, v);
#endif
}
static inline void ps2_ram_wr64(uint8_t *mem, uint32_t a, uint64_t v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    ps2_rev_wr64(mem, ma, v);
#else
    ps2_raw_wr64_le(mem + ma, v);
#endif
}
static inline void ps2_ram_wrf32(uint8_t *mem, uint32_t a, float v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    ps2_rev_wrf32(mem, ma, v);
#else
    uint32_t bits;
    memcpy(&bits, &v, 4);
    ps2_raw_wr32_le(mem + ma, bits);
#endif
}
static inline void ps2_ram_wr128(uint8_t *mem, uint32_t a, uint64_t lo, uint64_t hi) {
    uint32_t qa = a & (PS2_EE_RAM_MASK & ~15u);
#if PS2CELL_RECOMP_REV_MEM
    ps2_rev_wr64(mem, qa, lo);
    ps2_rev_wr64(mem, qa + 8u, hi);
#else
    ps2_raw_wr64_le(mem + qa, lo);
    ps2_raw_wr64_le(mem + qa + 8u, hi);
#endif
}

/* Fused unaligned 64-bit / 32-bit helpers (for MIPS LDL+LDR / SDL+SDR / LWL+LWR / SWL+SWR pairs).
 * Eliminates Read-Modify-Write + 2x 40-cycle Cell PPU Load-Hit-Store stalls on 4-byte-aligned
 * struct/matrix copies (e.g. 4x4 float matrices) by emitting two clean aligned 32-bit stores! */
static inline uint64_t ps2_ram_rd64_u(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    if (__builtin_expect((ma & 7u) == 0u, 1)) {
        return ps2_rev_rd64(mem, ma);
    }
    if (__builtin_expect((ma & 3u) == 0u, 1)) {
        uint64_t lo = (uint64_t)ps2_rev_rd32(mem, ma);
        uint64_t hi = (uint64_t)ps2_rev_rd32(mem, (ma + 4u) & PS2_EE_RAM_MASK);
        return lo | (hi << 32);
    }
    uint32_t sh = (ma & 7u) * 8u;
    uint64_t w0 = ps2_rev_rd64(mem, ma & ~7u);
    uint64_t w1 = ps2_rev_rd64(mem, ((ma + 7u) & ~7u) & PS2_EE_RAM_MASK);
    return (w0 >> sh) | (w1 << (64u - sh));
#else
    return ps2_raw_rd64_le(mem + ma);
#endif
}

static inline void ps2_ram_wr64_u(uint8_t *mem, uint32_t a, uint64_t v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    if (__builtin_expect((ma & 7u) == 0u, 1)) {
        ps2_rev_wr64(mem, ma, v);
        return;
    }
    if (__builtin_expect((ma & 3u) == 0u, 1)) {
        ps2_rev_wr32(mem, ma, (uint32_t)v);
        ps2_rev_wr32(mem, (ma + 4u) & PS2_EE_RAM_MASK, (uint32_t)(v >> 32));
        return;
    }
    uint32_t sh = (ma & 7u) * 8u;
    uint32_t a0 = ma & ~7u;
    uint32_t a1 = ((ma + 7u) & ~7u) & PS2_EE_RAM_MASK;
    uint64_t w0 = ps2_rev_rd64(mem, a0);
    uint64_t w1 = ps2_rev_rd64(mem, a1);
    ps2_rev_wr64(mem, a0, (w0 & ((1ULL << sh) - 1ULL)) | (v << sh));
    ps2_rev_wr64(mem, a1, (w1 & (~0ULL << sh)) | (v >> (64u - sh)));
#else
    ps2_raw_wr64_le(mem + ma, v);
#endif
}

static inline uint32_t ps2_ram_rd32_u(const uint8_t *mem, uint32_t a) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    if (__builtin_expect((ma & 3u) == 0u, 1)) {
        return ps2_rev_rd32(mem, ma);
    }
    uint32_t sh = (ma & 3u) * 8u;
    uint32_t w0 = ps2_rev_rd32(mem, ma & ~3u);
    uint32_t w1 = ps2_rev_rd32(mem, ((ma + 3u) & ~3u) & PS2_EE_RAM_MASK);
    return (w0 >> sh) | (w1 << (32u - sh));
#else
    return ps2_raw_rd32_le(mem + ma);
#endif
}

static inline void ps2_ram_wr32_u(uint8_t *mem, uint32_t a, uint32_t v) {
    uint32_t ma = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
    if (__builtin_expect((ma & 3u) == 0u, 1)) {
        ps2_rev_wr32(mem, ma, v);
        return;
    }
    uint32_t sh = (ma & 3u) * 8u;
    uint32_t a0 = ma & ~3u;
    uint32_t a1 = ((ma + 3u) & ~3u) & PS2_EE_RAM_MASK;
    uint32_t w0 = ps2_rev_rd32(mem, a0);
    uint32_t w1 = ps2_rev_rd32(mem, a1);
    ps2_rev_wr32(mem, a0, (w0 & ((1u << sh) - 1u)) | (v << sh));
    ps2_rev_wr32(mem, a1, (w1 & (~0u << sh)) | (v >> (32u - sh)));
#else
    ps2_raw_wr32_le(mem + ma, v);
#endif
}

static inline uint64_t ps2_ee_rd64_u(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        return ps2_ram_rd64_u(mem, a);
    }
    return ps2_ee_rd64_u_slow(mem, a);
}

static inline void ps2_ee_wr64_u(uint8_t *mem, uint32_t a, uint64_t v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        ps2_ram_wr64_u(mem, a, v);
        return;
    }
    ps2_ee_wr64_u_slow(mem, a, v);
}

static inline uint32_t ps2_ee_rd32_u(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect((a & 0xDE000000u) == 0u, 1)) {
        return ps2_ram_rd32_u(mem, a);
    }
    return ps2_ee_rd32_u_slow(mem, a);
}

static inline void ps2_ee_wr32_u(uint8_t *mem, uint32_t a, uint32_t v) {
    if (__builtin_expect(((a & 0xFE000000u) == 0u) || ((a & 0xEE000000u) == 0x20000000u), 1)) {
        ps2_ram_wr32_u(mem, a, v);
        return;
    }
    ps2_ee_wr32_u_slow(mem, a, v);
}

/* Zero-memory pure 64-bit register R5900 QFSRV (Quadword Funnel Shift Right Variable).
 * Eliminates 4x 40-cycle Cell PPU stack Load-Hit-Store stalls per QFSRV! */
static inline void ps2_qfsrv(uint64_t rt_lo, uint64_t rt_hi, uint64_t rs_lo, uint64_t rs_hi,
                             uint32_t sa_bits, uint64_t *out_lo, uint64_t *out_hi) {
    uint32_t b = sa_bits & 127u;
    if (b == 0u) {
        *out_lo = rt_lo;
        *out_hi = rt_hi;
    } else if (b < 64u) {
        uint32_t rb = 64u - b;
        *out_lo = (rt_lo >> b) | (rt_hi << rb);
        *out_hi = (rt_hi >> b) | (rs_lo << rb);
    } else if (b == 64u) {
        *out_lo = rt_hi;
        *out_hi = rs_lo;
    } else {
        uint32_t lb = b - 64u;
        uint32_t rb = 64u - lb;
        *out_lo = (rt_hi >> lb) | (rs_lo << rb);
        *out_hi = (rs_lo >> lb) | (rs_hi << rb);
    }
}

/* PS2 R5900 COP1 / VU0 hardware-accurate float division & reciprocal sqrt:
 * R5900 has no NaN/Inf — dividing or RSQRT by ±0.0f yields ±FLT_MAX (0x7F7FFFFF / 0xFF7FFFFF)
 * so 0.0f * rsqrt(0.0f) == 0.0f instead of IEEE-754 0.0f * Inf == NaN (prevents camera/physics
 * NaN poisoning on zero-length Vector::Normalize()). Hot non-zero path is one predicted fcmpu. */
static inline float ps2_div_s(float a, float b) {
    if (__builtin_expect(b == 0.0f, 0)) {
        union { float f; uint32_t u; } ua = { a }, ub = { b }, ur;
        ur.u = ((ua.u ^ ub.u) & 0x80000000u) | 0x7F7FFFFFu;
        return ur.f;
    }
    return a / b;
}

static inline float ps2_rsqrt_s(float a, float b) {
    if (__builtin_expect(b == 0.0f, 0)) {
        union { float f; uint32_t u; } ua = { a }, ur;
        ur.u = (ua.u & 0x80000000u) | 0x7F7FFFFFu;
        return ur.f;
    }
    return a / sqrtf(fabsf(b));
}

/* Clean-room statistical guest-PC profiler & slow-path telemetry */
enum {
    PS2_PROF_STATE_CODE = 0u,
    PS2_PROF_STATE_DMAC = 1u,
    PS2_PROF_STATE_SYNC = 2u,
    PS2_PROF_STATE_SYS  = 3u,
    PS2_PROF_STATE_FLIP = 4u
};

extern volatile uint32_t g_prof_main_state;
extern uint64_t          g_prof_vif_sync_us;
void ps2cell_recomp_prof_start(const ps2_cpu_t *main_ctx);
void ps2cell_recomp_prof_stop(void);
void ps2cell_recomp_prof_on_frame(uint32_t frame_num, uint32_t verts_per_frame,
                                  uint32_t pure_cpu_ms_x10, uint32_t sync_ms_x10);

/* Recompiler microbenchmark (measures ctx-> vs C-locals vs reversed-RAM on real PS3 / QEMU) */
typedef struct ps2_recomp_bench_result {
    uint64_t ticks_ctx_le;
    uint64_t ticks_local_le;
    uint64_t ticks_local_rev;
    uint32_t checksum_ctx_le;
    uint32_t checksum_local_le;
    uint32_t checksum_local_rev;
} ps2_recomp_bench_result_t;

void ps2cell_recomp_run_microbench(uint32_t iterations, ps2_recomp_bench_result_t *out);

/* Clean-Room Tier 1B Standard PS2 Libc Bulk Memory HLE (Fast-ABI, zero byte-swap on REV_MEM!) */
uint64_t ps2cell_hle_memcpy(ps2_cpu_t *ctx, uint8_t *mem, uint64_t dst, uint64_t src, uint64_t len);
uint64_t ps2cell_hle_memset(ps2_cpu_t *ctx, uint8_t *mem, uint64_t dst, uint64_t ch, uint64_t len);

/* Clean-Room Tier 1B Fast-ABI PS2 EE BIOS Syscall Stubs (auto-detected by ps2recomp_cell) */
uint64_t ps2cell_hle_get_thread_id(ps2_cpu_t *ctx, uint8_t *mem);
uint64_t ps2cell_hle_signal_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid);
uint64_t ps2cell_hle_isignal_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid);
uint64_t ps2cell_hle_wait_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid);
uint64_t ps2cell_hle_poll_sema(ps2_cpu_t *ctx, uint8_t *mem, uint64_t sid);
void     ps2cell_hle_flush_cache(ps2_cpu_t *ctx, uint8_t *mem, uint64_t op);
uint64_t ps2cell_hle_gs_get_imr(ps2_cpu_t *ctx, uint8_t *mem);
uint64_t ps2cell_hle_gs_put_imr(ps2_cpu_t *ctx, uint8_t *mem, uint64_t imr);

/* Clean-Room Tier 1B Sony EE SDK libsif HLE Entry Points (auto-detected by ps2recomp_cell) */
void ps2cell_hle_sif_init(void);
void ps2cell_hle_pad_poll_frame(void);
void ps2cell_hle_sceSifInitCmd(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifInitRpc(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifBindRpc(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifCallRpc(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifCheckStatRpc(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifGetOtherData(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifRebootIop(ps2_cpu_t *ctx, uint8_t *mem);
void ps2cell_hle_sceSifSyncIop(ps2_cpu_t *ctx, uint8_t *mem);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_RECOMP_H */
