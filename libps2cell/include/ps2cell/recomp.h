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
 * 128-byte aligned so it sits cleanly in PPU L1 cache lines. */
typedef struct ps2_cpu {
    uint64_t     r[32];        /* Low 64 bits of MIPS GPRs r0..r31 (r[0] always 0) */
    uint64_t     r_hi[32];     /* Upper 64 bits of R5900 128-bit GPRs (lq/sq/MMI) */
    uint64_t     hi;           /* Primary HI register (64-bit) */
    uint64_t     lo;           /* Primary LO register (64-bit) */
    uint64_t     hi1;          /* Secondary R5900 HI1 register (MULT1/DIV1/MADD1) */
    uint64_t     lo1;          /* Secondary R5900 LO1 register */
    uint32_t     sa;           /* R5900 funnel shift amount (MTSA/MFSA/QFSRV) */
    uint32_t     pc;           /* Current guest PC (for diagnostics / syscalls) */

    /* COP1 single-precision FPU */
    float        f[32];
    float        f_acc;        /* R5900 FPU accumulator (ADDA.S/MULA.S/MADD.S/MSUB.S) */
    uint32_t     fcr31;        /* Bit 23 = FP condition flag (C) */
    uint32_t     cop0_status;  /* COP0 Status (bit 16 = EIE, bit 0 = IE) */
    uint32_t     cop0_count;   /* COP0 Count cycle counter */

    /* COP2 (VU0 Macro Mode) */
    ps2_vec128_t vf[32];       /* VF00 = {0,0,0,1} */
    float        vu0_acc[4];
    uint32_t     vi[16];       /* VI00 = 0 */
    float        vu0_q;
    float        vu0_p;
    uint32_t     vu0_i;
    uint32_t     vu0_r;
    uint32_t     vu0_mac;
    uint32_t     vu0_status;
    uint32_t     vu0_clip;
    uint32_t     vu0_cmsar0;

    /* Runtime control & counters */
    uint32_t     halt;
    uint32_t     _pad0;
    uint64_t     syscalls_executed;
    uint64_t     indirect_calls;
} __attribute__((aligned(128))) ps2_cpu_t;

/* Recompiled guest function / native hook signature. */
typedef void (*ps2_recomp_fn_t)(ps2_cpu_t *ctx, uint8_t *mem);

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

/* Register a native C hook at guest_pc (overrides any recompiled function at that PC). */
int  ps2cell_recomp_register_hook(uint32_t guest_pc, ps2_recomp_fn_t hook);

/* Bulk register a static table of {guest_pc, fn} entries. */
typedef struct ps2_recomp_entry {
    uint32_t        pc;
    ps2_recomp_fn_t fn;
} ps2_recomp_entry_t;

void ps2cell_recomp_register_table(const ps2_recomp_entry_t *entries, size_t count);

/* Fast direct-indexed dispatch table globals (for inline indirect calls). */
extern ps2_recomp_fn_t *g_ps2_recomp_table;
extern uint32_t         g_ps2_recomp_base;
extern uint32_t         g_ps2_recomp_slots;

/* Out-of-line slow fallback when indirect target is outside table or unregistered. */
void ps2cell_recomp_call_slow(ps2_cpu_t *ctx, uint8_t *mem, uint32_t guest_pc);

static inline void ps2cell_recomp_call(ps2_cpu_t *ctx, uint8_t *mem, uint32_t guest_pc) {
    ctx->indirect_calls++;
    uint32_t idx = (guest_pc - g_ps2_recomp_base) >> 2;
    if (__builtin_expect(idx < g_ps2_recomp_slots && ((guest_pc & 3u) == 0u), 1)) {
        ps2_recomp_fn_t fn = g_ps2_recomp_table[idx];
        if (__builtin_expect(fn != NULL, 1)) {
            fn(ctx, mem);
            return;
        }
    }
    ps2cell_recomp_call_slow(ctx, mem, guest_pc);
}

/* ---------------- EE BIOS Syscall, VU0 Micro-Mode & Hardware MMIO Entry Points ---------------- */

void     ps2cell_recomp_syscall(ps2_cpu_t *ctx, uint8_t *mem, uint32_t num);
void     ps2cell_recomp_vu0_callms(ps2_cpu_t *ctx, uint32_t start_pc);

uint32_t ps2cell_mmio_rd32(uint32_t addr);
uint64_t ps2cell_mmio_rd64(uint32_t addr);
void     ps2cell_mmio_wr32(uint32_t addr, uint32_t val);
void     ps2cell_mmio_wr64(uint32_t addr, uint64_t val);
void     ps2cell_mmio_wr128(uint32_t addr, uint64_t lo, uint64_t hi);
void     ps2cell_mmio_reset(void);

/* Direct guest-RAM bulk copy helpers (respects PS2CELL_RECOMP_REV_MEM layout). */
void     ps2cell_recomp_mem_write(uint8_t *mem, uint32_t ee_addr, const void *src, size_t len);
void     ps2cell_recomp_mem_read(const uint8_t *mem, uint32_t ee_addr, void *dst, size_t len);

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
    uint16_t v;
    memcpy(&v, top - a - 2u, 2);
    return v;
}
static inline uint32_t ps2_rev_rd32(const uint8_t *top, uint32_t a) {
    uint32_t v;
    memcpy(&v, top - a - 4u, 4);
    return v;
}
static inline uint64_t ps2_rev_rd64(const uint8_t *top, uint32_t a) {
    uint64_t v;
    memcpy(&v, top - a - 8u, 8);
    return v;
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

/* Unified Tier 1B Guest Memory Accessors */
static inline uint8_t ps2_ee_rd8(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd8(mem, off);
#else
        return mem[off];
#endif
    }
    if (ps2_addr_is_spr(a)) return ps2cell_scratchpad_base()[a & 0x3FFFu];
    if (ps2_addr_is_mmio(a)) return (uint8_t)(ps2cell_mmio_rd32(a & ~3u) >> ((a & 3u) * 8u));
    return 0;
}

static inline uint16_t ps2_ee_rd16(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd16(mem, off);
#else
        return ps2_raw_rd16_le(mem + off);
#endif
    }
    if (ps2_addr_is_spr(a)) return ps2_raw_rd16_le(ps2cell_scratchpad_base() + (a & 0x3FFFu));
    if (ps2_addr_is_mmio(a)) return (uint16_t)(ps2cell_mmio_rd32(a & ~3u) >> ((a & 2u) * 8u));
    return 0;
}

static inline uint32_t ps2_ee_rd32(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd32(mem, off);
#else
        return ps2_raw_rd32_le(mem + off);
#endif
    }
    if (ps2_addr_is_spr(a)) return ps2_raw_rd32_le(ps2cell_scratchpad_base() + (a & 0x3FFFu));
    if (ps2_addr_is_mmio(a)) return ps2cell_mmio_rd32(a);
    return 0;
}

static inline uint64_t ps2_ee_rd64(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rd64(mem, off);
#else
        return ps2_raw_rd64_le(mem + off);
#endif
    }
    if (ps2_addr_is_spr(a)) return ps2_raw_rd64_le(ps2cell_scratchpad_base() + (a & 0x3FFFu));
    if (ps2_addr_is_mmio(a)) return ps2cell_mmio_rd64(a);
    return 0;
}

static inline float ps2_ee_rdf32(const uint8_t *mem, uint32_t a) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        return ps2_rev_rdf32(mem, off);
#else
        uint32_t bits = ps2_raw_rd32_le(mem + off);
        float f;
        memcpy(&f, &bits, 4);
        return f;
#endif
    }
    uint32_t bits = ps2_ee_rd32(mem, a);
    float f;
    memcpy(&f, &bits, 4);
    return f;
}

static inline void ps2_ee_wr8(uint8_t *mem, uint32_t a, uint8_t v) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr8(mem, off, v);
#else
        mem[off] = v;
#endif
        return;
    }
    if (ps2_addr_is_spr(a)) { ps2cell_scratchpad_base()[a & 0x3FFFu] = v; return; }
    if (ps2_addr_is_mmio(a)) { ps2cell_mmio_wr32(a & ~3u, (uint32_t)v); }
}

static inline void ps2_ee_wr16(uint8_t *mem, uint32_t a, uint16_t v) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr16(mem, off, v);
#else
        ps2_raw_wr16_le(mem + off, v);
#endif
        return;
    }
    if (ps2_addr_is_spr(a)) { ps2_raw_wr16_le(ps2cell_scratchpad_base() + (a & 0x3FFFu), v); return; }
    if (ps2_addr_is_mmio(a)) { ps2cell_mmio_wr32(a & ~3u, (uint32_t)v); }
}

static inline void ps2_ee_wr32(uint8_t *mem, uint32_t a, uint32_t v) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr32(mem, off, v);
#else
        ps2_raw_wr32_le(mem + off, v);
#endif
        return;
    }
    if (ps2_addr_is_spr(a)) { ps2_raw_wr32_le(ps2cell_scratchpad_base() + (a & 0x3FFFu), v); return; }
    if (ps2_addr_is_mmio(a)) { ps2cell_mmio_wr32(a, v); }
}

static inline void ps2_ee_wr64(uint8_t *mem, uint32_t a, uint64_t v) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wr64(mem, off, v);
#else
        ps2_raw_wr64_le(mem + off, v);
#endif
        return;
    }
    if (ps2_addr_is_spr(a)) { ps2_raw_wr64_le(ps2cell_scratchpad_base() + (a & 0x3FFFu), v); return; }
    if (ps2_addr_is_mmio(a)) { ps2cell_mmio_wr64(a, v); }
}

static inline void ps2_ee_wrf32(uint8_t *mem, uint32_t a, float v) {
    if (__builtin_expect(ps2_addr_is_ram(a), 1)) {
        uint32_t off = a & PS2_EE_RAM_MASK;
#if PS2CELL_RECOMP_REV_MEM
        ps2_rev_wrf32(mem, off, v);
#else
        uint32_t bits;
        memcpy(&bits, &v, 4);
        ps2_raw_wr32_le(mem + off, bits);
#endif
        return;
    }
    uint32_t bits;
    memcpy(&bits, &v, 4);
    ps2_ee_wr32(mem, a, bits);
}

static inline void ps2_ee_rd128(const uint8_t *mem, uint32_t a, uint64_t *lo, uint64_t *hi) {
    uint32_t qa = a & ~15u;
    *lo = ps2_ee_rd64(mem, qa);
    *hi = ps2_ee_rd64(mem, qa + 8u);
}

static inline void ps2_ee_wr128(uint8_t *mem, uint32_t a, uint64_t lo, uint64_t hi) {
    uint32_t qa = a & ~15u;
    if (ps2_addr_is_mmio(qa)) {
        ps2cell_mmio_wr128(qa, lo, hi);
        return;
    }
    ps2_ee_wr64(mem, qa, lo);
    ps2_ee_wr64(mem, qa + 8u, hi);
}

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
