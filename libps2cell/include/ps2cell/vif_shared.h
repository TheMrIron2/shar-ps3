#ifndef PS2CELL_VIF_SHARED_H
#define PS2CELL_VIF_SHARED_H

#include <stdint.h>

/* Shared PPU (LP64) <-> SPE 1 (ILP32) control block for Tier 1 Async VIF1 +
 * SPU-AOT VU1 + SPU-SIMD XGKICK offload.
 *
 * Cache-line ownership split (ZERO false clobbering!):
 *   Bytes   0..95 : PPU-owned (SPE 1 reads via mfc_get, never writes)
 *   Bytes  96..127: SPE 1-owned (SPE 1 publishes via 32-byte mfc_put, PPU reads) */

#define PS2_VIF_IN_RING_BYTES   (4u * 1024u * 1024u) /* 4 MB VIF1 input ring (power of 2) */
#define PS2_VIF_OUT_RING_BYTES  (8u * 1024u * 1024u) /* 8 MB GS output ring (power of 2) */

/* Input ring record types emitted by PPU -> consumed by SPE 1 */
enum {
    PS2_VIF_IN_INLINE  = 1u, /* payload = param0 bytes inline LE VIF1 data (size = 16 + align16(param0)) */
    PS2_VIF_IN_REV_REF = 2u, /* size = 16; param0 = ee_ram_off (16B-aligned), param1 = byte_len (16B-aligned) */
    PS2_VIF_IN_WRAP    = 3u  /* Ring wrap marker: advance in_tail by `size` to offset 0 */
};

typedef struct __attribute__((aligned(16))) ps2_vif_in_hdr {
    uint32_t type;
    uint32_t size;   /* Total record bytes including this 16 B header (multiple of 16) */
    uint32_t param0;
    uint32_t param1;
} ps2_vif_in_hdr_t;

/* Output ring record types emitted by SPE 1 -> consumed by PPU/RSX */
enum {
    PS2_VIF_OUT_DIRECT_GIF = 1u, /* payload = param0 * 16 B raw LE GIF qwords */
    PS2_VIF_OUT_DRAW_VERTS = 2u, /* payload = param0 * 32 B ps2_gs_vertex_t; param1 = prim_type */
    PS2_VIF_OUT_IRQ        = 3u, /* VIF1 IRQ bit set; param0 = active VIF1 MARK value */
    PS2_VIF_OUT_WRAP       = 4u, /* Ring wrap marker: advance out_tail by `size` to offset 0 */
    PS2_VIF_OUT_SET_PRIM   = 5u, /* Update gs->prim = param0, reset gs->vq_count = 0 */
    PS2_VIF_OUT_MARK       = 6u  /* Update PPU VIF1 MARK shadow = param0 in exact stream order */
};

typedef struct __attribute__((aligned(16))) ps2_vif_out_hdr {
    uint32_t type;
    uint32_t size;   /* Total record bytes including this 16 B header (multiple of 16) */
    uint32_t param0;
    uint32_t param1;
} ps2_vif_out_hdr_t;

typedef struct __attribute__((aligned(128))) ps2_vif_shared {
    /* ---- Bytes 0..127: PPU-owned (read-only on SPE 1) ---- */
    uint64_t in_ring_ea;          /* 128-byte aligned VIF1 LE word ring (< 4 GiB) */
    uint64_t out_ring_ea;         /* 128-byte aligned GS output record ring (< 4 GiB) */
    uint32_t in_ring_size;        /* Power-of-2 bytes */
    uint32_t out_ring_size;       /* Power-of-2 bytes */

    volatile uint32_t in_head;    /* Written by PPU (monotonic bytes, multiple of 4) */
    volatile uint32_t out_tail;   /* Written by PPU (monotonic bytes, multiple of 16) */
    volatile uint32_t shutdown_req;
    volatile uint32_t gs_sync_seq;/* Bumped by PPU after PATH3 updates gs_* below */

    volatile uint32_t gs_prmodecont;
    volatile uint32_t gs_fog;
    volatile uint64_t gs_prim;
    volatile uint64_t gs_prmode;
    volatile uint64_t gs_xyoffset[2];
    uint64_t          ee_ram_top_ea; /* Top EA of 32 MB reversed EE RAM (< 4 GiB) for zero-copy REF DMA */
    uint32_t          ee_ram_size;   /* 32 MB */
    uint32_t          rev_mem_mode;  /* 1 = reversed EE RAM */
    uint32_t          _ppu_pad[8];

    /* ---- Bytes 128..255: SPE 1-owned (128 B, full cache line, read-only on PPU) ---- */
    volatile uint32_t in_tail;        /* Written by SPE 1 (monotonic bytes) */
    volatile uint32_t out_head;       /* Written by SPE 1 (monotonic bytes, multiple of 16) */
    volatile uint32_t vif_mark;       /* Latest VIF1 MARK value */
    volatile uint32_t xgkicks_done;   /* Total XGKICKs executed on SPE 1 */
    volatile uint64_t vu1_insns;      /* Total VU1 instructions executed on SPE 1 */
    volatile uint64_t spu_busy_ticks; /* Total active SPU ticks (79.8 MHz) */
    volatile uint64_t spu_vu1_ticks;  /* Pure VU1 AOT execution ticks (excl. XGKICK) */
    volatile uint64_t spu_unp_ticks;  /* Pure VIF1 UNPACK ticks */
    volatile uint64_t spu_xg_ticks;   /* Pure XGKICK + DIRECT_GIF packing ticks */
    volatile uint64_t spu_wait_ticks; /* MFC DMA + out_ring full stall ticks */
    uint64_t          _spu_pad[8];
} ps2_vif_shared_t;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(ps2_vif_in_hdr_t) == 16, "ps2_vif_in_hdr_t must be 16 bytes");
_Static_assert(sizeof(ps2_vif_out_hdr_t) == 16, "ps2_vif_out_hdr_t must be 16 bytes");
_Static_assert(sizeof(ps2_vif_shared_t) == 256, "ps2_vif_shared_t must be 256 bytes");
#endif

#endif /* PS2CELL_VIF_SHARED_H */
