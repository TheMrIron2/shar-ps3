#ifndef PS2CELL_VIF_SHARED_H
#define PS2CELL_VIF_SHARED_H

#include <stdint.h>

/* Shared PPU (LP64) <-> SPE 1 (ILP32) control block for Tier 1 VIF1 + Binary VU1 offload.
 * SPE 1 pins all 16 KB VU1 Code Mem + 16 KB VU1 Data Mem permanently inside its 256 KB LS
 * (just like Sony's ps2_netemu SPU2!), pulls VIF1 packets from `in_ring_ea`, runs binary
 * VU1 microcode, and DMA-pushes XGKICK GIF packets into `out_gif_ea`. */

#define PS2_VIF_RING_BYTES     (256u * 1024u)
#define PS2_GIF_OUT_RING_BYTES (512u * 1024u)

typedef struct __attribute__((aligned(128))) ps2_vif_shared {
    uint64_t in_ring_ea;        /* 128-byte aligned VIF1 input ring (< 4 GiB) */
    uint64_t out_gif_ea;        /* 128-byte aligned XGKICK GIF output ring (< 4 GiB) */
    uint32_t in_ring_size;
    uint32_t out_gif_size;

    volatile uint32_t in_head;  /* Written by PPU (bytes) */
    volatile uint32_t in_tail;  /* Written by SPE 1 (bytes) */
    volatile uint32_t out_head; /* Written by SPE 1 (bytes) */
    volatile uint32_t out_tail; /* Written by PPU/SPE 2 (bytes) */

    volatile uint32_t shutdown_req;
    volatile uint32_t packets_done;
    volatile uint32_t xgkicks_done;
    volatile uint32_t vu1_insns_lo;
    volatile uint32_t vu1_insns_hi;
    uint32_t          _pad[15];
} ps2_vif_shared_t;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(ps2_vif_shared_t) == 128, "ps2_vif_shared_t must be exactly 128 bytes");
#endif

#endif /* PS2CELL_VIF_SHARED_H */
