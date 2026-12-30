#ifndef PS2CELL_MEM_H
#define PS2CELL_MEM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* PS2 hardware memory constants */
#define PS2_EE_RAM_SIZE_DEFAULT   (32u * 1024u * 1024u)
#define PS2_SCRATCHPAD_VA         0x70000000u
#define PS2_SCRATCHPAD_SIZE       (16u * 1024u)
#define PS2_GS_VRAM_SIZE          (4u * 1024u * 1024u)
#define PS2_SPU2_RAM_SIZE         (2u * 1024u * 1024u)

/* PS3 LV2 constraint: PPU thread stacks live at 0xD0000000-0xE0000000 and are
 * UNREACHABLE by SPE MFC DMA. Every SPE/RSX shared buffer must stay below this limit. */
#define PS2CELL_DMA_MAX_EA        0xC0000000ULL

/* Initialize / destroy the 32-bit-safe EE virtual arena & 16 KB Scratchpad RAM. */
int   ps2cell_mem_init(uint32_t ee_arena_bytes);
void  ps2cell_mem_shutdown(void);

/* Arena accessors */
extern uint8_t *g_ps2cell_scratchpad;
uint8_t *ps2cell_ee_ram_base(void);
uint32_t ps2cell_ee_ram_size(void);
uint8_t *ps2cell_scratchpad_base(void);

/* 128-byte aligned DMA-safe allocation inside the EE arena (or heap < 4 GiB). */
void *ps2cell_dma_alloc(size_t align, size_t size);
void  ps2cell_dma_free(void *ptr);

/* Verify an effective address is safe for SPE MFC DMA & 32-bit EE addressing. */
static inline bool ps2cell_ea_is_dma_safe(const void *ptr) {
    uint64_t ea = (uint64_t)(uintptr_t)ptr;
    return ea != 0 && ea < PS2CELL_DMA_MAX_EA;
}

/* Convert between PS2 32-bit EE addresses (including 0x20/0x30 uncached mirrors
 * and 0x70000000 Scratchpad) and host PPU pointers. */
void    *ps2cell_ee_to_host(uint32_t ee_addr);
uint32_t ps2cell_host_to_ee(const void *host_ptr);

/* ---------------------------------------------------------------------------
 * Little-endian stream readers (compiles to single-cycle lwbrx/lhbrx on PPU).
 * Use these whenever reading PS2 ISO9660, RCF, P3D, VAG, RMV, or VIF streams.
 * --------------------------------------------------------------------------- */
static inline uint16_t ps2_rd_le16(const void *p) {
    uint16_t v;
    memcpy(&v, p, sizeof(v));
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap16(v);
#else
    return v;
#endif
}

static inline uint32_t ps2_rd_le32(const void *p) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap32(v);
#else
    return v;
#endif
}

static inline uint64_t ps2_rd_le64(const void *p) {
    uint64_t v;
    memcpy(&v, p, sizeof(v));
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return __builtin_bswap64(v);
#else
    return v;
#endif
}

static inline float ps2_rd_lef32(const void *p) {
    uint32_t bits = ps2_rd_le32(p);
    float f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

static inline void ps2_wr_le32(void *p, uint32_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap32(v);
#endif
    memcpy(p, &v, sizeof(v));
}

static inline void ps2_wr_le64(void *p, uint64_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    v = __builtin_bswap64(v);
#endif
    memcpy(p, &v, sizeof(v));
}

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_MEM_H */
