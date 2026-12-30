#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"

#include <malloc.h>
#include <stdlib.h>
#include <string.h>

static uint8_t *g_ee_ram = NULL;
static uint32_t g_ee_ram_size = 0;
uint8_t *g_ps2cell_scratchpad = NULL;

void *ps2cell_dma_alloc(size_t align, size_t size) {
    if (align < 128u) {
        align = 128u;
    }
    size_t padded = (size + align - 1u) & ~(align - 1u);
    void *ptr = memalign(align, padded);
    if (!ptr) {
        return NULL;
    }
#if defined(PS2CELL_PS3)
    if (!ps2cell_ea_is_dma_safe(ptr)) {
        ps2cell_log("ps2cell_mem: ERROR allocation %p >= 0xC0000000 (unreachable by SPE MFC DMA)\n", ptr);
        free(ptr);
        return NULL;
    }
#endif
    memset(ptr, 0, padded);
    return ptr;
}

void ps2cell_dma_free(void *ptr) {
    free(ptr);
}

int ps2cell_mem_init(uint32_t ee_arena_bytes) {
    if (g_ee_ram != NULL) {
        return 0;
    }
    if (ee_arena_bytes == 0) {
        ee_arena_bytes = PS2_EE_RAM_SIZE_DEFAULT;
    }
    /* 128-byte aligned (Cell cache line & MFC DMA block alignment) */
    g_ee_ram = (uint8_t *)ps2cell_dma_alloc(128u, ee_arena_bytes);
    if (!g_ee_ram) {
        return -1;
    }
    g_ps2cell_scratchpad = (uint8_t *)ps2cell_dma_alloc(128u, PS2_SCRATCHPAD_SIZE);
    if (!g_ps2cell_scratchpad) {
        ps2cell_dma_free(g_ee_ram);
        g_ee_ram = NULL;
        return -1;
    }
    g_ee_ram_size = ee_arena_bytes;
    return 0;
}

void ps2cell_mem_shutdown(void) {
    ps2cell_dma_free(g_ps2cell_scratchpad);
    ps2cell_dma_free(g_ee_ram);
    g_ps2cell_scratchpad = NULL;
    g_ee_ram = NULL;
    g_ee_ram_size = 0;
}

uint8_t *ps2cell_ee_ram_base(void) {
    return g_ee_ram;
}

uint32_t ps2cell_ee_ram_size(void) {
    return g_ee_ram_size;
}

uint8_t *ps2cell_scratchpad_base(void) {
    return g_ps2cell_scratchpad;
}

void *ps2cell_ee_to_host(uint32_t ee_addr) {
    /* PS2 16 KB Scratchpad RAM (0x70000000 - 0x70003FFF) */
    if (ee_addr >= PS2_SCRATCHPAD_VA &&
        ee_addr < (PS2_SCRATCHPAD_VA + PS2_SCRATCHPAD_SIZE)) {
        return g_ps2cell_scratchpad ? (g_ps2cell_scratchpad + (ee_addr - PS2_SCRATCHPAD_VA)) : NULL;
    }
    /* PS2 EE main RAM + uncached mirrors (0x20000000 / 0x30000000) */
    uint32_t masked = ee_addr & 0x0FFFFFFFu;
    if (g_ee_ram && masked < g_ee_ram_size) {
        return g_ee_ram + masked;
    }
    return NULL;
}

uint32_t ps2cell_host_to_ee(const void *host_ptr) {
    if (!host_ptr) {
        return 0;
    }
    const uint8_t *p = (const uint8_t *)host_ptr;
    if (g_ps2cell_scratchpad && p >= g_ps2cell_scratchpad && p < (g_ps2cell_scratchpad + PS2_SCRATCHPAD_SIZE)) {
        return PS2_SCRATCHPAD_VA + (uint32_t)(p - g_ps2cell_scratchpad);
    }
    if (g_ee_ram && p >= g_ee_ram && p < (g_ee_ram + g_ee_ram_size)) {
        return (uint32_t)(p - g_ee_ram);
    }
    /* In native LP64 PS3 source ports, LV2 heap addresses are guaranteed < 0xC0000000. */
    uint64_t ea = (uint64_t)(uintptr_t)host_ptr;
    if (ea < PS2CELL_DMA_MAX_EA) {
        return (uint32_t)ea;
    }
    return 0;
}
