/* Clean-Room PS2 GIF Tag Parser, GS State Shadow, 4 MB Virtual GS VRAM,
 * and Exact PS2 GS Page/Block/Column Unswizzler + CSM1 CLUT Expander.
 * Authored strictly from public PlayStation 2 GS User's Manual specifications. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"

#include <stddef.h>
#include <string.h>

#if defined(__ALTIVEC__) && defined(__BIG_ENDIAN__)
#include <altivec.h>
#undef vector
#undef pixel
#undef bool
#define bool _Bool
#define PS2_GS_USE_ALTIVEC 1
_Static_assert(sizeof(ps2_gs_vertex_t) == 32u, "ps2_gs_vertex_t must be 32 B for VMX128 packing");
_Static_assert(offsetof(ps2_gs_vertex_t, s) == 12u, "ps2_gs_vertex_t.s offset");
_Static_assert(offsetof(ps2_gs_vertex_t, t) == 16u, "ps2_gs_vertex_t.t offset");
_Static_assert(offsetof(ps2_gs_vertex_t, r) == 24u, "ps2_gs_vertex_t.r offset");
_Static_assert(offsetof(ps2_gs_vertex_t, fog) == 28u, "ps2_gs_vertex_t.fog offset");
#else
#define PS2_GS_USE_ALTIVEC 0
#endif

/* ============================================================================
 * Exact PS2 GS VRAM Page/Block/Column Swizzle Tables (Sony GS User's Manual)
 * ============================================================================ */

/* PSMCT32: 64x32 page = 32 blocks of 8x8 pixels */
static const uint8_t k_block_32[32] = {
     0,  1,  4,  5, 16, 17, 20, 21,
     2,  3,  6,  7, 18, 19, 22, 23,
     8,  9, 12, 13, 24, 25, 28, 29,
    10, 11, 14, 15, 26, 27, 30, 31
};

/* Column 32-bit pixel layout inside an 8x2 column (16 pixels = 64 bytes) */
static const uint8_t k_col_32[16] = {
     0,  1,  4,  5,  8,  9, 12, 13,
     2,  3,  6,  7, 10, 11, 14, 15
};

/* PSMT8: 128x64 page = 32 blocks of 16x16 pixels */
static const uint8_t k_block_8[32] = {
     0,  1,  4,  5, 16, 17, 20, 21,
     2,  3,  6,  7, 18, 19, 22, 23,
     8,  9, 12, 13, 24, 25, 28, 29,
    10, 11, 14, 15, 26, 27, 30, 31
};

/* PSMT4: 128x128 page = 32 blocks of 32x16 pixels */
static const uint8_t k_block_4[32] = {
     0,  2,  8, 10,
     1,  3,  9, 11,
     4,  6, 12, 14,
     5,  7, 13, 15,
    16, 18, 24, 26,
    17, 19, 25, 27,
    20, 22, 28, 30,
    21, 23, 29, 31
};

uint32_t ps2_gs_addr_psmct32(uint32_t x, uint32_t y, uint32_t bp_blk, uint32_t bw) {
    if (bw == 0u) bw = 1u;
    uint32_t page = (y >> 5) * bw + (x >> 6);
    uint32_t blk  = bp_blk + (page << 5) + k_block_32[((y >> 3) & 3u) * 8u + ((x >> 3) & 7u)];
    uint32_t col  = (y >> 1) & 3u;
    uint32_t pix  = k_col_32[(y & 1u) * 8u + (x & 7u)];
    return (((blk << 6) + (col << 4) + pix) * 4u) & (PS2_GS_VRAM_SIZE - 1u);
}

uint32_t ps2_gs_addr_psmt8(uint32_t x, uint32_t y, uint32_t bp_blk, uint32_t bw) {
    uint32_t pages_w = (bw + 1u) >> 1;
    if (pages_w == 0u) pages_w = 1u;
    uint32_t page = (y >> 6) * pages_w + (x >> 7);
    uint32_t blk  = bp_blk + (page << 5) + k_block_8[((y >> 4) & 3u) * 8u + ((x >> 4) & 7u)];
    uint32_t col  = (y >> 2) & 3u;
    /* Odd columns swap upper/lower 8-pixel halves in PSMT8 */
    uint32_t cx   = x & 15u;
    uint32_t cy   = y & 3u;
    if (col & 1u) {
        cx ^= 4u;
    }
    uint32_t byte_in_col = ((cx & 8u) ? 32u : 0u) + ((cy & 1u) ? 16u : 0u) +
                           ((cx & 4u) ? 8u : 0u)  + ((cy & 2u) ? 4u : 0u) + (cx & 3u);
    return ((blk << 8) + (col << 6) + byte_in_col) & (PS2_GS_VRAM_SIZE - 1u);
}

uint32_t ps2_gs_addr_psmt4(uint32_t x, uint32_t y, uint32_t bp_blk, uint32_t bw) {
    uint32_t pages_w = (bw + 1u) >> 1;
    if (pages_w == 0u) pages_w = 1u;
    uint32_t page = (y >> 7) * pages_w + (x >> 7);
    uint32_t blk  = bp_blk + (page << 5) + k_block_4[((y >> 4) & 7u) * 4u + ((x >> 5) & 3u)];
    uint32_t col  = (y >> 2) & 3u;
    uint32_t cx   = x & 31u;
    uint32_t cy   = y & 3u;
    if (col & 1u) {
        cx ^= 8u;
    }
    /* Returns nibble index (divide by 2 for byte offset, bit 0 selects low/high nibble) */
    uint32_t nib_in_col = ((cx & 16u) ? 64u : 0u) + ((cy & 1u) ? 32u : 0u) +
                          ((cx & 8u)  ? 16u : 0u) + ((cy & 2u) ? 8u : 0u) + (cx & 7u);
    return ((blk << 9) + (col << 7) + nib_in_col) & ((PS2_GS_VRAM_SIZE * 2u) - 1u);
}

void ps2_gs_vram_write_psmct32(uint8_t *vram, uint32_t bp, uint32_t bw,
                               uint32_t x, uint32_t y, uint32_t rgba_le) {
    uint32_t addr = ps2_gs_addr_psmct32(x, y, bp, bw);
    ps2_wr_le32(vram + addr, rgba_le);
}

uint32_t ps2_gs_vram_read_psmct32(const uint8_t *vram, uint32_t bp, uint32_t bw,
                                  uint32_t x, uint32_t y) {
    uint32_t addr = ps2_gs_addr_psmct32(x, y, bp, bw);
    return ps2_rd_le32(vram + addr);
}

void ps2_gs_vram_write_psmt8(uint8_t *vram, uint32_t bp, uint32_t bw,
                             uint32_t x, uint32_t y, uint8_t idx) {
    uint32_t addr = ps2_gs_addr_psmt8(x, y, bp, bw);
    vram[addr] = idx;
}

uint8_t ps2_gs_vram_read_psmt8(const uint8_t *vram, uint32_t bp, uint32_t bw,
                               uint32_t x, uint32_t y) {
    uint32_t addr = ps2_gs_addr_psmt8(x, y, bp, bw);
    return vram[addr];
}

void ps2_gs_vram_write_psmt4(uint8_t *vram, uint32_t bp, uint32_t bw,
                             uint32_t x, uint32_t y, uint8_t idx4) {
    uint32_t nib = ps2_gs_addr_psmt4(x, y, bp, bw);
    uint32_t byte_addr = nib >> 1;
    if (nib & 1u) {
        vram[byte_addr] = (uint8_t)((vram[byte_addr] & 0x0Fu) | ((idx4 & 0x0Fu) << 4));
    } else {
        vram[byte_addr] = (uint8_t)((vram[byte_addr] & 0xF0u) | (idx4 & 0x0Fu));
    }
}

uint8_t ps2_gs_vram_read_psmt4(const uint8_t *vram, uint32_t bp, uint32_t bw,
                               uint32_t x, uint32_t y) {
    uint32_t nib = ps2_gs_addr_psmt4(x, y, bp, bw);
    uint8_t b = vram[nib >> 1];
    return (nib & 1u) ? (uint8_t)(b >> 4) : (uint8_t)(b & 0x0Fu);
}

/* CSM1 CLUT index swizzle: PS2 swaps blocks [8..15] <-> [16..23] inside every 32 entries! */
static inline uint32_t csm1_swizzle_index(uint32_t idx) {
    return (idx & 0xE7u) | ((idx & 0x08u) << 1) | ((idx & 0x10u) >> 1);
}

static uint32_t read_clut_csm1_rgba8(const uint8_t *vram, uint32_t cbp, uint32_t cpsm,
                                     uint32_t csa, uint32_t idx, bool is_8bit) {
    uint32_t entry = is_8bit ? idx : ((csa & 15u) * 16u + (idx & 15u));
    uint32_t swz = (is_8bit || csa != 0u) ? csm1_swizzle_index(entry) : entry;
    uint32_t cx, cy;
    if (is_8bit || csa != 0u) {
        cx = swz & 15u;
        cy = swz >> 4;
    } else {
        cx = swz & 7u;
        cy = swz >> 3;
    }
    if (cpsm == 0u) { /* PSMCT32 (CBP is in 64-word blocks directly!) */
        return ps2_gs_vram_read_psmct32(vram, cbp, 1u, cx, cy);
    }
    /* PSMCT16 / PSMCT16S: expand RGB5A1 to RGBA8888 */
    uint32_t raw32 = ps2_gs_vram_read_psmct32(vram, cbp, 1u, cx >> 1, cy);
    uint16_t p16 = (cx & 1u) ? (uint16_t)(raw32 >> 16) : (uint16_t)(raw32 & 0xFFFFu);
    uint32_t r = ((p16 >> 0) & 31u) << 3;
    uint32_t g = ((p16 >> 5) & 31u) << 3;
    uint32_t b = ((p16 >> 10) & 31u) << 3;
    uint32_t a = (p16 & 0x8000u) ? 0x80u : 0x00u;
    return r | (g << 8) | (b << 16) | (a << 24);
}

int ps2_gs_decode_tex0_rgba8(const uint8_t *vram, uint64_t tex0,
                             uint32_t *out_rgba, uint32_t max_pixels) {
    if (!vram || !out_rgba) return -1;

    uint32_t tbp0 = (uint32_t)(tex0 & 0x3FFFu);        /* Block addr (64 words/blk) */
    uint32_t tbw  = (uint32_t)((tex0 >> 14) & 0x3Fu);  /* Buffer width in 64px units */
    uint32_t psm  = (uint32_t)((tex0 >> 20) & 0x3Fu);
    uint32_t tw   = 1u << ((tex0 >> 26) & 0xFu);
    uint32_t th   = 1u << ((tex0 >> 30) & 0xFu);
    uint32_t cbp  = (uint32_t)((tex0 >> 37) & 0x3FFFu);
    uint32_t cpsm = (uint32_t)((tex0 >> 51) & 0xFu);
    uint32_t csa  = (uint32_t)((tex0 >> 56) & 0x1Fu);

    if (tw > 1024u) tw = 1024u;
    if (th > 1024u) th = 1024u;
    if (tw * th > max_pixels) return -2;

    if (psm == 0x00u) { /* PSMCT32 */
        for (uint32_t y = 0; y < th; ++y) {
            uint32_t *row = out_rgba + y * tw;
            for (uint32_t x = 0; x < tw; ++x) {
                row[x] = ps2_gs_vram_read_psmct32(vram, tbp0, tbw, x, y);
            }
        }
    } else if (psm == 0x01u) { /* PSMCT24 */
        for (uint32_t y = 0; y < th; ++y) {
            uint32_t *row = out_rgba + y * tw;
            for (uint32_t x = 0; x < tw; ++x) {
                row[x] = (ps2_gs_vram_read_psmct32(vram, tbp0, tbw, x, y) & 0x00FFFFFFu) | 0x80000000u;
            }
        }
    } else if (psm == 0x02u || psm == 0x0Au) { /* PSMCT16 / PSMCT16S */
        for (uint32_t y = 0; y < th; ++y) {
            uint32_t *row = out_rgba + y * tw;
            for (uint32_t x = 0; x < tw; ++x) {
                uint32_t raw32 = ps2_gs_vram_read_psmct32(vram, tbp0, tbw, x >> 1, y);
                uint16_t p16 = (x & 1u) ? (uint16_t)(raw32 >> 16) : (uint16_t)(raw32 & 0xFFFFu);
                uint32_t r = ((p16 >> 0) & 31u) << 3;
                uint32_t g = ((p16 >> 5) & 31u) << 3;
                uint32_t b = ((p16 >> 10) & 31u) << 3;
                uint32_t a = (p16 & 0x8000u) ? 0x80u : 0x00u;
                row[x] = r | (g << 8) | (b << 16) | (a << 24);
            }
        }
    } else if (psm == 0x13u) { /* PSMT8 (pre-unpack 256-entry CSM1 CLUT once -> 15x faster!) */
        uint32_t clut[256];
        for (uint32_t i = 0; i < 256u; ++i) {
            clut[i] = read_clut_csm1_rgba8(vram, cbp, cpsm, csa, i, true);
        }
        uint32_t pages_w = (tbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        for (uint32_t y = 0; y < th; ++y) {
            uint32_t *row = out_rgba + y * tw;
            uint32_t py = (y >> 6) * pages_w;
            uint32_t by = ((y >> 4) & 3u) * 8u;
            uint32_t col = (y >> 2) & 3u;
            uint32_t cy  = y & 3u;
            uint32_t cy_off = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
            uint32_t xor_odd = (col & 1u) ? 4u : 0u;
            for (uint32_t x = 0; x < tw; ++x) {
                uint32_t page = py + (x >> 7);
                uint32_t blk  = tbp0 + (page << 5) + k_block_8[by + ((x >> 4) & 7u)];
                uint32_t cx   = (x & 15u) ^ xor_odd;
                uint32_t addr = ((blk << 8) + cy_off + ((cx & 8u) ? 32u : 0u) +
                                 ((cx & 4u) ? 8u : 0u) + (cx & 3u)) & (PS2_GS_VRAM_SIZE - 1u);
                row[x] = clut[vram[addr]];
            }
        }
    } else if (psm == 0x14u) { /* PSMT4 (pre-unpack 16-entry CSM1 CLUT once) */
        uint32_t clut[16];
        for (uint32_t i = 0; i < 16u; ++i) {
            clut[i] = read_clut_csm1_rgba8(vram, cbp, cpsm, csa, i, false);
        }
        for (uint32_t y = 0; y < th; ++y) {
            uint32_t *row = out_rgba + y * tw;
            for (uint32_t x = 0; x < tw; ++x) {
                uint8_t idx = ps2_gs_vram_read_psmt4(vram, tbp0, tbw, x, y);
                row[x] = clut[idx & 15u];
            }
        }
    } else {
        for (uint32_t i = 0; i < tw * th; ++i) out_rgba[i] = 0xFF00FFFFu;
    }
    return (int)(tw * th);
}

void ps2_gs_decode_psmct32_rect_argb8(const uint8_t *vram, uint32_t bp_blk, uint32_t bw,
                                      uint32_t w, uint32_t h, uint32_t *out_argb) {
    if (!vram || !out_argb || w == 0u || h == 0u) return;
    if (bw == 0u) bw = 1u;
    /* Unswizzle 8 pixels per 8x2 PSMCT32 column (one block lookup per 8 pixels!) */
    for (uint32_t y = 0; y < h; ++y) {
        uint32_t *dst = out_argb + y * w;
        uint32_t py   = (y >> 5) * bw;
        uint32_t by   = ((y >> 3) & 3u) * 8u;
        uint32_t col  = (y >> 1) & 3u;
        uint32_t odd  = y & 1u;
        uint32_t x    = 0u;
        for (; x + 8u <= w; x += 8u) {
            uint32_t page = py + (x >> 6);
            uint32_t blk  = bp_blk + (page << 5) + k_block_32[by + ((x >> 3) & 7u)];
            uint32_t base = (((blk << 6) + (col << 4)) * 4u) & (PS2_GS_VRAM_SIZE - 1u);
            const uint32_t *src = (const uint32_t *)(vram + base);
            uint32_t o = odd ? 2u : 0u;
            uint32_t p0 = src[o + 0u],  p1 = src[o + 1u];
            uint32_t p2 = src[o + 4u],  p3 = src[o + 5u];
            uint32_t p4 = src[o + 8u],  p5 = src[o + 9u];
            uint32_t p6 = src[o + 12u], p7 = src[o + 13u];
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
            /* Guest PS2 LE RGBA bytes [R,G,B,A] read as BE 0xRRGGBBAA -> >>8 | 0xFF000000 = 0xFFRRGGBB */
            dst[x + 0u] = (p0 >> 8) | 0xFF000000u;
            dst[x + 1u] = (p1 >> 8) | 0xFF000000u;
            dst[x + 2u] = (p2 >> 8) | 0xFF000000u;
            dst[x + 3u] = (p3 >> 8) | 0xFF000000u;
            dst[x + 4u] = (p4 >> 8) | 0xFF000000u;
            dst[x + 5u] = (p5 >> 8) | 0xFF000000u;
            dst[x + 6u] = (p6 >> 8) | 0xFF000000u;
            dst[x + 7u] = (p7 >> 8) | 0xFF000000u;
#else
            dst[x + 0u] = 0xFF000000u | ((p0 & 0xFFu) << 16) | (p0 & 0xFF00u) | ((p0 >> 16) & 0xFFu);
            dst[x + 1u] = 0xFF000000u | ((p1 & 0xFFu) << 16) | (p1 & 0xFF00u) | ((p1 >> 16) & 0xFFu);
            dst[x + 2u] = 0xFF000000u | ((p2 & 0xFFu) << 16) | (p2 & 0xFF00u) | ((p2 >> 16) & 0xFFu);
            dst[x + 3u] = 0xFF000000u | ((p3 & 0xFFu) << 16) | (p3 & 0xFF00u) | ((p3 >> 16) & 0xFFu);
            dst[x + 4u] = 0xFF000000u | ((p4 & 0xFFu) << 16) | (p4 & 0xFF00u) | ((p4 >> 16) & 0xFFu);
            dst[x + 5u] = 0xFF000000u | ((p5 & 0xFFu) << 16) | (p5 & 0xFF00u) | ((p5 >> 16) & 0xFFu);
            dst[x + 6u] = 0xFF000000u | ((p6 & 0xFFu) << 16) | (p6 & 0xFF00u) | ((p6 >> 16) & 0xFFu);
            dst[x + 7u] = 0xFF000000u | ((p7 & 0xFFu) << 16) | (p7 & 0xFF00u) | ((p7 >> 16) & 0xFFu);
#endif
        }
        for (; x < w; ++x) {
            uint32_t c = ps2_gs_vram_read_psmct32(vram, bp_blk, bw, x, y);
            dst[x] = 0xFF000000u | ((c & 0xFFu) << 16) | (c & 0xFF00u) | ((c >> 16) & 0xFFu);
        }
    }
}

/* ============================================================================
 * GIF Tag Parser & GS Context Shadow + Primitive Assembly
 * ============================================================================ */

void ps2_gs_flush_batch(ps2_gs_t *gs) {
    if (!gs || gs->batch_count == 0u) return;
    if (gs->draw_cb) {
        gs->draw_cb(gs, gs->batch, gs->batch_count, gs->batch_prim, gs->draw_user);
    }
    gs->batch_count = 0u;
}

static inline void gs_reserve_batch(ps2_gs_t *gs, uint32_t needed) {
    if (gs->batch_count + needed > PS2_GS_BATCH_MAX_VERTS) {
        ps2_gs_flush_batch(gs);
    }
}

static inline void gs_push_vertex(ps2_gs_t *gs, const ps2_gs_vertex_t *v) {
    gs->batch[gs->batch_count++] = *v;
}

static void gs_kick_vertex(ps2_gs_t *gs, uint32_t raw_x, uint32_t raw_y, uint32_t raw_z, bool no_draw) {
    /* Hardware PS2 GS: when PRMODECONT == 0, attribute bits come from PRMODE instead of PRIM! */
    uint64_t attr      = gs->prmodecont ? gs->prim : gs->prmode;
    uint8_t  prim_type = (uint8_t)(gs->prim & 7u);
    uint8_t  ctxt      = (uint8_t)((attr >> 9) & 1u);
    uint64_t xyofs     = gs->xyoffset[ctxt];
    int32_t  ofx       = (int32_t)(xyofs & 0xFFFFu);
    int32_t  ofy       = (int32_t)((xyofs >> 32) & 0xFFFFu);

    ps2_gs_vertex_t v;
    v.x = (float)((int32_t)raw_x - ofx) * (1.0f / 16.0f);
    v.y = (float)((int32_t)raw_y - ofy) * (1.0f / 16.0f);
    v.z = (float)raw_z;

    bool fst = ((attr >> 8) & 1u) != 0u;
    if (fst) {
        v.s = (float)(gs->uv & 0x3FFFu) * (1.0f / 16.0f);
        v.t = (float)((gs->uv >> 16) & 0x3FFFu) * (1.0f / 16.0f);
        v.q = 1.0f;
    } else {
        union { uint32_t u; float f; } su, tu, qu;
        su.u = (uint32_t)(gs->st & 0xFFFFFFFFu);
        tu.u = (uint32_t)(gs->st >> 32);
        qu.u = (uint32_t)(gs->rgbaq >> 32);
        v.s = su.f;
        v.t = tu.f;
        v.q = qu.f;
    }

    v.r = (uint8_t)(gs->rgbaq & 0xFFu);
    v.g = (uint8_t)((gs->rgbaq >> 8) & 0xFFu);
    v.b = (uint8_t)((gs->rgbaq >> 16) & 0xFFu);
    v.a = (uint8_t)((gs->rgbaq >> 24) & 0xFFu);
    v.fog = gs->fog;
    v.prim_type = prim_type;
    v.ctxt = ctxt;
    v.flags = (uint8_t)((fst ? 1u : 0u) |
                        (((attr >> 4) & 1u) << 1) |
                        (((attr >> 6) & 1u) << 2) |
                        (((attr >> 3) & 1u) << 3));

    gs->verts_kicked++;

    /* Shift into 3-vertex primitive queue */
    if (prim_type == 5u && gs->vq_count >= 3u) {
        /* TRIFAN keeps vq[0] anchored once the first triangle (v0,v1,v2) has been formed */
        gs->vq[1] = gs->vq[2];
        gs->vq[2] = v;
        gs->vq_count = 3u;
    } else if (gs->vq_count < 3u) {
        gs->vq[gs->vq_count++] = v;
    } else {
        gs->vq[0] = gs->vq[1];
        gs->vq[1] = gs->vq[2];
        gs->vq[2] = v;
    }

    /* On PS2 GS hardware, independent primitives (POINT/LINE/TRIANGLE/SPRITE) STILL advance
     * and reset the vertex queue modulo counter on ADC=1 (no_draw) — ADC=1 only suppresses
     * rasterizing that primitive, NEVER leaves vq_count full to corrupt subsequent primitives! */
    if (!no_draw) {
        if (gs->batch_count > 0u && gs->batch_prim != prim_type) {
            ps2_gs_flush_batch(gs);
        }
        gs->batch_prim = prim_type;
    }

    switch (prim_type) {
        case 0: /* POINT */
            if (!no_draw) {
                gs_reserve_batch(gs, 1u);
                gs_push_vertex(gs, &v);
                gs->prims_drawn++;
            }
            gs->vq_count = 0u;
            break;
        case 1: /* LINE */
            if (gs->vq_count >= 2u) {
                if (!no_draw) {
                    gs_reserve_batch(gs, 2u);
                    gs_push_vertex(gs, &gs->vq[0]);
                    gs_push_vertex(gs, &gs->vq[1]);
                    gs->prims_drawn++;
                }
                gs->vq_count = 0u;
            }
            break;
        case 2: /* LINESTRIP */
            if (!no_draw && gs->vq_count >= 2u) {
                gs_reserve_batch(gs, 2u);
                gs_push_vertex(gs, &gs->vq[gs->vq_count - 2u]);
                gs_push_vertex(gs, &gs->vq[gs->vq_count - 1u]);
                gs->prims_drawn++;
            }
            break;
        case 3: /* TRIANGLE */
            if (gs->vq_count >= 3u) {
                if (!no_draw) {
                    gs_reserve_batch(gs, 3u);
                    gs_push_vertex(gs, &gs->vq[0]);
                    gs_push_vertex(gs, &gs->vq[1]);
                    gs_push_vertex(gs, &gs->vq[2]);
                    gs->prims_drawn++;
                }
                gs->vq_count = 0u;
            }
            break;
        case 4: /* TRISTRIP */
        case 5: /* TRIFAN */
            if (!no_draw && gs->vq_count >= 3u) {
                gs_reserve_batch(gs, 3u);
                gs_push_vertex(gs, &gs->vq[0]);
                gs_push_vertex(gs, &gs->vq[1]);
                gs_push_vertex(gs, &gs->vq[2]);
                gs->prims_drawn++;
            }
            break;
        case 6: /* SPRITE (2 vertices -> 2 triangles; PS2 GS uses 2nd vertex RGBA/Z across entire sprite) */
            if (gs->vq_count >= 2u) {
                if (!no_draw) {
                    ps2_gs_vertex_t a = gs->vq[0];
                    ps2_gs_vertex_t b = gs->vq[1];
                    a.r = b.r; a.g = b.g; a.b = b.b; a.a = b.a; a.z = b.z;
                    ps2_gs_vertex_t tr = b; tr.y = a.y; tr.t = a.t;
                    ps2_gs_vertex_t bl = b; bl.x = a.x; bl.s = a.s;
                    gs_reserve_batch(gs, 6u);
                    gs_push_vertex(gs, &a);  gs_push_vertex(gs, &tr); gs_push_vertex(gs, &b);
                    gs_push_vertex(gs, &a);  gs_push_vertex(gs, &b);  gs_push_vertex(gs, &bl);
                    gs->prims_drawn++;
                }
                gs->vq_count = 0u;
            }
            break;
        default:
            break;
    }
}

uint64_t g_prof_gif_img_us = 0ULL;

static uint64_t gs_hash_linear_bytes(const uint8_t *buf, uint32_t byte_len) {
    /* Fast rotate-XOR 64-bit hash (sampled every 16 B for >4 KB textures, single final mulld) */
    uint32_t step64 = (byte_len > 4096u) ? 2u : 1u;
    uint64_t h0 = 0xCBF29CE484222325ULL ^ (uint64_t)byte_len;
    uint64_t h1 = 0xA5A5A5A55A5A5A5AULL ^ ((uint64_t)byte_len << 32);
    const uint64_t *p64 = (const uint64_t *)buf;
    uint32_t n64 = byte_len >> 3;
    uint32_t i = 0u;
    for (; i + step64 < n64; i += step64 * 2u) {
        h0 = ((h0 << 7) | (h0 >> 57)) ^ p64[i];
        h1 = ((h1 << 13) | (h1 >> 51)) ^ p64[i + step64];
    }
    for (; i < n64; i += step64) {
        h0 = ((h0 << 7) | (h0 >> 57)) ^ p64[i];
    }
    uint64_t h = (h0 ^ ((h1 << 29) | (h1 >> 35))) * 0x9E3779B97F4A7C15ULL;
    h ^= (h >> 32);
    return h ? h : 1ULL;
}

static void gs_swizzle_linear_to_vram(uint8_t *vram, uint32_t dbp, uint32_t dbw, uint32_t dpsm,
                                      uint32_t rrw, uint32_t rrh, const uint8_t *src, uint32_t byte_len) {
    uint32_t n_qwords = byte_len >> 4;
    uint32_t tx = 0u, ty = 0u;
    if (dpsm == 0x13u) { /* PSMT8 */
        uint32_t pages_w = (dbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        uint32_t y = 0u, py = 0u, by = 0u, col = 0u, cy = 0u;
        uint32_t cy_off = 0u, xor_odd = 0u, off0 = 0u, off1 = 8u;
        for (uint32_t q = 0; q < n_qwords && ty < rrh; ++q) {
            const uint8_t *qw = src + q * 16u;
            if ((tx & 15u) == 0u && tx + 16u <= rrw) {
                uint32_t blk = dbp + ((py + (tx >> 7)) << 5) + k_block_8[by + ((tx >> 4) & 7u)];
                uint8_t *dst_b = vram + (((blk << 8) + cy_off) & (PS2_GS_VRAM_SIZE - 1u));
                const uint32_t *sw = (const uint32_t *)qw;
                *(uint32_t *)(dst_b + off0)       = sw[0];
                *(uint32_t *)(dst_b + off1)       = sw[1];
                *(uint32_t *)(dst_b + 32u + off0) = sw[2];
                *(uint32_t *)(dst_b + 32u + off1) = sw[3];
                tx += 16u;
                if (tx >= rrw) {
                    tx = 0u; ty++;
                    y = ty; py = (y >> 6) * pages_w; by = ((y >> 4) & 3u) * 8u;
                    col = (y >> 2) & 3u; cy = y & 3u;
                    cy_off = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                    xor_odd = (col & 1u) ? 4u : 0u;
                    off0 = xor_odd ? 8u : 0u; off1 = xor_odd ? 0u : 8u;
                }
            } else {
                for (uint32_t p = 0; p < 16u && ty < rrh; ++p) {
                    uint32_t blk = dbp + ((py + (tx >> 7)) << 5) + k_block_8[by + ((tx >> 4) & 7u)];
                    uint32_t cx = (tx & 15u) ^ xor_odd;
                    uint32_t addr = ((blk << 8) + cy_off + ((cx & 8u) ? 32u : 0u) +
                                     ((cx & 4u) ? 8u : 0u) + (cx & 3u)) & (PS2_GS_VRAM_SIZE - 1u);
                    vram[addr] = qw[p];
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = ty; py = (y >> 6) * pages_w; by = ((y >> 4) & 3u) * 8u;
                        col = (y >> 2) & 3u; cy = y & 3u;
                        cy_off = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                        xor_odd = (col & 1u) ? 4u : 0u;
                        off0 = xor_odd ? 8u : 0u; off1 = xor_odd ? 0u : 8u;
                    }
                }
            }
        }
    } else if (dpsm == 0x14u) { /* PSMT4 */
        uint32_t pages_w = (dbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        uint32_t y = 0u, py = 0u, by = 0u, col = 0u, cy = 0u;
        uint32_t cy_byte = 0u, odd = 0u, off0 = 0u, off1 = 8u;
        for (uint32_t q = 0; q < n_qwords && ty < rrh; ++q) {
            const uint8_t *qw = src + q * 16u;
            if ((tx & 31u) == 0u && tx + 32u <= rrw) {
                uint32_t blk = dbp + ((py + (tx >> 7)) << 5) + k_block_4[by + ((tx >> 5) & 3u)];
                uint8_t *dst_b = vram + (((blk << 8) + cy_byte) & (PS2_GS_VRAM_SIZE - 1u));
                const uint32_t *sw = (const uint32_t *)qw;
                *(uint32_t *)(dst_b + off0)       = sw[0];
                *(uint32_t *)(dst_b + off1)       = sw[1];
                *(uint32_t *)(dst_b + 32u + off0) = sw[2];
                *(uint32_t *)(dst_b + 32u + off1) = sw[3];
                tx += 32u;
                if (tx >= rrw) {
                    tx = 0u; ty++;
                    y = ty; py = (y >> 7) * pages_w; by = ((y >> 4) & 7u) * 4u;
                    col = (y >> 2) & 3u; cy = y & 3u;
                    cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                    odd = col & 1u; off0 = odd ? 8u : 0u; off1 = odd ? 0u : 8u;
                }
            } else {
                for (uint32_t p = 0; p < 16u && ty < rrh; ++p) {
                    uint8_t b = qw[p];
                    ps2_gs_vram_write_psmt4(vram, dbp, dbw, tx, ty, b & 0x0Fu);
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = ty; py = (y >> 7) * pages_w; by = ((y >> 4) & 7u) * 4u;
                        col = (y >> 2) & 3u; cy = y & 3u;
                        cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                        odd = col & 1u; off0 = odd ? 8u : 0u; off1 = odd ? 0u : 8u;
                    }
                    if (ty >= rrh) break;
                    ps2_gs_vram_write_psmt4(vram, dbp, dbw, tx, ty, b >> 4);
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = ty; py = (y >> 7) * pages_w; by = ((y >> 4) & 7u) * 4u;
                        col = (y >> 2) & 3u; cy = y & 3u;
                        cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                        odd = col & 1u; off0 = odd ? 8u : 0u; off1 = odd ? 0u : 8u;
                    }
                }
            }
        }
    }
}

static void gs_detach_lazy_slot_pages(ps2_gs_t *gs, int32_t sid) {
    ps2_gs_lazy_slot_t *s = &gs->lazy_slots[sid];
    for (uint32_t py = 0u; py < s->py_count && py < 32u; ++py) {
        for (uint32_t px = 0u; px < s->px_count && px < 32u; ++px) {
            uint32_t pg = (s->page_start + py * s->stride_p + px) & 511u;
            if (gs->lazy_page_owner[pg] == (int16_t)sid) {
                gs->lazy_page_owner[pg] = -1;
            }
        }
    }
}

static void gs_reverse_bytes_inplace(uint8_t *buf, uint32_t len) {
    uint64_t *lo = (uint64_t *)buf;
    uint64_t *hi = (uint64_t *)(buf + len) - 1;
    while (lo < hi) {
        uint64_t a = __builtin_bswap64(*lo);
        uint64_t b = __builtin_bswap64(*hi);
        *lo++ = b;
        *hi-- = a;
    }
    if (lo == hi) {
        *lo = __builtin_bswap64(*lo);
    }
}

static void gs_reverse_bytes_copy(uint8_t *dst, const uint8_t *src, uint32_t len) {
    const uint64_t *s = (const uint64_t *)(src + len);
    uint64_t *d = (uint64_t *)dst;
    uint32_t n64 = len >> 3;
    for (uint32_t i = 0u; i < n64; ++i) {
        *d++ = __builtin_bswap64(*--s);
    }
}

static void gs_materialize_slot_idx(ps2_gs_t *gs, int32_t sid) {
    if (!gs || !gs->lazy_ring || sid < 0 || sid >= (int32_t)PS2_GS_LAZY_MAX_SLOTS) return;
    ps2_gs_lazy_slot_t *s = &gs->lazy_slots[sid];
    if (!s->valid || s->materialized) {
        gs_detach_lazy_slot_pages(gs, sid);
        return;
    }
    if (s->bytes_written > 0u) {
        if (s->skipped_copy && s->ext_rev_src) {
            /* Materialize directly from reversed EE RAM into static scratch without mutating EE RAM! */
            static uint8_t s_mat_scratch[256u * 1024u] __attribute__((aligned(16)));
            uint32_t n = (s->bytes_written <= sizeof(s_mat_scratch)) ? s->bytes_written : (uint32_t)sizeof(s_mat_scratch);
            gs_reverse_bytes_copy(s_mat_scratch, s->ext_rev_src, n);
            gs_swizzle_linear_to_vram(gs->vram, s->dbp, s->dbw, s->dpsm, s->rrw, s->rrh,
                                      s_mat_scratch, n);
        } else {
            uint8_t *base = gs->lazy_ring + s->ring_ofs;
            if (s->reversed) {
                gs_reverse_bytes_inplace(base, s->bytes_written);
                s->reversed = 0u;
            }
            gs_swizzle_linear_to_vram(gs->vram, s->dbp, s->dbw, s->dpsm, s->rrw, s->rrh,
                                      base, s->bytes_written);
        }
    }
    s->materialized = 1u;
    gs_detach_lazy_slot_pages(gs, sid);
}

void ps2_gs_note_cached_pixel_hash(ps2_gs_t *gs, uint64_t linear_hash) {
    if (!gs || linear_hash == 0ULL) return;
    uint32_t set = (uint32_t)(linear_hash & (PS2_GS_KNOWN_HASH_SETS - 1u));
    if (gs->known_pixel_hashes[set][0] == linear_hash ||
        gs->known_pixel_hashes[set][1] == linear_hash) {
        return;
    }
    uint32_t w = gs->known_pixel_rr[set] & 1u;
    gs->known_pixel_hashes[set][w] = linear_hash;
    gs->known_pixel_rr[set] = (uint8_t)(w ^ 1u);
}

void ps2_gs_clear_known_hashes(ps2_gs_t *gs) {
    if (!gs) return;
    memset(gs->known_pixel_hashes, 0, sizeof(gs->known_pixel_hashes));
    memset(gs->known_pixel_rr, 0, sizeof(gs->known_pixel_rr));
}

void ps2_gs_materialize_slot(ps2_gs_t *gs, const ps2_gs_lazy_slot_t *slot) {
    if (!gs || !slot) return;
    ptrdiff_t idx = slot - gs->lazy_slots;
    if (idx >= 0 && idx < (ptrdiff_t)PS2_GS_LAZY_MAX_SLOTS) {
        gs_materialize_slot_idx(gs, (int32_t)idx);
    }
}

void ps2_gs_materialize_all_lazy(ps2_gs_t *gs) {
    if (!gs || !gs->lazy_ring) return;
    for (int32_t i = 0; i < (int32_t)PS2_GS_LAZY_MAX_SLOTS; ++i) {
        if (gs->lazy_slots[i].valid && !gs->lazy_slots[i].materialized) {
            gs_materialize_slot_idx(gs, i);
        }
    }
}

void ps2_gs_enable_lazy(ps2_gs_t *gs, bool enable) {
    if (!gs) return;
    if (enable && !gs->lazy_ring) {
        gs->lazy_ring = (uint8_t *)ps2cell_dma_alloc(128u, PS2_GS_LAZY_RING_SIZE);
        gs->lazy_cursor = 0u;
        gs->lazy_next_slot = 0u;
        gs->trx_lazy_slot = -1;
        memset(gs->lazy_slots, 0, sizeof(gs->lazy_slots));
        for (uint32_t i = 0; i < 512u; ++i) gs->lazy_page_owner[i] = -1;
    } else if (!enable && gs->lazy_ring) {
        ps2_gs_materialize_all_lazy(gs);
        ps2cell_dma_free(gs->lazy_ring);
        gs->lazy_ring = NULL;
        gs->trx_lazy_slot = -1;
    }
}

const ps2_gs_lazy_slot_t *ps2_gs_lookup_lazy_tex(ps2_gs_t *gs, uint64_t tex0,
                                                 uint32_t tw, uint32_t th) {
    if (!gs || !gs->lazy_ring) return NULL;
    uint32_t tbp0 = (uint32_t)(tex0 & 0x3FFFu);
    uint32_t tbw  = (uint32_t)((tex0 >> 14) & 0x3Fu);
    uint32_t psm  = (uint32_t)((tex0 >> 20) & 0x3Fu);
    uint32_t tbp_pg = (tbp0 >> 5) & 511u;

    int16_t owner = gs->lazy_page_owner[tbp_pg];
    if (owner >= 0 && (psm == 0x13u || psm == 0x14u)) {
        const ps2_gs_lazy_slot_t *s = &gs->lazy_slots[owner];
        if (s->valid && !s->materialized &&
            s->dbp == tbp0 && s->dbw == tbw && s->dpsm == psm &&
            s->rrw == tw && s->rrh == th &&
            s->page_gen == gs->vram_page_gen[tbp_pg])
        {
            /* Verify no other page of this texture was modified after upload */
            int intact = 1;
            for (uint32_t py = 0u; py < s->py_count && intact; ++py) {
                for (uint32_t px = 0u; px < s->px_count; ++px) {
                    uint32_t pg = (s->page_start + py * s->stride_p + px) & 511u;
                    if (gs->lazy_page_owner[pg] != owner) { intact = 0; break; }
                }
            }
            if (intact) return s;
        }
    }

    /* Fallback / aliased format: materialize any pending lazy pages overlapping TEX0 or CLUT */
    uint32_t pw = (psm == 0x13u || psm == 0x14u) ? 128u : 64u;
    uint32_t ph = (psm == 0x14u) ? 128u : ((psm == 0x13u) ? 64u : 32u);
    uint32_t px_n = (tw + pw - 1u) / pw;
    uint32_t py_n = (th + ph - 1u) / ph;
    uint32_t stride_p = (psm == 0x13u || psm == 0x14u) ? ((tbw + 1u) >> 1) : tbw;
    if (stride_p == 0u) stride_p = 1u;
    for (uint32_t py = 0u; py < py_n && py < 32u; ++py) {
        for (uint32_t px = 0u; px < px_n && px < 32u; ++px) {
            uint32_t pg = (tbp_pg + py * stride_p + px) & 511u;
            if (gs->lazy_page_owner[pg] >= 0) {
                gs_materialize_slot_idx(gs, gs->lazy_page_owner[pg]);
            }
        }
    }
    if (psm == 0x13u || psm == 0x14u) {
        uint32_t cbp_pg = (uint32_t)(((tex0 >> 37) & 0x3FFFu) >> 5) & 511u;
        if (gs->lazy_page_owner[cbp_pg] >= 0) {
            gs_materialize_slot_idx(gs, gs->lazy_page_owner[cbp_pg]);
        }
    }
    return NULL;
}

static void gs_write_hwreg_image_bulk(ps2_gs_t *gs, const uint8_t *qwords_le, uint32_t n_qwords) {
    if (!gs->vram || !gs->trx_active || n_qwords == 0u) return;
    uint64_t ti0 = ps2cell_time_us();

    /* Fast path: Lazy Linear-Hash staging into 4 MB ring (zero bit-swizzling!) */
    if (gs->trx_lazy_slot >= 0 && gs->lazy_ring) {
        ps2_gs_lazy_slot_t *s = &gs->lazy_slots[gs->trx_lazy_slot];
        uint32_t in_bytes = n_qwords * 16u;
        uint32_t rem = (s->byte_len > s->bytes_written) ? (s->byte_len - s->bytes_written) : 0u;
        uint32_t copy_n = (in_bytes < rem) ? in_bytes : rem;
        if (copy_n > 0u) {
            memcpy(gs->lazy_ring + s->ring_ofs + s->bytes_written, qwords_le, copy_n);
            s->bytes_written += copy_n;
        }
        gs->vram_bytes_uploaded += (uint64_t)in_bytes;
        if (s->bytes_written >= s->byte_len) {
            s->linear_hash = gs_hash_linear_bytes(gs->lazy_ring + s->ring_ofs, s->byte_len);
            s->valid = 1u;
            gs->trx_active = 0u;
            gs->trx_lazy_slot = -1;
        }
        g_prof_gif_img_us += (ps2cell_time_us() - ti0);
        return;
    }

    uint32_t dbp  = (uint32_t)((gs->bitbltbuf >> 32) & 0x3FFFu); /* 64-word block address! */
    uint32_t dbw  = (uint32_t)((gs->bitbltbuf >> 48) & 0x3Fu);
    uint32_t dpsm = (uint32_t)((gs->bitbltbuf >> 56) & 0x3Fu);
    uint32_t dsax = (uint32_t)((gs->trxpos >> 32) & 0x7FFu);
    uint32_t dsay = (uint32_t)((gs->trxpos >> 48) & 0x7FFu);
    uint32_t rrw  = (uint32_t)(gs->trxreg & 0xFFFu);
    uint32_t rrh  = (uint32_t)((gs->trxreg >> 32) & 0xFFFu);
    if (rrw == 0u || rrh == 0u) return;

    uint8_t *vram = gs->vram;
    uint32_t tx = gs->trx_x;
    uint32_t ty = gs->trx_y;

    if (dpsm == 0x00u) { /* PSMCT32: 4 pixels per qword */
        uint32_t bw = dbw ? dbw : 1u;
        uint32_t y = dsay + ty;
        uint32_t py = (y >> 5) * bw;
        uint32_t by = ((y >> 3) & 3u) * 8u;
        uint32_t col = (y >> 1) & 3u;
        uint32_t c_row = (y & 1u) * 8u;
        for (uint32_t q = 0; q < n_qwords && ty < rrh; ++q) {
            const uint8_t *qw = qwords_le + q * 16u;
            /* Fast path: 4-pixel aligned chunk inside one 8x2 PSMCT32 column (2x 64-bit stores) */
            if (((dsax + tx) & 3u) == 0u && tx + 4u <= rrw) {
                uint32_t x0 = dsax + tx;
                uint32_t blk = dbp + ((py + (x0 >> 6)) << 5) + k_block_32[by + ((x0 >> 3) & 7u)];
                uint32_t cbase = ((blk << 6) + (col << 4)) * 4u;
                uint32_t cidx = c_row + (x0 & 7u);
                uint32_t a0 = (cbase + (uint32_t)k_col_32[cidx + 0u] * 4u) & (PS2_GS_VRAM_SIZE - 1u);
                uint32_t a2 = (cbase + (uint32_t)k_col_32[cidx + 2u] * 4u) & (PS2_GS_VRAM_SIZE - 1u);
                memcpy(vram + a0, qw + 0, 8u);
                memcpy(vram + a2, qw + 8, 8u);
                tx += 4u;
                if (tx >= rrw) {
                    tx = 0u; ty++;
                    y = dsay + ty; py = (y >> 5) * bw; by = ((y >> 3) & 3u) * 8u;
                    col = (y >> 1) & 3u; c_row = (y & 1u) * 8u;
                }
            } else {
                for (uint32_t p = 0; p < 4u && ty < rrh; ++p) {
                    uint32_t x = dsax + tx;
                    uint32_t blk = dbp + ((py + (x >> 6)) << 5) + k_block_32[by + ((x >> 3) & 7u)];
                    uint32_t pix = k_col_32[c_row + (x & 7u)];
                    uint32_t addr = (((blk << 6) + (col << 4) + pix) * 4u) & (PS2_GS_VRAM_SIZE - 1u);
                    memcpy(vram + addr, qw + p * 4u, 4u);
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = dsay + ty; py = (y >> 5) * bw; by = ((y >> 3) & 3u) * 8u;
                        col = (y >> 1) & 3u; c_row = (y & 1u) * 8u;
                    }
                }
            }
        }
    } else if (dpsm == 0x13u) { /* PSMT8: 16 pixels per qword */
        uint32_t pages_w = (dbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        uint32_t y = dsay + ty;
        uint32_t py = (y >> 6) * pages_w;
        uint32_t by = ((y >> 4) & 3u) * 8u;
        uint32_t col = (y >> 2) & 3u;
        uint32_t cy  = y & 3u;
        uint32_t cy_off = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
        uint32_t xor_odd = (col & 1u) ? 4u : 0u;
        uint32_t off0 = xor_odd ? 8u : 0u;
        uint32_t off1 = xor_odd ? 0u : 8u;
        for (uint32_t q = 0; q < n_qwords && ty < rrh; ++q) {
            const uint8_t *qw = qwords_le + q * 16u;
            /* Fast path: 16-pixel aligned chunk inside one 16x16 PSMT8 block! */
            if (((dsax + tx) & 15u) == 0u && tx + 16u <= rrw) {
                uint32_t x0 = dsax + tx;
                uint32_t blk = dbp + ((py + (x0 >> 7)) << 5) + k_block_8[by + ((x0 >> 4) & 7u)];
                uint8_t *dst_b = vram + (((blk << 8) + cy_off) & (PS2_GS_VRAM_SIZE - 1u));
                const uint32_t *sw = (const uint32_t *)qw;
                *(uint32_t *)(dst_b + off0)       = sw[0];
                *(uint32_t *)(dst_b + off1)       = sw[1];
                *(uint32_t *)(dst_b + 32u + off0) = sw[2];
                *(uint32_t *)(dst_b + 32u + off1) = sw[3];
                tx += 16u;
                if (tx >= rrw) {
                    tx = 0u; ty++;
                    y = dsay + ty; py = (y >> 6) * pages_w; by = ((y >> 4) & 3u) * 8u;
                    col = (y >> 2) & 3u; cy = y & 3u;
                    cy_off = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                    xor_odd = (col & 1u) ? 4u : 0u;
                    off0 = xor_odd ? 8u : 0u; off1 = xor_odd ? 0u : 8u;
                }
            } else {
                for (uint32_t p = 0; p < 16u && ty < rrh; ++p) {
                    uint32_t x = dsax + tx;
                    uint32_t blk = dbp + ((py + (x >> 7)) << 5) + k_block_8[by + ((x >> 4) & 7u)];
                    uint32_t cx = (x & 15u) ^ xor_odd;
                    uint32_t addr = ((blk << 8) + cy_off + ((cx & 8u) ? 32u : 0u) +
                                     ((cx & 4u) ? 8u : 0u) + (cx & 3u)) & (PS2_GS_VRAM_SIZE - 1u);
                    vram[addr] = qw[p];
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = dsay + ty; py = (y >> 6) * pages_w; by = ((y >> 4) & 3u) * 8u;
                        col = (y >> 2) & 3u; cy = y & 3u;
                        cy_off = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                        xor_odd = (col & 1u) ? 4u : 0u;
                        off0 = xor_odd ? 8u : 0u; off1 = xor_odd ? 0u : 8u;
                    }
                }
            }
        }
    } else if (dpsm == 0x02u || dpsm == 0x0Au) { /* PSMCT16 / PSMCT16S: 8 pixels per qword */
        for (uint32_t q = 0; q < n_qwords && ty < rrh; ++q) {
            const uint8_t *qw = qwords_le + q * 16u;
            for (uint32_t p = 0; p < 8u && ty < rrh; ++p) {
                uint16_t px16 = ps2_rd_le16(qw + p * 2u);
                uint32_t px_x = dsax + tx;
                uint32_t px_y = dsay + ty;
                uint32_t cur  = ps2_gs_vram_read_psmct32(vram, dbp, dbw, px_x >> 1, px_y);
                if (px_x & 1u) cur = (cur & 0x0000FFFFu) | ((uint32_t)px16 << 16);
                else           cur = (cur & 0xFFFF0000u) | (uint32_t)px16;
                ps2_gs_vram_write_psmct32(vram, dbp, dbw, px_x >> 1, px_y, cur);
                if (++tx >= rrw) { tx = 0u; ty++; }
            }
        }
    } else if (dpsm == 0x14u) { /* PSMT4: 32 pixels per qword */
        uint32_t pages_w = (dbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        uint32_t y = dsay + ty;
        uint32_t py = (y >> 7) * pages_w;
        uint32_t by = ((y >> 4) & 7u) * 4u;
        uint32_t col = (y >> 2) & 3u;
        uint32_t cy  = y & 3u;
        uint32_t cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
        uint32_t odd = col & 1u;
        uint32_t off0 = odd ? 8u : 0u;
        uint32_t off1 = odd ? 0u : 8u;
        for (uint32_t q = 0; q < n_qwords && ty < rrh; ++q) {
            const uint8_t *qw = qwords_le + q * 16u;
            /* Fast path: 32-pixel (16-byte) aligned chunk inside one 32x16 PSMT4 block! */
            if (((dsax + tx) & 31u) == 0u && tx + 32u <= rrw) {
                uint32_t x0 = dsax + tx;
                uint32_t blk = dbp + ((py + (x0 >> 7)) << 5) + k_block_4[by + ((x0 >> 5) & 3u)];
                uint8_t *dst_b = vram + (((blk << 8) + cy_byte) & (PS2_GS_VRAM_SIZE - 1u));
                const uint32_t *sw = (const uint32_t *)qw;
                *(uint32_t *)(dst_b + off0)       = sw[0];
                *(uint32_t *)(dst_b + off1)       = sw[1];
                *(uint32_t *)(dst_b + 32u + off0) = sw[2];
                *(uint32_t *)(dst_b + 32u + off1) = sw[3];
                tx += 32u;
                if (tx >= rrw) {
                    tx = 0u; ty++;
                    y = dsay + ty; py = (y >> 7) * pages_w; by = ((y >> 4) & 7u) * 4u;
                    col = (y >> 2) & 3u; cy = y & 3u;
                    cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                    odd = col & 1u; off0 = odd ? 8u : 0u; off1 = odd ? 0u : 8u;
                }
            } else {
                for (uint32_t p = 0; p < 16u && ty < rrh; ++p) {
                    uint8_t b = qw[p];
                    ps2_gs_vram_write_psmt4(vram, dbp, dbw, dsax + tx, dsay + ty, b & 0x0Fu);
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = dsay + ty; py = (y >> 7) * pages_w; by = ((y >> 4) & 7u) * 4u;
                        col = (y >> 2) & 3u; cy = y & 3u;
                        cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                        odd = col & 1u; off0 = odd ? 8u : 0u; off1 = odd ? 0u : 8u;
                    }
                    if (ty >= rrh) break;
                    ps2_gs_vram_write_psmt4(vram, dbp, dbw, dsax + tx, dsay + ty, b >> 4);
                    if (++tx >= rrw) {
                        tx = 0u; ty++;
                        y = dsay + ty; py = (y >> 7) * pages_w; by = ((y >> 4) & 7u) * 4u;
                        col = (y >> 2) & 3u; cy = y & 3u;
                        cy_byte = ((cy & 1u) ? 16u : 0u) + ((cy & 2u) ? 4u : 0u) + (col << 6);
                        odd = col & 1u; off0 = odd ? 8u : 0u; off1 = odd ? 0u : 8u;
                    }
                }
            }
        }
    }

    gs->trx_x = tx;
    gs->trx_y = ty;
    gs->vram_bytes_uploaded += (uint64_t)n_qwords * 16ULL;
    if (ty >= rrh) {
        gs->trx_active = 0u;
    }
    g_prof_gif_img_us += (ps2cell_time_us() - ti0);
}

static void gs_write_reg(ps2_gs_t *gs, uint8_t reg, uint64_t val) {
    switch (reg) {
        case 0x00u: /* PRIM */
            if (gs->prim != val) ps2_gs_flush_batch(gs);
            gs->prim = val;
            gs->vq_count = 0u;
            break;
        case 0x01u: gs->rgbaq = val; break;
        case 0x02u: gs->st = val; break;
        case 0x03u: gs->uv = val; break;
        case 0x04u: /* XYZF2 */
            gs->fog = (uint8_t)((val >> 56) & 0xFFu);
            gs_kick_vertex(gs, (uint32_t)(val & 0xFFFFu), (uint32_t)((val >> 16) & 0xFFFFu),
                           (uint32_t)((val >> 32) & 0xFFFFFFu), false);
            break;
        case 0x05u: /* XYZ2 */
            gs_kick_vertex(gs, (uint32_t)(val & 0xFFFFu), (uint32_t)((val >> 16) & 0xFFFFu),
                           (uint32_t)((val >> 32) & 0xFFFFFFFFu), false);
            break;
        case 0x06u: if (gs->tex0[0] != val) ps2_gs_flush_batch(gs); gs->tex0[0] = val; break;
        case 0x07u: if (gs->tex0[1] != val) ps2_gs_flush_batch(gs); gs->tex0[1] = val; break;
        case 0x08u: if (gs->clamp[0] != val) ps2_gs_flush_batch(gs); gs->clamp[0] = val; break;
        case 0x09u: if (gs->clamp[1] != val) ps2_gs_flush_batch(gs); gs->clamp[1] = val; break;
        case 0x0Au: gs->fog = (uint8_t)((val >> 56) & 0xFFu); break;
        case 0x0Cu: /* XYZF3 (no draw) */
            gs->fog = (uint8_t)((val >> 56) & 0xFFu);
            gs_kick_vertex(gs, (uint32_t)(val & 0xFFFFu), (uint32_t)((val >> 16) & 0xFFFFu),
                           (uint32_t)((val >> 32) & 0xFFFFFFu), true);
            break;
        case 0x0Du: /* XYZ3 (no draw) */
            gs_kick_vertex(gs, (uint32_t)(val & 0xFFFFu), (uint32_t)((val >> 16) & 0xFFFFu),
                           (uint32_t)((val >> 32) & 0xFFFFFFFFu), true);
            break;
        case 0x14u: gs->tex1[0] = val; break;
        case 0x15u: gs->tex1[1] = val; break;
        case 0x18u: gs->xyoffset[0] = val; break;
        case 0x19u: gs->xyoffset[1] = val; break;
        case 0x1Au: if (gs->prmodecont != (uint8_t)(val & 1u)) ps2_gs_flush_batch(gs); gs->prmodecont = (uint8_t)(val & 1u); break;
        case 0x1Bu: if (gs->prmode != val) ps2_gs_flush_batch(gs); gs->prmode = val; break;
        case 0x3Du: gs->fogcol = val; break;
        case 0x40u: if (gs->scissor[0] != val) ps2_gs_flush_batch(gs); gs->scissor[0] = val; break;
        case 0x41u: if (gs->scissor[1] != val) ps2_gs_flush_batch(gs); gs->scissor[1] = val; break;
        case 0x42u: if (gs->alpha[0] != val) ps2_gs_flush_batch(gs); gs->alpha[0] = val; break;
        case 0x43u: if (gs->alpha[1] != val) ps2_gs_flush_batch(gs); gs->alpha[1] = val; break;
        case 0x45u: gs->dthe = val; break;
        case 0x46u: gs->colclamp = val; break;
        case 0x47u: if (gs->test[0] != val) ps2_gs_flush_batch(gs); gs->test[0] = val; break;
        case 0x48u: if (gs->test[1] != val) ps2_gs_flush_batch(gs); gs->test[1] = val; break;
        case 0x49u: gs->pabe = val; break;
        case 0x4Au: gs->fba[0] = val; break;
        case 0x4Bu: gs->fba[1] = val; break;
        case 0x4Cu: if (gs->frame[0] != val) ps2_gs_flush_batch(gs); gs->frame[0] = val; break;
        case 0x4Du: if (gs->frame[1] != val) ps2_gs_flush_batch(gs); gs->frame[1] = val; break;
        case 0x4Eu: if (gs->zbuf[0] != val) ps2_gs_flush_batch(gs); gs->zbuf[0] = val; break;
        case 0x4Fu: if (gs->zbuf[1] != val) ps2_gs_flush_batch(gs); gs->zbuf[1] = val; break;
        case 0x50u: gs->bitbltbuf = val; break;
        case 0x51u: gs->trxpos = val; break;
        case 0x52u: gs->trxreg = val; break;
        case 0x53u: /* TRXDIR: 0 = Host->Local */
            if ((val & 3u) == 0u) {
                /* Flush pending draws BEFORE overwriting GS VRAM textures */
                ps2_gs_flush_batch(gs);
                if (gs->trx_lazy_slot >= 0) {
                    /* Previous lazy transfer was truncated; materialize what arrived */
                    gs_materialize_slot_idx(gs, gs->trx_lazy_slot);
                    gs->trx_lazy_slot = -1;
                }
                gs->trx_active = 1u;
                gs->trx_x = 0u;
                gs->trx_y = 0u;
                uint32_t dbp_blk = (uint32_t)((gs->bitbltbuf >> 32) & 0x3FFFu);
                uint32_t dbp  = dbp_blk >> 5;
                uint32_t dbw  = (uint32_t)((gs->bitbltbuf >> 48) & 0x3Fu);
                uint32_t dpsm = (uint32_t)((gs->bitbltbuf >> 56) & 0x3Fu);
                uint32_t dsax = (uint32_t)((gs->trxpos >> 32) & 0x7FFu);
                uint32_t dsay = (uint32_t)((gs->trxpos >> 48) & 0x7FFu);
                uint32_t rrw  = (uint32_t)(gs->trxreg & 0xFFFu);
                uint32_t rrh  = (uint32_t)((gs->trxreg >> 32) & 0xFFFu);
                uint32_t pw   = (dpsm == 0x13u || dpsm == 0x14u) ? 128u : 64u;
                uint32_t ph   = (dpsm == 0x14u) ? 128u : ((dpsm == 0x13u) ? 64u : 32u);
                uint32_t px0  = dsax / pw;
                uint32_t py0  = dsay / ph;
                uint32_t px1  = (rrw > 0u) ? ((dsax + rrw - 1u) / pw) : px0;
                uint32_t py1  = (rrh > 0u) ? ((dsay + rrh - 1u) / ph) : py0;
                uint32_t stride_p = (dpsm == 0x13u || dpsm == 0x14u) ? ((dbw + 1u) >> 1) : dbw;
                if (stride_p == 0u) stride_p = 1u;

                uint32_t exp_bytes = (dpsm == 0x13u) ? (rrw * rrh)
                                   : ((dpsm == 0x14u) ? ((rrw * rrh) >> 1) : 0u);
                bool can_lazy = (gs->lazy_ring != NULL &&
                                 dsax == 0u && dsay == 0u &&
                                 (dpsm == 0x13u || dpsm == 0x14u) &&
                                 rrw >= 16u && rrh >= 8u &&
                                 (rrw & (rrw - 1u)) == 0u && (rrh & (rrh - 1u)) == 0u &&
                                 exp_bytes >= 256u && exp_bytes <= (256u * 1024u) &&
                                 (exp_bytes & 15u) == 0u);

                /* Resolve overlapping lazy pages before bumping page_gen */
                if (gs->lazy_ring) {
                    for (uint32_t py = py0; py <= py1 && (py - py0) < 32u; ++py) {
                        for (uint32_t px = px0; px <= px1 && (px - px0) < 32u; ++px) {
                            uint32_t pg = (dbp + py * stride_p + px) & 511u;
                            int16_t old_o = gs->lazy_page_owner[pg];
                            if (old_o >= 0) {
                                ps2_gs_lazy_slot_t *os = &gs->lazy_slots[old_o];
                                if (can_lazy && os->dbp == dbp_blk && os->dbw == dbw &&
                                    os->dpsm == dpsm && os->rrw == rrw && os->rrh == rrh) {
                                    /* Exact full overwrite: discard old slot without swizzling! */
                                    gs_detach_lazy_slot_pages(gs, old_o);
                                    os->valid = 0u;
                                } else {
                                    gs_materialize_slot_idx(gs, old_o);
                                }
                            }
                        }
                    }
                }

                for (uint32_t py = py0; py <= py1 && (py - py0) < 32u; ++py) {
                    for (uint32_t px = px0; px <= px1 && (px - px0) < 32u; ++px) {
                        gs->vram_page_gen[(dbp + py * stride_p + px) & 511u]++;
                    }
                }

                if (can_lazy) {
                    uint32_t ofs = (gs->lazy_cursor + 15u) & ~15u;
                    if (ofs + exp_bytes > PS2_GS_LAZY_RING_SIZE) {
                        /* Ring wrap: materialize any still-unmaterialized slots before overwriting */
                        ps2_gs_materialize_all_lazy(gs);
                        ofs = 0u;
                    }
                    int32_t sid = (int32_t)(gs->lazy_next_slot++ & (PS2_GS_LAZY_MAX_SLOTS - 1u));
                    if (gs->lazy_slots[sid].valid && !gs->lazy_slots[sid].materialized) {
                        gs_materialize_slot_idx(gs, sid);
                    }
                    ps2_gs_lazy_slot_t *s = &gs->lazy_slots[sid];
                    s->ring_ofs      = ofs;
                    s->byte_len      = exp_bytes;
                    s->bytes_written = 0u;
                    s->dbp           = dbp_blk;
                    s->dbw           = dbw;
                    s->dpsm          = dpsm;
                    s->rrw           = rrw;
                    s->rrh           = rrh;
                    s->page_start    = dbp & 511u;
                    s->page_gen      = gs->vram_page_gen[dbp & 511u];
                    s->stride_p      = stride_p;
                    s->px_count      = px1 - px0 + 1u;
                    s->py_count      = py1 - py0 + 1u;
                    s->linear_hash   = 0ULL;
                    s->ext_rev_src   = NULL;
                    s->valid         = 0u;
                    s->materialized  = 0u;
                    s->reversed      = 0u;
                    s->skipped_copy  = 0u;
                    gs->lazy_cursor  = ofs + exp_bytes;
                    gs->trx_lazy_slot = sid;
                    for (uint32_t py = py0; py <= py1 && (py - py0) < 32u; ++py) {
                        for (uint32_t px = px0; px <= px1 && (px - px0) < 32u; ++px) {
                            gs->lazy_page_owner[(dbp + py * stride_p + px) & 511u] = (int16_t)sid;
                        }
                    }
                } else {
                    gs->trx_lazy_slot = -1;
                }
#ifdef PS2CELL_GFX_TRACE
                static uint32_t trx_log = 0;
                if (trx_log < 15u) {
                    trx_log++;
                    ps2cell_log("  [GS TRXDIR #%u] Host->Local dbp=%u dbw=%u dpsm=0x%x %ux%u lazy=%d\n",
                                trx_log, dbp, dbw, dpsm, rrw, rrh, (int)can_lazy);
                }
#endif
            } else {
                gs->trx_active = 0u;
                gs->trx_lazy_slot = -1;
            }
            break;
        case 0x22u: gs->scanmsk = val; break;
        default:
            break;
    }
}

static void gs_exec_packed(ps2_gs_t *gs, uint8_t desc, const uint8_t *qw_le) {
    uint64_t lo = ps2_rd_le64(qw_le);
    uint64_t hi = ps2_rd_le64(qw_le + 8);

    switch (desc) {
        case 0x0u: gs_write_reg(gs, 0x00u, lo); break; /* PRIM */
        case 0x1u: { /* RGBAQ (R,G,B,A in low bytes of 4 u32s; preserve Q) */
            uint32_t r = ps2_rd_le32(qw_le + 0) & 0xFFu;
            uint32_t g = ps2_rd_le32(qw_le + 4) & 0xFFu;
            uint32_t b = ps2_rd_le32(qw_le + 8) & 0xFFu;
            uint32_t a = ps2_rd_le32(qw_le + 12) & 0xFFu;
            uint64_t q_hi = gs->rgbaq & 0xFFFFFFFF00000000ULL;
            gs->rgbaq = q_hi | (uint64_t)r | ((uint64_t)g << 8) | ((uint64_t)b << 16) | ((uint64_t)a << 24);
            break;
        }
        case 0x2u: { /* STQ (S,T -> ST; Q -> RGBAQ[63:32]) */
            uint32_t q = ps2_rd_le32(qw_le + 8);
            gs->st = lo;
            gs->rgbaq = (gs->rgbaq & 0xFFFFFFFFULL) | ((uint64_t)q << 32);
            break;
        }
        case 0x3u: { /* UV (U in word0[13:0], V in word1[13:0]) */
            uint32_t u = ps2_rd_le32(qw_le + 0) & 0x3FFFu;
            uint32_t v = ps2_rd_le32(qw_le + 4) & 0x3FFFu;
            gs->uv = (uint64_t)u | ((uint64_t)v << 16);
            break;
        }
        case 0x4u: { /* XYZF2 (X in w0[15:0], Y in w1[15:0], Z in w2[27:4], F in w3[11:4], ADC in w3[15]) */
            uint32_t x = ps2_rd_le32(qw_le + 0) & 0xFFFFu;
            uint32_t y = ps2_rd_le32(qw_le + 4) & 0xFFFFu;
            uint32_t z = (ps2_rd_le32(qw_le + 8) >> 4) & 0xFFFFFFu;
            uint32_t w3 = ps2_rd_le32(qw_le + 12);
            gs->fog = (uint8_t)((w3 >> 4) & 0xFFu);
            gs_kick_vertex(gs, x, y, z, ((w3 >> 15) & 1u) != 0u);
            break;
        }
        case 0x5u: { /* XYZ2 */
            uint32_t x = ps2_rd_le32(qw_le + 0) & 0xFFFFu;
            uint32_t y = ps2_rd_le32(qw_le + 4) & 0xFFFFu;
            uint32_t z = ps2_rd_le32(qw_le + 8);
            uint32_t w3 = ps2_rd_le32(qw_le + 12);
            gs_kick_vertex(gs, x, y, z, ((w3 >> 15) & 1u) != 0u);
            break;
        }
        case 0xEu: /* A+D (address in hi[7:0], data in lo) */
            gs_write_reg(gs, (uint8_t)(hi & 0xFFu), lo);
            break;
        case 0xFu: /* NOP */
            break;
        default:
            break;
    }
}

static int gs_feed_gif_impl(ps2_gs_t *gs, const void *qwords_le, uint32_t max_qwords, bool stop_at_eop) {
    if (!gs || !qwords_le || max_qwords == 0u) return 0;

    /* PATH1 (XGKICK) starts on a fresh GIFtag and stops immediately at EOP=1
     * without disturbing any in-flight PATH2/PATH3 streaming state. */
    uint8_t  saved_active   = gs->gif_active;
    uint8_t  saved_flg      = gs->gif_flg;
    uint8_t  saved_eop      = gs->gif_eop;
    uint8_t  saved_nreg     = gs->gif_nreg;
    uint8_t  saved_reg_idx  = gs->gif_reg_idx;
    uint32_t saved_loop_rem = gs->gif_loop_rem;
    uint64_t saved_regs     = gs->gif_regs;
    if (stop_at_eop) {
        gs->gif_active = 0u;
    }

    const uint8_t *p = (const uint8_t *)qwords_le;
    uint32_t q = 0;

    while (q < max_qwords) {
        if (!gs->gif_active) {
            uint64_t tag_lo = ps2_rd_le64(p + q * 16u);
            uint64_t tag_hi = ps2_rd_le64(p + q * 16u + 8u);
            q++;

            uint32_t nloop = (uint32_t)(tag_lo & 0x7FFFu);
            uint8_t  eop   = (uint8_t)((tag_lo >> 15) & 1u);
            bool     pre   = ((tag_lo >> 46) & 1u) != 0u;
            uint32_t prim  = (uint32_t)((tag_lo >> 47) & 0x7FFu);
            uint8_t  flg   = (uint8_t)((tag_lo >> 58) & 3u);
            uint8_t  nreg  = (uint8_t)((tag_lo >> 60) & 0xFu);
            if (nreg == 0u) nreg = 16u;

            gs->giftags_parsed++;

            if ((flg == 0u || flg == 1u) && pre) {
                gs_write_reg(gs, 0x00u, (uint64_t)prim);
            }

            if (nloop == 0u) {
                if (eop && stop_at_eop) break;
                continue;
            }

            gs->gif_active   = 1u;
            gs->gif_flg      = flg;
            gs->gif_eop      = eop;
            gs->gif_nreg     = nreg;
            gs->gif_reg_idx  = 0u;
            gs->gif_loop_rem = (flg == 1u) ? (nloop * (uint32_t)nreg) : nloop;
            gs->gif_regs     = tag_hi;
            continue;
        }

        if (gs->gif_flg == 0u) { /* PACKED: 1 register per qword */
            uint8_t desc = (uint8_t)((gs->gif_regs >> (gs->gif_reg_idx * 4u)) & 0xFu);
            gs_exec_packed(gs, desc, p + q * 16u);
            q++;
            if (++gs->gif_reg_idx >= gs->gif_nreg) {
                gs->gif_reg_idx = 0u;
                if (--gs->gif_loop_rem == 0u) {
                    gs->gif_active = 0u;
                    if (gs->gif_eop && stop_at_eop) break;
                }
            }
        } else if (gs->gif_flg == 1u) { /* REGLIST: 2 x 64-bit regs per qword */
            for (int half = 0; half < 2 && gs->gif_loop_rem > 0u; ++half) {
                uint8_t desc = (uint8_t)((gs->gif_regs >> (gs->gif_reg_idx * 4u)) & 0xFu);
                uint64_t val = ps2_rd_le64(p + q * 16u + (uint32_t)(half * 8));
                if (desc != 0xFu) gs_write_reg(gs, desc, val);
                if (++gs->gif_reg_idx >= gs->gif_nreg) gs->gif_reg_idx = 0u;
                gs->gif_loop_rem--;
            }
            q++;
            if (gs->gif_loop_rem == 0u) {
                gs->gif_active = 0u;
                if (gs->gif_eop && stop_at_eop) break;
            }
        } else { /* IMAGE (flg == 2 or 3): NLOOP raw 16-byte image quadwords in bulk */
            uint32_t take = max_qwords - q;
            if (take > gs->gif_loop_rem) take = gs->gif_loop_rem;
            gs_write_hwreg_image_bulk(gs, p + q * 16u, take);
            q += take;
            gs->gif_loop_rem -= take;
            if (gs->gif_loop_rem == 0u) {
                gs->gif_active = 0u;
                if (gs->gif_eop && stop_at_eop) break;
            }
        }
    }

    if (stop_at_eop) {
        gs->gif_active   = saved_active;
        gs->gif_flg      = saved_flg;
        gs->gif_eop      = saved_eop;
        gs->gif_nreg     = saved_nreg;
        gs->gif_reg_idx  = saved_reg_idx;
        gs->gif_loop_rem = saved_loop_rem;
        gs->gif_regs     = saved_regs;
    }
    return (int)q;
}

uint64_t g_prof_gif_feed_us = 0ULL;

int ps2_gs_feed_gif_rev_ram(ps2_gs_t *gs, const uint8_t *rev_src, uint32_t bytes) {
    if (!gs || !rev_src || bytes == 0u || (bytes & 15u) != 0u) return 0;
    if (!gs->gif_active || gs->gif_flg != 2u || !gs->trx_active ||
        gs->trx_lazy_slot < 0 || !gs->lazy_ring) {
        return 0;
    }
    uint32_t qwc = bytes >> 4;
    if (qwc > gs->gif_loop_rem) return 0;
    ps2_gs_lazy_slot_t *s = &gs->lazy_slots[gs->trx_lazy_slot];
    if (s->bytes_written != 0u || bytes != s->byte_len) {
        return 0; /* Multi-chunk or partial upload: fall back to forward path */
    }
    uint64_t ti0 = ps2cell_time_us();
    /* Pass 1 (Zero-Write Read-Only Hash in EE RAM): avoids 2-4 MB/f of cold lazy_ring
     * Read-For-Ownership writes & Cell 512 KB L2 thrashing on 98-100% RSX cache hits! */
    const uint64_t *src64 = (const uint64_t *)rev_src;
    uint32_t n64          = bytes >> 3;
    uint64_t h0 = 0x5245565F4C415A59ULL ^ (uint64_t)bytes;
    uint64_t h1 = 0xA5A5A5A55A5A5A5AULL ^ ((uint64_t)bytes << 32);
    uint32_t i = 0u;
    if (bytes > 4096u) {
        /* 16-byte-strided dual-lane read-only hash (touches only 50% of cache lines for >4 KB) */
        for (; i + 4u <= n64; i += 4u) {
            h0 = ((h0 << 7) | (h0 >> 57)) ^ src64[i + 0u];
            h1 = ((h1 << 13) | (h1 >> 51)) ^ src64[i + 2u];
        }
    } else {
        /* Full dual-lane read-only hash for small textures/fonts (<= 4 KB) */
        for (; i + 2u <= n64; i += 2u) {
            h0 = ((h0 << 7) | (h0 >> 57)) ^ src64[i + 0u];
            h1 = ((h1 << 13) | (h1 >> 51)) ^ src64[i + 1u];
        }
    }
    for (; i < n64; ++i) {
        h0 = ((h0 << 7) | (h0 >> 57)) ^ src64[i];
    }
    uint64_t h = (h0 ^ ((h1 << 29) | (h1 >> 35))) * 0x9E3779B97F4A7C15ULL;
    h ^= (h >> 32);
    if (h == 0ULL) h = 1ULL;

    uint32_t kset = (uint32_t)(h & (PS2_GS_KNOWN_HASH_SETS - 1u));
    if (gs->known_pixel_hashes[kset][0] == h || gs->known_pixel_hashes[kset][1] == h) {
        /* Known RSX-cached pixel payload: skip lazy_ring copy & reclaim ring cursor! */
        if (gs->lazy_cursor == s->ring_ofs + bytes) {
            gs->lazy_cursor = s->ring_ofs;
        }
        s->ext_rev_src  = rev_src;
        s->skipped_copy = 1u;
    } else {
        /* First-time or modified dynamic texture: copy safely into lazy_ring */
        memcpy(gs->lazy_ring + s->ring_ofs, rev_src, bytes);
        s->ext_rev_src  = NULL;
        s->skipped_copy = 0u;
    }
    s->bytes_written = bytes;
    s->linear_hash   = h;
    s->reversed      = 1u;
    s->valid         = 1u;
    gs->trx_active   = 0u;
    gs->trx_lazy_slot = -1;
    gs->vram_bytes_uploaded += (uint64_t)bytes;
    gs->gif_loop_rem -= qwc;
    if (gs->gif_loop_rem == 0u) {
        gs->gif_active = 0u;
    }
    uint64_t dt = ps2cell_time_us() - ti0;
    g_prof_gif_img_us  += dt;
    g_prof_gif_feed_us += dt;
    return 1;
}

int ps2_gs_feed_gif(ps2_gs_t *gs, const void *qwords_le, uint32_t max_qwords) {
    uint64_t t0 = ps2cell_time_us();
    int r = gs_feed_gif_impl(gs, qwords_le, max_qwords, false);
    g_prof_gif_feed_us += (ps2cell_time_us() - t0);
    return r;
}

void ps2_gs_submit_spu_verts(ps2_gs_t *gs, const ps2_gs_vertex_t *verts,
                             uint32_t count, uint8_t prim_type) {
    if (!gs || !verts || count == 0u) return;
    gs->verts_kicked += count;
    gs->prims_drawn  += count / 3u;
    if (gs->batch_count > 0u && gs->batch_prim != prim_type) {
        ps2_gs_flush_batch(gs);
    }
    /* Zero-double-copy fast path: submit large batches directly without staging in gs->batch[] */
    if (count >= 256u && gs->batch_count == 0u) {
        if (gs->draw_cb) gs->draw_cb(gs, verts, count, prim_type, gs->draw_user);
        return;
    }
    if (count >= PS2_GS_BATCH_MAX_VERTS) {
        if (gs->batch_count > 0u) ps2_gs_flush_batch(gs);
        if (gs->draw_cb) gs->draw_cb(gs, verts, count, prim_type, gs->draw_user);
        return;
    }
    if (gs->batch_count + count > PS2_GS_BATCH_MAX_VERTS) {
        ps2_gs_flush_batch(gs);
    }
    gs->batch_prim = prim_type;
    memcpy(&gs->batch[gs->batch_count], verts, (size_t)count * sizeof(ps2_gs_vertex_t));
    gs->batch_count += count;
}

int ps2_gs_init(ps2_gs_t *gs, ps2_gs_draw_cb cb, void *user) {
    if (!gs) return -1;
    memset(gs, 0, sizeof(*gs));
    gs->vram = (uint8_t *)ps2cell_dma_alloc(128u, PS2_GS_VRAM_SIZE);
    if (!gs->vram) return -1;
    gs->owns_vram  = true;
    gs->trx_lazy_slot = -1;
    for (uint32_t i = 0; i < 512u; ++i) gs->lazy_page_owner[i] = -1;
    gs->prmodecont = 1u; /* Hardware PS2 GS reset default: PRMODECONT = 1 (use PRIM) */
    gs->draw_cb    = cb;
    gs->draw_user  = user;
    return 0;
}

void ps2_gs_shutdown(ps2_gs_t *gs) {
    if (!gs) return;
    ps2_gs_flush_batch(gs);
    if (gs->lazy_ring) {
        ps2cell_dma_free(gs->lazy_ring);
        gs->lazy_ring = NULL;
    }
    if (gs->owns_vram && gs->vram) {
        ps2cell_dma_free(gs->vram);
        gs->vram = NULL;
    }
}

/* ============================================================================
 * Active Global Tier 1 Pipeline Instance (VU1 <-> VIF1 <-> GS)
 * ============================================================================ */

static ps2_vu1_t  g_vu0;
static ps2_vif1_t g_vif0;
static ps2_vu1_t  g_vu1;
static ps2_vif1_t g_vif1;
static ps2_gs_t   g_gs;
static bool       g_gfx_inited = false;

static void gs_feed_vu1_xgkick(ps2_gs_t *gs, const ps2_vu1_t *vu, uint32_t qword_addr) {
    if (!vu || !gs) return;

    /* Zero-copy native-endian PATH1 XGKICK parser: reads vu->data[] directly
     * without 16 KB stack bounce or double LE/BE byte-swapping, and specializes
     * the universal PS2 3-register PACKED STQ+RGBAQ+XYZ(F)2 geometry loop! */
    const ps2_vu1_qword_t * const vdata = vu->data;
    uint32_t cur = qword_addr & 0x3FFu;
    uint32_t consumed = 0u;

    while (consumed < PS2_VU1_DATA_QWORDS) {
        const ps2_vu1_qword_t *tag = &vdata[cur];
        uint32_t w0 = tag->u[0];
        uint32_t w1 = tag->u[1];
        uint32_t w2 = tag->u[2];
        uint32_t w3 = tag->u[3];
        cur = (cur + 1u) & 0x3FFu;
        consumed++;

        uint32_t nloop = w0 & 0x7FFFu;
        uint32_t eop   = (w0 >> 15) & 1u;
        bool     pre   = ((w1 >> 14) & 1u) != 0u;
        uint32_t prim  = (w1 >> 15) & 0x7FFu;
        uint32_t flg   = (w1 >> 26) & 3u;
        uint32_t nreg  = (w1 >> 28) & 0xFu;
        if (nreg == 0u) nreg = 16u;
        uint64_t regs  = (uint64_t)w2 | ((uint64_t)w3 << 32);

        gs->giftags_parsed++;

        if ((flg == 0u || flg == 1u) && pre) {
            gs_write_reg(gs, 0x00u, (uint64_t)prim);
        }

        if (nloop == 0u) {
            if (eop) break;
            continue;
        }

        if (flg == 0u) { /* PACKED */
            uint64_t attr      = gs->prmodecont ? gs->prim : gs->prmode;
            uint8_t  prim_type = (uint8_t)(gs->prim & 7u);
            bool     fst       = ((attr >> 8) & 1u) != 0u;

            /* Fast path: 3-register STQ(2) + RGBAQ(1) + XYZF2(4)/XYZ2(5) TRIANGLE/TRISTRIP */
            if (nreg == 3u && (regs == 0x412ULL || regs == 0x512ULL) &&
                !fst && (prim_type == 3u || prim_type == 4u) &&
                consumed + nloop * 3u <= PS2_VU1_DATA_QWORDS)
            {
                const bool     is_xyzf2 = (regs == 0x412ULL);
                const uint8_t  ctxt     = (uint8_t)((attr >> 9) & 1u);
                const uint64_t xyofs    = gs->xyoffset[ctxt];
                const int32_t  ofx      = (int32_t)(xyofs & 0xFFFFu);
                const int32_t  ofy      = (int32_t)((xyofs >> 32) & 0xFFFFu);
                const uint8_t  vflags   = (uint8_t)((((attr >> 4) & 1u) << 1) |
                                                    (((attr >> 6) & 1u) << 2) |
                                                    (((attr >> 3) & 1u) << 3));

                if (gs->batch_count > 0u && gs->batch_prim != prim_type) {
                    ps2_gs_flush_batch(gs);
                }
                gs->batch_prim = prim_type;

#if PS2_GS_USE_ALTIVEC
                /* Pure VMX128 (AltiVec) fast path for Cell PPU & PPC64 BE:
                 * Eliminates GCC 13.2 -mcpu=cell (float)(int32_t) double-rounding +
                 * triple std/lfd 40-cycle LHS stalls and keeps the 3-vertex ring
                 * entirely in 6 VMX128 registers (zero stack vq[] traffic)! */
                static const __vector unsigned int k_mask_xyzf2 = { 0xFFFFu, 0xFFFFu, 0x0FFFFFF0u, 0u };
                static const __vector unsigned int k_mask_xy    = { 0xFFFFu, 0xFFFFu, 0u, 0u };
                static const __vector unsigned int k_sel_w2     = { 0u, 0u, 0xFFFFFFFFu, 0u };
                static const __vector unsigned int k_sel_w3     = { 0u, 0u, 0u, 0xFFFFFFFFu };
                static const __vector unsigned int k_sh4        = { 4u, 4u, 4u, 4u };
                static const __vector unsigned char k_perm_xyz_s = {
                    0,1,2,3, 4,5,6,7, 8,9,10,11, 16,17,18,19
                };
                static const __vector unsigned char k_perm_tq_rgba = {
                    4,5,6,7, 8,9,10,11, 19,23,27,31, 0,0,0,0
                };
                static const __vector unsigned char k_perm_fog_meta = {
                    0,0,0,0, 0,0,0,0, 0,0,0,0, 15, 29,30,31
                };

                const __vector unsigned int v_ofs = { (uint32_t)ofx, (uint32_t)ofy, 0u, 0u };
                const uint32_t meta_u = ((uint32_t)gs->fog << 24) |
                                        ((uint32_t)prim_type << 16) |
                                        ((uint32_t)ctxt << 8) |
                                        (uint32_t)vflags;
                const __vector unsigned char v_meta = (__vector unsigned char)(__vector unsigned int){ 0u, 0u, 0u, meta_u };

                __vector unsigned char vq0_lo = {0}, vq0_hi = {0};
                __vector unsigned char vq1_lo = {0}, vq1_hi = {0};
                __vector unsigned char vq2_lo = {0}, vq2_hi = {0};
                uint32_t vq_cnt = gs->vq_count;
                if (vq_cnt == 1u) {
                    const uint8_t *p0 = (const uint8_t *)&gs->vq[0];
                    vq2_lo = vec_ld(0, p0); vq2_hi = vec_ld(16, p0);
                } else if (vq_cnt == 2u) {
                    const uint8_t *p0 = (const uint8_t *)&gs->vq[0];
                    const uint8_t *p1 = (const uint8_t *)&gs->vq[1];
                    vq1_lo = vec_ld(0, p0); vq1_hi = vec_ld(16, p0);
                    vq2_lo = vec_ld(0, p1); vq2_hi = vec_ld(16, p1);
                } else if (vq_cnt == 3u) {
                    const uint8_t *p0 = (const uint8_t *)&gs->vq[0];
                    const uint8_t *p1 = (const uint8_t *)&gs->vq[1];
                    const uint8_t *p2 = (const uint8_t *)&gs->vq[2];
                    vq0_lo = vec_ld(0, p0); vq0_hi = vec_ld(16, p0);
                    vq1_lo = vec_ld(0, p1); vq1_hi = vec_ld(16, p1);
                    vq2_lo = vec_ld(0, p2); vq2_hi = vec_ld(16, p2);
                }
                uint32_t drawn = 0u;

                for (uint32_t vi = 0u; vi < nloop; ++vi) {
                    const ps2_vu1_qword_t *qs = &vdata[cur];
                    const ps2_vu1_qword_t *qc = &vdata[(cur + 1u) & 0x3FFu];
                    const ps2_vu1_qword_t *qx = &vdata[(cur + 2u) & 0x3FFu];
                    cur = (cur + 3u) & 0x3FFu;

                    __vector unsigned int v_qs = vec_ld(0, qs->u);
                    __vector unsigned int v_qc = vec_ld(0, qc->u);
                    __vector unsigned int v_qx = vec_ld(0, qx->u);
                    uint32_t xw3 = qx->u[3];

                    __vector float v_xyz;
                    __vector unsigned char v_hi;
                    __vector unsigned char v_tq_rgba = vec_perm((__vector unsigned char)v_qs,
                                                                (__vector unsigned char)v_qc,
                                                                k_perm_tq_rgba);
                    if (is_xyzf2) {
                        __vector signed int v_i = (__vector signed int)vec_sub(vec_and(v_qx, k_mask_xyzf2), v_ofs);
                        v_xyz = vec_ctf(v_i, 4);
                        __vector unsigned char v_fm = vec_perm((__vector unsigned char)vec_sr(v_qx, k_sh4),
                                                               v_meta, k_perm_fog_meta);
                        v_hi = vec_sel(v_tq_rgba, v_fm, (__vector unsigned char)k_sel_w3);
                    } else {
                        __vector float v_xy = vec_ctf((__vector signed int)vec_sub(vec_and(v_qx, k_mask_xy), v_ofs), 4);
                        __vector float v_zu = vec_ctf(v_qx, 0);
                        v_xyz = vec_sel(v_xy, v_zu, k_sel_w2);
                        v_hi = vec_sel(v_tq_rgba, v_meta, (__vector unsigned char)k_sel_w3);
                    }
                    __vector unsigned char v_lo = vec_perm((__vector unsigned char)v_xyz,
                                                           (__vector unsigned char)v_qs,
                                                           k_perm_xyz_s);

                    vq0_lo = vq1_lo; vq0_hi = vq1_hi;
                    vq1_lo = vq2_lo; vq1_hi = vq2_hi;
                    vq2_lo = v_lo;   vq2_hi = v_hi;
                    if (vq_cnt < 3u) vq_cnt++;

                    if (vq_cnt == 3u) {
                        if ((xw3 & 0x8000u) == 0u) {
                            if (gs->batch_count + 3u > PS2_GS_BATCH_MAX_VERTS) {
                                ps2_gs_flush_batch(gs);
                                gs->batch_prim = prim_type;
                            }
                            uint32_t bc = gs->batch_count;
                            uint8_t *dst = (uint8_t *)&gs->batch[bc];
                            vec_st(vq0_lo,  0, dst); vec_st(vq0_hi, 16, dst);
                            vec_st(vq1_lo, 32, dst); vec_st(vq1_hi, 48, dst);
                            vec_st(vq2_lo, 64, dst); vec_st(vq2_hi, 80, dst);
                            gs->batch_count = bc + 3u;
                            drawn++;
                        }
                        if (prim_type == 3u) {
                            vq_cnt = 0u;
                        }
                    }
                }

                if (vq_cnt == 1u) {
                    uint8_t *p0 = (uint8_t *)&gs->vq[0];
                    vec_st(vq2_lo, 0, p0); vec_st(vq2_hi, 16, p0);
                } else if (vq_cnt == 2u) {
                    uint8_t *p0 = (uint8_t *)&gs->vq[0];
                    uint8_t *p1 = (uint8_t *)&gs->vq[1];
                    vec_st(vq1_lo, 0, p0); vec_st(vq1_hi, 16, p0);
                    vec_st(vq2_lo, 0, p1); vec_st(vq2_hi, 16, p1);
                } else if (vq_cnt == 3u) {
                    uint8_t *p0 = (uint8_t *)&gs->vq[0];
                    uint8_t *p1 = (uint8_t *)&gs->vq[1];
                    uint8_t *p2 = (uint8_t *)&gs->vq[2];
                    vec_st(vq0_lo, 0, p0); vec_st(vq0_hi, 16, p0);
                    vec_st(vq1_lo, 0, p1); vec_st(vq1_hi, 16, p1);
                    vec_st(vq2_lo, 0, p2); vec_st(vq2_hi, 16, p2);
                }
                gs->vq_count = vq_cnt;
                {
                    uint32_t lcur = (cur - 3u) & 0x3FFu;
                    const ps2_vu1_qword_t *lqs = &vdata[lcur];
                    const ps2_vu1_qword_t *lqc = &vdata[(lcur + 1u) & 0x3FFu];
                    const ps2_vu1_qword_t *lqx = &vdata[(lcur + 2u) & 0x3FFu];
                    gs->st    = (uint64_t)lqs->u[0] | ((uint64_t)lqs->u[1] << 32);
                    gs->rgbaq = ((uint64_t)lqs->u[2] << 32) |
                                (uint64_t)(lqc->u[0] & 0xFFu) |
                                ((uint64_t)(lqc->u[1] & 0xFFu) << 8) |
                                ((uint64_t)(lqc->u[2] & 0xFFu) << 16) |
                                ((uint64_t)(lqc->u[3] & 0xFFu) << 24);
                    if (is_xyzf2) gs->fog = (uint8_t)((lqx->u[3] >> 4) & 0xFFu);
                }
                gs->verts_kicked += nloop;
                gs->prims_drawn  += drawn;
                consumed += nloop * 3u;
#else
                ps2_gs_vertex_t vq[3];
                vq[0] = gs->vq[0];
                vq[1] = gs->vq[1];
                vq[2] = gs->vq[2];
                uint32_t vq_cnt = gs->vq_count;
                uint32_t i0 = 0u, i1 = 1u, i2 = 2u;
                uint32_t drawn = 0u;
                uint8_t  last_fog = gs->fog;
                uint32_t last_su = 0u, last_tu = 0u, last_qu = 0u;
                uint32_t last_r = 0u, last_g = 0u, last_b = 0u, last_a = 0u;

                for (uint32_t vi = 0u; vi < nloop; ++vi) {
                    const ps2_vu1_qword_t *qs = &vdata[cur];
                    const ps2_vu1_qword_t *qc = &vdata[(cur + 1u) & 0x3FFu];
                    const ps2_vu1_qword_t *qx = &vdata[(cur + 2u) & 0x3FFu];
                    cur = (cur + 3u) & 0x3FFu;

                    last_su = qs->u[0]; last_tu = qs->u[1]; last_qu = qs->u[2];
                    last_r  = qc->u[0] & 0xFFu;
                    last_g  = qc->u[1] & 0xFFu;
                    last_b  = qc->u[2] & 0xFFu;
                    last_a  = qc->u[3] & 0xFFu;

                    uint32_t raw_x = qx->u[0] & 0xFFFFu;
                    uint32_t raw_y = qx->u[1] & 0xFFFFu;
                    uint32_t raw_z = is_xyzf2 ? ((qx->u[2] >> 4) & 0xFFFFFFu) : qx->u[2];
                    uint32_t xw3   = qx->u[3];
                    if (is_xyzf2) last_fog = (uint8_t)((xw3 >> 4) & 0xFFu);
                    bool no_draw = ((xw3 >> 15) & 1u) != 0u;

                    ps2_gs_vertex_t *slot;
                    if (vq_cnt < 3u) {
                        slot = &vq[vq_cnt++];
                    } else {
                        /* Rotate 3-slot ring in O(1) without 192-byte struct shifts! */
                        uint32_t old0 = i0;
                        i0 = i1; i1 = i2; i2 = old0;
                        slot = &vq[i2];
                    }
                    slot->x = (float)((int32_t)raw_x - ofx) * (1.0f / 16.0f);
                    slot->y = (float)((int32_t)raw_y - ofy) * (1.0f / 16.0f);
                    slot->z = (float)raw_z;
                    slot->s = qs->f[0];
                    slot->t = qs->f[1];
                    slot->q = qs->f[2];
                    slot->r = (uint8_t)last_r;
                    slot->g = (uint8_t)last_g;
                    slot->b = (uint8_t)last_b;
                    slot->a = (uint8_t)last_a;
                    slot->fog       = last_fog;
                    slot->prim_type = prim_type;
                    slot->ctxt      = ctxt;
                    slot->flags     = vflags;

                    if (vq_cnt == 3u) {
                        if (!no_draw) {
                            if (gs->batch_count + 3u > PS2_GS_BATCH_MAX_VERTS) {
                                ps2_gs_flush_batch(gs);
                                gs->batch_prim = prim_type;
                            }
                            uint32_t bc = gs->batch_count;
                            gs->batch[bc + 0u] = vq[i0];
                            gs->batch[bc + 1u] = vq[i1];
                            gs->batch[bc + 2u] = vq[i2];
                            gs->batch_count = bc + 3u;
                            drawn++;
                        }
                        if (prim_type == 3u) {
                            vq_cnt = 0u;
                            i0 = 0u; i1 = 1u; i2 = 2u;
                        }
                    }
                }

                gs->vq[0] = vq[i0];
                gs->vq[1] = vq[i1];
                gs->vq[2] = vq[i2];
                gs->vq_count = vq_cnt;
                gs->st    = (uint64_t)last_su | ((uint64_t)last_tu << 32);
                gs->rgbaq = ((uint64_t)last_qu << 32) | (uint64_t)last_r |
                            ((uint64_t)last_g << 8) | ((uint64_t)last_b << 16) | ((uint64_t)last_a << 24);
                gs->fog   = last_fog;
                gs->verts_kicked += nloop;
                gs->prims_drawn  += drawn;
                consumed += nloop * 3u;
#endif
            } else {
                uint32_t total_qws = nloop * nreg;
                if (consumed + total_qws > PS2_VU1_DATA_QWORDS) {
                    total_qws = PS2_VU1_DATA_QWORDS - consumed;
                }
                uint32_t ridx = 0u;
                for (uint32_t k = 0u; k < total_qws; ++k) {
                    const ps2_vu1_qword_t *q = &vdata[cur];
                    cur = (cur + 1u) & 0x3FFu;
                    uint8_t desc = (uint8_t)((regs >> (ridx * 4u)) & 0xFu);
                    if (++ridx >= nreg) ridx = 0u;

                    switch (desc) {
                        case 0x0u: gs_write_reg(gs, 0x00u, (uint64_t)q->u[0] | ((uint64_t)q->u[1] << 32)); break;
                        case 0x1u: {
                            uint64_t q_hi = gs->rgbaq & 0xFFFFFFFF00000000ULL;
                            gs->rgbaq = q_hi | (uint64_t)(q->u[0] & 0xFFu) |
                                        ((uint64_t)(q->u[1] & 0xFFu) << 8) |
                                        ((uint64_t)(q->u[2] & 0xFFu) << 16) |
                                        ((uint64_t)(q->u[3] & 0xFFu) << 24);
                            break;
                        }
                        case 0x2u:
                            gs->st = (uint64_t)q->u[0] | ((uint64_t)q->u[1] << 32);
                            gs->rgbaq = (gs->rgbaq & 0xFFFFFFFFULL) | ((uint64_t)q->u[2] << 32);
                            break;
                        case 0x3u:
                            gs->uv = (uint64_t)(q->u[0] & 0x3FFFu) | ((uint64_t)(q->u[1] & 0x3FFFu) << 16);
                            break;
                        case 0x4u:
                            gs->fog = (uint8_t)((q->u[3] >> 4) & 0xFFu);
                            gs_kick_vertex(gs, q->u[0] & 0xFFFFu, q->u[1] & 0xFFFFu,
                                           (q->u[2] >> 4) & 0xFFFFFFu, ((q->u[3] >> 15) & 1u) != 0u);
                            break;
                        case 0x5u:
                            gs_kick_vertex(gs, q->u[0] & 0xFFFFu, q->u[1] & 0xFFFFu,
                                           q->u[2], ((q->u[3] >> 15) & 1u) != 0u);
                            break;
                        case 0xEu:
                            gs_write_reg(gs, (uint8_t)(q->u[2] & 0xFFu),
                                         (uint64_t)q->u[0] | ((uint64_t)q->u[1] << 32));
                            break;
                        default:
                            break;
                    }
                }
                consumed += total_qws;
            }
        } else if (flg == 1u) { /* REGLIST */
            uint32_t rem_regs = nloop * nreg;
            uint32_t total_qws = (rem_regs + 1u) >> 1;
            if (consumed + total_qws > PS2_VU1_DATA_QWORDS) {
                total_qws = PS2_VU1_DATA_QWORDS - consumed;
            }
            uint32_t ridx = 0u;
            for (uint32_t k = 0u; k < total_qws && rem_regs > 0u; ++k) {
                const ps2_vu1_qword_t *q = &vdata[cur];
                cur = (cur + 1u) & 0x3FFu;
                for (int half = 0; half < 2 && rem_regs > 0u; ++half) {
                    uint8_t desc = (uint8_t)((regs >> (ridx * 4u)) & 0xFu);
                    uint64_t val = half ? ((uint64_t)q->u[2] | ((uint64_t)q->u[3] << 32))
                                        : ((uint64_t)q->u[0] | ((uint64_t)q->u[1] << 32));
                    if (desc != 0xFu) gs_write_reg(gs, desc, val);
                    if (++ridx >= nreg) ridx = 0u;
                    rem_regs--;
                }
            }
            consumed += total_qws;
        } else { /* IMAGE */
            uint32_t total_qws = nloop;
            if (consumed + total_qws > PS2_VU1_DATA_QWORDS) {
                total_qws = PS2_VU1_DATA_QWORDS - consumed;
            }
            for (uint32_t k = 0u; k < total_qws; ++k) {
                const ps2_vu1_qword_t *q = &vdata[cur];
                cur = (cur + 1u) & 0x3FFu;
                uint8_t le_qw[16];
                ps2_wr_le32(le_qw + 0, q->u[0]); ps2_wr_le32(le_qw + 4, q->u[1]);
                ps2_wr_le32(le_qw + 8, q->u[2]); ps2_wr_le32(le_qw + 12, q->u[3]);
                gs_write_hwreg_image_bulk(gs, le_qw, 1u);
            }
            consumed += total_qws;
        }

        if (eop) break;
    }
}

uint64_t g_prof_xgkick_us = 0ULL;

static void global_xgkick_cb(ps2_vu1_t *vu, uint32_t qword_addr, void *user) {
    uint64_t tx0 = ps2cell_time_us();
    gs_feed_vu1_xgkick((ps2_gs_t *)user, vu, qword_addr);
    g_prof_xgkick_us += (ps2cell_time_us() - tx0);
}

int ps2cell_gfx_init(void) {
    if (g_gfx_inited) return 0;
    if (ps2_gs_init(&g_gs, NULL, NULL) != 0) return -1;
    ps2_vu1_init(&g_vu0, NULL, NULL);
    ps2_vif1_init(&g_vif0, &g_vu0, NULL);
    ps2_vu1_init(&g_vu1, global_xgkick_cb, &g_gs);
    ps2_vif1_init(&g_vif1, &g_vu1, &g_gs);
    g_gfx_inited = true;
    return 0;
}

void ps2cell_gfx_shutdown(void) {
    if (!g_gfx_inited) return;
    ps2_gs_shutdown(&g_gs);
    g_gfx_inited = false;
}

ps2_vif1_t *ps2cell_get_vif0(void) { return g_gfx_inited ? &g_vif0 : NULL; }
ps2_vu1_t  *ps2cell_get_vu0(void)  { return g_gfx_inited ? &g_vu0  : NULL; }
ps2_vif1_t *ps2cell_get_vif1(void) { return g_gfx_inited ? &g_vif1 : NULL; }
ps2_vu1_t  *ps2cell_get_vu1(void)  { return g_gfx_inited ? &g_vu1  : NULL; }
ps2_gs_t   *ps2cell_get_gs(void)   { return g_gfx_inited ? &g_gs   : NULL; }
