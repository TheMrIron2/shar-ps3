/* Clean-Room PlayStation 2 IPU (Image Processing Unit) MPEG-2 Intra-Frame
 * Hardware Decoder (ISO/IEC 13818-2 + Sony PS2 EE User's Manual §7).
 *
 * Completely game-agnostic inside libps2cell: supports DMAC Ch4 (toIPU)
 * backpressured bitstream streaming, DMAC Ch3 (fromIPU) split-chunk output
 * DMA with completion IRQ, full MPEG-2/MPEG-1 Intra VLC Tables B.1/B.2/B.12/
 * B.13/B.14/B.15, Zig-Zag & Alternate scan, linear & non-linear q_scale,
 * SETIQ quantizer matrices, separable LLM 8x8 integer IDCT, frame & field
 * DCT interleaving, and ITU-R BT.601 YCbCr 4:2:0 -> RGBA32 CSC. */

#include "ps2cell/ipu.h"
#include "ps2cell/ps2cell.h"

#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * ISO/IEC 13818-2 Standard Tables (Public MPEG-2 Video Specification)
 * ============================================================================ */

static const uint8_t k_default_intra_qmat[64] = {
     8, 16, 19, 22, 26, 27, 29, 34,
    16, 16, 22, 24, 27, 29, 34, 37,
    19, 22, 26, 27, 29, 34, 34, 38,
    22, 22, 26, 27, 29, 34, 37, 40,
    22, 26, 27, 29, 32, 35, 40, 48,
    26, 27, 29, 32, 35, 40, 48, 58,
    26, 27, 29, 34, 38, 46, 56, 69,
    27, 29, 35, 38, 46, 56, 69, 83
};

static const uint8_t k_scan_zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

static const uint8_t k_scan_alternate[64] = {
     0,  8, 16, 24,  1,  9,  2, 10,
    17, 25, 32, 40, 48, 56, 57, 49,
    41, 33, 26, 18,  3, 11,  4, 12,
    19, 27, 34, 42, 50, 58, 35, 43,
    51, 59, 20, 28,  5, 13,  6, 14,
    21, 29, 36, 44, 52, 60, 37, 45,
    53, 61, 22, 30,  7, 15, 23, 31,
    38, 46, 54, 62, 39, 47, 55, 63
};

static const uint8_t k_qscale_nonlinear[32] = {
    0,  1,  2,  3,  4,  5,  6,  7,
    8, 10, 12, 14, 16, 18, 20, 22,
   24, 28, 32, 36, 40, 44, 48, 52,
   56, 64, 72, 80, 88, 96,104,112
};

typedef struct vlc_ac_entry {
    uint16_t code;  /* Right-aligned code bits */
    uint8_t  len;   /* Bit length (excluding sign bit) */
    uint8_t  run;   /* Run of zeros (255 = EOB, 254 = ESC) */
    uint8_t  level; /* Unsigned magnitude */
} vlc_ac_entry_t;

/* ISO/IEC 13818-2 Table B.14 (DCT Coefficients Table Zero, IVF=0) */
static const vlc_ac_entry_t k_vlc_b14[] = {
    { 0x0002,  2, 255,  0 }, /* EOB (10) */
    { 0x0001,  6, 254,  0 }, /* ESC (000001) */
    { 0x0003,  2,  0,  1 },  /* 11s */
    { 0x0003,  3,  1,  1 },  /* 011s */
    { 0x0004,  4,  0,  2 },  /* 0100s */
    { 0x0005,  4,  2,  1 },  /* 0101s */
    { 0x0005,  5,  0,  3 },  /* 00101s */
    { 0x0007,  5,  3,  1 },  /* 00111s */
    { 0x0006,  5,  4,  1 },  /* 00110s */
    { 0x0006,  6,  1,  2 },  /* 000110s */
    { 0x0007,  6,  5,  1 },  /* 000111s */
    { 0x0005,  6,  6,  1 },  /* 000101s */
    { 0x0004,  6,  7,  1 },  /* 000100s */
    { 0x0006,  7,  0,  4 },  /* 0000110s */
    { 0x0004,  7,  2,  2 },  /* 0000100s */
    { 0x0007,  7,  8,  1 },  /* 0000111s */
    { 0x0005,  7,  9,  1 },  /* 0000101s */
    { 0x0026,  8,  0,  5 },  /* 00100110s */
    { 0x0021,  8,  0,  6 },  /* 00100001s */
    { 0x0025,  8,  1,  3 },  /* 00100101s */
    { 0x0024,  8,  3,  2 },  /* 00100100s */
    { 0x0027,  8, 10,  1 },  /* 00100111s */
    { 0x0023,  8, 11,  1 },  /* 00100011s */
    { 0x0022,  8, 12,  1 },  /* 00100010s */
    { 0x0020,  8, 13,  1 },  /* 00100000s */
    { 0x000A, 10,  0,  7 },  /* 0000001010s */
    { 0x000C, 10,  1,  4 },  /* 0000001100s */
    { 0x000B, 10,  2,  3 },  /* 0000001011s */
    { 0x000F, 10,  4,  2 },  /* 0000001111s */
    { 0x0009, 10,  5,  2 },  /* 0000001001s */
    { 0x000E, 10, 14,  1 },  /* 0000001110s */
    { 0x000D, 10, 15,  1 },  /* 0000001101s */
    { 0x0008, 10, 16,  1 },  /* 0000001000s */
    { 0x001D, 12,  0,  8 },  /* 000000011101s */
    { 0x0018, 12,  0,  9 },  /* 000000011000s */
    { 0x0013, 12,  0, 10 },  /* 000000010011s */
    { 0x0010, 12,  0, 11 },  /* 000000010000s */
    { 0x001B, 12,  1,  5 },  /* 000000011011s */
    { 0x0014, 12,  2,  4 },  /* 000000010100s */
    { 0x001C, 12,  3,  3 },  /* 000000011100s */
    { 0x0012, 12,  4,  3 },  /* 000000010010s */
    { 0x001E, 12,  6,  2 },  /* 000000011110s */
    { 0x0015, 12,  7,  2 },  /* 000000010101s */
    { 0x0011, 12,  8,  2 },  /* 000000010001s */
    { 0x001F, 12, 17,  1 },  /* 000000011111s */
    { 0x001A, 12, 18,  1 },  /* 000000011010s */
    { 0x0019, 12, 19,  1 },  /* 000000011001s */
    { 0x0017, 12, 20,  1 },  /* 000000010111s */
    { 0x0016, 12, 21,  1 },  /* 000000010110s */
    { 0x001A, 13,  0, 12 },  /* 0000000011010s */
    { 0x0019, 13,  0, 13 },  /* 0000000011001s */
    { 0x0018, 13,  0, 14 },  /* 0000000011000s */
    { 0x0017, 13,  0, 15 },  /* 0000000010111s */
    { 0x0016, 13,  1,  6 },  /* 0000000010110s */
    { 0x0015, 13,  1,  7 },  /* 0000000010101s */
    { 0x0014, 13,  2,  5 },  /* 0000000010100s */
    { 0x0013, 13,  3,  4 },  /* 0000000010011s */
    { 0x0012, 13,  5,  3 },  /* 0000000010010s */
    { 0x0011, 13,  9,  2 },  /* 0000000010001s */
    { 0x0010, 13, 10,  2 },  /* 0000000010000s */
    { 0x001F, 13, 22,  1 },  /* 0000000011111s */
    { 0x001E, 13, 23,  1 },  /* 0000000011110s */
    { 0x001D, 13, 24,  1 },  /* 0000000011101s */
    { 0x001C, 13, 25,  1 },  /* 0000000011100s */
    { 0x001B, 13, 26,  1 },  /* 0000000011011s */
    { 0x001F, 14,  0, 16 },
    { 0x001E, 14,  0, 17 },
    { 0x001D, 14,  0, 18 },
    { 0x001C, 14,  0, 19 },
    { 0x001B, 14,  0, 20 },
    { 0x001A, 14,  0, 21 },
    { 0x0019, 14,  0, 22 },
    { 0x0018, 14,  0, 23 },
    { 0x0017, 14,  0, 24 },
    { 0x0016, 14,  0, 25 },
    { 0x0015, 14,  0, 26 },
    { 0x0014, 14,  0, 27 },
    { 0x0013, 14,  0, 28 },
    { 0x0012, 14,  0, 29 },
    { 0x0011, 14,  0, 30 },
    { 0x0010, 14,  0, 31 },
    { 0x001F, 15,  1,  8 },  /* 000000000011111s */
    { 0x001E, 15,  1,  9 },  /* 000000000011110s */
    { 0x001D, 15,  1, 10 },  /* 000000000011101s */
    { 0x001C, 15,  1, 11 },  /* 000000000011100s */
    { 0x001B, 15,  1, 12 },  /* 000000000011011s */
    { 0x001A, 15,  1, 13 },  /* 000000000011010s */
    { 0x0019, 15,  1, 14 },  /* 000000000011001s */
    { 0x0018, 15,  0, 32 },  /* 000000000011000s */
    { 0x0017, 15,  0, 33 },  /* 000000000010111s */
    { 0x0016, 15,  0, 34 },  /* 000000000010110s */
    { 0x0015, 15,  0, 35 },  /* 000000000010101s */
    { 0x0014, 15,  0, 36 },  /* 000000000010100s */
    { 0x0013, 15,  0, 37 },  /* 000000000010011s */
    { 0x0012, 15,  0, 38 },  /* 000000000010010s */
    { 0x0011, 15,  0, 39 },  /* 000000000010001s */
    { 0x0010, 15,  0, 40 },  /* 000000000010000s */
    { 0x001F, 16, 27,  1 },  /* 0000000000011111s */
    { 0x001E, 16, 28,  1 },  /* 0000000000011110s */
    { 0x001D, 16, 29,  1 },  /* 0000000000011101s */
    { 0x001C, 16, 30,  1 },  /* 0000000000011100s */
    { 0x001B, 16, 31,  1 },  /* 0000000000011011s */
    { 0x001A, 16, 11,  2 },  /* 0000000000011010s */
    { 0x0019, 16, 12,  2 },  /* 0000000000011001s */
    { 0x0018, 16, 13,  2 },  /* 0000000000011000s */
    { 0x0017, 16, 14,  2 },  /* 0000000000010111s */
    { 0x0016, 16, 15,  2 },  /* 0000000000010110s */
    { 0x0015, 16, 16,  2 },  /* 0000000000010101s */
    { 0x0014, 16,  6,  3 },  /* 0000000000010100s */
    { 0x0013, 16,  1, 15 },  /* 0000000000010011s */
    { 0x0012, 16,  1, 16 },  /* 0000000000010010s */
    { 0x0011, 16,  1, 17 },  /* 0000000000010001s */
    { 0x0010, 16,  1, 18 }   /* 0000000000010000s */
};

/* Exact ISO/IEC 13818-2 Table B.15 (DCT Coefficients Table One, IVF=1) */
static const vlc_ac_entry_t k_vlc_b15_exact[] = {
    { 0x0006,  4, 255,  0 }, /* EOB: 0110 */
    { 0x0001,  6, 254,  0 }, /* ESC: 000001 */
    { 0x0002,  2,  0,  1 },  /* 10s */
    { 0x0006,  3,  0,  2 },  /* 110s */
    { 0x0002,  3,  1,  1 },  /* 010s */
    { 0x0007,  4,  0,  3 },  /* 0111s */
    { 0x000E,  4,  2,  1 },  /* 1110s */
    { 0x0007,  5,  0,  4 },  /* 00111s */
    { 0x001E,  5,  0,  5 },  /* 11110s */
    { 0x0006,  5,  1,  2 },  /* 00110s */
    { 0x001F,  5,  3,  1 },  /* 11111s */
    { 0x0005,  5,  4,  1 },  /* 00101s */
    { 0x0007,  6,  0,  6 },  /* 000111s */
    { 0x0006,  6,  0,  7 },  /* 000110s */
    { 0x0005,  6,  5,  1 },  /* 000101s */
    { 0x0004,  6,  6,  1 },  /* 000100s */
    { 0x0007,  7,  0,  8 },  /* 0000111s */
    { 0x0006,  7,  1,  3 },  /* 0000110s */
    { 0x0005,  7,  2,  2 },  /* 0000101s */
    { 0x0004,  7,  7,  1 },  /* 0000100s */
    { 0x0027,  8,  0,  9 },  /* 00100111s */
    { 0x0026,  8,  0, 10 },  /* 00100110s */
    { 0x0025,  8,  0, 11 },  /* 00100101s */
    { 0x0024,  8,  1,  4 },  /* 00100100s */
    { 0x0023,  8,  3,  2 },  /* 00100011s */
    { 0x0022,  8,  8,  1 },  /* 00100010s */
    { 0x0021,  8,  9,  1 },  /* 00100001s */
    { 0x0020,  8, 10,  1 },  /* 00100000s */
    { 0x000F, 10,  0, 12 },  /* 0000001111s */
    { 0x000E, 10,  0, 13 },  /* 0000001110s */
    { 0x000D, 10,  0, 14 },  /* 0000001101s */
    { 0x000C, 10,  0, 15 },  /* 0000001100s */
    { 0x000B, 10,  1,  5 },  /* 0000001011s */
    { 0x000A, 10,  2,  3 },  /* 0000001010s */
    { 0x0009, 10,  4,  2 },  /* 0000001001s */
    { 0x0008, 10, 11,  1 },  /* 0000001000s */
    { 0x001F, 12,  0, 16 },
    { 0x001E, 12,  0, 17 },
    { 0x001D, 12,  0, 18 },
    { 0x001C, 12,  0, 19 },
    { 0x001B, 12,  0, 20 },
    { 0x001A, 12,  0, 21 },
    { 0x0019, 12,  0, 22 },
    { 0x0018, 12,  0, 23 },
    { 0x0017, 12,  1,  6 },
    { 0x0016, 12,  2,  4 },
    { 0x0015, 12,  3,  3 },
    { 0x0014, 12,  5,  2 },
    { 0x0013, 12, 12,  1 },
    { 0x0012, 12, 13,  1 },
    { 0x0011, 12, 14,  1 },
    { 0x0010, 12, 15,  1 },
    { 0x001F, 13,  0, 24 },
    { 0x001E, 13,  0, 25 },
    { 0x001D, 13,  0, 26 },
    { 0x001C, 13,  0, 27 },
    { 0x001B, 13,  0, 28 },
    { 0x001A, 13,  0, 29 },
    { 0x0019, 13,  0, 30 },
    { 0x0018, 13,  0, 31 },
    { 0x0017, 13,  1,  7 },
    { 0x0016, 13,  2,  5 },
    { 0x0015, 13,  4,  3 },
    { 0x0014, 13,  6,  2 },
    { 0x0013, 13,  7,  2 },
    { 0x0012, 13, 16,  1 },
    { 0x0011, 13, 17,  1 },
    { 0x0010, 13, 18,  1 },
    { 0x001F, 14,  0, 32 },
    { 0x001E, 14,  0, 33 },
    { 0x001D, 14,  0, 34 },
    { 0x001C, 14,  0, 35 },
    { 0x001B, 14,  0, 36 },
    { 0x001A, 14,  0, 37 },
    { 0x0019, 14,  0, 38 },
    { 0x0018, 14,  0, 39 },
    { 0x0017, 14,  0, 40 },
    { 0x0016, 14,  1,  8 },
    { 0x0015, 14,  1,  9 },
    { 0x0014, 14,  1, 10 },
    { 0x0013, 14,  3,  4 },
    { 0x0012, 14,  8,  2 },
    { 0x0011, 14, 19,  1 },
    { 0x0010, 14, 20,  1 },
    { 0x001F, 15,  1, 11 },
    { 0x001E, 15,  1, 12 },
    { 0x001D, 15,  1, 13 },
    { 0x001C, 15,  1, 14 },
    { 0x001B, 15,  1, 15 },
    { 0x001A, 15,  1, 16 },
    { 0x0019, 15,  1, 17 },
    { 0x0018, 15,  1, 18 },
    { 0x0017, 15,  5,  3 },
    { 0x0016, 15,  9,  2 },
    { 0x0015, 15, 10,  2 },
    { 0x0014, 15, 21,  1 },
    { 0x0013, 15, 22,  1 },
    { 0x0012, 15, 23,  1 },
    { 0x0011, 15, 24,  1 },
    { 0x0010, 15, 25,  1 },
    { 0x001F, 16,  6,  3 },
    { 0x001E, 16, 11,  2 },
    { 0x001D, 16, 12,  2 },
    { 0x001C, 16, 13,  2 },
    { 0x001B, 16, 14,  2 },
    { 0x001A, 16, 15,  2 },
    { 0x0019, 16, 16,  2 },
    { 0x0018, 16, 26,  1 },
    { 0x0017, 16, 27,  1 },
    { 0x0016, 16, 28,  1 },
    { 0x0015, 16, 29,  1 },
    { 0x0014, 16, 30,  1 },
    { 0x0013, 16, 31,  1 }
};

/* Fast O(1) prefix lookup tables for B.14 and B.15 (two-level: 8-bit primary + 8-bit sub for 0x00..0x03) */
typedef struct vlc_lut_entry {
    uint8_t run;
    uint8_t level;
    uint8_t len;   /* 0 = invalid / subtable */
    uint8_t pad;
} vlc_lut_entry_t;

static vlc_lut_entry_t g_b14_hi[256];
static vlc_lut_entry_t g_b14_lo[1024]; /* Indexed by bits[9:0] when top 6 bits == 0 (lengths 9..16) */
static vlc_lut_entry_t g_b15_hi[256];
static vlc_lut_entry_t g_b15_lo[1024];
static uint8_t         g_clip_u8[1024]; /* Offset +384: clamps [-384..+639] -> [0..255] branchlessly */
static int32_t         g_y_tab[256];
static int32_t         g_cr_r[256];
static int32_t         g_cr_g[256];
static int32_t         g_cb_g[256];
static int32_t         g_cb_b[256];
static bool            g_vlc_built = false;

static void build_ac_lut(const vlc_ac_entry_t *tbl, size_t n,
                         vlc_lut_entry_t hi[256], vlc_lut_entry_t lo[1024]) {
    memset(hi, 0, 256 * sizeof(vlc_lut_entry_t));
    memset(lo, 0, 1024 * sizeof(vlc_lut_entry_t));
    for (size_t i = 0; i < n; ++i) {
        uint32_t c = tbl[i].code;
        uint32_t l = tbl[i].len;
        if (l <= 8u) {
            uint32_t sh = 8u - l;
            uint32_t base = c << sh;
            uint32_t cnt = 1u << sh;
            for (uint32_t k = 0; k < cnt; ++k) {
                hi[base + k].run   = tbl[i].run;
                hi[base + k].level = tbl[i].level;
                hi[base + k].len   = (uint8_t)l;
            }
        } else {
            /* All MPEG-2 B.14/B.15 codes of length 9..16 start with at least 6 zero bits! */
            uint32_t sh = 16u - l;
            uint32_t base = (c << sh) & 1023u;
            uint32_t cnt = 1u << sh;
            for (uint32_t k = 0; k < cnt; ++k) {
                lo[base + k].run   = tbl[i].run;
                lo[base + k].level = tbl[i].level;
                lo[base + k].len   = (uint8_t)l;
            }
        }
    }
}

static void ipu_ensure_vlc_tables(void) {
    if (g_vlc_built) return;
    build_ac_lut(k_vlc_b14, sizeof(k_vlc_b14) / sizeof(k_vlc_b14[0]), g_b14_hi, g_b14_lo);
    build_ac_lut(k_vlc_b15_exact, sizeof(k_vlc_b15_exact) / sizeof(k_vlc_b15_exact[0]), g_b15_hi, g_b15_lo);
    for (int i = 0; i < 1024; ++i) {
        int v = i - 384;
        g_clip_u8[i] = (v < 0) ? 0u : ((v > 255) ? 255u : (uint8_t)v);
    }
    for (int i = 0; i < 256; ++i) {
        g_y_tab[i] = (i - 16) * 1192 + 512;
        int d = i - 128;
        g_cr_r[i]  =  1634 * d;
        g_cr_g[i]  =  -833 * d;
        g_cb_g[i]  =  -401 * d;
        g_cb_b[i]  =  2066 * d;
    }
    g_vlc_built = true;
}

/* ============================================================================
 * High-Speed 64-Bit Register-Cached Bitstream Reader
 * ============================================================================ */

#define IPU_IN_BUF_CAP   (1024u * 1024u) /* 1 MB linear sliding bitstream buffer */
#define IPU_OUT_BUF_CAP  (2u * 1024u * 1024u) /* 2 MB decoded RGB32 output staging */

typedef struct ipu_bitreader {
    const uint8_t *buf;
    uint32_t       size_bytes;
    uint32_t       byte_pos;
    uint64_t       cache;
    uint32_t       bits;
} ipu_bitreader_t;

static inline void br_fill(ipu_bitreader_t *br) {
    if (br->bits <= 32u) {
        if (__builtin_expect(br->byte_pos + 4u <= br->size_bytes, 1)) {
            uint32_t w;
            memcpy(&w, br->buf + br->byte_pos, 4u);
#if !defined(__BYTE_ORDER__) || (__BYTE_ORDER__ != __ORDER_BIG_ENDIAN__)
            w = __builtin_bswap32(w);
#endif
            br->cache    |= ((uint64_t)w << (32u - br->bits));
            br->bits     += 32u;
            br->byte_pos += 4u;
        } else {
            while (br->bits <= 56u && br->byte_pos < br->size_bytes) {
                br->cache |= ((uint64_t)br->buf[br->byte_pos++] << (56u - br->bits));
                br->bits  += 8u;
            }
        }
    }
}

static inline void br_init(ipu_bitreader_t *br, const uint8_t *buf, uint32_t size_bytes, uint32_t bit_pos) {
    br->buf        = buf;
    br->size_bytes = size_bytes;
    br->byte_pos   = bit_pos >> 3;
    br->cache      = 0ULL;
    br->bits       = 0u;
    br_fill(br);
    br_fill(br);
    uint32_t rem = bit_pos & 7u;
    if (rem && br->bits >= rem) {
        br->cache <<= rem;
        br->bits   -= rem;
    }
}

static inline uint32_t br_bit_pos(const ipu_bitreader_t *br) {
    return (br->byte_pos << 3) - br->bits;
}

static inline uint32_t br_bits_left(const ipu_bitreader_t *br) {
    uint32_t rem_bytes = (br->byte_pos < br->size_bytes) ? (br->size_bytes - br->byte_pos) : 0u;
    return br->bits + (rem_bytes << 3);
}

static inline uint32_t br_peek32(ipu_bitreader_t *br) {
    br_fill(br);
    return (uint32_t)(br->cache >> 32);
}

static inline uint32_t br_peek(ipu_bitreader_t *br, uint32_t n) {
    br_fill(br);
    return (uint32_t)(br->cache >> (64u - n));
}

static inline void br_skip(ipu_bitreader_t *br, uint32_t n) {
    br->cache <<= n;
    br->bits   -= n;
}

static inline uint32_t br_read(ipu_bitreader_t *br, uint32_t n) {
    br_fill(br);
    uint32_t v = (uint32_t)(br->cache >> (64u - n));
    br->cache <<= n;
    br->bits   -= n;
    return v;
}

/* Table B.1: macroblock_address_increment (returns >=1, or 0 on start code / error) */
static int decode_mbai(ipu_bitreader_t *br) {
    int total = 0;
    for (;;) {
        uint32_t p = br_peek(br, 11u);
        if (p >= 1024u) { br_skip(br, 1u); return total + 1; }
        if (p >= 768u)  { br_skip(br, 3u); return total + 2; }
        if (p >= 512u)  { br_skip(br, 3u); return total + 3; }
        if (p >= 384u)  { br_skip(br, 4u); return total + 4; }
        if (p >= 256u)  { br_skip(br, 4u); return total + 5; }
        if (p >= 192u)  { br_skip(br, 5u); return total + 6; }
        if (p >= 128u)  { br_skip(br, 5u); return total + 7; }
        if (p >= 112u)  { br_skip(br, 7u); return total + 8; }
        if (p >= 96u)   { br_skip(br, 7u); return total + 9; }
        if (p >= 88u)   { br_skip(br, 8u); return total + 10; }
        if (p >= 80u)   { br_skip(br, 8u); return total + 11; }
        if (p >= 72u)   { br_skip(br, 8u); return total + 12; }
        if (p >= 64u)   { br_skip(br, 8u); return total + 13; }
        if (p >= 56u)   { br_skip(br, 8u); return total + 14; }
        if (p >= 48u)   { br_skip(br, 8u); return total + 15; }
        if (p == 0x008u) { br_skip(br, 11u); total += 33; continue; } /* MBA escape */
        if (p == 0x00Fu) { br_skip(br, 11u); continue; }              /* MPEG-1 stuffing */
        /* ISO/IEC 13818-2 Table B.1: 11-bit codes (p=24..35 -> 33..22) and 10-bit codes (p=36..47 -> 21..16) */
        static const uint8_t k_mbai_16_33[24] = {
            33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, /* p = 24..35 (11-bit) */
            21, 21, 20, 20, 19, 19, 18, 18, 17, 17, 16, 16  /* p = 36..47 (10-bit) */
        };
        if (p >= 24u && p < 48u) {
            uint32_t len = (p >= 36u) ? 10u : 11u;
            br_skip(br, len);
            return total + (int)k_mbai_16_33[p - 24u];
        }
        return 0; /* Start code or invalid */
    }
}

static int decode_dc_size_luma(ipu_bitreader_t *br) {
    uint32_t p = br_peek(br, 9u);
    if (p < 128u) { br_skip(br, 2u); return 1; }
    if (p < 256u) { br_skip(br, 2u); return 2; }
    if (p < 320u) { br_skip(br, 3u); return 0; }
    if (p < 384u) { br_skip(br, 3u); return 3; }
    if (p < 448u) { br_skip(br, 3u); return 4; }
    if (p < 480u) { br_skip(br, 4u); return 5; }
    if (p < 496u) { br_skip(br, 5u); return 6; }
    if (p < 504u) { br_skip(br, 6u); return 7; }
    if (p < 508u) { br_skip(br, 7u); return 8; }
    if (p < 510u) { br_skip(br, 8u); return 9; }
    br_skip(br, 9u);
    return (p == 510u) ? 10 : 11;
}

static int decode_dc_size_chroma(ipu_bitreader_t *br) {
    uint32_t p = br_peek(br, 10u);
    if (p < 256u)  { br_skip(br, 2u); return 0; }
    if (p < 512u)  { br_skip(br, 2u); return 1; }
    if (p < 768u)  { br_skip(br, 2u); return 2; }
    if (p < 896u)  { br_skip(br, 3u); return 3; }
    if (p < 960u)  { br_skip(br, 4u); return 4; }
    if (p < 992u)  { br_skip(br, 5u); return 5; }
    if (p < 1008u) { br_skip(br, 6u); return 6; }
    if (p < 1016u) { br_skip(br, 7u); return 7; }
    if (p < 1020u) { br_skip(br, 8u); return 8; }
    if (p < 1022u) { br_skip(br, 9u); return 9; }
    br_skip(br, 10u);
    return (p == 1022u) ? 10 : 11;
}

static inline int decode_dc_diff(ipu_bitreader_t *br, int size) {
    if (size <= 0) return 0;
    int v = (int)br_read(br, (uint32_t)size);
    if (v < (1 << (size - 1))) {
        v -= (1 << size) - 1;
    }
    return v;
}

/* ============================================================================
 * Fast IEEE 1180-Compliant Separable 8x8 Integer IDCT (LLM / Chen)
 * ============================================================================ */

#define W1 2841 /* 2048*sqrt(2)*cos(1*pi/16) */
#define W2 2676 /* 2048*sqrt(2)*cos(2*pi/16) */
#define W3 2408 /* 2048*sqrt(2)*cos(3*pi/16) */
#define W5 1609 /* 2048*sqrt(2)*cos(5*pi/16) */
#define W6 1108 /* 2048*sqrt(2)*cos(6*pi/16) */
#define W7  565 /* 2048*sqrt(2)*cos(7*pi/16) */

static void idct_row(int16_t *blk) {
    int x0, x1, x2, x3, x4, x5, x6, x7, x8;
    if (!((x1 = blk[4] << 11) | (x2 = blk[6]) | (x3 = blk[2]) |
          (x4 = blk[1]) | (x5 = blk[7]) | (x6 = blk[5]) | (x7 = blk[3]))) {
        int16_t dc = (int16_t)(blk[0] << 3);
        blk[0] = blk[1] = blk[2] = blk[3] = blk[4] = blk[5] = blk[6] = blk[7] = dc;
        return;
    }
    x0 = (blk[0] << 11) + 128;
    x8 = W7 * (x4 + x5);
    x4 = x8 + (W1 - W7) * x4;
    x5 = x8 - (W1 + W7) * x5;
    x8 = W3 * (x6 + x7);
    x6 = x8 - (W3 - W5) * x6;
    x7 = x8 - (W3 + W5) * x7;

    x8 = x0 + x1;
    x0 -= x1;
    x1 = W6 * (x3 + x2);
    x2 = x1 - (W2 + W6) * x2;
    x3 = x1 + (W2 - W6) * x3;
    x1 = x4 + x6;
    x4 -= x6;
    x6 = x5 + x7;
    x5 -= x7;

    x7 = x8 + x3;
    x8 -= x3;
    x3 = x0 + x2;
    x0 -= x2;
    x2 = (181 * (x4 + x5) + 128) >> 8;
    x4 = (181 * (x4 - x5) + 128) >> 8;

    blk[0] = (int16_t)((x7 + x1) >> 8);
    blk[1] = (int16_t)((x3 + x2) >> 8);
    blk[2] = (int16_t)((x0 + x4) >> 8);
    blk[3] = (int16_t)((x8 + x6) >> 8);
    blk[4] = (int16_t)((x8 - x6) >> 8);
    blk[5] = (int16_t)((x0 - x4) >> 8);
    blk[6] = (int16_t)((x3 - x2) >> 8);
    blk[7] = (int16_t)((x7 - x1) >> 8);
}

static void idct_col(int16_t *blk) {
    int x0, x1, x2, x3, x4, x5, x6, x7, x8;
    if (!((x1 = blk[8 * 4] << 8) | (x2 = blk[8 * 6]) | (x3 = blk[8 * 2]) |
          (x4 = blk[8 * 1]) | (x5 = blk[8 * 7]) | (x6 = blk[8 * 5]) | (x7 = blk[8 * 3]))) {
        int16_t dc = (int16_t)((blk[0] + 32) >> 6);
        blk[8*0] = blk[8*1] = blk[8*2] = blk[8*3] =
        blk[8*4] = blk[8*5] = blk[8*6] = blk[8*7] = dc;
        return;
    }
    x0 = (blk[8 * 0] << 8) + 8192;
    x8 = W7 * (x4 + x5) + 4;
    x4 = (x8 + (W1 - W7) * x4) >> 3;
    x5 = (x8 - (W1 + W7) * x5) >> 3;
    x8 = W3 * (x6 + x7) + 4;
    x6 = (x8 - (W3 - W5) * x6) >> 3;
    x7 = (x8 - (W3 + W5) * x7) >> 3;

    x8 = x0 + x1;
    x0 -= x1;
    x1 = W6 * (x3 + x2) + 4;
    x2 = (x1 - (W2 + W6) * x2) >> 3;
    x3 = (x1 + (W2 - W6) * x3) >> 3;
    x1 = x4 + x6;
    x4 -= x6;
    x6 = x5 + x7;
    x5 -= x7;

    x7 = x8 + x3;
    x8 -= x3;
    x3 = x0 + x2;
    x0 -= x2;
    x2 = (181 * (x4 + x5) + 128) >> 8;
    x4 = (181 * (x4 - x5) + 128) >> 8;

    blk[8 * 0] = (int16_t)((x7 + x1) >> 14);
    blk[8 * 1] = (int16_t)((x3 + x2) >> 14);
    blk[8 * 2] = (int16_t)((x0 + x4) >> 14);
    blk[8 * 3] = (int16_t)((x8 + x6) >> 14);
    blk[8 * 4] = (int16_t)((x8 - x6) >> 14);
    blk[8 * 5] = (int16_t)((x0 - x4) >> 14);
    blk[8 * 6] = (int16_t)((x3 - x2) >> 14);
    blk[8 * 7] = (int16_t)((x7 - x1) >> 14);
}

static void idct_8x8(int16_t blk[64], uint8_t row_mask) {
    for (int r = 0; r < 8; ++r) {
        if (row_mask & (1u << r)) {
            idct_row(blk + r * 8);
        }
    }
    for (int c = 0; c < 8; ++c) idct_col(blk + c);
}

/* ============================================================================
 * MPEG-2 Intra Macroblock Decoder + YCbCr 4:2:0 -> 16x16 RGBA32 CSC
 * ============================================================================ */

static int decode_intra_block(ipu_bitreader_t *br, int16_t blk[64], int *dc_pred,
                              bool is_chroma, uint32_t q_scale, bool mp1, bool ivf,
                              bool alt_scan, uint32_t idp, const uint8_t qmat[64]) {
    uint64_t *b64 = (uint64_t *)blk;
    for (int z = 0; z < 16; ++z) b64[z] = 0ULL;

    int dc_size = is_chroma ? decode_dc_size_chroma(br) : decode_dc_size_luma(br);
    int dc_diff = decode_dc_diff(br, dc_size);
    *dc_pred += dc_diff;
    int dc_mult = (int)(8u >> (idp & 3u));
    int dc_val  = (*dc_pred) * dc_mult;
    if (dc_val < -2048) dc_val = -2048;
    if (dc_val >  2047) dc_val =  2047;
    blk[0] = (int16_t)dc_val;
    int sum = dc_val;

    const uint8_t *scan = alt_scan ? k_scan_alternate : k_scan_zigzag;
    const vlc_lut_entry_t *hi = ivf ? g_b15_hi : g_b14_hi;
    const vlc_lut_entry_t *lo = ivf ? g_b15_lo : g_b14_lo;

    int i = 0;
    int nz_count = 0;
    uint8_t row_mask = 1u;
    for (;;) {
        br_fill(br);
        if (__builtin_expect(br->bits < 2u, 0)) return -1;
        uint32_t p16 = (uint32_t)(br->cache >> 48);
        vlc_lut_entry_t e = hi[p16 >> 8];
        if (__builtin_expect(e.len == 0u, 0)) {
            if ((p16 >> 10) != 0u) return -1;
            e = lo[p16 & 1023u];
            if (e.len == 0u) return -1;
        }
        if (e.run == 255u) { /* EOB */
            br_skip(br, e.len);
            break;
        }
        int run, level;
        if (__builtin_expect(e.run == 254u, 0)) { /* Escape */
            br_skip(br, e.len);
            run = (int)br_read(br, 6u);
            if (!mp1) {
                int lv = (int)br_read(br, 12u);
                if (lv >= 2048) lv -= 4096;
                level = lv;
            } else {
                int lv = (int)br_read(br, 8u);
                if (lv == 0) {
                    lv = (int)br_read(br, 8u);
                } else if (lv == 128) {
                    lv = (int)br_read(br, 8u) - 256;
                } else if (lv > 128) {
                    lv -= 256;
                }
                level = lv;
            }
        } else {
            /* Cache has >= 33 bits after br_fill; e.len <= 16 -> sign bit is already in cache! */
            uint32_t sign = (uint32_t)((br->cache >> (63u - e.len)) & 1ULL);
            br_skip(br, (uint32_t)e.len + 1u);
            run   = (int)e.run;
            level = sign ? -(int)e.level : (int)e.level;
        }

        i += run + 1;
        if (__builtin_expect(i >= 64, 0)) return -1;
        uint32_t k = scan[i];
        int val;
        if (__builtin_expect(!mp1, 1)) {
            /* ISO/IEC 13818-2 §7.4.2.1 Intra AC dequant (exact truncation toward zero, no divw!) */
            int prod = (level * (int)qmat[k] * (int)q_scale) << 1;
            val = (prod + ((prod >> 31) & 31)) >> 5;
        } else {
            int prod = (level * (int)qmat[k] * (int)q_scale) << 1;
            val = (prod + ((prod >> 31) & 15)) >> 4;
            if ((val & 1) == 0 && val != 0) val += (val > 0) ? -1 : 1;
        }
        if (val < -2048) val = -2048;
        if (val >  2047) val =  2047;
        blk[k] = (int16_t)val;
        row_mask |= (uint8_t)(1u << (k >> 3));
        sum ^= val;
        nz_count++;
    }

    /* Fast DC-only path (skips full 8x8 IDCT on flat/chroma blocks!) */
    if (nz_count == 0) {
        int16_t dc_px = (int16_t)((dc_val + 4) >> 3);
        uint64_t pack = (uint64_t)(uint16_t)dc_px;
        pack |= (pack << 16);
        pack |= (pack << 32);
        for (int z = 0; z < 16; ++z) b64[z] = pack;
        return 0;
    }

    /* MPEG-2 mismatch control */
    if (!mp1 && (sum & 1) == 0) {
        blk[63] ^= 1;
        row_mask |= 0x80u;
    }
    idct_8x8(blk, row_mask);
    return 0;
}

static inline uint32_t pack_rgba_ps2(uint32_t r, uint32_t g, uint32_t b) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return (r << 24) | (g << 16) | (b << 8) | 0x80u;
#else
    return r | (g << 8) | (b << 16) | 0x80000000u;
#endif
}

static void mb_ycbcr_to_rgba32(const int16_t yblk[4][64], const int16_t cb[64],
                               const int16_t cr[64], bool field_dct, uint8_t *out_1024) {
    uint32_t *dst32 = (uint32_t *)out_1024;
    const uint8_t *clip = g_clip_u8;

    /* Process 2x2 pixel quads per chroma sample: 4x fewer BT.601 calculations, 0 multiplies, 0 branches! */
    for (int cy = 0; cy < 8; ++cy) {
        int y0 = cy * 2;
        int y1 = y0 + 1;
        const int16_t *yr0_l, *yr0_r, *yr1_l, *yr1_r;
        if (!field_dct) {
            int blk_top = (y0 >= 8) ? 2 : 0;
            int row0    = y0 & 7;
            yr0_l = &yblk[blk_top + 0][row0 * 8];
            yr0_r = &yblk[blk_top + 1][row0 * 8];
            yr1_l = yr0_l + 8;
            yr1_r = yr0_r + 8;
        } else {
            int frow = cy;
            yr0_l = &yblk[0][frow * 8];
            yr0_r = &yblk[1][frow * 8];
            yr1_l = &yblk[2][frow * 8];
            yr1_r = &yblk[3][frow * 8];
        }
        uint32_t *d0 = dst32 + y0 * 16;
        uint32_t *d1 = dst32 + y1 * 16;
        const int16_t *cbr = cb + cy * 8;
        const int16_t *crr = cr + cy * 8;

        for (int cx = 0; cx < 8; ++cx) {
            uint8_t cbu = clip[(cbr[cx] + 384) & 1023];
            uint8_t cru = clip[(crr[cx] + 384) & 1023];
            int32_t rc  = g_cr_r[cru];
            int32_t gc  = g_cb_g[cbu] + g_cr_g[cru];
            int32_t bc  = g_cb_b[cbu];

            const int16_t *p0 = (cx < 4) ? (yr0_l + cx * 2) : (yr0_r + (cx - 4) * 2);
            const int16_t *p1 = (cx < 4) ? (yr1_l + cx * 2) : (yr1_r + (cx - 4) * 2);

            int32_t c00 = g_y_tab[clip[(p0[0] + 384) & 1023]];
            int32_t c01 = g_y_tab[clip[(p0[1] + 384) & 1023]];
            int32_t c10 = g_y_tab[clip[(p1[0] + 384) & 1023]];
            int32_t c11 = g_y_tab[clip[(p1[1] + 384) & 1023]];

            d0[cx * 2 + 0] = pack_rgba_ps2(clip[((c00 + rc) >> 10) + 384],
                                           clip[((c00 + gc) >> 10) + 384],
                                           clip[((c00 + bc) >> 10) + 384]);
            d0[cx * 2 + 1] = pack_rgba_ps2(clip[((c01 + rc) >> 10) + 384],
                                           clip[((c01 + gc) >> 10) + 384],
                                           clip[((c01 + bc) >> 10) + 384]);
            d1[cx * 2 + 0] = pack_rgba_ps2(clip[((c10 + rc) >> 10) + 384],
                                           clip[((c10 + gc) >> 10) + 384],
                                           clip[((c10 + bc) >> 10) + 384]);
            d1[cx * 2 + 1] = pack_rgba_ps2(clip[((c11 + rc) >> 10) + 384],
                                           clip[((c11 + gc) >> 10) + 384],
                                           clip[((c11 + bc) >> 10) + 384]);
        }
    }
}

/* Decode one PS2 IPU IDEC frame starting at br->bit_pos (already past fb). */
static int ipu_decode_idec_stream(ipu_bitreader_t *br, uint32_t ctrl, uint32_t cmd,
                                  const uint8_t qmat[64], uint8_t *out_buf,
                                  uint32_t max_mbs, bool *out_hit_sc) {
    ipu_ensure_vlc_tables();
    bool mp1      = ((ctrl >> 23) & 1u) != 0u;
    bool qst      = ((ctrl >> 22) & 1u) != 0u;
    bool ivf      = ((ctrl >> 21) & 1u) != 0u;
    bool alt_scan = ((ctrl >> 20) & 1u) != 0u;
    uint32_t idp  = (ctrl >> 16) & 3u;
    bool dtd      = ((cmd >> 24) & 1u) != 0u;
    uint32_t qsc  = (cmd >> 16) & 0x1Fu;
    if (qsc == 0u) qsc = 1u;
    uint32_t q_scale = qst ? k_qscale_nonlinear[qsc] : (qsc * 2u);

    int dc_reset = 128 << (int)idp;
    int dc_y = dc_reset, dc_cb = dc_reset, dc_cr = dc_reset;
    uint32_t mb_count = 0u;
    if (out_hit_sc) *out_hit_sc = false;

    while (mb_count < max_mbs) {
        /* Check for next start code (23+ leading zero bits -> 0x000001xx) */
        if (br_bits_left(br) < 24u) break;
        if ((br_peek(br, 23u)) == 0u) {
            if (out_hit_sc) *out_hit_sc = true;
            break;
        }

        if (mb_count > 0u) {
            int mbai = decode_mbai(br);
            if (mbai <= 0) {
                /* Start code or end-of-slice */
                if (out_hit_sc) *out_hit_sc = true;
                break;
            }
            if (mbai > 1) {
                dc_y = dc_cb = dc_cr = dc_reset;
            }
        }

        /* I-picture macroblock_type (Table B.2): 1 = Intra, 01 = Intra+Quant */
        uint32_t mbt = br_read(br, 1u);
        if (mbt == 0u) {
            uint32_t mbt2 = br_read(br, 1u);
            if (mbt2 == 0u) {
                /* Unexpected 00 -> resync to next start code */
                break;
            }
            qsc = br_read(br, 5u);
            if (qsc == 0u) qsc = 1u;
            q_scale = qst ? k_qscale_nonlinear[qsc] : (qsc * 2u);
        }

        bool field_dct = dtd ? (br_read(br, 1u) != 0u) : false;

        int16_t yblk[4][64] __attribute__((aligned(16)));
        int16_t cb[64]      __attribute__((aligned(16)));
        int16_t cr[64]      __attribute__((aligned(16)));
        if (decode_intra_block(br, yblk[0], &dc_y,  false, q_scale, mp1, ivf, alt_scan, idp, qmat) < 0 ||
            decode_intra_block(br, yblk[1], &dc_y,  false, q_scale, mp1, ivf, alt_scan, idp, qmat) < 0 ||
            decode_intra_block(br, yblk[2], &dc_y,  false, q_scale, mp1, ivf, alt_scan, idp, qmat) < 0 ||
            decode_intra_block(br, yblk[3], &dc_y,  false, q_scale, mp1, ivf, alt_scan, idp, qmat) < 0 ||
            decode_intra_block(br, cb,      &dc_cb, true,  q_scale, mp1, ivf, alt_scan, idp, qmat) < 0 ||
            decode_intra_block(br, cr,      &dc_cr, true,  q_scale, mp1, ivf, alt_scan, idp, qmat) < 0) {
            return -1;
        }

        mb_ycbcr_to_rgba32(yblk, cb, cr, field_dct, out_buf + (size_t)mb_count * 1024u);
        mb_count++;
    }

    /* Byte-align and advance to the next 0x000001 start code prefix */
    uint32_t cur_bit = br_bit_pos(br);
    uint32_t byte_pos = (cur_bit + 7u) >> 3;
    while (byte_pos + 3u < br->size_bytes) {
        if (br->buf[byte_pos] == 0x00u && br->buf[byte_pos + 1u] == 0x00u && br->buf[byte_pos + 2u] == 0x01u) {
            if (out_hit_sc) *out_hit_sc = true;
            break;
        }
        byte_pos++;
    }
    br_init(br, br->buf, br->size_bytes, byte_pos << 3);
    return (int)mb_count;
}

int ps2cell_ipu_decode_idec_frame(const uint8_t *bitstream, uint32_t bit_len,
                                  uint8_t flags_byte, uint8_t *out_rgba_mbs,
                                  uint32_t max_mbs, uint32_t *out_bytes_consumed) {
    if (!bitstream || !out_rgba_mbs || max_mbs == 0u) return -1;
    ipu_bitreader_t br;
    br_init(&br, bitstream, bit_len, 0u);
    uint32_t ctrl = ((uint32_t)(flags_byte & ~0x04u)) << 16;
    uint32_t cmd  = (1u << 28) | (((uint32_t)((flags_byte >> 2) & 1u)) << 24) | (1u << 16);
    bool hit_sc = false;
    int mbs = ipu_decode_idec_stream(&br, ctrl, cmd, k_default_intra_qmat, out_rgba_mbs, max_mbs, &hit_sc);
    if (out_bytes_consumed) *out_bytes_consumed = br_bit_pos(&br) >> 3;
    return mbs;
}

/* ============================================================================
 * Stateful Hardware PS2 IPU MMIO + DMAC Ch3/Ch4 Streaming Engine
 * ============================================================================ */

typedef struct ps2_ipu_state {
    uint8_t *in_buf;
    uint32_t in_len;      /* Valid bytes in in_buf[0..in_len) */
    uint32_t in_bit_pos;  /* Current bit offset inside in_buf */

    uint8_t *out_buf;
    uint32_t out_len;     /* Valid decoded RGB32 bytes staged in out_buf */
    uint32_t out_pos;     /* Bytes already drained to DMAC Ch3 */

    /* Active DMAC Ch4 (toIPU) transfer */
    bool     d4_active;
    uint32_t d4_madr;
    uint32_t d4_rem;

    /* Active DMAC Ch3 (fromIPU) transfer */
    bool     d3_active;
    uint32_t d3_madr;
    uint32_t d3_rem;

    /* Pending IDEC command waiting for more Ch4 input bytes */
    bool     idec_pending;
    uint32_t idec_cmd;

    /* Hardware registers */
    uint64_t cmd_res;
    uint32_t ctrl;
    uint64_t top;
    uint8_t  iq_intra[64];
    uint8_t  iq_nonintra[64];

    uint32_t frames_decoded;

    ps2_ipu_mem_rd_fn   mem_rd;
    ps2_ipu_mem_wr_fn   mem_wr;
    ps2_ipu_dma_done_fn dma_done;
    void               *bus_user;
} ps2_ipu_state_t;

static ps2_ipu_state_t g_ipu;

static void ipu_alloc_buffers(void) {
    if (!g_ipu.in_buf)  g_ipu.in_buf  = (uint8_t *)malloc(IPU_IN_BUF_CAP);
    if (!g_ipu.out_buf) g_ipu.out_buf = (uint8_t *)malloc(IPU_OUT_BUF_CAP);
}

static void ipu_compact_input(void) {
    uint32_t byte_pos = g_ipu.in_bit_pos >> 3;
    if (byte_pos > 0u) {
        if (byte_pos < g_ipu.in_len) {
            memmove(g_ipu.in_buf, g_ipu.in_buf + byte_pos, g_ipu.in_len - byte_pos);
            g_ipu.in_len -= byte_pos;
        } else {
            g_ipu.in_len = 0u;
        }
        g_ipu.in_bit_pos &= 7u;
    }
}

/* Pull bytes from active DMAC Ch4 (toIPU) into in_buf; complete Ch4 once drained */
static void ipu_refill_from_d4(void) {
    if (!g_ipu.d4_active || !g_ipu.mem_rd || !g_ipu.in_buf) return;
    if ((g_ipu.in_bit_pos >> 3) >= 262144u || (IPU_IN_BUF_CAP - g_ipu.in_len) < g_ipu.d4_rem) {
        ipu_compact_input();
    }
    uint32_t space = IPU_IN_BUF_CAP - g_ipu.in_len;
    if (space == 0u) return;
    uint32_t take = (g_ipu.d4_rem < space) ? g_ipu.d4_rem : space;
    g_ipu.mem_rd(g_ipu.bus_user, g_ipu.d4_madr, g_ipu.in_buf + g_ipu.in_len, take);
    g_ipu.in_len  += take;
    g_ipu.d4_madr += take;
    g_ipu.d4_rem  -= take;
    if (g_ipu.d4_rem == 0u) {
        g_ipu.d4_active = false;
        if (g_ipu.dma_done) {
            g_ipu.dma_done(g_ipu.bus_user, 4, g_ipu.d4_madr);
        }
    }
}

static void ipu_update_top(void) {
    ipu_refill_from_d4();
    ipu_bitreader_t br;
    br_init(&br, g_ipu.in_buf, g_ipu.in_len, g_ipu.in_bit_pos);
    g_ipu.top = (uint64_t)br_peek32(&br);
}

/* Drain staged decoded RGB32 bytes into armed DMAC Ch3 (fromIPU) and fire IRQ when full */
static void ipu_drain_to_d3(void) {
    if (!g_ipu.d3_active || !g_ipu.mem_wr || !g_ipu.out_buf) return;
    uint32_t avail = (g_ipu.out_len > g_ipu.out_pos) ? (g_ipu.out_len - g_ipu.out_pos) : 0u;
    if (avail == 0u) return;
    uint32_t take = (avail < g_ipu.d3_rem) ? avail : g_ipu.d3_rem;
    g_ipu.mem_wr(g_ipu.bus_user, g_ipu.d3_madr, g_ipu.out_buf + g_ipu.out_pos, take);
    g_ipu.out_pos += take;
    g_ipu.d3_madr += take;
    g_ipu.d3_rem  -= take;
    if (g_ipu.out_pos >= g_ipu.out_len) {
        g_ipu.out_pos = 0u;
        g_ipu.out_len = 0u;
    }
    if (g_ipu.d3_rem == 0u) {
        g_ipu.d3_active = false;
        if (g_ipu.dma_done) {
            /* Note: DMAC_FROM_IPU IRQ handler may immediately re-kick Ch3 for chunk 2! */
            g_ipu.dma_done(g_ipu.bus_user, 3, g_ipu.d3_madr);
        }
    }
}

/* Check whether in_buf contains a complete frame up to the next 0x000001 start code */
static bool ipu_has_next_start_code(uint32_t start_bit_pos) {
    uint32_t start_byte = (start_bit_pos + 7u) >> 3;
    if (start_byte + 4u >= g_ipu.in_len) return false;
    for (uint32_t i = start_byte + 1u; i + 3u < g_ipu.in_len; ++i) {
        if (g_ipu.in_buf[i] == 0x00u && g_ipu.in_buf[i + 1u] == 0x00u && g_ipu.in_buf[i + 2u] == 0x01u) {
            return true;
        }
    }
    return false;
}

static void ipu_try_run_idec(void) {
    if (!g_ipu.idec_pending || !g_ipu.in_buf || !g_ipu.out_buf) return;
    ipu_refill_from_d4();

    uint32_t fb = g_ipu.idec_cmd & 0x3Fu;
    /* Wait until we have a full frame (next 0x000001 start code) or >=256 KB buffered */
    if (!ipu_has_next_start_code(g_ipu.in_bit_pos + fb) &&
        (g_ipu.in_len - (g_ipu.in_bit_pos >> 3)) < 262144u) {
        return; /* Keep idec_pending=true; D4 refill will resume it! */
    }

    uint64_t t0 = ps2cell_time_us();
    ipu_bitreader_t br;
    br_init(&br, g_ipu.in_buf, g_ipu.in_len, g_ipu.in_bit_pos + fb);
    uint32_t max_mbs = IPU_OUT_BUF_CAP / 1024u;
    bool hit_sc = false;
    int mbs = ipu_decode_idec_stream(&br, g_ipu.ctrl, g_ipu.idec_cmd,
                                     g_ipu.iq_intra, g_ipu.out_buf, max_mbs, &hit_sc);
    uint64_t dt_us = ps2cell_time_us() - t0;
    g_ipu.idec_pending = false;

    if (mbs > 0) {
        g_ipu.in_bit_pos = br_bit_pos(&br);
        g_ipu.out_len    = (uint32_t)mbs * 1024u;
        g_ipu.out_pos    = 0u;
        g_ipu.frames_decoded++;
        if (g_ipu.frames_decoded <= 5u || (g_ipu.frames_decoded % 60u) == 0u) {
            ps2cell_log("ps2cell_ipu: decoded MPEG-2 frame #%u (%d MBs, %u.%u ms)\n",
                        g_ipu.frames_decoded, mbs,
                        (unsigned)(dt_us / 1000ULL), (unsigned)((dt_us / 100ULL) % 10ULL));
        }
    } else {
        /* Error fallback: clear output buffer & advance to next start code cleanly */
        g_ipu.in_bit_pos = br_bit_pos(&br);
        uint32_t fb_bytes = g_ipu.d3_active ? g_ipu.d3_rem : 0u;
        if (fb_bytes > IPU_OUT_BUF_CAP) fb_bytes = IPU_OUT_BUF_CAP;
        if (fb_bytes > 0u) memset(g_ipu.out_buf, 0, fb_bytes);
        g_ipu.out_len = fb_bytes;
        g_ipu.out_pos = 0u;
        ps2cell_log("ps2cell_ipu: IDEC decode err at frame #%u (advancing to next SC)\n",
                    g_ipu.frames_decoded);
    }

    if ((g_ipu.in_bit_pos >> 3) >= 262144u) {
        ipu_compact_input();
    }
    ipu_update_top();
    g_ipu.cmd_res = g_ipu.top;
    ipu_drain_to_d3();
}

void ps2cell_ipu_bind_bus(ps2_ipu_mem_rd_fn rd_fn, ps2_ipu_mem_wr_fn wr_fn,
                          ps2_ipu_dma_done_fn done_fn, void *user) {
    g_ipu.mem_rd   = rd_fn;
    g_ipu.mem_wr   = wr_fn;
    g_ipu.dma_done = done_fn;
    g_ipu.bus_user = user;
}

void ps2cell_ipu_reset(void) {
    ipu_alloc_buffers();
    g_ipu.in_len         = 0u;
    g_ipu.in_bit_pos     = 0u;
    g_ipu.out_len        = 0u;
    g_ipu.out_pos        = 0u;
    g_ipu.d4_active      = false;
    g_ipu.d4_rem         = 0u;
    g_ipu.d3_active      = false;
    g_ipu.d3_rem         = 0u;
    g_ipu.idec_pending   = false;
    g_ipu.cmd_res        = 0ULL;
    g_ipu.ctrl           = 0u;
    g_ipu.top            = 0ULL;
    g_ipu.frames_decoded = 0u;
    memcpy(g_ipu.iq_intra, k_default_intra_qmat, 64u);
    memset(g_ipu.iq_nonintra, 16, 64u);
}

void ps2cell_ipu_shutdown(void) {
    if (g_ipu.in_buf)  { free(g_ipu.in_buf);  g_ipu.in_buf  = NULL; }
    if (g_ipu.out_buf) { free(g_ipu.out_buf); g_ipu.out_buf = NULL; }
}

void ps2cell_ipu_kick_to_dma(uint32_t madr, uint32_t qwc) {
    ipu_alloc_buffers();
    g_ipu.d4_madr   = madr;
    g_ipu.d4_rem    = qwc * 16u;
    g_ipu.d4_active = (g_ipu.d4_rem > 0u);
    ipu_refill_from_d4();
    ipu_update_top();
    if (g_ipu.idec_pending) {
        ipu_try_run_idec();
    }
}

void ps2cell_ipu_kick_from_dma(uint32_t madr, uint32_t qwc) {
    ipu_alloc_buffers();
    g_ipu.d3_madr   = madr;
    g_ipu.d3_rem    = qwc * 16u;
    g_ipu.d3_active = (g_ipu.d3_rem > 0u);
    /* If IDEC already staged remaining bytes (e.g. 2nd chunk of >1 MB 640x480 frame), drain now! */
    ipu_drain_to_d3();
}

void ps2cell_ipu_stop_dma(int ch) {
    if (ch == 3) {
        g_ipu.d3_active = false;
        g_ipu.d3_rem    = 0u;
    } else if (ch == 4) {
        g_ipu.d4_active = false;
        g_ipu.d4_rem    = 0u;
    }
}

bool ps2cell_ipu_to_dma_busy(void) {
    return g_ipu.d4_active;
}

bool ps2cell_ipu_from_dma_busy(void) {
    return g_ipu.d3_active;
}

void ps2cell_ipu_write_cmd(uint32_t cmd) {
    ipu_alloc_buffers();
    uint32_t op = cmd >> 28;
    switch (op) {
        case 0u: { /* BCLR: flush FIFO and set initial bit position bp */
            uint32_t bp = cmd & 0x7Fu;
            g_ipu.in_len       = 0u;
            g_ipu.in_bit_pos   = bp;
            g_ipu.out_len      = 0u;
            g_ipu.out_pos      = 0u;
            g_ipu.idec_pending = false;
            ipu_refill_from_d4();
            ipu_update_top();
            g_ipu.cmd_res = g_ipu.top;
            break;
        }
        case 1u: { /* IDEC: Intra Macroblock Decode */
            g_ipu.idec_pending = true;
            g_ipu.idec_cmd     = cmd;
            ipu_try_run_idec();
            break;
        }
        case 4u: { /* FDEC: advance fb bits and peek next 32 bits */
            uint32_t fb = cmd & 0x3Fu;
            ipu_refill_from_d4();
            g_ipu.in_bit_pos += fb;
            if ((g_ipu.in_bit_pos >> 3) >= 262144u) {
                ipu_compact_input();
            }
            ipu_update_top();
            g_ipu.cmd_res = g_ipu.top;
            break;
        }
        case 5u: { /* SETIQ: read 64 bytes of quant matrix from bitstream */
            uint32_t iqm = (cmd >> 27) & 1u;
            ipu_refill_from_d4();
            ipu_bitreader_t br;
            br_init(&br, g_ipu.in_buf, g_ipu.in_len, g_ipu.in_bit_pos);
            uint8_t *dst = iqm ? g_ipu.iq_nonintra : g_ipu.iq_intra;
            for (int k = 0; k < 64; ++k) {
                dst[k_scan_zigzag[k]] = (uint8_t)br_read(&br, 8u);
            }
            g_ipu.in_bit_pos = br_bit_pos(&br);
            ipu_update_top();
            g_ipu.cmd_res = 0ULL;
            break;
        }
        default:
            ipu_update_top();
            g_ipu.cmd_res = 0ULL;
            break;
    }
}

void ps2cell_ipu_write_ctrl(uint32_t val) {
    if (val & (1u << 30)) { /* RST */
        ps2cell_ipu_reset();
    } else {
        g_ipu.ctrl = val & 0x3FFFFFFFu;
    }
}

uint64_t ps2cell_ipu_read_cmd(void) {
    return g_ipu.idec_pending ? (g_ipu.cmd_res | (1ULL << 63)) : g_ipu.cmd_res;
}

uint32_t ps2cell_ipu_read_ctrl(void) {
    /* Bit 31 = BUSY (1 while IDEC is waiting for more D4 bitstream bytes!) */
    uint32_t busy = g_ipu.idec_pending ? (1u << 31) : 0u;
    uint32_t ifc  = ((g_ipu.in_len - (g_ipu.in_bit_pos >> 3)) >> 4);
    if (ifc > 8u) ifc = 8u;
    return (g_ipu.ctrl & 0x3FFFF0FFu) | (ifc << 8) | busy;
}

uint32_t ps2cell_ipu_read_bp(void) {
    uint32_t ifc = ((g_ipu.in_len - (g_ipu.in_bit_pos >> 3)) >> 4);
    if (ifc > 8u) ifc = 8u;
    return (g_ipu.in_bit_pos & 0x7Fu) | (ifc << 8);
}

uint64_t ps2cell_ipu_read_top(void) {
    ipu_update_top();
    return g_ipu.idec_pending ? (g_ipu.top | (1ULL << 63)) : g_ipu.top;
}
