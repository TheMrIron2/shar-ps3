/* Clean-Room PS2 EE DMAC Source-Chain Walker + Full VIF1 Command & Unpack Engine.
 * Implements all standard PS2 DMA tags (REFE/CNT/NEXT/REF/REFS/CALL/RET/END)
 * and all 12 VIF1 UNPACK formats (S/V2/V3/V4 x 32/16/8 + V4-5) with STCYCL,
 * STMOD (normal/offset/diff), STMASK, STROW, STCOL, OFFSET/BASE/TOP/TOPS,
 * MPG microprogram upload, DIRECT/DIRECTHL PATH2 GIF, and MSCAL/MSCNT. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#if !defined(__SPU__)
#include "ps2cell/ps2cell.h"
#include "sce/eekernel.h"
#include "sce/libdma.h"
#else
#include <spu_intrinsics.h>
#include <spu_mfcio.h>
extern void spu_vif_direct_gif(const void *qwords_le, uint32_t qwc);
extern void spu_vif_set_mark(uint32_t mark);
extern void spu_vif_raise_irq(uint32_t mark);
extern uint64_t g_spu_vu1_ticks;
extern uint64_t g_spu_unp_ticks;
#endif

#include <string.h>

#if defined(__SPU__)
/* ---------------- SPU-SIMD Arbitrary-Alignment LE UNPACK Loaders ----------------
 * Exploits Cell SPU shufb property: bytes 0x80..0xBF all emit 0x00, so adding
 * al (0..15) via 32-bit spu_add(base, splats(al*0x01010101)) never carries across
 * bytes (0..15+15 <= 30, 0x80+15 <= 0x8F) and compiles to a single SPU `a` insn!
 * Caller guarantees pa+16 is readable (g_in_buf has +64 B tail padding). */
static inline vector unsigned char spu_shuf_add_al(vector unsigned char base, uint32_t al) {
    return (vector unsigned char)spu_add((vector unsigned int)base, spu_splats(al * 0x01010101u));
}

static inline vector unsigned int spu_ld_le_v4_32(const uint8_t *p) {
    static const vector unsigned char k_base = {
        3,2,1,0, 7,6,5,4, 11,10,9,8, 15,14,13,12
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_base, al));
}

static inline vector unsigned int spu_ld_le_v3_32(const uint8_t *p) {
    static const vector unsigned char k_base = {
        3,2,1,0, 7,6,5,4, 11,10,9,8, 0x80,0x80,0x80,0x80
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_base, al));
}

static inline vector unsigned int spu_ld_le_v2_32(const uint8_t *p) {
    static const vector unsigned char k_base = {
        3,2,1,0, 7,6,5,4, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_base, al));
}

static inline vector unsigned int spu_ld_le_v4_8(const uint8_t *p, bool usn) {
    static const vector unsigned char k_u8 = {
        0x80,0x80,0x80,0, 0x80,0x80,0x80,1, 0x80,0x80,0x80,2, 0x80,0x80,0x80,3
    };
    static const vector unsigned char k_s8 = {
        0,0x80,0x80,0x80, 1,0x80,0x80,0x80, 2,0x80,0x80,0x80, 3,0x80,0x80,0x80
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    if (usn) {
        return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_u8, al));
    }
    vector signed int s = (vector signed int)spu_shuffle(q0, q1, spu_shuf_add_al(k_s8, al));
    return (vector unsigned int)spu_rlmaska(s, -24);
}

static inline vector unsigned int spu_ld_le_v4_16(const uint8_t *p, bool usn) {
    static const vector unsigned char k_u16 = {
        0x80,0x80,1,0, 0x80,0x80,3,2, 0x80,0x80,5,4, 0x80,0x80,7,6
    };
    static const vector unsigned char k_s16 = {
        1,0,0x80,0x80, 3,2,0x80,0x80, 5,4,0x80,0x80, 7,6,0x80,0x80
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    if (usn) {
        return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_u16, al));
    }
    vector signed int s = (vector signed int)spu_shuffle(q0, q1, spu_shuf_add_al(k_s16, al));
    return (vector unsigned int)spu_rlmaska(s, -16);
}

static inline vector unsigned int spu_ld_le_v3_16(const uint8_t *p, bool usn) {
    static const vector unsigned char k_u16 = {
        0x80,0x80,1,0, 0x80,0x80,3,2, 0x80,0x80,5,4, 0x80,0x80,0x80,0x80
    };
    static const vector unsigned char k_s16 = {
        1,0,0x80,0x80, 3,2,0x80,0x80, 5,4,0x80,0x80, 0x80,0x80,0x80,0x80
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    if (usn) {
        return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_u16, al));
    }
    vector signed int s = (vector signed int)spu_shuffle(q0, q1, spu_shuf_add_al(k_s16, al));
    return (vector unsigned int)spu_rlmaska(s, -16);
}

static inline vector unsigned int spu_ld_le_v2_16(const uint8_t *p, bool usn) {
    static const vector unsigned char k_u16 = {
        0x80,0x80,1,0, 0x80,0x80,3,2, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80
    };
    static const vector unsigned char k_s16 = {
        1,0,0x80,0x80, 3,2,0x80,0x80, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80
    };
    uint32_t al = (uint32_t)((uintptr_t)p & 15u);
    const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
    vector unsigned char q0 = *(const vector unsigned char *)pa;
    vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
    if (usn) {
        return (vector unsigned int)spu_shuffle(q0, q1, spu_shuf_add_al(k_u16, al));
    }
    vector signed int s = (vector signed int)spu_shuffle(q0, q1, spu_shuf_add_al(k_s16, al));
    return (vector unsigned int)spu_rlmaska(s, -16);
}

/* ---------------- Batched 16B-Aligned SPU-SIMD UNPACK Engines ----------------
 * Eliminates per-vertex alignment math, 7-cycle spu_splats(al*0x01010101), redundant
 * dual-quadword loads, and & 0x3FF wrapping on the hottest 3D vertex UNPACK paths! */
static void spu_unpack_v3_32_batch(ps2_vu1_qword_t *vdata, const uint8_t *p, uint32_t num,
                                   uint32_t out_qw, uint32_t step,
                                   vector unsigned int fill0, vector unsigned int sel0, int do_mask) {
    /* Peel 0..3 leading elements until p is 16-byte aligned (since gcd(12,16)=4) */
    while (num > 0u && (((uintptr_t)p & 15u) != 0u)) {
        vector unsigned int v = spu_ld_le_v3_32(p);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 12u;
        num--;
    }
    static const vector unsigned char k_s0 = { 3,2,1,0, 7,6,5,4, 11,10,9,8, 0x80,0x80,0x80,0x80 };
    static const vector unsigned char k_s1 = { 15,14,13,12, 19,18,17,16, 23,22,21,20, 0x80,0x80,0x80,0x80 };
    static const vector unsigned char k_s2 = { 11,10,9,8, 15,14,13,12, 19,18,17,16, 0x80,0x80,0x80,0x80 };
    static const vector unsigned char k_s3 = { 7,6,5,4, 11,10,9,8, 15,14,13,12, 0x80,0x80,0x80,0x80 };
    if ((((uintptr_t)p & 15u) == 0u) && num >= 4u) {
        const vector unsigned char *vp = (const vector unsigned char *)p;
        if (out_qw + (num - 1u) * step < 1024u) {
            ps2_vu1_qword_t *dst = &vdata[out_qw];
            if (do_mask) {
                while (num >= 4u) {
                    vector unsigned char q0 = vp[0], q1 = vp[1], q2 = vp[2];
                    vp += 3;
                    vector unsigned int v0 = spu_sel((vector unsigned int)spu_shuffle(q0, q0, k_s0), fill0, sel0);
                    vector unsigned int v1 = spu_sel((vector unsigned int)spu_shuffle(q0, q1, k_s1), fill0, sel0);
                    vector unsigned int v2 = spu_sel((vector unsigned int)spu_shuffle(q1, q2, k_s2), fill0, sel0);
                    vector unsigned int v3 = spu_sel((vector unsigned int)spu_shuffle(q2, q2, k_s3), fill0, sel0);
                    *(vector unsigned int *)dst[0u].u            = v0;
                    *(vector unsigned int *)dst[step].u          = v1;
                    *(vector unsigned int *)dst[step * 2u].u     = v2;
                    *(vector unsigned int *)dst[step * 3u].u     = v3;
                    dst += step * 4u;
                    out_qw += step * 4u;
                    num -= 4u;
                }
            } else {
                while (num >= 4u) {
                    vector unsigned char q0 = vp[0], q1 = vp[1], q2 = vp[2];
                    vp += 3;
                    *(vector unsigned int *)dst[0u].u            = (vector unsigned int)spu_shuffle(q0, q0, k_s0);
                    *(vector unsigned int *)dst[step].u          = (vector unsigned int)spu_shuffle(q0, q1, k_s1);
                    *(vector unsigned int *)dst[step * 2u].u     = (vector unsigned int)spu_shuffle(q1, q2, k_s2);
                    *(vector unsigned int *)dst[step * 3u].u     = (vector unsigned int)spu_shuffle(q2, q2, k_s3);
                    dst += step * 4u;
                    out_qw += step * 4u;
                    num -= 4u;
                }
            }
            p = (const uint8_t *)vp;
        }
    }
    while (num > 0u) {
        vector unsigned int v = spu_ld_le_v3_32(p);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 12u;
        num--;
    }
}

static void spu_unpack_v2_32_batch(ps2_vu1_qword_t *vdata, const uint8_t *p, uint32_t num,
                                   uint32_t out_qw, uint32_t step,
                                   vector unsigned int fill0, vector unsigned int sel0, int do_mask) {
    if (num > 0u && (((uintptr_t)p & 15u) != 0u)) {
        vector unsigned int v = spu_ld_le_v2_32(p);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 8u;
        num--;
    }
    static const vector unsigned char k_lo = { 3,2,1,0, 7,6,5,4, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
    static const vector unsigned char k_hi = { 11,10,9,8, 15,14,13,12, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
    if ((((uintptr_t)p & 15u) == 0u) && num >= 2u && (out_qw + (num - 1u) * step < 1024u)) {
        const vector unsigned char *vp = (const vector unsigned char *)p;
        ps2_vu1_qword_t *dst = &vdata[out_qw];
        if (do_mask) {
            while (num >= 2u) {
                vector unsigned char q = *vp++;
                *(vector unsigned int *)dst[0u].u   = spu_sel((vector unsigned int)spu_shuffle(q, q, k_lo), fill0, sel0);
                *(vector unsigned int *)dst[step].u = spu_sel((vector unsigned int)spu_shuffle(q, q, k_hi), fill0, sel0);
                dst += step * 2u;
                out_qw += step * 2u;
                num -= 2u;
            }
        } else {
            while (num >= 2u) {
                vector unsigned char q = *vp++;
                *(vector unsigned int *)dst[0u].u   = (vector unsigned int)spu_shuffle(q, q, k_lo);
                *(vector unsigned int *)dst[step].u = (vector unsigned int)spu_shuffle(q, q, k_hi);
                dst += step * 2u;
                out_qw += step * 2u;
                num -= 2u;
            }
        }
        p = (const uint8_t *)vp;
    }
    while (num > 0u) {
        vector unsigned int v = spu_ld_le_v2_32(p);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 8u;
        num--;
    }
}

static void spu_unpack_v4_8_batch(ps2_vu1_qword_t *vdata, const uint8_t *p, uint32_t num,
                                  uint32_t out_qw, uint32_t step, bool usn,
                                  vector unsigned int fill0, vector unsigned int sel0, int do_mask) {
    while (num > 0u && (((uintptr_t)p & 15u) != 0u)) {
        vector unsigned int v = spu_ld_le_v4_8(p, usn);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 4u;
        num--;
    }
    if ((((uintptr_t)p & 15u) == 0u) && num >= 4u && (out_qw + (num - 1u) * step < 1024u)) {
        static const vector unsigned char k_u0 = { 0x80,0x80,0x80,0,  0x80,0x80,0x80,1,  0x80,0x80,0x80,2,  0x80,0x80,0x80,3  };
        static const vector unsigned char k_u1 = { 0x80,0x80,0x80,4,  0x80,0x80,0x80,5,  0x80,0x80,0x80,6,  0x80,0x80,0x80,7  };
        static const vector unsigned char k_u2 = { 0x80,0x80,0x80,8,  0x80,0x80,0x80,9,  0x80,0x80,0x80,10, 0x80,0x80,0x80,11 };
        static const vector unsigned char k_u3 = { 0x80,0x80,0x80,12, 0x80,0x80,0x80,13, 0x80,0x80,0x80,14, 0x80,0x80,0x80,15 };
        static const vector unsigned char k_s0 = { 0, 0x80,0x80,0x80, 1, 0x80,0x80,0x80, 2, 0x80,0x80,0x80, 3, 0x80,0x80,0x80 };
        static const vector unsigned char k_s1 = { 4, 0x80,0x80,0x80, 5, 0x80,0x80,0x80, 6, 0x80,0x80,0x80, 7, 0x80,0x80,0x80 };
        static const vector unsigned char k_s2 = { 8, 0x80,0x80,0x80, 9, 0x80,0x80,0x80, 10,0x80,0x80,0x80, 11,0x80,0x80,0x80 };
        static const vector unsigned char k_s3 = { 12,0x80,0x80,0x80, 13,0x80,0x80,0x80, 14,0x80,0x80,0x80, 15,0x80,0x80,0x80 };
        const vector unsigned char *vp = (const vector unsigned char *)p;
        ps2_vu1_qword_t *dst = &vdata[out_qw];
        if (usn) {
            while (num >= 4u) {
                vector unsigned char q = *vp++;
                vector unsigned int v0 = (vector unsigned int)spu_shuffle(q, q, k_u0);
                vector unsigned int v1 = (vector unsigned int)spu_shuffle(q, q, k_u1);
                vector unsigned int v2 = (vector unsigned int)spu_shuffle(q, q, k_u2);
                vector unsigned int v3 = (vector unsigned int)spu_shuffle(q, q, k_u3);
                if (do_mask) {
                    v0 = spu_sel(v0, fill0, sel0); v1 = spu_sel(v1, fill0, sel0);
                    v2 = spu_sel(v2, fill0, sel0); v3 = spu_sel(v3, fill0, sel0);
                }
                *(vector unsigned int *)dst[0u].u        = v0;
                *(vector unsigned int *)dst[step].u      = v1;
                *(vector unsigned int *)dst[step * 2u].u = v2;
                *(vector unsigned int *)dst[step * 3u].u = v3;
                dst += step * 4u;
                out_qw += step * 4u;
                num -= 4u;
            }
        } else {
            while (num >= 4u) {
                vector unsigned char q = *vp++;
                vector unsigned int v0 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s0), -24);
                vector unsigned int v1 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s1), -24);
                vector unsigned int v2 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s2), -24);
                vector unsigned int v3 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s3), -24);
                if (do_mask) {
                    v0 = spu_sel(v0, fill0, sel0); v1 = spu_sel(v1, fill0, sel0);
                    v2 = spu_sel(v2, fill0, sel0); v3 = spu_sel(v3, fill0, sel0);
                }
                *(vector unsigned int *)dst[0u].u        = v0;
                *(vector unsigned int *)dst[step].u      = v1;
                *(vector unsigned int *)dst[step * 2u].u = v2;
                *(vector unsigned int *)dst[step * 3u].u = v3;
                dst += step * 4u;
                out_qw += step * 4u;
                num -= 4u;
            }
        }
        p = (const uint8_t *)vp;
    }
    while (num > 0u) {
        vector unsigned int v = spu_ld_le_v4_8(p, usn);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 4u;
        num--;
    }
}

static void spu_unpack_v2_16_batch(ps2_vu1_qword_t *vdata, const uint8_t *p, uint32_t num,
                                   uint32_t out_qw, uint32_t step, bool usn,
                                   vector unsigned int fill0, vector unsigned int sel0, int do_mask) {
    while (num > 0u && (((uintptr_t)p & 15u) != 0u)) {
        vector unsigned int v = spu_ld_le_v2_16(p, usn);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 4u;
        num--;
    }
    if ((((uintptr_t)p & 15u) == 0u) && num >= 4u && (out_qw + (num - 1u) * step < 1024u)) {
        static const vector unsigned char k_u0 = { 0x80,0x80,1,0,   0x80,0x80,3,2,   0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_u1 = { 0x80,0x80,5,4,   0x80,0x80,7,6,   0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_u2 = { 0x80,0x80,9,8,   0x80,0x80,11,10, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_u3 = { 0x80,0x80,13,12, 0x80,0x80,15,14, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_s0 = { 1,0,  0x80,0x80, 3,2,  0x80,0x80, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_s1 = { 5,4,  0x80,0x80, 7,6,  0x80,0x80, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_s2 = { 9,8,  0x80,0x80, 11,10,0x80,0x80, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        static const vector unsigned char k_s3 = { 13,12,0x80,0x80, 15,14,0x80,0x80, 0x80,0x80,0x80,0x80, 0x80,0x80,0x80,0x80 };
        const vector unsigned char *vp = (const vector unsigned char *)p;
        ps2_vu1_qword_t *dst = &vdata[out_qw];
        if (usn) {
            while (num >= 4u) {
                vector unsigned char q = *vp++;
                vector unsigned int v0 = (vector unsigned int)spu_shuffle(q, q, k_u0);
                vector unsigned int v1 = (vector unsigned int)spu_shuffle(q, q, k_u1);
                vector unsigned int v2 = (vector unsigned int)spu_shuffle(q, q, k_u2);
                vector unsigned int v3 = (vector unsigned int)spu_shuffle(q, q, k_u3);
                if (do_mask) {
                    v0 = spu_sel(v0, fill0, sel0); v1 = spu_sel(v1, fill0, sel0);
                    v2 = spu_sel(v2, fill0, sel0); v3 = spu_sel(v3, fill0, sel0);
                }
                *(vector unsigned int *)dst[0u].u        = v0;
                *(vector unsigned int *)dst[step].u      = v1;
                *(vector unsigned int *)dst[step * 2u].u = v2;
                *(vector unsigned int *)dst[step * 3u].u = v3;
                dst += step * 4u;
                out_qw += step * 4u;
                num -= 4u;
            }
        } else {
            while (num >= 4u) {
                vector unsigned char q = *vp++;
                vector unsigned int v0 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s0), -16);
                vector unsigned int v1 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s1), -16);
                vector unsigned int v2 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s2), -16);
                vector unsigned int v3 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s3), -16);
                if (do_mask) {
                    v0 = spu_sel(v0, fill0, sel0); v1 = spu_sel(v1, fill0, sel0);
                    v2 = spu_sel(v2, fill0, sel0); v3 = spu_sel(v3, fill0, sel0);
                }
                *(vector unsigned int *)dst[0u].u        = v0;
                *(vector unsigned int *)dst[step].u      = v1;
                *(vector unsigned int *)dst[step * 2u].u = v2;
                *(vector unsigned int *)dst[step * 3u].u = v3;
                dst += step * 4u;
                out_qw += step * 4u;
                num -= 4u;
            }
        }
        p = (const uint8_t *)vp;
    }
    while (num > 0u) {
        vector unsigned int v = spu_ld_le_v2_16(p, usn);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 4u;
        num--;
    }
}

static void spu_unpack_v4_16_batch(ps2_vu1_qword_t *vdata, const uint8_t *p, uint32_t num,
                                   uint32_t out_qw, uint32_t step, bool usn,
                                   vector unsigned int fill0, vector unsigned int sel0, int do_mask) {
    if (num > 0u && (((uintptr_t)p & 15u) != 0u)) {
        vector unsigned int v = spu_ld_le_v4_16(p, usn);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 8u;
        num--;
    }
    if ((((uintptr_t)p & 15u) == 0u) && num >= 2u && (out_qw + (num - 1u) * step < 1024u)) {
        static const vector unsigned char k_u0 = { 0x80,0x80,1,0,   0x80,0x80,3,2,   0x80,0x80,5,4,   0x80,0x80,7,6   };
        static const vector unsigned char k_u1 = { 0x80,0x80,9,8,   0x80,0x80,11,10, 0x80,0x80,13,12, 0x80,0x80,15,14 };
        static const vector unsigned char k_s0 = { 1,0,  0x80,0x80, 3,2,  0x80,0x80, 5,4,  0x80,0x80, 7,6,  0x80,0x80 };
        static const vector unsigned char k_s1 = { 9,8,  0x80,0x80, 11,10,0x80,0x80, 13,12,0x80,0x80, 15,14,0x80,0x80 };
        const vector unsigned char *vp = (const vector unsigned char *)p;
        ps2_vu1_qword_t *dst = &vdata[out_qw];
        if (usn) {
            while (num >= 2u) {
                vector unsigned char q = *vp++;
                vector unsigned int v0 = (vector unsigned int)spu_shuffle(q, q, k_u0);
                vector unsigned int v1 = (vector unsigned int)spu_shuffle(q, q, k_u1);
                if (do_mask) { v0 = spu_sel(v0, fill0, sel0); v1 = spu_sel(v1, fill0, sel0); }
                *(vector unsigned int *)dst[0u].u   = v0;
                *(vector unsigned int *)dst[step].u = v1;
                dst += step * 2u;
                out_qw += step * 2u;
                num -= 2u;
            }
        } else {
            while (num >= 2u) {
                vector unsigned char q = *vp++;
                vector unsigned int v0 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s0), -16);
                vector unsigned int v1 = (vector unsigned int)spu_rlmaska((vector signed int)spu_shuffle(q, q, k_s1), -16);
                if (do_mask) { v0 = spu_sel(v0, fill0, sel0); v1 = spu_sel(v1, fill0, sel0); }
                *(vector unsigned int *)dst[0u].u   = v0;
                *(vector unsigned int *)dst[step].u = v1;
                dst += step * 2u;
                out_qw += step * 2u;
                num -= 2u;
            }
        }
        p = (const uint8_t *)vp;
    }
    while (num > 0u) {
        vector unsigned int v = spu_ld_le_v4_16(p, usn);
        if (do_mask) v = spu_sel(v, fill0, sel0);
        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;
        out_qw = (out_qw + step) & 0x3FFu;
        p += 8u;
        num--;
    }
}
#endif

/* ---------------- VIF1 Helpers ---------------- */

static inline uint32_t read_u32_le(const uint32_t *words_le, uint32_t idx) {
    return ps2_rd_le32(&words_le[idx]);
}

static inline int32_t sign_extend(uint32_t v, unsigned bits) {
    uint32_t shift = 32u - bits;
    return (int32_t)(v << shift) >> shift;
}

static void vif1_write_vu1_word(ps2_vif1_t *vif, uint32_t qw_addr, uint32_t lane,
                                uint32_t val, uint32_t cycle) {
    if (!vif->vu1) return;
    uint32_t addr = qw_addr & (PS2_VU1_DATA_QWORDS - 1u);
    uint32_t cyc_clamped = (cycle > 3u) ? 3u : cycle;
    uint32_t m_bits = (vif->mask >> ((cyc_clamped * 4u + lane) * 2u)) & 3u;

    if (m_bits == 0u) {
        /* Apply STMOD only on unmasked data writes (masked lanes must never mutate ROW!) */
        uint32_t data_val = val;
        if (vif->mode == 1u) {
            data_val = (uint32_t)((int32_t)val + (int32_t)vif->row[lane]);
        } else if (vif->mode == 2u) {
            data_val = (uint32_t)((int32_t)val + (int32_t)vif->row[lane]);
            vif->row[lane] = data_val;
        }
        vif->vu1->data[addr].u[lane] = data_val;
    } else if (m_bits == 1u) {
        vif->vu1->data[addr].u[lane] = vif->row[lane];
    } else if (m_bits == 2u) {
        vif->vu1->data[addr].u[lane] = vif->col[cyc_clamped];
    }
    /* m_bits == 3 -> write masked (preserve existing VU1 word) */
}

uint64_t g_prof_vif_unpack_us = 0ULL;
uint32_t g_prof_vif_slow_cnt  = 0u;

static uint32_t vif1_unpack_impl(ps2_vif1_t *vif, uint32_t vifcode,
                                 const uint32_t *payload_le, uint32_t avail_words) {
    uint32_t cmd  = (vifcode >> 24) & 0x7Fu;
    uint32_t vn   = (cmd >> 2) & 3u;        /* 0=S, 1=V2, 2=V3, 3=V4 */
    uint32_t vl   = cmd & 3u;               /* 0=32b, 1=16b, 2=8b, 3=5b(V4-5) */
    uint32_t num  = (vifcode >> 16) & 0xFFu;
    if (num == 0u) num = 256u;

    uint32_t imm  = vifcode & 0xFFFFu;
    uint32_t addr = imm & 0x3FFu;
    bool     usn  = ((imm >> 14) & 1u) != 0u;
    bool     flg  = ((imm >> 15) & 1u) != 0u;
    bool     use_mask = ((cmd >> 4) & 1u) != 0u;

    if (flg) {
        addr = (addr + vif->tops) & 0x3FFu;
    }

    uint32_t comps = vn + 1u;
    uint32_t elem_bytes;
    if (vl == 3u) {
        /* V4-5: 16 bits packed RGBA5A1 per vector */
        elem_bytes = 2u;
    } else {
        uint32_t comp_bytes = 4u >> vl; /* vl=0->4, vl=1->2, vl=2->1 */
        elem_bytes = comps * comp_bytes;
    }

    uint32_t wl = vif->wl;
    uint32_t cl = vif->cl;
    if (cl == 0u) cl = 1u;

    /* Compute how many input elements are consumed from the stream */
    uint32_t in_count;
    if (wl == 0u || cl >= wl) {
        /* Skipping write (normal case: 1 input element per output vector) */
        in_count = num;
    } else {
        /* Filling write: fewer input elements than output vectors */
        uint32_t full_blocks = num / wl;
        uint32_t rem = num % wl;
        in_count = full_blocks * cl + (rem < cl ? rem : cl);
    }

    uint32_t payload_bytes = in_count * elem_bytes;
    uint32_t payload_words = (payload_bytes + 3u) >> 2;
    if (payload_words > avail_words) {
        payload_words = avail_words;
    }

    const uint8_t *in_bytes = (const uint8_t *)payload_le;
    uint32_t in_byte_ofs = 0;
    uint32_t out_qw = addr;

    /* Fast path for common unmasked, normal-mode, skipping/linear UNPACKs (95%+ of 3D geometry!) */
    if (!use_mask && vif->mode == 0u && (wl == 0u || cl >= wl) && vif->vu1 &&
        (uint64_t)num * elem_bytes <= (uint64_t)payload_words * 4u)
    {
        ps2_vu1_qword_t * const vdata = vif->vu1->data;
        uint32_t stride_skip = (wl > 0u && cl > wl) ? (cl - wl) : 0u;
        const uint8_t *p = in_bytes;

        if (stride_skip == 0u) {
            /* Zero-branch linear UNPACK fast loops (contiguous VU1 data writes) */
            if (vl == 0u && vn == 3u) { /* V4-32 */
#if defined(__SPU__)
                uint32_t al = (uint32_t)((uintptr_t)p & 15u);
                const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
                if (al == 0u) {
                    static const vector unsigned char k_bswap32 = {
                        3,2,1,0, 7,6,5,4, 11,10,9,8, 15,14,13,12
                    };
                    for (uint32_t i = 0; i < num; ++i, pa += 16u) {
                        vector unsigned char q = *(const vector unsigned char *)pa;
                        *(vector unsigned char *)vdata[(out_qw + i) & 0x3FFu].u = spu_shuffle(q, q, k_bswap32);
                    }
                } else {
                    vector unsigned char shuf = {
                        (uint8_t)(al+3u),  (uint8_t)(al+2u),  (uint8_t)(al+1u),  (uint8_t)(al+0u),
                        (uint8_t)(al+7u),  (uint8_t)(al+6u),  (uint8_t)(al+5u),  (uint8_t)(al+4u),
                        (uint8_t)(al+11u), (uint8_t)(al+10u), (uint8_t)(al+9u),  (uint8_t)(al+8u),
                        (uint8_t)(al+15u), (uint8_t)(al+14u), (uint8_t)(al+13u), (uint8_t)(al+12u)
                    };
                    vector unsigned char q0 = *(const vector unsigned char *)pa;
                    for (uint32_t i = 0; i < num; ++i, pa += 16u) {
                        vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
                        *(vector unsigned char *)vdata[(out_qw + i) & 0x3FFu].u = spu_shuffle(q0, q1, shuf);
                        q0 = q1;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 16u) {
                    uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                    du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                    du[2] = ps2_rd_le32(p + 8u);  du[3] = ps2_rd_le32(p + 12u);
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 0u && vn == 2u) { /* V3-32 */
#if defined(__SPU__)
                vector unsigned int vz = spu_splats(0u);
                spu_unpack_v3_32_batch(vdata, p, num, out_qw, 1u, vz, vz, 0);
#else
                for (uint32_t i = 0; i < num; ++i, p += 12u) {
                    uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                    du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                    du[2] = ps2_rd_le32(p + 8u);  du[3] = 0u;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 0u && vn == 1u) { /* V2-32 */
#if defined(__SPU__)
                vector unsigned int vz = spu_splats(0u);
                spu_unpack_v2_32_batch(vdata, p, num, out_qw, 1u, vz, vz, 0);
#else
                for (uint32_t i = 0; i < num; ++i, p += 8u) {
                    uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                    du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                    du[2] = 0u;                   du[3] = 0u;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 2u && vn == 3u) { /* V4-8 (signed or unsigned) */
#if defined(__SPU__)
                vector unsigned int vz = spu_splats(0u);
                spu_unpack_v4_8_batch(vdata, p, num, out_qw, 1u, usn, vz, vz, 0);
#else
                if (usn) {
                    for (uint32_t i = 0; i < num; ++i, p += 4u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = p[0]; du[1] = p[1]; du[2] = p[2]; du[3] = p[3];
                    }
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 4u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = (uint32_t)(int32_t)(int8_t)p[0]; du[1] = (uint32_t)(int32_t)(int8_t)p[1];
                        du[2] = (uint32_t)(int32_t)(int8_t)p[2]; du[3] = (uint32_t)(int32_t)(int8_t)p[3];
                    }
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 1u && vn == 1u) { /* V2-16 */
#if defined(__SPU__)
                vector unsigned int vz = spu_splats(0u);
                spu_unpack_v2_16_batch(vdata, p, num, out_qw, 1u, usn, vz, vz, 0);
#else
                if (usn) {
                    for (uint32_t i = 0; i < num; ++i, p += 4u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = ps2_rd_le16(p + 0u); du[1] = ps2_rd_le16(p + 2u);
                        du[2] = 0u;                  du[3] = 0u;
                    }
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 4u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 0u);
                        du[1] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 2u);
                        du[2] = 0u; du[3] = 0u;
                    }
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 1u && vn == 2u) { /* V3-16 */
#if defined(__SPU__)
                for (uint32_t i = 0; i < num; ++i, p += 6u) {
                    *(vector unsigned int *)vdata[(out_qw + i) & 0x3FFu].u = spu_ld_le_v3_16(p, usn);
                }
#else
                if (usn) {
                    for (uint32_t i = 0; i < num; ++i, p += 6u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = ps2_rd_le16(p + 0u); du[1] = ps2_rd_le16(p + 2u);
                        du[2] = ps2_rd_le16(p + 4u); du[3] = 0u;
                    }
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 6u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 0u);
                        du[1] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 2u);
                        du[2] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 4u);
                        du[3] = 0u;
                    }
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 1u && vn == 3u) { /* V4-16 */
#if defined(__SPU__)
                vector unsigned int vz = spu_splats(0u);
                spu_unpack_v4_16_batch(vdata, p, num, out_qw, 1u, usn, vz, vz, 0);
#else
                if (usn) {
                    for (uint32_t i = 0; i < num; ++i, p += 8u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = ps2_rd_le16(p + 0u); du[1] = ps2_rd_le16(p + 2u);
                        du[2] = ps2_rd_le16(p + 4u); du[3] = ps2_rd_le16(p + 6u);
                    }
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 8u) {
                        uint32_t *du = vdata[(out_qw + i) & 0x3FFu].u;
                        du[0] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 0u);
                        du[1] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 2u);
                        du[2] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 4u);
                        du[3] = (uint32_t)(int32_t)(int16_t)ps2_rd_le16(p + 6u);
                    }
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            }
        } else {
            /* Skipping UNPACK fast loops (WL=1, CL>1 interleaved vertex attributes!) */
            uint32_t step = (wl == 1u) ? cl : 0u;
            uint32_t cyc = 0u;
            if (vl == 0u && vn == 3u) {
#if defined(__SPU__)
                uint32_t al = (uint32_t)((uintptr_t)p & 15u);
                const uint8_t *pa = (const uint8_t *)((uintptr_t)p & ~(uintptr_t)15u);
                if (al == 0u) {
                    static const vector unsigned char k_bswap32 = {
                        3,2,1,0, 7,6,5,4, 11,10,9,8, 15,14,13,12
                    };
                    for (uint32_t i = 0; i < num; ++i, pa += 16u) {
                        vector unsigned char q = *(const vector unsigned char *)pa;
                        *(vector unsigned char *)vdata[out_qw & 0x3FFu].u = spu_shuffle(q, q, k_bswap32);
                        out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                    }
                } else {
                    vector unsigned char shuf = {
                        (uint8_t)(al+3u),  (uint8_t)(al+2u),  (uint8_t)(al+1u),  (uint8_t)(al+0u),
                        (uint8_t)(al+7u),  (uint8_t)(al+6u),  (uint8_t)(al+5u),  (uint8_t)(al+4u),
                        (uint8_t)(al+11u), (uint8_t)(al+10u), (uint8_t)(al+9u),  (uint8_t)(al+8u),
                        (uint8_t)(al+15u), (uint8_t)(al+14u), (uint8_t)(al+13u), (uint8_t)(al+12u)
                    };
                    vector unsigned char q0 = *(const vector unsigned char *)pa;
                    for (uint32_t i = 0; i < num; ++i, pa += 16u) {
                        vector unsigned char q1 = *(const vector unsigned char *)(pa + 16u);
                        *(vector unsigned char *)vdata[out_qw & 0x3FFu].u = spu_shuffle(q0, q1, shuf);
                        q0 = q1;
                        out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 16u) {
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                    du[2] = ps2_rd_le32(p + 8u);  du[3] = ps2_rd_le32(p + 12u);
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 0u && vn == 2u) {
#if defined(__SPU__)
                if (step) {
                    vector unsigned int vz = spu_splats(0u);
                    spu_unpack_v3_32_batch(vdata, p, num, out_qw, step, vz, vz, 0);
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 12u) {
                        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_ld_le_v3_32(p);
                        out_qw = (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u)) & 0x3FFu;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 12u) {
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                    du[2] = ps2_rd_le32(p + 8u);  du[3] = 0u;
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 0u && vn == 1u) {
#if defined(__SPU__)
                if (step) {
                    vector unsigned int vz = spu_splats(0u);
                    spu_unpack_v2_32_batch(vdata, p, num, out_qw, step, vz, vz, 0);
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 8u) {
                        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_ld_le_v2_32(p);
                        out_qw = (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u)) & 0x3FFu;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 8u) {
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                    du[2] = 0u;                   du[3] = 0u;
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 2u && vn == 3u) {
#if defined(__SPU__)
                if (step) {
                    vector unsigned int vz = spu_splats(0u);
                    spu_unpack_v4_8_batch(vdata, p, num, out_qw, step, usn, vz, vz, 0);
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 4u) {
                        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_ld_le_v4_8(p, usn);
                        out_qw = (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u)) & 0x3FFu;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 4u) {
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    if (usn) {
                        du[0] = p[0]; du[1] = p[1]; du[2] = p[2]; du[3] = p[3];
                    } else {
                        du[0] = (uint32_t)(int32_t)(int8_t)p[0]; du[1] = (uint32_t)(int32_t)(int8_t)p[1];
                        du[2] = (uint32_t)(int32_t)(int8_t)p[2]; du[3] = (uint32_t)(int32_t)(int8_t)p[3];
                    }
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 1u && vn == 1u) {
#if defined(__SPU__)
                if (step) {
                    vector unsigned int vz = spu_splats(0u);
                    spu_unpack_v2_16_batch(vdata, p, num, out_qw, step, usn, vz, vz, 0);
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 4u) {
                        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_ld_le_v2_16(p, usn);
                        out_qw = (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u)) & 0x3FFu;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 4u) {
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    uint16_t u0 = ps2_rd_le16(p + 0u), u1 = ps2_rd_le16(p + 2u);
                    du[0] = usn ? (uint32_t)u0 : (uint32_t)(int32_t)(int16_t)u0;
                    du[1] = usn ? (uint32_t)u1 : (uint32_t)(int32_t)(int16_t)u1;
                    du[2] = 0u; du[3] = 0u;
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 1u && vn == 2u) { /* V3-16 skipping */
                for (uint32_t i = 0; i < num; ++i, p += 6u) {
#if defined(__SPU__)
                    *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_ld_le_v3_16(p, usn);
#else
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    uint16_t u0 = ps2_rd_le16(p + 0u), u1 = ps2_rd_le16(p + 2u), u2 = ps2_rd_le16(p + 4u);
                    du[0] = usn ? (uint32_t)u0 : (uint32_t)(int32_t)(int16_t)u0;
                    du[1] = usn ? (uint32_t)u1 : (uint32_t)(int32_t)(int16_t)u1;
                    du[2] = usn ? (uint32_t)u2 : (uint32_t)(int32_t)(int16_t)u2;
                    du[3] = 0u;
#endif
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
                vif->unpacks_executed++;
                return payload_words;
            } else if (vl == 1u && vn == 3u) { /* V4-16 skipping */
#if defined(__SPU__)
                if (step) {
                    vector unsigned int vz = spu_splats(0u);
                    spu_unpack_v4_16_batch(vdata, p, num, out_qw, step, usn, vz, vz, 0);
                } else {
                    for (uint32_t i = 0; i < num; ++i, p += 8u) {
                        *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_ld_le_v4_16(p, usn);
                        out_qw = (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u)) & 0x3FFu;
                    }
                }
#else
                for (uint32_t i = 0; i < num; ++i, p += 8u) {
                    uint32_t *du = vdata[out_qw & 0x3FFu].u;
                    uint16_t u0 = ps2_rd_le16(p + 0u), u1 = ps2_rd_le16(p + 2u);
                    uint16_t u2 = ps2_rd_le16(p + 4u), u3 = ps2_rd_le16(p + 6u);
                    du[0] = usn ? (uint32_t)u0 : (uint32_t)(int32_t)(int16_t)u0;
                    du[1] = usn ? (uint32_t)u1 : (uint32_t)(int32_t)(int16_t)u1;
                    du[2] = usn ? (uint32_t)u2 : (uint32_t)(int32_t)(int16_t)u2;
                    du[3] = usn ? (uint32_t)u3 : (uint32_t)(int32_t)(int16_t)u3;
                    out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
                }
#endif
                vif->unpacks_executed++;
                return payload_words;
            }
        }
    }

    /* Fast path for unmasked STMOD=1 (OFFSET) V4-8 skipping/linear UNPACKs (e.g. biased vertex colors/normals/skin indices) */
    if (!use_mask && vif->mode == 1u && vl == 2u && vn == 3u && (wl == 0u || cl >= wl) && vif->vu1 &&
        (uint64_t)num * elem_bytes <= (uint64_t)payload_words * 4u)
    {
        ps2_vu1_qword_t * const vdata = vif->vu1->data;
        const uint32_t stride_skip = (wl > 0u && cl > wl) ? (cl - wl) : 0u;
        const uint32_t step = (wl == 1u) ? cl : ((stride_skip == 0u) ? 1u : 0u);
        const uint8_t *p = in_bytes;
        uint32_t cyc = 0u;
#if defined(__SPU__)
        const vector signed int v_row = {
            (int32_t)vif->row[0], (int32_t)vif->row[1],
            (int32_t)vif->row[2], (int32_t)vif->row[3]
        };
        for (uint32_t i = 0; i < num; ++i, p += 4u) {
            vector signed int v = (vector signed int)spu_ld_le_v4_8(p, usn);
            *(vector signed int *)vdata[out_qw & 0x3FFu].u = spu_add(v, v_row);
            out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
        }
#else
        const int32_t r0 = (int32_t)vif->row[0], r1 = (int32_t)vif->row[1];
        const int32_t r2 = (int32_t)vif->row[2], r3 = (int32_t)vif->row[3];
        if (usn) {
            for (uint32_t i = 0; i < num; ++i, p += 4u) {
                uint32_t *du = vdata[out_qw & 0x3FFu].u;
                du[0] = (uint32_t)((int32_t)p[0] + r0); du[1] = (uint32_t)((int32_t)p[1] + r1);
                du[2] = (uint32_t)((int32_t)p[2] + r2); du[3] = (uint32_t)((int32_t)p[3] + r3);
                out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
            }
        } else {
            for (uint32_t i = 0; i < num; ++i, p += 4u) {
                uint32_t *du = vdata[out_qw & 0x3FFu].u;
                du[0] = (uint32_t)((int32_t)(int8_t)p[0] + r0); du[1] = (uint32_t)((int32_t)(int8_t)p[1] + r1);
                du[2] = (uint32_t)((int32_t)(int8_t)p[2] + r2); du[3] = (uint32_t)((int32_t)(int8_t)p[3] + r3);
                out_qw = (step ? (out_qw + step) : (out_qw + 1u + ((++cyc == wl) ? (cyc = 0u, stride_skip) : 0u))) & 0x3FFu;
            }
        }
#endif
        vif->unpacks_executed++;
        return payload_words;
    }

    /* Fast path for masked normal-mode UNPACKs (e.g. STMASK filling W/Z=ROW/COL on V4/V3/V2-32, V4/V3/V2-16, V4-8) */
    if (use_mask && vif->mode == 0u && (wl == 0u || cl >= wl) && vif->vu1 &&
        (uint64_t)num * elem_bytes <= (uint64_t)payload_words * 4u &&
        ((vl == 0u && vn >= 1u) || (vl == 1u && vn >= 1u) || (vl == 2u && vn == 3u)))
    {
        ps2_vu1_qword_t * const vdata = vif->vu1->data;
        const uint32_t stride_skip = (wl > 0u && cl > wl) ? (cl - wl) : 0u;
        const uint32_t mask = vif->mask;
        const uint8_t *p = in_bytes;
#if defined(__SPU__)
        /* Precompute per-cycle branchless SPU selection vectors (4 cycles max) */
        vector unsigned int k_fill[4];
        vector unsigned int k_use_fill[4];
        vector unsigned int k_preserve[4];
        uint8_t k_any_pres[4];
        for (uint32_t c = 0u; c < 4u; ++c) {
            uint32_t mc = (mask >> (c << 3)) & 0xFFu;
            uint32_t col_c = vif->col[c];
            uint32_t fv[4], uf[4], pr[4];
            uint8_t anyp = 0u;
            for (uint32_t l = 0u; l < 4u; ++l) {
                uint32_t m = (mc >> (l << 1)) & 3u;
                fv[l] = (m == 1u) ? vif->row[l] : col_c;
                uf[l] = (m == 1u || m == 2u) ? 0xFFFFFFFFu : 0u;
                pr[l] = (m == 3u) ? 0xFFFFFFFFu : 0u;
                if (m == 3u) anyp = 1u;
            }
            k_fill[c]     = (vector unsigned int){ fv[0], fv[1], fv[2], fv[3] };
            k_use_fill[c] = (vector unsigned int){ uf[0], uf[1], uf[2], uf[3] };
            k_preserve[c] = (vector unsigned int){ pr[0], pr[1], pr[2], pr[3] };
            k_any_pres[c] = anyp;
        }

        if (wl == 1u && !k_any_pres[0]) {
            /* Hottest 3D path (WL=1, STMASK fills ROW/COL with zero write-masked lanes:
             * every 3D position V3-32, normal V3-32/V3-16, and UV V2-32!) */
            const vector unsigned int fill0 = k_fill[0];
            const vector unsigned int sel0  = k_use_fill[0];
            const uint32_t step = cl;
            if (vl == 0u && vn == 2u) {
                spu_unpack_v3_32_batch(vdata, p, num, out_qw, step, fill0, sel0, 1);
            } else if (vl == 0u && vn == 1u) {
                spu_unpack_v2_32_batch(vdata, p, num, out_qw, step, fill0, sel0, 1);
            } else if (vl == 0u && vn == 3u) {
                for (uint32_t i = 0u; i < num; ++i, p += 16u) {
                    *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_sel(spu_ld_le_v4_32(p), fill0, sel0);
                    out_qw = (out_qw + step) & 0x3FFu;
                }
            } else if (vl == 2u && vn == 3u) {
                spu_unpack_v4_8_batch(vdata, p, num, out_qw, step, usn, fill0, sel0, 1);
            } else if (vl == 1u && vn == 2u) {
                for (uint32_t i = 0u; i < num; ++i, p += 6u) {
                    *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = spu_sel(spu_ld_le_v3_16(p, usn), fill0, sel0);
                    out_qw = (out_qw + step) & 0x3FFu;
                }
            } else if (vl == 1u && vn == 1u) {
                spu_unpack_v2_16_batch(vdata, p, num, out_qw, step, usn, fill0, sel0, 1);
            } else { /* V4-16 */
                spu_unpack_v4_16_batch(vdata, p, num, out_qw, step, usn, fill0, sel0, 1);
            }
            vif->unpacks_executed++;
            return payload_words;
        }

        /* General multi-cycle masked SPU SIMD loop (handles WL>1, streamed V4-32, write-masked lanes) */
        const uint32_t step = (wl == 1u) ? cl : ((stride_skip == 0u) ? 1u : 0u);
        uint32_t cyc = 0u;
        for (uint32_t i = 0u; i < num; ++i) {
            uint32_t cc = (cyc > 3u) ? 3u : cyc;
            vector unsigned int v;
            if (vl == 0u) {
                if (vn == 3u)      { v = spu_ld_le_v4_32(p); p += 16u; }
                else if (vn == 2u) { v = spu_ld_le_v3_32(p); p += 12u; }
                else               { v = spu_ld_le_v2_32(p); p += 8u;  }
            } else if (vl == 2u) {
                v = spu_ld_le_v4_8(p, usn); p += 4u;
            } else {
                if (vn == 3u)      { v = spu_ld_le_v4_16(p, usn); p += 8u; }
                else if (vn == 2u) { v = spu_ld_le_v3_16(p, usn); p += 6u; }
                else               { v = spu_ld_le_v2_16(p, usn); p += 4u; }
            }
            v = spu_sel(v, k_fill[cc], k_use_fill[cc]);
            if (k_any_pres[cc]) {
                vector unsigned int oldv = *(const vector unsigned int *)vdata[out_qw & 0x3FFu].u;
                v = spu_sel(v, oldv, k_preserve[cc]);
            }
            *(vector unsigned int *)vdata[out_qw & 0x3FFu].u = v;

            if (wl > 0u) {
                if (++cyc == wl) {
                    cyc = 0u;
                    out_qw = (out_qw + 1u + stride_skip) & 0x3FFu;
                } else {
                    out_qw = (out_qw + 1u) & 0x3FFu;
                }
            } else {
                out_qw = (out_qw + 1u) & 0x3FFu;
            }
            (void)step;
        }
        vif->unpacks_executed++;
        return payload_words;
#else
        const uint32_t r0 = vif->row[0], r1 = vif->row[1], r2 = vif->row[2], r3 = vif->row[3];
        const uint32_t * const cols = vif->col;
        uint32_t cyc = 0u;

        for (uint32_t i = 0u; i < num; ++i) {
            uint32_t *du = vdata[out_qw & 0x3FFu].u;
            uint32_t cc  = (cyc > 3u) ? 3u : cyc;
            uint32_t mc  = (mask >> (cc << 3)) & 0xFFu;
            uint32_t v0, v1, v2, v3;

            if (vl == 0u) {
                if (vn == 3u) {
                    if (mc == 0u) {
                        du[0] = ps2_rd_le32(p + 0u);  du[1] = ps2_rd_le32(p + 4u);
                        du[2] = ps2_rd_le32(p + 8u);  du[3] = ps2_rd_le32(p + 12u);
                        p += 16u;
                        goto next_masked_qw;
                    }
                    uint32_t col_c = cols[cc];
                    uint32_t m0 = mc & 3u, m1 = (mc >> 2) & 3u, m2 = (mc >> 4) & 3u, m3 = (mc >> 6) & 3u;
                    if (m0 == 0u) du[0] = ps2_rd_le32(p + 0u);  else if (m0 != 3u) du[0] = (m0 == 1u) ? r0 : col_c;
                    if (m1 == 0u) du[1] = ps2_rd_le32(p + 4u);  else if (m1 != 3u) du[1] = (m1 == 1u) ? r1 : col_c;
                    if (m2 == 0u) du[2] = ps2_rd_le32(p + 8u);  else if (m2 != 3u) du[2] = (m2 == 1u) ? r2 : col_c;
                    if (m3 == 0u) du[3] = ps2_rd_le32(p + 12u); else if (m3 != 3u) du[3] = (m3 == 1u) ? r3 : col_c;
                    p += 16u;
                    goto next_masked_qw;
                } else if (vn == 2u) {
                    v0 = ps2_rd_le32(p + 0u); v1 = ps2_rd_le32(p + 4u); v2 = ps2_rd_le32(p + 8u); v3 = 0u;
                    p += 12u;
                } else {
                    v0 = ps2_rd_le32(p + 0u); v1 = ps2_rd_le32(p + 4u); v2 = 0u; v3 = 0u;
                    p += 8u;
                }
            } else if (vl == 2u) { /* V4-8 */
                if (usn) { v0 = p[0]; v1 = p[1]; v2 = p[2]; v3 = p[3]; }
                else {
                    v0 = (uint32_t)(int32_t)(int8_t)p[0]; v1 = (uint32_t)(int32_t)(int8_t)p[1];
                    v2 = (uint32_t)(int32_t)(int8_t)p[2]; v3 = (uint32_t)(int32_t)(int8_t)p[3];
                }
                p += 4u;
            } else if (vn == 1u) { /* V2-16 */
                uint16_t u0 = ps2_rd_le16(p + 0u), u1 = ps2_rd_le16(p + 2u);
                v0 = usn ? (uint32_t)u0 : (uint32_t)(int32_t)(int16_t)u0;
                v1 = usn ? (uint32_t)u1 : (uint32_t)(int32_t)(int16_t)u1;
                v2 = 0u; v3 = 0u;
                p += 4u;
            } else if (vn == 2u) { /* V3-16 */
                uint16_t u0 = ps2_rd_le16(p + 0u), u1 = ps2_rd_le16(p + 2u), u2 = ps2_rd_le16(p + 4u);
                v0 = usn ? (uint32_t)u0 : (uint32_t)(int32_t)(int16_t)u0;
                v1 = usn ? (uint32_t)u1 : (uint32_t)(int32_t)(int16_t)u1;
                v2 = usn ? (uint32_t)u2 : (uint32_t)(int32_t)(int16_t)u2;
                v3 = 0u;
                p += 6u;
            } else { /* V4-16 */
                uint16_t u0 = ps2_rd_le16(p + 0u), u1 = ps2_rd_le16(p + 2u);
                uint16_t u2 = ps2_rd_le16(p + 4u), u3 = ps2_rd_le16(p + 6u);
                v0 = usn ? (uint32_t)u0 : (uint32_t)(int32_t)(int16_t)u0;
                v1 = usn ? (uint32_t)u1 : (uint32_t)(int32_t)(int16_t)u1;
                v2 = usn ? (uint32_t)u2 : (uint32_t)(int32_t)(int16_t)u2;
                v3 = usn ? (uint32_t)u3 : (uint32_t)(int32_t)(int16_t)u3;
                p += 8u;
            }

            if (mc == 0u) {
                du[0] = v0; du[1] = v1; du[2] = v2; du[3] = v3;
            } else {
                uint32_t col_c = cols[cc];
                uint32_t m0 = mc & 3u, m1 = (mc >> 2) & 3u, m2 = (mc >> 4) & 3u, m3 = (mc >> 6) & 3u;
                if (m0 == 0u) du[0] = v0; else if (m0 != 3u) du[0] = (m0 == 1u) ? r0 : col_c;
                if (m1 == 0u) du[1] = v1; else if (m1 != 3u) du[1] = (m1 == 1u) ? r1 : col_c;
                if (m2 == 0u) du[2] = v2; else if (m2 != 3u) du[2] = (m2 == 1u) ? r2 : col_c;
                if (m3 == 0u) du[3] = v3; else if (m3 != 3u) du[3] = (m3 == 1u) ? r3 : col_c;
            }

        next_masked_qw:
            if (wl > 0u) {
                if (++cyc == wl) {
                    cyc = 0u;
                    out_qw = (out_qw + 1u + stride_skip) & 0x3FFu;
                } else {
                    out_qw = (out_qw + 1u) & 0x3FFu;
                }
            } else {
                out_qw = (out_qw + 1u) & 0x3FFu;
            }
        }
        vif->unpacks_executed++;
        return payload_words;
#endif
    }

    g_prof_vif_slow_cnt++;
#if !defined(__SPU__)
    {
        static uint32_t s_slow_logs = 0u;
        if (s_slow_logs < 8u) {
            s_slow_logs++;
            ps2cell_log("ps2_vif1: slow UNPACK #%u cmd=0x%02x (vn=%u vl=%u mask=%d mode=%u wl=%u cl=%u num=%u stmask=0x%08x)\n",
                        s_slow_logs, cmd, vn, vl, (int)use_mask, vif->mode, wl, cl, num, vif->mask);
        }
    }
#endif
    uint32_t saved_mask = vif->mask;
    if (!use_mask) {
        vif->mask = 0u;
    }

    uint32_t cycle = 0u;
    for (uint32_t i = 0; i < num; ++i) {
        uint32_t vec[4] = { 0, 0, 0, 0 };

        bool is_filling_extra = (wl > cl && cycle >= cl);
        if (!is_filling_extra && (in_byte_ofs + elem_bytes <= payload_words * 4u)) {
            if (vl == 3u) {
                /* V4-5 (RGBA5551 -> 8-bit shifted components in x,y,z,w) */
                uint16_t raw = ps2_rd_le16(in_bytes + in_byte_ofs);
                vec[0] = (uint32_t)((raw & 0x001Fu) << 3);
                vec[1] = (uint32_t)(((raw >> 5) & 0x001Fu) << 3);
                vec[2] = (uint32_t)(((raw >> 10) & 0x001Fu) << 3);
                vec[3] = (uint32_t)(((raw >> 15) & 0x0001u) << 7);
            } else if (vl == 0u) {
                for (uint32_t c = 0; c < comps; ++c) {
                    vec[c] = ps2_rd_le32(in_bytes + in_byte_ofs + c * 4u);
                }
            } else if (vl == 1u) {
                for (uint32_t c = 0; c < comps; ++c) {
                    uint16_t v16 = ps2_rd_le16(in_bytes + in_byte_ofs + c * 2u);
                    vec[c] = usn ? (uint32_t)v16 : (uint32_t)sign_extend(v16, 16u);
                }
            } else { /* vl == 2 (8-bit) */
                for (uint32_t c = 0; c < comps; ++c) {
                    uint8_t v8 = in_bytes[in_byte_ofs + c];
                    vec[c] = usn ? (uint32_t)v8 : (uint32_t)sign_extend(v8, 8u);
                }
            }
            in_byte_ofs += elem_bytes;

            /* S-type duplicates scalar across all 4 lanes */
            if (vn == 0u) {
                vec[1] = vec[2] = vec[3] = vec[0];
            }
        } else {
            /* Filling extra cycle: fill from ROW */
            for (uint32_t c = 0; c < 4u; ++c) {
                vec[c] = vif->row[c];
            }
        }

        for (uint32_t c = 0; c < 4u; ++c) {
            vif1_write_vu1_word(vif, out_qw, c, vec[c], cycle);
        }

        if (wl == 0u || cl == wl || (wl > cl)) {
            out_qw = (out_qw + 1u) & 0x3FFu;
        } else {
            /* Skipping write: after WL writes, jump by (CL - WL) quadwords */
            if (cycle + 1u == wl) {
                out_qw = (out_qw + 1u + (cl - wl)) & 0x3FFu;
            } else {
                out_qw = (out_qw + 1u) & 0x3FFu;
            }
        }
        if (wl > 0u && ++cycle == wl) {
            cycle = 0u;
        }
    }

    vif->mask = saved_mask;
    vif->unpacks_executed++;
    return payload_words;
}

static uint32_t vif1_unpack(ps2_vif1_t *vif, uint32_t vifcode,
                            const uint32_t *payload_le, uint32_t avail_words) {
#if !defined(__SPU__)
    uint64_t t0 = ps2cell_time_us();
    uint32_t r = vif1_unpack_impl(vif, vifcode, payload_le, avail_words);
    g_prof_vif_unpack_us += (ps2cell_time_us() - t0);
    return r;
#else
    uint32_t t0 = spu_read_decrementer();
    uint32_t r = vif1_unpack_impl(vif, vifcode, payload_le, avail_words);
    g_spu_unp_ticks += (uint64_t)(t0 - spu_read_decrementer());
    return r;
#endif
}

uint64_t g_prof_vu1_us = 0ULL;

static void vif1_swap_buffers_and_run(ps2_vif1_t *vif, uint16_t start_pc, bool cont) {
    vif->itop = vif->itops;
    vif->top  = vif->tops;
    /* Hardware VIF1 double-buffer: DBF toggles on MSCAL/MSCNT, TOPS = BASE + (DBF ? OFFSET : 0) */
    vif->dbf ^= 1u;
    vif->tops = (uint16_t)((vif->base + (vif->dbf ? vif->offset : 0u)) & 0x3FFu);

    if (vif->vu1) {
        vif->vu1->top  = vif->top;
        vif->vu1->itop = vif->itop;
        uint16_t pc = cont ? vif->vu1->pc : start_pc;
#if !defined(__SPU__)
        uint64_t tv0 = ps2cell_time_us();
        ps2_vu1_run(vif->vu1, pc, 200000u);
        g_prof_vu1_us += (ps2cell_time_us() - tv0);
#else
        uint32_t tv0 = spu_read_decrementer();
        ps2_vu1_run(vif->vu1, pc, 200000u);
        g_spu_vu1_ticks += (uint64_t)(tv0 - spu_read_decrementer());
#endif
    }
}

void ps2_vif1_init(ps2_vif1_t *vif, ps2_vu1_t *vu1, ps2_gs_t *gs) {
    memset(vif, 0, sizeof(*vif));
    vif->cl = 1;
    vif->wl = 1;
    vif->vu1 = vu1;
    vif->gs  = gs;
}

static uint32_t vif1_unpack_expected_words(const ps2_vif1_t *vif, uint32_t vifcode) {
    uint32_t cmd  = (vifcode >> 24) & 0x7Fu;
    uint32_t vn   = (cmd >> 2) & 3u;
    uint32_t vl   = cmd & 3u;
    uint32_t num  = (vifcode >> 16) & 0xFFu;
    if (num == 0u) num = 256u;
    uint32_t elem_bytes = (vl == 3u) ? 2u : ((vn + 1u) * (4u >> vl));
    uint32_t wl = vif->wl;
    uint32_t cl = vif->cl ? vif->cl : 1u;
    uint32_t in_count = (wl == 0u || cl >= wl)
        ? num
        : ((num / wl) * cl + ((num % wl) < cl ? (num % wl) : cl));
    return (in_count * elem_bytes + 3u) >> 2;
}

int ps2_vif1_feed(ps2_vif1_t *vif, const uint32_t *words_le, uint32_t word_count) {
    if (!vif || !words_le) return -1;

    uint32_t i = 0;
    while (i < word_count) {
        /* First drain any multi-word VIF command that spanned a previous TTE / DMA tag */
        if (vif->stream_mode != 0u) {
            uint32_t avail = word_count - i;
            uint32_t take  = (avail < vif->stream_rem_words) ? avail : vif->stream_rem_words;

            if (vif->stream_mode == 1u) { /* DIRECT / DIRECTHL: bulk-pass aligned qwords straight to GIF! */
                uint32_t rem = take;
                if (vif->stream_pos != 0u) {
                    while (rem > 0u && vif->stream_pos < 4u) {
                        vif->stream_buf[vif->stream_pos++] = words_le[i++];
                        rem--;
                    }
                    if (vif->stream_pos == 4u) {
#if defined(__SPU__)
                        spu_vif_direct_gif(vif->stream_buf, 1u);
#else
                        if (vif->gs) ps2_gs_feed_gif(vif->gs, vif->stream_buf, 1u);
#endif
                        vif->direct_qwords++;
                        vif->stream_pos = 0u;
                    }
                }
                uint32_t bulk_qws = rem >> 2;
                if (bulk_qws > 0u) {
#if defined(__SPU__)
                    spu_vif_direct_gif(&words_le[i], bulk_qws);
#else
                    if (vif->gs) ps2_gs_feed_gif(vif->gs, &words_le[i], bulk_qws);
#endif
                    vif->direct_qwords += bulk_qws;
                    i   += bulk_qws << 2;
                    rem -= bulk_qws << 2;
                }
                while (rem > 0u) {
                    vif->stream_buf[vif->stream_pos++] = words_le[i++];
                    rem--;
                }
            } else if (vif->stream_mode == 2u) { /* MPG */
                for (uint32_t k = 0; k < take; ++k) {
                    vif->stream_buf[vif->stream_pos++] = words_le[i++];
                    if (vif->stream_pos == 2u) {
                        if (vif->vu1) {
                            ps2_vu1_load_code(vif->vu1, vif->stream_code & 0x7FFu, vif->stream_buf, 1u);
                        }
                        vif->stream_code = (vif->stream_code + 1u) & 0x7FFu;
                        vif->mpg_insns++;
                        vif->stream_pos = 0u;
                    }
                }
            } else if (vif->stream_mode == 3u) { /* UNPACK */
                if (vif->stream_pos == 0u && take == vif->stream_rem_words) {
                    /* Zero-copy fast path: entire UNPACK payload arrived in one DMA tag after TTE header! */
                    vif1_unpack(vif, vif->stream_code, &words_le[i], take);
                    i += take;
                    vif->stream_rem_words = 0u;
                    vif->stream_mode      = 0u;
                    continue;
                }
                uint32_t room = (vif->stream_pos < 2048u) ? (2048u - vif->stream_pos) : 0u;
                uint32_t copy_w = (take < room) ? take : room;
                if (copy_w > 0u) {
                    memcpy(&vif->stream_buf[vif->stream_pos], &words_le[i], (size_t)copy_w * 4u);
                    vif->stream_pos += copy_w;
                }
                i += take;
            } else if (vif->stream_mode == 4u) { /* STMASK */
                vif->mask = read_u32_le(words_le, i++);
                take = 1u;
            } else if (vif->stream_mode == 5u) { /* STROW */
                for (uint32_t k = 0; k < take; ++k) {
                    if (vif->stream_pos < 4u) vif->row[vif->stream_pos++] = read_u32_le(words_le, i);
                    i++;
                }
            } else if (vif->stream_mode == 6u) { /* STCOL */
                for (uint32_t k = 0; k < take; ++k) {
                    if (vif->stream_pos < 4u) vif->col[vif->stream_pos++] = read_u32_le(words_le, i);
                    i++;
                }
            }

            vif->stream_rem_words -= take;
            if (vif->stream_rem_words == 0u) {
                if (vif->stream_mode == 3u) {
                    vif1_unpack(vif, vif->stream_code, vif->stream_buf, vif->stream_pos);
                }
                vif->stream_mode = 0u;
                vif->stream_pos  = 0u;
            }
            continue;
        }

        uint32_t code = read_u32_le(words_le, i++);
        bool     irq  = (code & 0x80000000u) != 0u;
        uint32_t cmd  = (code >> 24) & 0x7Fu;
        uint32_t num  = (code >> 16) & 0xFFu;
        uint32_t imm  = code & 0xFFFFu;

        if ((cmd & 0x60u) == 0x60u) {
            /* UNPACK */
            uint32_t need = vif1_unpack_expected_words(vif, code);
            if (need <= word_count - i) {
                uint32_t used = vif1_unpack(vif, code, words_le + i, word_count - i);
                i += used;
            } else {
                vif->stream_mode      = 3u;
                vif->stream_code      = code;
                vif->stream_rem_words = need;
                vif->stream_pos       = 0u;
            }
            if (irq) {
#if defined(__SPU__)
                spu_vif_raise_irq(vif->mark);
#else
                ps2cell_intc_raise(INTC_VIF1);
#endif
            }
            continue;
        }

        switch (cmd) {
            case 0x00u: /* NOP */
                break;
            case 0x01u: /* STCYCL */
                vif->cl = (uint8_t)(imm & 0xFFu);
                vif->wl = (uint8_t)((imm >> 8) & 0xFFu);
                break;
            case 0x02u: /* OFFSET */
                vif->offset = (uint16_t)(imm & 0x3FFu);
                vif->dbf    = 0u;
                vif->tops   = vif->base;
                break;
            case 0x03u: /* BASE */
                vif->base = (uint16_t)(imm & 0x3FFu);
                break;
            case 0x04u: /* ITOP */
                vif->itops = (uint16_t)(imm & 0x3FFu);
                break;
            case 0x05u: /* STMOD */
                vif->mode = (uint8_t)(imm & 3u);
                break;
            case 0x06u: /* MSKPATH3 */
                break;
            case 0x07u: /* MARK */
                vif->mark = imm;
                vif->mark_seen = 1;
#if defined(__SPU__)
                spu_vif_set_mark(imm);
#endif
                break;
            case 0x10u: /* FLUSHE */
            case 0x11u: /* FLUSH */
            case 0x13u: /* FLUSHA */
                /* State-register changes, TRXDIR, and frame flips flush the RSX batch;
                 * don't break multi-strip / multi-glyph batching on VIF sync barriers! */
                break;
            case 0x14u: /* MSCAL */
            case 0x15u: /* MSCALF */
                vif1_swap_buffers_and_run(vif, (uint16_t)(imm & 0x7FFu), false);
                break;
            case 0x17u: /* MSCNT */
                vif1_swap_buffers_and_run(vif, 0u, true);
                break;
            case 0x20u: /* STMASK */
                if (i < word_count) {
                    vif->mask = read_u32_le(words_le, i++);
                } else {
                    vif->stream_mode = 4u; vif->stream_rem_words = 1u; vif->stream_pos = 0u;
                }
                break;
            case 0x30u: /* STROW */
                if (word_count - i >= 4u) {
                    for (int k = 0; k < 4; ++k) vif->row[k] = read_u32_le(words_le, i++);
                } else {
                    vif->stream_mode = 5u; vif->stream_rem_words = 4u; vif->stream_pos = 0u;
                }
                break;
            case 0x31u: /* STCOL */
                if (word_count - i >= 4u) {
                    for (int k = 0; k < 4; ++k) vif->col[k] = read_u32_le(words_le, i++);
                } else {
                    vif->stream_mode = 6u; vif->stream_rem_words = 4u; vif->stream_pos = 0u;
                }
                break;
            case 0x4Au: { /* MPG (Upload VU1 microcode: num x 64-bit instructions) */
                uint32_t insns = (num == 0u) ? 256u : num;
                uint32_t words = insns * 2u;
                if (words <= word_count - i) {
                    if (vif->vu1) {
                        ps2_vu1_load_code(vif->vu1, imm & 0x7FFu, words_le + i, insns);
                    }
                    vif->mpg_insns += insns;
                    i += words;
                } else {
                    vif->stream_mode      = 2u;
                    vif->stream_code      = imm & 0x7FFu;
                    vif->stream_rem_words = words;
                    vif->stream_pos       = 0u;
                }
                break;
            }
            case 0x50u: /* DIRECT */
            case 0x51u: { /* DIRECTHL */
                uint32_t qwc = (imm == 0u) ? 65536u : imm;
                uint32_t words = qwc * 4u;
                if (words <= word_count - i) {
                    if (qwc > 0u) {
#if defined(__SPU__)
                        spu_vif_direct_gif(words_le + i, qwc);
#else
                        if (vif->gs) ps2_gs_feed_gif(vif->gs, words_le + i, qwc);
#endif
                    }
                    vif->direct_qwords += qwc;
                    i += words;
                } else {
                    vif->stream_mode      = 1u;
                    vif->stream_rem_words = words;
                    vif->stream_pos       = 0u;
                }
                break;
            }
            default:
                break;
        }
        if (irq) {
#if defined(__SPU__)
            spu_vif_raise_irq(vif->mark);
#else
#ifdef PS2CELL_GFX_TRACE
            static uint32_t vif_irq_log = 0;
            if (vif_irq_log < 15u) {
                vif_irq_log++;
                ps2cell_log("  [VIF1 IRQ #%u] code=0x%08x mark=0x%04x\n", vif_irq_log, code, vif->mark);
            }
#endif
            ps2cell_intc_raise(INTC_VIF1);
#endif
        }
    }
    return 0;
}

#if !defined(__SPU__)
/* ---------------- EE DMAC Source-Chain Walker ---------------- */

static int dmac_dispatch_payload(int channel, const void *data_le, uint32_t qwc) {
    if (!data_le || qwc == 0u) return 0;
    if (channel == SCE_DMA_VIF0) {
        ps2_vif1_t *vif0 = ps2cell_get_vif0();
        return vif0 ? ps2_vif1_feed(vif0, (const uint32_t *)data_le, qwc * 4u) : -1;
    } else if (channel == SCE_DMA_VIF1) {
        ps2_vif1_t *vif = ps2cell_get_vif1();
        return vif ? ps2_vif1_feed(vif, (const uint32_t *)data_le, qwc * 4u) : -1;
    } else if (channel == SCE_DMA_GIF) {
        ps2_gs_t *gs = ps2cell_get_gs();
        return gs ? ps2_gs_feed_gif(gs, data_le, qwc) : -1;
    }
    return 0;
}

static const void *resolve_dma_addr(uint32_t addr32) {
    /* First try EE virtual arena / Scratchpad; fallback to direct 32-bit PS3 LV2 EA. */
    void *p = ps2cell_ee_to_host(addr32);
    if (p) return p;
    if (addr32 != 0u) {
        return (const void *)(uintptr_t)addr32;
    }
    return NULL;
}

int ps2_dmac_send_normal(int channel, const void *data_ptr, uint32_t qwc) {
    return dmac_dispatch_payload(channel, data_ptr, qwc);
}

int ps2_dmac_send_chain(int channel, const void *tag_ptr, bool tte) {
    if (!tag_ptr) return -1;

    const uint8_t *cur = (const uint8_t *)tag_ptr;
    const uint8_t *call_stack[2] = { NULL, NULL };
    int asp = 0;

    for (uint32_t steps = 0; steps < 100000u; ++steps) {
        uint64_t tag_lo = ps2_rd_le64(cur);
        uint32_t qwc    = (uint32_t)(tag_lo & 0xFFFFu);
        uint32_t id     = (uint32_t)((tag_lo >> 28) & 7u);
        uint32_t addr32 = (uint32_t)((tag_lo >> 32) & 0x7FFFFFFFu);

        /* TTE (Tag Transfer Enable): transfer upper 64 bits of DMAtag as 2 VIF words! */
        if (tte && (channel == SCE_DMA_VIF0 || channel == SCE_DMA_VIF1)) {
            ps2_vif1_t *vif = (channel == SCE_DMA_VIF0) ? ps2cell_get_vif0() : ps2cell_get_vif1();
            if (vif) {
                ps2_vif1_feed(vif, (const uint32_t *)(cur + 8), 2u);
            }
        }

        const uint8_t *inline_data = cur + 16;
        const uint8_t *next_seq    = cur + 16 + (size_t)qwc * 16u;

        switch (id) {
            case 0: /* REFE: transfer QWC from ADDR, then end */
                dmac_dispatch_payload(channel, resolve_dma_addr(addr32), qwc);
                return 0;
            case 1: /* CNT: transfer QWC following tag, next tag after data */
                dmac_dispatch_payload(channel, inline_data, qwc);
                cur = next_seq;
                break;
            case 2: /* NEXT: transfer QWC following tag, next tag at ADDR */
                dmac_dispatch_payload(channel, inline_data, qwc);
                cur = (const uint8_t *)resolve_dma_addr(addr32);
                if (!cur) return 0;
                break;
            case 3: /* REF: transfer QWC from ADDR, next tag follows tag */
            case 4: /* REFS */
                dmac_dispatch_payload(channel, resolve_dma_addr(addr32), qwc);
                cur = cur + 16;
                break;
            case 5: /* CALL: transfer QWC following tag, push next_seq, jump to ADDR */
                dmac_dispatch_payload(channel, inline_data, qwc);
                if (asp < 2) call_stack[asp++] = next_seq;
                cur = (const uint8_t *)resolve_dma_addr(addr32);
                if (!cur) return 0;
                break;
            case 6: /* RET: transfer QWC following tag, pop stack (or end if empty) */
                dmac_dispatch_payload(channel, inline_data, qwc);
                if (asp > 0) {
                    cur = call_stack[--asp];
                } else {
                    return 0;
                }
                break;
            case 7: /* END: transfer QWC following tag, then terminate */
                dmac_dispatch_payload(channel, inline_data, qwc);
                return 0;
        }
    }
    return -1;
}

/* ---------------- Tier 1 SCE libdma API ---------------- */

static sceDmaChan g_dma_chans[10];
static sceDmaEnv  g_dma_env;

int sceDmaReset(int mode) {
    (void)mode;
    memset(g_dma_chans, 0, sizeof(g_dma_chans));
    for (uint32_t i = 0; i < 10u; ++i) {
        g_dma_chans[i].channel_id = i;
    }
    return 0;
}

sceDmaEnv *sceDmaGetEnv(sceDmaEnv *env) {
    if (env) *env = g_dma_env;
    return env;
}

int sceDmaPutEnv(sceDmaEnv *env) {
    if (env) g_dma_env = *env;
    return 0;
}

sceDmaChan *sceDmaGetChan(int id) {
    if (id < 0 || id >= 10) return NULL;
    g_dma_chans[id].channel_id = (uint32_t)id;
    return &g_dma_chans[id];
}

void sceDmaSend(sceDmaChan *d, void *tag) {
    if (!d || !tag) return;
    ps2_dmac_send_chain((int)d->channel_id, tag, d->chcr.TTE != 0);
}

void sceDmaSendN(sceDmaChan *d, void *addr, int size) {
    if (!d || !addr || size <= 0) return;
    ps2_dmac_send_normal((int)d->channel_id, addr, (uint32_t)size);
}

int sceDmaSync(sceDmaChan *d, int mode, int timeout) {
    (void)d; (void)mode; (void)timeout;
    return 0;
}
#endif /* !defined(__SPU__) */
