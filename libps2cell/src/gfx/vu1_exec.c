/* Clean-Room Pre-Decoded High-Speed PS2 VU1 Binary Microcode Executor.
 * Authored strictly from public PlayStation 2 VU User's Manual specifications.
 *
 * Key Cell-PPU & SPE performance architecture (100% game-agnostic in libps2cell):
 *   1. Pre-decodes 64-bit VU1 dual-instructions into 16-byte ps2_vu1_dec_t entries
 *      on MPG / MMIO upload (32 KB total fits in Cell PPU L1 D-cache; zero bitfield
 *      extraction in the hot loop).
 *   2. Register-caches ACC (4 scalar FPRs), Q pipeline, I-register, and lazy MAC
 *      flags across the entire ps2_vu1_run() execution — zero stack LHS stalls and
 *      zero redundant float flag comparisons on 99%+ of VU1 instructions.
 *   3. Exact PS2 VU1 hardware semantics: simultaneous dual-issue read-before-write,
 *      1-slot branch & E-bit delay slots, 6-cycle DIV/SQRT and 12-cycle RSQRT Q
 *      latency with pre-upper WAITQ commit, all 13 EFU (P-register) ops, CLIP/MAC/
 *      STATUS flags, 23-bit R-register LFSR, and XGKICK -> GIF dispatch. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"

#include <math.h>
#include <string.h>
#if !defined(__SPU__)
#include <stdio.h>
#endif
#if defined(__ALTIVEC__) && !defined(__SPU__)
#include <altivec.h>
#undef vector
#undef pixel
#undef bool
#define bool _Bool
#endif
#if !defined(PS2CELL_PS3) && !defined(__SPU__)
#include <stdlib.h>
#endif
#if !defined(__powerpc__) && !defined(__powerpc64__) && !defined(__SPU__)
#include <fenv.h>
#endif

/* PS2 VU0/VU1 hardware performs all FMAC arithmetic in Round-Toward-Zero (RTZ).
 * Standard PS2 VU trig microprograms (e.g. magic-bias +/- 12582912.0f range reduction)
 * depend on RTZ truncation; under IEEE round-to-nearest-even, angles past 0.5 cycles
 * round to the wrong integer and corrupt rotation matrices by up to 21%! */
#if defined(__powerpc__) || defined(__powerpc64__)
typedef double vu_rtz_state_t;
static inline vu_rtz_state_t vu_rtz_enter(void) {
    double saved;
    __asm__ volatile("mffs %0\n\tmtfsfi 7, 1" : "=f"(saved) :: "memory");
    return saved;
}
static inline void vu_rtz_leave(vu_rtz_state_t saved) {
    __asm__ volatile("mtfsf 1, %0" :: "f"(saved) : "memory");
}
#elif !defined(__SPU__)
typedef int vu_rtz_state_t;
static inline vu_rtz_state_t vu_rtz_enter(void) {
    int saved = fegetround();
    fesetround(FE_TOWARDZERO);
    return saved;
}
static inline void vu_rtz_leave(vu_rtz_state_t saved) {
    fesetround(saved);
}
#else
typedef int vu_rtz_state_t;
static inline vu_rtz_state_t vu_rtz_enter(void) { return 0; }
static inline void vu_rtz_leave(vu_rtz_state_t saved) { (void)saved; }
#endif

/* ---------------- Pre-Decoded Opcode Enums ---------------- */

enum {
    VU_FLG_I         = 1u << 0,
    VU_FLG_E         = 1u << 1,
    VU_FLG_WAITQ_PRE = 1u << 2,
    VU_FLG_UP_MAC    = 1u << 3,
    VU_FLG_UP_VF     = 1u << 4,
    VU_FLG_UP_INT    = 1u << 5,
    VU_FLG_UP_ACC    = 1u << 6
};

enum {
    UP_NOP = 0,
    UP_ADDbc, UP_SUBbc, UP_MADDbc, UP_MSUBbc,
    UP_MAXbc, UP_MINIbc, UP_MULbc,
    UP_MULq, UP_MAXi, UP_MULi, UP_MINIi,
    UP_ADDq, UP_MADDq, UP_ADDi, UP_MADDi,
    UP_SUBq, UP_MSUBq, UP_SUBi, UP_MSUBi,
    UP_ADD, UP_MADD, UP_MUL, UP_MAX, UP_SUB, UP_MSUB, UP_OPMSUB, UP_MINI,
    UP_ADDAbc, UP_SUBAbc, UP_MADDAbc, UP_MSUBAbc, UP_MULAbc,
    UP_ITOF, UP_FTOI, UP_ABS, UP_CLIP,
    UP_MULAq, UP_MULAi, UP_ADDAq, UP_MADDAq, UP_ADDAi, UP_MADDAi,
    UP_SUBAq, UP_MSUBAq, UP_SUBAi, UP_MSUBAi,
    UP_ADDA, UP_MADDA, UP_MULA, UP_SUBA, UP_MSUBA, UP_OPMULA
};

enum {
    LO_NOP = 0,
    LO_LQ, LO_SQ, LO_ILW, LO_ISW,
    LO_LQI, LO_SQI, LO_LQD, LO_SQD,
    LO_ILWR, LO_ISWR, LO_MOVE, LO_MR32,
    LO_IADD, LO_ISUB, LO_IADDI, LO_IAND, LO_IOR, LO_IADDIU, LO_ISUBIU,
    LO_DIV, LO_SQRT, LO_RSQRT, LO_WAITQ,
    LO_MTIR, LO_MFIR,
    LO_RNEXT, LO_RGET, LO_RINIT, LO_RXOR,
    LO_MFP, LO_XTOP, LO_XITOP, LO_XGKICK, LO_WAITP,
    LO_ESADD, LO_ERSADD, LO_ELENG, LO_ERLENG,
    LO_EATANxy, LO_EATANxz, LO_ESUM, LO_ERCPR,
    LO_ESQRT, LO_ERSQRT, LO_ESIN, LO_EATAN, LO_EEXP,
    LO_FCEQ, LO_FCSET, LO_FCAND, LO_FCOR, LO_FCGET,
    LO_FSEQ, LO_FSSET, LO_FSAND, LO_FSOR,
    LO_FMEQ, LO_FMAND,
    LO_B, LO_BAL, LO_JR, LO_JALR,
    LO_IBEQ, LO_IBNE, LO_IBLTZ, LO_IBGTZ, LO_IBLEZ, LO_IBGEZ
};

/* ---------------- Numeric & Flag Helpers ---------------- */

static inline float vu_u32_to_f32(uint32_t u) {
    union { uint32_t u; float f; } c;
    c.u = u;
    return c.f;
}

static inline int32_t vu_ftoi(float v, float scale) {
    float s = v * scale;
    if (s >= 2147483647.0f) return 0x7FFFFFFF;
    if (s <= -2147483648.0f) return (int32_t)0x80000000;
    return (int32_t)s;
}

static inline int16_t sign_ext_11(uint32_t v) {
    v &= 0x7FFu;
    return (v & 0x400u) ? (int16_t)(v | 0xF800u) : (int16_t)v;
}

static inline int16_t sign_ext_5(uint32_t v) {
    v &= 0x1Fu;
    return (v & 0x10u) ? (int16_t)(v | 0xFFE0u) : (int16_t)v;
}

static inline void vu_materialize_mac(ps2_vu1_t *vu, uint8_t mask,
                                      float r0, float r1, float r2, float r3) {
    uint32_t z = (((r0 == 0.0f) ? 8u : 0u) |
                  ((r1 == 0.0f) ? 4u : 0u) |
                  ((r2 == 0.0f) ? 2u : 0u) |
                  ((r3 == 0.0f) ? 1u : 0u)) & mask;
    uint32_t s = (((r0 <  0.0f) ? 8u : 0u) |
                  ((r1 <  0.0f) ? 4u : 0u) |
                  ((r2 <  0.0f) ? 2u : 0u) |
                  ((r3 <  0.0f) ? 1u : 0u)) & mask;
    vu->mac_flags = (uint16_t)(z | (s << 4));
    if (z) vu->status_flags |= 0x0041u;
    if (s) vu->status_flags |= 0x0082u;
}

static inline void vu_r_next(ps2_vu1_t *vu) {
    uint32_t x = (vu->r_reg >> 4) & 1u;
    uint32_t y = (vu->r_reg >> 22) & 1u;
    vu->r_reg = 0x3F800000u | (((vu->r_reg << 1) ^ (x ^ y)) & 0x007FFFFFu);
}

/* ---------------- Pre-Decoder (Runs Once on MPG Upload) ---------------- */

static void vu_decode_one(ps2_vu1_t *vu, uint32_t idx) {
#if defined(PS2_VU1_SPU_AOT_ONLY)
    (void)vu; (void)idx;
#else
    uint64_t insn = vu->code[idx];
    uint32_t lo   = (uint32_t)(insn & 0xFFFFFFFFu);
    uint32_t up   = (uint32_t)(insn >> 32);
    ps2_vu1_dec_t *d = &vu->dec[idx];
    memset(d, 0, sizeof(*d));

    uint8_t flags = 0u;
    if ((up >> 31) & 1u) flags |= VU_FLG_I;
    if (((up >> 30) & 1u) || ((up >> 27) & 1u)) flags |= VU_FLG_E;

    /* Decode Upper slot */
    if ((up & 0x07FFFFFFu) != 0x000002FFu) {
        uint8_t dest = (uint8_t)((up >> 21) & 0xFu);
        uint8_t ft   = (uint8_t)((up >> 16) & 0x1Fu);
        uint8_t fs   = (uint8_t)((up >> 11) & 0x1Fu);
        uint8_t fd   = (uint8_t)((up >> 6)  & 0x1Fu);
        uint8_t op   = (uint8_t)(up & 0x3Fu);
        uint8_t bc   = op & 3u;

        d->up_dest = dest;
        d->up_fs   = fs;
        d->up_ft   = ft;
        d->up_fd   = fd;
        d->up_bc   = bc;

        if (op >= 0x3Cu) {
            uint8_t hi_grp = (uint8_t)((up >> 6) & 0x1Fu);
            switch (hi_grp) {
                case 0x00u: d->up_op = UP_ADDAbc;  flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; break;
                case 0x01u: d->up_op = UP_SUBAbc;  flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; break;
                case 0x02u: d->up_op = UP_MADDAbc; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; break;
                case 0x03u: d->up_op = UP_MSUBAbc; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; break;
                case 0x04u: d->up_op = UP_ITOF; d->up_fd = ft; flags |= VU_FLG_UP_VF; break;
                case 0x05u: d->up_op = UP_FTOI; d->up_fd = ft; flags |= VU_FLG_UP_VF | VU_FLG_UP_INT; break;
                case 0x06u: d->up_op = UP_MULAbc;  flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; break;
                case 0x07u:
                    if (bc == 0u)      { d->up_op = UP_MULAq; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    else if (bc == 1u) { d->up_op = UP_ABS; d->up_fd = ft; flags |= VU_FLG_UP_VF; }
                    else if (bc == 2u) { d->up_op = UP_MULAi; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    else               { d->up_op = UP_CLIP; }
                    break;
                case 0x08u:
                    if (bc == 0u)      d->up_op = UP_ADDAq;
                    else if (bc == 1u) d->up_op = UP_MADDAq;
                    else if (bc == 2u) d->up_op = UP_ADDAi;
                    else               d->up_op = UP_MADDAi;
                    flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC;
                    break;
                case 0x09u:
                    if (bc == 0u)      d->up_op = UP_SUBAq;
                    else if (bc == 1u) d->up_op = UP_MSUBAq;
                    else if (bc == 2u) d->up_op = UP_SUBAi;
                    else               d->up_op = UP_MSUBAi;
                    flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC;
                    break;
                case 0x0Au:
                    if (bc == 0u)      { d->up_op = UP_ADDA;  flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    else if (bc == 1u) { d->up_op = UP_MADDA; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    else if (bc == 2u) { d->up_op = UP_MULA;  flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    break;
                case 0x0Bu:
                    if (bc == 0u)      { d->up_op = UP_SUBA;  flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    else if (bc == 1u) { d->up_op = UP_MSUBA; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    else if (bc == 2u) { d->up_op = UP_OPMULA; d->up_dest = 0xEu; flags |= VU_FLG_UP_ACC | VU_FLG_UP_MAC; }
                    break;
                default: break;
            }
        } else if (op <= 0x1Bu) {
            static const uint8_t k_grp[7] = {
                UP_ADDbc, UP_SUBbc, UP_MADDbc, UP_MSUBbc, UP_MAXbc, UP_MINIbc, UP_MULbc
            };
            uint8_t g = op >> 2;
            d->up_op = k_grp[g];
            flags |= VU_FLG_UP_VF;
            if (g != 4u && g != 5u) flags |= VU_FLG_UP_MAC;
        } else {
            switch (op) {
                case 0x1Cu: d->up_op = UP_MULq;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x1Du: d->up_op = UP_MAXi;   flags |= VU_FLG_UP_VF; break;
                case 0x1Eu: d->up_op = UP_MULi;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x1Fu: d->up_op = UP_MINIi;  flags |= VU_FLG_UP_VF; break;
                case 0x20u: d->up_op = UP_ADDq;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x21u: d->up_op = UP_MADDq;  flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x22u: d->up_op = UP_ADDi;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x23u: d->up_op = UP_MADDi;  flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x24u: d->up_op = UP_SUBq;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x25u: d->up_op = UP_MSUBq;  flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x26u: d->up_op = UP_SUBi;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x27u: d->up_op = UP_MSUBi;  flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x28u: d->up_op = UP_ADD;    flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x29u: d->up_op = UP_MADD;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x2Au: d->up_op = UP_MUL;    flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x2Bu: d->up_op = UP_MAX;    flags |= VU_FLG_UP_VF; break;
                case 0x2Cu: d->up_op = UP_SUB;    flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x2Du: d->up_op = UP_MSUB;   flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x2Eu: d->up_op = UP_OPMSUB; d->up_dest = 0xEu; flags |= VU_FLG_UP_VF | VU_FLG_UP_MAC; break;
                case 0x2Fu: d->up_op = UP_MINI;   flags |= VU_FLG_UP_VF; break;
                default: break;
            }
        }
    }

    /* Decode Lower slot (or raw 32-bit LOI immediate when I-bit is set) */
    if (flags & VU_FLG_I) {
        d->lo_imm = (int32_t)lo;
    } else if (lo != 0x8000033Cu) {
        uint8_t top_op = (uint8_t)((lo >> 25) & 0x7Fu);
        uint8_t dest   = (uint8_t)((lo >> 21) & 0xFu);
        uint8_t ft     = (uint8_t)((lo >> 16) & 0x1Fu);
        uint8_t fs     = (uint8_t)((lo >> 11) & 0x1Fu);
        uint8_t fd     = (uint8_t)((lo >> 6)  & 0x1Fu);

        d->lo_dest = dest;
        d->lo_fs   = fs;
        d->lo_ft   = ft;
        d->lo_id   = fd & 0xFu;

        if (top_op == 0x40u) {
            uint8_t fn = (uint8_t)(lo & 0x3Fu);
            if (fn >= 0x3Cu) {
                uint8_t sub = (uint8_t)(((lo >> 6) & 0x1Fu) | ((fn & 3u) << 5));
                switch (sub) {
                    case 0x0Cu: d->lo_op = LO_MOVE; break;
                    case 0x2Cu: d->lo_op = LO_MR32; break;
                    case 0x0Du: d->lo_op = LO_LQI;  break;
                    case 0x2Du: d->lo_op = LO_SQI;  break;
                    case 0x4Du: d->lo_op = LO_LQD;  break;
                    case 0x6Du: d->lo_op = LO_SQD;  break;
                    case 0x0Eu: d->lo_op = LO_DIV;   break;
                    case 0x2Eu: d->lo_op = LO_SQRT;  break;
                    case 0x4Eu: d->lo_op = LO_RSQRT; break;
                    case 0x6Eu: d->lo_op = LO_WAITQ; flags |= VU_FLG_WAITQ_PRE; break;
                    case 0x0Fu: d->lo_op = LO_MTIR;  break;
                    case 0x2Fu: d->lo_op = LO_MFIR;  break;
                    case 0x4Fu: d->lo_op = LO_ILWR;  break;
                    case 0x6Fu: d->lo_op = LO_ISWR;  break;
                    case 0x10u: d->lo_op = LO_RNEXT; break;
                    case 0x30u: d->lo_op = LO_RGET;  break;
                    case 0x50u: d->lo_op = LO_RINIT; break;
                    case 0x70u: d->lo_op = LO_RXOR;  break;
                    case 0x19u: d->lo_op = LO_MFP;   break;
                    case 0x1Au: d->lo_op = LO_XTOP;  break;
                    case 0x3Au: d->lo_op = LO_XITOP; break;
                    case 0x1Bu: d->lo_op = LO_XGKICK; break;
                    case 0x1Cu: d->lo_op = LO_ESADD;  break;
                    case 0x3Cu: d->lo_op = LO_ERSADD; break;
                    case 0x5Cu: d->lo_op = LO_ELENG;  break;
                    case 0x7Cu: d->lo_op = LO_ERLENG; break;
                    case 0x1Du: d->lo_op = LO_EATANxy; break;
                    case 0x3Du: d->lo_op = LO_EATANxz; break;
                    case 0x5Du: d->lo_op = LO_ESUM;   break;
                    case 0x7Du: d->lo_op = LO_ERCPR;  break;
                    case 0x1Eu: d->lo_op = LO_ESQRT;  break;
                    case 0x3Eu: d->lo_op = LO_ERSQRT; break;
                    case 0x5Eu: d->lo_op = LO_ESIN;   break;
                    case 0x7Eu: d->lo_op = LO_WAITP;  break;
                    case 0x1Fu: d->lo_op = LO_EATAN;  break;
                    case 0x3Fu: d->lo_op = LO_EEXP;   break;
                    default: break;
                }
            } else {
                switch (fn) {
                    case 0x30u: d->lo_op = LO_IADD;  break;
                    case 0x31u: d->lo_op = LO_ISUB;  break;
                    case 0x32u: d->lo_op = LO_IADDI; d->lo_imm = (int32_t)sign_ext_5(fd); break;
                    case 0x34u: d->lo_op = LO_IAND;  break;
                    case 0x35u: d->lo_op = LO_IOR;   break;
                    default: break;
                }
            }
        } else {
            int32_t  imm11 = (int32_t)sign_ext_11(lo);
            int32_t  imm15 = (int32_t)((lo & 0x7FFu) | (((lo >> 21) & 0xFu) << 11));
            int32_t  imm24 = (int32_t)(lo & 0x00FFFFFFu);
            switch (top_op) {
                case 0x00u: d->lo_op = LO_LQ;     d->lo_imm = imm11; break;
                case 0x01u: d->lo_op = LO_SQ;     d->lo_imm = imm11; break;
                case 0x04u: d->lo_op = LO_ILW;    d->lo_imm = imm11; break;
                case 0x05u: d->lo_op = LO_ISW;    d->lo_imm = imm11; break;
                case 0x08u: d->lo_op = LO_IADDIU; d->lo_imm = imm15; break;
                case 0x09u: d->lo_op = LO_ISUBIU; d->lo_imm = imm15; break;
                case 0x10u: d->lo_op = LO_FCEQ;   d->lo_imm = imm24; break;
                case 0x11u: d->lo_op = LO_FCSET;  d->lo_imm = imm24; break;
                case 0x12u: d->lo_op = LO_FCAND;  d->lo_imm = imm24; break;
                case 0x13u: d->lo_op = LO_FCOR;   d->lo_imm = imm24; break;
                case 0x14u: d->lo_op = LO_FSEQ;   d->lo_imm = imm15; vu->has_fs_read = 1u; break;
                case 0x15u: d->lo_op = LO_FSSET;  d->lo_imm = imm15; break;
                case 0x16u: d->lo_op = LO_FSAND;  d->lo_imm = imm15; vu->has_fs_read = 1u; break;
                case 0x17u: d->lo_op = LO_FSOR;   d->lo_imm = imm15; vu->has_fs_read = 1u; break;
                case 0x18u: d->lo_op = LO_FMEQ;   break;
                case 0x1Au: d->lo_op = LO_FMAND;  break;
                case 0x1Cu: d->lo_op = LO_FCGET;  break;
                case 0x20u: d->lo_op = LO_B;      d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x21u: d->lo_op = LO_BAL;    d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x24u: d->lo_op = LO_JR;     break;
                case 0x25u: d->lo_op = LO_JALR;   break;
                case 0x28u: d->lo_op = LO_IBEQ;   d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x29u: d->lo_op = LO_IBNE;   d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x2Cu: d->lo_op = LO_IBLTZ;  d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x2Du: d->lo_op = LO_IBGTZ;  d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x2Eu: d->lo_op = LO_IBLEZ;  d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                case 0x2Fu: d->lo_op = LO_IBGEZ;  d->lo_imm = (int32_t)((idx + 1u + (uint32_t)imm11) & 0x7FFu); break;
                default: break;
            }
        }
    }
    d->flags = flags;
#endif
}

/* ---------------- Generic AOT VU1 Microprogram Registry ---------------- */

#define PS2_VU1_MAX_AOT 16u

typedef struct ps2_vu1_aot_entry {
    uint64_t       hash;
    ps2_vu1_aot_fn fn;
} ps2_vu1_aot_entry_t;

static ps2_vu1_aot_entry_t g_vu1_aot_table[PS2_VU1_MAX_AOT];
static uint32_t            g_vu1_aot_count = 0u;

uint64_t ps2_vu1_hash_code(const uint64_t code[PS2_VU1_CODE_INSNS]) {
    uint64_t h = 0xCBF29CE484222325ULL;
    if (!code) return h;
    for (uint32_t i = 0; i < PS2_VU1_CODE_INSNS; ++i) {
        uint64_t v = code[i];
        h ^= v;
        h *= 0x100000001B3ULL;
    }
    return h;
}

int ps2_vu1_register_aot(uint64_t code_hash, ps2_vu1_aot_fn fn) {
    if (!fn || code_hash == 0ULL) return -1;
    for (uint32_t i = 0; i < g_vu1_aot_count; ++i) {
        if (g_vu1_aot_table[i].hash == code_hash) {
            g_vu1_aot_table[i].fn = fn;
            return 0;
        }
    }
    if (g_vu1_aot_count >= PS2_VU1_MAX_AOT) return -1;
    g_vu1_aot_table[g_vu1_aot_count].hash = code_hash;
    g_vu1_aot_table[g_vu1_aot_count].fn   = fn;
    g_vu1_aot_count++;
    return 0;
}

static ps2_vu1_aot_fn vu1_lookup_aot(uint64_t code_hash) {
    for (uint32_t i = 0; i < g_vu1_aot_count; ++i) {
        if (g_vu1_aot_table[i].hash == code_hash) {
            return g_vu1_aot_table[i].fn;
        }
    }
    return NULL;
}

/* ---------------- Public Init & Code Upload ---------------- */

void ps2_vu1_init(ps2_vu1_t *vu, ps2_xgkick_fn xgkick_cb, void *user) {
    memset(vu, 0, sizeof(*vu));
    vu->vf[0].f[0] = 0.0f;
    vu->vf[0].f[1] = 0.0f;
    vu->vf[0].f[2] = 0.0f;
    vu->vf[0].f[3] = 1.0f;
    vu->q = 1.0f;
    vu->q_pending = 1.0f;
    vu->q_delay = 0u;
    vu->r_reg = 0x3F800000u;
    vu->xgkick_cb = xgkick_cb;
    vu->xgkick_user = user;
}

void ps2_vu1_load_code(ps2_vu1_t *vu, uint32_t addr_insns, const void *le_bytes, uint32_t insn_count) {
    if (!vu || !le_bytes) return;
    const uint8_t *p = (const uint8_t *)le_bytes;
    for (uint32_t i = 0; i < insn_count; ++i) {
        uint32_t idx = (addr_insns + i) & (PS2_VU1_CODE_INSNS - 1u);
        uint32_t lo = ps2_rd_le32(p + i * 8u + 0u);
        uint32_t hi = ps2_rd_le32(p + i * 8u + 4u);
        vu->code[idx] = ((uint64_t)hi << 32) | (uint64_t)lo;
        vu_decode_one(vu, idx);
    }
    vu->aot_checked = 0u;
    vu->aot_fn      = NULL;
}

/* ---------------- Main High-Speed VU1 Dual-Issue Run Loop ---------------- */

#if !defined(__SPU__)
typedef struct {
    uint16_t pc;
    uint32_t calls;
    uint64_t insns;
    uint64_t us;
} vu1_pc_prof_t;
static vu1_pc_prof_t g_vu1_pc_prof[16];
static uint32_t      g_vu1_pc_prof_cnt = 0u;

void ps2_vu1_prof_dump_and_reset(uint32_t frame_num, int do_print) {
    if (do_print && g_vu1_pc_prof_cnt > 0u) {
        char buf[384];
        int pos = 0;
        pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos, "  [VU1 PC PROF #%u]", frame_num);
        for (uint32_t i = 0; i < g_vu1_pc_prof_cnt && pos < (int)sizeof(buf) - 48; ++i) {
            const vu1_pc_prof_t *p = &g_vu1_pc_prof[i];
            uint32_t ms_x10 = (uint32_t)((p->us * 10ULL) / (60ULL * 1000ULL));
            if (ms_x10 == 0u) continue;
            pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos, " 0x%03x:%u.%ums(%uc/%lluk)",
                            (unsigned)p->pc, ms_x10 / 10u, ms_x10 % 10u,
                            (unsigned)(p->calls / 60u), (unsigned long long)(p->insns / 60000ULL));
        }
        ps2cell_log("%s\n", buf);
    }
    g_vu1_pc_prof_cnt = 0u;
}
#endif

int ps2_vu1_run(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles) {
    if (!vu) return -1;

    if (vu->code_dirty) {
        vu->has_fs_read = 0u;
        for (uint32_t k = 0; k < PS2_VU1_CODE_INSNS; ++k) {
            vu_decode_one(vu, k);
        }
        vu->code_dirty  = 0u;
        vu->aot_checked = 0u;
        vu->aot_fn      = NULL;
    }

    if (!vu->aot_checked && g_vu1_aot_count > 0u) {
        vu->code_hash   = ps2_vu1_hash_code(vu->code);
        vu->aot_fn      = vu1_lookup_aot(vu->code_hash);
#if !defined(PS2CELL_PS3) && !defined(__SPU__)
        if (getenv("PS2CELL_NO_VU1_AOT")) vu->aot_fn = NULL;
#endif
        vu->aot_checked = 1u;
#if !defined(__SPU__)
        static uint64_t s_logged_hashes[16];
        static uint32_t s_logged_cnt = 0u;
        int seen = 0;
        for (uint32_t i = 0; i < s_logged_cnt; ++i) {
            if (s_logged_hashes[i] == vu->code_hash) { seen = 1; break; }
        }
        if (!seen && s_logged_cnt < 16u) {
            s_logged_hashes[s_logged_cnt++] = vu->code_hash;
            ps2cell_log("ps2_vu1: active microcode hash=0x%016llx -> %s (start_pc=0x%03x)\n",
                        (unsigned long long)vu->code_hash,
                        vu->aot_fn ? "AOT-VMX128" : "INTERP-FALLBACK",
                        (unsigned)start_pc);
        }
#endif
    }

    if (vu->aot_fn) {
#if !defined(__SPU__)
        uint64_t t0 = ps2cell_time_us();
        uint64_t i0 = vu->insns_executed;
        int r = vu->aot_fn(vu, start_pc, max_cycles);
        uint64_t dt = ps2cell_time_us() - t0;
        uint64_t di = vu->insns_executed - i0;
        uint16_t spc = start_pc & 0x7FFu;
        uint32_t idx = 0u;
        while (idx < g_vu1_pc_prof_cnt && g_vu1_pc_prof[idx].pc != spc) idx++;
        if (idx == g_vu1_pc_prof_cnt && g_vu1_pc_prof_cnt < 16u) {
            g_vu1_pc_prof[idx].pc = spc;
            g_vu1_pc_prof[idx].calls = 0u;
            g_vu1_pc_prof[idx].insns = 0ULL;
            g_vu1_pc_prof[idx].us = 0ULL;
            g_vu1_pc_prof_cnt++;
        }
        if (idx < g_vu1_pc_prof_cnt) {
            g_vu1_pc_prof[idx].calls++;
            g_vu1_pc_prof[idx].insns += di;
            g_vu1_pc_prof[idx].us += dt;
        }
        return r;
#else
        return vu->aot_fn(vu, start_pc, max_cycles);
#endif
    }
    return ps2_vu1_run_interp(vu, start_pc, max_cycles);
}

#if !defined(__SPU__) && !defined(PS2_VU1_SPU_AOT_ONLY)
/* Clean-room, game-agnostic VU0 microprogram fast-path analyzer & VMX128 executor.
 * Detects straight-line 1..4-row MULAbc/MADDAbc/MADDbc matrix/vector transforms on any
 * VF registers and executes them directly on the caller's ctx->vf[] using Cell Altivec
 * VMX128 (zero 1 KB register copy, zero interpreter overhead). For all other VU0 micro-
 * programs (e.g. RTZ trig routines), computes the exact bitmask of touched VF registers
 * so the caller only syncs live registers instead of all 32x16 = 512 bytes each way. */
typedef struct {
    ps2_vu1_t *vu;
    uint64_t   code_hash;
    uint16_t   start_pc;
    uint8_t    valid;
    uint8_t    kind;     /* 0 = masked interp fallback, 1 = direct VMX128 mat(N x 4) */
    uint8_t    num_rows; /* 1..4 */
    uint8_t    row_dst[4];
    uint8_t    row_a[4];
    uint8_t    mat_b[4];
    uint32_t   vf_rd_mask;
    uint32_t   vf_wr_mask;
    uint32_t   insn_count;
} vu0_fast_entry_t;

#define VU0_FAST_CACHE_SZ 16u
static vu0_fast_entry_t g_vu0_fast_cache[VU0_FAST_CACHE_SZ];
static uint32_t         g_vu0_fast_next = 0u;

static void vu0_analyze_entry(ps2_vu1_t *vu0, uint16_t start_pc, vu0_fast_entry_t *e) {
    memset(e, 0, sizeof(*e));
    e->vu        = vu0;
    e->code_hash = vu0->code_hash;
    e->start_pc  = start_pc;
    e->valid     = 1u;
    e->kind      = 0u;
    e->vf_rd_mask = 0xFFFFFFFFu;
    e->vf_wr_mask = 0xFFFFFFFEu;

    /* Scan straight-line sequence [start_pc .. E-bit + 1 delay slot] (max 64 insns) */
    ps2_vu1_dec_t seq[64];
    uint32_t seq_n = 0u;
    uint32_t raw_n = 0u;
    int saw_end = 0;
    int has_branch_or_complex = 0;
    uint32_t rd_m = 0u, wr_m = 0u;

    for (uint32_t step = 0u; step < 64u; ++step) {
        uint16_t pc = (uint16_t)((start_pc + step) & 0x1FFu);
        const ps2_vu1_dec_t *d = &vu0->dec[pc];
        raw_n++;

        /* Track VF read/write masks conservatively for straight-line code */
        if (d->up_op != UP_NOP) {
            rd_m |= (1u << d->up_fs) | (1u << d->up_ft);
            if (d->flags & VU_FLG_UP_VF) {
                wr_m |= (1u << d->up_fd);
            }
        }
        if (d->lo_op != LO_NOP) {
            if (d->lo_op >= LO_B && d->lo_op <= LO_IBGEZ) {
                has_branch_or_complex = 1;
            } else {
                rd_m |= (1u << d->lo_fs) | (1u << d->lo_ft);
                wr_m |= (1u << d->lo_fs) | (1u << d->lo_ft);
            }
            has_branch_or_complex = 1;
        }
        if (d->flags & VU_FLG_I) {
            has_branch_or_complex = 1;
        }
        if (d->up_op != UP_NOP && seq_n < 64u) {
            seq[seq_n++] = *d;
        }
        if (saw_end) {
            break;
        }
        if (d->flags & VU_FLG_E) {
            saw_end = 1;
        }
    }

    e->insn_count = raw_n;
    if (saw_end && !has_branch_or_complex) {
        e->vf_rd_mask = rd_m | 1u;          /* Always include VF00 */
        e->vf_wr_mask = wr_m & 0xFFFFFFFEu; /* Never overwrite VF00 */
    }

    /* Check for pure straight-line 1..4-row matrix/vector multiply:
     * Each row is 4 full-xyzw ops: MULAx(b0, a_r) + MADDy(b1, a_r) + MADDz(b2, a_r) + MADDw(b3, a_r) -> d_r */
    if (!saw_end || has_branch_or_complex || seq_n == 0u || (seq_n & 3u) != 0u || seq_n > 16u) {
        return;
    }
    uint32_t nrows = seq_n >> 2;
    uint8_t b0 = seq[0].up_fs, b1 = seq[1].up_fs, b2 = seq[2].up_fs, b3 = seq[3].up_fs;
    uint8_t r_a[4] = {0}, r_d[4] = {0};

    for (uint32_t r = 0u; r < nrows; ++r) {
        const ps2_vu1_dec_t *o0 = &seq[r * 4u + 0u];
        const ps2_vu1_dec_t *o1 = &seq[r * 4u + 1u];
        const ps2_vu1_dec_t *o2 = &seq[r * 4u + 2u];
        const ps2_vu1_dec_t *o3 = &seq[r * 4u + 3u];
        if (o0->up_op != UP_MULAbc  || o0->up_dest != 0xFu || o0->up_bc != 0u || o0->up_fs != b0) return;
        if (o1->up_op != UP_MADDAbc || o1->up_dest != 0xFu || o1->up_bc != 1u || o1->up_fs != b1) return;
        if (o2->up_op != UP_MADDAbc || o2->up_dest != 0xFu || o2->up_bc != 2u || o2->up_fs != b2) return;
        if (o3->up_op != UP_MADDbc  || o3->up_dest != 0xFu || o3->up_bc != 3u || o3->up_fs != b3) return;
        uint8_t a = o0->up_ft;
        if (o1->up_ft != a || o2->up_ft != a || o3->up_ft != a) return;
        if (o3->up_fd == 0u) return;
        r_a[r] = a;
        r_d[r] = o3->up_fd;
    }

    /* Ensure no earlier row write aliases a later row's input (a_j) or shared matrix b_k */
    for (uint32_t i = 0u; i < nrows; ++i) {
        if (r_d[i] == b0 || r_d[i] == b1 || r_d[i] == b2 || r_d[i] == b3) return;
        for (uint32_t j = i + 1u; j < nrows; ++j) {
            if (r_d[i] == r_a[j]) return;
        }
    }

    e->kind     = 1u;
    e->num_rows = (uint8_t)nrows;
    e->mat_b[0] = b0; e->mat_b[1] = b1; e->mat_b[2] = b2; e->mat_b[3] = b3;
    for (uint32_t r = 0u; r < nrows; ++r) {
        e->row_a[r]   = r_a[r];
        e->row_dst[r] = r_d[r];
    }
    ps2cell_log("ps2_vu0: fast-path start_pc=0x%03x -> VMX128 mat%ux4 (b=vf%u..%u, insns=%u)\n",
                (unsigned)start_pc, (unsigned)nrows, (unsigned)b0, (unsigned)b3, (unsigned)raw_n);
}

int ps2_vu0_callms_fast(ps2_vu1_t *vu0, uint16_t start_pc, void *ctx_vf_raw,
                        float ctx_acc[4], uint32_t *out_rd_mask, uint32_t *out_wr_mask) {
    if (!vu0 || !ctx_vf_raw) return 0;
    if (vu0->code_dirty) {
        vu0->has_fs_read = 0u;
        for (uint32_t k = 0; k < 512u; ++k) {
            vu_decode_one(vu0, k);
        }
        vu0->code_dirty  = 0u;
        vu0->aot_checked = 0u;
        vu0->aot_fn      = NULL;
        vu0->code_hash   = ps2_vu1_hash_code(vu0->code);
    } else if (vu0->code_hash == 0ULL) {
        vu0->code_hash = ps2_vu1_hash_code(vu0->code);
    }

    uint16_t pc = (uint16_t)(start_pc & 0x1FFu);
    vu0_fast_entry_t *e = NULL;
    for (uint32_t i = 0u; i < VU0_FAST_CACHE_SZ; ++i) {
        if (g_vu0_fast_cache[i].valid && g_vu0_fast_cache[i].vu == vu0 &&
            g_vu0_fast_cache[i].start_pc == pc && g_vu0_fast_cache[i].code_hash == vu0->code_hash) {
            e = &g_vu0_fast_cache[i];
            break;
        }
    }
    if (!e) {
        e = &g_vu0_fast_cache[g_vu0_fast_next++ & (VU0_FAST_CACHE_SZ - 1u)];
        vu0_analyze_entry(vu0, pc, e);
    }

    if (e->kind == 1u) {
        ps2_vu1_qword_t *vf = (ps2_vu1_qword_t *)ctx_vf_raw;
#if defined(__ALTIVEC__)
        const __vector float vzero = { 0.0f, 0.0f, 0.0f, 0.0f };
        __vector float vb0 = vec_ld(0, vf[e->mat_b[0]].f);
        __vector float vb1 = vec_ld(0, vf[e->mat_b[1]].f);
        __vector float vb2 = vec_ld(0, vf[e->mat_b[2]].f);
        __vector float vb3 = vec_ld(0, vf[e->mat_b[3]].f);
        __vector float vacc = vzero;
        for (uint32_t r = 0u; r < e->num_rows; ++r) {
            __vector float va = vec_ld(0, vf[e->row_a[r]].f);
            vacc = vec_madd(vb0, vec_splat(va, 0), vzero);
            vacc = vec_madd(vb1, vec_splat(va, 1), vacc);
            vacc = vec_madd(vb2, vec_splat(va, 2), vacc);
            __vector float vd = vec_madd(vb3, vec_splat(va, 3), vacc);
            vec_st(vd, 0, vf[e->row_dst[r]].f);
        }
        if (ctx_acc) {
            vec_st(vacc, 0, ctx_acc);
        }
#else
        const float *b0 = vf[e->mat_b[0]].f;
        const float *b1 = vf[e->mat_b[1]].f;
        const float *b2 = vf[e->mat_b[2]].f;
        const float *b3 = vf[e->mat_b[3]].f;
        float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
        for (uint32_t r = 0u; r < e->num_rows; ++r) {
            const float *ar = vf[e->row_a[r]].f;
            float ax = ar[0], ay = ar[1], az = ar[2], aw = ar[3];
            a0 = b0[0] * ax + b1[0] * ay + b2[0] * az;
            a1 = b0[1] * ax + b1[1] * ay + b2[1] * az;
            a2 = b0[2] * ax + b1[2] * ay + b2[2] * az;
            a3 = b0[3] * ax + b1[3] * ay + b2[3] * az;
            float *dr = vf[e->row_dst[r]].f;
            dr[0] = a0 + b3[0] * aw;
            dr[1] = a1 + b3[1] * aw;
            dr[2] = a2 + b3[2] * aw;
            dr[3] = a3 + b3[3] * aw;
        }
        if (ctx_acc) {
            ctx_acc[0] = a0; ctx_acc[1] = a1; ctx_acc[2] = a2; ctx_acc[3] = a3;
        }
#endif
        vu0->insns_executed += e->insn_count;
        return 1;
    }

    if (out_rd_mask) *out_rd_mask = e->vf_rd_mask;
    if (out_wr_mask) *out_wr_mask = e->vf_wr_mask;
    return 0;
}
#else
int ps2_vu0_callms_fast(ps2_vu1_t *vu0, uint16_t start_pc, void *ctx_vf_raw,
                        float ctx_acc[4], uint32_t *out_rd_mask, uint32_t *out_wr_mask) {
    (void)vu0; (void)start_pc; (void)ctx_vf_raw; (void)ctx_acc;
    if (out_rd_mask) *out_rd_mask = 0xFFFFFFFFu;
    if (out_wr_mask) *out_wr_mask = 0xFFFFFFFEu;
    return 0;
}
#endif

int ps2_vu1_run_interp(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles) {
#if defined(PS2_VU1_SPU_AOT_ONLY)
    (void)vu; (void)start_pc; (void)max_cycles;
    return -1;
#else
    if (!vu) return -1;
    if (vu->code_dirty) {
        vu->has_fs_read = 0u;
        for (uint32_t k = 0; k < PS2_VU1_CODE_INSNS; ++k) {
            vu_decode_one(vu, k);
        }
        vu->code_dirty = 0u;
    }

    uint16_t pc = start_pc & 0x7FFu;
    bool e_pending = false;
    bool branch_pending = false;
    uint16_t branch_target = 0;

    /* Register-cached hot state (kept in Cell PPU FPRs/GPRs across the whole run!) */
    const ps2_vu1_dec_t *dec = vu->dec;
    float acc0 = vu->acc[0], acc1 = vu->acc[1], acc2 = vu->acc[2], acc3 = vu->acc[3];
    float q = vu->q, q_pend = vu->q_pending;
    uint32_t q_delay = vu->q_delay;
    float i_f = vu_u32_to_f32(vu->i_reg);
    uint16_t *vi = vu->vi;
    uint64_t executed = vu->insns_executed;
    const uint8_t has_fs = vu->has_fs_read;

    float mac0 = 0.0f, mac1 = 0.0f, mac2 = 0.0f, mac3 = 0.0f;
    uint8_t mac_mask = 0u;
    uint8_t mac_dirty = 0u;

    vu_rtz_state_t rtz_saved = vu_rtz_enter();

    for (uint32_t cyc = 0; cyc < max_cycles; ++cyc) {
        const ps2_vu1_dec_t *d = &dec[pc];
        uint8_t flags = d->flags;
        uint16_t next_pc = (uint16_t)((pc + 1u) & 0x7FFu);

        /* 0. Pre-upper WAITQ stall commits pending Q before paired MULq/ADDq reads it */
        if ((flags & VU_FLG_WAITQ_PRE) && q_delay > 0u) {
            q = q_pend;
            q_delay = 0u;
        }

        /* 1. Compute Upper instruction from pre-cycle registers into scalar locals (zero LHS!) */
        float u0 = 0.0f, u1 = 0.0f, u2 = 0.0f, u3 = 0.0f;
        uint32_t ui0 = 0u, ui1 = 0u, ui2 = 0u, ui3 = 0u;
        uint32_t clip_new = 0u;
        uint8_t  clip_upd = 0u;
        uint8_t  up_op    = d->up_op;
        uint8_t  up_dest  = d->up_dest;

        if (up_op != UP_NOP) {
            const float *vfs = vu->vf[d->up_fs].f;
            const float *vft = vu->vf[d->up_ft].f;
            switch (up_op) {
                case UP_MADDAbc: {
                    float bc = vft[d->up_bc];
                    u0 = acc0 + vfs[0] * bc; u1 = acc1 + vfs[1] * bc;
                    u2 = acc2 + vfs[2] * bc; u3 = acc3 + vfs[3] * bc;
                    break;
                }
                case UP_MULAbc: {
                    float bc = vft[d->up_bc];
                    u0 = vfs[0] * bc; u1 = vfs[1] * bc;
                    u2 = vfs[2] * bc; u3 = vfs[3] * bc;
                    break;
                }
                case UP_MADDbc: {
                    float bc = vft[d->up_bc];
                    u0 = acc0 + vfs[0] * bc; u1 = acc1 + vfs[1] * bc;
                    u2 = acc2 + vfs[2] * bc; u3 = acc3 + vfs[3] * bc;
                    break;
                }
                case UP_MULq:
                    u0 = vfs[0] * q; u1 = vfs[1] * q; u2 = vfs[2] * q; u3 = vfs[3] * q;
                    break;
                case UP_MUL:
                    u0 = vfs[0] * vft[0]; u1 = vfs[1] * vft[1];
                    u2 = vfs[2] * vft[2]; u3 = vfs[3] * vft[3];
                    break;
                case UP_ADD:
                    u0 = vfs[0] + vft[0]; u1 = vfs[1] + vft[1];
                    u2 = vfs[2] + vft[2]; u3 = vfs[3] + vft[3];
                    break;
                case UP_SUB:
                    u0 = vfs[0] - vft[0]; u1 = vfs[1] - vft[1];
                    u2 = vfs[2] - vft[2]; u3 = vfs[3] - vft[3];
                    break;
                case UP_FTOI: {
                    static const float k_ftoi[4] = { 1.0f, 16.0f, 4096.0f, 32768.0f };
                    float sc = k_ftoi[d->up_bc];
                    if (up_dest & 8u) ui0 = (uint32_t)vu_ftoi(vfs[0], sc);
                    if (up_dest & 4u) ui1 = (uint32_t)vu_ftoi(vfs[1], sc);
                    if (up_dest & 2u) ui2 = (uint32_t)vu_ftoi(vfs[2], sc);
                    if (up_dest & 1u) ui3 = (uint32_t)vu_ftoi(vfs[3], sc);
                    break;
                }
                case UP_ITOF: {
                    static const float k_itof[4] = { 1.0f, 1.0f / 16.0f, 1.0f / 4096.0f, 1.0f / 32768.0f };
                    const int32_t *vs = vu->vf[d->up_fs].s;
                    float sc = k_itof[d->up_bc];
                    u0 = (float)vs[0] * sc; u1 = (float)vs[1] * sc;
                    u2 = (float)vs[2] * sc; u3 = (float)vs[3] * sc;
                    break;
                }
                case UP_CLIP: {
                    float w = fabsf(vft[3]);
                    uint32_t c = 0u;
                    if (vfs[0] >  w) c |= 0x01u;
                    if (vfs[0] < -w) c |= 0x02u;
                    if (vfs[1] >  w) c |= 0x04u;
                    if (vfs[1] < -w) c |= 0x08u;
                    if (vfs[2] >  w) c |= 0x10u;
                    if (vfs[2] < -w) c |= 0x20u;
                    clip_new = ((vu->clip_flags << 6) | c) & 0x00FFFFFFu;
                    clip_upd = 1u;
                    break;
                }
                case UP_MULbc: {
                    float bc = vft[d->up_bc];
                    u0 = vfs[0] * bc; u1 = vfs[1] * bc; u2 = vfs[2] * bc; u3 = vfs[3] * bc;
                    break;
                }
                case UP_ADDbc: {
                    float bc = vft[d->up_bc];
                    u0 = vfs[0] + bc; u1 = vfs[1] + bc; u2 = vfs[2] + bc; u3 = vfs[3] + bc;
                    break;
                }
                case UP_SUBbc: {
                    float bc = vft[d->up_bc];
                    u0 = vfs[0] - bc; u1 = vfs[1] - bc; u2 = vfs[2] - bc; u3 = vfs[3] - bc;
                    break;
                }
                case UP_MSUBbc: {
                    float bc = vft[d->up_bc];
                    u0 = acc0 - vfs[0] * bc; u1 = acc1 - vfs[1] * bc;
                    u2 = acc2 - vfs[2] * bc; u3 = acc3 - vfs[3] * bc;
                    break;
                }
                case UP_MAXbc: {
                    float bc = vft[d->up_bc];
                    u0 = (vfs[0] > bc) ? vfs[0] : bc; u1 = (vfs[1] > bc) ? vfs[1] : bc;
                    u2 = (vfs[2] > bc) ? vfs[2] : bc; u3 = (vfs[3] > bc) ? vfs[3] : bc;
                    break;
                }
                case UP_MINIbc: {
                    float bc = vft[d->up_bc];
                    u0 = (vfs[0] < bc) ? vfs[0] : bc; u1 = (vfs[1] < bc) ? vfs[1] : bc;
                    u2 = (vfs[2] < bc) ? vfs[2] : bc; u3 = (vfs[3] < bc) ? vfs[3] : bc;
                    break;
                }
                case UP_MINIi:
                    u0 = (vfs[0] < i_f) ? vfs[0] : i_f; u1 = (vfs[1] < i_f) ? vfs[1] : i_f;
                    u2 = (vfs[2] < i_f) ? vfs[2] : i_f; u3 = (vfs[3] < i_f) ? vfs[3] : i_f;
                    break;
                case UP_MAXi:
                    u0 = (vfs[0] > i_f) ? vfs[0] : i_f; u1 = (vfs[1] > i_f) ? vfs[1] : i_f;
                    u2 = (vfs[2] > i_f) ? vfs[2] : i_f; u3 = (vfs[3] > i_f) ? vfs[3] : i_f;
                    break;
                case UP_MULi:
                    u0 = vfs[0] * i_f; u1 = vfs[1] * i_f; u2 = vfs[2] * i_f; u3 = vfs[3] * i_f;
                    break;
                case UP_ADDq:
                    u0 = vfs[0] + q; u1 = vfs[1] + q; u2 = vfs[2] + q; u3 = vfs[3] + q;
                    break;
                case UP_MADDq:
                    u0 = acc0 + vfs[0] * q; u1 = acc1 + vfs[1] * q;
                    u2 = acc2 + vfs[2] * q; u3 = acc3 + vfs[3] * q;
                    break;
                case UP_ADDi:
                    u0 = vfs[0] + i_f; u1 = vfs[1] + i_f; u2 = vfs[2] + i_f; u3 = vfs[3] + i_f;
                    break;
                case UP_MADDi:
                    u0 = acc0 + vfs[0] * i_f; u1 = acc1 + vfs[1] * i_f;
                    u2 = acc2 + vfs[2] * i_f; u3 = acc3 + vfs[3] * i_f;
                    break;
                case UP_SUBq:
                    u0 = vfs[0] - q; u1 = vfs[1] - q; u2 = vfs[2] - q; u3 = vfs[3] - q;
                    break;
                case UP_MSUBq:
                    u0 = acc0 - vfs[0] * q; u1 = acc1 - vfs[1] * q;
                    u2 = acc2 - vfs[2] * q; u3 = acc3 - vfs[3] * q;
                    break;
                case UP_SUBi:
                    u0 = vfs[0] - i_f; u1 = vfs[1] - i_f; u2 = vfs[2] - i_f; u3 = vfs[3] - i_f;
                    break;
                case UP_MSUBi:
                    u0 = acc0 - vfs[0] * i_f; u1 = acc1 - vfs[1] * i_f;
                    u2 = acc2 - vfs[2] * i_f; u3 = acc3 - vfs[3] * i_f;
                    break;
                case UP_MADD:
                    u0 = acc0 + vfs[0] * vft[0]; u1 = acc1 + vfs[1] * vft[1];
                    u2 = acc2 + vfs[2] * vft[2]; u3 = acc3 + vfs[3] * vft[3];
                    break;
                case UP_MAX:
                    u0 = (vfs[0] > vft[0]) ? vfs[0] : vft[0]; u1 = (vfs[1] > vft[1]) ? vfs[1] : vft[1];
                    u2 = (vfs[2] > vft[2]) ? vfs[2] : vft[2]; u3 = (vfs[3] > vft[3]) ? vfs[3] : vft[3];
                    break;
                case UP_MINI:
                    u0 = (vfs[0] < vft[0]) ? vfs[0] : vft[0]; u1 = (vfs[1] < vft[1]) ? vfs[1] : vft[1];
                    u2 = (vfs[2] < vft[2]) ? vfs[2] : vft[2]; u3 = (vfs[3] < vft[3]) ? vfs[3] : vft[3];
                    break;
                case UP_MSUB:
                    u0 = acc0 - vfs[0] * vft[0]; u1 = acc1 - vfs[1] * vft[1];
                    u2 = acc2 - vfs[2] * vft[2]; u3 = acc3 - vfs[3] * vft[3];
                    break;
                case UP_OPMSUB:
                    u0 = acc0 - vfs[1] * vft[2];
                    u1 = acc1 - vfs[2] * vft[0];
                    u2 = acc2 - vfs[0] * vft[1];
                    break;
                case UP_OPMULA:
                    u0 = vfs[1] * vft[2];
                    u1 = vfs[2] * vft[0];
                    u2 = vfs[0] * vft[1];
                    break;
                case UP_ABS:
                    u0 = fabsf(vfs[0]); u1 = fabsf(vfs[1]); u2 = fabsf(vfs[2]); u3 = fabsf(vfs[3]);
                    break;
                case UP_ADDAbc: {
                    float bc = vft[d->up_bc];
                    u0 = vfs[0] + bc; u1 = vfs[1] + bc; u2 = vfs[2] + bc; u3 = vfs[3] + bc;
                    break;
                }
                case UP_SUBAbc: {
                    float bc = vft[d->up_bc];
                    u0 = vfs[0] - bc; u1 = vfs[1] - bc; u2 = vfs[2] - bc; u3 = vfs[3] - bc;
                    break;
                }
                case UP_MSUBAbc: {
                    float bc = vft[d->up_bc];
                    u0 = acc0 - vfs[0] * bc; u1 = acc1 - vfs[1] * bc;
                    u2 = acc2 - vfs[2] * bc; u3 = acc3 - vfs[3] * bc;
                    break;
                }
                case UP_MULAq:
                    u0 = vfs[0] * q; u1 = vfs[1] * q; u2 = vfs[2] * q; u3 = vfs[3] * q;
                    break;
                case UP_MULAi:
                    u0 = vfs[0] * i_f; u1 = vfs[1] * i_f; u2 = vfs[2] * i_f; u3 = vfs[3] * i_f;
                    break;
                case UP_ADDAq:
                    u0 = vfs[0] + q; u1 = vfs[1] + q; u2 = vfs[2] + q; u3 = vfs[3] + q;
                    break;
                case UP_MADDAq:
                    u0 = acc0 + vfs[0] * q; u1 = acc1 + vfs[1] * q;
                    u2 = acc2 + vfs[2] * q; u3 = acc3 + vfs[3] * q;
                    break;
                case UP_ADDAi:
                    u0 = vfs[0] + i_f; u1 = vfs[1] + i_f; u2 = vfs[2] + i_f; u3 = vfs[3] + i_f;
                    break;
                case UP_MADDAi:
                    u0 = acc0 + vfs[0] * i_f; u1 = acc1 + vfs[1] * i_f;
                    u2 = acc2 + vfs[2] * i_f; u3 = acc3 + vfs[3] * i_f;
                    break;
                case UP_SUBAq:
                    u0 = vfs[0] - q; u1 = vfs[1] - q; u2 = vfs[2] - q; u3 = vfs[3] - q;
                    break;
                case UP_MSUBAq:
                    u0 = acc0 - vfs[0] * q; u1 = acc1 - vfs[1] * q;
                    u2 = acc2 - vfs[2] * q; u3 = acc3 - vfs[3] * q;
                    break;
                case UP_SUBAi:
                    u0 = vfs[0] - i_f; u1 = vfs[1] - i_f; u2 = vfs[2] - i_f; u3 = vfs[3] - i_f;
                    break;
                case UP_MSUBAi:
                    u0 = acc0 - vfs[0] * i_f; u1 = acc1 - vfs[1] * i_f;
                    u2 = acc2 - vfs[2] * i_f; u3 = acc3 - vfs[3] * i_f;
                    break;
                case UP_ADDA:
                    u0 = vfs[0] + vft[0]; u1 = vfs[1] + vft[1];
                    u2 = vfs[2] + vft[2]; u3 = vfs[3] + vft[3];
                    break;
                case UP_MADDA:
                    u0 = acc0 + vfs[0] * vft[0]; u1 = acc1 + vfs[1] * vft[1];
                    u2 = acc2 + vfs[2] * vft[2]; u3 = acc3 + vfs[3] * vft[3];
                    break;
                case UP_MULA:
                    u0 = vfs[0] * vft[0]; u1 = vfs[1] * vft[1];
                    u2 = vfs[2] * vft[2]; u3 = vfs[3] * vft[3];
                    break;
                case UP_SUBA:
                    u0 = vfs[0] - vft[0]; u1 = vfs[1] - vft[1];
                    u2 = vfs[2] - vft[2]; u3 = vfs[3] - vft[3];
                    break;
                case UP_MSUBA:
                    u0 = acc0 - vfs[0] * vft[0]; u1 = acc1 - vfs[1] * vft[1];
                    u2 = acc2 - vfs[2] * vft[2]; u3 = acc3 - vfs[3] * vft[3];
                    break;
                default: break;
            }
        }

        /* 2. Execute Lower slot (or LOI immediate) */
        bool take_br = false;
        uint16_t br_tgt = 0u;

        if (flags & VU_FLG_I) {
            vu->i_reg = (uint32_t)d->lo_imm;
            i_f = vu_u32_to_f32(vu->i_reg);
        } else if (d->lo_op != LO_NOP) {
            uint8_t ld = d->lo_dest;
            uint8_t ls = d->lo_fs;
            uint8_t lt = d->lo_ft;
            switch (d->lo_op) {
                case LO_LQ: {
                    if (lt != 0u) {
                        uint32_t a = (uint32_t)((int32_t)vi[ls & 15u] + d->lo_imm) & 0x3FFu;
                        const uint32_t *src = vu->data[a].u;
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld == 0xFu) {
                            dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
                        } else {
                            if (ld & 8u) dst[0] = src[0];
                            if (ld & 4u) dst[1] = src[1];
                            if (ld & 2u) dst[2] = src[2];
                            if (ld & 1u) dst[3] = src[3];
                        }
                    }
                    break;
                }
                case LO_SQ: {
                    uint32_t a = (uint32_t)((int32_t)vi[lt & 15u] + d->lo_imm) & 0x3FFu;
                    const uint32_t *src = vu->vf[ls].u;
                    uint32_t *dst = vu->data[a].u;
                    if (ld == 0xFu) {
                        dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
                    } else {
                        if (ld & 8u) dst[0] = src[0];
                        if (ld & 4u) dst[1] = src[1];
                        if (ld & 2u) dst[2] = src[2];
                        if (ld & 1u) dst[3] = src[3];
                    }
                    break;
                }
                case LO_IADDIU:
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vi[ls & 15u] + (uint16_t)d->lo_imm);
                    break;
                case LO_ISUBIU:
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vi[ls & 15u] - (uint16_t)d->lo_imm);
                    break;
                case LO_IADDI:
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vi[ls & 15u] + (int16_t)d->lo_imm);
                    break;
                case LO_IADD:
                    if (d->lo_id) vi[d->lo_id] = (uint16_t)(vi[ls & 15u] + vi[lt & 15u]);
                    break;
                case LO_ISUB:
                    if (d->lo_id) vi[d->lo_id] = (uint16_t)(vi[ls & 15u] - vi[lt & 15u]);
                    break;
                case LO_IAND:
                    if (d->lo_id) vi[d->lo_id] = (uint16_t)(vi[ls & 15u] & vi[lt & 15u]);
                    break;
                case LO_IOR:
                    if (d->lo_id) vi[d->lo_id] = (uint16_t)(vi[ls & 15u] | vi[lt & 15u]);
                    break;
                case LO_IBGTZ:
                    if ((int16_t)vi[ls & 15u] > 0) { take_br = true; br_tgt = (uint16_t)d->lo_imm; }
                    break;
                case LO_IBEQ:
                    if (vi[ls & 15u] == vi[lt & 15u]) { take_br = true; br_tgt = (uint16_t)d->lo_imm; }
                    break;
                case LO_IBNE:
                    if (vi[ls & 15u] != vi[lt & 15u]) { take_br = true; br_tgt = (uint16_t)d->lo_imm; }
                    break;
                case LO_IBLTZ:
                    if ((int16_t)vi[ls & 15u] < 0) { take_br = true; br_tgt = (uint16_t)d->lo_imm; }
                    break;
                case LO_IBLEZ:
                    if ((int16_t)vi[ls & 15u] <= 0) { take_br = true; br_tgt = (uint16_t)d->lo_imm; }
                    break;
                case LO_IBGEZ:
                    if ((int16_t)vi[ls & 15u] >= 0) { take_br = true; br_tgt = (uint16_t)d->lo_imm; }
                    break;
                case LO_B:
                    take_br = true; br_tgt = (uint16_t)d->lo_imm;
                    break;
                case LO_BAL:
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)((next_pc + 1u) & 0x7FFu);
                    take_br = true; br_tgt = (uint16_t)d->lo_imm;
                    break;
                case LO_JR:
                    take_br = true; br_tgt = (uint16_t)(vi[ls & 15u] & 0x7FFu);
                    break;
                case LO_JALR: {
                    uint16_t tgt = (uint16_t)(vi[ls & 15u] & 0x7FFu);
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)((next_pc + 1u) & 0x7FFu);
                    take_br = true; br_tgt = tgt;
                    break;
                }
                case LO_DIV: {
                    float num = vu->vf[ls].f[ld & 3u];
                    float den = vu->vf[lt].f[(ld >> 2) & 3u];
                    q_pend = (den == 0.0f) ? ((num < 0.0f) ? -3.4e38f : 3.4e38f) : (num / den);
                    q_delay = 6u;
                    break;
                }
                case LO_SQRT:
                    q_pend = sqrtf(fabsf(vu->vf[lt].f[(ld >> 2) & 3u]));
                    q_delay = 6u;
                    break;
                case LO_RSQRT: {
                    float den = sqrtf(fabsf(vu->vf[lt].f[(ld >> 2) & 3u]));
                    q_pend = (den == 0.0f) ? 3.4e38f : (vu->vf[ls].f[ld & 3u] / den);
                    q_delay = 12u;
                    break;
                }
                case LO_WAITQ:
                    if (q_delay > 0u) { q = q_pend; q_delay = 0u; }
                    break;
                case LO_ILW: {
                    uint32_t a = (uint32_t)((int32_t)vi[ls & 15u] + d->lo_imm) & 0x3FFu;
                    uint8_t it = lt & 15u;
                    if (it) {
                        uint32_t lane = (ld & 8u) ? 0u : ((ld & 4u) ? 1u : ((ld & 2u) ? 2u : 3u));
                        if (ld) vi[it] = (uint16_t)(vu->data[a].u[lane] & 0xFFFFu);
                    }
                    break;
                }
                case LO_ISW: {
                    uint32_t a = (uint32_t)((int32_t)vi[ls & 15u] + d->lo_imm) & 0x3FFu;
                    uint32_t v = (uint32_t)vi[lt & 15u];
                    uint32_t *dst = vu->data[a].u;
                    if (ld & 8u) dst[0] = v;
                    if (ld & 4u) dst[1] = v;
                    if (ld & 2u) dst[2] = v;
                    if (ld & 1u) dst[3] = v;
                    break;
                }
                case LO_LQI: {
                    uint8_t is = ls & 15u;
                    uint32_t a = vi[is] & 0x3FFu;
                    if (lt != 0u) {
                        const uint32_t *src = vu->data[a].u;
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld == 0xFu) {
                            dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
                        } else {
                            if (ld & 8u) dst[0] = src[0];
                            if (ld & 4u) dst[1] = src[1];
                            if (ld & 2u) dst[2] = src[2];
                            if (ld & 1u) dst[3] = src[3];
                        }
                    }
                    if (is) vi[is] = (uint16_t)(vi[is] + 1u);
                    break;
                }
                case LO_SQI: {
                    uint8_t it = lt & 15u;
                    uint32_t a = vi[it] & 0x3FFu;
                    const uint32_t *src = vu->vf[ls].u;
                    uint32_t *dst = vu->data[a].u;
                    if (ld == 0xFu) {
                        dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
                    } else {
                        if (ld & 8u) dst[0] = src[0];
                        if (ld & 4u) dst[1] = src[1];
                        if (ld & 2u) dst[2] = src[2];
                        if (ld & 1u) dst[3] = src[3];
                    }
                    if (it) vi[it] = (uint16_t)(vi[it] + 1u);
                    break;
                }
                case LO_LQD: {
                    uint8_t is = ls & 15u;
                    if (is) vi[is] = (uint16_t)(vi[is] - 1u);
                    uint32_t a = vi[is] & 0x3FFu;
                    if (lt != 0u) {
                        const uint32_t *src = vu->data[a].u;
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld & 8u) dst[0] = src[0];
                        if (ld & 4u) dst[1] = src[1];
                        if (ld & 2u) dst[2] = src[2];
                        if (ld & 1u) dst[3] = src[3];
                    }
                    break;
                }
                case LO_SQD: {
                    uint8_t it = lt & 15u;
                    if (it) vi[it] = (uint16_t)(vi[it] - 1u);
                    uint32_t a = vi[it] & 0x3FFu;
                    const uint32_t *src = vu->vf[ls].u;
                    uint32_t *dst = vu->data[a].u;
                    if (ld & 8u) dst[0] = src[0];
                    if (ld & 4u) dst[1] = src[1];
                    if (ld & 2u) dst[2] = src[2];
                    if (ld & 1u) dst[3] = src[3];
                    break;
                }
                case LO_ILWR: {
                    uint32_t a = vi[ls & 15u] & 0x3FFu;
                    uint8_t it = lt & 15u;
                    if (it && ld) {
                        uint32_t lane = (ld & 8u) ? 0u : ((ld & 4u) ? 1u : ((ld & 2u) ? 2u : 3u));
                        vi[it] = (uint16_t)(vu->data[a].u[lane] & 0xFFFFu);
                    }
                    break;
                }
                case LO_ISWR: {
                    uint32_t a = vi[ls & 15u] & 0x3FFu;
                    uint32_t v = (uint32_t)vi[lt & 15u];
                    uint32_t *dst = vu->data[a].u;
                    if (ld & 8u) dst[0] = v;
                    if (ld & 4u) dst[1] = v;
                    if (ld & 2u) dst[2] = v;
                    if (ld & 1u) dst[3] = v;
                    break;
                }
                case LO_MOVE:
                    if (lt != 0u) {
                        const uint32_t *src = vu->vf[ls].u;
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld & 8u) dst[0] = src[0];
                        if (ld & 4u) dst[1] = src[1];
                        if (ld & 2u) dst[2] = src[2];
                        if (ld & 1u) dst[3] = src[3];
                    }
                    break;
                case LO_MR32:
                    if (lt != 0u) {
                        uint32_t r0 = vu->vf[ls].u[1], r1 = vu->vf[ls].u[2];
                        uint32_t r2 = vu->vf[ls].u[3], r3 = vu->vf[ls].u[0];
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld & 8u) dst[0] = r0;
                        if (ld & 4u) dst[1] = r1;
                        if (ld & 2u) dst[2] = r2;
                        if (ld & 1u) dst[3] = r3;
                    }
                    break;
                case LO_MTIR:
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vu->vf[ls].u[ld & 3u] & 0xFFFFu);
                    break;
                case LO_MFIR:
                    if (lt != 0u) {
                        uint32_t sv = (uint32_t)(int32_t)(int16_t)vi[ls & 15u];
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld & 8u) dst[0] = sv;
                        if (ld & 4u) dst[1] = sv;
                        if (ld & 2u) dst[2] = sv;
                        if (ld & 1u) dst[3] = sv;
                    }
                    break;
                case LO_FCAND:
                    vi[1] = ((vu->clip_flags & (uint32_t)d->lo_imm) != 0u) ? 1u : 0u;
                    break;
                case LO_FCOR:
                    vi[1] = (((vu->clip_flags | (uint32_t)d->lo_imm) & 0x00FFFFFFu) == 0x00FFFFFFu) ? 1u : 0u;
                    break;
                case LO_FCEQ:
                    vi[1] = ((vu->clip_flags & 0x00FFFFFFu) == (uint32_t)d->lo_imm) ? 1u : 0u;
                    break;
                case LO_FCSET:
                    vu->clip_flags = (uint32_t)d->lo_imm;
                    break;
                case LO_FCGET:
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vu->clip_flags & 0xFFFu);
                    break;
                case LO_FMAND:
                    if (mac_dirty) { vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3); mac_dirty = 0u; }
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vu->mac_flags & vi[ls & 15u]);
                    break;
                case LO_FMEQ:
                    if (mac_dirty) { vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3); mac_dirty = 0u; }
                    if (lt & 15u) vi[lt & 15u] = (vu->mac_flags == vi[ls & 15u]) ? 1u : 0u;
                    break;
                case LO_FSEQ:
                    if (mac_dirty) { vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3); mac_dirty = 0u; }
                    if (lt & 15u) vi[lt & 15u] = ((vu->status_flags & 0xFFFu) == ((uint32_t)d->lo_imm & 0xFFFu)) ? 1u : 0u;
                    break;
                case LO_FSSET:
                    vu->status_flags = (uint16_t)((vu->status_flags & 0x3Fu) | ((uint32_t)d->lo_imm & 0xFC0u));
                    break;
                case LO_FSAND:
                    if (mac_dirty) { vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3); mac_dirty = 0u; }
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vu->status_flags & (uint32_t)d->lo_imm);
                    break;
                case LO_FSOR:
                    if (mac_dirty) { vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3); mac_dirty = 0u; }
                    if (lt & 15u) vi[lt & 15u] = (uint16_t)(vu->status_flags | (uint32_t)d->lo_imm);
                    break;
                case LO_XTOP:
                    if (lt & 15u) vi[lt & 15u] = vu->top;
                    break;
                case LO_XITOP:
                    if (lt & 15u) vi[lt & 15u] = vu->itop;
                    break;
                case LO_XGKICK:
                    vu->xgkicks_issued++;
                    if (vu->xgkick_cb) {
                        vu->xgkick_cb(vu, vi[ls & 15u] & 0x3FFu, vu->xgkick_user);
                    }
                    break;
                case LO_MFP:
                    if (lt != 0u) {
                        float p = vu->p;
                        float *dst = vu->vf[lt].f;
                        if (ld & 8u) dst[0] = p;
                        if (ld & 4u) dst[1] = p;
                        if (ld & 2u) dst[2] = p;
                        if (ld & 1u) dst[3] = p;
                    }
                    break;
                case LO_ERLENG: {
                    const float *v = vu->vf[ls].f;
                    float len = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
                    vu->p = (len == 0.0f) ? 3.4e38f : (1.0f / len);
                    break;
                }
                case LO_ELENG: {
                    const float *v = vu->vf[ls].f;
                    vu->p = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
                    break;
                }
                case LO_ESADD: {
                    const float *v = vu->vf[ls].f;
                    vu->p = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
                    break;
                }
                case LO_ERSADD: {
                    const float *v = vu->vf[ls].f;
                    float s2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
                    vu->p = (s2 == 0.0f) ? 3.4e38f : (1.0f / s2);
                    break;
                }
                case LO_EATANxy:
                    vu->p = atan2f(vu->vf[ls].f[1], vu->vf[ls].f[0]);
                    break;
                case LO_EATANxz:
                    vu->p = atan2f(vu->vf[ls].f[2], vu->vf[ls].f[0]);
                    break;
                case LO_ESUM: {
                    const float *v = vu->vf[ls].f;
                    vu->p = v[0] + v[1] + v[2] + v[3];
                    break;
                }
                case LO_ERCPR: {
                    float v = vu->vf[ls].f[ld & 3u];
                    vu->p = (v == 0.0f) ? 3.4e38f : (1.0f / v);
                    break;
                }
                case LO_ESQRT:
                    vu->p = sqrtf(fabsf(vu->vf[ls].f[ld & 3u]));
                    break;
                case LO_ERSQRT: {
                    float v = sqrtf(fabsf(vu->vf[ls].f[ld & 3u]));
                    vu->p = (v == 0.0f) ? 3.4e38f : (1.0f / v);
                    break;
                }
                case LO_ESIN:
                    vu->p = sinf(vu->vf[ls].f[ld & 3u]);
                    break;
                case LO_EATAN:
                    vu->p = atanf(vu->vf[ls].f[ld & 3u]);
                    break;
                case LO_EEXP:
                    vu->p = expf(-vu->vf[ls].f[ld & 3u]);
                    break;
                case LO_RNEXT:
                    vu_r_next(vu);
                    if (lt != 0u) {
                        uint32_t rv = vu->r_reg;
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld & 8u) dst[0] = rv;
                        if (ld & 4u) dst[1] = rv;
                        if (ld & 2u) dst[2] = rv;
                        if (ld & 1u) dst[3] = rv;
                    }
                    break;
                case LO_RGET:
                    if (lt != 0u) {
                        uint32_t rv = vu->r_reg;
                        uint32_t *dst = vu->vf[lt].u;
                        if (ld & 8u) dst[0] = rv;
                        if (ld & 4u) dst[1] = rv;
                        if (ld & 2u) dst[2] = rv;
                        if (ld & 1u) dst[3] = rv;
                    }
                    break;
                case LO_RINIT:
                    vu->r_reg = 0x3F800000u | (vu->vf[ls].u[ld & 3u] & 0x007FFFFFu);
                    break;
                case LO_RXOR:
                    vu->r_reg = 0x3F800000u | ((vu->r_reg ^ vu->vf[ls].u[ld & 3u]) & 0x007FFFFFu);
                    break;
                case LO_WAITP:
                default:
                    break;
            }
        }

        /* 3. Commit Upper results (preserving simultaneous dual-issue semantics!) */
        if (clip_upd) {
            vu->clip_flags = clip_new;
        }
        if (flags & VU_FLG_UP_ACC) {
            if (up_dest == 0xFu) {
                acc0 = u0; acc1 = u1; acc2 = u2; acc3 = u3;
            } else {
                if (up_dest & 8u) acc0 = u0;
                if (up_dest & 4u) acc1 = u1;
                if (up_dest & 2u) acc2 = u2;
                if (up_dest & 1u) acc3 = u3;
            }
        } else if ((flags & VU_FLG_UP_VF) && d->up_fd != 0u) {
            if (flags & VU_FLG_UP_INT) {
                uint32_t *dst = vu->vf[d->up_fd].u;
                if (up_dest == 0xFu) {
                    dst[0] = ui0; dst[1] = ui1; dst[2] = ui2; dst[3] = ui3;
                } else {
                    if (up_dest & 8u) dst[0] = ui0;
                    if (up_dest & 4u) dst[1] = ui1;
                    if (up_dest & 2u) dst[2] = ui2;
                    if (up_dest & 1u) dst[3] = ui3;
                }
            } else {
                float *dst = vu->vf[d->up_fd].f;
                if (up_dest == 0xFu) {
                    dst[0] = u0; dst[1] = u1; dst[2] = u2; dst[3] = u3;
                } else {
                    if (up_dest & 8u) dst[0] = u0;
                    if (up_dest & 4u) dst[1] = u1;
                    if (up_dest & 2u) dst[2] = u2;
                    if (up_dest & 1u) dst[3] = u3;
                }
            }
        }
        if (flags & VU_FLG_UP_MAC) {
            if (has_fs) {
                vu_materialize_mac(vu, up_dest, u0, u1, u2, u3);
                mac_dirty = 0u;
            } else {
                mac0 = u0; mac1 = u1; mac2 = u2; mac3 = u3;
                mac_mask = up_dest;
                mac_dirty = 1u;
            }
        }

        /* 4. Advance in-flight DIV/SQRT/RSQRT Q-pipeline by 1 cycle */
        if (q_delay > 0u) {
            if (--q_delay == 0u) {
                q = q_pend;
            }
        }

        executed++;

        /* 5. Advance PC with 1-slot delay semantics for branch and E-bit */
        if (e_pending) {
            if (q_delay > 0u) { q = q_pend; q_delay = 0u; }
            if (mac_dirty) vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3);
            vu->acc[0] = acc0; vu->acc[1] = acc1; vu->acc[2] = acc2; vu->acc[3] = acc3;
            vu->q = q; vu->q_pending = q_pend; vu->q_delay = 0u;
            vu->pc = next_pc;
            vu->insns_executed = executed;
            vu_rtz_leave(rtz_saved);
            return 0;
        }
        if (branch_pending) {
            pc = branch_target;
            branch_pending = false;
        } else {
            pc = next_pc;
        }

        if (take_br) {
            branch_pending = true;
            branch_target = br_tgt;
        }
        if (flags & VU_FLG_E) {
            e_pending = true;
        }
    }

    if (mac_dirty) vu_materialize_mac(vu, mac_mask, mac0, mac1, mac2, mac3);
    vu->acc[0] = acc0; vu->acc[1] = acc1; vu->acc[2] = acc2; vu->acc[3] = acc3;
    vu->q = q; vu->q_pending = q_pend; vu->q_delay = q_delay;
    vu->pc = pc;
    vu->insns_executed = executed;
    vu_rtz_leave(rtz_saved);
    return -1;
#endif
}
