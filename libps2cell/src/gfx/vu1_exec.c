/* Clean-Room PS2 VU1 Binary Microcode Decoder & Dual-Issue Executor.
 * Authored strictly from public PlayStation 2 VU User's Manual specifications.
 * Implements 64-bit Upper|Lower dual-issue execution, simultaneous read-before-write
 * register semantics, 1-slot branch delay slots, E-bit termination, I-bit LOI,
 * CLIP/MAC/STATUS flags, 23-bit R-register LFSR, and XGKICK -> GIF dispatch. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"

#include <math.h>
#include <string.h>

/* ---------------- VU1 Numeric & Flag Helpers ---------------- */

static inline int32_t vu_ftoi(float v, float scale) {
    float s = v * scale;
    if (s >= 2147483647.0f) return 0x7FFFFFFF;
    if (s <= -2147483648.0f) return (int32_t)0x80000000;
    return (int32_t)s;
}

static inline int16_t sign_ext_11(uint32_t v) {
    v &= 0x7FFu;
    if (v & 0x400u) return (int16_t)(v | 0xF800u);
    return (int16_t)v;
}

static inline int16_t sign_ext_5(uint32_t v) {
    v &= 0x1Fu;
    if (v & 0x10u) return (int16_t)(v | 0xFFE0u);
    return (int16_t)v;
}

static inline void vu_update_mac_flags(ps2_vu1_t *vu, uint32_t dest_mask, const float res[4]) {
    /* Branchless MAC Z/S flag update (eliminates up to 8 mispredicted float branches per VU1 op!) */
    uint32_t z = ((res[0] == 0.0f) ? 8u : 0u) |
                 ((res[1] == 0.0f) ? 4u : 0u) |
                 ((res[2] == 0.0f) ? 2u : 0u) |
                 ((res[3] == 0.0f) ? 1u : 0u);
    uint32_t s = ((res[0] <  0.0f) ? 8u : 0u) |
                 ((res[1] <  0.0f) ? 4u : 0u) |
                 ((res[2] <  0.0f) ? 2u : 0u) |
                 ((res[3] <  0.0f) ? 1u : 0u);
    z &= dest_mask;
    s &= dest_mask;
    uint16_t mac = (uint16_t)(z | (s << 4));
    vu->mac_flags = mac;
    if (z) vu->status_flags |= 0x0041u;
    if (s) vu->status_flags |= 0x0082u;
}

static void vu_r_next(ps2_vu1_t *vu) {
    uint32_t x = (vu->r_reg >> 4) & 1u;
    uint32_t y = (vu->r_reg >> 22) & 1u;
    vu->r_reg = 0x3F800000u | (((vu->r_reg << 1) ^ (x ^ y)) & 0x007FFFFFu);
}

static inline void vu_write_vf(ps2_vu1_t *vu, uint32_t reg, uint32_t dest_mask, const float v[4]) {
    if (reg == 0u) return; /* VF00 is hardwired {0, 0, 0, 1} */
    float *dst = vu->vf[reg].f;
    if (dest_mask == 0xFu) {
        dst[0] = v[0]; dst[1] = v[1]; dst[2] = v[2]; dst[3] = v[3];
    } else {
        if (dest_mask & 8u) dst[0] = v[0];
        if (dest_mask & 4u) dst[1] = v[1];
        if (dest_mask & 2u) dst[2] = v[2];
        if (dest_mask & 1u) dst[3] = v[3];
    }
}

static inline void vu_write_vf_u32(ps2_vu1_t *vu, uint32_t reg, uint32_t dest_mask, const uint32_t v[4]) {
    if (reg == 0u) return;
    uint32_t *dst = vu->vf[reg].u;
    if (dest_mask == 0xFu) {
        dst[0] = v[0]; dst[1] = v[1]; dst[2] = v[2]; dst[3] = v[3];
    } else {
        if (dest_mask & 8u) dst[0] = v[0];
        if (dest_mask & 4u) dst[1] = v[1];
        if (dest_mask & 2u) dst[2] = v[2];
        if (dest_mask & 1u) dst[3] = v[3];
    }
}

static inline void vu_write_acc(ps2_vu1_t *vu, uint32_t dest_mask, const float v[4]) {
    float *dst = vu->acc;
    if (dest_mask == 0xFu) {
        dst[0] = v[0]; dst[1] = v[1]; dst[2] = v[2]; dst[3] = v[3];
    } else {
        if (dest_mask & 8u) dst[0] = v[0];
        if (dest_mask & 4u) dst[1] = v[1];
        if (dest_mask & 2u) dst[2] = v[2];
        if (dest_mask & 1u) dst[3] = v[3];
    }
}

static inline void vu_write_vi(ps2_vu1_t *vu, uint32_t reg, uint16_t val) {
    if (reg != 0u && reg < 16u) {
        vu->vi[reg] = val;
    }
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
    }
}

/* ---------------- Upper Instruction Execution ---------------- */

typedef struct {
    bool     has_vf_write;
    bool     is_int_write;
    uint32_t vf_reg;
    uint32_t vf_mask;
    float    vf_f[4];
    uint32_t vf_u[4];

    bool     has_acc_write;
    uint32_t acc_mask;
    float    acc_f[4];

    bool     update_mac;
} vu_upper_res_t;

static void exec_upper(ps2_vu1_t *vu, uint32_t up, vu_upper_res_t *out) {
    out->has_vf_write  = false;
    out->is_int_write  = false;
    out->has_acc_write = false;
    out->update_mac    = false;

    uint32_t dest = (up >> 21) & 0xFu; /* bit3=x, bit2=y, bit1=z, bit0=w */
    uint32_t ft   = (up >> 16) & 0x1Fu;
    uint32_t fs   = (up >> 11) & 0x1Fu;
    uint32_t fd   = (up >> 6)  & 0x1Fu;
    uint32_t op   = up & 0x3Fu;

    const float *vfs = vu->vf[fs].f;
    const float *vft = vu->vf[ft].f;
    /* Union load avoids both strict-aliasing warnings and 40-cycle Cell PPU memcpy LHS stalls! */
    union { uint32_t u; float f; } i_conv;
    i_conv.u = vu->i_reg;
    float i_f = i_conv.f;

    /* Special2 table (op >= 0x3C): subop = ((up >> 6) & 0x1F) | ((op & 3) << 5) */
    if (op >= 0x3Cu) {
        uint32_t sub = ((up >> 6) & 0x1Fu) | ((op & 3u) << 5);
        /* Broadcast index for ACC ops is op & 3: 0=x, 1=y, 2=z, 3=w */
        uint32_t bc = op & 3u;
        uint32_t hi_grp = (up >> 6) & 0x1Fu;

        switch (hi_grp) {
            case 0x00u: /* ADDAbc */
                out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] + vft[bc];
                return;
            case 0x01u: /* SUBAbc */
                out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] - vft[bc];
                return;
            case 0x02u: /* MADDAbc */
                out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] + vfs[l] * vft[bc];
                return;
            case 0x03u: /* MSUBAbc */
                out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] - vfs[l] * vft[bc];
                return;
            case 0x04u: { /* ITOF0 / ITOF4 / ITOF12 / ITOF15 */
                static const float k_itof[4] = { 1.0f, 1.0f / 16.0f, 1.0f / 4096.0f, 1.0f / 32768.0f };
                out->has_vf_write = true; out->vf_reg = ft; out->vf_mask = dest;
                for (int l = 0; l < 4; ++l) out->vf_f[l] = (float)vu->vf[fs].s[l] * k_itof[bc];
                return;
            }
            case 0x05u: { /* FTOI0 / FTOI4 / FTOI12 / FTOI15 */
                static const float k_ftoi[4] = { 1.0f, 16.0f, 4096.0f, 32768.0f };
                out->has_vf_write = true; out->is_int_write = true; out->vf_reg = ft; out->vf_mask = dest;
                for (int l = 0; l < 4; ++l) out->vf_u[l] = (uint32_t)vu_ftoi(vfs[l], k_ftoi[bc]);
                return;
            }
            case 0x06u: /* MULAbc */
                out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] * vft[bc];
                return;
            case 0x07u:
                if (bc == 0u) { /* MULAq */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] * vu->q;
                } else if (bc == 1u) { /* ABS */
                    out->has_vf_write = true; out->vf_reg = ft; out->vf_mask = dest;
                    for (int l = 0; l < 4; ++l) out->vf_f[l] = fabsf(vfs[l]);
                } else if (bc == 2u) { /* MULAi */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] * i_f;
                } else { /* CLIPw.xyz */
                    float w = fabsf(vft[3]);
                    uint32_t c = 0;
                    if (vfs[0] >  w) c |= 0x01u;
                    if (vfs[0] < -w) c |= 0x02u;
                    if (vfs[1] >  w) c |= 0x04u;
                    if (vfs[1] < -w) c |= 0x08u;
                    if (vfs[2] >  w) c |= 0x10u;
                    if (vfs[2] < -w) c |= 0x20u;
                    vu->clip_flags = ((vu->clip_flags << 6) | c) & 0x00FFFFFFu;
                }
                return;
            case 0x08u:
                if (bc == 0u) { /* ADDAq */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] + vu->q;
                } else if (bc == 1u) { /* MADDAq */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] + vfs[l] * vu->q;
                } else if (bc == 2u) { /* ADDAi */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] + i_f;
                } else { /* MADDAi */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] + vfs[l] * i_f;
                }
                return;
            case 0x09u:
                if (bc == 0u) { /* SUBAq */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] - vu->q;
                } else if (bc == 1u) { /* MSUBAq */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] - vfs[l] * vu->q;
                } else if (bc == 2u) { /* SUBAi */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] - i_f;
                } else { /* MSUBAi */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] - vfs[l] * i_f;
                }
                return;
            case 0x0Au:
                if (bc == 0u) { /* ADDA */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] + vft[l];
                } else if (bc == 1u) { /* MADDA */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] + vfs[l] * vft[l];
                } else if (bc == 2u) { /* MULA */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] * vft[l];
                }
                return;
            case 0x0Bu:
                if (bc == 0u) { /* SUBA */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vfs[l] - vft[l];
                } else if (bc == 1u) { /* MSUBA */
                    out->has_acc_write = true; out->acc_mask = dest; out->update_mac = true;
                    for (int l = 0; l < 4; ++l) out->acc_f[l] = vu->acc[l] - vfs[l] * vft[l];
                } else if (bc == 2u) { /* OPMULA.xyz */
                    out->has_acc_write = true; out->acc_mask = 0xEu; out->update_mac = true;
                    out->acc_f[0] = vfs[1] * vft[2];
                    out->acc_f[1] = vfs[2] * vft[0];
                    out->acc_f[2] = vfs[0] * vft[1];
                }
                /* bc == 3 -> NOP */
                return;
            default:
                (void)sub;
                return;
        }
    }

    /* Main Upper opcode table (0x00..0x3B) */
    uint32_t bc = op & 3u;
    out->has_vf_write = true;
    out->vf_reg = fd;
    out->vf_mask = dest;
    out->update_mac = true;

    if (op <= 0x03u) { /* ADDbc */
        for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] + vft[bc];
    } else if (op <= 0x07u) { /* SUBbc */
        for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] - vft[bc];
    } else if (op <= 0x0Bu) { /* MADDbc */
        for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] + vfs[l] * vft[bc];
    } else if (op <= 0x0Fu) { /* MSUBbc */
        for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] - vfs[l] * vft[bc];
    } else if (op <= 0x13u) { /* MAXbc */
        out->update_mac = false;
        for (int l = 0; l < 4; ++l) out->vf_f[l] = (vfs[l] > vft[bc]) ? vfs[l] : vft[bc];
    } else if (op <= 0x17u) { /* MINIbc */
        out->update_mac = false;
        for (int l = 0; l < 4; ++l) out->vf_f[l] = (vfs[l] < vft[bc]) ? vfs[l] : vft[bc];
    } else if (op <= 0x1Bu) { /* MULbc */
        for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] * vft[bc];
    } else {
        switch (op) {
            case 0x1Cu: /* MULq */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] * vu->q;
                break;
            case 0x1Du: /* MAXi */
                out->update_mac = false;
                for (int l = 0; l < 4; ++l) out->vf_f[l] = (vfs[l] > i_f) ? vfs[l] : i_f;
                break;
            case 0x1Eu: /* MULi */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] * i_f;
                break;
            case 0x1Fu: /* MINIi */
                out->update_mac = false;
                for (int l = 0; l < 4; ++l) out->vf_f[l] = (vfs[l] < i_f) ? vfs[l] : i_f;
                break;
            case 0x20u: /* ADDq */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] + vu->q;
                break;
            case 0x21u: /* MADDq */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] + vfs[l] * vu->q;
                break;
            case 0x22u: /* ADDi */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] + i_f;
                break;
            case 0x23u: /* MADDi */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] + vfs[l] * i_f;
                break;
            case 0x24u: /* SUBq */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] - vu->q;
                break;
            case 0x25u: /* MSUBq */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] - vfs[l] * vu->q;
                break;
            case 0x26u: /* SUBi */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] - i_f;
                break;
            case 0x27u: /* MSUBi */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] - vfs[l] * i_f;
                break;
            case 0x28u: /* ADD */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] + vft[l];
                break;
            case 0x29u: /* MADD */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] + vfs[l] * vft[l];
                break;
            case 0x2Au: /* MUL */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] * vft[l];
                break;
            case 0x2Bu: /* MAX */
                out->update_mac = false;
                for (int l = 0; l < 4; ++l) out->vf_f[l] = (vfs[l] > vft[l]) ? vfs[l] : vft[l];
                break;
            case 0x2Cu: /* SUB */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vfs[l] - vft[l];
                break;
            case 0x2Du: /* MSUB */
                for (int l = 0; l < 4; ++l) out->vf_f[l] = vu->acc[l] - vfs[l] * vft[l];
                break;
            case 0x2Eu: /* OPMSUB.xyz */
                out->vf_mask = 0xEu;
                out->vf_f[0] = vu->acc[0] - vfs[1] * vft[2];
                out->vf_f[1] = vu->acc[1] - vfs[2] * vft[0];
                out->vf_f[2] = vu->acc[2] - vfs[0] * vft[1];
                break;
            case 0x2Fu: /* MINI */
                out->update_mac = false;
                for (int l = 0; l < 4; ++l) out->vf_f[l] = (vfs[l] < vft[l]) ? vfs[l] : vft[l];
                break;
            default:
                out->has_vf_write = false;
                out->update_mac = false;
                break;
        }
    }
}

/* ---------------- Lower Instruction Execution ---------------- */

typedef struct {
    bool     take_branch;
    uint16_t branch_target;
} vu_branch_t;

static void exec_lower(ps2_vu1_t *vu, uint32_t lo, uint16_t next_pc, vu_branch_t *br) {
    br->take_branch = false;

    uint32_t top_op = (lo >> 25) & 0x7Fu;
    uint32_t dest   = (lo >> 21) & 0xFu;
    uint32_t ft     = (lo >> 16) & 0x1Fu;
    uint32_t fs     = (lo >> 11) & 0x1Fu;
    uint32_t fd     = (lo >> 6)  & 0x1Fu;
    uint32_t it     = ft & 0xFu;
    uint32_t is     = fs & 0xFu;
    uint32_t id     = fd & 0xFu;

    /* Category 0x40 (top_op == 0x40): arithmetic / mem / XGKICK / flags */
    if (top_op == 0x40u) {
        uint32_t fn = lo & 0x3Fu;
        if (fn >= 0x3Cu) {
            uint32_t sub = ((lo >> 6) & 0x1Fu) | ((fn & 3u) << 5);
            switch (sub) {
                case 0x0Cu: /* MOVE */
                    vu_write_vf_u32(vu, ft, dest, vu->vf[fs].u);
                    return;
                case 0x2Cu: { /* MR32 (rotate right 32 bits: x=y, y=z, z=w, w=x) */
                    uint32_t rot[4] = { vu->vf[fs].u[1], vu->vf[fs].u[2], vu->vf[fs].u[3], vu->vf[fs].u[0] };
                    vu_write_vf_u32(vu, ft, dest, rot);
                    return;
                }
                case 0x0Du: { /* LQI */
                    uint32_t a = vu->vi[is] & 0x3FFu;
                    vu_write_vf_u32(vu, ft, dest, vu->data[a].u);
                    vu_write_vi(vu, is, (uint16_t)(vu->vi[is] + 1u));
                    return;
                }
                case 0x2Du: { /* SQI */
                    uint32_t a = vu->vi[it] & 0x3FFu;
                    for (int l = 0; l < 4; ++l) {
                        if (dest & (1u << (3 - l))) vu->data[a].u[l] = vu->vf[fs].u[l];
                    }
                    vu_write_vi(vu, it, (uint16_t)(vu->vi[it] + 1u));
                    return;
                }
                case 0x4Du: { /* LQD */
                    vu_write_vi(vu, is, (uint16_t)(vu->vi[is] - 1u));
                    uint32_t a = vu->vi[is] & 0x3FFu;
                    vu_write_vf_u32(vu, ft, dest, vu->data[a].u);
                    return;
                }
                case 0x6Du: { /* SQD */
                    vu_write_vi(vu, it, (uint16_t)(vu->vi[it] - 1u));
                    uint32_t a = vu->vi[it] & 0x3FFu;
                    for (int l = 0; l < 4; ++l) {
                        if (dest & (1u << (3 - l))) vu->data[a].u[l] = vu->vf[fs].u[l];
                    }
                    return;
                }
                case 0x0Eu: { /* DIV (6-cycle hardware latency before Q updates) */
                    uint32_t fsf = (lo >> 21) & 3u;
                    uint32_t ftf = (lo >> 23) & 3u;
                    float num = vu->vf[fs].f[fsf];
                    float den = vu->vf[ft].f[ftf];
                    vu->q_pending = (den == 0.0f) ? ((num < 0.0f) ? -3.4e38f : 3.4e38f) : (num / den);
                    vu->q_delay = 6u;
                    return;
                }
                case 0x2Eu: { /* SQRT (6-cycle hardware latency) */
                    uint32_t ftf = (lo >> 23) & 3u;
                    vu->q_pending = sqrtf(fabsf(vu->vf[ft].f[ftf]));
                    vu->q_delay = 6u;
                    return;
                }
                case 0x4Eu: { /* RSQRT (12-cycle hardware latency) */
                    uint32_t fsf = (lo >> 21) & 3u;
                    uint32_t ftf = (lo >> 23) & 3u;
                    float den = sqrtf(fabsf(vu->vf[ft].f[ftf]));
                    vu->q_pending = (den == 0.0f) ? 3.4e38f : (vu->vf[fs].f[fsf] / den);
                    vu->q_delay = 12u;
                    return;
                }
                case 0x6Eu: /* WAITQ (also pre-committed before exec_upper) */
                    if (vu->q_delay > 0u) {
                        vu->q = vu->q_pending;
                        vu->q_delay = 0u;
                    }
                    return;
                case 0x0Fu: { /* MTIR */
                    uint32_t fsf = (lo >> 21) & 3u;
                    vu_write_vi(vu, it, (uint16_t)(vu->vf[fs].u[fsf] & 0xFFFFu));
                    return;
                }
                case 0x2Fu: { /* MFIR */
                    int32_t sv = (int32_t)(int16_t)vu->vi[is];
                    uint32_t tmp[4] = { (uint32_t)sv, (uint32_t)sv, (uint32_t)sv, (uint32_t)sv };
                    vu_write_vf_u32(vu, ft, dest, tmp);
                    return;
                }
                case 0x4Fu: { /* ILWR */
                    uint32_t a = vu->vi[is] & 0x3FFu;
                    for (int l = 0; l < 4; ++l) {
                        if (dest & (1u << (3 - l))) {
                            vu_write_vi(vu, it, (uint16_t)(vu->data[a].u[l] & 0xFFFFu));
                            break;
                        }
                    }
                    return;
                }
                case 0x6Fu: { /* ISWR */
                    uint32_t a = vu->vi[is] & 0x3FFu;
                    for (int l = 0; l < 4; ++l) {
                        if (dest & (1u << (3 - l))) {
                            vu->data[a].u[l] = (uint32_t)vu->vi[it];
                        }
                    }
                    return;
                }
                case 0x10u: { /* RNEXT */
                    vu_r_next(vu);
                    uint32_t r4[4] = { vu->r_reg, vu->r_reg, vu->r_reg, vu->r_reg };
                    vu_write_vf_u32(vu, ft, dest, r4);
                    return;
                }
                case 0x30u: { /* RGET */
                    uint32_t r4[4] = { vu->r_reg, vu->r_reg, vu->r_reg, vu->r_reg };
                    vu_write_vf_u32(vu, ft, dest, r4);
                    return;
                }
                case 0x50u: { /* RINIT */
                    uint32_t fsf = (lo >> 21) & 3u;
                    vu->r_reg = 0x3F800000u | (vu->vf[fs].u[fsf] & 0x007FFFFFu);
                    return;
                }
                case 0x70u: { /* RXOR */
                    uint32_t fsf = (lo >> 21) & 3u;
                    vu->r_reg = 0x3F800000u | ((vu->r_reg ^ vu->vf[fs].u[fsf]) & 0x007FFFFFu);
                    return;
                }
                case 0x19u: { /* MFP (bits[10:6]=0x19, fn=0x3C -> 0x67C) */
                    float p4[4] = { vu->p, vu->p, vu->p, vu->p };
                    vu_write_vf(vu, ft, dest, p4);
                    return;
                }
                case 0x1Au: /* XTOP (bits[10:6]=0x1A, fn=0x3C -> 0x6BC) */
                    vu_write_vi(vu, it, vu->top);
                    return;
                case 0x3Au: /* XITOP (bits[10:6]=0x1A, fn=0x3D -> 0x6BD) */
                    vu_write_vi(vu, it, vu->itop);
                    return;
                case 0x1Bu: /* XGKICK (bits[10:6]=0x1B, fn=0x3C -> 0x6FC) */
                    vu->xgkicks_issued++;
                    if (vu->xgkick_cb) {
                        vu->xgkick_cb(vu, vu->vi[is] & 0x3FFu, vu->xgkick_user);
                    }
                    return;
                case 0x1Cu: { /* ESADD P, fs (x^2 + y^2 + z^2) */
                    const float *v = vu->vf[fs].f;
                    vu->p = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
                    return;
                }
                case 0x3Cu: { /* ERSADD P, fs (1 / (x^2 + y^2 + z^2)) */
                    const float *v = vu->vf[fs].f;
                    float d = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
                    vu->p = (d == 0.0f) ? 3.4e38f : (1.0f / d);
                    return;
                }
                case 0x5Cu: { /* ELENG P, fs (sqrt(x^2 + y^2 + z^2)) */
                    const float *v = vu->vf[fs].f;
                    vu->p = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
                    return;
                }
                case 0x7Cu: { /* ERLENG P, fs (1 / sqrt(x^2 + y^2 + z^2)) */
                    const float *v = vu->vf[fs].f;
                    float d = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
                    vu->p = (d == 0.0f) ? 3.4e38f : (1.0f / d);
                    return;
                }
                case 0x1Du: /* EATANxy P, fs */
                    vu->p = atan2f(vu->vf[fs].f[1], vu->vf[fs].f[0]);
                    return;
                case 0x3Du: /* EATANxz P, fs */
                    vu->p = atan2f(vu->vf[fs].f[2], vu->vf[fs].f[0]);
                    return;
                case 0x5Du: { /* ESUM P, fs */
                    const float *v = vu->vf[fs].f;
                    vu->p = v[0] + v[1] + v[2] + v[3];
                    return;
                }
                case 0x7Du: { /* ERCPR P, fs.fsf */
                    float d = vu->vf[fs].f[(lo >> 21) & 3u];
                    vu->p = (d == 0.0f) ? 3.4e38f : (1.0f / d);
                    return;
                }
                case 0x1Eu: /* ESQRT P, fs.fsf */
                    vu->p = sqrtf(fabsf(vu->vf[fs].f[(lo >> 21) & 3u]));
                    return;
                case 0x3Eu: { /* ERSQRT P, fs.fsf */
                    float d = sqrtf(fabsf(vu->vf[fs].f[(lo >> 21) & 3u]));
                    vu->p = (d == 0.0f) ? 3.4e38f : (1.0f / d);
                    return;
                }
                case 0x5Eu: /* ESIN P, fs.fsf */
                    vu->p = sinf(vu->vf[fs].f[(lo >> 21) & 3u]);
                    return;
                case 0x7Eu: /* WAITP (bits[10:6]=0x1E, fn=0x3F -> 0x7BF) */
                    return;
                case 0x1Fu: /* EATAN P, fs.fsf */
                    vu->p = atanf(vu->vf[fs].f[(lo >> 21) & 3u]);
                    return;
                case 0x3Fu: /* EEXP P, fs.fsf */
                    vu->p = expf(-vu->vf[fs].f[(lo >> 21) & 3u]);
                    return;
                default:
                    return;
            }
        }

        switch (fn) {
            case 0x30u: /* IADD */
                vu_write_vi(vu, id, (uint16_t)(vu->vi[is] + vu->vi[it]));
                return;
            case 0x31u: /* ISUB */
                vu_write_vi(vu, id, (uint16_t)(vu->vi[is] - vu->vi[it]));
                return;
            case 0x32u: /* IADDI */
                vu_write_vi(vu, it, (uint16_t)(vu->vi[is] + sign_ext_5(fd)));
                return;
            case 0x34u: /* IAND */
                vu_write_vi(vu, id, (uint16_t)(vu->vi[is] & vu->vi[it]));
                return;
            case 0x35u: /* IOR */
                vu_write_vi(vu, id, (uint16_t)(vu->vi[is] | vu->vi[it]));
                return;
            default:
                return;
        }
    }

    /* Non-0x40 Lower opcodes: load/store, immediate int, flags, branches */
    int16_t imm11 = sign_ext_11(lo);
    uint16_t imm15 = (uint16_t)((lo & 0x7FFu) | (((lo >> 21) & 0xFu) << 11));
    uint32_t imm24 = lo & 0x00FFFFFFu;

    switch (top_op) {
        case 0x00u: { /* LQ */
            uint32_t a = (uint32_t)((int32_t)vu->vi[is] + imm11) & 0x3FFu;
            vu_write_vf_u32(vu, ft, dest, vu->data[a].u);
            break;
        }
        case 0x01u: { /* SQ */
            uint32_t a = (uint32_t)((int32_t)vu->vi[it] + imm11) & 0x3FFu;
            for (int l = 0; l < 4; ++l) {
                if (dest & (1u << (3 - l))) vu->data[a].u[l] = vu->vf[fs].u[l];
            }
            break;
        }
        case 0x04u: { /* ILW */
            uint32_t a = (uint32_t)((int32_t)vu->vi[is] + imm11) & 0x3FFu;
            for (int l = 0; l < 4; ++l) {
                if (dest & (1u << (3 - l))) {
                    vu_write_vi(vu, it, (uint16_t)(vu->data[a].u[l] & 0xFFFFu));
                    break;
                }
            }
            break;
        }
        case 0x05u: { /* ISW */
            uint32_t a = (uint32_t)((int32_t)vu->vi[is] + imm11) & 0x3FFu;
            for (int l = 0; l < 4; ++l) {
                if (dest & (1u << (3 - l))) vu->data[a].u[l] = (uint32_t)vu->vi[it];
            }
            break;
        }
        case 0x08u: /* IADDIU */
            vu_write_vi(vu, it, (uint16_t)(vu->vi[is] + imm15));
            break;
        case 0x09u: /* ISUBIU */
            vu_write_vi(vu, it, (uint16_t)(vu->vi[is] - imm15));
            break;
        case 0x10u: /* FCEQ */
            vu_write_vi(vu, 1u, ((vu->clip_flags & 0x00FFFFFFu) == imm24) ? 1u : 0u);
            break;
        case 0x11u: /* FCSET */
            vu->clip_flags = imm24;
            break;
        case 0x12u: /* FCAND */
            vu_write_vi(vu, 1u, ((vu->clip_flags & imm24) != 0u) ? 1u : 0u);
            break;
        case 0x13u: /* FCOR */
            vu_write_vi(vu, 1u, (((vu->clip_flags | imm24) & 0x00FFFFFFu) == 0x00FFFFFFu) ? 1u : 0u);
            break;
        case 0x14u: /* FSEQ */
            vu_write_vi(vu, it, ((vu->status_flags & 0xFFFu) == (imm15 & 0xFFFu)) ? 1u : 0u);
            break;
        case 0x15u: /* FSSET */
            vu->status_flags = (uint16_t)((vu->status_flags & 0x3Fu) | (imm15 & 0xFC0u));
            break;
        case 0x16u: /* FSAND */
            vu_write_vi(vu, it, (uint16_t)(vu->status_flags & imm15));
            break;
        case 0x17u: /* FSOR */
            vu_write_vi(vu, it, (uint16_t)(vu->status_flags | imm15));
            break;
        case 0x18u: /* FMEQ */
            vu_write_vi(vu, it, (vu->mac_flags == vu->vi[is]) ? 1u : 0u);
            break;
        case 0x1Au: /* FMAND */
            vu_write_vi(vu, it, (uint16_t)(vu->mac_flags & vu->vi[is]));
            break;
        case 0x1Cu: /* FCGET */
            vu_write_vi(vu, it, (uint16_t)(vu->clip_flags & 0xFFFu));
            break;
        case 0x20u: /* B */
            br->take_branch = true;
            br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            break;
        case 0x21u: /* BAL */
            vu_write_vi(vu, it, (uint16_t)((next_pc + 1u) & 0x7FFu));
            br->take_branch = true;
            br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            break;
        case 0x24u: /* JR */
            br->take_branch = true;
            br->branch_target = (uint16_t)(vu->vi[is] & 0x7FFu);
            break;
        case 0x25u: { /* JALR (read target before writing link reg in case it == is) */
            uint16_t tgt = (uint16_t)(vu->vi[is] & 0x7FFu);
            vu_write_vi(vu, it, (uint16_t)((next_pc + 1u) & 0x7FFu));
            br->take_branch = true;
            br->branch_target = tgt;
            break;
        }
        case 0x28u: /* IBEQ */
            if (vu->vi[is] == vu->vi[it]) {
                br->take_branch = true;
                br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            }
            break;
        case 0x29u: /* IBNE */
            if (vu->vi[is] != vu->vi[it]) {
                br->take_branch = true;
                br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            }
            break;
        case 0x2Cu: /* IBLTZ */
            if ((int16_t)vu->vi[is] < 0) {
                br->take_branch = true;
                br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            }
            break;
        case 0x2Du: /* IBGTZ */
            if ((int16_t)vu->vi[is] > 0) {
                br->take_branch = true;
                br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            }
            break;
        case 0x2Eu: /* IBLEZ */
            if ((int16_t)vu->vi[is] <= 0) {
                br->take_branch = true;
                br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            }
            break;
        case 0x2Fu: /* IBGEZ */
            if ((int16_t)vu->vi[is] >= 0) {
                br->take_branch = true;
                br->branch_target = (uint16_t)((next_pc + imm11) & 0x7FFu);
            }
            break;
        default:
            break;
    }
}

/* ---------------- Main VU1 Dual-Issue Run Loop ---------------- */

int ps2_vu1_run(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles) {
    if (!vu) return -1;

    uint16_t pc = start_pc & 0x7FFu;
    bool e_pending = false;
    bool branch_pending = false;
    uint16_t branch_target = 0;
    const uint64_t *code = vu->code;
    uint64_t executed = vu->insns_executed;

    for (uint32_t cyc = 0; cyc < max_cycles; ++cyc) {
        uint64_t insn = code[pc];
        uint32_t lo   = (uint32_t)(insn & 0xFFFFFFFFu);
        uint32_t up   = (uint32_t)(insn >> 32);

        bool i_bit = ((up >> 31) & 1u) != 0u;
        bool e_bit = ((up >> 30) & 1u) != 0u;
        bool t_bit = ((up >> 27) & 1u) != 0u;

        uint16_t next_pc = (uint16_t)((pc + 1u) & 0x7FFu);

        /* 0. Hardware WAITQ stalls before the paired Upper instruction executes,
         *    so `mulq/addq | waitq` immediately observes the newly finished Q! */
        if (!i_bit && (lo & 0xFE0007FFu) == 0x800003BFu && vu->q_delay > 0u) {
            vu->q = vu->q_pending;
            vu->q_delay = 0u;
        }

        /* 1. Compute Upper instruction from pre-cycle register state (fast-path NOP!) */
        vu_upper_res_t ures;
        ures.has_vf_write  = false;
        ures.is_int_write  = false;
        ures.has_acc_write = false;
        ures.update_mac    = false;
        ures.vf_reg        = 0u;
        ures.vf_mask       = 0u;
        ures.acc_mask      = 0u;
        if ((up & 0x07FFFFFFu) != 0x000002FFu) {
            exec_upper(vu, up, &ures);
        }

        /* 2. Execute Lower instruction (or LOI when I-bit is set; fast-path NOP!) */
        vu_branch_t br;
        br.take_branch = false;
        if (i_bit) {
            vu->i_reg = lo;
        } else if (lo != 0x8000033Cu) {
            exec_lower(vu, lo, next_pc, &br);
        }

        /* 3. Commit Upper results (preserving simultaneous dual-issue semantics) */
        if (ures.has_vf_write) {
            if (ures.is_int_write) {
                vu_write_vf_u32(vu, ures.vf_reg, ures.vf_mask, ures.vf_u);
            } else {
                vu_write_vf(vu, ures.vf_reg, ures.vf_mask, ures.vf_f);
                if (ures.update_mac) {
                    vu_update_mac_flags(vu, ures.vf_mask, ures.vf_f);
                }
            }
        }
        if (ures.has_acc_write) {
            vu_write_acc(vu, ures.acc_mask, ures.acc_f);
            if (ures.update_mac) {
                vu_update_mac_flags(vu, ures.acc_mask, ures.acc_f);
            }
        }

        /* 3b. Advance in-flight DIV/SQRT/RSQRT Q-pipeline by 1 cycle */
        if (vu->q_delay > 0u) {
            if (--vu->q_delay == 0u) {
                vu->q = vu->q_pending;
            }
        }

        executed++;

        /* 4. Advance PC with 1-slot delay semantics for branch and E-bit */
        if (e_pending) {
            if (vu->q_delay > 0u) {
                vu->q = vu->q_pending;
                vu->q_delay = 0u;
            }
            vu->pc = next_pc;
            vu->insns_executed = executed;
            return 0; /* Clean E-bit termination after delay slot */
        }
        if (branch_pending) {
            pc = branch_target;
            branch_pending = false;
        } else {
            pc = next_pc;
        }

        if (br.take_branch) {
            branch_pending = true;
            branch_target = br.branch_target;
        }
        if (e_bit || t_bit) {
            e_pending = true;
        }
    }
    vu->pc = pc;
    vu->insns_executed = executed;
#if !defined(__SPU__)
    {
        static uint32_t vu_timeout_log = 0;
        if (vu_timeout_log < 8u) {
            vu_timeout_log++;
            extern void ps2cell_log(const char *fmt, ...);
            uint64_t ins0 = vu->code[vu->pc & 0x7FFu];
            uint64_t ins1 = vu->code[(vu->pc + 1u) & 0x7FFu];
            uint64_t insp = vu->code[(vu->pc - 1u) & 0x7FFu];
            ps2cell_log("  [VU1 TIMEOUT #%u] start=0x%03x stuck=0x%03x top=0x%x itop=0x%x "
                        "prev=%08x:%08x cur=%08x:%08x next=%08x:%08x\n",
                        vu_timeout_log, start_pc, vu->pc, vu->top, vu->itop,
                        (uint32_t)(insp >> 32), (uint32_t)insp,
                        (uint32_t)(ins0 >> 32), (uint32_t)ins0,
                        (uint32_t)(ins1 >> 32), (uint32_t)ins1);
            ps2cell_log("    vi[1..15]=%x %x %x %x %x %x %x %x %x %x %x %x %x %x %x\n",
                        vu->vi[1], vu->vi[2], vu->vi[3], vu->vi[4], vu->vi[5],
                        vu->vi[6], vu->vi[7], vu->vi[8], vu->vi[9], vu->vi[10],
                        vu->vi[11], vu->vi[12], vu->vi[13], vu->vi[14], vu->vi[15]);
        }
    }
#endif
    return -1; /* Cycle budget exceeded */
}
