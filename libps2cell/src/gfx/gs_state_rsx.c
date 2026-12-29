/* Clean-Room PS2 GS -> NV40 RSX Blend & Depth State Translator. */

#include "ps2cell/gs_state_rsx.h"

#include <string.h>

static uint16_t gs_c_to_src_factor(uint32_t c, uint32_t fix) {
    switch (c) {
        case 0u: return PS2_RSX_SRC_ALPHA;
        case 1u: return PS2_RSX_DST_ALPHA;
        case 2u: return (fix >= 0x80u) ? PS2_RSX_ONE : PS2_RSX_CONST_COLOR; /* FIX */
        default: return PS2_RSX_ONE;
    }
}

static uint16_t gs_c_to_inv_factor(uint32_t c, uint32_t fix) {
    switch (c) {
        case 0u: return PS2_RSX_ONE_MINUS_SRC_ALPHA;
        case 1u: return PS2_RSX_ONE_MINUS_DST_ALPHA;
        case 2u: return (fix >= 0x80u) ? PS2_RSX_ZERO : PS2_RSX_ONE_MINUS_CONST_COLOR;
        default: return PS2_RSX_ZERO;
    }
}

void ps2_gs_translate_blend(uint64_t prim, uint64_t alpha_reg, ps2_rsx_blend_state_t *out) {
    memset(out, 0, sizeof(*out));
    out->eq_rgb  = PS2_RSX_FUNC_ADD;
    out->src_rgb = PS2_RSX_ONE;
    out->dst_rgb = PS2_RSX_ZERO;

    bool abe = ((prim >> 6) & 1u) != 0u;
    if (!abe) {
        out->blend_enable = false;
        return;
    }

    /* PS2 ALPHA register: (A - B) * C + D
     * A, B, D: 0 = Cs (source), 1 = Cd (dest), 2 = 0 (zero)
     * C:       0 = As (src alpha), 1 = Ad (dst alpha), 2 = FIX (bits 39:32, 0x80 = 1.0) */
    uint32_t a   = (uint32_t)((alpha_reg >> 0) & 3u);
    uint32_t b   = (uint32_t)((alpha_reg >> 2) & 3u);
    uint32_t c   = (uint32_t)((alpha_reg >> 4) & 3u);
    uint32_t d   = (uint32_t)((alpha_reg >> 6) & 3u);
    uint32_t fix = (uint32_t)((alpha_reg >> 32) & 0xFFu);

    /* Convert PS2 0x80 == 1.0 FIX into RSX 0..255 constant blend color */
    uint32_t fix_scaled = (fix >= 0x80u) ? 255u : ((fix * 255u) / 128u);
    out->fix_alpha = (uint8_t)fix_scaled;

    /* Solid-Draw Blend Elision (fzgx-ps3 1080p bandwidth optimization):
     * If A == B and D == 0 (Cs), result is always pure Cs -> disable RSX blend!
     * Also if A == 0 (Cs), B == 2 (0), C == 2 (FIX >= 0x80), D == 2 (0) -> pure Cs! */
    if ((a == b && d == 0u) || (a == 0u && b == 2u && c == 2u && fix >= 0x80u && d == 2u)) {
        out->blend_enable = false;
        out->solid_elided = true;
        return;
    }

    out->blend_enable = true;

    if (a == 0u && b == 1u && d == 1u) {
        /* (Cs - Cd) * C + Cd = Cs * C + Cd * (1 - C) — standard alpha blend */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = gs_c_to_src_factor(c, fix);
        out->dst_rgb = gs_c_to_inv_factor(c, fix);
    } else if (a == 1u && b == 0u && d == 0u) {
        /* (Cd - Cs) * C + Cs = Cs * (1 - C) + Cd * C */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = gs_c_to_inv_factor(c, fix);
        out->dst_rgb = gs_c_to_src_factor(c, fix);
    } else if (a == 0u && b == 2u && d == 1u) {
        /* Cs * C + Cd — additive glow / particles / dest-alpha flare */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = gs_c_to_src_factor(c, fix);
        out->dst_rgb = PS2_RSX_ONE;
    } else if (a == 2u && b == 0u && d == 1u) {
        /* Cd - Cs * C — subtractive shadow / darkening */
        out->eq_rgb  = PS2_RSX_FUNC_REVERSE_SUBTRACT;
        out->src_rgb = gs_c_to_src_factor(c, fix);
        out->dst_rgb = PS2_RSX_ONE;
    } else if (a == 1u && b == 0u && d == 2u) {
        /* (Cd - Cs) * C — PS2 subtractive & sub-modulate-alpha blend */
        out->eq_rgb  = PS2_RSX_FUNC_REVERSE_SUBTRACT;
        out->src_rgb = gs_c_to_src_factor(c, fix);
        out->dst_rgb = gs_c_to_src_factor(c, fix);
    } else if (a == 1u && b == 2u && d == 2u) {
        /* Cd * C — multiplicative darkening / blob shadows */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = PS2_RSX_ZERO;
        out->dst_rgb = gs_c_to_src_factor(c, fix);
    } else if (a == 0u && b == 1u && d == 2u) {
        /* (Cs - Cd) * C */
        out->eq_rgb  = PS2_RSX_FUNC_SUBTRACT;
        out->src_rgb = gs_c_to_src_factor(c, fix);
        out->dst_rgb = gs_c_to_src_factor(c, fix);
    } else if (a == 1u && b == 2u && d == 0u) {
        /* Cs + Cd * C — motion blur / framebuffer accumulation */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = PS2_RSX_ONE;
        out->dst_rgb = gs_c_to_src_factor(c, fix);
    } else if (a == 2u && b == 1u && d == 0u) {
        /* Cs - Cd * C */
        out->eq_rgb  = PS2_RSX_FUNC_SUBTRACT;
        out->src_rgb = PS2_RSX_ONE;
        out->dst_rgb = gs_c_to_src_factor(c, fix);
    } else if (a == 0u && b == 2u && d == 2u) {
        /* Cs * C (e.g. fixed-factor or source-alpha scaling with zero dest) */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = gs_c_to_src_factor(c, fix);
        out->dst_rgb = PS2_RSX_ZERO;
    } else if (a == b && d == 1u) {
        /* Pure Cd (no-op write) */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = PS2_RSX_ZERO;
        out->dst_rgb = PS2_RSX_ONE;
    } else if (a == b && d == 2u) {
        /* Pure 0 (black clear) */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = PS2_RSX_ZERO;
        out->dst_rgb = PS2_RSX_ZERO;
    } else {
        /* Safe standard alpha fallback */
        out->eq_rgb  = PS2_RSX_FUNC_ADD;
        out->src_rgb = PS2_RSX_SRC_ALPHA;
        out->dst_rgb = PS2_RSX_ONE_MINUS_SRC_ALPHA;
    }
}

void ps2_gs_translate_depth(uint64_t test_reg, uint64_t zbuf_reg, ps2_rsx_depth_state_t *out) {
    memset(out, 0, sizeof(*out));
    bool zte  = ((test_reg >> 16) & 1u) != 0u;
    uint32_t ztst = (uint32_t)((test_reg >> 17) & 3u);
    bool zmsk = ((zbuf_reg >> 32) & 1u) != 0u; /* ZMSK=1 disables depth writes */

    out->depth_test_enable  = zte;
    out->depth_write_enable = zte && !zmsk;

    switch (ztst) {
        case 0u: out->depth_func = PS2_RSX_NEVER;   break;
        case 1u: out->depth_func = PS2_RSX_ALWAYS;  break;
        case 2u: out->depth_func = PS2_RSX_GEQUAL;  break; /* Standard PS2 reversed-Z! */
        case 3u: out->depth_func = PS2_RSX_GREATER; break;
        default: out->depth_func = PS2_RSX_GEQUAL;  break;
    }
}
