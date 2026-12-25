#ifndef PS2CELL_GS_STATE_RSX_H
#define PS2CELL_GS_STATE_RSX_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Clean-room PS2 GS -> RSX/NV40 Hardware State Translator.
 * Solves PS2 GS alpha blending (A - B) * C + D, Solid-Draw Blend Elision
 * (proven major 1080p bandwidth win in fzgx-ps3), reversed-Z depth test,
 * and texture sampling/clamp translation. Tested deterministically on host PPC64! */

/* Hardware-agnostic blend equations & factors matching RSX / OpenGL enums */
enum {
    PS2_RSX_FUNC_ADD              = 0x8006,
    PS2_RSX_FUNC_SUBTRACT         = 0x800A,
    PS2_RSX_FUNC_REVERSE_SUBTRACT = 0x800B
};

enum {
    PS2_RSX_ZERO                  = 0x0000,
    PS2_RSX_ONE                   = 0x0001,
    PS2_RSX_SRC_ALPHA             = 0x0302,
    PS2_RSX_ONE_MINUS_SRC_ALPHA   = 0x0303,
    PS2_RSX_DST_ALPHA             = 0x0304,
    PS2_RSX_ONE_MINUS_DST_ALPHA   = 0x0305,
    PS2_RSX_CONST_COLOR           = 0x8001,
    PS2_RSX_ONE_MINUS_CONST_COLOR = 0x8002
};

enum {
    PS2_RSX_NEVER    = 0x0200,
    PS2_RSX_LESS     = 0x0201,
    PS2_RSX_EQUAL    = 0x0202,
    PS2_RSX_LEQUAL   = 0x0203,
    PS2_RSX_GREATER  = 0x0204,
    PS2_RSX_NOTEQUAL = 0x0205,
    PS2_RSX_GEQUAL   = 0x0206,
    PS2_RSX_ALWAYS   = 0x0207
};

typedef struct ps2_rsx_blend_state {
    bool     blend_enable;
    bool     solid_elided;   /* True when ABE=1 was safely elided to opaque (Cs) */
    uint16_t eq_rgb;
    uint16_t src_rgb;
    uint16_t dst_rgb;
    uint8_t  fix_alpha;      /* Constant color alpha (0..255, PS2 0x80 == 1.0 -> 0xFF) */
} ps2_rsx_blend_state_t;

typedef struct ps2_rsx_depth_state {
    bool     depth_test_enable;
    bool     depth_write_enable;
    uint16_t depth_func;
} ps2_rsx_depth_state_t;

/* Translate PS2 GS PRIM.ABE + ALPHA_1/2 register -> RSX blend state. */
void ps2_gs_translate_blend(uint64_t prim, uint64_t alpha_reg, ps2_rsx_blend_state_t *out);

/* Translate PS2 GS TEST_1/2 + ZBUF_1/2 -> RSX depth test & write mask. */
void ps2_gs_translate_depth(uint64_t test_reg, uint64_t zbuf_reg, ps2_rsx_depth_state_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_GS_STATE_RSX_H */
