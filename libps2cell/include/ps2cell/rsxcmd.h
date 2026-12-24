#ifndef PS2CELL_RSXCMD_H
#define PS2CELL_RSXCMD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Inline NV40 / RSX command-stream builder modeled on fzgx-ps3/ps3/gx/rsxcmd.h.
 * Eliminates librsx per-call stack-frame overhead (~40 insns per 2-word method)
 * and supplies methods/enums missing from stock PSL1GHT (e.g. 0x1738 base offset). */

/* NV40TCL methods (subchannel 0) */
#define PS2CELL_NV40_METHOD(m, n)      ((((uint32_t)(n)) << 18) | ((uint32_t)(m)))
#define PS2CELL_NV40_NOP               0x00000100u
#define PS2CELL_NV40_LINE_WIDTH        0x00000380u
#define PS2CELL_NV40_VERTEX_BASE_OFS   0x00001738u /* Missing in PSL1GHT nv40.h! */
#define PS2CELL_NV40_DRAW_ARRAYS       0x00001814u
#define PS2CELL_NV40_BEGIN_END         0x00001808u

/* Complete RSX vertex data type enumeration (PSL1GHT only names F32 and U8!) */
typedef enum ps2cell_rsx_vtx_type {
    PS2CELL_VTX_S16_NORM = 1,
    PS2CELL_VTX_F32      = 2,
    PS2CELL_VTX_F16      = 3,
    PS2CELL_VTX_U8_NORM  = 4,
    PS2CELL_VTX_S16      = 5,
    PS2CELL_VTX_S32K     = 6, /* Packed 11:11:10 normalized */
    PS2CELL_VTX_U8       = 7  /* Unnormalized u8 */
} ps2cell_rsx_vtx_type_t;

/* Real-PS3 RSX hardware invariant (proven in fzgx-ps3):
 * RSX clears whole 64-line blocks; render targets whose height is not a multiple of 64
 * overrun adjacent VRAM allocations (such as fragment programs) on real hardware! */
static inline uint32_t ps2cell_rsx_pad_height(uint32_t height) {
    return (height + 63u) & ~63u;
}

/* Inline method writers: caller reserves space once, then passes `uint32_t *p`. */
static inline uint32_t *ps2cell_rsx_set_vertex_base_offset(uint32_t *p, uint32_t offset) {
    p[0] = PS2CELL_NV40_METHOD(PS2CELL_NV40_VERTEX_BASE_OFS, 1);
    p[1] = offset;
    return p + 2;
}

static inline uint32_t *ps2cell_rsx_set_line_width(uint32_t *p, uint32_t fixed_6_3) {
    if (fixed_6_3 > 0x1FFu) {
        fixed_6_3 = 0x1FFu;
    }
    p[0] = PS2CELL_NV40_METHOD(PS2CELL_NV40_LINE_WIDTH, 1);
    p[1] = fixed_6_3;
    return p + 2;
}

static inline uint32_t *ps2cell_rsx_begin_end(uint32_t *p, uint32_t prim_type) {
    p[0] = PS2CELL_NV40_METHOD(PS2CELL_NV40_BEGIN_END, 1);
    p[1] = prim_type;
    return p + 2;
}

static inline uint32_t *ps2cell_rsx_draw_arrays(uint32_t *p, uint32_t first, uint32_t count) {
    /* NV40 DRAW_ARRAYS encodes ((count - 1) << 24) | first for chunks up to 256 verts. */
    while (count > 0) {
        uint32_t chunk = (count > 256u) ? 256u : count;
        p[0] = PS2CELL_NV40_METHOD(PS2CELL_NV40_DRAW_ARRAYS, 1);
        p[1] = ((chunk - 1u) << 24) | (first & 0x00FFFFFFu);
        p += 2;
        first += chunk;
        count -= chunk;
    }
    return p;
}

/* Self-check helper used by host test suite to validate inline command generation. */
int ps2cell_rsxcmd_selftest(void);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_RSXCMD_H */
