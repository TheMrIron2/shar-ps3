#include "ps2cell/rsxcmd.h"
#include "sce/libgraph.h"

static volatile uint64_t g_gs_pmode = 0;

volatile uint64_t *ps2cell_gs_pmode_reg(void) {
    return &g_gs_pmode;
}

void sceGsResetGraph(int16_t mode, int16_t inter, int16_t omode, int16_t ffmode) {
    (void)mode;
    (void)inter;
    (void)omode;
    (void)ffmode;
}

void sceGsResetPath(void) {}

int sceGsSyncV(int mode) {
    (void)mode;
    return 0;
}

int sceGsSyncPath(int mode, uint16_t timeout) {
    (void)mode;
    (void)timeout;
    return 0;
}

int sceGsSetHalfOffset(sceGsDrawEnv1 *draw, int16_t centerx, int16_t centery, int16_t halfoffset) {
    (void)draw;(void)centerx;(void)centery;(void)halfoffset;
    return 0;
}

void sceGsSetDefDBuff(sceGsDBuff *db, int16_t psm, int16_t w, int16_t h,
                      int16_t ztest, int16_t zpsm, int16_t clear) {
    (void)db;(void)psm;(void)w;(void)h;(void)ztest;(void)zpsm;(void)clear;
}

void sceGsSwapDBuff(sceGsDBuff *db, int id) {
    (void)db;(void)id;
}

int sceGsSetDefAlphaEnv(sceGsAlphaEnv *ae, int16_t pabe) {
    (void)ae;(void)pabe;
    return (int)(sizeof(sceGsAlphaEnv) / 16u);
}

int ps2cell_rsxcmd_selftest(void) {
    uint32_t buf[32];
    uint32_t *p = buf;

    /* 1. Verify 64-line real-PS3 render-target height padding */
    if (ps2cell_rsx_pad_height(448)  != 448u)  return -1;
    if (ps2cell_rsx_pad_height(480)  != 512u)  return -2;
    if (ps2cell_rsx_pad_height(720)  != 768u)  return -3;
    if (ps2cell_rsx_pad_height(1080) != 1088u) return -4;

    /* 2. Verify NV40 method 0x1738 Vertex Data Base Offset encoding */
    p = ps2cell_rsx_set_vertex_base_offset(p, 0x00123400u);
    if (buf[0] != 0x00041738u || buf[1] != 0x00123400u) return -5;

    /* 3. Verify NV40 line width clamp to 0x1FF */
    p = ps2cell_rsx_set_line_width(p, 0x999u);
    if (buf[2] != 0x00040380u || buf[3] != 0x000001FFu) return -6;

    /* 4. Verify DRAW_ARRAYS chunking > 256 vertices */
    uint32_t *draw_start = p;
    p = ps2cell_rsx_draw_arrays(p, 10u, 300u);
    if ((p - draw_start) != 4) return -7;
    /* First chunk: 256 verts from 10 -> ((255 << 24) | 10) */
    if (draw_start[0] != 0x00041814u || draw_start[1] != ((255u << 24) | 10u)) return -8;
    /* Second chunk: 44 verts from 266 -> ((43 << 24) | 266) */
    if (draw_start[2] != 0x00041814u || draw_start[3] != ((43u << 24) | 266u)) return -9;

    return 0;
}
