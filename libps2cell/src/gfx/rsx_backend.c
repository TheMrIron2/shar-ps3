/* libps2cell Real-Hardware RSX Display, Tiled/ZCull Surface Manager & GS Draw Backend.
 * Enforces all real-PS3 RSX hardware invariants (learned from fzgx-ps3):
 *   1. 64-line render-target height padding (prevents RSX clear-block VRAM overrun!).
 *   2. Tiled GDDR3 VRAM color + Z24S8 compressed depth + ZCull binding.
 *   3. Zero-copy triple-buffered scanout pool + post-flip surface/viewport rebind.
 *   4. 64 MB RSX-mapped Main Memory (GCM_LOCATION_CELL) texture & dynamic vertex pool.
 *   5. Solid-draw blend elision, PS2 0x80=1.0 color scaling, and 16x Anisotropic Filtering.
 *   6. Clean tiled/ZCull teardown before XMB exit. */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/gs_state_rsx.h"
#include "ps2cell/mem.h"
#include "ps2cell/overlay.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/rsxcmd.h"

#include <string.h>

#if defined(PS2CELL_PS3)
#include <rsx/gcm_sys.h>
#include <rsx/rsx.h>
#include <sysutil/video.h>
#include <malloc.h>
#include <unistd.h>

extern void ps2cell_ps3_poll_overlay_pad(void);

/* Embedded rsx-cgc NV40 GS vertex & fragment programs (via bin2s -a 128) */
extern const uint8_t gs_base_vpo[];
extern const uint8_t gs_base_fpo[];

#define RSX_CMD_SIZE          (4u * 1024u * 1024u)
#define RSX_MAIN_POOL_SIZE    (64u * 1024u * 1024u)
/* 20 MB vertex ring holds ~655k expanded vertices (plus flip-label wrap guard so
 * triple-buffered RSX can NEVER read overwritten vertex ring memory while driving!) */
#define RSX_VTX_RING_SIZE     (20u * 1024u * 1024u - 128u)
#define RSX_DUMMY_TEX_OFS     (20u * 1024u * 1024u - 128u)
#define RSX_FMV_TEX_W         640u
#define RSX_FMV_TEX_H         448u
#define RSX_FMV_TEX_PITCH     (RSX_FMV_TEX_W * 4u) /* 2560 B (>= 64 B RSX linear pitch floor) */
#define RSX_FMV_TEX_SIZE      (RSX_FMV_TEX_PITCH * RSX_FMV_TEX_H)
#define RSX_FMV_TEX_OFS       (20u * 1024u * 1024u)
#define RSX_OSD_TEX_PITCH     (PS2CELL_OSD_TEX_W * 4u)
#define RSX_OSD_TEX_SIZE      (RSX_OSD_TEX_PITCH * PS2CELL_OSD_TEX_H)
#define RSX_OSD_TEX0_OFS      (RSX_FMV_TEX_OFS + ((RSX_FMV_TEX_SIZE + 127u) & ~127u))
#define RSX_OSD_TEX1_OFS      (RSX_OSD_TEX0_OFS + ((RSX_OSD_TEX_SIZE + 127u) & ~127u))
#define RSX_TEX_POOL_START    (RSX_OSD_TEX1_OFS + ((RSX_OSD_TEX_SIZE + 127u) & ~127u))
#define RSX_NUM_BUFFERS       3u
#define RSX_LABEL_FLIP        64u
#define RSX_TEX_CACHE_SLOTS   512u
#define RSX_CONTENT_SETS      512u
#define RSX_CONTENT_WAYS      4u
#define RSX_FP_RING_SLOTS     512u

/* Zero-repack RSX vertex format: matches ps2_gs_vertex_t layout byte-for-byte!
 *   +0 : x, y, z (3 x F32)
 *   +12: s, t, q (3 x F32)
 *   +24: r, g, b, a (4 x U8)
 *   +28: fog, prim_type, ctxt, flags (4 B metadata ignored by RSX VP) */
typedef ps2_gs_vertex_t rsx_gs_vtx_t;
_Static_assert(sizeof(rsx_gs_vtx_t) == 32u, "rsx_gs_vtx_t must be 32 B");
_Static_assert(offsetof(rsx_gs_vtx_t, s) == 12u, "rsx_gs_vtx_t.s offset");
_Static_assert(offsetof(rsx_gs_vtx_t, r) == 24u, "rsx_gs_vtx_t.r offset");

typedef struct rsx_tex_slot {
    uint64_t key_tex0;
    uint32_t tbp_gen;
    uint32_t cbp_gen;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;
    uint32_t main_offset;
    uint32_t valid;
} rsx_tex_slot_t;

typedef struct rsx_content_slot {
    uint64_t content_hash;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;
    uint32_t main_offset;
    uint32_t valid;
} rsx_content_slot_t;

static gcmContextData *g_rsx_ctx = NULL;
static void           *g_cmd_mem = NULL;
static uint8_t        *g_main_pool = NULL;
static uint32_t        g_main_pool_ofs = 0;
static uint32_t        g_vtx_cursor = 0;
static uint32_t        g_tex_alloc_cursor = RSX_TEX_POOL_START;
static uint32_t        g_draws_this_frame = 0u;
static uint32_t        g_last_fmv_fbp     = 0xFFFFFFFFu;
static uint32_t        g_seen_fb_tbp[2]   = { 0xFFFFFFFFu, 0xFFFFFFFFu };
#define RSX_MAX_OFFSCREEN_RTS 8u
static uint32_t        g_offscreen_rt_tbp[RSX_MAX_OFFSCREEN_RTS];
static uint32_t        g_offscreen_rt_cnt = 0u;

static uint32_t        g_disp_w = 1280u;
static uint32_t        g_disp_h = 720u;
static uint32_t        g_fb_w = 1280u;
static uint32_t        g_fb_h = 720u;
static uint32_t        g_fb_h_padded = 768u;
static uint32_t        g_color_pitch = 0;
static uint32_t        g_depth_pitch = 0;
static bool            g_direct_scanout = true;

static void           *g_color_ptr[RSX_NUM_BUFFERS];
static uint32_t        g_color_ofs[RSX_NUM_BUFFERS];
static void           *g_off_color_ptr = NULL;
static uint32_t        g_off_color_ofs = 0;
static void           *g_depth_ptr = NULL;
static uint32_t        g_depth_ofs = 0;
static uint32_t        g_osd_stage[PS2CELL_OSD_TEX_W * PS2CELL_OSD_TEX_H] __attribute__((aligned(128)));
static uint32_t        g_osd_cur_buf = 0u;
static bool            g_osd_uploaded = false;
static uint64_t        g_frame_draw_us_start = 0ULL;
static uint32_t        g_cur_buf = 0;
static volatile uint32_t g_flips_done = 0;
static uint32_t        g_flips_queued = 0;
static uint32_t        g_vtx_wrap_flip = 0;
static uint32_t        g_vblank_flip_hist[2] = { 0u, 0u };
static bool            g_tile_bound[RSX_NUM_BUFFERS + 1u];
static bool            g_zcull_bound = false;
static bool            g_rsx_inited = false;

static void rsx_on_flip(const u32 head) {
    (void)head;
    g_flips_done++;
}

/* Real-PS3 RSX coalesces multiple flips occurring before a single VSync retrace into ONE
 * rsx_on_flip() callback, leaving g_flips_done permanently behind g_flips_queued (causing a
 * 16.7ms synchronous VSync stall on every frame!). Resync from RSX_LABEL_FLIP two retraces
 * behind (proven in fzgx-ps3/ps3/gx/rsxdev_cell.c) so g_flips_done can never drift! */
static void rsx_on_vblank(const u32 head) {
    (void)head;
    uint32_t two_ago = g_vblank_flip_hist[1];
    if ((int32_t)(two_ago - g_flips_done) > 0) {
        g_flips_done = two_ago;
    }
    g_vblank_flip_hist[1] = g_vblank_flip_hist[0];
    g_vblank_flip_hist[0] = *(volatile u32 *)gcmGetLabelAddress(RSX_LABEL_FLIP);
}

static inline uint32_t align_up(uint32_t v, uint32_t a) {
    return (v + a - 1u) & ~(a - 1u);
}

static uint32_t rsx_alloc_vtx_ring(uint32_t vbytes) {
    uint32_t vofs = align_up(g_vtx_cursor, 16u);
    if (vofs + vbytes > RSX_VTX_RING_SIZE) {
        /* Guarantee RSX has retired the frame that previously occupied offset 0 before wrapping */
        if (g_vtx_wrap_flip > g_flips_queued) {
            /* Current single frame exceeded full 20 MB vertex ring: drain RSX synchronously */
            rsxFinish(g_rsx_ctx, 0x56545857u);
        } else if (g_vtx_wrap_flip > 0u) {
            volatile u32 *lbl = (volatile u32 *)gcmGetLabelAddress(RSX_LABEL_FLIP);
            if ((int32_t)(g_vtx_wrap_flip - *lbl) > 0) {
                rsxFlushBuffer(g_rsx_ctx);
                uint64_t tw0 = ps2cell_time_us();
                while ((int32_t)(g_vtx_wrap_flip - *lbl) > 0 && g_rsx_inited) {
                    if (ps2cell_time_us() - tw0 > 2000000ULL) break;
                    usleep(50);
                }
            }
        }
        vofs = 0u;
        g_vtx_wrap_flip = g_flips_queued + 1u;
    } else if (vofs == 0u) {
        g_vtx_wrap_flip = g_flips_queued + 1u;
    }
    g_vtx_cursor = vofs + vbytes;
    return vofs;
}

/* NV40 Shader objects & cached uniform indices */
static const rsxVertexProgram   *g_vp = NULL;
static const rsxFragmentProgram *g_fp = NULL;
static void           *g_vp_ucode = NULL;
static uint8_t        *g_fp_vram = NULL;
static uint32_t        g_fp_vram_ofs = 0;
static uint32_t        g_fp_slot_stride = 1024u;
static uint32_t        g_fp_slot_cursor = 0;
static rsxProgramConst *g_vp_scale_c = NULL;
static rsxProgramConst *g_vp_bias_c  = NULL;
static rsxProgramConst *g_fp_mode_c  = NULL;
static rsxProgramConst *g_fp_tscale_c = NULL;
static rsxProgramAttrib *g_attr_pos = NULL;
static rsxProgramAttrib *g_attr_col = NULL;
static rsxProgramAttrib *g_attr_stq = NULL;
static rsxProgramAttrib *g_fp_tex0  = NULL;

typedef struct rsx_fp_variant {
    f32      mode[4];
    uint32_t vram_ofs;
    uint32_t valid;
} rsx_fp_variant_t;

static rsx_tex_slot_t     g_tex_cache[RSX_TEX_CACHE_SLOTS];
static rsx_content_slot_t g_content_cache[RSX_CONTENT_SETS][RSX_CONTENT_WAYS];
static uint8_t            g_content_rr[RSX_CONTENT_SETS];
static rsx_fp_variant_t   g_fp_variants[RSX_FP_RING_SLOTS];
static uint32_t           g_fp_variant_count = 0u;
static const ps2_gs_t    *g_attached_gs = NULL;
static uint32_t           g_vram_gen_at_flip[512];

/* Per-60-frame RSX backend profiler counters */
static uint32_t g_prof_rsx_frames   = 0u;
static uint32_t g_prof_rsx_draws    = 0u;
static uint32_t g_prof_rsx_l1_hit   = 0u;
static uint32_t g_prof_rsx_c_hit    = 0u;
static uint32_t g_prof_rsx_tex_dec  = 0u;
static uint32_t g_prof_rsx_fp_bind  = 0u;
static uint64_t g_prof_rsx_hash_us  = 0ULL;
static uint64_t g_prof_rsx_dec_us   = 0ULL;
static uint64_t g_prof_rsx_draw_us  = 0ULL;

/* Per-frame RSX state-diff cache (reset on every post-flip rebind) */
static uint32_t g_bound_tex_ofs = 0xFFFFFFFFu;
static uint8_t  g_bound_wrap_s  = 0xFFu;
static uint8_t  g_bound_wrap_t  = 0xFFu;
static uint8_t  g_bound_aniso   = 0xFFu;
static uint32_t g_bound_fp_ofs  = 0xFFFFFFFFu;
static uint32_t g_bound_blend_valid = 0u;
static ps2_rsx_blend_state_t g_bound_blend;
static uint32_t g_bound_depth_valid = 0u;
static ps2_rsx_depth_state_t g_bound_depth;
static u32      g_bound_cmask   = 0xFFFFFFFFu;
static uint32_t g_bound_sc_x    = 0xFFFFFFFFu;
static uint32_t g_bound_sc_y    = 0xFFFFFFFFu;
static uint32_t g_bound_sc_w    = 0xFFFFFFFFu;
static uint32_t g_bound_sc_h    = 0xFFFFFFFFu;
static uint32_t g_skipped_fb_self_blit = 0u;

static uint32_t rsx_tile_pitch(uint32_t bytes_per_row) {
    static const uint32_t k_pitches[] = {
        512, 1024, 1536, 2048, 2560, 3072, 3584, 4096,
        5120, 6144, 7168, 8192, 10240, 12288, 16384
    };
    for (size_t i = 0; i < sizeof(k_pitches) / sizeof(k_pitches[0]); ++i) {
        if (k_pitches[i] >= bytes_per_row) return k_pitches[i];
    }
    return align_up(bytes_per_row, 256u);
}

static void bind_render_target(uint32_t color_ofs, uint32_t w, uint32_t h) {
    gcmSurface sf;
    memset(&sf, 0, sizeof(sf));
    sf.colorFormat      = GCM_SURFACE_A8R8G8B8;
    sf.colorTarget      = GCM_SURFACE_TARGET_0;
    sf.colorLocation[0] = GCM_LOCATION_RSX;
    sf.colorOffset[0]   = color_ofs;
    sf.colorPitch[0]    = g_color_pitch;
    /* Real-PS3 RSX requirement: unused MRT colorPitch[1..3] MUST be >= 64 (0 crashes RSX!) */
    for (int i = 1; i < 4; ++i) {
        sf.colorLocation[i] = GCM_LOCATION_RSX;
        sf.colorPitch[i]    = 64u;
    }

    sf.depthFormat      = GCM_SURFACE_ZETA_Z24S8;
    sf.depthLocation    = GCM_LOCATION_RSX;
    sf.depthOffset      = g_depth_ofs;
    sf.depthPitch       = g_depth_pitch;

    sf.type             = GCM_SURFACE_TYPE_LINEAR;
    sf.antiAlias        = GCM_SURFACE_CENTER_1;
    sf.width            = (u16)w;
    sf.height           = (u16)h;

    rsxSetSurface(g_rsx_ctx, &sf);
    for (u8 i = 0; i < 8u; ++i) {
        rsxSetViewportClip(g_rsx_ctx, i, (u16)w, (u16)h);
    }
    rsxSetColorMask(g_rsx_ctx, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
    rsxSetColorMaskMrt(g_rsx_ctx, 0u);
    rsxSetZCullEnable(g_rsx_ctx, GCM_FALSE, GCM_FALSE);
    rsxSetZMinMaxControl(g_rsx_ctx, GCM_FALSE, GCM_TRUE, GCM_FALSE);
    rsxSetUserClipPlaneControl(g_rsx_ctx,
                               GCM_USER_CLIP_PLANE_DISABLE, GCM_USER_CLIP_PLANE_DISABLE,
                               GCM_USER_CLIP_PLANE_DISABLE, GCM_USER_CLIP_PLANE_DISABLE,
                               GCM_USER_CLIP_PLANE_DISABLE, GCM_USER_CLIP_PLANE_DISABLE);
    rsxSetShadeModel(g_rsx_ctx, GCM_SHADE_MODEL_SMOOTH);
    rsxSetFrontFace(g_rsx_ctx, GCM_FRONTFACE_CCW);

    /* Full [0, 1] Z window range (matches o.pos.z in [0, 1] and Z-clear 0x00000000) */
    f32 scale[4]  = { (f32)w * 0.5f, (f32)h * -0.5f, 1.0f, 0.0f };
    f32 offset[4] = { (f32)w * 0.5f, (f32)h *  0.5f, 0.0f, 0.0f };
    rsxSetViewport(g_rsx_ctx, 0, 0, w, h, 0.0f, 1.0f, scale, offset);
    rsxSetScissor(g_rsx_ctx, 0, 0, w, h);
    for (u8 a = 0; a < 16u; ++a) {
        rsxBindVertexArrayAttrib(g_rsx_ctx, a, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
    }

    /* Reset per-frame state-diff cache and bind VP + screen uniforms once per frame */
    g_bound_tex_ofs     = 0xFFFFFFFFu;
    g_bound_wrap_s      = 0xFFu;
    g_bound_wrap_t      = 0xFFu;
    g_bound_aniso       = 0xFFu;
    g_bound_fp_ofs      = 0xFFFFFFFFu;
    g_bound_blend_valid = 0u;
    g_bound_depth_valid = 0u;
    g_bound_cmask       = GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A;
    g_bound_sc_x        = 0u;
    g_bound_sc_y        = 0u;
    g_bound_sc_w        = w;
    g_bound_sc_h        = h;
    if (g_vp && g_vp_ucode) {
        rsxLoadVertexProgram(g_rsx_ctx, (rsxVertexProgram *)g_vp, g_vp_ucode);
        f32 vp_scale[4] = { 2.0f / 640.0f, -2.0f / 448.0f, 1.0f / 16777215.0f, 0.0f };
        f32 vp_bias[4]  = { -1.0f, 1.0f, 0.0f, 0.0f };
        if (g_vp_scale_c) rsxSetVertexProgramParameter(g_rsx_ctx, (rsxVertexProgram *)g_vp, g_vp_scale_c, vp_scale);
        if (g_vp_bias_c)  rsxSetVertexProgramParameter(g_rsx_ctx, (rsxVertexProgram *)g_vp, g_vp_bias_c, vp_bias);
    }
}

static void bind_surface_and_viewport(uint32_t buf_idx) {
    uint32_t rw = g_disp_w, rh = g_disp_h;
    ps2cell_overlay_get_render_size(&rw, &rh);
    if (rw < 64u || rw > g_disp_w) rw = g_disp_w;
    if (rh < 64u || rh > g_disp_h) rh = g_disp_h;
    g_fb_w = rw;
    g_fb_h = rh;
    g_direct_scanout = (rw == g_disp_w && rh == g_disp_h) || (g_off_color_ptr == NULL);
    uint32_t target_ofs = g_direct_scanout ? g_color_ofs[buf_idx] : g_off_color_ofs;
    bind_render_target(target_ofs, g_fb_w, g_fb_h);
    g_skipped_fb_self_blit = 0u;
}

static uint64_t hash_vram_span(uint64_t h, const uint8_t *vram, uint32_t start_byte, uint32_t byte_len) {
    uint32_t ofs = start_byte & (PS2_GS_VRAM_SIZE - 1u);
    uint32_t rem = byte_len;
    /* Cell PPU 64-bit mulld is high-latency (~15 cyc); use rotate-XOR inside the loop
     * and sample every 16 bytes for large textures (>4 KB) with a single final multiply! */
    uint32_t step64 = (byte_len > 4096u) ? 2u : 1u;
    uint64_t h0 = h, h1 = h ^ 0xA5A5A5A55A5A5A5AULL;
    while (rem > 0u) {
        uint32_t chunk = PS2_GS_VRAM_SIZE - ofs;
        if (chunk > rem) chunk = rem;
        const uint64_t *p64 = (const uint64_t *)(vram + ofs);
        uint32_t n64 = chunk >> 3;
        uint32_t i = 0;
        for (; i + step64 < n64; i += step64 * 2u) {
            h0 = ((h0 << 7) | (h0 >> 57)) ^ p64[i];
            h1 = ((h1 << 13) | (h1 >> 51)) ^ p64[i + step64];
        }
        for (; i < n64; i += step64) {
            h0 = ((h0 << 7) | (h0 >> 57)) ^ p64[i];
        }
        ofs = (ofs + chunk) & (PS2_GS_VRAM_SIZE - 1u);
        rem -= chunk;
    }
    h = (h0 ^ ((h1 << 29) | (h1 >> 35))) * 0x9E3779B97F4A7C15ULL;
    return h ^ (h >> 32);
}

static uint64_t compute_gs_tex_content_hash(const uint8_t *vram, uint64_t tex0,
                                            uint32_t tw, uint32_t th) {
    uint32_t tbp0 = (uint32_t)(tex0 & 0x3FFFu);
    uint32_t tbw  = (uint32_t)((tex0 >> 14) & 0x3Fu);
    uint32_t psm  = (uint32_t)((tex0 >> 20) & 0x3Fu);
    uint32_t cbp  = (uint32_t)((tex0 >> 37) & 0x3FFFu);
    uint32_t cpsm = (uint32_t)((tex0 >> 51) & 0xFu);
    uint32_t csa  = (uint32_t)((tex0 >> 56) & 0x1Fu);

    uint64_t h = 0xCBF29CE484222325ULL;
    h ^= ((uint64_t)psm << 48) | ((uint64_t)tw << 32) | ((uint64_t)th << 16) |
         ((uint64_t)cpsm << 8) | ((uint64_t)csa << 2) | (uint64_t)tbw;
    h *= 0x9E3779B97F4A7C15ULL;

    /* Compute conservative contiguous GS VRAM byte span covering all swizzled blocks */
    uint32_t tex_bytes = 256u;
    if (psm == 0x00u || psm == 0x01u) {
        uint32_t pw = tbw ? tbw : 1u;
        uint32_t wpx = (pw * 64u > tw) ? (pw * 64u) : tw;
        tex_bytes = wpx * th * 4u;
    } else if (psm == 0x02u || psm == 0x0Au) {
        uint32_t pw = tbw ? tbw : 1u;
        uint32_t wpx = (pw * 64u > tw) ? (pw * 64u) : tw;
        tex_bytes = wpx * th * 2u;
    } else if (psm == 0x13u) {
        uint32_t pages_w = (tbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        uint32_t wpx = (pages_w * 128u > tw && th > 64u) ? (pages_w * 128u) : tw;
        tex_bytes = wpx * th;
        if (tw > 32u && th < 32u) tex_bytes *= 2u; /* sparse block row layout */
    } else if (psm == 0x14u) {
        uint32_t pages_w = (tbw + 1u) >> 1;
        if (pages_w == 0u) pages_w = 1u;
        uint32_t wpx = (pages_w * 128u > tw && th > 128u) ? (pages_w * 128u) : tw;
        tex_bytes = (wpx * th + 1u) >> 1;
        if (tw > 32u && th < 64u) tex_bytes *= 2u;
    }
    if (tex_bytes < 256u) tex_bytes = 256u;
    tex_bytes = (tex_bytes + 255u) & ~255u;
    if (tex_bytes > PS2_GS_VRAM_SIZE) tex_bytes = PS2_GS_VRAM_SIZE;

    h = hash_vram_span(h, vram, tbp0 << 8, tex_bytes);
    if (psm == 0x13u) {
        h = hash_vram_span(h, vram, cbp << 8, (cpsm == 0u) ? 1024u : 512u);
    } else if (psm == 0x14u) {
        h = hash_vram_span(h, vram, cbp << 8, (csa == 0u) ? 256u : 1024u);
    }
    return h ? h : 1ULL;
}

static rsx_tex_slot_t *get_or_upload_gs_texture(const ps2_gs_t *gs, uint64_t tex0) {
    /* Include TBP0, TBW, PSM, TW, TH, TCC, TFX, CBP, CPSM, CSM, and CSA (bits [60:0]);
     * exclude only CLD (bits [63:61]) so 4-bit PSMT4 sub-palettes never collide! */
    uint64_t key     = tex0 & 0x1FFFFFFFFFFFFFFFULL;
    uint32_t tbp_pg  = (uint32_t)((tex0 & 0x3FFFu) >> 5) & 511u;
    uint32_t cbp_pg  = (uint32_t)(((tex0 >> 37) & 0x3FFFu) >> 5) & 511u;
    uint32_t tbp_gen = gs->vram_page_gen[tbp_pg];
    uint32_t cbp_gen = gs->vram_page_gen[cbp_pg];
    uint32_t idx = (uint32_t)((key ^ (key >> 20) ^ (key >> 37)) % RSX_TEX_CACHE_SLOTS);
    rsx_tex_slot_t *slot = &g_tex_cache[idx];
    if (slot->valid && slot->key_tex0 == key &&
        slot->tbp_gen == tbp_gen && slot->cbp_gen == cbp_gen) {
        g_prof_rsx_l1_hit++;
        return slot;
    }

    uint32_t tw = 1u << ((tex0 >> 26) & 0xFu);
    uint32_t th = 1u << ((tex0 >> 30) & 0xFu);
    if (tw > 1024u) tw = 1024u;
    if (th > 1024u) th = 1024u;

    /* Content-addressed 4-way set-associative lookup: catches Pure3D re-uploading identical
     * font/UI/world textures into 4 MB GS VRAM without direct-mapped conflict thrashing!
     * Uses O(1) pre-computed Lazy Linear-Hash when available (zero VRAM swizzle + zero VRAM hash!). */
    uint64_t t_h0 = ps2cell_time_us();
    const ps2_gs_lazy_slot_t *lazy_slot = ps2_gs_lookup_lazy_tex((ps2_gs_t *)gs, tex0, tw, th);
    uint64_t chash;
    if (lazy_slot) {
        uint32_t psm  = (uint32_t)((tex0 >> 20) & 0x3Fu);
        uint32_t tbw  = (uint32_t)((tex0 >> 14) & 0x3Fu);
        uint32_t cbp  = (uint32_t)((tex0 >> 37) & 0x3FFFu);
        uint32_t cpsm = (uint32_t)((tex0 >> 51) & 0xFu);
        uint32_t csa  = (uint32_t)((tex0 >> 56) & 0x1Fu);
        uint64_t h = 0x4C415A5954455831ULL ^ lazy_slot->linear_hash;
        h ^= ((uint64_t)psm << 48) | ((uint64_t)tw << 32) | ((uint64_t)th << 16) |
             ((uint64_t)cpsm << 8) | ((uint64_t)csa << 2) | (uint64_t)tbw;
        h *= 0x9E3779B97F4A7C15ULL;
        if (psm == 0x13u) {
            h = hash_vram_span(h, gs->vram, cbp << 8, (cpsm == 0u) ? 1024u : 512u);
        } else {
            h = hash_vram_span(h, gs->vram, cbp << 8, (csa == 0u) ? 256u : 1024u);
        }
        chash = h ? h : 1ULL;
    } else {
        chash = compute_gs_tex_content_hash(gs->vram, tex0, tw, th);
    }
    g_prof_rsx_hash_us += (ps2cell_time_us() - t_h0);
    uint32_t cset = (uint32_t)(chash & (RSX_CONTENT_SETS - 1u));
    rsx_content_slot_t *cway = g_content_cache[cset];
    for (uint32_t w = 0; w < RSX_CONTENT_WAYS; ++w) {
        if (cway[w].valid && cway[w].content_hash == chash &&
            cway[w].width == tw && cway[w].height == th) {
            g_prof_rsx_c_hit++;
            slot->key_tex0    = key;
            slot->tbp_gen     = tbp_gen;
            slot->cbp_gen     = cbp_gen;
            slot->width       = cway[w].width;
            slot->height      = cway[w].height;
            slot->pitch       = cway[w].pitch;
            slot->main_offset = cway[w].main_offset;
            slot->valid       = 1u;
            return slot;
        }
    }

    uint64_t t_d0 = ps2cell_time_us();
    g_prof_rsx_tex_dec++;
    if (lazy_slot) {
        /* First-time content miss: materialize lazy linear upload into gs->vram once */
        ps2_gs_materialize_slot((ps2_gs_t *)gs, lazy_slot);
    }

    /* Real-PS3 RSX hardware requires linear gcmTexture.pitch >= 64 bytes! */
    uint32_t pitch = align_up(tw * 4u, 64u);
    uint32_t bytes = pitch * th;

    uint32_t ofs = align_up(g_tex_alloc_cursor, 128u);
    if (ofs + bytes > RSX_MAIN_POOL_SIZE) {
        /* Drain in-flight RSX draws BEFORE wrapping texture pool memory so RSX never
         * samples overwritten Main-Memory textures (prevents 1-frame texture/font flashes!) */
        rsxFinish(g_rsx_ctx, 0x54455857u);
        ofs = RSX_TEX_POOL_START;
        memset(g_tex_cache, 0, sizeof(g_tex_cache));
        memset(g_content_cache, 0, sizeof(g_content_cache));
        memset(g_content_rr, 0, sizeof(g_content_rr));
        g_bound_tex_ofs = 0xFFFFFFFFu;
    }
    /* Decode tightly packed into scratch end of buffer or directly when pitch == tw*4 */
    uint8_t *dst_bytes = g_main_pool + ofs;
    if (pitch == tw * 4u) {
        uint32_t *dst = (uint32_t *)dst_bytes;
        if (ps2_gs_decode_tex0_rgba8(gs->vram, tex0, dst, tw * th) < 0) {
            return NULL;
        }
        for (uint32_t i = 0; i < tw * th; ++i) {
            uint32_t c = dst[i];
            uint32_t r = (c >> 0)  & 0xFFu;
            uint32_t g = (c >> 8)  & 0xFFu;
            uint32_t b = (c >> 16) & 0xFFu;
            uint32_t a = (c >> 24) & 0xFFu;
            dst[i] = (a << 24) | (r << 16) | (g << 8) | b;
        }
    } else {
        /* Small width (< 16px): decode tightly into static scratch (never 64 KB on stack!) */
        static uint32_t s_tmp_px[16u * 1024u];
        if (tw * th > 16u * 1024u ||
            ps2_gs_decode_tex0_rgba8(gs->vram, tex0, s_tmp_px, tw * th) < 0) {
            return NULL;
        }
        for (uint32_t y = 0; y < th; ++y) {
            uint32_t *row = (uint32_t *)(dst_bytes + y * pitch);
            for (uint32_t x = 0; x < tw; ++x) {
                uint32_t c = s_tmp_px[y * tw + x];
                uint32_t r = (c >> 0)  & 0xFFu;
                uint32_t g = (c >> 8)  & 0xFFu;
                uint32_t b = (c >> 16) & 0xFFu;
                uint32_t a = (c >> 24) & 0xFFu;
                row[x] = (a << 24) | (r << 16) | (g << 8) | b;
            }
        }
    }

    rsxInvalidateTextureCache(g_rsx_ctx, GCM_INVALIDATE_TEXTURE);
    g_tex_alloc_cursor = ofs + bytes;
    slot->key_tex0    = key;
    slot->tbp_gen     = tbp_gen;
    slot->cbp_gen     = cbp_gen;
    slot->width       = tw;
    slot->height      = th;
    slot->pitch       = pitch;
    slot->main_offset = g_main_pool_ofs + ofs;
    slot->valid       = 1u;

    uint32_t victim = g_content_rr[cset] & (RSX_CONTENT_WAYS - 1u);
    for (uint32_t w = 0; w < RSX_CONTENT_WAYS; ++w) {
        if (!cway[w].valid) { victim = w; break; }
    }
    g_content_rr[cset] = (uint8_t)((victim + 1u) & (RSX_CONTENT_WAYS - 1u));
    rsx_content_slot_t *cslot = &cway[victim];
    cslot->content_hash = chash;
    cslot->width        = tw;
    cslot->height       = th;
    cslot->pitch        = pitch;
    cslot->main_offset  = slot->main_offset;
    cslot->valid        = 1u;
    g_prof_rsx_dec_us += (ps2cell_time_us() - t_d0);
    return slot;
}

static void rsx_gs_draw_cb(const ps2_gs_t *gs, const ps2_gs_vertex_t *verts,
                           uint32_t count, uint8_t prim_type, void *user) {
    (void)user;
    if (!g_rsx_inited || !gs || !verts || count == 0u || !g_vp || !g_fp) return;

    uint8_t ctxt = verts[0].ctxt & 1u;
    uint64_t active_prim = gs->prmodecont ? gs->prim : ((gs->prim & 7ULL) | (gs->prmode & ~7ULL));
    bool tme = ((verts[0].flags >> 1) & 1u) != 0u;
    bool fst = (verts[0].flags & 1u) != 0u;
    uint64_t tex0 = gs->tex0[ctxt];

    /* Track primary front/back framebuffer TBPs (low VRAM display slots < 8192 blocks).
     * Skip offscreen render-to-texture passes (e.g. FRAME_2 DownsampleBackbuffer / blur
     * scratch targets) and self-blits sampling those unrendered GS VRAM targets — prevents
     * drawing offscreen blur passes onto the main screen AND eliminates 4 MB/draw pool wraps! */
    if (gs->frame[0] != 0ULL) {
        uint32_t fb0_tbp = (uint32_t)((gs->frame[0] & 0x1FFu) << 5);
        if (fb0_tbp < 8192u) {
            if (g_seen_fb_tbp[0] == 0xFFFFFFFFu) {
                g_seen_fb_tbp[0] = fb0_tbp;
            } else if (fb0_tbp != g_seen_fb_tbp[0] && g_seen_fb_tbp[1] == 0xFFFFFFFFu) {
                g_seen_fb_tbp[1] = fb0_tbp;
            }
        }
    }
    if (ctxt == 1u && gs->frame[1] != 0ULL && g_seen_fb_tbp[0] != 0xFFFFFFFFu) {
        uint32_t fb1_tbp = (uint32_t)((gs->frame[1] & 0x1FFu) << 5);
        if (fb1_tbp != g_seen_fb_tbp[0] && fb1_tbp != g_seen_fb_tbp[1]) {
            bool known = false;
            for (uint32_t k = 0; k < g_offscreen_rt_cnt; ++k) {
                if (g_offscreen_rt_tbp[k] == fb1_tbp) { known = true; break; }
            }
            if (!known) {
                g_offscreen_rt_tbp[g_offscreen_rt_cnt % RSX_MAX_OFFSCREEN_RTS] = fb1_tbp;
                if (g_offscreen_rt_cnt < RSX_MAX_OFFSCREEN_RTS) g_offscreen_rt_cnt++;
            }
            g_skipped_fb_self_blit = 1u;
            return;
        }
    }
    uint32_t tex_tbp = (uint32_t)(tex0 & 0x3FFFu);
    uint32_t tex_psm = (uint32_t)((tex0 >> 20) & 0x3Fu);
    uint32_t tex_tw  = 1u << ((tex0 >> 26) & 0xFu);
    uint32_t tex_th  = 1u << ((tex0 >> 30) & 0xFu);
    if (tme && (tex_psm == 0u || tex_psm == 1u || tex_psm == 2u || tex_psm == 10u) &&
        tex_tw >= 512u && tex_th >= 512u) {
        if (tex_tbp == g_seen_fb_tbp[0] || tex_tbp == g_seen_fb_tbp[1]) {
            g_skipped_fb_self_blit = 1u;
            return;
        }
        for (uint32_t k = 0; k < g_offscreen_rt_cnt; ++k) {
            if (tex_tbp == g_offscreen_rt_tbp[k]) {
                g_skipped_fb_self_blit = 1u;
                return;
            }
        }
    }

    ps2_rsx_blend_state_t bstate;
    ps2_rsx_depth_state_t dstate;
    ps2_gs_translate_blend(active_prim, gs->alpha[ctxt], &bstate);
    ps2_gs_translate_depth(gs->test[ctxt], gs->zbuf[ctxt], &dstate);

    /* When offscreen backbuffer alpha-downsampling self-blits were skipped this frame
     * (e.g. PS2 dest-alpha occlusion fill), framebuffer Ad holds stale per-pixel alpha
     * from prior draws instead of a uniform scalar — substitute additive Cs + Cd so
     * dest-alpha glows/flares never suffer hard rectangular/geometry cutouts! */
    if (g_skipped_fb_self_blit && bstate.blend_enable &&
        bstate.src_rgb == PS2_RSX_DST_ALPHA && bstate.dst_rgb == PS2_RSX_ONE) {
        bstate.src_rgb = PS2_RSX_ONE;
    }

    /* PS2 GS TEST.ATE=1 with ATST=0 (NEVER):
     *   AFAIL=0 (KEEP)    -> all pixels fail & write nothing (skip draw)
     *   AFAIL=1 (FB_ONLY) -> write RGB color only, suppress Z write (used by SHAR overlays!) */
    bool ate_pre       = (gs->test[ctxt] & 1u) != 0u;
    uint32_t atst_pre  = (uint32_t)((gs->test[ctxt] >> 1) & 7u);
    uint32_t afail_pre = (uint32_t)((gs->test[ctxt] >> 12) & 3u);
    if (ate_pre && atst_pre == 0u) {
        if (afail_pre == 0u) return;
        if (afail_pre == 1u) dstate.depth_write_enable = false;
    }

    /* PS2 GS SCISSOR_1/2 clipping (scaled from 640x448 GS space to native RSX fb;
     * strictly clamped within [0, g_fb_w] x [0, g_fb_h] for real-PS3 RSX safety!) */
    uint32_t sc_x = 0u, sc_y = 0u, sc_w = g_fb_w, sc_h = g_fb_h;
    uint64_t sc_reg = gs->scissor[ctxt];
    if (sc_reg != 0ULL) {
        uint32_t scax0 = (uint32_t)((sc_reg >> 0)  & 0x7FFu);
        uint32_t scax1 = (uint32_t)((sc_reg >> 16) & 0x7FFu);
        uint32_t scay0 = (uint32_t)((sc_reg >> 32) & 0x7FFu);
        uint32_t scay1 = (uint32_t)((sc_reg >> 48) & 0x7FFu);
        if (scax1 < scax0 || scay1 < scay0) return;
        uint32_t x0 = (scax0 * g_fb_w) / 640u;
        uint32_t x1 = ((scax1 + 1u) * g_fb_w + 320u) / 640u;
        uint32_t y0 = (scay0 * g_fb_h) / 448u;
        uint32_t y1 = ((scay1 + 1u) * g_fb_h + 224u) / 448u;
        if (x0 >= g_fb_w || y0 >= g_fb_h) return;
        if (x1 > g_fb_w) x1 = g_fb_w;
        if (y1 > g_fb_h) y1 = g_fb_h;
        if (x1 <= x0 || y1 <= y0) return;
        sc_x = x0;
        sc_y = y0;
        sc_w = x1 - x0;
        sc_h = y1 - y0;
    }
    if (g_bound_sc_x != sc_x || g_bound_sc_y != sc_y ||
        g_bound_sc_w != sc_w || g_bound_sc_h != sc_h) {
        rsxSetScissor(g_rsx_ctx, (u16)sc_x, (u16)sc_y, (u16)sc_w, (u16)sc_h);
        g_bound_sc_x = sc_x;
        g_bound_sc_y = sc_y;
        g_bound_sc_w = sc_w;
        g_bound_sc_h = sc_h;
    }

    /* PS2 GS FRAME_1/2.FBMSK per-channel write mask (bit=1 masks writes; handles
     * depth-only cutouts like circular minimap masks and alpha-only occlusion passes!) */
    uint32_t fbmsk = (uint32_t)(gs->frame[ctxt] >> 32);
    u32 cmask = 0u;
    if ((fbmsk & 0x000000F8u) != 0x000000F8u) cmask |= GCM_COLOR_MASK_R;
    if ((fbmsk & 0x0000F800u) != 0x0000F800u) cmask |= GCM_COLOR_MASK_G;
    if ((fbmsk & 0x00F80000u) != 0x00F80000u) cmask |= GCM_COLOR_MASK_B;
    if ((fbmsk & 0x80000000u) == 0u)          cmask |= GCM_COLOR_MASK_A;
    if (g_bound_cmask != cmask) {
        rsxSetColorMask(g_rsx_ctx, cmask);
        g_bound_cmask = cmask;
    }

    /* Blend state (with solid-draw blend elision & per-frame state-diff caching!) */
    if (!g_bound_blend_valid || memcmp(&g_bound_blend, &bstate, sizeof(bstate)) != 0) {
        rsxSetBlendEnable(g_rsx_ctx, bstate.blend_enable ? GCM_TRUE : GCM_FALSE);
        if (bstate.blend_enable) {
            rsxSetBlendEquation(g_rsx_ctx, bstate.eq_rgb, PS2_RSX_FUNC_ADD);
            rsxSetBlendFunc(g_rsx_ctx, bstate.src_rgb, bstate.dst_rgb,
                            PS2_RSX_ONE, PS2_RSX_ZERO);
            uint32_t fc = (uint32_t)bstate.fix_alpha;
            rsxSetBlendColor(g_rsx_ctx, (fc << 24) | (fc << 16) | (fc << 8) | fc, 0u);
        }
        g_bound_blend = bstate;
        g_bound_blend_valid = 1u;
    }

    /* Reversed-Z depth state (state-diff cached) */
    if (!g_bound_depth_valid || memcmp(&g_bound_depth, &dstate, sizeof(dstate)) != 0) {
        rsxSetDepthTestEnable(g_rsx_ctx, dstate.depth_test_enable ? GCM_TRUE : GCM_FALSE);
        rsxSetDepthWriteEnable(g_rsx_ctx, dstate.depth_write_enable ? GCM_TRUE : GCM_FALSE);
        rsxSetDepthFunc(g_rsx_ctx, dstate.depth_func);
        rsxSetCullFaceEnable(g_rsx_ctx, GCM_FALSE);
        g_bound_depth = dstate;
        g_bound_depth_valid = 1u;
    }

    uint64_t t_draw0 = ps2cell_time_us();
    g_draws_this_frame++;
    g_prof_rsx_draws++;

    /* Resolve texture first so FST=1 pixel UVs can be normalized during vertex packing */
    f32 uv_sx = 1.0f, uv_sy = 1.0f;
    u8 tex_unit = g_fp_tex0 ? g_fp_tex0->index : 0u;
    if (tme) {
        rsx_tex_slot_t *ts = get_or_upload_gs_texture(gs, tex0);
        if (ts) {
            gcmTexture gtex;
            memset(&gtex, 0, sizeof(gtex));
            gtex.format    = GCM_TEXTURE_FORMAT_A8R8G8B8 | GCM_TEXTURE_FORMAT_LIN;
            gtex.mipmap    = 1;
            gtex.dimension = GCM_TEXTURE_DIMS_2D;
            gtex.cubemap   = GCM_FALSE;
            gtex.remap     = ((GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
                              (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
                              (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
                              (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT));
            gtex.width     = (u16)ts->width;
            gtex.height    = (u16)ts->height;
            gtex.depth     = 1;
            gtex.location  = GCM_LOCATION_CELL;
            gtex.pitch     = ts->pitch;
            gtex.offset    = ts->main_offset;

            u8 wrap_s = ((gs->clamp[ctxt] & 3u) == 0u) ? GCM_TEXTURE_REPEAT : GCM_TEXTURE_CLAMP_TO_EDGE;
            u8 wrap_t = (((gs->clamp[ctxt] >> 2) & 3u) == 0u) ? GCM_TEXTURE_REPEAT : GCM_TEXTURE_CLAMP_TO_EDGE;
            /* Keep 16x AF on opaque world surfaces, but use 1x on alpha-blended textures so
             * oblique REPEAT sprites/clouds never smear anisotropic taps across opposite edges! */
            u8 aniso  = bstate.blend_enable ? GCM_TEXTURE_MAX_ANISO_1 : GCM_TEXTURE_MAX_ANISO_16;

            if (g_bound_tex_ofs != ts->main_offset || g_bound_wrap_s != wrap_s ||
                g_bound_wrap_t != wrap_t || g_bound_aniso != aniso) {
                rsxLoadTexture(g_rsx_ctx, tex_unit, &gtex);
                rsxTextureControl(g_rsx_ctx, tex_unit, GCM_TRUE, 0, 0, aniso);
                rsxTextureFilter(g_rsx_ctx, tex_unit, 0, GCM_TEXTURE_LINEAR, GCM_TEXTURE_LINEAR, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
                rsxTextureWrapMode(g_rsx_ctx, tex_unit, wrap_s, wrap_t,
                                   GCM_TEXTURE_CLAMP_TO_EDGE, 0, GCM_TEXTURE_ZFUNC_LESS, 0);
                g_bound_tex_ofs = ts->main_offset;
                g_bound_wrap_s  = wrap_s;
                g_bound_wrap_t  = wrap_t;
                g_bound_aniso   = aniso;
            }
            if (fst) {
                uv_sx = 1.0f / (f32)ts->width;
                uv_sy = 1.0f / (f32)ts->height;
            }
        } else {
            tme = false;
        }
    }
    if (!tme) {
        /* Bind valid 1x1 white dummy texture on unit 0 because NV40 flattens TXP unconditionally */
        uint32_t dummy_ofs = g_main_pool_ofs + RSX_DUMMY_TEX_OFS;
        if (g_bound_tex_ofs != dummy_ofs) {
            gcmTexture dtex;
            memset(&dtex, 0, sizeof(dtex));
            dtex.format    = GCM_TEXTURE_FORMAT_A8R8G8B8 | GCM_TEXTURE_FORMAT_LIN;
            dtex.mipmap    = 1;
            dtex.dimension = GCM_TEXTURE_DIMS_2D;
            dtex.cubemap   = GCM_FALSE;
            dtex.remap     = ((GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
                              (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
                              (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
                              (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
                              (GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT));
            dtex.width     = 1;
            dtex.height    = 1;
            dtex.depth     = 1;
            dtex.location  = GCM_LOCATION_CELL;
            dtex.pitch     = 64u; /* Real-PS3 RSX requires linear texture pitch >= 64 */
            dtex.offset    = dummy_ofs;
            rsxLoadTexture(g_rsx_ctx, tex_unit, &dtex);
            rsxTextureControl(g_rsx_ctx, tex_unit, GCM_TRUE, 0, 0, GCM_TEXTURE_MAX_ANISO_1);
            rsxTextureFilter(g_rsx_ctx, tex_unit, 0, GCM_TEXTURE_NEAREST, GCM_TEXTURE_NEAREST, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
            rsxTextureWrapMode(g_rsx_ctx, tex_unit, GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE,
                               GCM_TEXTURE_CLAMP_TO_EDGE, 0, GCM_TEXTURE_ZFUNC_LESS, 0);
            g_bound_tex_ofs = dummy_ofs;
            g_bound_wrap_s  = GCM_TEXTURE_CLAMP_TO_EDGE;
            g_bound_wrap_t  = GCM_TEXTURE_CLAMP_TO_EDGE;
            g_bound_aniso   = GCM_TEXTURE_MAX_ANISO_1;
        }
    }

    /* Stream vertices into RSX-mapped Main Memory dynamic ring (zero-repack memcpy for 3D!) */
    uint32_t vbytes = count * (uint32_t)sizeof(rsx_gs_vtx_t);
    uint32_t vofs = rsx_alloc_vtx_ring(vbytes);
    rsx_gs_vtx_t *dst = (rsx_gs_vtx_t *)(g_main_pool + vofs);
    if (fst && tme) {
        for (uint32_t i = 0; i < count; ++i) {
            dst[i]   = verts[i];
            dst[i].s = verts[i].s * uv_sx;
            dst[i].t = verts[i].t * uv_sy;
        }
    } else {
        memcpy(dst, verts, vbytes);
    }
    uint32_t ring_rsx_ofs = g_main_pool_ofs + vofs;

    uint32_t tfx  = (uint32_t)((tex0 >> 35) & 3u);
    uint32_t tcc  = (uint32_t)((tex0 >> 34) & 1u);
    bool ate      = (gs->test[ctxt] & 1u) != 0u;
    uint32_t atst = (uint32_t)((gs->test[ctxt] >> 1) & 7u);
    uint32_t raw_aref = (uint32_t)((gs->test[ctxt] >> 4) & 0xFFu);
    uint32_t afail = (uint32_t)((gs->test[ctxt] >> 12) & 3u);
    f32 aref      = -1.0f;
    /* Only discard RGB in fragment shader when AFAIL == 0 (KEEP); AFAIL == 1 (FB_ONLY)
     * must still write RGB color and only suppress Z writes! */
    if (ate && afail == 0u) {
        if (atst == 5u || atst == 6u) {
            aref = (f32)raw_aref / 128.0f;
            if (atst == 6u) aref += (0.5f / 128.0f);
        } else if (atst == 7u && raw_aref == 0u) {
            aref = 0.5f / 128.0f; /* NOTEQUAL 0 == GREATER 0 */
        }
    }

    /* Permanent VRAM FP variant cache: patches uncached GDDR3 microcode ONCE per unique
     * (tme, tfx, tcc, aref) mode instead of hammering VRAM & flushing FP cache every frame! */
    f32 fp_mode[4] = { tme ? 1.0f : 0.0f, (f32)tfx, (f32)tcc, aref };
    uint32_t fp_ofs = 0xFFFFFFFFu;
    for (uint32_t k = 0; k < g_fp_variant_count; ++k) {
        if (memcmp(g_fp_variants[k].mode, fp_mode, sizeof(fp_mode)) == 0) {
            fp_ofs = g_fp_variants[k].vram_ofs;
            break;
        }
    }
    if (fp_ofs == 0xFFFFFFFFu) {
        if (g_fp_variant_count >= RSX_FP_RING_SLOTS) {
            /* Drain RSX before reclaiming VRAM FP slots so live draws never read patched ucode */
            rsxFinish(g_rsx_ctx, 0x46505652u);
            g_fp_variant_count = 0u;
            g_fp_slot_cursor = 0u;
            g_bound_fp_ofs = 0xFFFFFFFFu;
        }
        uint32_t slot_id = g_fp_slot_cursor & (RSX_FP_RING_SLOTS - 1u);
        g_fp_slot_cursor++;
        fp_ofs = g_fp_vram_ofs + slot_id * g_fp_slot_stride;
        if (g_fp_mode_c) {
            rsxSetFragmentProgramParameter(g_rsx_ctx, (rsxFragmentProgram *)g_fp, g_fp_mode_c, fp_mode, fp_ofs, GCM_LOCATION_RSX);
        }
        memcpy(g_fp_variants[g_fp_variant_count].mode, fp_mode, sizeof(fp_mode));
        g_fp_variants[g_fp_variant_count].vram_ofs = fp_ofs;
        g_fp_variants[g_fp_variant_count].valid = 1u;
        g_fp_variant_count++;
    }
    if (g_bound_fp_ofs != fp_ofs) {
        rsxLoadFragmentProgramLocation(g_rsx_ctx, (rsxFragmentProgram *)g_fp, fp_ofs, GCM_LOCATION_RSX);
        g_bound_fp_ofs = fp_ofs;
        g_prof_rsx_fp_bind++;
    }

    /* Bind vertex attributes matching ps2_gs_vertex_t directly (+0 pos, +12 stq, +24 rgba) */
    uint32_t stride = (uint32_t)sizeof(rsx_gs_vtx_t);
    u8 idx_pos = g_attr_pos ? g_attr_pos->index : 0u;
    u8 idx_col = g_attr_col ? g_attr_col->index : 3u;
    u8 idx_stq = g_attr_stq ? g_attr_stq->index : 8u;
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_pos, 0, ring_rsx_ofs + 0u,  stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_stq, 0, ring_rsx_ofs + 12u, stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_col, 0, ring_rsx_ofs + 24u, stride, 4, GCM_VERTEX_DATA_TYPE_U8,  GCM_LOCATION_CELL);

    u8 rsx_prim = GCM_TYPE_TRIANGLES;
    if (prim_type == 0u)      rsx_prim = GCM_TYPE_POINTS;
    else if (prim_type == 1u || prim_type == 2u) rsx_prim = GCM_TYPE_LINES;

    rsxInvalidateVertexCache(g_rsx_ctx);
    rsxDrawVertexArray(g_rsx_ctx, rsx_prim, 0, count);
    g_prof_rsx_draw_us += (ps2cell_time_us() - t_draw0);
}

int ps2cell_rsx_init(uint32_t width, uint32_t height) {
    if (g_rsx_inited) return 0;

    videoState state;
    videoResolution res;
    memset(&state, 0, sizeof(state));
    memset(&res, 0, sizeof(res));
    bool have_state = (videoGetState(0, 0, &state) == 0 &&
                       videoGetResolution(state.displayMode.resolution, &res) == 0);
    if (have_state) {
        if (width == 0u || height == 0u) {
            width  = res.width;
            height = res.height;
        }
    } else if (width == 0u || height == 0u) {
        width = 1280u;
        height = 720u;
    }

    g_disp_w      = width;
    g_disp_h      = height;
    g_fb_w        = width;
    g_fb_h        = height;
    ps2cell_overlay_set_display_size(g_disp_w, g_disp_h);
    /* Mandatory 64-line real-PS3 render-target height padding! */
    g_fb_h_padded = ps2cell_rsx_pad_height(height);
    g_color_pitch = gcmGetTiledPitchSize(g_fb_w * 4u);
    if (g_color_pitch < g_fb_w * 4u) g_color_pitch = rsx_tile_pitch(g_fb_w * 4u);
    g_depth_pitch = g_color_pitch;

    g_cmd_mem = memalign(1024u * 1024u, RSX_CMD_SIZE);
    if (!g_cmd_mem) {
        ps2cell_log("ps2cell_rsx: memalign cmd_mem failed\n");
        return -1;
    }

    if (rsxInit(&g_rsx_ctx, 0x100000, RSX_CMD_SIZE, g_cmd_mem) != 0 || !g_rsx_ctx) {
        ps2cell_log("ps2cell_rsx: rsxInit failed\n");
        free(g_cmd_mem);
        g_cmd_mem = NULL;
        return -1;
    }

    /* Always preserve XMB's current resolution & aspect (forcing another mode can black-screen real TVs!) */
    videoConfiguration vcfg;
    memset(&vcfg, 0, sizeof(vcfg));
    vcfg.resolution = have_state ? state.displayMode.resolution : VIDEO_RESOLUTION_720;
    vcfg.format     = VIDEO_BUFFER_FORMAT_XRGB;
    vcfg.pitch      = g_color_pitch;
    vcfg.aspect     = have_state ? state.displayMode.aspect : VIDEO_ASPECT_16_9;
    s32 vr = videoConfigure(0, &vcfg, NULL, 0);
    if (vr != 0) {
        ps2cell_log("ps2cell_rsx: videoConfigure failed (%d)\n", (int)vr);
    }

    gcmSetFlipMode(GCM_FLIP_VSYNC);
    *(volatile u32 *)gcmGetLabelAddress(RSX_LABEL_FLIP) = 0u;
    g_vblank_flip_hist[0] = 0u;
    g_vblank_flip_hist[1] = 0u;
    gcmSetFlipHandler(rsx_on_flip);
    gcmSetVBlankHandler(rsx_on_vblank);
    memset(g_tile_bound, 0, sizeof(g_tile_bound));
    g_zcull_bound = false;

    /* Allocate 64 KB-aligned tiled triple-buffered color targets in GDDR3 VRAM */
    uint32_t color_size = align_up(g_color_pitch * g_fb_h_padded, 65536u);
    for (uint32_t i = 0; i < RSX_NUM_BUFFERS; ++i) {
        g_color_ptr[i] = rsxMemalign(65536u, color_size);
        if (!g_color_ptr[i]) return -1;
        memset(g_color_ptr[i], 0, color_size);
        rsxAddressToOffset(g_color_ptr[i], &g_color_ofs[i]);
        s32 tr = gcmSetTileInfo(i, GCM_LOCATION_RSX, g_color_ofs[i], color_size,
                                g_color_pitch, GCM_COMPMODE_DISABLED, 0, 0);
        if (tr == 0 && gcmBindTile(i) == 0) {
            g_tile_bound[i] = true;
        }
        gcmSetDisplayBuffer(i, g_color_ofs[i], g_color_pitch, g_disp_w, g_disp_h);
    }

    /* Pre-allocate 1 reusable linear VRAM render target for sub-native render resolutions
     * (zero runtime VRAM fragmentation, 64-line padded, hardware-bilinear upscaled to scanout!) */
    g_off_color_ptr = rsxMemalign(65536u, color_size);
    if (g_off_color_ptr) {
        memset(g_off_color_ptr, 0, color_size);
        rsxAddressToOffset(g_off_color_ptr, &g_off_color_ofs);
    }
    memset(g_osd_stage, 0, sizeof(g_osd_stage));
    g_osd_cur_buf = 0u;
    g_osd_uploaded = false;

    /* Allocate tiled Z24S8 depth buffer + bind ZCull (slot 0, tile slot 3) */
    uint32_t depth_size = align_up(g_depth_pitch * g_fb_h_padded, 65536u);
    g_depth_ptr = rsxMemalign(65536u, depth_size);
    if (!g_depth_ptr) return -1;
    rsxAddressToOffset(g_depth_ptr, &g_depth_ofs);
    if (gcmSetTileInfo(RSX_NUM_BUFFERS, GCM_LOCATION_RSX, g_depth_ofs, depth_size,
                       g_depth_pitch, GCM_COMPMODE_Z32_SEPSTENCIL_REGULAR, 0, 2) == 0 &&
        gcmBindTile(RSX_NUM_BUFFERS) == 0)
    {
        g_tile_bound[RSX_NUM_BUFFERS] = true;
    }
    if (gcmBindZcull(0, g_depth_ofs, align_up(g_fb_w, 64u), g_fb_h_padded,
                     0, GCM_ZCULL_Z24S8, GCM_SURFACE_CENTER_1,
                     GCM_ZCULL_GREATER, GCM_ZCULL_LONES, GCM_SCULL_SFUNC_ALWAYS, 0, 0) == 0)
    {
        g_zcull_bound = true;
    }

    /* Allocate & map 64 MB RSX Main-Memory pool (8 MB vertex ring + 56 MB texture pool) */
    g_main_pool = (uint8_t *)memalign(1024u * 1024u, RSX_MAIN_POOL_SIZE);
    if (!g_main_pool) return -1;
    if (gcmMapMainMemory(g_main_pool, RSX_MAIN_POOL_SIZE, &g_main_pool_ofs) != 0) {
        ps2cell_log("ps2cell_rsx: gcmMapMainMemory failed\n");
        return -1;
    }
    memset(g_tex_cache, 0, sizeof(g_tex_cache));
    memset(g_content_cache, 0, sizeof(g_content_cache));
    memset(g_content_rr, 0, sizeof(g_content_rr));
    memset(g_vram_gen_at_flip, 0, sizeof(g_vram_gen_at_flip));
    /* Populate 1x1 white dummy texture (64-byte pitch line) for untextured draws */
    memset(g_main_pool + RSX_DUMMY_TEX_OFS, 0xFF, 64u);

    /* Load embedded NV40 GS vertex & fragment shader binaries */
    g_vp = (const rsxVertexProgram *)gs_base_vpo;
    g_fp = (const rsxFragmentProgram *)gs_base_fpo;
    u32 vp_sz = 0, fp_sz = 0;
    void *fp_ucode = NULL;
    rsxVertexProgramGetUCode(g_vp, &g_vp_ucode, &vp_sz);
    rsxFragmentProgramGetUCode(g_fp, &fp_ucode, &fp_sz);

    g_fp_slot_stride = align_up(fp_sz, 64u);
    g_fp_vram = (uint8_t *)rsxMemalign(64u, g_fp_slot_stride * RSX_FP_RING_SLOTS);
    if (!g_fp_vram) return -1;
    for (uint32_t s = 0; s < RSX_FP_RING_SLOTS; ++s) {
        memcpy(g_fp_vram + s * g_fp_slot_stride, fp_ucode, fp_sz);
    }
    rsxAddressToOffset(g_fp_vram, &g_fp_vram_ofs);
    memset(g_fp_variants, 0, sizeof(g_fp_variants));
    g_fp_variant_count = 0u;
    g_fp_slot_cursor = 0;

    g_vp_scale_c  = rsxVertexProgramGetConst(g_vp, "u_screen_scale");
    g_vp_bias_c   = rsxVertexProgramGetConst(g_vp, "u_screen_bias");
    g_attr_pos    = rsxVertexProgramGetAttrib(g_vp, "vin.pos");
    g_attr_col    = rsxVertexProgramGetAttrib(g_vp, "vin.color");
    g_attr_stq    = rsxVertexProgramGetAttrib(g_vp, "vin.stq");
    g_fp_mode_c   = rsxFragmentProgramGetConst(g_fp, "u_gs_mode");
    g_fp_tscale_c = NULL;
    g_fp_tex0     = rsxFragmentProgramGetAttrib(g_fp, "u_tex0");

    /* Queue initial flip to buffer 0 and wait for completion so g_flips_queued == g_flips_done == 1 */
    g_flips_done    = 0u;
    g_flips_queued  = 0u;
    g_vtx_wrap_flip = 1u;
    rsxSetWriteBackendLabel(g_rsx_ctx, RSX_LABEL_FLIP, 1u);
    gcmSetFlip(g_rsx_ctx, 0);
    rsxFlushBuffer(g_rsx_ctx);
    gcmSetWaitFlip(g_rsx_ctx);
    rsxFinish(g_rsx_ctx, 0x1017u);
    g_flips_queued  = 1u;
    g_flips_done    = 1u;
    g_vblank_flip_hist[0] = 1u;
    g_vblank_flip_hist[1] = 1u;
    g_cur_buf       = 1u;
    g_rsx_inited    = true;

    ps2cell_log("ps2cell_rsx: %ux%u (padded=%u, pitch=%u, fp=%u B, pool=0x%x, vp_c=%p/%p, fp_c=%p)\n",
                g_fb_w, g_fb_h, g_fb_h_padded, g_color_pitch, (unsigned)fp_sz, g_main_pool_ofs,
                (void *)g_vp_scale_c, (void *)g_vp_bias_c, (void *)g_fp_mode_c);
    return 0;
}

void ps2cell_rsx_attach_gs(ps2_gs_t *gs) {
    g_attached_gs = gs;
    if (gs) {
        gs->draw_cb   = rsx_gs_draw_cb;
        gs->draw_user = NULL;
        ps2_gs_enable_lazy(gs, true);
        memcpy(g_vram_gen_at_flip, gs->vram_page_gen, sizeof(g_vram_gen_at_flip));
    }
}

void ps2cell_rsx_shutdown(void) {
    if (!g_rsx_inited) return;
    rsxFinish(g_rsx_ctx, 0xCAFE);
    if (g_zcull_bound) {
        gcmUnbindZcull(0);
        g_zcull_bound = false;
    }
    for (uint32_t i = 0; i <= RSX_NUM_BUFFERS; ++i) {
        if (g_tile_bound[i]) {
            gcmUnbindTile(i);
            g_tile_bound[i] = false;
        }
    }
    for (uint32_t i = 0; i < RSX_NUM_BUFFERS; ++i) {
        if (g_color_ptr[i]) { rsxFree(g_color_ptr[i]); g_color_ptr[i] = NULL; }
    }
    if (g_off_color_ptr) { rsxFree(g_off_color_ptr); g_off_color_ptr = NULL; }
    if (g_depth_ptr) { rsxFree(g_depth_ptr); g_depth_ptr = NULL; }
    if (g_fp_vram)   { rsxFree(g_fp_vram);   g_fp_vram = NULL; }
    if (g_main_pool) { free(g_main_pool);    g_main_pool = NULL; }
    if (g_cmd_mem)   { free(g_cmd_mem);      g_cmd_mem = NULL; }
    g_rsx_ctx = NULL;
    g_rsx_inited = false;
}

static bool rsx_fb_slot_has_fresh_trxdir(const ps2_gs_t *gs, uint32_t fb_pg) {
    uint32_t changed = 0u;
    for (uint32_t k = 0u; k < 4u; ++k) {
        uint32_t pg = (fb_pg + k * 35u) & 511u;
        if (gs->vram_page_gen[pg] != g_vram_gen_at_flip[pg]) changed++;
    }
    return changed >= 3u;
}

/* Present a direct-VRAM Host->Local (TRXDIR) framebuffer blit (e.g. PS2 IPU FMVs or
 * 2D software framebuffer writes straight into DISPFB2 / backbuffer without slow 1024x512 copy). */
static void rsx_present_direct_vram_fb(void) {
    if (!g_rsx_inited || !g_attached_gs || !g_attached_gs->vram || !g_vp || !g_fp) return;
    /* Only run direct-VRAM presentation on frames with zero 2D/3D GS geometry draws (FMVs /
     * software-blitted screens) so texture/font VRAM uploads can NEVER overwrite a live scene! */
    if (g_draws_this_frame > 0u) {
        g_last_fmv_fbp = 0xFFFFFFFFu;
        return;
    }
    uint32_t fb_pg = g_attached_gs->disp_fbp & 511u;
    bool fresh_blit = rsx_fb_slot_has_fresh_trxdir(g_attached_gs, fb_pg);
    if (!fresh_blit && g_seen_fb_tbp[0] != 0xFFFFFFFFu &&
        rsx_fb_slot_has_fresh_trxdir(g_attached_gs, (g_seen_fb_tbp[0] >> 5) & 511u)) {
        fb_pg = (g_seen_fb_tbp[0] >> 5) & 511u;
        fresh_blit = true;
    } else if (!fresh_blit && g_seen_fb_tbp[1] != 0xFFFFFFFFu &&
        rsx_fb_slot_has_fresh_trxdir(g_attached_gs, (g_seen_fb_tbp[1] >> 5) & 511u)) {
        fb_pg = (g_seen_fb_tbp[1] >> 5) & 511u;
        fresh_blit = true;
    }
    bool hold_blit = (!fresh_blit && g_last_fmv_fbp == fb_pg);
    if (!fresh_blit && !hold_blit) {
        return;
    }

    if (fresh_blit) {
        uint32_t *dst_argb = (uint32_t *)(g_main_pool + RSX_FMV_TEX_OFS);
        ps2_gs_decode_psmct32_rect_argb8(g_attached_gs->vram, fb_pg << 5, 10u,
                                         RSX_FMV_TEX_W, RSX_FMV_TEX_H, dst_argb);
        rsxInvalidateTextureCache(g_rsx_ctx, GCM_INVALIDATE_TEXTURE);
        g_last_fmv_fbp = fb_pg;
    }

    rsxSetScissor(g_rsx_ctx, 0, 0, (u16)g_fb_w, (u16)g_fb_h);
    rsxSetColorMask(g_rsx_ctx, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
    rsxSetBlendEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetDepthTestEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetDepthWriteEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetCullFaceEnable(g_rsx_ctx, GCM_FALSE);

    u8 tex_unit = g_fp_tex0 ? g_fp_tex0->index : 0u;
    gcmTexture ftex;
    memset(&ftex, 0, sizeof(ftex));
    ftex.format    = GCM_TEXTURE_FORMAT_A8R8G8B8 | GCM_TEXTURE_FORMAT_LIN;
    ftex.mipmap    = 1;
    ftex.dimension = GCM_TEXTURE_DIMS_2D;
    ftex.cubemap   = GCM_FALSE;
    ftex.remap     = ((GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT));
    ftex.width     = (u16)RSX_FMV_TEX_W;
    ftex.height    = (u16)RSX_FMV_TEX_H;
    ftex.depth     = 1;
    ftex.location  = GCM_LOCATION_CELL;
    ftex.pitch     = RSX_FMV_TEX_PITCH;
    ftex.offset    = g_main_pool_ofs + RSX_FMV_TEX_OFS;
    rsxLoadTexture(g_rsx_ctx, tex_unit, &ftex);
    rsxTextureControl(g_rsx_ctx, tex_unit, GCM_TRUE, 0, 0, GCM_TEXTURE_MAX_ANISO_1);
    rsxTextureFilter(g_rsx_ctx, tex_unit, 0, GCM_TEXTURE_LINEAR, GCM_TEXTURE_LINEAR, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
    rsxTextureWrapMode(g_rsx_ctx, tex_unit, GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE,
                       GCM_TEXTURE_CLAMP_TO_EDGE, 0, GCM_TEXTURE_ZFUNC_LESS, 0);

    /* Bind DECAL RGB (TME=1, TFX=1, TCC=0, ATE=off) fragment program variant */
    f32 fp_mode[4] = { 1.0f, 1.0f, 0.0f, -1.0f };
    uint32_t fp_ofs = 0xFFFFFFFFu;
    for (uint32_t k = 0; k < g_fp_variant_count; ++k) {
        if (memcmp(g_fp_variants[k].mode, fp_mode, sizeof(fp_mode)) == 0) {
            fp_ofs = g_fp_variants[k].vram_ofs;
            break;
        }
    }
    if (fp_ofs == 0xFFFFFFFFu) {
        if (g_fp_variant_count >= RSX_FP_RING_SLOTS) {
            /* Drain RSX before reclaiming VRAM FP slots so live draws never read patched ucode */
            rsxFinish(g_rsx_ctx, 0x46505652u);
            g_fp_variant_count = 0u;
            g_fp_slot_cursor = 0u;
            g_bound_fp_ofs = 0xFFFFFFFFu;
        }
        uint32_t slot_id = g_fp_slot_cursor & (RSX_FP_RING_SLOTS - 1u);
        g_fp_slot_cursor++;
        fp_ofs = g_fp_vram_ofs + slot_id * g_fp_slot_stride;
        if (g_fp_mode_c) {
            rsxSetFragmentProgramParameter(g_rsx_ctx, (rsxFragmentProgram *)g_fp, g_fp_mode_c, fp_mode, fp_ofs, GCM_LOCATION_RSX);
        }
        memcpy(g_fp_variants[g_fp_variant_count].mode, fp_mode, sizeof(fp_mode));
        g_fp_variants[g_fp_variant_count].vram_ofs = fp_ofs;
        g_fp_variants[g_fp_variant_count].valid = 1u;
        g_fp_variant_count++;
    }
    rsxLoadFragmentProgramLocation(g_rsx_ctx, (rsxFragmentProgram *)g_fp, fp_ofs, GCM_LOCATION_RSX);

    uint32_t vbytes = 6u * (uint32_t)sizeof(rsx_gs_vtx_t);
    uint32_t vofs = rsx_alloc_vtx_ring(vbytes);
    rsx_gs_vtx_t *q = (rsx_gs_vtx_t *)(g_main_pool + vofs);
    static const float k_qx[6] = { 0.0f, 640.0f, 640.0f,   0.0f, 640.0f,   0.0f };
    static const float k_qy[6] = { 0.0f,   0.0f, 448.0f,   0.0f, 448.0f, 448.0f };
    static const float k_qs[6] = { 0.0f,   1.0f,   1.0f,   0.0f,   1.0f,   0.0f };
    static const float k_qt[6] = { 0.0f,   0.0f,   1.0f,   0.0f,   1.0f,   1.0f };
    for (int i = 0; i < 6; ++i) {
        q[i].x = k_qx[i]; q[i].y = k_qy[i]; q[i].z = 0.0f;
        q[i].s = k_qs[i]; q[i].t = k_qt[i]; q[i].q = 1.0f;
        q[i].r = 0x80u; q[i].g = 0x80u; q[i].b = 0x80u; q[i].a = 0x80u;
        q[i].fog = 0u; q[i].prim_type = 3u; q[i].ctxt = 0u; q[i].flags = 0u;
    }
    uint32_t ring_rsx_ofs = g_main_pool_ofs + vofs;
    uint32_t stride = (uint32_t)sizeof(rsx_gs_vtx_t);
    u8 idx_pos = g_attr_pos ? g_attr_pos->index : 0u;
    u8 idx_col = g_attr_col ? g_attr_col->index : 3u;
    u8 idx_stq = g_attr_stq ? g_attr_stq->index : 8u;
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_pos, 0, ring_rsx_ofs + 0u,  stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_stq, 0, ring_rsx_ofs + 12u, stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_col, 0, ring_rsx_ofs + 24u, stride, 4, GCM_VERTEX_DATA_TYPE_U8,  GCM_LOCATION_CELL);
    rsxInvalidateVertexCache(g_rsx_ctx);
    rsxDrawVertexArray(g_rsx_ctx, GCM_TYPE_TRIANGLES, 0, 6u);
}

static uint32_t rsx_get_or_alloc_fp_variant(const f32 fp_mode[4]) {
    for (uint32_t k = 0; k < g_fp_variant_count; ++k) {
        if (memcmp(g_fp_variants[k].mode, fp_mode, sizeof(f32) * 4u) == 0) {
            return g_fp_variants[k].vram_ofs;
        }
    }
    if (g_fp_variant_count >= RSX_FP_RING_SLOTS) {
        rsxFinish(g_rsx_ctx, 0x46505652u);
        g_fp_variant_count = 0u;
        g_fp_slot_cursor = 0u;
        g_bound_fp_ofs = 0xFFFFFFFFu;
    }
    uint32_t slot_id = g_fp_slot_cursor & (RSX_FP_RING_SLOTS - 1u);
    g_fp_slot_cursor++;
    uint32_t fp_ofs = g_fp_vram_ofs + slot_id * g_fp_slot_stride;
    if (g_fp_mode_c) {
        rsxSetFragmentProgramParameter(g_rsx_ctx, (rsxFragmentProgram *)g_fp, g_fp_mode_c,
                                       (f32 *)fp_mode, fp_ofs, GCM_LOCATION_RSX);
    }
    memcpy(g_fp_variants[g_fp_variant_count].mode, fp_mode, sizeof(f32) * 4u);
    g_fp_variants[g_fp_variant_count].vram_ofs = fp_ofs;
    g_fp_variants[g_fp_variant_count].valid = 1u;
    g_fp_variant_count++;
    return fp_ofs;
}

static void rsx_emit_quad_vtx(rsx_gs_vtx_t *q, float x0, float y0, float x1, float y1,
                              float u0, float v0, float u1, float v1) {
    const float xs[6] = { x0, x1, x1, x0, x1, x0 };
    const float ys[6] = { y0, y0, y1, y0, y1, y1 };
    const float us[6] = { u0, u1, u1, u0, u1, u0 };
    const float vs[6] = { v0, v0, v1, v0, v1, v1 };
    for (int i = 0; i < 6; ++i) {
        q[i].x = xs[i]; q[i].y = ys[i]; q[i].z = 0.0f;
        q[i].s = us[i]; q[i].t = vs[i]; q[i].q = 1.0f;
        q[i].r = 0x80u; q[i].g = 0x80u; q[i].b = 0x80u; q[i].a = 0x80u;
        q[i].fog = 0u; q[i].prim_type = 3u; q[i].ctxt = 0u; q[i].flags = 0u;
    }
}

static void rsx_upscale_offscreen_to_scanout(void) {
    if (!g_off_color_ptr || g_direct_scanout) return;
    /* Flush RSX texture cache so sampling g_off_color_ofs sees completed ROP writes */
    rsxInvalidateTextureCache(g_rsx_ctx, GCM_INVALIDATE_TEXTURE);
    bind_render_target(g_color_ofs[g_cur_buf], g_disp_w, g_disp_h);
    rsxSetBlendEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetDepthTestEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetDepthWriteEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetCullFaceEnable(g_rsx_ctx, GCM_FALSE);

    u8 tex_unit = g_fp_tex0 ? g_fp_tex0->index : 0u;
    gcmTexture stex;
    memset(&stex, 0, sizeof(stex));
    stex.format    = GCM_TEXTURE_FORMAT_A8R8G8B8 | GCM_TEXTURE_FORMAT_LIN;
    stex.mipmap    = 1;
    stex.dimension = GCM_TEXTURE_DIMS_2D;
    stex.cubemap   = GCM_FALSE;
    stex.remap     = ((GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT));
    stex.width     = (u16)g_fb_w;
    stex.height    = (u16)g_fb_h;
    stex.depth     = 1;
    stex.location  = GCM_LOCATION_RSX;
    stex.pitch     = g_color_pitch;
    stex.offset    = g_off_color_ofs;
    rsxLoadTexture(g_rsx_ctx, tex_unit, &stex);
    rsxTextureControl(g_rsx_ctx, tex_unit, GCM_TRUE, 0, 0, GCM_TEXTURE_MAX_ANISO_1);
    rsxTextureFilter(g_rsx_ctx, tex_unit, 0, GCM_TEXTURE_LINEAR, GCM_TEXTURE_LINEAR, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
    rsxTextureWrapMode(g_rsx_ctx, tex_unit, GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE,
                       GCM_TEXTURE_CLAMP_TO_EDGE, 0, GCM_TEXTURE_ZFUNC_LESS, 0);

    f32 fp_mode[4] = { 1.0f, 1.0f, 0.0f, -1.0f }; /* DECAL RGB */
    uint32_t fp_ofs = rsx_get_or_alloc_fp_variant(fp_mode);
    rsxLoadFragmentProgramLocation(g_rsx_ctx, (rsxFragmentProgram *)g_fp, fp_ofs, GCM_LOCATION_RSX);

    uint32_t vofs = rsx_alloc_vtx_ring(6u * (uint32_t)sizeof(rsx_gs_vtx_t));
    rsx_gs_vtx_t *q = (rsx_gs_vtx_t *)(g_main_pool + vofs);
    rsx_emit_quad_vtx(q, 0.0f, 0.0f, 640.0f, 448.0f, 0.0f, 0.0f, 1.0f, 1.0f);

    uint32_t ring_rsx_ofs = g_main_pool_ofs + vofs;
    uint32_t stride = (uint32_t)sizeof(rsx_gs_vtx_t);
    u8 idx_pos = g_attr_pos ? g_attr_pos->index : 0u;
    u8 idx_col = g_attr_col ? g_attr_col->index : 3u;
    u8 idx_stq = g_attr_stq ? g_attr_stq->index : 8u;
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_pos, 0, ring_rsx_ofs + 0u,  stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_stq, 0, ring_rsx_ofs + 12u, stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_col, 0, ring_rsx_ofs + 24u, stride, 4, GCM_VERTEX_DATA_TYPE_U8,  GCM_LOCATION_CELL);
    rsxInvalidateVertexCache(g_rsx_ctx);
    rsxDrawVertexArray(g_rsx_ctx, GCM_TYPE_TRIANGLES, 0, 6u);
}

static void rsx_draw_overlay(void) {
    if (!ps2cell_overlay_is_visible() || !g_vp || !g_fp || !g_main_pool) return;

    uint32_t hud_w = 0u, hud_h = 0u, menu_w = 0u, menu_h = 0u;
    bool redrawn = ps2cell_overlay_render_argb8(g_osd_stage, &hud_w, &hud_h, &menu_w, &menu_h);
    if (hud_w == 0u && menu_w == 0u) return;

    if (redrawn || !g_osd_uploaded) {
        g_osd_cur_buf ^= 1u;
        uint32_t dst_ofs = g_osd_cur_buf ? RSX_OSD_TEX1_OFS : RSX_OSD_TEX0_OFS;
        memcpy(g_main_pool + dst_ofs, g_osd_stage, RSX_OSD_TEX_SIZE);
        rsxInvalidateTextureCache(g_rsx_ctx, GCM_INVALIDATE_TEXTURE);
        g_osd_uploaded = true;
    }

    if (g_direct_scanout) {
        /* Reset scissor/viewport to full native display so guest scissor can't clip HUD */
        rsxSetScissor(g_rsx_ctx, 0, 0, (u16)g_disp_w, (u16)g_disp_h);
        rsxSetColorMask(g_rsx_ctx, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
    }
    rsxSetDepthTestEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetDepthWriteEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetCullFaceEnable(g_rsx_ctx, GCM_FALSE);
    rsxSetBlendEnable(g_rsx_ctx, GCM_TRUE);
    rsxSetBlendEquation(g_rsx_ctx, PS2_RSX_FUNC_ADD, PS2_RSX_FUNC_ADD);
    rsxSetBlendFunc(g_rsx_ctx, PS2_RSX_SRC_ALPHA, PS2_RSX_ONE_MINUS_SRC_ALPHA,
                    PS2_RSX_ONE, PS2_RSX_ZERO);

    u8 tex_unit = g_fp_tex0 ? g_fp_tex0->index : 0u;
    uint32_t osd_ofs = g_main_pool_ofs + (g_osd_cur_buf ? RSX_OSD_TEX1_OFS : RSX_OSD_TEX0_OFS);
    gcmTexture otex;
    memset(&otex, 0, sizeof(otex));
    otex.format    = GCM_TEXTURE_FORMAT_A8R8G8B8 | GCM_TEXTURE_FORMAT_LIN;
    otex.mipmap    = 1;
    otex.dimension = GCM_TEXTURE_DIMS_2D;
    otex.cubemap   = GCM_FALSE;
    otex.remap     = ((GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
                      (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
                      (GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT));
    otex.width     = (u16)PS2CELL_OSD_TEX_W;
    otex.height    = (u16)PS2CELL_OSD_TEX_H;
    otex.depth     = 1;
    otex.location  = GCM_LOCATION_CELL;
    otex.pitch     = RSX_OSD_TEX_PITCH;
    otex.offset    = osd_ofs;
    rsxLoadTexture(g_rsx_ctx, tex_unit, &otex);
    rsxTextureControl(g_rsx_ctx, tex_unit, GCM_TRUE, 0, 0, GCM_TEXTURE_MAX_ANISO_1);
    rsxTextureFilter(g_rsx_ctx, tex_unit, 0, GCM_TEXTURE_NEAREST, GCM_TEXTURE_NEAREST, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
    rsxTextureWrapMode(g_rsx_ctx, tex_unit, GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE,
                       GCM_TEXTURE_CLAMP_TO_EDGE, 0, GCM_TEXTURE_ZFUNC_LESS, 0);

    f32 fp_mode[4] = { 1.0f, 1.0f, 1.0f, -1.0f }; /* DECAL RGBA (PS2 0x80 == 1.0 alpha) */
    uint32_t fp_ofs = rsx_get_or_alloc_fp_variant(fp_mode);
    rsxLoadFragmentProgramLocation(g_rsx_ctx, (rsxFragmentProgram *)g_fp, fp_ofs, GCM_LOCATION_RSX);

    uint32_t nverts = ((hud_w > 0u) ? 6u : 0u) + ((menu_w > 0u) ? 6u : 0u);
    uint32_t vofs = rsx_alloc_vtx_ring(nverts * (uint32_t)sizeof(rsx_gs_vtx_t));
    rsx_gs_vtx_t *q = (rsx_gs_vtx_t *)(g_main_pool + vofs);
    uint32_t vi = 0u;
    if (hud_w > 0u) {
        /* Top-left performance HUD in 640x448 virtual coordinates */
        rsx_emit_quad_vtx(&q[vi], 18.0f, 14.0f, 274.0f, 82.0f,
                          0.0f, 0.0f,
                          (float)hud_w / (float)PS2CELL_OSD_TEX_W,
                          (float)hud_h / (float)PS2CELL_OSD_TEX_H);
        vi += 6u;
    }
    if (menu_w > 0u) {
        /* Centered SELECT+L2 overlay menu in 640x448 virtual coordinates */
        rsx_emit_quad_vtx(&q[vi], 140.0f, 128.0f, 500.0f, 320.0f,
                          0.0f, (float)PS2CELL_OSD_MENU_Y / (float)PS2CELL_OSD_TEX_H,
                          (float)menu_w / (float)PS2CELL_OSD_TEX_W,
                          (float)(PS2CELL_OSD_MENU_Y + menu_h) / (float)PS2CELL_OSD_TEX_H);
        vi += 6u;
    }

    uint32_t ring_rsx_ofs = g_main_pool_ofs + vofs;
    uint32_t stride = (uint32_t)sizeof(rsx_gs_vtx_t);
    u8 idx_pos = g_attr_pos ? g_attr_pos->index : 0u;
    u8 idx_col = g_attr_col ? g_attr_col->index : 3u;
    u8 idx_stq = g_attr_stq ? g_attr_stq->index : 8u;
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_pos, 0, ring_rsx_ofs + 0u,  stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_stq, 0, ring_rsx_ofs + 12u, stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
    rsxBindVertexArrayAttrib(g_rsx_ctx, idx_col, 0, ring_rsx_ofs + 24u, stride, 4, GCM_VERTEX_DATA_TYPE_U8,  GCM_LOCATION_CELL);
    rsxInvalidateVertexCache(g_rsx_ctx);
    rsxDrawVertexArray(g_rsx_ctx, GCM_TYPE_TRIANGLES, 0, vi);
}

void ps2cell_rsx_begin_frame(uint32_t clear_argb) {
    if (!g_rsx_inited) return;
    g_draws_this_frame = 0u;
    g_frame_draw_us_start = g_prof_rsx_draw_us;
    if (g_attached_gs) {
        memcpy(g_vram_gen_at_flip, g_attached_gs->vram_page_gen, sizeof(g_vram_gen_at_flip));
    }
    /* Mandatory post-flip surface & viewport rebind (fzgx-ps3/docs/PSL1GHT-fixes.md #10) */
    bind_surface_and_viewport(g_cur_buf);
    rsxSetClearColor(g_rsx_ctx, clear_argb);
    rsxSetClearDepthStencil(g_rsx_ctx, 0x00000000u); /* PS2 reversed-Z far = 0 */
    rsxClearSurface(g_rsx_ctx, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A |
                               GCM_CLEAR_Z | GCM_CLEAR_S);
}

void ps2cell_rsx_end_frame_and_flip(void) {
    if (!g_rsx_inited) return;
    rsx_present_direct_vram_fb();
    if (!g_direct_scanout) {
        rsx_upscale_offscreen_to_scanout();
    }
    uint64_t frame_draw_us = (g_prof_rsx_draw_us >= g_frame_draw_us_start)
                             ? (g_prof_rsx_draw_us - g_frame_draw_us_start) : 0ULL;
    ps2cell_ps3_poll_overlay_pad();
    ps2cell_overlay_tick_frame(g_draws_this_frame, frame_draw_us);
    rsx_draw_overlay();
    g_prof_rsx_frames++;
    if ((g_prof_rsx_frames % 60u) == 0u) {
        ps2cell_log("  [RSX PROF #%u] draws=%u/f l1=%u c_hit=%u dec=%u fp_bind=%u/f fp_vars=%u (draw=%u.%ums hash=%u.%ums dec=%u.%ums)\n",
                    g_prof_rsx_frames,
                    g_prof_rsx_draws / 60u,
                    g_prof_rsx_l1_hit / 60u,
                    g_prof_rsx_c_hit / 60u,
                    g_prof_rsx_tex_dec,
                    g_prof_rsx_fp_bind / 60u,
                    g_fp_variant_count,
                    (unsigned)(g_prof_rsx_draw_us / 60000ULL), (unsigned)((g_prof_rsx_draw_us / 6000ULL) % 10ULL),
                    (unsigned)(g_prof_rsx_hash_us / 60000ULL), (unsigned)((g_prof_rsx_hash_us / 6000ULL) % 10ULL),
                    (unsigned)(g_prof_rsx_dec_us / 60000ULL),  (unsigned)((g_prof_rsx_dec_us / 6000ULL) % 10ULL));
        g_prof_rsx_draws = g_prof_rsx_l1_hit = g_prof_rsx_c_hit = g_prof_rsx_tex_dec = g_prof_rsx_fp_bind = 0u;
        g_prof_rsx_draw_us = g_prof_rsx_hash_us = g_prof_rsx_dec_us = 0ULL;
    }
    rsxSetWriteBackendLabel(g_rsx_ctx, RSX_LABEL_FLIP, g_flips_queued + 1u);
    gcmSetFlip(g_rsx_ctx, g_cur_buf);
    rsxFlushBuffer(g_rsx_ctx);
    g_flips_queued++;
    g_cur_buf = (g_cur_buf + 1u) % RSX_NUM_BUFFERS;
    /* Wait ONLY while 2 flips are still uncompleted so the next g_cur_buf is guaranteed
     * off-screen before begin_frame() clears it, with ZERO VSync stall when < 60 FPS! */
    while ((int32_t)(g_flips_queued - g_flips_done) >= (int32_t)(RSX_NUM_BUFFERS - 1u) && ps2cell_poll_system()) {
        usleep(200);
    }
}

#else

/* Host PPC64 QEMU no-op stubs */
int  ps2cell_rsx_init(uint32_t width, uint32_t height) { (void)width; (void)height; return 0; }
void ps2cell_rsx_attach_gs(ps2_gs_t *gs) { (void)gs; }
void ps2cell_rsx_shutdown(void) {}
void ps2cell_rsx_begin_frame(uint32_t clear_argb) { (void)clear_argb; }
void ps2cell_rsx_end_frame_and_flip(void) {}

#endif
