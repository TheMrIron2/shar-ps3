#ifndef PS2CELL_OVERLAY_H
#define PS2CELL_OVERLAY_H

/* ============================================================================
 * libps2cell Runtime Overlay Menu (SELECT + L2), Performance HUD & Resolution
 *
 * Clean-room, game-agnostic on-screen menu and telemetry HUD built directly
 * into libps2cell so every PS2-to-PS3 port gets live FPS/timing metrics and
 * instant render-resolution switching without HDMI mode renegotiation.
 * ============================================================================ */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Active-HIGH button bitmask matching PS2 DualShock bit positions */
#define PS2CELL_BTN_SELECT   (1u << 0)
#define PS2CELL_BTN_L3       (1u << 1)
#define PS2CELL_BTN_R3       (1u << 2)
#define PS2CELL_BTN_START    (1u << 3)
#define PS2CELL_BTN_UP       (1u << 4)
#define PS2CELL_BTN_RIGHT    (1u << 5)
#define PS2CELL_BTN_DOWN     (1u << 6)
#define PS2CELL_BTN_LEFT     (1u << 7)
#define PS2CELL_BTN_L2       (1u << 8)
#define PS2CELL_BTN_R2       (1u << 9)
#define PS2CELL_BTN_L1       (1u << 10)
#define PS2CELL_BTN_R1       (1u << 11)
#define PS2CELL_BTN_TRIANGLE (1u << 12)
#define PS2CELL_BTN_CIRCLE   (1u << 13)
#define PS2CELL_BTN_CROSS    (1u << 14)
#define PS2CELL_BTN_SQUARE   (1u << 15)

/* Overlay texture atlas dimensions (256-byte aligned rows, fits in 512 KB) */
#define PS2CELL_OSD_TEX_W    512u
#define PS2CELL_OSD_TEX_H    256u
#define PS2CELL_OSD_HUD_H     80u   /* Rows [0..79]:   top-left performance HUD */
#define PS2CELL_OSD_MENU_Y    80u   /* Rows [80..255]: centered SELECT+L2 menu  */
#define PS2CELL_OSD_MENU_H   176u

typedef struct ps2cell_perf_stats {
    uint32_t fps_x10;
    uint32_t cpu_ms_x10;
    uint32_t dmac_ms_x10;
    uint32_t spu_ms_x10;
    uint32_t draw_ms_x10;
    uint32_t flip_ms_x10;
    uint32_t draws_per_frame;
    uint32_t verts_per_frame;
} ps2cell_perf_stats_t;

/* Reset overlay state and build available resolution presets <= disp_w x disp_h. */
void ps2cell_overlay_set_display_size(uint32_t disp_w, uint32_t disp_h);

/* Record active log file status string (shown inside SELECT+L2 menu for diagnostics). */
void ps2cell_overlay_set_log_status(const char *status);

/* Query current user-selected render resolution (always <= display size). */
void ps2cell_overlay_get_render_size(uint32_t *out_w, uint32_t *out_h);
const char *ps2cell_overlay_get_render_label(void);

/* Process active-HIGH DualShock button state; toggles menu on SELECT + L2.
 * Returns active-HIGH bitmask of buttons that should be suppressed from the guest
 * game while navigating or closing the overlay menu. */
uint16_t ps2cell_overlay_handle_pad(uint16_t btns_pressed);

bool ps2cell_overlay_menu_is_open(void);
bool ps2cell_overlay_perf_is_enabled(void);
bool ps2cell_overlay_is_visible(void);

/* Called once per presented frame to update live rolling FPS & RSX draw counts. */
void ps2cell_overlay_tick_frame(uint32_t draws_this_frame, uint64_t draw_us_this_frame);

/* Called by recomp/MMIO profiling window to feed detailed CPU/DMAC/SPU/flip timings. */
void ps2cell_overlay_set_frame_stats(const ps2cell_perf_stats_t *stats);

/* Software-render the active HUD and/or Menu into a 512x256 ARGB8888 buffer using
 * PS2 GS alpha scaling (0x80 == 1.0 opaque, 0x00 == transparent) so it composites
 * directly through libps2cell's existing gs_base NV40 fragment program.
 * Returns true if buf was redrawn (caller should invalidate RSX texture cache). */
bool ps2cell_overlay_render_argb8(uint32_t *buf, uint32_t *out_hud_w, uint32_t *out_hud_h,
                                  uint32_t *out_menu_w, uint32_t *out_menu_h);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_OVERLAY_H */
