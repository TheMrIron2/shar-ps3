/* Clean-Room libps2cell Runtime Overlay Menu (SELECT + L2), Performance HUD &
 * Instant Render-Resolution Switcher.
 *
 * Self-contained 8x8 ASCII bitmap font (0x20..0x7E) rasterized into a 512x256
 * ARGB8888 surface (with PS2 GS 0x80 == 1.0 alpha range so it renders directly
 * through libps2cell's existing NV40 gs_base shader without extra shader objects). */

#include "ps2cell/overlay.h"
#include "ps2cell/ps2cell.h"

#include <stdio.h>
#include <string.h>

/* ---------------- Minimal Public-Domain 8x8 Bitmap Font (ASCII 0x20..0x7E) ---------------- */
/* Bit 7 = leftmost pixel, 8 rows per glyph. */
static const uint8_t k_font8x8[95][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, /* ' ' 0x20 */
    {0x18,0x3C,0x3C,0x18,0x18,0x00,0x18,0x00}, /* '!' */
    {0x6C,0x6C,0x24,0x00,0x00,0x00,0x00,0x00}, /* '"' */
    {0x6C,0x6C,0xFE,0x6C,0xFE,0x6C,0x6C,0x00}, /* '#' */
    {0x18,0x7E,0xC0,0x7C,0x06,0xFC,0x18,0x00}, /* '$' */
    {0x00,0xC6,0xCC,0x18,0x30,0x66,0xC6,0x00}, /* '%' */
    {0x38,0x6C,0x38,0x76,0xDC,0xCC,0x76,0x00}, /* '&' */
    {0x18,0x18,0x30,0x00,0x00,0x00,0x00,0x00}, /* ''' */
    {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}, /* '(' */
    {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00}, /* ')' */
    {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}, /* '*' */
    {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00}, /* '+' */
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30}, /* ',' */
    {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00}, /* '-' */
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}, /* '.' */
    {0x06,0x0C,0x18,0x30,0x60,0xC0,0x80,0x00}, /* '/' */
    {0x7C,0xC6,0xCE,0xDE,0xF6,0xE6,0x7C,0x00}, /* '0' */
    {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}, /* '1' */
    {0x7C,0xC6,0x06,0x1C,0x30,0x66,0xFE,0x00}, /* '2' */
    {0x7C,0xC6,0x06,0x3C,0x06,0xC6,0x7C,0x00}, /* '3' */
    {0x1C,0x3C,0x6C,0xCC,0xFE,0x0C,0x1E,0x00}, /* '4' */
    {0xFE,0xC0,0xFC,0x06,0x06,0xC6,0x7C,0x00}, /* '5' */
    {0x38,0x60,0xC0,0xFC,0xC6,0xC6,0x7C,0x00}, /* '6' */
    {0xFE,0xC6,0x0C,0x18,0x30,0x30,0x30,0x00}, /* '7' */
    {0x7C,0xC6,0xC6,0x7C,0xC6,0xC6,0x7C,0x00}, /* '8' */
    {0x7C,0xC6,0xC6,0x7E,0x06,0x0C,0x78,0x00}, /* '9' */
    {0x00,0x18,0x18,0x00,0x00,0x18,0x18,0x00}, /* ':' */
    {0x00,0x18,0x18,0x00,0x00,0x18,0x18,0x30}, /* ';' */
    {0x0C,0x18,0x30,0x60,0x30,0x18,0x0C,0x00}, /* '<' */
    {0x00,0x00,0x7E,0x00,0x00,0x7E,0x00,0x00}, /* '=' */
    {0x60,0x30,0x18,0x0C,0x18,0x30,0x60,0x00}, /* '>' */
    {0x7C,0xC6,0x0C,0x18,0x18,0x00,0x18,0x00}, /* '?' */
    {0x7C,0xC6,0xDE,0xDE,0xDE,0xC0,0x78,0x00}, /* '@' */
    {0x38,0x6C,0xC6,0xFE,0xC6,0xC6,0xC6,0x00}, /* 'A' */
    {0xFC,0x66,0x66,0x7C,0x66,0x66,0xFC,0x00}, /* 'B' */
    {0x3C,0x66,0xC0,0xC0,0xC0,0x66,0x3C,0x00}, /* 'C' */
    {0xF8,0x6C,0x66,0x66,0x66,0x6C,0xF8,0x00}, /* 'D' */
    {0xFE,0x62,0x68,0x78,0x68,0x62,0xFE,0x00}, /* 'E' */
    {0xFE,0x62,0x68,0x78,0x68,0x60,0xF0,0x00}, /* 'F' */
    {0x3C,0x66,0xC0,0xC0,0xCE,0x66,0x3E,0x00}, /* 'G' */
    {0xC6,0xC6,0xC6,0xFE,0xC6,0xC6,0xC6,0x00}, /* 'H' */
    {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, /* 'I' */
    {0x1E,0x0C,0x0C,0x0C,0xCC,0xCC,0x78,0x00}, /* 'J' */
    {0xE6,0x66,0x6C,0x78,0x6C,0x66,0xE6,0x00}, /* 'K' */
    {0xF0,0x60,0x60,0x60,0x62,0x66,0xFE,0x00}, /* 'L' */
    {0xC6,0xEE,0xFE,0xFE,0xD6,0xC6,0xC6,0x00}, /* 'M' */
    {0xC6,0xE6,0xF6,0xDE,0xCE,0xC6,0xC6,0x00}, /* 'N' */
    {0x7C,0xC6,0xC6,0xC6,0xC6,0xC6,0x7C,0x00}, /* 'O' */
    {0xFC,0x66,0x66,0x7C,0x60,0x60,0xF0,0x00}, /* 'P' */
    {0x7C,0xC6,0xC6,0xC6,0xD6,0xDE,0x7C,0x06}, /* 'Q' */
    {0xFC,0x66,0x66,0x7C,0x6C,0x66,0xE6,0x00}, /* 'R' */
    {0x7C,0xC6,0x60,0x38,0x0C,0xC6,0x7C,0x00}, /* 'S' */
    {0x7E,0x5A,0x18,0x18,0x18,0x18,0x3C,0x00}, /* 'T' */
    {0xC6,0xC6,0xC6,0xC6,0xC6,0xC6,0x7C,0x00}, /* 'U' */
    {0xC6,0xC6,0xC6,0xC6,0xC6,0x6C,0x38,0x00}, /* 'V' */
    {0xC6,0xC6,0xC6,0xD6,0xFE,0xEE,0xC6,0x00}, /* 'W' */
    {0xC6,0xC6,0x6C,0x38,0x6C,0xC6,0xC6,0x00}, /* 'X' */
    {0x66,0x66,0x66,0x3C,0x18,0x18,0x3C,0x00}, /* 'Y' */
    {0xFE,0xC6,0x8C,0x18,0x32,0x66,0xFE,0x00}, /* 'Z' */
    {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00}, /* '[' */
    {0xC0,0x60,0x30,0x18,0x0C,0x06,0x02,0x00}, /* '\' */
    {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00}, /* ']' */
    {0x10,0x38,0x6C,0xC6,0x00,0x00,0x00,0x00}, /* '^' */
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF}, /* '_' */
    {0x30,0x18,0x0C,0x00,0x00,0x00,0x00,0x00}, /* '`' */
    {0x00,0x00,0x78,0x0C,0x7C,0xCC,0x76,0x00}, /* 'a' */
    {0xE0,0x60,0x7C,0x66,0x66,0x66,0xDC,0x00}, /* 'b' */
    {0x00,0x00,0x7C,0xC6,0xC0,0xC6,0x7C,0x00}, /* 'c' */
    {0x1C,0x0C,0x7C,0xCC,0xCC,0xCC,0x76,0x00}, /* 'd' */
    {0x00,0x00,0x7C,0xC6,0xFE,0xC0,0x7C,0x00}, /* 'e' */
    {0x38,0x6C,0x60,0xF8,0x60,0x60,0xF0,0x00}, /* 'f' */
    {0x00,0x00,0x76,0xCC,0xCC,0x7C,0x0C,0xF8}, /* 'g' */
    {0xE0,0x60,0x6C,0x76,0x66,0x66,0xE6,0x00}, /* 'h' */
    {0x18,0x00,0x38,0x18,0x18,0x18,0x3C,0x00}, /* 'i' */
    {0x06,0x00,0x0E,0x06,0x06,0x66,0x66,0x3C}, /* 'j' */
    {0xE0,0x60,0x66,0x6C,0x78,0x6C,0xE6,0x00}, /* 'k' */
    {0x38,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, /* 'l' */
    {0x00,0x00,0xEC,0xFE,0xD6,0xD6,0xC6,0x00}, /* 'm' */
    {0x00,0x00,0xDC,0x66,0x66,0x66,0x66,0x00}, /* 'n' */
    {0x00,0x00,0x7C,0xC6,0xC6,0xC6,0x7C,0x00}, /* 'o' */
    {0x00,0x00,0xDC,0x66,0x66,0x7C,0x60,0xF0}, /* 'p' */
    {0x00,0x00,0x76,0xCC,0xCC,0x7C,0x0C,0x1E}, /* 'q' */
    {0x00,0x00,0xDC,0x76,0x66,0x60,0xF0,0x00}, /* 'r' */
    {0x00,0x00,0x7C,0xC0,0x7C,0x06,0xFC,0x00}, /* 's' */
    {0x30,0x30,0x7C,0x30,0x30,0x36,0x1C,0x00}, /* 't' */
    {0x00,0x00,0xCC,0xCC,0xCC,0xCC,0x76,0x00}, /* 'u' */
    {0x00,0x00,0xC6,0xC6,0xC6,0x6C,0x38,0x00}, /* 'v' */
    {0x00,0x00,0xC6,0xD6,0xD6,0xFE,0x6C,0x00}, /* 'w' */
    {0x00,0x00,0xC6,0x6C,0x38,0x6C,0xC6,0x00}, /* 'x' */
    {0x00,0x00,0xC6,0xC6,0xC6,0x7E,0x06,0xFC}, /* 'y' */
    {0x00,0x00,0xFE,0x8C,0x18,0x32,0xFE,0x00}, /* 'z' */
    {0x0E,0x18,0x18,0x70,0x18,0x18,0x0E,0x00}, /* '{' */
    {0x18,0x18,0x18,0x00,0x18,0x18,0x18,0x00}, /* '|' */
    {0x70,0x18,0x18,0x0E,0x18,0x18,0x70,0x00}, /* '}' */
    {0x76,0xDC,0x00,0x00,0x00,0x00,0x00,0x00}  /* '~' 0x7E */
};

/* ---------------- Resolution Presets & State ---------------- */

#define MAX_RES_PRESETS 4
typedef struct {
    uint32_t w;
    uint32_t h;
    char     label[32];
} res_preset_t;

enum {
    MENU_ROW_PERF  = 0,
    MENU_ROW_RES   = 1,
    MENU_ROW_EXIT  = 2,
    MENU_ROW_CLOSE = 3,
    MENU_ROW_COUNT = 4
};

static uint32_t     g_disp_w = 1920u;
static uint32_t     g_disp_h = 1080u;
static res_preset_t g_presets[MAX_RES_PRESETS];
static uint32_t     g_preset_cnt = 1u;
static uint32_t     g_preset_idx = 0u;

static bool         g_menu_open    = false;
static bool         g_perf_enabled = false;
static int          g_menu_row     = 0;
static uint16_t     g_prev_btns    = 0u;
static uint16_t     g_closing_mask = 0u;
static bool         g_combo_latched = false;

static uint32_t     g_hud_serial   = 1u;
static uint32_t     g_menu_serial  = 1u;
static uint32_t     g_drawn_hud    = 0u;
static uint32_t     g_drawn_menu   = 0u;

static char         g_log_status[64] = "tmp/ps2cell.log";
static ps2cell_perf_stats_t g_perf;

/* Fast 15-frame rolling FPS & RSX draw sampler */
static uint64_t     g_tick_win_us  = 0ULL;
static uint32_t     g_tick_frames  = 0u;
static uint32_t     g_tick_draws   = 0u;
static uint64_t     g_tick_draw_us = 0ULL;
static uint32_t     g_live_fps_x10 = 0u;
static uint32_t     g_live_draws   = 0u;
static uint32_t     g_live_draw_ms_x10 = 0u;

static void add_preset(uint32_t w, uint32_t h, const char *tag) {
    if (g_preset_cnt >= MAX_RES_PRESETS) return;
    if (w > g_disp_w || h > g_disp_h) return;
    for (uint32_t i = 0; i < g_preset_cnt; ++i) {
        if (g_presets[i].w == w && g_presets[i].h == h) return;
    }
    g_presets[g_preset_cnt].w = w;
    g_presets[g_preset_cnt].h = h;
    snprintf(g_presets[g_preset_cnt].label, sizeof(g_presets[g_preset_cnt].label),
             "%ux%u (%s)", w, h, tag);
    g_preset_cnt++;
}

void ps2cell_overlay_set_display_size(uint32_t disp_w, uint32_t disp_h) {
    if (disp_w < 320u) disp_w = 1280u;
    if (disp_h < 240u) disp_h = 720u;
    g_disp_w = disp_w;
    g_disp_h = disp_h;
    g_preset_cnt = 0u;
    g_preset_idx = 0u;
    add_preset(1920u, 1080u, "1080p");
    add_preset(1280u,  720u, "720p");
    add_preset( 640u,  448u, "PS2");
    if (g_preset_cnt == 0u) {
        add_preset(disp_w, disp_h, "Native");
    }
    g_menu_serial++;
    g_hud_serial++;
}

void ps2cell_overlay_set_log_status(const char *status) {
    if (!status) return;
    snprintf(g_log_status, sizeof(g_log_status), "%s", status);
    g_menu_serial++;
}

void ps2cell_overlay_get_render_size(uint32_t *out_w, uint32_t *out_h) {
    if (g_preset_cnt == 0u) {
        ps2cell_overlay_set_display_size(g_disp_w, g_disp_h);
    }
    uint32_t idx = (g_preset_idx < g_preset_cnt) ? g_preset_idx : 0u;
    if (out_w) *out_w = g_presets[idx].w;
    if (out_h) *out_h = g_presets[idx].h;
}

const char *ps2cell_overlay_get_render_label(void) {
    if (g_preset_cnt == 0u) {
        ps2cell_overlay_set_display_size(g_disp_w, g_disp_h);
    }
    uint32_t idx = (g_preset_idx < g_preset_cnt) ? g_preset_idx : 0u;
    return g_presets[idx].label;
}

uint16_t ps2cell_overlay_handle_pad(uint16_t btns) {
    if (g_preset_cnt == 0u) {
        ps2cell_overlay_set_display_size(g_disp_w, g_disp_h);
    }
    uint16_t newly = (uint16_t)(btns & (uint16_t)(~g_prev_btns));
    g_prev_btns = btns;

    /* Clear closing suppression bits once those buttons are physically released */
    g_closing_mask &= btns;

    bool combo = ((btns & (PS2CELL_BTN_SELECT | PS2CELL_BTN_L2)) ==
                  (PS2CELL_BTN_SELECT | PS2CELL_BTN_L2));
    if (combo && !g_combo_latched) {
        g_combo_latched = true;
        g_menu_open = !g_menu_open;
        g_menu_serial++;
        if (!g_menu_open) {
            g_closing_mask |= (uint16_t)(btns & (PS2CELL_BTN_SELECT | PS2CELL_BTN_L2));
        }
        return (uint16_t)(PS2CELL_BTN_SELECT | PS2CELL_BTN_L2);
    } else if (!combo) {
        g_combo_latched = false;
    }

    if (!g_menu_open) {
        return g_closing_mask;
    }

    if (newly & PS2CELL_BTN_UP) {
        g_menu_row = (g_menu_row + MENU_ROW_COUNT - 1) % MENU_ROW_COUNT;
        g_menu_serial++;
    } else if (newly & PS2CELL_BTN_DOWN) {
        g_menu_row = (g_menu_row + 1) % MENU_ROW_COUNT;
        g_menu_serial++;
    }

    bool act_left  = (newly & PS2CELL_BTN_LEFT)  != 0u;
    bool act_right = (newly & PS2CELL_BTN_RIGHT) != 0u;
    bool act_cross = (newly & PS2CELL_BTN_CROSS) != 0u;
    if (newly & PS2CELL_BTN_CIRCLE) {
        g_menu_open = false;
        g_closing_mask |= PS2CELL_BTN_CIRCLE;
        g_menu_serial++;
    } else if (act_left || act_right || act_cross) {
        if (g_menu_row == MENU_ROW_PERF) {
            g_perf_enabled = !g_perf_enabled;
            g_menu_serial++;
            g_hud_serial++;
        } else if (g_menu_row == MENU_ROW_RES && g_preset_cnt > 1u) {
            if (act_left) {
                g_preset_idx = (g_preset_idx + g_preset_cnt - 1u) % g_preset_cnt;
            } else {
                g_preset_idx = (g_preset_idx + 1u) % g_preset_cnt;
            }
            ps2cell_log("ps2cell_overlay: render resolution -> %s\n",
                        g_presets[g_preset_idx].label);
            g_menu_serial++;
            g_hud_serial++;
        } else if (g_menu_row == MENU_ROW_EXIT && act_cross) {
            ps2cell_log("ps2cell_overlay: Exit to XMB requested\n");
            g_menu_open = false;
            g_closing_mask |= PS2CELL_BTN_CROSS;
            g_menu_serial++;
            ps2cell_request_exit();
        } else if (g_menu_row == MENU_ROW_CLOSE && act_cross) {
            g_menu_open = false;
            g_closing_mask |= PS2CELL_BTN_CROSS;
            g_menu_serial++;
        }
    }

    /* Suppress menu navigation buttons from reaching the guest game while menu is open */
    return (uint16_t)(PS2CELL_BTN_SELECT | PS2CELL_BTN_L2 |
                      PS2CELL_BTN_UP | PS2CELL_BTN_DOWN |
                      PS2CELL_BTN_LEFT | PS2CELL_BTN_RIGHT |
                      PS2CELL_BTN_CROSS | PS2CELL_BTN_CIRCLE);
}

bool ps2cell_overlay_menu_is_open(void)    { return g_menu_open; }
bool ps2cell_overlay_perf_is_enabled(void) { return g_perf_enabled; }
bool ps2cell_overlay_is_visible(void)      { return g_menu_open || g_perf_enabled; }

void ps2cell_overlay_tick_frame(uint32_t draws_this_frame, uint64_t draw_us_this_frame) {
    uint64_t now = ps2cell_time_us();
    if (g_tick_win_us == 0ULL) {
        g_tick_win_us = now;
        g_tick_frames = 0u;
        g_tick_draws  = 0u;
        g_tick_draw_us = 0ULL;
        return;
    }
    g_tick_frames++;
    g_tick_draws   += draws_this_frame;
    g_tick_draw_us += draw_us_this_frame;
    uint64_t dt = now - g_tick_win_us;
    if (dt >= 350000ULL && g_tick_frames > 0u) {
        g_live_fps_x10     = (uint32_t)(((uint64_t)g_tick_frames * 10000000ULL) / dt);
        g_live_draws       = g_tick_draws / g_tick_frames;
        g_live_draw_ms_x10 = (uint32_t)((g_tick_draw_us * 10ULL) / ((uint64_t)g_tick_frames * 1000ULL));
        g_tick_win_us  = now;
        g_tick_frames  = 0u;
        g_tick_draws   = 0u;
        g_tick_draw_us = 0ULL;
        if (g_perf_enabled) {
            g_hud_serial++;
        }
    }
}

void ps2cell_overlay_set_frame_stats(const ps2cell_perf_stats_t *stats) {
    if (!stats) return;
    g_perf = *stats;
    if (g_perf_enabled) {
        g_hud_serial++;
    }
}

/* ---------------- ARGB8888 Software Rasterizer (PS2 0x80 == 1.0 Alpha) ---------------- */
/* Note: gs_base.fcg scales sampled texture alpha by 255/128, so 0x80 is 100% opaque,
 * 0x64 is ~78% translucent panel background, and 0x00 is completely transparent. */
#define OSD_COL(a, r, g, b) ((((uint32_t)(a)) << 24) | (((uint32_t)(r)) << 16) | (((uint32_t)(g)) << 8) | ((uint32_t)(b)))

#define COL_BG      OSD_COL(0x66, 0x0C, 0x12, 0x20)
#define COL_HEADER  OSD_COL(0x78, 0x16, 0x28, 0x48)
#define COL_BORDER  OSD_COL(0x80, 0x4A, 0x88, 0xD8)
#define COL_SEL_BG  OSD_COL(0x74, 0x20, 0x4C, 0x84)
#define COL_WHITE   OSD_COL(0x80, 0xFF, 0xFF, 0xFF)
#define COL_CYAN    OSD_COL(0x80, 0x70, 0xE8, 0xFF)
#define COL_GREEN   OSD_COL(0x80, 0x64, 0xF0, 0x78)
#define COL_YELLOW  OSD_COL(0x80, 0xFF, 0xDC, 0x58)
#define COL_GRAY    OSD_COL(0x80, 0xA8, 0xB8, 0xCC)
#define COL_SHADOW  OSD_COL(0x70, 0x00, 0x00, 0x00)

static void osd_fill_rect(uint32_t *buf, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t col) {
    if (x >= PS2CELL_OSD_TEX_W || y >= PS2CELL_OSD_TEX_H) return;
    if (x + w > PS2CELL_OSD_TEX_W) w = PS2CELL_OSD_TEX_W - x;
    if (y + h > PS2CELL_OSD_TEX_H) h = PS2CELL_OSD_TEX_H - y;
    for (uint32_t row = 0; row < h; ++row) {
        uint32_t *p = buf + (y + row) * PS2CELL_OSD_TEX_W + x;
        for (uint32_t c = 0; c < w; ++c) p[c] = col;
    }
}

static void osd_draw_border(uint32_t *buf, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t col) {
    osd_fill_rect(buf, x, y, w, 2u, col);
    osd_fill_rect(buf, x, y + h - 2u, w, 2u, col);
    osd_fill_rect(buf, x, y, 2u, h, col);
    osd_fill_rect(buf, x + w - 2u, y, 2u, h, col);
}

static void osd_draw_char(uint32_t *buf, uint32_t x, uint32_t y, char ch, uint32_t col, uint32_t scale) {
    uint8_t idx = (uint8_t)ch;
    if (idx < 0x20u || idx > 0x7Eu) idx = (uint8_t)'?';
    const uint8_t *glyph = k_font8x8[idx - 0x20u];
    for (uint32_t r = 0; r < 8u; ++r) {
        uint8_t bits = glyph[r];
        if (!bits) continue;
        for (uint32_t c = 0; c < 8u; ++c) {
            if (!(bits & (0x80u >> c))) continue;
            uint32_t px = x + c * scale;
            uint32_t py = y + r * scale;
            for (uint32_t sy = 0; sy < scale; ++sy) {
                uint32_t yy = py + sy;
                if (yy >= PS2CELL_OSD_TEX_H) continue;
                uint32_t *row = buf + yy * PS2CELL_OSD_TEX_W;
                for (uint32_t sx = 0; sx < scale; ++sx) {
                    uint32_t xx = px + sx;
                    if (xx < PS2CELL_OSD_TEX_W) row[xx] = col;
                }
            }
        }
    }
}

static void osd_draw_text(uint32_t *buf, uint32_t x, uint32_t y, const char *s, uint32_t col, uint32_t scale) {
    if (!s) return;
    uint32_t adv = 8u * scale;
    for (; *s; ++s) {
        if (x + adv > PS2CELL_OSD_TEX_W) break;
        osd_draw_char(buf, x + 1u, y + 1u, *s, COL_SHADOW, scale);
        osd_draw_char(buf, x, y, *s, col, scale);
        x += adv;
    }
}

bool ps2cell_overlay_render_argb8(uint32_t *buf, uint32_t *out_hud_w, uint32_t *out_hud_h,
                                  uint32_t *out_menu_w, uint32_t *out_menu_h) {
    const uint32_t hud_w  = 432u;
    const uint32_t hud_h  = 72u;
    const uint32_t menu_w = 464u;
    const uint32_t menu_h = 172u;

    if (out_hud_w)  *out_hud_w  = g_perf_enabled ? hud_w  : 0u;
    if (out_hud_h)  *out_hud_h  = g_perf_enabled ? hud_h  : 0u;
    if (out_menu_w) *out_menu_w = g_menu_open    ? menu_w : 0u;
    if (out_menu_h) *out_menu_h = g_menu_open    ? menu_h : 0u;

    if (!buf) return false;
    bool redrawn = false;

    if (g_perf_enabled && g_drawn_hud != g_hud_serial) {
        osd_fill_rect(buf, 0u, 0u, PS2CELL_OSD_TEX_W, PS2CELL_OSD_HUD_H, 0u);
        osd_fill_rect(buf, 0u, 0u, hud_w, hud_h, COL_BG);
        osd_draw_border(buf, 0u, 0u, hud_w, hud_h, COL_BORDER);

        uint32_t fps = g_live_fps_x10 ? g_live_fps_x10 : g_perf.fps_x10;
        uint32_t draws = g_live_draws ? g_live_draws : g_perf.draws_per_frame;
        uint32_t draw_ms = g_live_draw_ms_x10 ? g_live_draw_ms_x10 : g_perf.draw_ms_x10;
        uint32_t rw = 0u, rh = 0u;
        ps2cell_overlay_get_render_size(&rw, &rh);

        char line1[64], line2[96], line3[80];
        snprintf(line1, sizeof(line1), "FPS: %2u.%u   RES: %ux%u",
                 fps / 10u, fps % 10u, rw, rh);
        snprintf(line2, sizeof(line2), "CPU:%u.%u DMAC:%u.%u SPU:%u.%u RSX:%u.%ums",
                 g_perf.cpu_ms_x10 / 10u, g_perf.cpu_ms_x10 % 10u,
                 g_perf.dmac_ms_x10 / 10u, g_perf.dmac_ms_x10 % 10u,
                 g_perf.spu_ms_x10 / 10u, g_perf.spu_ms_x10 % 10u,
                 draw_ms / 10u, draw_ms % 10u);
        snprintf(line3, sizeof(line3), "DRAWS:%4u/f  VERTS:%3uk/f  FLIP:%u.%ums",
                 draws, g_perf.verts_per_frame / 1000u,
                 g_perf.flip_ms_x10 / 10u, g_perf.flip_ms_x10 % 10u);

        uint32_t fps_col = (fps >= 550u) ? COL_GREEN : ((fps >= 280u) ? COL_YELLOW : COL_WHITE);
        osd_draw_text(buf, 10u, 8u,  line1, fps_col, 2u);
        osd_draw_text(buf, 10u, 32u, line2, COL_CYAN, 1u);
        osd_draw_text(buf, 10u, 48u, line3, COL_GRAY, 1u);

        g_drawn_hud = g_hud_serial;
        redrawn = true;
    }

    if (g_menu_open && g_drawn_menu != g_menu_serial) {
        uint32_t y0 = PS2CELL_OSD_MENU_Y;
        osd_fill_rect(buf, 0u, y0, PS2CELL_OSD_TEX_W, PS2CELL_OSD_MENU_H, 0u);
        osd_fill_rect(buf, 0u, y0, menu_w, menu_h, COL_BG);
        osd_fill_rect(buf, 2u, y0 + 2u, menu_w - 4u, 28u, COL_HEADER);
        osd_draw_border(buf, 0u, y0, menu_w, menu_h, COL_BORDER);

        osd_draw_text(buf, 14u, y0 + 8u, "libps2cell Overlay", COL_CYAN, 2u);

        const char *res_lbl = ps2cell_overlay_get_render_label();
        char row_text[MENU_ROW_COUNT][64];
        snprintf(row_text[0], sizeof(row_text[0]), "Perf Overlay : < %s >",
                 g_perf_enabled ? "ON " : "OFF");
        snprintf(row_text[1], sizeof(row_text[1]), "Resolution   : < %s >", res_lbl);
        snprintf(row_text[2], sizeof(row_text[2]), "Exit to XMB");
        snprintf(row_text[3], sizeof(row_text[3]), "Close Menu");

        for (int r = 0; r < MENU_ROW_COUNT; ++r) {
            uint32_t ry = y0 + 34u + (uint32_t)r * 24u;
            bool sel = (r == g_menu_row);
            if (sel) {
                osd_fill_rect(buf, 8u, ry - 2u, menu_w - 16u, 20u, COL_SEL_BG);
            }
            osd_draw_text(buf, 16u, ry, sel ? ">" : " ", COL_YELLOW, 2u);
            uint32_t rcol = (r == MENU_ROW_EXIT && sel) ? COL_YELLOW : (sel ? COL_WHITE : COL_GRAY);
            osd_draw_text(buf, 36u, ry + 4u, row_text[r], rcol, 1u);
        }

        char log_line[80];
        snprintf(log_line, sizeof(log_line), "Log: %.50s", g_log_status);
        osd_draw_text(buf, 14u, y0 + 134u, log_line, COL_GRAY, 1u);
        osd_draw_text(buf, 14u, y0 + 152u,
                      "D-Pad:Nav/Change  X:Select  O/SELECT+L2:Close", COL_CYAN, 1u);

        g_drawn_menu = g_menu_serial;
        redrawn = true;
    }

    return redrawn;
}
