#include "ps2cell/cdvd.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
#include "ps2cell/overlay.h"
#include "ps2cell/ps2cell.h"
#include "sce/eekernel.h"
#include "sce/libmtap.h"
#include "sce/libpad.h"
#include "sce/libscf.h"

#include <arpa/inet.h>
#include <io/pad.h>
#include <net/net.h>
#include <netinet/in.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mutex.h>
#include <sys/socket.h>
#include <sys/systime.h>
#include <sysmodule/sysmodule.h>
#include <sysutil/sysutil.h>
#include <unistd.h>

/* Cell PPU timebase is 79.8 MHz */
#define CELL_TB_HZ 79800000ULL

static volatile bool g_exit_requested = false;
static int           g_udp_fd = -1;
static struct sockaddr_in g_udp_dst;
static s32           g_log_fd = -1;
static sys_mutex_t   g_log_lock;
static bool          g_log_lock_inited = false;
static uint32_t      g_log_lines = 0u;
static bool          g_pad_press_set[4] = { false, false, false, false };
static padData       g_pad_cached[4];
static bool          g_pad_cached_valid[4] = { false, false, false, false };
static volatile uint32_t g_pad_sampled_seq = 0u;
static uint32_t      g_pad_last_polled_seq = 0u;

static void log_close_locked(void) {
    if (g_log_fd >= 0) {
        sysLv2FsFsync(g_log_fd);
        sysLv2FsClose(g_log_fd);
        g_log_fd = -1;
    }
}

static void sysutil_event_cb(u64 status, u64 param, void *usrdata) {
    (void)param;
    (void)usrdata;
    if (status == SYSUTIL_EXIT_GAME) {
        g_exit_requested = true;
        if (g_log_lock_inited) {
            sysMutexLock(g_log_lock, 0);
            if (g_log_fd >= 0) sysLv2FsFsync(g_log_fd);
            sysMutexUnlock(g_log_lock);
        }
    }
}

/* Mandatory CELL_TB_BUG workaround (proven in fzgx-ps3/ps3/os/prof.h):
 * On Cell PPU, mftb can momentarily observe low-word == 0 on wrap; retry until non-zero. */
uint64_t ps2cell_ticks(void) {
    uint64_t tb;
    do {
        __asm__ volatile("mftb %0" : "=r"(tb));
    } while ((uint32_t)tb == 0u);
    return tb;
}

uint64_t ps2cell_timebase_hz(void) {
    return CELL_TB_HZ;
}

uint64_t ps2cell_time_us(void) {
    /* Reciprocal multiply of 1e6 / 79.8e6: compiles to 1 mulhdu (~4 cyc) instead of 70-cyc divdu. */
    return (uint64_t)(((__uint128_t)ps2cell_ticks() * 231162164621011346ULL) >> 64);
}

static void udp_init(const char *host, uint16_t port) {
    if (!host || port == 0) {
        return;
    }
    sysModuleLoad(SYSMODULE_NET);
    if (netInitialize() != 0) {
        return;
    }
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        return;
    }
    memset(&g_udp_dst, 0, sizeof(g_udp_dst));
    /* Real-PS3 requirement (fzgx-ps3/docs/PSL1GHT-fixes.md #9):
     * sendto() fails with ENOENT on real PS3 hardware if sin_len == 0! */
    g_udp_dst.sin_len    = sizeof(g_udp_dst);
    g_udp_dst.sin_family = AF_INET;
    g_udp_dst.sin_port   = htons(port);
    g_udp_dst.sin_addr.s_addr = inet_addr(host);
    g_udp_fd = fd;
}

int ps2cell_init(const ps2cell_config_t *cfg) {
    g_exit_requested = false;
    if (!g_log_lock_inited) {
        sys_mutex_attr_t a;
        sysMutexAttrInitialize(a);
        if (sysMutexCreate(&g_log_lock, &a) == 0) {
            g_log_lock_inited = true;
        }
    }
    sysUtilRegisterCallback(SYSUTIL_EVENT_SLOT0, sysutil_event_cb, NULL);

    /* Direct thread-safe LV2 FS log (avoids non-thread-safe newlib stdio buffering &
     * ensures /dev_hdd0/tmp exists, is world-readable over FTP, and fsyncs to HDD!) */
    sysLv2FsMkdir("/dev_hdd0/tmp", 0777);
    s32 fd = -1;
    s32 rc = sysLv2FsOpen("/dev_hdd0/tmp/ps2cell.log",
                          SYS_O_WRONLY | SYS_O_CREAT | SYS_O_TRUNC,
                          &fd, 0666, NULL, 0);
    if (rc == 0 && fd >= 0) {
        g_log_fd = fd;
        sysLv2FsChmod("/dev_hdd0/tmp/ps2cell.log", 0666);
        ps2cell_overlay_set_log_status("/dev_hdd0/tmp/ps2cell.log (OK)");
    } else if (cfg && cfg->hdd_root && cfg->hdd_root[0]) {
        char alt[256];
        snprintf(alt, sizeof(alt), "%s/ps2cell.log", cfg->hdd_root);
        rc = sysLv2FsOpen(alt, SYS_O_WRONLY | SYS_O_CREAT | SYS_O_TRUNC,
                          &fd, 0666, NULL, 0);
        if (rc == 0 && fd >= 0) {
            g_log_fd = fd;
            sysLv2FsChmod(alt, 0666);
            ps2cell_overlay_set_log_status("USRDIR/ps2cell.log (OK)");
        } else {
            char err[64];
            snprintf(err, sizeof(err), "OPEN FAILED (rc=0x%x)", (unsigned)rc);
            ps2cell_overlay_set_log_status(err);
        }
    } else {
        char err[64];
        snprintf(err, sizeof(err), "/dev_hdd0/tmp FAILED (0x%x)", (unsigned)rc);
        ps2cell_overlay_set_log_status(err);
    }
    g_log_lines = 0u;
    if (cfg && cfg->udp_log_host && cfg->udp_log_port) {
        udp_init(cfg->udp_log_host, cfg->udp_log_port);
    }

    uint32_t arena = (cfg && cfg->ee_arena_bytes) ? cfg->ee_arena_bytes : PS2_EE_RAM_SIZE_DEFAULT;
    if (ps2cell_mem_init(arena) != 0) {
        ps2cell_log("ps2cell: failed to allocate EE arena (%u bytes)\n", arena);
        return -1;
    }
    ps2cell_iop_init();
    ioPadInit(4);
    memset(g_pad_press_set, 0, sizeof(g_pad_press_set));

    if (cfg && cfg->iso_path) {
        if (ps2cell_cdvd_mount_iso(cfg->iso_path) != 0) {
            ps2cell_log("ps2cell: ISO mount deferred/missing: '%s'\n", cfg->iso_path);
        }
    }
    ps2cell_log("ps2cell: initialized (mode=%d, ee_arena=%u MB)\n",
                cfg ? (int)cfg->mode : 0, arena / (1024u * 1024u));
    return 0;
}

extern void ps2cell_kernel_shutdown(void);

void ps2cell_shutdown(void) {
    ps2cell_kernel_shutdown();
    ioPadEnd();
    ps2cell_cdvd_unmount();
    ps2cell_iop_shutdown();
    ps2cell_mem_shutdown();
    if (g_log_lock_inited) {
        sysMutexLock(g_log_lock, 0);
        log_close_locked();
        sysMutexUnlock(g_log_lock);
    } else {
        log_close_locked();
    }
    if (g_udp_fd >= 0) {
        netClose(g_udp_fd);
        g_udp_fd = -1;
        netDeinitialize();
    }
    sysUtilUnregisterCallback(SYSUTIL_EVENT_SLOT0);
}

bool ps2cell_poll_system(void) {
    sysUtilCheckCallback();
    return !g_exit_requested;
}

void ps2cell_request_exit(void) {
    g_exit_requested = true;
    if (g_log_lock_inited) {
        sysMutexLock(g_log_lock, 0);
        if (g_log_fd >= 0) sysLv2FsFsync(g_log_fd);
        sysMutexUnlock(g_log_lock);
    }
}

void ps2cell_log(const char *fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n >= (int)sizeof(buf)) {
        n = (int)sizeof(buf) - 1;
    }
    if (g_log_lock_inited) sysMutexLock(g_log_lock, 0);
    fwrite(buf, 1, (size_t)n, stdout);
    fflush(stdout);
    if (g_log_fd >= 0) {
        u64 written = 0;
        sysLv2FsWrite(g_log_fd, buf, (u64)n, &written);
        g_log_lines++;
        if (g_log_lines <= 6u || (g_log_lines % 25u) == 0u) {
            sysLv2FsFsync(g_log_fd);
        }
    }
    if (g_udp_fd >= 0) {
        sendto(g_udp_fd, buf, (size_t)n, 0,
               (const struct sockaddr *)&g_udp_dst, sizeof(g_udp_dst));
    }
    if (g_log_lock_inited) sysMutexUnlock(g_log_lock);
}

/* ---------------- Tier 1 SCE System Primitives (PS3) ---------------- */

void FlushCache(int op) {
    (void)op;
    /* Cell PPU + SPE MFC are cache-coherent with XDR RAM; barrier suffices. */
    __asm__ volatile("lwsync" ::: "memory");
}

int scePadInit(int mode) { (void)mode; return 1; }
int scePadEnd(void) { return 1; }
int scePadPortOpen(int port, int slot, void *data) { (void)port;(void)slot;(void)data; return 1; }
int scePadPortClose(int port, int slot) { (void)port;(void)slot; return 1; }
int scePadGetSlotMax(int port) { (void)port; return 1; }
int scePadGetReqState(int port, int slot) { (void)port;(void)slot; return scePadReqStateComplete; }
int scePadInfoMode(int port, int slot, int term, int offs) {
    (void)port;(void)slot;(void)offs;
    if (term == InfoModeCurID || term == InfoModeCurExID) return 7; /* DualShock 2 */
    return 1;
}
int scePadSetMainMode(int port, int slot, int offs, int lock) { (void)port;(void)slot;(void)offs;(void)lock; return 1; }
int scePadInfoAct(int port, int slot, int actno, int term) { (void)port;(void)slot;(void)actno;(void)term; return 1; }
int scePadSetActAlign(int port, int slot, const unsigned char *data) { (void)port;(void)slot;(void)data; return 1; }
int scePadSetActDirect(int port, int slot, const unsigned char *data) {
    (void)slot;
    if (!data || port < 0 || port >= 4) return 0;
    padActParam act;
    memset(&act, 0, sizeof(act));
    act.small_motor = data[0] ? 1 : 0;
    act.large_motor = data[1];
    ioPadSetActDirect(port, &act);
    return 1;
}
int scePadInfoPressMode(int port, int slot) { (void)port;(void)slot; return 1; }
int scePadEnterPressMode(int port, int slot) {
    (void)slot;
    if (port >= 0 && port < 4) ioPadSetPressMode(port, 1);
    return 1;
}
int scePadExitPressMode(int port, int slot) { (void)port;(void)slot; return 1; }
int sceMtapPortOpen(int port) { (void)port; return 1; }
int sceMtapPortClose(int port) { (void)port; return 1; }

static bool ps2cell_ps3_refresh_pad(int port) {
    if (port < 0 || port >= 4) return false;
    padData pd;
    if (ioPadGetData(port, &pd) == 0 && pd.len > 0) {
        g_pad_cached[port] = pd;
        g_pad_cached_valid[port] = true;
    }
    return g_pad_cached_valid[port];
}

int scePadGetState(int port, int slot) {
    (void)slot;
    padInfo2 info;
    if (ioPadGetInfo2(&info) == 0 && port >= 0 && port < 4 && info.port_status[port]) {
        return scePadStateStable;
    }
    if (port >= 0 && port < 4) {
        g_pad_cached_valid[port] = false;
    }
    return scePadStateDiscon;
}

int scePadRead(int port, int slot, unsigned char *rdata) {
    (void)slot;
    if (!rdata || port < 0 || port >= 4) {
        return 0;
    }
    /* Mark port 0 as actively polled by the guest BEFORE checking pd.len == 0,
     * so ps2cell_ps3_poll_overlay_pad() never activates during idle stretches (such
     * as watching FMVs) and steals ioPadGetData packets from scePadRead! */
    if (port == 0) {
        g_pad_sampled_seq++;
    }
    if (!ps2cell_ps3_refresh_pad(port)) {
        return 0;
    }
    const padData *pd = &g_pad_cached[port];
    if (!g_pad_press_set[port]) {
        ioPadSetPortSetting(port, PAD_SETTINGS_PRESS_ON);
        ioPadSetPressMode(port, 1);
        g_pad_press_set[port] = true;
    }
    memset(rdata, 0, 32);
    rdata[0] = 0x00;
    rdata[1] = 0x79; /* DualShock 2 analog + pressure mode ID */
    uint16_t pressed = 0u;
    if (pd->BTN_SELECT)   pressed |= PS2CELL_BTN_SELECT;
    if (pd->BTN_L3)       pressed |= PS2CELL_BTN_L3;
    if (pd->BTN_R3)       pressed |= PS2CELL_BTN_R3;
    if (pd->BTN_START)    pressed |= PS2CELL_BTN_START;
    if (pd->BTN_UP)       pressed |= PS2CELL_BTN_UP;
    if (pd->BTN_RIGHT)    pressed |= PS2CELL_BTN_RIGHT;
    if (pd->BTN_DOWN)     pressed |= PS2CELL_BTN_DOWN;
    if (pd->BTN_LEFT)     pressed |= PS2CELL_BTN_LEFT;
    if (pd->BTN_L2)       pressed |= PS2CELL_BTN_L2;
    if (pd->BTN_R2)       pressed |= PS2CELL_BTN_R2;
    if (pd->BTN_L1)       pressed |= PS2CELL_BTN_L1;
    if (pd->BTN_R1)       pressed |= PS2CELL_BTN_R1;
    if (pd->BTN_TRIANGLE) pressed |= PS2CELL_BTN_TRIANGLE;
    if (pd->BTN_CIRCLE)   pressed |= PS2CELL_BTN_CIRCLE;
    if (pd->BTN_CROSS)    pressed |= PS2CELL_BTN_CROSS;
    if (pd->BTN_SQUARE)   pressed |= PS2CELL_BTN_SQUARE;

    uint16_t suppress = 0u;
    if (port == 0) {
        suppress = ps2cell_overlay_handle_pad(pressed);
    }
    /* Active-low PS2 button bitmask synthesized from DualShock 3 (minus overlay-consumed keys) */
    uint16_t guest_pressed = (uint16_t)(pressed & (uint16_t)(~suppress));
    uint16_t btns = (uint16_t)(~guest_pressed);
    rdata[2] = (uint8_t)(btns & 0xFFu);
    rdata[3] = (uint8_t)(btns >> 8);
    rdata[4] = (uint8_t)pd->ANA_R_H;
    rdata[5] = (uint8_t)pd->ANA_R_V;
    rdata[6] = (uint8_t)pd->ANA_L_H;
    rdata[7] = (uint8_t)pd->ANA_L_V;
    /* DualShock 2 analog pressure bytes (8..19), zeroed for overlay-suppressed buttons */
    rdata[8]  = (guest_pressed & PS2CELL_BTN_RIGHT)    ? (pd->PRE_RIGHT    ? (uint8_t)pd->PRE_RIGHT    : 0xFFu) : 0x00u;
    rdata[9]  = (guest_pressed & PS2CELL_BTN_LEFT)     ? (pd->PRE_LEFT     ? (uint8_t)pd->PRE_LEFT     : 0xFFu) : 0x00u;
    rdata[10] = (guest_pressed & PS2CELL_BTN_UP)       ? (pd->PRE_UP       ? (uint8_t)pd->PRE_UP       : 0xFFu) : 0x00u;
    rdata[11] = (guest_pressed & PS2CELL_BTN_DOWN)     ? (pd->PRE_DOWN     ? (uint8_t)pd->PRE_DOWN     : 0xFFu) : 0x00u;
    rdata[12] = (guest_pressed & PS2CELL_BTN_TRIANGLE) ? (pd->PRE_TRIANGLE ? (uint8_t)pd->PRE_TRIANGLE : 0xFFu) : 0x00u;
    rdata[13] = (guest_pressed & PS2CELL_BTN_CIRCLE)   ? (pd->PRE_CIRCLE   ? (uint8_t)pd->PRE_CIRCLE   : 0xFFu) : 0x00u;
    rdata[14] = (guest_pressed & PS2CELL_BTN_CROSS)    ? (pd->PRE_CROSS    ? (uint8_t)pd->PRE_CROSS    : 0xFFu) : 0x00u;
    rdata[15] = (guest_pressed & PS2CELL_BTN_SQUARE)   ? (pd->PRE_SQUARE   ? (uint8_t)pd->PRE_SQUARE   : 0xFFu) : 0x00u;
    rdata[16] = (guest_pressed & PS2CELL_BTN_L1)       ? (pd->PRE_L1       ? (uint8_t)pd->PRE_L1       : 0xFFu) : 0x00u;
    rdata[17] = (guest_pressed & PS2CELL_BTN_R1)       ? (pd->PRE_R1       ? (uint8_t)pd->PRE_R1       : 0xFFu) : 0x00u;
    rdata[18] = (guest_pressed & PS2CELL_BTN_L2)       ? (pd->PRE_L2       ? (uint8_t)pd->PRE_L2       : 0xFFu) : 0x00u;
    rdata[19] = (guest_pressed & PS2CELL_BTN_R2)       ? (pd->PRE_R2       ? (uint8_t)pd->PRE_R2       : 0xFFu) : 0x00u;
    return 32;
}

/* Fallback pad sampler called at frame flip ONLY when the guest has not polled libpad
 * for >= 4 consecutive frames (e.g. early boot / unpolled screens). Refreshes the shared
 * non-destructive g_pad_cached[0] so scePadRead never misses a button press even on transition! */
void ps2cell_ps3_poll_overlay_pad(void) {
    static uint32_t s_idle_frames = 0u;
    uint32_t cur_seq = g_pad_sampled_seq;
    if (cur_seq != g_pad_last_polled_seq) {
        g_pad_last_polled_seq = cur_seq;
        s_idle_frames = 0u;
        return;
    }
    if (++s_idle_frames < 4u) {
        return;
    }
    if (!ps2cell_ps3_refresh_pad(0)) {
        return;
    }
    const padData *pd = &g_pad_cached[0];
    uint16_t pressed = 0u;
    if (pd->BTN_SELECT)   pressed |= PS2CELL_BTN_SELECT;
    if (pd->BTN_UP)       pressed |= PS2CELL_BTN_UP;
    if (pd->BTN_RIGHT)    pressed |= PS2CELL_BTN_RIGHT;
    if (pd->BTN_DOWN)     pressed |= PS2CELL_BTN_DOWN;
    if (pd->BTN_LEFT)     pressed |= PS2CELL_BTN_LEFT;
    if (pd->BTN_L2)       pressed |= PS2CELL_BTN_L2;
    if (pd->BTN_CIRCLE)   pressed |= PS2CELL_BTN_CIRCLE;
    if (pd->BTN_CROSS)    pressed |= PS2CELL_BTN_CROSS;
    ps2cell_overlay_handle_pad(pressed);
}

int sceMtapInit(void) {
    return 1;
}

int sceMtapGetConnection(int port) {
    (void)port;
    return 0; /* PS3 provides 4 native controller ports without PS2 multitap friction */
}

int sceScfGetLanguage(void) {
    s32 lang = SYSUTIL_LANG_ENGLISH_US;
    if (sysUtilGetSystemParamInt(SYSUTIL_SYSTEMPARAM_ID_LANG, &lang) != 0) {
        return SCE_ENGLISH_LANGUAGE;
    }
    switch (lang) {
        case SYSUTIL_LANG_JAPANESE:   return SCE_JAPANESE_LANGUAGE;
        case SYSUTIL_LANG_FRENCH:     return SCE_FRENCH_LANGUAGE;
        case SYSUTIL_LANG_SPANISH:    return SCE_SPANISH_LANGUAGE;
        case SYSUTIL_LANG_GERMAN:     return SCE_GERMAN_LANGUAGE;
        case SYSUTIL_LANG_ITALIAN:    return SCE_ITALIAN_LANGUAGE;
        case SYSUTIL_LANG_DUTCH:      return SCE_DUTCH_LANGUAGE;
        case SYSUTIL_LANG_PORTUGUESE_PT:
        case SYSUTIL_LANG_PORTUGUESE_BR: return SCE_PORTUGUESE_LANGUAGE;
        default:                      return SCE_ENGLISH_LANGUAGE;
    }
}

int sceScfGetAspect(void) {
    return SCE_ASPECT_169;
}

int sceScfGetTimeZone(void) {
    s32 tz = 0;
    sysUtilGetSystemParamInt(SYSUTIL_SYSTEMPARAM_ID_TIMEZONE, &tz);
    return (int)tz;
}
