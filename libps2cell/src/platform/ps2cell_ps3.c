#include "ps2cell/cdvd.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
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
static FILE         *g_log_file = NULL;
static bool          g_pad_press_set[4] = { false, false, false, false };

static void sysutil_event_cb(u64 status, u64 param, void *usrdata) {
    (void)param;
    (void)usrdata;
    if (status == SYSUTIL_EXIT_GAME) {
        g_exit_requested = true;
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
    sysUtilRegisterCallback(SYSUTIL_EVENT_SLOT0, sysutil_event_cb, NULL);

    g_log_file = fopen("/dev_hdd0/tmp/ps2cell.log", "w");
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
    if (g_log_file) {
        fclose(g_log_file);
        g_log_file = NULL;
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
    fwrite(buf, 1, (size_t)n, stdout);
    fflush(stdout);
    if (g_log_file) {
        fwrite(buf, 1, (size_t)n, g_log_file);
        fflush(g_log_file);
    }
    if (g_udp_fd >= 0) {
        sendto(g_udp_fd, buf, (size_t)n, 0,
               (const struct sockaddr *)&g_udp_dst, sizeof(g_udp_dst));
    }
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

int scePadGetState(int port, int slot) {
    (void)slot;
    padInfo2 info;
    if (ioPadGetInfo2(&info) == 0 && port >= 0 && port < 4 && info.port_status[port]) {
        return scePadStateStable;
    }
    return scePadStateDiscon;
}

int scePadRead(int port, int slot, unsigned char *rdata) {
    (void)slot;
    if (!rdata || port < 0 || port >= 4) {
        return 0;
    }
    padData pd;
    if (ioPadGetData(port, &pd) != 0 || pd.len == 0) {
        return 0;
    }
    if (!g_pad_press_set[port]) {
        ioPadSetPortSetting(port, PAD_SETTINGS_PRESS_ON);
        ioPadSetPressMode(port, 1);
        g_pad_press_set[port] = true;
    }
    memset(rdata, 0, 32);
    rdata[0] = 0x00;
    rdata[1] = 0x79; /* DualShock 2 analog + pressure mode ID */
    /* Active-low PS2 button bitmask synthesized from DualShock 3 */
    uint16_t btns = 0xFFFFu;
    if (pd.BTN_SELECT)   btns &= ~(1u << 0);
    if (pd.BTN_L3)       btns &= ~(1u << 1);
    if (pd.BTN_R3)       btns &= ~(1u << 2);
    if (pd.BTN_START)    btns &= ~(1u << 3);
    if (pd.BTN_UP)       btns &= ~(1u << 4);
    if (pd.BTN_RIGHT)    btns &= ~(1u << 5);
    if (pd.BTN_DOWN)     btns &= ~(1u << 6);
    if (pd.BTN_LEFT)     btns &= ~(1u << 7);
    if (pd.BTN_L2)       btns &= ~(1u << 8);
    if (pd.BTN_R2)       btns &= ~(1u << 9);
    if (pd.BTN_L1)       btns &= ~(1u << 10);
    if (pd.BTN_R1)       btns &= ~(1u << 11);
    if (pd.BTN_TRIANGLE) btns &= ~(1u << 12);
    if (pd.BTN_CIRCLE)   btns &= ~(1u << 13);
    if (pd.BTN_CROSS)    btns &= ~(1u << 14);
    if (pd.BTN_SQUARE)   btns &= ~(1u << 15);
    rdata[2] = (uint8_t)(btns & 0xFFu);
    rdata[3] = (uint8_t)(btns >> 8);
    rdata[4] = (uint8_t)pd.ANA_R_H;
    rdata[5] = (uint8_t)pd.ANA_R_V;
    rdata[6] = (uint8_t)pd.ANA_L_H;
    rdata[7] = (uint8_t)pd.ANA_L_V;
    /* DualShock 2 analog pressure bytes (8..19), with digital fallback for non-pressure pads */
    rdata[8]  = pd.PRE_RIGHT    ? (uint8_t)pd.PRE_RIGHT    : (pd.BTN_RIGHT    ? 0xFFu : 0x00u);
    rdata[9]  = pd.PRE_LEFT     ? (uint8_t)pd.PRE_LEFT     : (pd.BTN_LEFT     ? 0xFFu : 0x00u);
    rdata[10] = pd.PRE_UP       ? (uint8_t)pd.PRE_UP       : (pd.BTN_UP       ? 0xFFu : 0x00u);
    rdata[11] = pd.PRE_DOWN     ? (uint8_t)pd.PRE_DOWN     : (pd.BTN_DOWN     ? 0xFFu : 0x00u);
    rdata[12] = pd.PRE_TRIANGLE ? (uint8_t)pd.PRE_TRIANGLE : (pd.BTN_TRIANGLE ? 0xFFu : 0x00u);
    rdata[13] = pd.PRE_CIRCLE   ? (uint8_t)pd.PRE_CIRCLE   : (pd.BTN_CIRCLE   ? 0xFFu : 0x00u);
    rdata[14] = pd.PRE_CROSS    ? (uint8_t)pd.PRE_CROSS    : (pd.BTN_CROSS    ? 0xFFu : 0x00u);
    rdata[15] = pd.PRE_SQUARE   ? (uint8_t)pd.PRE_SQUARE   : (pd.BTN_SQUARE   ? 0xFFu : 0x00u);
    rdata[16] = pd.PRE_L1       ? (uint8_t)pd.PRE_L1       : (pd.BTN_L1       ? 0xFFu : 0x00u);
    rdata[17] = pd.PRE_R1       ? (uint8_t)pd.PRE_R1       : (pd.BTN_R1       ? 0xFFu : 0x00u);
    rdata[18] = pd.PRE_L2       ? (uint8_t)pd.PRE_L2       : (pd.BTN_L2       ? 0xFFu : 0x00u);
    rdata[19] = pd.PRE_R2       ? (uint8_t)pd.PRE_R2       : (pd.BTN_R2       ? 0xFFu : 0x00u);
    return 32;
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
