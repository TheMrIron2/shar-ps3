#include "ps2cell/cdvd.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "sce/eekernel.h"
#include "sce/libmtap.h"
#include "sce/libpad.h"
#include "sce/libscf.h"

#include <stdarg.h>
#include <stdio.h>
#include <time.h>

static bool g_running = true;

int ps2cell_init(const ps2cell_config_t *cfg) {
    uint32_t arena = (cfg && cfg->ee_arena_bytes) ? cfg->ee_arena_bytes : PS2_EE_RAM_SIZE_DEFAULT;
    if (ps2cell_mem_init(arena) != 0) {
        return -1;
    }
    ps2cell_iop_init();
    if (cfg && cfg->iso_path) {
        if (ps2cell_cdvd_mount_iso(cfg->iso_path) != 0) {
            ps2cell_log("ps2cell: warning: failed to mount ISO '%s'\n", cfg->iso_path);
        }
    }
    g_running = true;
    return 0;
}

extern void ps2cell_kernel_shutdown(void);

void ps2cell_shutdown(void) {
    ps2cell_kernel_shutdown();
    ps2cell_cdvd_unmount();
    ps2cell_iop_shutdown();
    ps2cell_mem_shutdown();
    g_running = false;
}

bool ps2cell_poll_system(void) {
    return g_running;
}

void ps2cell_request_exit(void) {
    g_running = false;
}

uint64_t ps2cell_ticks(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

uint64_t ps2cell_timebase_hz(void) {
    return 1000000000ULL;
}

uint64_t ps2cell_time_us(void) {
    return ps2cell_ticks() / 1000ULL;
}

void ps2cell_log(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stdout, fmt, ap);
    va_end(ap);
    fflush(stdout);
}

/* Host stubs for Tier 1 SCE system calls */
void FlushCache(int op) { (void)op; }
int  scePadInit(int mode) { (void)mode; return 1; }
int  scePadEnd(void) { return 1; }
int  scePadPortOpen(int port, int slot, void *data) { (void)port;(void)slot;(void)data; return 1; }
int  scePadPortClose(int port, int slot) { (void)port;(void)slot; return 1; }
int  scePadGetState(int port, int slot) { (void)port;(void)slot; return scePadStateStable; }
int  scePadGetSlotMax(int port) { (void)port; return 1; }
int  scePadGetReqState(int port, int slot) { (void)port;(void)slot; return scePadReqStateComplete; }
int  scePadRead(int port, int slot, unsigned char *rdata) { (void)port;(void)slot;(void)rdata; return 0; }
int  scePadInfoMode(int port, int slot, int term, int offs) { (void)port;(void)slot;(void)term;(void)offs; return 7; }
int  scePadSetMainMode(int port, int slot, int offs, int lock) { (void)port;(void)slot;(void)offs;(void)lock; return 1; }
int  scePadInfoAct(int port, int slot, int actno, int term) { (void)port;(void)slot;(void)actno;(void)term; return 1; }
int  scePadSetActAlign(int port, int slot, const unsigned char *data) { (void)port;(void)slot;(void)data; return 1; }
int  scePadSetActDirect(int port, int slot, const unsigned char *data) { (void)port;(void)slot;(void)data; return 1; }
int  scePadInfoPressMode(int port, int slot) { (void)port;(void)slot; return 1; }
int  scePadEnterPressMode(int port, int slot) { (void)port;(void)slot; return 1; }
int  scePadExitPressMode(int port, int slot) { (void)port;(void)slot; return 1; }
int  sceMtapInit(void) { return 1; }
int  sceMtapPortOpen(int port) { (void)port; return 1; }
int  sceMtapPortClose(int port) { (void)port; return 1; }
int  sceMtapGetConnection(int port) { (void)port; return 0; }
int  sceScfGetLanguage(void) { return SCE_ENGLISH_LANGUAGE; }
int  sceScfGetAspect(void) { return SCE_ASPECT_169; }
int  sceScfGetTimeZone(void) { return 0; }
