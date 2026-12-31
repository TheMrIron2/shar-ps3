/* libps2cell EE Kernel: Threads, Semaphores, Interrupts, Alarms & Hardware Timers (T0..T3).
 * Compiles cleanly for BOTH Host Linux/PPC64 QEMU (pthreads) and PS3 GameOS (PSL1GHT lv2). */

#include "ps2cell/ps2cell.h"
#include "sce/eekernel.h"
#include "sce/eeregs.h"
#include "sce/libdev.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#if defined(PS2CELL_PS3)
#include <ppu-lv2.h>
#include <sys/cond.h>
#include <sys/mutex.h>
#include <sys/thread.h>

typedef sys_mutex_t    os_mutex_t;
typedef sys_cond_t     os_cond_t;
typedef sys_ppu_thread_t os_thread_t;

static inline void os_mutex_init(os_mutex_t *m) {
    sys_mutex_attr_t a;
    sysMutexAttrInitialize(a);
    a.attr_recursive = SYS_MUTEX_ATTR_RECURSIVE;
    sysMutexCreate(m, &a);
}
static inline void os_mutex_destroy(os_mutex_t *m) { sysMutexDestroy(*m); }
static inline void os_mutex_lock(os_mutex_t *m)    { sysMutexLock(*m, 0); }
static inline void os_mutex_unlock(os_mutex_t *m)  { sysMutexUnlock(*m); }

static inline void os_cond_init(os_cond_t *c, os_mutex_t *m) {
    sys_cond_attr_t a;
    sysCondAttrInitialize(a);
    sysCondCreate(c, *m, &a);
}
static inline void os_cond_destroy(os_cond_t *c) { sysCondDestroy(*c); }
static inline void os_cond_wait(os_cond_t *c, os_mutex_t *m) {
    (void)m;
    sysCondWait(*c, 0);
}
static inline void os_cond_signal(os_cond_t *c)    { sysCondSignal(*c); }
static inline void os_cond_broadcast(os_cond_t *c) { sysCondBroadcast(*c); }
static inline void os_yield(void)                  { sysThreadYield(); }
#else
#include <pthread.h>
#include <sched.h>

typedef pthread_mutex_t os_mutex_t;
typedef pthread_cond_t  os_cond_t;
typedef pthread_t       os_thread_t;

static inline void os_mutex_init(os_mutex_t *m) {
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(m, &a);
    pthread_mutexattr_destroy(&a);
}
static inline void os_mutex_destroy(os_mutex_t *m) { pthread_mutex_destroy(m); }
static inline void os_mutex_lock(os_mutex_t *m)    { pthread_mutex_lock(m); }
static inline void os_mutex_unlock(os_mutex_t *m)  { pthread_mutex_unlock(m); }

static inline void os_cond_init(os_cond_t *c, os_mutex_t *m) {
    (void)m;
    pthread_cond_init(c, NULL);
}
static inline void os_cond_destroy(os_cond_t *c)             { pthread_cond_destroy(c); }
static inline void os_cond_wait(os_cond_t *c, os_mutex_t *m) { pthread_cond_wait(c, m); }
static inline void os_cond_signal(os_cond_t *c)              { pthread_cond_signal(c); }
static inline void os_cond_broadcast(os_cond_t *c)           { pthread_cond_broadcast(c); }
static inline void os_yield(void)                            { sched_yield(); }
#endif

/* Exported DMAC shadow registers & dummy MIPS _gp symbol */
ps2cell_dmac_regs_t g_ps2cell_dmac_regs[10];
void *_gp = NULL;

/* ---------------- Internal Kernel State ---------------- */

#define MAX_EE_THREADS  64
#define MAX_EE_SEMAS    128
#define MAX_EE_INTC     16
#define MAX_EE_DMAC     10
#define MAX_EE_HANDLERS 8
#define MAX_EE_ALARMS   32

typedef struct {
    int            used;
    int            tid;
    int            status;
    int            priority;
    int            wakeup_count;
    int            suspend_count;
    int            wait_sid;
    void         (*entry)(void *);
    void          *arg;
    os_thread_t    native_thr;
    int            started;
    os_mutex_t     lock;
    os_cond_t      wake_cv;
} ee_thread_t;

#define EE_SEMA_SLOW_BIT 0x80000000u

typedef struct {
    int               used;
    int               sid;
    volatile uint32_t fast_word; /* bit 31 = SLOW_BIT (waiters/slow-path), bits [30:0] = count */
    int               max_count;
    int               waiters;
    uint32_t          next_ticket;
    uint32_t          grant_ticket;
    os_mutex_t        lock;
    os_cond_t         cv;
} ee_sema_t;

typedef struct {
    int  used;
    int  is_v2;
    int (*fn1)(int);
    int (*fn2)(int, void *, void *);
    void *arg;
} ee_handler_t;

typedef struct {
    volatile uint32_t seq;
    uint32_t mode;
    uint32_t comp;
    uint64_t start_us;
    uint64_t start_tb;
    uint32_t base_count;
    uint64_t last_fire_us;
} ee_timer_t;

typedef struct {
    int      used;
    int      aid;
    uint16_t raw_ticks;
    uint64_t fire_us;
    void   (*cb)(int, uint16_t, void *);
    void    *arg;
} ee_alarm_t;

static os_mutex_t   g_kern_lock;
static os_mutex_t   g_timer_lock;
static os_mutex_t   g_isr_lock;
static os_mutex_t   g_ee_cpu_lock;
volatile uint32_t g_ps2cell_ee_cpu_waiters = 0u;
#define g_ee_cpu_waiters g_ps2cell_ee_cpu_waiters
static volatile int      g_ee_cpu_owner   = 0;
static __thread int tls_ee_cpu_held = 0;
static __thread int tls_ee_saved_intr = 1;
static __thread int tls_in_isr = 0;
static int          g_kern_inited = 0;
static volatile int g_intr_enabled = 1;
static ee_thread_t  g_threads[MAX_EE_THREADS];
static ee_sema_t    g_semas[MAX_EE_SEMAS];
static ee_handler_t g_intc[MAX_EE_INTC][MAX_EE_HANDLERS];
static int          g_intc_enabled[MAX_EE_INTC];
static ee_handler_t g_dmac[MAX_EE_DMAC][MAX_EE_HANDLERS];
static int          g_dmac_enabled[MAX_EE_DMAC];
static ee_timer_t   g_timers[4];
static ee_alarm_t   g_alarms[MAX_EE_ALARMS];

static __thread int tls_ee_tid = 1; /* Main thread is always EE TID 1 */

static volatile int g_tick_thread_run = 0;
static os_thread_t  g_tick_thread;

/* Diagnostic telemetry updated by recomp_runtime.c / recomp_mmio.c */
volatile uint64_t g_ps2cell_last_flip_us = 0ULL;
volatile uint64_t g_ps2cell_last_poll_us = 0ULL;
volatile uint32_t g_ps2cell_tid1_pc  = 0u;
volatile uint32_t g_ps2cell_tid1_ra  = 0u;
volatile uint32_t g_ps2cell_tid1_sys = 0u;
volatile uint32_t g_ps2cell_last_rpc_sid = 0u;
volatile uint32_t g_ps2cell_last_rpc_fno = 0u;

/* PS2 EE Bus Clock = 147.456 MHz; prescaler divisors from T_MODE[1:0]: 1, 16, 256, HBlank(9370) */
static uint32_t timer_ticks_per_ms(uint32_t mode) {
    switch (mode & 3u) {
        case 0: return 147456u; /* BUSCLK / 1 */
        case 1: return 9216u;   /* BUSCLK / 16 (standard 1 ms = 9216 ticks!) */
        case 2: return 576u;    /* BUSCLK / 256 */
        default: return 16u;    /* HBlank (~15.734 kHz) */
    }
}

static void dispatch_intc(int cause) {
    if (cause < 0 || cause >= MAX_EE_INTC || !g_intc_enabled[cause]) {
        return;
    }
    ee_handler_t snap[MAX_EE_HANDLERS];
    int n = 0;
    for (int i = 0; i < MAX_EE_HANDLERS; ++i) {
        if (g_intc[cause][i].used) {
            snap[n++] = g_intc[cause][i];
        }
    }
    for (int i = 0; i < n; ++i) {
        if (snap[i].is_v2 && snap[i].fn2) {
            snap[i].fn2(cause, snap[i].arg, NULL);
        } else if (!snap[i].is_v2 && snap[i].fn1) {
            snap[i].fn1(cause);
        }
    }
}

void ps2cell_intc_raise(int cause) {
    if (!g_kern_inited) return;
    dispatch_intc(cause);
}

void ps2cell_dmac_raise(int ch) {
    if (!g_kern_inited || ch < 0 || ch >= MAX_EE_DMAC || !g_dmac_enabled[ch]) {
        return;
    }
    for (int i = 0; i < MAX_EE_HANDLERS; ++i) {
        ee_handler_t h;
        os_mutex_lock(&g_kern_lock);
        h = g_dmac[ch][i];
        os_mutex_unlock(&g_kern_lock);
        if (!h.used) continue;
        if (h.is_v2 && h.fn2) {
            h.fn2(ch, h.arg, NULL);
        } else if (!h.is_v2 && h.fn1) {
            h.fn1(ch);
        }
    }
}

#if defined(PS2CELL_PS3)
static void timer_pump_entry(void *arg)
#else
static void *timer_pump_entry(void *arg)
#endif
{
    (void)arg;
    while (g_tick_thread_run) {
        usleep(250); /* 0.25 ms resolution for EE Timer ISRs & Alarms */
        uint64_t now = ps2cell_time_us();

        /* Service Hardware Timers T0..T3 compare interrupts.
         * Hold g_timer_lock across start_us reset + ISR dispatch so T_COUNT never
         * wraps out-of-phase with a guest 1 ms ISR counter (guaranteeing strictly
         * monotonic sub-millisecond timestamps in PS2 timer-wrap read loops!). */
        for (int t = 0; t < 4; ++t) {
            uint32_t mode = g_timers[t].mode;
            uint32_t comp = g_timers[t].comp;
            if ((mode & T_MODE_CUE_M) && (mode & T_MODE_CMPE_M) && comp > 0) {
                uint32_t tpm = timer_ticks_per_ms(mode);
                uint64_t period_us = ((uint64_t)comp * 1000ULL) / (uint64_t)tpm;
                if (period_us < 250ULL) period_us = 250ULL;
                while (now >= g_timers[t].last_fire_us + period_us) {
                    /* Never wrap T_COUNT to 0 without firing the compare ISR (DI active):
                     * leave T_COUNT clamped at comp-1 so PS2_Microseconds() never jumps backwards! */
                    if (!g_intr_enabled) break;
                    /* Strict lock hierarchy: g_ee_cpu_lock -> g_isr_lock -> g_timers[t].seq!
                     * Acquire g_isr_lock BEFORE marking seq odd so another thread holding
                     * g_isr_lock (e.g. INTC_VIF1 on SMT1) can NEVER deadlock on seq & 1! */
                    os_mutex_lock(&g_isr_lock);
                    g_timers[t].seq++;
                    __sync_synchronize();
                    g_timers[t].last_fire_us += period_us;
                    g_timers[t].base_count = 0u;
                    g_timers[t].start_us = g_timers[t].last_fire_us;
                    g_timers[t].start_tb = ps2cell_ticks();
                    g_timers[t].mode |= T_MODE_EQUF_M;
                    dispatch_intc(INTC_TIM0 + t);
                    __sync_synchronize();
                    g_timers[t].seq++;
                    os_mutex_unlock(&g_isr_lock);
                }
            }
        }

        /* Service pending Alarms (lock-free fast skip on empty slots!) */
        for (int a = 0; a < MAX_EE_ALARMS; ++a) {
            if (!g_alarms[a].used || now < g_alarms[a].fire_us) continue;
            void (*cb)(int, uint16_t, void *) = NULL;
            void *cb_arg = NULL;
            int aid = 0;
            uint16_t raw = 0;

            os_mutex_lock(&g_kern_lock);
            if (g_alarms[a].used && now >= g_alarms[a].fire_us) {
                cb = g_alarms[a].cb;
                cb_arg = g_alarms[a].arg;
                aid = g_alarms[a].aid;
                raw = g_alarms[a].raw_ticks;
                g_alarms[a].used = 0;
            }
            os_mutex_unlock(&g_kern_lock);

            if (cb) {
                cb(aid, raw, cb_arg);
            }
        }

        /* Watchdog: if main thread stops flipping frames for >= 3s, dump thread wait states */
        {
            static uint64_t last_wd_us = 0ULL;
            uint64_t lf = g_ps2cell_last_flip_us;
            if (lf != 0ULL && now > lf && (now - lf) >= 3000000ULL &&
                (last_wd_us == 0ULL || (now - last_wd_us) >= 3000000ULL)) {
                last_wd_us = now;
                ps2cell_log("  [WATCHDOG] no-flip=%llu ms tid1(pc=0x%08x ra=0x%08x sys=0x%02x rpc=0x%08x/%u) ee_own=%d intr=%d wait_sid=[%d,%d,%d,%d,%d,%d,%d]\n",
                            (unsigned long long)((now - lf) / 1000ULL),
                            (unsigned)g_ps2cell_tid1_pc, (unsigned)g_ps2cell_tid1_ra,
                            (unsigned)g_ps2cell_tid1_sys,
                            (unsigned)g_ps2cell_last_rpc_sid, (unsigned)g_ps2cell_last_rpc_fno,
                            g_ee_cpu_owner, g_intr_enabled,
                            g_threads[1].wait_sid, g_threads[2].wait_sid, g_threads[3].wait_sid,
                            g_threads[4].wait_sid, g_threads[5].wait_sid, g_threads[6].wait_sid,
                            g_threads[7].wait_sid);
            }
        }
    }
#if defined(PS2CELL_PS3)
    sysThreadExit(0);
#else
    return NULL;
#endif
}

static void ensure_kernel_init(void) {
    if (g_kern_inited) {
        return;
    }
    g_kern_inited = 1;
    os_mutex_init(&g_kern_lock);
    os_mutex_init(&g_timer_lock);
    os_mutex_init(&g_isr_lock);
    os_mutex_init(&g_ee_cpu_lock);
    g_ee_cpu_waiters = 0u;
    memset(g_threads, 0, sizeof(g_threads));
    memset(g_semas, 0, sizeof(g_semas));
    memset(g_intc, 0, sizeof(g_intc));
    memset(g_dmac, 0, sizeof(g_dmac));
    memset(g_timers, 0, sizeof(g_timers));
    memset(g_alarms, 0, sizeof(g_alarms));

    /* Slot 1 is reserved for the main EE thread */
    g_threads[1].used = 1;
    g_threads[1].tid = 1;
    g_threads[1].status = THS_RUN;
    g_threads[1].priority = 64;
#if defined(PS2CELL_PS3)
    sysThreadGetId(&g_threads[1].native_thr);
    /* Match PS2 EE default main-thread priority (64 -> LV2 1064) so higher-priority
     * EE worker threads (CDVD/audio prio 1 -> 1001, loader prio 31 -> 1031) aren't starved! */
    sysThreadSetPriority(g_threads[1].native_thr, 1000 + g_threads[1].priority);
#endif
    os_mutex_init(&g_threads[1].lock);
    os_cond_init(&g_threads[1].wake_cv, &g_threads[1].lock);

    g_tick_thread_run = 1;
#if defined(PS2CELL_PS3)
    sysThreadCreate(&g_tick_thread, timer_pump_entry, NULL, 900, 131072,
                    THREAD_JOINABLE, (char *)"ps2cell_timer");
#else
    pthread_create(&g_tick_thread, NULL, timer_pump_entry, NULL);
#endif
}

void ps2cell_kernel_shutdown(void) {
    if (!g_kern_inited) {
        return;
    }
    g_tick_thread_run = 0;
#if defined(PS2CELL_PS3)
    u64 ret = 0;
    sysThreadJoin(g_tick_thread, &ret);
#else
    pthread_join(g_tick_thread, NULL);
#endif
    os_mutex_destroy(&g_ee_cpu_lock);
    os_mutex_destroy(&g_isr_lock);
    os_mutex_destroy(&g_timer_lock);
    os_mutex_destroy(&g_kern_lock);
    g_kern_inited = 0;
}

/* ---------------- PS2 Single-Core EE Execution Serialization ---------------- */

void ps2cell_ee_cpu_acquire(void) {
    ensure_kernel_init();
    if (tls_ee_cpu_held++ == 0) {
        __sync_fetch_and_add(&g_ee_cpu_waiters, 1u);
        os_mutex_lock(&g_ee_cpu_lock);
        __sync_fetch_and_sub(&g_ee_cpu_waiters, 1u);
        g_ee_cpu_owner = tls_ee_tid;
    }
}

void ps2cell_ee_cpu_release(void) {
    if (tls_ee_cpu_held <= 0) return;
    if (--tls_ee_cpu_held == 0) {
        g_ee_cpu_owner = 0;
        g_intr_enabled = 1;
        os_mutex_unlock(&g_ee_cpu_lock);
    }
}

int ps2cell_ee_cpu_release_all(void) {
    if (tls_in_isr > 0) return 0;
    int d = tls_ee_cpu_held;
    if (d > 0) {
        tls_ee_saved_intr = g_intr_enabled;
        tls_ee_cpu_held = 0;
        g_ee_cpu_owner = 0;
        /* PS2 EE kernel restores interrupts when switching away from a DI() thread */
        g_intr_enabled = 1;
        os_mutex_unlock(&g_ee_cpu_lock);
    }
    return d;
}

void ps2cell_ee_cpu_reacquire(int depth) {
    if (depth <= 0) return;
    ensure_kernel_init();
    __sync_fetch_and_add(&g_ee_cpu_waiters, 1u);
    os_mutex_lock(&g_ee_cpu_lock);
    __sync_fetch_and_sub(&g_ee_cpu_waiters, 1u);
    tls_ee_cpu_held = depth;
    g_ee_cpu_owner = tls_ee_tid;
    g_intr_enabled = tls_ee_saved_intr;
}

void ps2cell_isr_lock(void) {
    ensure_kernel_init();
    os_mutex_lock(&g_isr_lock);
    tls_in_isr++;
}

void ps2cell_isr_unlock(void) {
    if (tls_in_isr > 0) tls_in_isr--;
    os_mutex_unlock(&g_isr_lock);
}

void ps2cell_isr_enter(void) { tls_in_isr++; }
void ps2cell_isr_exit(void)  { if (tls_in_isr > 0) tls_in_isr--; }

int ps2cell_ee_cpu_owner_tid(void) { return g_ee_cpu_owner; }
int ps2cell_intr_enabled(void)     { return g_intr_enabled; }

void ps2cell_ee_cpu_yield_if_wanted(void) {
    if (__builtin_expect(g_ee_cpu_waiters == 0u || !g_intr_enabled || tls_ee_cpu_held <= 0 || tls_in_isr > 0, 1)) {
        return;
    }
    int d = ps2cell_ee_cpu_release_all();
    os_yield();
    ps2cell_ee_cpu_reacquire(d);
}

/* ---------------- Hardware Timers (T0..T3) ---------------- */

uint32_t ps2cell_timer_get_count(int timer_id) {
    ensure_kernel_init();
    if (timer_id < 0 || timer_id >= 4) return 0;
    ee_timer_t *tm = &g_timers[timer_id];
    uint32_t mode, comp, base_count;
    uint64_t start_us, start_tb;
    for (;;) {
        uint32_t s1 = tm->seq;
        if (s1 & 1u) {
            __asm__ volatile("" ::: "memory");
            continue;
        }
#if defined(__powerpc__) || defined(__powerpc64__)
        __asm__ volatile("lwsync" ::: "memory");
#else
        __sync_synchronize();
#endif
        mode       = tm->mode;
        comp       = tm->comp;
        base_count = tm->base_count;
        start_us   = tm->start_us;
        start_tb   = tm->start_tb;
#if defined(__powerpc__) || defined(__powerpc64__)
        __asm__ volatile("lwsync" ::: "memory");
#else
        __sync_synchronize();
#endif
        if (tm->seq == s1) break;
    }
    if (!(mode & T_MODE_CUE_M)) {
        return base_count & 0xFFFFu;
    }
    uint64_t ticks;
#if defined(PS2CELL_PS3)
    /* Zero-divide fixed-point conversion directly from 79.8 MHz Cell mftb:
     * eliminates 2x 70-cycle 64-bit divdu instructions in tight PS2_Microseconds() loops! */
    static const uint64_t k_tb_mul[4] = {
        7936324257ULL, /* 147.456 MHz / 79.8 MHz * 2^32 */
        496020266ULL,  /* 9.216 MHz   / 79.8 MHz * 2^32 (1 ms timer!) */
        31001267ULL,   /* 576 kHz     / 79.8 MHz * 2^32 */
        846830ULL      /* 15.734 kHz  / 79.8 MHz * 2^32 */
    };
    uint64_t now_tb = ps2cell_ticks();
    uint64_t dtb = (now_tb > start_tb) ? (now_tb - start_tb) : 0ULL;
    ticks = (dtb * k_tb_mul[mode & 3u]) >> 32;
    (void)start_us;
#else
    (void)start_tb;
    uint64_t now = ps2cell_time_us();
    uint64_t elapsed_us = (now > start_us) ? (now - start_us) : 0ULL;
    uint32_t tpm = timer_ticks_per_ms(mode);
    ticks = (elapsed_us * (uint64_t)tpm) / 1000ULL;
#endif
    uint32_t cnt = base_count + (uint32_t)ticks;
    if ((mode & T_MODE_ZRET_M) && comp > 0) {
        if (mode & T_MODE_CMPE_M) {
            if (cnt >= comp) cnt = comp - 1u;
        } else {
            cnt %= comp;
        }
    }
    return cnt & 0xFFFFu;
}

void ps2cell_timer_put_count(int timer_id, uint32_t val) {
    ensure_kernel_init();
    if (timer_id < 0 || timer_id >= 4) return;
    g_timers[timer_id].base_count = val & 0xFFFFu;
    g_timers[timer_id].start_us = ps2cell_time_us();
    g_timers[timer_id].start_tb = ps2cell_ticks();
}

uint32_t ps2cell_timer_get_mode(int timer_id) {
    ensure_kernel_init();
    if (timer_id < 0 || timer_id >= 4) return 0;
    return g_timers[timer_id].mode;
}

void ps2cell_timer_put_mode(int timer_id, uint32_t val) {
    ensure_kernel_init();
    if (timer_id < 0 || timer_id >= 4) return;
    /* Writing 1 to EQUF/OVFF clears the sticky flag bits on PS2 hardware.
     * Only initialize start_us/last_fire_us on the 0 -> 1 rising edge of CUE,
     * never on ISR EQUF-clear writes (which would drift the compare period!). */
    uint32_t prev_mode  = g_timers[timer_id].mode;
    uint32_t clear_mask = val & (T_MODE_EQUF_M | T_MODE_OVFF_M);
    uint32_t prev_flags = prev_mode & (T_MODE_EQUF_M | T_MODE_OVFF_M);
    uint32_t new_flags  = prev_flags & ~clear_mask;
    uint64_t now = ps2cell_time_us();
    g_timers[timer_id].mode = (val & ~(T_MODE_EQUF_M | T_MODE_OVFF_M)) | new_flags;
    if ((val & T_MODE_CUE_M) && !(prev_mode & T_MODE_CUE_M)) {
        g_timers[timer_id].start_us = now;
        g_timers[timer_id].start_tb = ps2cell_ticks();
        g_timers[timer_id].last_fire_us = now;
    }
}

uint32_t ps2cell_timer_get_comp(int timer_id) {
    ensure_kernel_init();
    if (timer_id < 0 || timer_id >= 4) return 0;
    return g_timers[timer_id].comp;
}

void ps2cell_timer_put_comp(int timer_id, uint32_t val) {
    ensure_kernel_init();
    if (timer_id < 0 || timer_id >= 4) return;
    g_timers[timer_id].comp = val & 0xFFFFu;
}

/* ---------------- EE Threads ---------------- */

#if defined(PS2CELL_PS3)
static void ee_thread_trampoline(void *p)
#else
static void *ee_thread_trampoline(void *p)
#endif
{
    ee_thread_t *t = (ee_thread_t *)p;
    tls_ee_tid = t->tid;
    t->status = THS_RUN;
    if (t->entry) {
        t->entry(t->arg);
    }
    t->status = THS_DORMANT;
#if defined(PS2CELL_PS3)
    sysThreadExit(0);
#else
    return NULL;
#endif
}

int CreateThread(struct ThreadParam *param) {
    ensure_kernel_init();
    if (!param) return -1;
    os_mutex_lock(&g_kern_lock);
    for (int i = 2; i < MAX_EE_THREADS; ++i) {
        if (!g_threads[i].used) {
            ee_thread_t *t = &g_threads[i];
            memset(t, 0, sizeof(*t));
            t->used = 1;
            t->tid = i;
            t->status = THS_DORMANT;
            t->priority = param->initPriority;
            t->entry = param->entry;
            os_mutex_init(&t->lock);
            os_cond_init(&t->wake_cv, &t->lock);
            os_mutex_unlock(&g_kern_lock);
            return i;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int StartThread(int tid, void *arg) {
    ensure_kernel_init();
    if (tid <= 1 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    ee_thread_t *t = &g_threads[tid];
    t->arg = arg;
    t->started = 1;
    t->status = THS_READY;
#if defined(PS2CELL_PS3)
    int prio = 1000 + (t->priority & 127);
    if (sysThreadCreate(&t->native_thr, ee_thread_trampoline, t, prio, 262144,
                        THREAD_JOINABLE, (char *)"ee_thr") != 0) {
        return -1;
    }
#else
    if (pthread_create(&t->native_thr, NULL, ee_thread_trampoline, t) != 0) {
        return -1;
    }
#endif
    return 0;
}

int DeleteThread(int tid) {
    ensure_kernel_init();
    if (tid <= 1 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    ee_thread_t *t = &g_threads[tid];
    if (t->started) {
#if defined(PS2CELL_PS3)
        u64 r = 0;
        sysThreadJoin(t->native_thr, &r);
#else
        pthread_join(t->native_thr, NULL);
#endif
    }
    os_cond_destroy(&t->wake_cv);
    os_mutex_destroy(&t->lock);
    t->used = 0;
    return 0;
}

void ExitThread(void) {
    int tid = GetThreadId();
    if (tid > 1 && tid < MAX_EE_THREADS) {
        g_threads[tid].status = THS_DORMANT;
    }
#if defined(PS2CELL_PS3)
    sysThreadExit(0);
#else
    pthread_exit(NULL);
#endif
}

void ExitDeleteThread(void) {
    ExitThread();
}

int TerminateThread(int tid) {
    if (tid <= 1 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    g_threads[tid].status = THS_DORMANT;
    return 0;
}

int GetThreadId(void) {
    ensure_kernel_init();
    return tls_ee_tid;
}

int ChangeThreadPriority(int tid, int prio) {
    ensure_kernel_init();
    if (tid <= 0 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    int old = g_threads[tid].priority;
    g_threads[tid].priority = prio;
#if defined(PS2CELL_PS3)
    if (tid == 1 || g_threads[tid].started) {
        sysThreadSetPriority(g_threads[tid].native_thr, 1000 + (prio & 127));
    }
#endif
    return old;
}

int RotateThreadReadyQueue(int prio) {
    (void)prio;
    if (tls_in_isr > 0) return 0;
    int d = ps2cell_ee_cpu_release_all();
    os_yield();
    ps2cell_ee_cpu_reacquire(d);
    return 0;
}

int iRotateThreadReadyQueue(int prio) {
    (void)prio;
    return 0;
}

extern int  ps2cell_vif_spu_active(void);
extern int  ps2cell_vif_spu_in_drain(void);
extern void ps2cell_vif_spu_sync(void);

int SleepThread(void) {
    ensure_kernel_init();
    int tid = GetThreadId();
    if (tid <= 0 || tid >= MAX_EE_THREADS) return -1;
    ee_thread_t *t = &g_threads[tid];
    os_mutex_lock(&t->lock);
    if (t->wakeup_count <= 0 && tid == 1 && ps2cell_vif_spu_active() && !ps2cell_vif_spu_in_drain()) {
        os_mutex_unlock(&t->lock);
        ps2cell_vif_spu_sync();
        os_mutex_lock(&t->lock);
    }
    while (t->wakeup_count <= 0) {
        t->status = THS_WAIT;
        int d = ps2cell_ee_cpu_release_all();
        os_cond_wait(&t->wake_cv, &t->lock);
        os_mutex_unlock(&t->lock);
        ps2cell_ee_cpu_reacquire(d);
        os_mutex_lock(&t->lock);
    }
    t->wakeup_count--;
    t->status = THS_RUN;
    os_mutex_unlock(&t->lock);
    return 0;
}

static int wakeup_thread_impl(int tid, int allow_yield) {
    ensure_kernel_init();
    if (tid <= 0 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    ee_thread_t *t = &g_threads[tid];
    int woken = 0;
    os_mutex_lock(&t->lock);
    t->wakeup_count++;
    if (t->status == THS_WAIT) woken = 1;
    os_cond_signal(&t->wake_cv);
    os_mutex_unlock(&t->lock);
    if (allow_yield && woken && g_intr_enabled && tls_ee_cpu_held > 0 && tls_in_isr == 0) {
        int my_tid = GetThreadId();
        if (my_tid > 0 && my_tid < MAX_EE_THREADS && t->priority < g_threads[my_tid].priority) {
            int d = ps2cell_ee_cpu_release_all();
            os_yield();
            ps2cell_ee_cpu_reacquire(d);
        }
    }
    return 0;
}

int WakeupThread(int tid) {
    return wakeup_thread_impl(tid, 1);
}

int iWakeupThread(int tid) {
    /* ISR-context wakeup: NEVER release g_ee_cpu_lock or yield mid-ISR! */
    return wakeup_thread_impl(tid, 0);
}

int CancelWakeupThread(int tid) {
    ensure_kernel_init();
    if (tid <= 0 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    ee_thread_t *t = &g_threads[tid];
    os_mutex_lock(&t->lock);
    int prev = t->wakeup_count;
    t->wakeup_count = 0;
    os_mutex_unlock(&t->lock);
    return prev;
}

int SuspendThread(int tid) {
    ensure_kernel_init();
    if (tid <= 0 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    g_threads[tid].suspend_count++;
    g_threads[tid].status |= THS_SUSPEND;
    return 0;
}

int ResumeThread(int tid) {
    ensure_kernel_init();
    if (tid <= 0 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    if (g_threads[tid].suspend_count > 0) {
        g_threads[tid].suspend_count--;
    }
    if (g_threads[tid].suspend_count == 0) {
        g_threads[tid].status &= ~THS_SUSPEND;
    }
    return 0;
}

int ReferThreadStatus(int tid, struct ThreadParam *param) {
    ensure_kernel_init();
    if (!param || tid <= 0 || tid >= MAX_EE_THREADS || !g_threads[tid].used) return -1;
    ee_thread_t *t = &g_threads[tid];
    memset(param, 0, sizeof(*param));
    param->status = t->status;
    param->entry = t->entry;
    param->initPriority = t->priority;
    param->currentPriority = t->priority;
    param->wakeupCount = t->wakeup_count;
    return t->status;
}

int iReferThreadStatus(int tid, struct ThreadParam *param) {
    return ReferThreadStatus(tid, param);
}

/* ---------------- EE Semaphores ---------------- */

int CreateSema(struct SemaParam *param) {
    ensure_kernel_init();
    if (!param) return -1;
    os_mutex_lock(&g_kern_lock);
    for (int i = 1; i < MAX_EE_SEMAS; ++i) {
        if (!g_semas[i].used) {
            ee_sema_t *s = &g_semas[i];
            int init_c = (param->initCount > 0) ? param->initCount : 0;
            int max_c  = (param->maxCount > 0) ? param->maxCount : 0x7FFFFFFF;
            if (init_c > max_c) init_c = max_c;
            s->used = 1;
            s->sid = i;
            s->fast_word = (uint32_t)init_c & ~EE_SEMA_SLOW_BIT;
            s->max_count = max_c;
            s->waiters = 0;
            s->next_ticket = 0u;
            s->grant_ticket = 0u;
            os_mutex_init(&s->lock);
            os_cond_init(&s->cv, &s->lock);
            os_mutex_unlock(&g_kern_lock);
            return i;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int DeleteSema(int sid) {
    ensure_kernel_init();
    if (sid <= 0 || sid >= MAX_EE_SEMAS || !g_semas[sid].used) return -1;
    ee_sema_t *s = &g_semas[sid];
    os_mutex_lock(&s->lock);
    __sync_fetch_and_or(&s->fast_word, EE_SEMA_SLOW_BIT);
    s->used = 0;
    os_cond_broadcast(&s->cv);
    os_mutex_unlock(&s->lock);
    os_cond_destroy(&s->cv);
    os_mutex_destroy(&s->lock);
    return 0;
}

static int signal_sema_impl(int sid, int allow_yield) {
    ensure_kernel_init();
    if (__builtin_expect(sid <= 0 || sid >= MAX_EE_SEMAS || !g_semas[sid].used, 0)) return -1;
    ee_sema_t *s = &g_semas[sid];

    /* Lock-free uncontended fast path (0 LV2 syscalls via PowerPC lwarx/stwcx.):
     * valid whenever SLOW_BIT == 0 (no waiters and no thread entering slow path). */
    uint32_t w = s->fast_word;
    while (__builtin_expect((w & EE_SEMA_SLOW_BIT) == 0u, 1)) {
        if ((int32_t)w >= s->max_count) return 0;
        if (__sync_bool_compare_and_swap(&s->fast_word, w, w + 1u)) {
            return 0;
        }
        w = s->fast_word;
    }

    int woke_waiter = 0;
    os_mutex_lock(&s->lock);
    if (s->waiters > 0) {
        /* True PS2 EE FIFO direct handoff: grant directly to the head waiter so a
         * yielding thread cannot barge in and re-acquire its own unlocked mutex! */
        s->waiters--;
        s->grant_ticket++;
        woke_waiter = 1;
        if (s->waiters == 0) {
            __sync_fetch_and_and(&s->fast_word, ~EE_SEMA_SLOW_BIT);
        }
        os_cond_broadcast(&s->cv);
    } else {
        for (;;) {
            uint32_t cur = s->fast_word;
            uint32_t cnt = cur & ~EE_SEMA_SLOW_BIT;
            uint32_t nxt = ((int32_t)cnt < s->max_count) ? (cnt + 1u) : cnt;
            if (__sync_bool_compare_and_swap(&s->fast_word, cur, nxt)) break;
        }
    }
    os_mutex_unlock(&s->lock);
    if (allow_yield && woke_waiter && g_intr_enabled && tls_ee_cpu_held > 0 && tls_in_isr == 0) {
        int d = ps2cell_ee_cpu_release_all();
        os_yield();
        ps2cell_ee_cpu_reacquire(d);
    }
    return 0;
}

int SignalSema(int sid) {
    return signal_sema_impl(sid, 1);
}

int iSignalSema(int sid) {
    /* ISR-context signal: NEVER release g_ee_cpu_lock or yield mid-ISR! */
    return signal_sema_impl(sid, 0);
}

int WaitSema(int sid) {
    ensure_kernel_init();
    if (__builtin_expect(sid <= 0 || sid >= MAX_EE_SEMAS || !g_semas[sid].used, 0)) return -1;
    ee_sema_t *s = &g_semas[sid];

    /* Lock-free uncontended fast path (0 LV2 syscalls via PowerPC lwarx/stwcx.)! */
    uint32_t w = s->fast_word;
    while (__builtin_expect((w & EE_SEMA_SLOW_BIT) == 0u && w > 0u, 1)) {
        if (__sync_bool_compare_and_swap(&s->fast_word, w, w - 1u)) {
            return sid;
        }
        w = s->fast_word;
    }

    os_mutex_lock(&s->lock);
    /* Set SLOW_BIT atomically BEFORE inspecting count so no concurrent SignalSema
     * can increment on the fast path without synchronizing under s->lock! */
    __sync_fetch_and_or(&s->fast_word, EE_SEMA_SLOW_BIT);
    if (s->waiters == 0 && (s->fast_word & ~EE_SEMA_SLOW_BIT) > 0u) {
        for (;;) {
            uint32_t cur = s->fast_word;
            uint32_t cnt = cur & ~EE_SEMA_SLOW_BIT;
            if (cnt == 0u) break;
            if (__sync_bool_compare_and_swap(&s->fast_word, cur, cnt - 1u)) {
                os_mutex_unlock(&s->lock);
                return sid;
            }
        }
    }
    int tid = GetThreadId();
    if (tid == 1 && ps2cell_vif_spu_active() && !ps2cell_vif_spu_in_drain()) {
        if (s->waiters == 0) {
            __sync_fetch_and_and(&s->fast_word, ~EE_SEMA_SLOW_BIT);
        }
        os_mutex_unlock(&s->lock);
        ps2cell_vif_spu_sync();
        os_mutex_lock(&s->lock);
        __sync_fetch_and_or(&s->fast_word, EE_SEMA_SLOW_BIT);
        if (s->waiters == 0 && (s->fast_word & ~EE_SEMA_SLOW_BIT) > 0u) {
            for (;;) {
                uint32_t cur = s->fast_word;
                uint32_t cnt = cur & ~EE_SEMA_SLOW_BIT;
                if (cnt == 0u) break;
                if (__sync_bool_compare_and_swap(&s->fast_word, cur, cnt - 1u)) {
                    os_mutex_unlock(&s->lock);
                    return sid;
                }
            }
        }
    }
    uint32_t my_ticket = s->next_ticket++;
    s->waiters++;
    if (tid > 0 && tid < MAX_EE_THREADS) g_threads[tid].wait_sid = sid;
    int ee_d = ps2cell_ee_cpu_release_all();
    while (s->used && (int32_t)(s->grant_ticket - my_ticket) <= 0) {
        os_cond_wait(&s->cv, &s->lock);
    }
    if (tid > 0 && tid < MAX_EE_THREADS) g_threads[tid].wait_sid = 0;
    int alive = s->used;
    os_mutex_unlock(&s->lock);
    ps2cell_ee_cpu_reacquire(ee_d);
    return alive ? sid : -1;
}

int PollSema(int sid) {
    ensure_kernel_init();
    if (__builtin_expect(sid <= 0 || sid >= MAX_EE_SEMAS || !g_semas[sid].used, 0)) return -1;
    ee_sema_t *s = &g_semas[sid];

    /* Lock-free fast path (0 LV2 syscalls!) */
    uint32_t w = s->fast_word;
    while (__builtin_expect((w & EE_SEMA_SLOW_BIT) == 0u, 1)) {
        if (w == 0u) return -1;
        if (__sync_bool_compare_and_swap(&s->fast_word, w, w - 1u)) {
            return sid;
        }
        w = s->fast_word;
    }

    os_mutex_lock(&s->lock);
    int res = -1;
    if (s->waiters == 0) {
        for (;;) {
            uint32_t cur = s->fast_word;
            uint32_t cnt = cur & ~EE_SEMA_SLOW_BIT;
            if (cnt == 0u) {
                __sync_fetch_and_and(&s->fast_word, ~EE_SEMA_SLOW_BIT);
                break;
            }
            if (__sync_bool_compare_and_swap(&s->fast_word, cur, cnt - 1u)) {
                res = sid;
                break;
            }
        }
    }
    os_mutex_unlock(&s->lock);
    return res;
}

int ReferSemaStatus(int sid, struct SemaParam *param) {
    ensure_kernel_init();
    if (!param || sid <= 0 || sid >= MAX_EE_SEMAS || !g_semas[sid].used) return -1;
    ee_sema_t *s = &g_semas[sid];
    os_mutex_lock(&s->lock);
    param->currentCount = (int)(s->fast_word & ~EE_SEMA_SLOW_BIT);
    param->maxCount = s->max_count;
    param->numWaitThreads = s->waiters;
    os_mutex_unlock(&s->lock);
    return sid;
}

/* ---------------- Interrupts, DMAC Handlers & Alarms ---------------- */

int DI(void)    { int prev = g_intr_enabled; g_intr_enabled = 0; return prev; }
int EI(void)    { int prev = g_intr_enabled; g_intr_enabled = 1; return prev; }
int DIntr(void) { return DI(); }
int EIntr(void) { return EI(); }
void ExitHandler(void) {}

int AddIntcHandler(int cause, int (*handler)(int), int next) {
    (void)next;
    ensure_kernel_init();
    if (cause < 0 || cause >= MAX_EE_INTC || !handler) return -1;
    os_mutex_lock(&g_kern_lock);
    for (int i = 0; i < MAX_EE_HANDLERS; ++i) {
        if (!g_intc[cause][i].used) {
            g_intc[cause][i].used = 1;
            g_intc[cause][i].is_v2 = 0;
            g_intc[cause][i].fn1 = handler;
            os_mutex_unlock(&g_kern_lock);
            return i + 1;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int AddIntcHandler2(int cause, int (*handler)(int, void *, void *), int next, void *arg) {
    (void)next;
    ensure_kernel_init();
    if (cause < 0 || cause >= MAX_EE_INTC || !handler) return -1;
    os_mutex_lock(&g_kern_lock);
    for (int i = 0; i < MAX_EE_HANDLERS; ++i) {
        if (!g_intc[cause][i].used) {
            g_intc[cause][i].used = 1;
            g_intc[cause][i].is_v2 = 1;
            g_intc[cause][i].fn2 = handler;
            g_intc[cause][i].arg = arg;
            os_mutex_unlock(&g_kern_lock);
            return i + 1;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int RemoveIntcHandler(int cause, int hid) {
    ensure_kernel_init();
    if (cause < 0 || cause >= MAX_EE_INTC || hid < 1 || hid > MAX_EE_HANDLERS) return -1;
    os_mutex_lock(&g_kern_lock);
    g_intc[cause][hid - 1].used = 0;
    os_mutex_unlock(&g_kern_lock);
    return 0;
}

int EnableIntc(int cause) {
    ensure_kernel_init();
    if (cause < 0 || cause >= MAX_EE_INTC) return -1;
    int prev = g_intc_enabled[cause];
    g_intc_enabled[cause] = 1;
    return prev;
}

int DisableIntc(int cause) {
    ensure_kernel_init();
    if (cause < 0 || cause >= MAX_EE_INTC) return -1;
    int prev = g_intc_enabled[cause];
    g_intc_enabled[cause] = 0;
    return prev;
}

int iEnableIntc(int cause)  { return EnableIntc(cause); }
int iDisableIntc(int cause) { return DisableIntc(cause); }

int AddDmacHandler(int ch, int (*handler)(int), int next) {
    (void)next;
    ensure_kernel_init();
    if (ch < 0 || ch >= MAX_EE_DMAC || !handler) return -1;
    os_mutex_lock(&g_kern_lock);
    for (int i = 0; i < MAX_EE_HANDLERS; ++i) {
        if (!g_dmac[ch][i].used) {
            g_dmac[ch][i].used = 1;
            g_dmac[ch][i].is_v2 = 0;
            g_dmac[ch][i].fn1 = handler;
            os_mutex_unlock(&g_kern_lock);
            return i + 1;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int AddDmacHandler2(int ch, int (*handler)(int, void *, void *), int next, void *arg) {
    (void)next;
    ensure_kernel_init();
    if (ch < 0 || ch >= MAX_EE_DMAC || !handler) return -1;
    os_mutex_lock(&g_kern_lock);
    for (int i = 0; i < MAX_EE_HANDLERS; ++i) {
        if (!g_dmac[ch][i].used) {
            g_dmac[ch][i].used = 1;
            g_dmac[ch][i].is_v2 = 1;
            g_dmac[ch][i].fn2 = handler;
            g_dmac[ch][i].arg = arg;
            os_mutex_unlock(&g_kern_lock);
            return i + 1;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int RemoveDmacHandler(int ch, int hid) {
    ensure_kernel_init();
    if (ch < 0 || ch >= MAX_EE_DMAC || hid < 1 || hid > MAX_EE_HANDLERS) return -1;
    os_mutex_lock(&g_kern_lock);
    g_dmac[ch][hid - 1].used = 0;
    os_mutex_unlock(&g_kern_lock);
    return 0;
}

int EnableDmac(int ch) {
    if (ch < 0 || ch >= MAX_EE_DMAC) return -1;
    int prev = g_dmac_enabled[ch];
    g_dmac_enabled[ch] = 1;
    return prev;
}

int DisableDmac(int ch) {
    if (ch < 0 || ch >= MAX_EE_DMAC) return -1;
    int prev = g_dmac_enabled[ch];
    g_dmac_enabled[ch] = 0;
    return prev;
}

int SetAlarm(uint16_t time, void (*callback)(int, uint16_t, void *), void *arg) {
    ensure_kernel_init();
    if (!callback) return -1;
    /* PS2 SetAlarm unit = 1 NTSC HBlank (~63.555 us) */
    uint64_t delay_us = ((uint64_t)time * 63555ULL) / 1000ULL;
    uint64_t fire_us  = ps2cell_time_us() + delay_us;

    os_mutex_lock(&g_kern_lock);
    for (int i = 0; i < MAX_EE_ALARMS; ++i) {
        if (!g_alarms[i].used) {
            g_alarms[i].used = 1;
            g_alarms[i].aid = i + 1;
            g_alarms[i].raw_ticks = time;
            g_alarms[i].fire_us = fire_us;
            g_alarms[i].cb = callback;
            g_alarms[i].arg = arg;
            os_mutex_unlock(&g_kern_lock);
            return i + 1;
        }
    }
    os_mutex_unlock(&g_kern_lock);
    return -1;
}

int iSetAlarm(uint16_t time, void (*callback)(int, uint16_t, void *), void *arg) {
    return SetAlarm(time, callback, arg);
}

int ReleaseAlarm(int aid) {
    ensure_kernel_init();
    if (aid < 1 || aid > MAX_EE_ALARMS) return -1;
    os_mutex_lock(&g_kern_lock);
    g_alarms[aid - 1].used = 0;
    os_mutex_unlock(&g_kern_lock);
    return 0;
}

int iReleaseAlarm(int aid) {
    return ReleaseAlarm(aid);
}

void LoadExecPS2(const char *filename, int argc, char **argv) {
    (void)argc;
    (void)argv;
    ps2cell_log("ps2cell: LoadExecPS2('%s') requested\n", filename ? filename : "");
}

void SetDebugHandler(int code, sceDebugHandler handler) {
    (void)code;
    (void)handler;
}

/* Minimal libdev console & hardware reset hooks */
void sceDevConsInit(void) {}
void sceDevVif0Reset(void) {}
void sceDevVif1Reset(void) {}
void sceDevVu0Reset(void) {}
void sceDevVu1Reset(void) {}
void sceDevGifReset(void) {}
int  sceDevConsOpen(int x, int y, int w, int h) { (void)x;(void)y;(void)w;(void)h; return 1; }
void sceDevConsClose(int cd) { (void)cd; }
void sceDevConsClear(int cd) { (void)cd; }
void sceDevConsClearBox(int cd, int x, int y, int w, int h) { (void)cd;(void)x;(void)y;(void)w;(void)h; }
void sceDevConsLocate(int cd, int x, int y) { (void)cd;(void)x;(void)y; }
void sceDevConsPut(int cd, int c) { (void)cd; (void)c; }
void sceDevConsPrintf(int cd, const char *fmt, ...) {
    (void)cd;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ps2cell_log("%s", buf);
}
void sceDevConsDraw(int cd)  { (void)cd; }
void sceDevConsDrawS(int cd) { (void)cd; }
void sceDevConsSetColor(int cd, int fg, int r, int g, int b) { (void)cd;(void)fg;(void)r;(void)g;(void)b; }
