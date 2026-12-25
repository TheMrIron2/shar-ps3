#ifndef SCE_EEREGS_H
#define SCE_EEREGS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Clean-room PS2 Emotion Engine hardware register interface backed by libps2cell.
 * Allows unmodified PS2 timer/DMA/IPU register code (e.g. radTime, decompilations)
 * to run natively on Cell PPU without hardcoding MIPS physical MMIO addresses. */

/* EE Hardware Timers T0..T3 (Bus clock = 147.456 MHz) */
uint32_t ps2cell_timer_get_count(int timer_id);
void     ps2cell_timer_put_count(int timer_id, uint32_t val);
uint32_t ps2cell_timer_get_mode(int timer_id);
void     ps2cell_timer_put_mode(int timer_id, uint32_t val);
uint32_t ps2cell_timer_get_comp(int timer_id);
void     ps2cell_timer_put_comp(int timer_id, uint32_t val);

#define DGET_T0_COUNT()    ps2cell_timer_get_count(0)
#define DPUT_T0_COUNT(v)   ps2cell_timer_put_count(0, (uint32_t)(v))
#define DGET_T0_MODE()     ps2cell_timer_get_mode(0)
#define DPUT_T0_MODE(v)    ps2cell_timer_put_mode(0, (uint32_t)(v))
#define DGET_T0_COMP()     ps2cell_timer_get_comp(0)
#define DPUT_T0_COMP(v)    ps2cell_timer_put_comp(0, (uint32_t)(v))

#define DGET_T1_COUNT()    ps2cell_timer_get_count(1)
#define DPUT_T1_COUNT(v)   ps2cell_timer_put_count(1, (uint32_t)(v))
#define DGET_T1_MODE()     ps2cell_timer_get_mode(1)
#define DPUT_T1_MODE(v)    ps2cell_timer_put_mode(1, (uint32_t)(v))
#define DGET_T1_COMP()     ps2cell_timer_get_comp(1)
#define DPUT_T1_COMP(v)    ps2cell_timer_put_comp(1, (uint32_t)(v))

#define DGET_T2_COUNT()    ps2cell_timer_get_count(2)
#define DPUT_T2_COUNT(v)   ps2cell_timer_put_count(2, (uint32_t)(v))
#define DGET_T2_MODE()     ps2cell_timer_get_mode(2)
#define DPUT_T2_MODE(v)    ps2cell_timer_put_mode(2, (uint32_t)(v))
#define DGET_T2_COMP()     ps2cell_timer_get_comp(2)
#define DPUT_T2_COMP(v)    ps2cell_timer_put_comp(2, (uint32_t)(v))

#define DGET_T3_COUNT()    ps2cell_timer_get_count(3)
#define DPUT_T3_COUNT(v)   ps2cell_timer_put_count(3, (uint32_t)(v))
#define DGET_T3_MODE()     ps2cell_timer_get_mode(3)
#define DPUT_T3_MODE(v)    ps2cell_timer_put_mode(3, (uint32_t)(v))
#define DGET_T3_COMP()     ps2cell_timer_get_comp(3)
#define DPUT_T3_COMP(v)    ps2cell_timer_put_comp(3, (uint32_t)(v))

/* T_MODE bit masks */
#define T_MODE_CLKS_M      0x0003u
#define T_MODE_GATE_M      0x0004u
#define T_MODE_ZRET_M      0x0040u
#define T_MODE_CUE_M       0x0080u
#define T_MODE_CMPE_M      0x0100u
#define T_MODE_OVFE_M      0x0200u
#define T_MODE_EQUF_M      0x0400u
#define T_MODE_OVFF_M      0x0800u

/* DMAC Channel control register bitfield & shadow registers */
#define D_CHCR_DIR_M       (1u << 0)
#define D_CHCR_MOD_M       (3u << 2)
#define D_CHCR_ASP_M       (3u << 4)
#define D_CHCR_TTE_M       (1u << 6)
#define D_CHCR_TIE_M       (1u << 7)
#define D_CHCR_STR_M       (1u << 8)

typedef union {
    uint32_t raw;
    struct {
        uint32_t _pad : 23;
        uint32_t STR  : 1;
        uint32_t TIE  : 1;
        uint32_t TTE  : 1;
        uint32_t ASP  : 2;
        uint32_t MOD  : 2;
        uint32_t _rsv : 1;
        uint32_t DIR  : 1;
    };
} tD_CHCR;

typedef struct ps2cell_dmac_regs {
    volatile uint32_t chcr;
    volatile uint32_t madr;
    volatile uint32_t qwc;
    volatile uint32_t tadr;
    volatile uint32_t sadr;
} ps2cell_dmac_regs_t;

extern ps2cell_dmac_regs_t g_ps2cell_dmac_regs[10];

#define D8_CHCR (&g_ps2cell_dmac_regs[8].chcr)
#define D8_MADR (&g_ps2cell_dmac_regs[8].madr)
#define D8_QWC  (&g_ps2cell_dmac_regs[8].qwc)
#define D8_SADR (&g_ps2cell_dmac_regs[8].sadr)

#define D9_CHCR (&g_ps2cell_dmac_regs[9].chcr)
#define D9_MADR (&g_ps2cell_dmac_regs[9].madr)
#define D9_QWC  (&g_ps2cell_dmac_regs[9].qwc)
#define D9_SADR (&g_ps2cell_dmac_regs[9].sadr)

#define D1_CHCR (&g_ps2cell_dmac_regs[1].chcr)
#define D1_MADR (&g_ps2cell_dmac_regs[1].madr)
#define D1_QWC  (&g_ps2cell_dmac_regs[1].qwc)
#define D1_TADR (&g_ps2cell_dmac_regs[1].tadr)

#define D2_CHCR (&g_ps2cell_dmac_regs[2].chcr)
#define D2_MADR (&g_ps2cell_dmac_regs[2].madr)
#define D2_QWC  (&g_ps2cell_dmac_regs[2].qwc)
#define D2_TADR (&g_ps2cell_dmac_regs[2].tadr)

#ifdef __cplusplus
}
#endif

#endif /* SCE_EEREGS_H */
