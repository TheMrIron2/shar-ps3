#ifndef SCE_EEKERNEL_H
#define SCE_EEKERNEL_H

#include <stdint.h>
#include "eetypes.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WRITEBACK_DCACHE  0
#define INVALIDATE_DCACHE 1
#define INVALIDATE_ICACHE 2

/* EE Interrupt Controller (INTC) causes */
#define INTC_GS        0
#define INTC_SBUS      1
#define INTC_VBLANK_S  2
#define INTC_VBLANK_E  3
#define INTC_VIF0      4
#define INTC_VIF1      5
#define INTC_VU0       6
#define INTC_VU1       7
#define INTC_IPU       8
#define INTC_TIM0      9
#define INTC_TIM1      10
#define INTC_TIM2      11
#define INTC_TIM3      12
#define INTC_SFIFO     13
#define INTC_VU0WD     14

/* EE DMAC interrupt channels */
#define DMAC_VIF0      0
#define DMAC_VIF1      1
#define DMAC_GIF       2
#define DMAC_FROM_IPU  3
#define DMAC_TO_IPU    4
#define DMAC_SIF0      5
#define DMAC_SIF1      6
#define DMAC_SIF2      7
#define DMAC_FROM_SPR  8
#define DMAC_TO_SPR    9

/* Thread status flags */
#define THS_RUN        0x01
#define THS_READY      0x02
#define THS_WAIT       0x04
#define THS_SUSPEND    0x08
#define THS_WAITSUSPEND 0x0C
#define THS_DORMANT    0x10

struct ThreadParam {
    int   status;
    void (*entry)(void *);
    void *stack;
    int   stackSize;
    void *gpReg;
    int   initPriority;
    int   currentPriority;
    uint32_t attr;
    uint32_t option;
    int   waitType;
    int   waitId;
    int   wakeupCount;
};

struct SemaParam {
    int      currentCount;
    int      maxCount;
    int      initCount;
    int      numWaitThreads;
    uint32_t attr;
    uint32_t option;
};

/* Threading API */
int  CreateThread(struct ThreadParam *param);
int  DeleteThread(int tid);
int  StartThread(int tid, void *arg);
void ExitThread(void);
void ExitDeleteThread(void);
int  TerminateThread(int tid);
int  GetThreadId(void);
int  ChangeThreadPriority(int tid, int prio);
int  RotateThreadReadyQueue(int prio);
int  iRotateThreadReadyQueue(int prio);
int  SleepThread(void);
int  WakeupThread(int tid);
int  iWakeupThread(int tid);
int  CancelWakeupThread(int tid);
int  SuspendThread(int tid);
int  ResumeThread(int tid);
int  ReferThreadStatus(int tid, struct ThreadParam *param);
int  iReferThreadStatus(int tid, struct ThreadParam *param);

/* Semaphore API */
int  CreateSema(struct SemaParam *param);
int  DeleteSema(int sid);
int  SignalSema(int sid);
int  iSignalSema(int sid);
int  WaitSema(int sid);
int  PollSema(int sid);
int  ReferSemaStatus(int sid, struct SemaParam *param);

/* Interrupt & DMA Handler API */
int  DI(void);
int  EI(void);
int  DIntr(void);
int  EIntr(void);
void ExitHandler(void);

int  AddIntcHandler(int cause, int (*handler)(int), int next);
int  AddIntcHandler2(int cause, int (*handler)(int, void *, void *), int next, void *arg);
int  RemoveIntcHandler(int cause, int hid);
int  EnableIntc(int cause);
int  DisableIntc(int cause);
int  iEnableIntc(int cause);
int  iDisableIntc(int cause);

int  AddDmacHandler(int channel, int (*handler)(int), int next);
int  AddDmacHandler2(int channel, int (*handler)(int, void *, void *), int next, void *arg);
int  RemoveDmacHandler(int channel, int hid);
int  EnableDmac(int channel);
int  DisableDmac(int channel);

/* Alarm API (15734 Hz NTSC HBlank ticks -> ~63.56 us per tick) */
int  SetAlarm(uint16_t time, void (*callback)(int, uint16_t, void *), void *arg);
int  iSetAlarm(uint16_t time, void (*callback)(int, uint16_t, void *), void *arg);
int  ReleaseAlarm(int aid);
int  iReleaseAlarm(int aid);

extern void *_gp;

/* Cache & Execution */
void FlushCache(int op);
void LoadExecPS2(const char *filename, int argc, char **argv);

typedef void (*sceDebugHandler)(uint32_t stat, uint32_t cause, uint32_t epc,
                                uint32_t bva, uint32_t bpa, u_long128 *gpr);
void SetDebugHandler(int code, sceDebugHandler handler);

#ifdef __cplusplus
}
#endif

#endif /* SCE_EEKERNEL_H */
