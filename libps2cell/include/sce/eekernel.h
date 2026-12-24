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

int  CreateThread(struct ThreadParam *param);
int  DeleteThread(int tid);
int  StartThread(int tid, void *arg);
void ExitThread(void);
void ExitDeleteThread(void);
int  GetThreadId(void);
int  ChangeThreadPriority(int tid, int prio);
int  RotateThreadReadyQueue(int prio);
int  SleepThread(void);
int  WakeupThread(int tid);
int  iWakeupThread(int tid);

int  CreateSema(struct SemaParam *param);
int  DeleteSema(int sid);
int  SignalSema(int sid);
int  iSignalSema(int sid);
int  WaitSema(int sid);
int  PollSema(int sid);
int  ReferSemaStatus(int sid, struct SemaParam *param);

void FlushCache(int op);
void LoadExecPS2(const char *filename, int argc, char **argv);

typedef void (*sceDebugHandler)(uint32_t stat, uint32_t cause, uint32_t epc,
                                uint32_t bva, uint32_t bpa, u_long128 *gpr);
void SetDebugHandler(int code, sceDebugHandler handler);

#ifdef __cplusplus
}
#endif

#endif /* SCE_EEKERNEL_H */
