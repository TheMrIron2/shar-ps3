#ifndef SCE_LIBMC_H
#define SCE_LIBMC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Memory Card file open flags (matching SCE libmc) */
#ifndef SCE_RDONLY
#define SCE_RDONLY   0x0001
#define SCE_WRONLY   0x0002
#define SCE_RDWR     0x0003
#define SCE_CREAT    0x0200
#define SCE_TRUNC    0x0400
#endif

#define sceMcTypeNoCard         0
#define sceMcTypePS1            1
#define sceMcTypePS2            2
#define sceMcTypePocket         3
#define sceMcTypePDA            3

#define sceMcResSucceed         0
#define sceMcResChangedCard    -1
#define sceMcResNoFormat       -2
#define sceMcResFullDevice     -3
#define sceMcResNoEntry        -4
#define sceMcResDeniedPermit   -5
#define sceMcResNotEmpty       -6
#define sceMcResUpLimitHandle  -7
#define sceMcResFailReplace    -8

#define sceMcFileAttrReadable   0x0001
#define sceMcFileAttrWriteable  0x0002
#define sceMcFileAttrExecutable 0x0004
#define sceMcFileAttrDupProhibit 0x0008
#define sceMcFileAttrFile       0x0010
#define sceMcFileAttrSubdir     0x0020
#define sceMcFileCreateDir      0x0040
#define sceMcFileAttrClosed     0x0080
#define sceMcFileCreateFile     0x0200
#define sceMcFileAttrPDAExec    0x0800
#define sceMcFileAttrPS1        0x1000

#define sceMcFuncNoCardInfo     1
#define sceMcFuncNoOpen         2
#define sceMcFuncNoClose        3
#define sceMcFuncNoSeek         4
#define sceMcFuncNoRead         5
#define sceMcFuncNoWrite        6
#define sceMcFuncNoFlush        10
#define sceMcFuncNoMkdir        11
#define sceMcFuncNoChdir        12
#define sceMcFuncNoGetDir       13
#define sceMcFuncNoFileInfo     14
#define sceMcFuncNoDelete       15
#define sceMcFuncNoFormat       16
#define sceMcFuncNoUnformat     17
#define sceMcFuncNoEntSpace     18
#define sceMcFuncNoRename       19

typedef struct {
    struct {
        unsigned char Resv2;
        unsigned char Sec;
        unsigned char Min;
        unsigned char Hour;
        unsigned char Day;
        unsigned char Month;
        unsigned short Year;
    } _Create;
    struct {
        unsigned char Resv2;
        unsigned char Sec;
        unsigned char Min;
        unsigned char Hour;
        unsigned char Day;
        unsigned char Month;
        unsigned short Year;
    } _Modify;
    unsigned int FileSizeByte;
    unsigned short AttrFile;
    unsigned short Reserve1;
    unsigned int Reserve2;
    unsigned int PdaAplNo;
    unsigned char EntryName[32];
} sceMcTblGetDir __attribute__((aligned(64)));

typedef int sceMcIconIVECTOR[4];
typedef float sceMcIconFVECTOR[4];

typedef struct {
    unsigned char  Head[4];
    unsigned short Reserv1;
    unsigned short OffsLF;
    unsigned int   Reserv2;
    unsigned int   TransRate;
    sceMcIconIVECTOR BgColor[4];
    sceMcIconFVECTOR LightDir[3];
    sceMcIconFVECTOR LightColor[3];
    sceMcIconFVECTOR Ambient;
    unsigned char  TitleName[68];
    unsigned char  FnameView[64];
    unsigned char  FnameCopy[64];
    unsigned char  FnameDel[64];
    unsigned char  Reserve3[512];
} sceMcIconSys;

int sceMcInit(void);
int sceMcGetInfo(int port, int slot, int *type, int *free_clusters, int *format);
int sceMcOpen(int port, int slot, const char *name, int mode);
int sceMcClose(int fd);
int sceMcSeek(int fd, int offset, int origin);
int sceMcRead(int fd, void *buff, int size);
int sceMcWrite(int fd, const void *buff, int size);
int sceMcFlush(int fd);
int sceMcMkdir(int port, int slot, const char *name);
int sceMcChdir(int port, int slot, const char *name, char *pwd);
int sceMcGetDir(int port, int slot, const char *name, unsigned int mode,
                int maxent, sceMcTblGetDir *table);
int sceMcSetFileInfo(int port, int slot, const char *name, const char *info, unsigned int valid);
int sceMcDelete(int port, int slot, const char *name);
int sceMcFormat(int port, int slot);
int sceMcUnformat(int port, int slot);
int sceMcGetEntSpace(int port, int slot, const char *path);
int sceMcRename(int port, int slot, const char *org, const char *new_name);
int sceMcGetSlotMax(int port);
int sceMcSync(int mode, int *cmd, int *result);

/* Set the host/PS3 directory backing virtual PS2 Memory Card slot (port, slot). */
void ps2cell_mc_set_root(const char *root_dir);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBMC_H */
