#ifndef SCE_SIFDEV_H
#define SCE_SIFDEV_H

#ifdef __cplusplus
extern "C" {
#endif

int sceSifLoadModule(const char *filename, int args, const char *argp);
int sceSifLoadModuleBuffer(void *addr, int args, const char *argp);
int sceSifRebootIop(const char *img);
int sceSifSyncIop(void);

#ifdef __cplusplus
}
#endif

#endif /* SCE_SIFDEV_H */
