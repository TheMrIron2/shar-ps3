#ifndef SCE_LIBMTAP_H
#define SCE_LIBMTAP_H

#ifdef __cplusplus
extern "C" {
#endif

int sceMtapInit(void);
int sceMtapPortOpen(int port);
int sceMtapPortClose(int port);
int sceMtapGetConnection(int port);

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBMTAP_H */
