#ifndef SCE_EETYPES_H
#define SCE_EETYPES_H

#include <stdint.h>

typedef unsigned char      u_char;
typedef unsigned short     u_short;
typedef unsigned int       u_int;
typedef unsigned long      u_long;
typedef uint64_t           u_long64;
typedef int64_t            long64;

/* PS2 128-bit quadword type (16-byte aligned on Cell PPU/VMX) */
typedef struct __attribute__((aligned(16))) {
    uint64_t hi;
    uint64_t lo;
} u_long128;

typedef struct __attribute__((aligned(16))) {
    int64_t  hi;
    uint64_t lo;
} long128;

#endif /* SCE_EETYPES_H */
