#ifndef PS2CELL_H
#define PS2CELL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Execution mode for libps2cell SPE and RSX allocation.
 * - PS2CELL_MODE_TIER1_UNIVERSAL: Dedicated SPE 1 (DMAC/VIF1/VU1) + SPE 2 (GIF/GS FE),
 *   SPE 3-5 shared pool (3-SPE MLAA / IPU MPEG-2 / async LZ).
 * - PS2CELL_MODE_TIER2_NATIVE: Bypass VIF1/VU1/GS on SPE 1-2, expanding shared worker
 *   pool to SPE 1-5 (4-SPE MLAA + async asset/decompression workers).
 * In BOTH modes, SPE 0 is strictly reserved for real-time 48 kHz SPU2 audio. */
typedef enum ps2cell_mode {
    PS2CELL_MODE_TIER1_UNIVERSAL = 0,
    PS2CELL_MODE_TIER2_NATIVE    = 1
} ps2cell_mode_t;

typedef struct ps2cell_config {
    ps2cell_mode_t mode;
    uint32_t       ee_arena_bytes;   /* Default: 32 MB (0 -> 32 MiB) */
    const char    *iso_path;         /* Optional PS2 ISO9660 image path */
    const char    *hdd_root;         /* Optional extracted HDD asset root */
    const char    *udp_log_host;     /* Optional UDP telemetry target IPv4 */
    uint16_t       udp_log_port;     /* Optional UDP telemetry port (0 = disabled) */
} ps2cell_config_t;

/* Initialize / tear down libps2cell subsystems (memory arena, timers, IOP RPC, CDVD, OS). */
int  ps2cell_init(const ps2cell_config_t *cfg);
void ps2cell_shutdown(void);

/* Poll OS / XMB callbacks (PS-button exit). Returns false once exit is requested. */
bool ps2cell_poll_system(void);
/* Request a clean shutdown and return to XMB (e.g. from the overlay menu). */
void ps2cell_request_exit(void);

/* High-resolution monotonic timebase (CELL_TB_BUG safe on Cell PPU). */
uint64_t ps2cell_ticks(void);
uint64_t ps2cell_timebase_hz(void);
uint64_t ps2cell_time_us(void);

/* Logging (routes to stdout on host, and optionally UDP telemetry with sin_len set on PS3). */
void ps2cell_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* Raise an EE hardware interrupt cause synchronously (e.g. INTC_VIF1 on VIFcode I-bit). */
void ps2cell_intc_raise(int cause);

/* Full 64-bit PPC64 ELFv1 cooperative fiber context switch (saves r14-r31, r2, CR, LR).
 * Safe on both Linux PPC64 QEMU and PS3 Cell PPU (avoids stock newlib 32-bit setjmp bug). */
void ps2cell_fiber_switch(uint32_t *old_sp, uint32_t *old_pc, uint32_t new_sp, uint32_t new_pc);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_H */
