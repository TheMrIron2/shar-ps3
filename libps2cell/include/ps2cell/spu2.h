#ifndef PS2CELL_SPU2_H
#define PS2CELL_SPU2_H

#include "ps2cell/spu2_shared.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Public PPU API for libps2cell's dedicated SPE 0 48-voice PS2 SPU2 synthesizer.
 * Streams native 48 kHz PCM directly into PS3 LV2 audioPort (zero sample-rate conversion). */

int      ps2cell_spu2_init(void);
void     ps2cell_spu2_shutdown(void);

/* Upload VAG ADPCM data into the 2 MB virtual SPU2 RAM at byte offset `spu2_addr`. */
int      ps2cell_spu2_upload_ram(uint32_t spu2_addr, const void *src, size_t bytes);
uint8_t *ps2cell_spu2_ram_base(void);

/* Trigger / release one of the 48 SPU2 hardware voices (core 0: 0..23, core 1: 24..47). */
int      ps2cell_spu2_voice_keyon(uint32_t voice, uint32_t start_addr, uint32_t pitch,
                                  int16_t vol_l, int16_t vol_r);
void     ps2cell_spu2_voice_keyoff(uint32_t voice);

/* Telemetry */
uint32_t ps2cell_spu2_blocks_mixed(void);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_SPU2_H */
