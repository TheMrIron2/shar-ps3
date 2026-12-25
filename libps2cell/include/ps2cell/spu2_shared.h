#ifndef PS2CELL_SPU2_SHARED_H
#define PS2CELL_SPU2_SHARED_H

#include <stdint.h>

/* Shared PPU (LP64) <-> SPE 0 (ILP32) control block for the 48-voice PS2 SPU2 synthesizer.
 * Strict ABI rules:
 *  - Fixed-width integer types ONLY (no pointers, no `long`).
 *  - All effective addresses stored as uint64_t (or 32-bit offsets inside spu2_ram_ea).
 *  - 128-byte aligned to match Cell cache lines and MFC DMA granularity. */

#define PS2_SPU2_CORES            2u
#define PS2_SPU2_VOICES_PER_CORE  24u
#define PS2_SPU2_TOTAL_VOICES     (PS2_SPU2_CORES * PS2_SPU2_VOICES_PER_CORE)
#define PS2_SPU2_OUTPUT_RATE_HZ   48000u
#define PS2_SPU2_BLOCK_SAMPLES    256u  /* LV2 audioPort native block size (5.33 ms) */
#define PS2_SPU2_VAG_BLOCK_BYTES  16u
#define PS2_SPU2_VAG_BLOCK_SAMPS  28u

/* Per-voice register & decoder state (64 bytes, naturally aligned) */
typedef struct __attribute__((aligned(16))) ps2_spu2_voice {
    uint32_t start_addr;    /* Byte offset into 2 MB virtual SPU2 RAM */
    uint32_t loop_addr;     /* Byte offset into 2 MB virtual SPU2 RAM */
    uint32_t cur_addr;      /* Current VAG block byte offset */
    uint32_t pitch;         /* 4.12 fixed point: 0x1000 = 48 kHz, 0x0800 = 24 kHz */

    int16_t  vol_left;      /* Signed 15-bit voice volume */
    int16_t  vol_right;
    uint16_t adsr1;
    uint16_t adsr2;

    uint32_t phase;         /* Fractional sample phase (12-bit frac) */
    uint32_t flags;         /* Active, reverb send, noise, loop seen, key-on/off */

    int32_t  s_1;           /* ADPCM history sample n-1 */
    int32_t  s_2;           /* ADPCM history sample n-2 */
    int32_t  env_level;     /* Current ADSR level (0..0x7FFF) */
    uint32_t env_state;     /* 0=Off, 1=Attack, 2=Decay, 3=Sustain, 4=Release */

    /* Lock-free PPU->SPE command counters & SPE->PPU playback telemetry (64 B total) */
    volatile uint32_t keyon_seq;  /* PPU increments on KeyOn */
    volatile uint32_t keyoff_seq; /* PPU increments on KeyOff */
    volatile uint32_t spu_nax;    /* SPE writes current VAG byte offset (SD_VA_NAX) */
    volatile uint32_t spu_endx;   /* SPE writes 1 when voice hits end block (SD_S_ENDX) */
} ps2_spu2_voice_t;

#define PS2_SPU2_VOICE_ACTIVE   (1u << 0)
#define PS2_SPU2_VOICE_KEYON    (1u << 1)
#define PS2_SPU2_VOICE_KEYOFF   (1u << 2)
#define PS2_SPU2_VOICE_REVERB   (1u << 3)
#define PS2_SPU2_VOICE_ENDX     (1u << 4)

typedef struct __attribute__((aligned(128))) ps2_spu2_shared {
    /* LV2 audioPort DMA targets (populated by PPU open_port) */
    uint64_t port_data_ea;
    uint64_t port_read_ea;
    uint64_t spu2_ram_ea;       /* 2 MB virtual SPU2 RAM in XDR (< 4 GiB, 128-B aligned) */
    uint32_t port_blocks;
    uint32_t master_vol_l;
    uint32_t master_vol_r;
    uint32_t reverb_mode[PS2_SPU2_CORES];

    /* Control / telemetry atomics */
    volatile uint32_t shutdown_req;
    volatile uint32_t cmd_seq;
    volatile uint32_t ack_seq;
    volatile uint32_t blocks_mixed;
    volatile uint32_t underruns;
    volatile uint32_t last_mix_ticks;
    uint32_t          _pad_hdr[22];

    /* 48 hardware voices (48 * 64 = 3072 bytes) */
    ps2_spu2_voice_t  voices[PS2_SPU2_TOTAL_VOICES];
} ps2_spu2_shared_t;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(ps2_spu2_voice_t) == 64, "ps2_spu2_voice_t must be exactly 64 bytes");
_Static_assert((sizeof(ps2_spu2_shared_t) % 128) == 0, "ps2_spu2_shared_t must be 128-byte aligned size");
#endif

/* Shared VAG ADPCM + PS2 Gaussian decoder API (compiled for both PPU host tests and SPE 0) */
#ifdef __cplusplus
extern "C" {
#endif

/* Decode one 16-byte Sony PS2 VAG ADPCM block into 28 signed 16-bit PCM samples.
 * Returns the VAG flags byte (bit 0 = loop end, bit 1 = loop repeat, bit 2 = loop start). */
uint8_t ps2_spu2_decode_vag_block(
    const uint8_t vag_block[PS2_SPU2_VAG_BLOCK_BYTES],
    int16_t       pcm_out[PS2_SPU2_VAG_BLOCK_SAMPS],
    int32_t      *hist_s1,
    int32_t      *hist_s2
);

/* Exact 512-entry PS2/PS1 SPU Gaussian 4-tap interpolation kernel.
 * `frac` is the 8-bit fractional index (0..255) from the 12-bit voice phase (phase >> 4) & 0xFF. */
int16_t ps2_spu2_gauss_interp(int16_t s0, int16_t s1, int16_t s2, int16_t s3, uint8_t frac);

#ifdef __cplusplus
}
#endif

#endif /* PS2CELL_SPU2_SHARED_H */
