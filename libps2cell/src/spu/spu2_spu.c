/* SPE 0 — Dedicated Real-Time 48-Voice PS2 SPU2 Synthesizer (48 kHz -> LV2 audioPort).
 * Strictly isolated from libspumars multi-millisecond jobs (MLAA, IPU, LZ). */

#include "ps2cell/spu2_shared.h"

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <sys/spu_thread.h>
#include <stdint.h>
#include <string.h>

#define DMA_TAG_CTRL  0u
#define DMA_TAG_VAG   1u
#define DMA_TAG_OUT   2u
#define SPU_TICKS_PER_US 80u

typedef struct spu_local_voice {
    uint32_t cur_addr;
    uint32_t loop_addr;
    uint32_t phase;
    int32_t  s_1;
    int32_t  s_2;
    uint32_t active;
    uint32_t endx;
    uint32_t last_keyon_seq;
    uint32_t last_keyoff_seq;
} spu_local_voice_t;

static ps2_spu2_shared_t g_sh __attribute__((aligned(128)));
static spu_local_voice_t g_loc[PS2_SPU2_TOTAL_VOICES];
static uint8_t           g_vag_buf[PS2_SPU2_VAG_BLOCK_BYTES] __attribute__((aligned(128)));
static int16_t           g_pcm_cache[PS2_SPU2_TOTAL_VOICES][PS2_SPU2_VAG_BLOCK_SAMPS + 4] __attribute__((aligned(16)));
static float             g_out_block[PS2_SPU2_BLOCK_SAMPLES * 2] __attribute__((aligned(128)));
static uint8_t           g_read_idx_buf[128] __attribute__((aligned(128)));

static void mfc_wait_tag(uint32_t tag) {
    mfc_write_tag_mask(1u << tag);
    mfc_read_tag_status_all();
}

static void spu_wait_us(uint32_t us) {
    uint32_t start = spu_read_decrementer();
    uint32_t ticks = us * SPU_TICKS_PER_US;
    while ((start - spu_read_decrementer()) < ticks) {
        /* Busy-wait on SPE decrementer (avoids hammering XDR/EIB bus) */
    }
}

static uint32_t read_port_block_index(uint64_t read_ea, uint32_t num_blocks) {
    uint64_t idx_aligned = read_ea & ~127ULL;
    uint32_t byte_ofs    = (uint32_t)(read_ea & 127ULL);
    mfc_get(g_read_idx_buf, idx_aligned, 128u, DMA_TAG_CTRL, 0, 0);
    mfc_wait_tag(DMA_TAG_CTRL);
    /* LV2 audioPort readIndex is a 64-bit big-endian counter in XDR RAM */
    uint64_t idx64 = 0;
    memcpy(&idx64, g_read_idx_buf + byte_ofs, sizeof(idx64));
    return (uint32_t)(idx64 % (uint64_t)num_blocks);
}

static void fetch_vag_block(uint64_t spu2_ram_ea, uint32_t offset, uint8_t out[16]) {
    uint32_t aligned_ofs = offset & ~15u;
    mfc_get(g_vag_buf, spu2_ram_ea + aligned_ofs, 16u, DMA_TAG_VAG, 0, 0);
    mfc_wait_tag(DMA_TAG_VAG);
    memcpy(out, g_vag_buf, 16u);
}

static void mix_block(uint64_t shared_ea) {
    memset(g_out_block, 0, sizeof(g_out_block));

    for (uint32_t v = 0; v < PS2_SPU2_TOTAL_VOICES; ++v) {
        ps2_spu2_voice_t  *vc  = &g_sh.voices[v];
        spu_local_voice_t *loc = &g_loc[v];

        int state_changed = 0;

        /* Latch lock-free KeyOff / KeyOn transitions from PPU.
         * Use PS2_SPU2_VOICE_ACTIVE to break ties when both KeyOn and KeyOff
         * occurred within a single 5.3ms block so KeyOn->KeyOff never resurrects a voice! */
        int got_keyoff = (vc->keyoff_seq != loc->last_keyoff_seq);
        int got_keyon  = (vc->keyon_seq  != loc->last_keyon_seq);
        if (got_keyoff) {
            loc->last_keyoff_seq = vc->keyoff_seq;
            if (!(vc->flags & PS2_SPU2_VOICE_ACTIVE)) {
                loc->active = 0u;
            }
            state_changed = 1;
        }
        if (got_keyon) {
            loc->last_keyon_seq = vc->keyon_seq;
            if (vc->flags & PS2_SPU2_VOICE_ACTIVE) {
                loc->cur_addr  = vc->start_addr & 0x1FFFF0u;
                loc->loop_addr = vc->loop_addr ? (vc->loop_addr & 0x1FFFF0u) : loc->cur_addr;
                loc->phase     = PS2_SPU2_VAG_BLOCK_SAMPS << 12;
                loc->s_1       = 0;
                loc->s_2       = 0;
                loc->active    = 1u;
                loc->endx      = 0u;
                memset(g_pcm_cache[v], 0, sizeof(g_pcm_cache[v]));
            } else {
                loc->active = 0u;
            }
            state_changed = 1;
        }

        if (!loc->active || vc->pitch == 0u) {
            if (state_changed) {
                size_t nax_ofs = (size_t)((uint8_t *)&vc->spu_nax - (uint8_t *)&g_sh);
                vc->spu_nax  = loc->cur_addr;
                vc->spu_endx = loc->endx;
                /* Both g_sh and shared_ea are 128-byte aligned -> low 4 bits match for 8-byte MFC DMA */
                mfc_put(&vc->spu_nax, shared_ea + nax_ofs, 8u, DMA_TAG_CTRL, 0, 0);
                mfc_wait_tag(DMA_TAG_CTRL);
            }
            continue;
        }
        /* PS2 SPU2 constant volume is 15-bit SIGNED in bits [14:0] (0x0000..0x3FFF = 0..+1.0,
         * 0x4000..0x7FFF = -1.0..0 phase-inverted surround). Sign-extend bit 14 so small
         * negative surround volumes (e.g. 0x7F5C = -164) don't blast at +200% full scale! */
        int16_t vl15 = (int16_t)((((uint16_t)vc->vol_left)  & 0x7FFFu) << 1) >> 1;
        int16_t vr15 = (int16_t)((((uint16_t)vc->vol_right) & 0x7FFFu) << 1) >> 1;
        float gain_l = ((float)vl15 / 16384.0f) * (1.0f / 32768.0f);
        float gain_r = ((float)vr15 / 16384.0f) * (1.0f / 32768.0f);

        for (uint32_t i = 0; i < PS2_SPU2_BLOCK_SAMPLES; ++i) {
            uint32_t samp_idx = loc->phase >> 12;
            while (samp_idx >= PS2_SPU2_VAG_BLOCK_SAMPS) {
                /* Shift last 4 samples for 4-tap Gaussian continuity */
                g_pcm_cache[v][0] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 0];
                g_pcm_cache[v][1] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 1];
                g_pcm_cache[v][2] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 2];
                g_pcm_cache[v][3] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 3];

                uint8_t blk[16];
                fetch_vag_block(g_sh.spu2_ram_ea, loc->cur_addr, blk);
                uint8_t flags = ps2_spu2_decode_vag_block(
                    blk, &g_pcm_cache[v][4], &loc->s_1, &loc->s_2);

                if (flags & 0x04u) {
                    loc->loop_addr = loc->cur_addr;
                }
                if (flags & 0x01u) {
                    loc->endx = 1u;
                    if (flags & 0x02u) {
                        loc->cur_addr = loc->loop_addr;
                    } else {
                        loc->active = 0u;
                        break;
                    }
                } else {
                    loc->cur_addr = (loc->cur_addr + 16u) & 0x1FFFFFu;
                }
                loc->phase -= (PS2_SPU2_VAG_BLOCK_SAMPS << 12);
                samp_idx = loc->phase >> 12;
            }
            if (!loc->active) {
                break;
            }
            uint8_t frac = (uint8_t)((loc->phase >> 4) & 0xFFu);
            int16_t s = ps2_spu2_gauss_interp(
                g_pcm_cache[v][samp_idx + 0],
                g_pcm_cache[v][samp_idx + 1],
                g_pcm_cache[v][samp_idx + 2],
                g_pcm_cache[v][samp_idx + 3],
                frac);
            float sf = (float)s;
            g_out_block[i * 2 + 0] += sf * gain_l;
            g_out_block[i * 2 + 1] += sf * gain_r;
            loc->phase += vc->pitch;
        }

        /* Write back ONLY spu_nax & spu_endx (8 bytes at +56 in voice struct; low 4 bits match!). */
        size_t nax_ofs = (size_t)((uint8_t *)&vc->spu_nax - (uint8_t *)&g_sh);
        vc->spu_nax  = loc->cur_addr;
        vc->spu_endx = loc->endx;
        mfc_put(&vc->spu_nax, shared_ea + nax_ofs, 8u, DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);
    }

    /* Soft-clamp final stereo mix to [-1.0, +1.0] for LV2 float audioPort */
    for (uint32_t i = 0; i < PS2_SPU2_BLOCK_SAMPLES * 2u; ++i) {
        float x = g_out_block[i];
        if (x >  1.0f) x =  1.0f;
        if (x < -1.0f) x = -1.0f;
        g_out_block[i] = x;
    }
}

int main(uint64_t arg0, uint64_t arg1, uint64_t arg2, uint64_t arg3) {
    (void)arg1;
    (void)arg2;
    (void)arg3;

    spu_write_decrementer(0xFFFFFFFFu);

    uint64_t shared_ea = arg0;
    uint32_t write_block = 0;
    int      ring_primed = 0;

    for (;;) {
        mfc_get(&g_sh, shared_ea, sizeof(g_sh), DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);

        if (g_sh.shutdown_req) {
            break;
        }
        if (g_sh.port_data_ea == 0 || g_sh.port_read_ea == 0 || g_sh.port_blocks == 0) {
            spu_wait_us(1000u);
            continue;
        }

        uint32_t read_block = read_port_block_index(g_sh.port_read_ea, g_sh.port_blocks);
        if (!ring_primed) {
            write_block = (read_block + 1u) % g_sh.port_blocks;
            ring_primed = 1;
        }

        uint32_t ahead = (write_block + g_sh.port_blocks - read_block) % g_sh.port_blocks;
        if (ahead > g_sh.port_blocks - 2u) {
            /* Port overtook us: snap ahead of read head */
            write_block = (read_block + 1u) % g_sh.port_blocks;
            ahead = 1u;
        }

        if (ahead < 2u) {
            mix_block(shared_ea);
            uint64_t dst_ea = g_sh.port_data_ea +
                (uint64_t)write_block * (PS2_SPU2_BLOCK_SAMPLES * 2u * sizeof(float));
            mfc_put(g_out_block, dst_ea, sizeof(g_out_block), DMA_TAG_OUT, 0, 0);
            mfc_wait_tag(DMA_TAG_OUT);

            write_block = (write_block + 1u) % g_sh.port_blocks;
            g_sh.blocks_mixed++;
            /* Write back ONLY blocks_mixed (4-byte naturally aligned) so we never clobber PPU voice updates */
            size_t bm_ofs = (size_t)((uint8_t *)&g_sh.blocks_mixed - (uint8_t *)&g_sh);
            mfc_put(&g_sh.blocks_mixed, shared_ea + (uint64_t)bm_ofs, sizeof(uint32_t), DMA_TAG_CTRL, 0, 0);
            mfc_wait_tag(DMA_TAG_CTRL);
        } else {
            spu_wait_us(500u);
        }
    }
    spu_thread_exit(0);
    return 0;
}
