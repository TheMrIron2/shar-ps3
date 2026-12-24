/* SPE 0 — Dedicated Real-Time 48-Voice PS2 SPU2 Synthesizer (48 kHz -> LV2 audioPort).
 * Strictly isolated from libspumars multi-millisecond jobs (MLAA, IPU, LZ). */

#include "ps2cell/spu2_shared.h"

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <stdint.h>
#include <string.h>

#define DMA_TAG_CTRL  0u
#define DMA_TAG_VAG   1u
#define DMA_TAG_OUT   2u

static ps2_spu2_shared_t g_sh __attribute__((aligned(128)));
static uint8_t           g_vag_buf[PS2_SPU2_VAG_BLOCK_BYTES] __attribute__((aligned(128)));
static int16_t           g_pcm_cache[PS2_SPU2_TOTAL_VOICES][PS2_SPU2_VAG_BLOCK_SAMPS + 4] __attribute__((aligned(16)));
static float             g_out_block[PS2_SPU2_BLOCK_SAMPLES * 2] __attribute__((aligned(128)));
static uint32_t          g_read_idx_buf[32] __attribute__((aligned(128)));

static void mfc_wait_tag(uint32_t tag) {
    mfc_write_tag_mask(1u << tag);
    mfc_read_tag_status_all();
}

static void fetch_vag_block(uint64_t spu2_ram_ea, uint32_t offset, uint8_t out[16]) {
    uint32_t aligned_ofs = offset & ~15u;
    mfc_get(g_vag_buf, spu2_ram_ea + aligned_ofs, 16u, DMA_TAG_VAG, 0, 0);
    mfc_wait_tag(DMA_TAG_VAG);
    memcpy(out, g_vag_buf, 16u);
}

static void mix_block(void) {
    memset(g_out_block, 0, sizeof(g_out_block));

    for (uint32_t v = 0; v < PS2_SPU2_TOTAL_VOICES; ++v) {
        ps2_spu2_voice_t *vc = &g_sh.voices[v];
        if (!(vc->flags & PS2_SPU2_VOICE_ACTIVE) || vc->pitch == 0) {
            continue;
        }
        float gain_l = ((float)vc->vol_left  / 32768.0f) * (1.0f / 32768.0f);
        float gain_r = ((float)vc->vol_right / 32768.0f) * (1.0f / 32768.0f);

        for (uint32_t i = 0; i < PS2_SPU2_BLOCK_SAMPLES; ++i) {
            uint32_t samp_idx = vc->phase >> 12;
            while (samp_idx >= PS2_SPU2_VAG_BLOCK_SAMPS) {
                /* Shift last 4 samples for 4-tap Gaussian continuity */
                g_pcm_cache[v][0] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 0];
                g_pcm_cache[v][1] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 1];
                g_pcm_cache[v][2] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 2];
                g_pcm_cache[v][3] = g_pcm_cache[v][PS2_SPU2_VAG_BLOCK_SAMPS + 3];

                uint8_t blk[16];
                fetch_vag_block(g_sh.spu2_ram_ea, vc->cur_addr, blk);
                uint8_t flags = ps2_spu2_decode_vag_block(
                    blk, &g_pcm_cache[v][4], &vc->s_1, &vc->s_2);

                if (flags & 0x04u) {
                    vc->loop_addr = vc->cur_addr;
                }
                if (flags & 0x01u) {
                    if (flags & 0x02u) {
                        vc->cur_addr = vc->loop_addr;
                    } else {
                        vc->flags &= ~PS2_SPU2_VOICE_ACTIVE;
                        vc->flags |= PS2_SPU2_VOICE_ENDX;
                        break;
                    }
                } else {
                    vc->cur_addr = (vc->cur_addr + 16u) & 0x1FFFFFu;
                }
                vc->phase -= (PS2_SPU2_VAG_BLOCK_SAMPS << 12);
                samp_idx = vc->phase >> 12;
            }
            if (!(vc->flags & PS2_SPU2_VOICE_ACTIVE)) {
                break;
            }
            uint8_t frac = (uint8_t)((vc->phase >> 4) & 0xFFu);
            int16_t s = ps2_spu2_gauss_interp(
                g_pcm_cache[v][samp_idx + 0],
                g_pcm_cache[v][samp_idx + 1],
                g_pcm_cache[v][samp_idx + 2],
                g_pcm_cache[v][samp_idx + 3],
                frac);
            float sf = (float)s;
            g_out_block[i * 2 + 0] += sf * gain_l;
            g_out_block[i * 2 + 1] += sf * gain_r;
            vc->phase += vc->pitch;
        }
    }
}

int main(uint64_t arg0, uint64_t arg1, uint64_t arg2, uint64_t arg3) {
    (void)arg1;
    (void)arg2;
    (void)arg3;

    uint64_t shared_ea = arg0;
    uint32_t write_block = 0;

    for (;;) {
        mfc_get(&g_sh, shared_ea, sizeof(g_sh), DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);

        if (g_sh.shutdown_req) {
            break;
        }
        if (g_sh.port_data_ea == 0 || g_sh.port_blocks == 0) {
            /* Idle wait for inbound mailbox wake-up */
            (void)spu_read_in_mbox();
            continue;
        }

        /* Read LV2 audioPort hardware read index */
        uint64_t idx_aligned = g_sh.port_read_ea & ~127ULL;
        uint32_t idx_ofs = (uint32_t)(g_sh.port_read_ea & 127ULL) >> 2;
        mfc_get(g_read_idx_buf, idx_aligned, 128u, DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);
        uint32_t read_block = g_read_idx_buf[idx_ofs];

        uint32_t ahead = (write_block - read_block) % g_sh.port_blocks;
        if (ahead < 2u) {
            mix_block();
            uint64_t dst_ea = g_sh.port_data_ea +
                (uint64_t)write_block * (PS2_SPU2_BLOCK_SAMPLES * 2u * sizeof(float));
            mfc_put(g_out_block, dst_ea, sizeof(g_out_block), DMA_TAG_OUT, 0, 0);
            mfc_wait_tag(DMA_TAG_OUT);

            write_block = (write_block + 1u) % g_sh.port_blocks;
            g_sh.blocks_mixed++;
            mfc_put(&g_sh, shared_ea, sizeof(g_sh), DMA_TAG_CTRL, 0, 0);
            mfc_wait_tag(DMA_TAG_CTRL);
        }
    }
    return 0;
}
