/* Clean-Room SHAR Audio IOP RPC Bridge (src/shar_radsound_rpc.c).
 * Registers game-specific audio transfer (sid=0x11) and 48-voice SPU2 state
 * (sid=0x12) SIF RPC servers via libps2cell's generic ps2cell_iop_register_rpc()
 * interface, routing VAG uploads and voice commands directly to SPE 0 SPU2.
 *
 * Strictly lives in src/ (never inside libps2cell/) to preserve Invariant A. */

#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/spu2.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define AUDIO_LOAD_SID      0x00000011u
#define AUDIO_VOICE_SID     0x00000012u

#define LOAD_FNO_INIT       0x00u
#define LOAD_FNO_CLEAR      0x11u
#define LOAD_FNO_UPLOAD     0x12u
#define LOAD_FNO_VERIFY     0x13u

#define VOICE_FNO_INIT      0x00u
#define VOICE_FNO_SYNC      0x10u

#define VAG_FRAME_BYTES     16u
#define VAG_FLAG_END        0x01u
#define VAG_FLAG_LOOP       0x02u
#define VAG_FLAG_LOOP_START 0x04u

#define DIRTY_START_ADDR    0x01u
#define DIRTY_LOOP_ADDR     0x02u
#define DIRTY_PITCH         0x04u
#define DIRTY_VOL_L         0x08u
#define DIRTY_VOL_R         0x10u

static uint32_t g_xfer_iop_addr = 0u;
static uint32_t g_xfer_buf_size = 0u;
static int16_t  g_voice_vol_l[PS2_SPU2_TOTAL_VOICES];
static int16_t  g_voice_vol_r[PS2_SPU2_TOTAL_VOICES];
static uint32_t g_load_ops = 0u;
static uint32_t g_keyon_ops = 0u;

static void patch_vag_loop_flags(uint8_t *ch_buf, uint32_t total_buf_frames,
                                 uint32_t start_frame, uint32_t num_frames,
                                 uint32_t looping) {
    if (!ch_buf || num_frames == 0u) return;
    uint8_t loop_bit = looping ? VAG_FLAG_LOOP : 0x00u;
    if (start_frame == 0u) {
        ch_buf[1] = (uint8_t)(VAG_FLAG_LOOP_START | loop_bit);
    }
    if (start_frame + num_frames == total_buf_frames) {
        ch_buf[(num_frames - 1u) * VAG_FRAME_BYTES + 1u] = (uint8_t)(VAG_FLAG_END | loop_bit);
    }
}

static int rpc_audio_load(uint32_t sid, uint32_t fno,
                          void *send_buf, int send_size,
                          void *recv_buf, int recv_size,
                          void *userdata) {
    (void)sid;
    (void)userdata;
    const uint8_t *in  = (const uint8_t *)send_buf;
    uint8_t       *out = (uint8_t *)recv_buf;

    switch (fno) {
        case LOAD_FNO_INIT: {
            uint32_t xfer_sz = (in && send_size >= 8) ? ps2_rd_le32(in + 4) : 65536u;
            if (xfer_sz < 4096u) xfer_sz = 65536u;
            if (g_xfer_iop_addr == 0u) {
                g_xfer_iop_addr = ps2cell_iop_alloc(xfer_sz);
                g_xfer_buf_size = xfer_sz;
            }
            if (out && recv_size >= 8) {
                memset(out, 0, (size_t)recv_size);
                ps2_wr_le32(out + 0, (g_xfer_iop_addr != 0u) ? 1u : 0u);
                ps2_wr_le32(out + 4, g_xfer_iop_addr);
            }
            ps2cell_log("shar_audio: load server init (iop_buf=0x%08x, size=%u)\n",
                        g_xfer_iop_addr, g_xfer_buf_size);
            return 0;
        }

        case LOAD_FNO_CLEAR: {
            if (!in || send_size < 24) return 0;
            uint32_t spu_addr    = ps2_rd_le32(in + 0);
            uint32_t buf_frames  = ps2_rd_le32(in + 4);
            uint32_t start_frame = ps2_rd_le32(in + 8);
            uint32_t num_frames  = ps2_rd_le32(in + 12);
            uint32_t channels    = ps2_rd_le32(in + 16);
            uint32_t looping     = ps2_rd_le32(in + 20);
            if (channels == 0u || channels > 2u || num_frames == 0u) return 0;

            uint32_t ch_bytes = num_frames * VAG_FRAME_BYTES;
            uint32_t ch_stride = buf_frames * VAG_FRAME_BYTES;
            uint8_t *silent = (uint8_t *)calloc(1, ch_bytes);
            if (!silent) return 0;
            for (uint32_t f = 0; f < num_frames; ++f) {
                silent[f * VAG_FRAME_BYTES] = 0xC0u; /* Silent ADPCM shift/filter */
            }
            patch_vag_loop_flags(silent, buf_frames, start_frame, num_frames, looping);
            for (uint32_t c = 0; c < channels; ++c) {
                uint32_t dst = spu_addr + c * ch_stride + start_frame * VAG_FRAME_BYTES;
                ps2cell_spu2_upload_ram(dst, silent, ch_bytes);
            }
            free(silent);
            return 0;
        }

        case LOAD_FNO_UPLOAD: {
            if (!in || send_size < 28) return 0;
            uint32_t iop_addr    = ps2_rd_le32(in + 0);
            uint32_t spu_addr    = ps2_rd_le32(in + 4);
            uint32_t buf_frames  = ps2_rd_le32(in + 8);
            uint32_t start_frame = ps2_rd_le32(in + 12);
            uint32_t num_frames  = ps2_rd_le32(in + 16);
            uint32_t channels    = ps2_rd_le32(in + 20);
            uint32_t looping     = ps2_rd_le32(in + 24);
            if (channels == 0u || channels > 2u || num_frames == 0u) return 0;

            uint8_t *iop_ram = ps2cell_iop_ram_base();
            uint32_t iop_off = iop_addr & (PS2_IOP_RAM_SIZE - 1u);
            uint32_t src_bytes = num_frames * VAG_FRAME_BYTES * channels;
            if (!iop_ram || iop_off + src_bytes > PS2_IOP_RAM_SIZE) return 0;

            uint32_t ch_bytes  = num_frames * VAG_FRAME_BYTES;
            uint32_t ch_stride = buf_frames * VAG_FRAME_BYTES;

            if (channels == 1u) {
                uint8_t *tmp = (uint8_t *)malloc(ch_bytes);
                if (!tmp) return 0;
                memcpy(tmp, iop_ram + iop_off, ch_bytes);
                patch_vag_loop_flags(tmp, buf_frames, start_frame, num_frames, looping);
                ps2cell_spu2_upload_ram(spu_addr + start_frame * VAG_FRAME_BYTES, tmp, ch_bytes);
                free(tmp);
            } else {
                /* De-interleave alternating 16-byte stereo VAG frames into two SPU2 channel regions */
                uint8_t *ch0 = (uint8_t *)malloc(ch_bytes);
                uint8_t *ch1 = (uint8_t *)malloc(ch_bytes);
                if (ch0 && ch1) {
                    const uint8_t *src = iop_ram + iop_off;
                    for (uint32_t f = 0; f < num_frames; ++f) {
                        memcpy(ch0 + f * VAG_FRAME_BYTES, src + (f * 2u + 0u) * VAG_FRAME_BYTES, VAG_FRAME_BYTES);
                        memcpy(ch1 + f * VAG_FRAME_BYTES, src + (f * 2u + 1u) * VAG_FRAME_BYTES, VAG_FRAME_BYTES);
                    }
                    patch_vag_loop_flags(ch0, buf_frames, start_frame, num_frames, looping);
                    patch_vag_loop_flags(ch1, buf_frames, start_frame, num_frames, looping);
                    ps2cell_spu2_upload_ram(spu_addr + start_frame * VAG_FRAME_BYTES, ch0, ch_bytes);
                    ps2cell_spu2_upload_ram(spu_addr + ch_stride + start_frame * VAG_FRAME_BYTES, ch1, ch_bytes);
                }
                free(ch0);
                free(ch1);
            }

            g_load_ops++;
            if (g_load_ops <= 8u || (g_load_ops % 64u) == 0u) {
                ps2cell_log("shar_audio: VAG upload #%u (spu=0x%06x frames=%u/%u ch=%u loop=%u)\n",
                            g_load_ops, spu_addr, num_frames, buf_frames, channels, looping);
            }
            return 0;
        }

        case LOAD_FNO_VERIFY:
        default:
            return 0;
    }
}

static int rpc_audio_voice(uint32_t sid, uint32_t fno,
                           void *send_buf, int send_size,
                           void *recv_buf, int recv_size,
                           void *userdata) {
    (void)sid;
    (void)userdata;
    const uint8_t *in  = (const uint8_t *)send_buf;
    uint8_t       *out = (uint8_t *)recv_buf;

    if (fno == VOICE_FNO_INIT) {
        memset(g_voice_vol_l, 0, sizeof(g_voice_vol_l));
        memset(g_voice_vol_r, 0, sizeof(g_voice_vol_r));
        if (out && recv_size >= 4) {
            memset(out, 0, (size_t)recv_size);
            ps2_wr_le32(out + 0, 1u);
        }
        ps2cell_log("shar_audio: 48-voice SPU2 state server ready\n");
        return 0;
    }

    if (fno == VOICE_FNO_SYNC && in && send_size >= 788) {
        uint32_t stamp = ps2_rd_le32(in + 0);

        /* Extract dry & effect routing bitmasks (VMIXL/VMIXR/VMIXEL/VMIXER) when present */
        uint32_t mix_l[2] = { 0x00FFFFFFu, 0x00FFFFFFu };
        uint32_t mix_r[2] = { 0x00FFFFFFu, 0x00FFFFFFu };
        if (send_size >= 820) {
            mix_l[0] = ps2_rd_le32(in + 788) | ps2_rd_le32(in + 804);
            mix_l[1] = ps2_rd_le32(in + 792) | ps2_rd_le32(in + 808);
            mix_r[0] = ps2_rd_le32(in + 796) | ps2_rd_le32(in + 812);
            mix_r[1] = ps2_rd_le32(in + 800) | ps2_rd_le32(in + 816);
        }

        /* 1. Apply dirty voice parameters & routing mute masks across Core 0 (0..23) and Core 1 (24..47) */
        for (uint32_t v = 0; v < PS2_SPU2_TOTAL_VOICES; ++v) {
            const uint8_t *vp = in + 4u + v * 16u;
            uint16_t flags = ps2_rd_le16(vp + 6);
            uint32_t core  = (v >= 24u) ? 1u : 0u;
            uint32_t bit   = 1u << (v - core * 24u);

            if (flags & DIRTY_START_ADDR) {
                ps2cell_spu2_voice_set_start(v, ps2_rd_le32(vp + 8));
            }
            if (flags & DIRTY_LOOP_ADDR) {
                ps2cell_spu2_voice_set_loop(v, ps2_rd_le32(vp + 12));
            }
            if (flags & DIRTY_PITCH) {
                ps2cell_spu2_voice_set_pitch(v, (uint32_t)ps2_rd_le16(vp + 0));
            }
            if (flags & DIRTY_VOL_L) g_voice_vol_l[v] = (int16_t)ps2_rd_le16(vp + 2);
            if (flags & DIRTY_VOL_R) g_voice_vol_r[v] = (int16_t)ps2_rd_le16(vp + 4);

            int16_t eff_l = (mix_l[core] & bit) ? g_voice_vol_l[v] : 0;
            int16_t eff_r = (mix_r[core] & bit) ? g_voice_vol_r[v] : 0;
            ps2cell_spu2_voice_set_vol(v, eff_l, eff_r);
        }

        /* 2. Key-off before key-on (matches PS2 SPU2 hardware ordering) */
        uint32_t keyon[2]  = { ps2_rd_le32(in + 772), ps2_rd_le32(in + 776) };
        uint32_t keyoff[2] = { ps2_rd_le32(in + 780), ps2_rd_le32(in + 784) };

        for (uint32_t c = 0; c < 2u; ++c) {
            uint32_t ko = keyoff[c];
            for (uint32_t ch = 0; ch < 24u && ko; ++ch) {
                if (ko & (1u << ch)) {
                    ps2cell_spu2_voice_keyoff(c * 24u + ch);
                    ko &= ~(1u << ch);
                }
            }
        }
        for (uint32_t c = 0; c < 2u; ++c) {
            uint32_t kn = keyon[c];
            for (uint32_t ch = 0; ch < 24u && kn; ++ch) {
                if (kn & (1u << ch)) {
                    ps2cell_spu2_voice_keyon_current(c * 24u + ch);
                    g_keyon_ops++;
                    if (g_keyon_ops <= 8u || (g_keyon_ops % 64u) == 0u) {
                        ps2cell_log("shar_audio: voice keyon #%u (core=%u ch=%u)\n",
                                    g_keyon_ops, c, ch);
                    }
                    kn &= ~(1u << ch);
                }
            }
        }

        /* 3. Return live SPE 0 ENDX masks and NAX playback addresses */
        if (out && recv_size >= 204) {
            memset(out, 0, (size_t)recv_size);
            ps2_wr_le32(out + 0, stamp);
            ps2_wr_le32(out + 4, ps2cell_spu2_get_endx(0u));
            ps2_wr_le32(out + 8, ps2cell_spu2_get_endx(1u));
            for (uint32_t v = 0; v < PS2_SPU2_TOTAL_VOICES; ++v) {
                ps2_wr_le32(out + 12u + v * 4u, ps2cell_spu2_voice_get_nax(v));
            }
        }
        return 0;
    }

    return 0;
}

void shar_radsound_rpc_register(void) {
    g_xfer_iop_addr = 0u;
    g_xfer_buf_size = 0u;
    g_load_ops = 0u;
    g_keyon_ops = 0u;
    ps2cell_iop_register_rpc(AUDIO_LOAD_SID,  "SHAR_AUDIO_LOAD",  rpc_audio_load,  NULL);
    ps2cell_iop_register_rpc(AUDIO_VOICE_SID, "SHAR_AUDIO_VOICE", rpc_audio_voice, NULL);
}
