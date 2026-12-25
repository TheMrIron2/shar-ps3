/* P2 PS3 Hardware Showcase Smoke Test for libps2cell (compiles via ppu-gcc + spu-gcc + rsx-cgc + PSL1GHT).
 * Exercises the FULL clean-room PS2-to-PS3 hardware path:
 *   - 32-bit EE arena (< 0xC0000000) & SPE 0 48-voice SPU2 audio synth (48 kHz LV2 audioPort)
 *   - Tiled 64-line-padded 1080p/720p RSX + ZCull + 64 MB Main-Mem texture pool + NV40 GS shaders
 *   - Live per-frame PS2 DMAC Ch1 -> VIF1 -> Binary VU1 -> XGKICK -> GIF -> GS -> RSX triangle! */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "ps2cell/rsxcmd.h"
#include "ps2cell/spu2.h"
#include "sce/libdma.h"
#include "sce/libpad.h"

#include <math.h>
#include <string.h>

#if defined(PS2CELL_PS3)
#include <sys/process.h>
/* Mandatory PS3 LV2 process header (1 MB PPU stack, 1 MB malloc pages, PT_PROC_PARAM) */
SYS_PROCESS_PARAM(1001, 0x100000);
#endif

extern const uint8_t vif_vu1_spu_elf[];

static void emit_vu1(uint32_t *out_le, uint32_t up, uint32_t lo) {
    ps2_wr_le32(&out_le[0], lo);
    ps2_wr_le32(&out_le[1], up);
}

/* Submit a live rotating triangle through the full PS2 DMAC->VIF1->VU1->XGKICK->GIF->GS->RSX pipeline! */
static void submit_ps2_vu1_triangle(float angle) {
    static uint32_t vu_prog_le[20];
    static int prog_uploaded = 0;

    uint32_t pkt[128];
    uint32_t w = 0;

    if (!prog_uploaded) {
        uint32_t pc = 0;
        const uint32_t VU_UP_NOP = 0x000002FFu;
        const uint32_t VU_LO_NOP = 0x8000033Cu;
        /* Binary VU1 microprogram: load 3 float verts Data[0..2], FTOI4 -> Data[12,14,16], XGKICK 10 */
        emit_vu1(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x00u << 25) | (0xFu << 21) | (1u << 16) | 0u);
        emit_vu1(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x00u << 25) | (0xFu << 21) | (2u << 16) | 1u);
        emit_vu1(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x00u << 25) | (0xFu << 21) | (3u << 16) | 2u);
        emit_vu1(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x08u << 25) | (2u << 16) | 10u);
        emit_vu1(&vu_prog_le[pc++ * 2], (0xEu << 21) | (1u << 16) | (1u << 11) | (0x05u << 6) | 0x3Du, VU_LO_NOP);
        emit_vu1(&vu_prog_le[pc++ * 2], (0xEu << 21) | (2u << 16) | (2u << 11) | (0x05u << 6) | 0x3Du,
                                        (0x01u << 25) | (0xFu << 21) | (1u << 11) | 12u);
        emit_vu1(&vu_prog_le[pc++ * 2], (0xEu << 21) | (3u << 16) | (3u << 11) | (0x05u << 6) | 0x3Du,
                                        (0x01u << 25) | (0xFu << 21) | (2u << 11) | 14u);
        emit_vu1(&vu_prog_le[pc++ * 2], (1u << 30) | VU_UP_NOP,
                                        (0x01u << 25) | (0xFu << 21) | (3u << 11) | 16u);
        emit_vu1(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x40u << 25) | (2u << 11) | (0x1Au << 6) | 0x3Cu);

        ps2_wr_le32(&pkt[w++], (0x4Au << 24) | (pc << 16) | 0u);
        memcpy(&pkt[w], vu_prog_le, pc * 8u);
        w += pc * 2u;
        prog_uploaded = 1;
    }

    float cx = 320.0f, cy = 224.0f, rad = 140.0f;
    float verts[12];
    for (int k = 0; k < 3; ++k) {
        float a = angle + (float)k * 2.0943951f;
        verts[k * 4 + 0] = cx + cosf(a) * rad;
        verts[k * 4 + 1] = cy + sinf(a) * rad;
        verts[k * 4 + 2] = 8000000.0f;
        verts[k * 4 + 3] = 0.0f;
    }

    ps2_wr_le32(&pkt[w++], (0x01u << 24) | (1u << 8) | 1u);
    ps2_wr_le32(&pkt[w++], (0x6Cu << 24) | (3u << 16) | 0u);
    for (int k = 0; k < 12; ++k) {
        uint32_t bits;
        memcpy(&bits, &verts[k], 4);
        ps2_wr_le32(&pkt[w++], bits);
    }

    ps2_wr_le32(&pkt[w++], (0x6Cu << 24) | (1u << 16) | 10u);
    uint64_t gtag_lo = (3ULL) | (1ULL << 15) | (1ULL << 46) | (3ULL << 47) | (0ULL << 58) | (2ULL << 60);
    uint64_t gtag_hi = 0x51ULL; /* RGBAQ + XYZ2 */
    ps2_wr_le32(&pkt[w++], (uint32_t)(gtag_lo & 0xFFFFFFFFu));
    ps2_wr_le32(&pkt[w++], (uint32_t)(gtag_lo >> 32));
    ps2_wr_le32(&pkt[w++], (uint32_t)(gtag_hi & 0xFFFFFFFFu));
    ps2_wr_le32(&pkt[w++], (uint32_t)(gtag_hi >> 32));

    ps2_wr_le32(&pkt[w++], (0x01u << 24) | (1u << 8) | 2u);
    ps2_wr_le32(&pkt[w++], (0x6Eu << 24) | (3u << 16) | (1u << 14) | 11u);
    ps2_wr_le32(&pkt[w++], 0x80000080u); /* PS2 Red (0x80 = 1.0) */
    ps2_wr_le32(&pkt[w++], 0x80008000u); /* PS2 Green */
    ps2_wr_le32(&pkt[w++], 0x80800000u); /* PS2 Blue */

    ps2_wr_le32(&pkt[w++], (0x14u << 24) | 0u); /* MSCAL 0 */
    while (w & 3u) ps2_wr_le32(&pkt[w++], 0u);

    sceDmaChan *ch1 = sceDmaGetChan(SCE_DMA_VIF1);
    sceDmaSendN(ch1, pkt, (int)(w / 4u));
}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    ps2cell_config_t cfg = {
        .mode           = PS2CELL_MODE_TIER1_UNIVERSAL,
        .ee_arena_bytes = PS2_EE_RAM_SIZE_DEFAULT,
        .iso_path       = "/dev_hdd0/game/SHAR00001/USRDIR/disc.iso",
        .hdd_root       = "/dev_hdd0/game/SHAR00001/USRDIR",
#ifdef PS2CELL_LOG_IP
        .udp_log_host   = PS2CELL_LOG_IP,
        .udp_log_port   = 18194u
#else
        .udp_log_host   = NULL,
        .udp_log_port   = 0
#endif
    };

    if (ps2cell_init(&cfg) != 0) return 1;

    int rsx_ok  = ps2cell_rsxcmd_selftest();
    ps2cell_log("smoke: rsxcmd=%d, starting spu2...\n", rsx_ok);
    int spu2_ok = ps2cell_spu2_init();
    ps2cell_log("smoke: spu2=%d, starting gfx...\n", spu2_ok);
    int gfx_ok  = ps2cell_gfx_init();
    ps2cell_log("smoke: gfx=%d, starting rsx...\n", gfx_ok);
    int disp_ok = ps2cell_rsx_init(0u, 0u);
    ps2cell_rsx_attach_gs(ps2cell_get_gs());
    sceDmaReset(0);

    /* Measure Cell PPU register/memory models (STATIC_RECOMP_FEASIBILITY.md Section 9) */
    ps2_recomp_bench_result_t bench;
    ps2cell_recomp_run_microbench(500000u, &bench);
    double tb_ms = 1000.0 / (double)ps2cell_timebase_hz();
    ps2cell_log("recomp_bench (500k): ctx_le=%.2f ms, local_le=%.2f ms (%.2fx), local_rev=%.2f ms (%.2fx) [chk=%08x/%08x/%08x]\n",
                (double)bench.ticks_ctx_le * tb_ms,
                (double)bench.ticks_local_le * tb_ms,
                bench.ticks_local_le ? (double)bench.ticks_ctx_le / (double)bench.ticks_local_le : 0.0,
                (double)bench.ticks_local_rev * tb_ms,
                bench.ticks_local_rev ? (double)bench.ticks_ctx_le / (double)bench.ticks_local_rev : 0.0,
                bench.checksum_ctx_le, bench.checksum_local_le, bench.checksum_local_rev);

    ps2cell_log("ps2cell P2 showcase: ee=%p spu2=%d vif_spu=%p rsxcmd=%d gfx=%d rsx=%d\n",
                (void *)ps2cell_ee_ram_base(), spu2_ok, (const void *)vif_vu1_spu_elf,
                rsx_ok, gfx_ok, disp_ok);

    /* Render continuously at 60 FPS until PS-button XMB exit or START button pressed */
    unsigned char pad_buf[32];
    for (uint32_t f = 0; ps2cell_poll_system(); ++f) {
        if (scePadRead(0, 0, pad_buf) >= 4) {
            /* Active-low PS2 START bit (bit 3 of byte 2) */
            if ((pad_buf[2] & (1u << 3)) == 0u) {
                break;
            }
        }
        ps2cell_rsx_begin_frame(0xFF141C2Cu);
        submit_ps2_vu1_triangle((float)f * 0.03f);
        ps2cell_rsx_end_frame_and_flip();
        if (f == 0u || f == 1u || f == 60u) {
            ps2cell_log("smoke: rendered frame %u ok\n", (unsigned)f);
        }
    }

    ps2cell_rsx_shutdown();
    ps2cell_gfx_shutdown();
    ps2cell_spu2_shutdown();
    ps2cell_shutdown();
    return (rsx_ok == 0 && gfx_ok == 0 && disp_ok == 0) ? 0 : 2;
}
