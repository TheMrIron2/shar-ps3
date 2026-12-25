/* SPE 1 — Dedicated Tier 1 PS2 VIF1 + Binary VU1 Microcode Executor.
 * Permanently pins all 16 KB VU1 Code Mem + 16 KB VU1 Data Mem inside SPE 1's
 * 256 KB Local Store (zero XDR latency during VU1 execution!), compiles directly
 * against libps2cell's clean-room vu1_exec.c via spu-gcc! */

#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/vif_shared.h"

#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <sys/spu_thread.h>
#include <stdint.h>
#include <string.h>

#define DMA_TAG_CTRL 0u
#define DMA_TAG_IN   1u
#define DMA_TAG_OUT  2u
#define VIF_CHUNK_BYTES 4096u

static ps2_vif_shared_t g_sh __attribute__((aligned(128)));
static ps2_vu1_t        g_vu1 __attribute__((aligned(128)));
static uint8_t          g_in_buf[VIF_CHUNK_BYTES] __attribute__((aligned(128)));
static uint8_t          g_gif_out_buf[16384u] __attribute__((aligned(128)));

static void mfc_wait_tag(uint32_t tag) {
    mfc_write_tag_mask(1u << tag);
    mfc_read_tag_status_all();
}

static void spu_xgkick_cb(ps2_vu1_t *vu, uint32_t qword_addr, void *user) {
    (void)user;
    /* Pack active XGKICK GIF packet (up to 16 KB) from VU1 LS data -> XDR output ring */
    uint32_t base = qword_addr & (PS2_VU1_DATA_QWORDS - 1u);
    uint32_t max_qws = PS2_VU1_DATA_QWORDS - base;
    if (max_qws > 1024u) max_qws = 1024u;

    /* Scan GIFtags to find EOP packet length so we DMA only exact active quadwords */
    uint32_t q = 0;
    while (q < max_qws) {
        uint32_t w0 = vu->data[base + q].u[0];
        uint32_t w1 = vu->data[base + q].u[1];
        uint32_t nloop = w0 & 0x7FFFu;
        uint32_t eop   = (w0 >> 15) & 1u;
        uint32_t flg   = (w1 >> 26) & 3u;
        uint32_t nreg  = (w1 >> 28) & 0xFu;
        if (nreg == 0u) nreg = 16u;
        q++;
        if (flg == 0u)      q += nloop * nreg;
        else if (flg == 1u) q += (nloop * nreg + 1u) >> 1;
        else                q += nloop;
        if (eop) break;
    }
    if (q > max_qws) q = max_qws;
    uint32_t bytes = q * 16u;
    if (bytes == 0u || bytes > sizeof(g_gif_out_buf) || g_sh.out_gif_ea == 0ULL) return;

    /* Convert SPE big-endian VU1 data quadwords -> LE GIF stream for host/GS parser */
    for (uint32_t i = 0; i < q; ++i) {
        for (int lane = 0; lane < 4; ++lane) {
            ps2_wr_le32(g_gif_out_buf + i * 16u + (uint32_t)lane * 4u,
                        vu->data[base + i].u[lane]);
        }
    }

    uint32_t ring_ofs = g_sh.out_head % g_sh.out_gif_size;
    if (ring_ofs + bytes <= g_sh.out_gif_size) {
        mfc_put(g_gif_out_buf, g_sh.out_gif_ea + ring_ofs, bytes, DMA_TAG_OUT, 0, 0);
        mfc_wait_tag(DMA_TAG_OUT);
    }
    g_sh.out_head += bytes;
    g_sh.xgkicks_done++;
}

/* Minimal SPE-local VIF1 command dispatch (MPG + UNPACK V4-32 + MSCAL/MSCNT) */
static void spu_process_vif_words(const uint32_t *words_le, uint32_t count) {
    uint32_t i = 0;
    while (i < count) {
        uint32_t code = ps2_rd_le32(&words_le[i++]);
        uint32_t cmd  = (code >> 24) & 0x7Fu;
        uint32_t num  = (code >> 16) & 0xFFu;
        uint32_t imm  = code & 0xFFFFu;

        if (cmd == 0x4Au) { /* MPG */
            uint32_t insns = (num == 0u) ? 256u : num;
            if (i + insns * 2u <= count) {
                ps2_vu1_load_code(&g_vu1, imm & 0x7FFu, words_le + i, insns);
                i += insns * 2u;
            }
        } else if (cmd == 0x14u || cmd == 0x15u) { /* MSCAL / MSCALF */
            ps2_vu1_run(&g_vu1, (uint16_t)(imm & 0x7FFu), 200000u);
        } else if (cmd == 0x17u) { /* MSCNT */
            ps2_vu1_run(&g_vu1, g_vu1.pc, 200000u);
        } else if ((cmd & 0x6Fu) == 0x6Cu) { /* UNPACK V4-32 fast-path */
            uint32_t qws = (num == 0u) ? 256u : num;
            uint32_t addr = imm & 0x3FFu;
            for (uint32_t q = 0; q < qws && (i + 4u) <= count; ++q) {
                uint32_t dst = (addr + q) & 0x3FFu;
                for (int l = 0; l < 4; ++l) {
                    g_vu1.data[dst].u[l] = ps2_rd_le32(&words_le[i++]);
                }
            }
        }
    }
}

int main(uint64_t arg0, uint64_t arg1, uint64_t arg2, uint64_t arg3) {
    (void)arg1; (void)arg2; (void)arg3;
    uint64_t shared_ea = arg0;

    ps2_vu1_init(&g_vu1, spu_xgkick_cb, NULL);

    for (;;) {
        mfc_get(&g_sh, shared_ea, sizeof(g_sh), DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);

        if (g_sh.shutdown_req) {
            break;
        }
        uint32_t avail = g_sh.in_head - g_sh.in_tail;
        if (avail == 0u || g_sh.in_ring_ea == 0ULL || g_sh.in_ring_size == 0u) {
            (void)spu_read_in_mbox();
            continue;
        }

        uint32_t chunk = (avail > VIF_CHUNK_BYTES) ? VIF_CHUNK_BYTES : avail;
        uint32_t ring_ofs = g_sh.in_tail % g_sh.in_ring_size;
        if (ring_ofs + chunk > g_sh.in_ring_size) {
            chunk = g_sh.in_ring_size - ring_ofs;
        }
        chunk &= ~15u; /* 16-byte MFC DMA alignment */
        if (chunk == 0u) continue;

        mfc_get(g_in_buf, g_sh.in_ring_ea + ring_ofs, chunk, DMA_TAG_IN, 0, 0);
        mfc_wait_tag(DMA_TAG_IN);

        spu_process_vif_words((const uint32_t *)g_in_buf, chunk >> 2);

        g_sh.in_tail += chunk;
        g_sh.packets_done++;
        g_sh.vu1_insns_lo = (uint32_t)(g_vu1.insns_executed & 0xFFFFFFFFULL);
        g_sh.vu1_insns_hi = (uint32_t)(g_vu1.insns_executed >> 32);
        mfc_put(&g_sh, shared_ea, sizeof(g_sh), DMA_TAG_CTRL, 0, 0);
        mfc_wait_tag(DMA_TAG_CTRL);
    }
    spu_thread_exit(0);
    return 0;
}
