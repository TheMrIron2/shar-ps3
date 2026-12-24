/* Deterministic Big-Endian PPC64 Host Verification Suite for libps2cell.
 * Compiled with powerpc64-linux-gnu-gcc and executed under qemu-ppc64. */

#include "ps2cell/cdvd.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/rsxcmd.h"
#include "ps2cell/spu2_shared.h"
#include "sce/libcdvd.h"
#include "sce/sifdev.h"
#include "sce/sifrpc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg)); \
        g_failures++; \
    } else { \
        printf("[PASS] %s\n", (msg)); \
    } \
} while (0)

/* Mock custom IOP server simulating SHAR's RADSOUND.IRX RPC dispatch */
static int mock_radsound_rpc(uint32_t sid, uint32_t fno,
                             void *send_buf, int send_size,
                             void *recv_buf, int recv_size,
                             void *userdata) {
    int *call_count = (int *)userdata;
    (*call_count)++;
    if (sid != 0x52414453u || fno != 7u || send_size < 4 || recv_size < 4) {
        return -1;
    }
    uint32_t in_val = *(const uint32_t *)send_buf;
    *(uint32_t *)recv_buf = in_val ^ 0xA5A55A5Au;
    return 0;
}

static void test_endian_and_memory(void) {
    /* Confirm we are genuinely running big-endian PPC64 under QEMU! */
    uint32_t endian_probe = 0x01020304u;
    CHECK(((const uint8_t *)&endian_probe)[0] == 0x01u,
          "Host test executes on Big-Endian PPC64");

    const uint8_t le_bytes[8] = { 0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x80, 0x3F };
    CHECK(ps2_rd_le16(le_bytes) == 0x5678u, "ps2_rd_le16 byte-swaps LE to BE");
    CHECK(ps2_rd_le32(le_bytes) == 0x12345678u, "ps2_rd_le32 byte-swaps LE to BE");
    CHECK(fabsf(ps2_rd_lef32(le_bytes + 4) - 1.0f) < 1e-6f, "ps2_rd_lef32 decodes LE IEEE float 1.0f");

    /* 32-bit EE arena + Scratchpad 0x70000000 translation */
    uint8_t *ram = ps2cell_ee_ram_base();
    uint8_t *spr = ps2cell_scratchpad_base();
    CHECK(ram != NULL && ((uintptr_t)ram % 128u) == 0, "EE arena allocated 128-byte aligned");
    CHECK(spr != NULL && ((uintptr_t)spr % 128u) == 0, "Scratchpad 16 KB allocated 128-byte aligned");

    /* Uncached mirror 0x20001000 must alias EE RAM offset 0x1000 */
    uint8_t *p0 = (uint8_t *)ps2cell_ee_to_host(0x00001000u);
    uint8_t *p1 = (uint8_t *)ps2cell_ee_to_host(0x20001000u);
    CHECK(p0 == ram + 0x1000u && p0 == p1, "EE uncached mirror 0x20001000 aliases 0x00001000");

    /* Scratchpad 0x70000040 round-trips cleanly */
    uint8_t *sp_p = (uint8_t *)ps2cell_ee_to_host(0x70000040u);
    CHECK(sp_p == spr + 0x40u && ps2cell_host_to_ee(sp_p) == 0x70000040u,
          "Scratchpad VA 0x70000040 round-trips cleanly");

    /* ABI verification for SPE 0 shared SPU2 struct */
    CHECK(sizeof(ps2_spu2_voice_t) == 64u, "ps2_spu2_voice_t == 64 bytes (PPU/SPU ABI)");
    CHECK((sizeof(ps2_spu2_shared_t) % 128u) == 0, "ps2_spu2_shared_t multiple of 128 bytes");
}

static void test_rsxcmd(void) {
    CHECK(ps2cell_rsxcmd_selftest() == 0, "rsxcmd inline NV40 encoder + 64-line pad self-test");
}

static void test_iop_rpc(void) {
    int calls = 0;
    CHECK(ps2cell_iop_register_rpc(0x52414453u, "RADSOUND_MOCK", mock_radsound_rpc, &calls) == 0,
          "Register custom IOP SIF RPC server");

    sceSifClientData cd;
    CHECK(sceSifBindRpc(&cd, 0x52414453u, 0) == 0, "sceSifBindRpc locates registered server");

    uint32_t tx = 0x12345678u, rx = 0;
    CHECK(sceSifCallRpc(&cd, 7u, 0, &tx, 4, &rx, 4, NULL, NULL) == 0 &&
          rx == (0x12345678u ^ 0xA5A55A5Au) && calls == 1,
          "sceSifCallRpc round-trips payload through HLE plugin");
    CHECK(sceSifLoadModule("cdrom0:\\IRX\\RADSOUND.IRX;1", 0, NULL) >= 0,
          "sceSifLoadModule handles PS2 IRX path with ;1 suffix");
}

static void test_spu2_vag_synthetic(void) {
    /* Verify Gaussian table unity gain on DC signal: all 256 fractional steps must return ~16384 */
    int max_err = 0;
    for (int f = 0; f < 256; ++f) {
        int16_t y = ps2_spu2_gauss_interp(16384, 16384, 16384, 16384, (uint8_t)f);
        int err = abs((int)y - 16384);
        if (err > max_err) max_err = err;
    }
    CHECK(max_err <= 2, "SPU2 512-entry Gaussian kernel maintains unity DC gain across all 256 steps");

    /* Decode a silence VAG block (shift=0, filter=0, flags=0x01 end) */
    uint8_t silent[16] = { 0x00, 0x01 };
    int16_t pcm[28];
    int32_t s1 = 0, s2 = 0;
    uint8_t flags = ps2_spu2_decode_vag_block(silent, pcm, &s1, &s2);
    int nonzero = 0;
    for (int i = 0; i < 28; ++i) {
        if (pcm[i] != 0) nonzero++;
    }
    CHECK(flags == 0x01u && nonzero == 0, "SPU2 VAG decoder decodes silent end block cleanly");
}

static void test_shar_iso_and_real_vag(void) {
    const char *iso = "reference/Simpsons, The - Hit & Run (USA).iso";
    FILE *probe = fopen(iso, "rb");
    if (!probe) {
        printf("[SKIP] Retail SHAR ISO not present at '%s'\n", iso);
        return;
    }
    fclose(probe);

    CHECK(ps2cell_cdvd_mount_iso(iso) == 0, "Mount retail SHAR PS2 ISO9660 image");

    sceCdlFILE elf_f, art_f, irx_f, car_f;
    CHECK(sceCdSearchFile(&elf_f, "cdrom0:\\SLUS_206.24;1") == 1 && elf_f.size == 3878572u,
          "sceCdSearchFile locates SLUS_206.24 (3,878,572 bytes)");
    CHECK(sceCdSearchFile(&art_f, "\\ART.RCF;1") == 1 && art_f.size > 500000000u,
          "sceCdSearchFile locates ART.RCF (>500 MB)");
    CHECK(sceCdSearchFile(&irx_f, "cdrom0:\\IRX\\RADSOUND.IRX;1") == 1 && irx_f.size > 0,
          "sceCdSearchFile locates IRX\\RADSOUND.IRX");
    CHECK(sceCdSearchFile(&car_f, "CARSOUND.RCF") == 1 && car_f.size > 1000000u,
          "sceCdSearchFile locates CARSOUND.RCF (case/prefix insensitive)");

    /* Parse Radical Cement Archive (RCF v1.2, little-endian) from CARSOUND.RCF on BE PPC64
     * and decode real PS2 RSD4VAG audio frames through libps2cell SPU2 VAG decoder! */
    ps2cell_cd_file_t car_cd;
    CHECK(ps2cell_cdvd_search_file(&car_cd, "CARSOUND.RCF") == 1, "ps2cell_cdvd_search_file CARSOUND.RCF");

    uint8_t hdr[64];
    CHECK(ps2cell_cdvd_read_file_range(&car_cd, 0, hdr, sizeof(hdr)) == (int64_t)sizeof(hdr),
          "Read CARSOUND.RCF 64-byte header");
    CHECK(memcmp(hdr, "RADCORE CEMENT LIBRARY", 22) == 0,
          "CARSOUND.RCF magic == 'RADCORE CEMENT LIBRARY'");

    /* RCF v1.2 header: offset 32 = ver_maj(1), ver_min(1), big_endian(1), valid(1),
     * offset 36 = dir_offset(u32 LE), offset 40 = dir_size(u32 LE) */
    uint8_t  be_flag = hdr[34];
    uint32_t dir_ofs = ps2_rd_le32(&hdr[36]);
    CHECK(be_flag == 0 && dir_ofs >= 64u, "CARSOUND.RCF confirms little-endian PS2 archive (be=0)");

    uint8_t dir_hdr[32];
    CHECK(ps2cell_cdvd_read_file_range(&car_cd, dir_ofs, dir_hdr, sizeof(dir_hdr)) == 32,
          "Read CARSOUND.RCF directory table");
    uint32_t num_files = ps2_rd_le32(&dir_hdr[0]);
    /* RCF v1.2 directory header is 16 bytes (num_files, name_tbl_ofs, align, data_end);
     * Entry 0 starts at dir_ofs + 16: hash(u32), file_offset(u32), file_size(u32) */
    uint32_t f0_ofs  = ps2_rd_le32(&dir_hdr[20]);
    uint32_t f0_size = ps2_rd_le32(&dir_hdr[24]);
    CHECK(num_files == 190u && f0_size > 2048u, "CARSOUND.RCF contains 190 RSD4VAG audio clips");

    /* Read first RSD4VAG clip header (2048 B header + VAG ADPCM payload) */
    uint8_t vag_hdr[32];
    CHECK(ps2cell_cdvd_read_file_range(&car_cd, f0_ofs, vag_hdr, sizeof(vag_hdr)) == 32,
          "Read first RSD4VAG header from CARSOUND.RCF");
    CHECK(memcmp(vag_hdr, "RSD4VAG ", 8) == 0, "Clip 0 magic == 'RSD4VAG '");

    uint32_t rate = ps2_rd_le32(&vag_hdr[16]);
    CHECK(rate == 24000u, "RSD4VAG sample rate == 24000 Hz (SPU2 PITCH 0x0800)");

    /* Decode 64 real VAG blocks (1,792 PCM samples) from clip 0 and verify non-silent waveform */
    uint8_t vag_data[64 * 16];
    CHECK(ps2cell_cdvd_read_file_range(&car_cd, f0_ofs + 2048u, vag_data, sizeof(vag_data)) == (int64_t)sizeof(vag_data),
          "Read 64 real PS2 VAG blocks from CARSOUND.RCF");

    int32_t s1 = 0, s2 = 0;
    int peak = 0;
    for (int b = 0; b < 64; ++b) {
        int16_t pcm[28];
        ps2_spu2_decode_vag_block(&vag_data[b * 16], pcm, &s1, &s2);
        for (int k = 0; k < 28; ++k) {
            int a = abs((int)pcm[k]);
            if (a > peak) peak = a;
        }
    }
    printf("       (Decoded 1,792 real SHAR PS2 VAG samples: peak amplitude = %d / 32767)\n", peak);
    CHECK(peak > 100 && peak <= 32767, "Real SHAR RSD4VAG audio decodes to valid non-silent PCM");
}

int main(void) {
    ps2cell_config_t cfg = {
        .mode           = PS2CELL_MODE_TIER1_UNIVERSAL,
        .ee_arena_bytes = PS2_EE_RAM_SIZE_DEFAULT,
        .iso_path       = NULL,
        .hdd_root       = NULL,
        .udp_log_host   = NULL,
        .udp_log_port   = 0
    };
    if (ps2cell_init(&cfg) != 0) {
        fprintf(stderr, "ps2cell_init failed\n");
        return 1;
    }

    test_endian_and_memory();
    test_rsxcmd();
    test_iop_rpc();
    test_spu2_vag_synthetic();
    test_shar_iso_and_real_vag();

    ps2cell_shutdown();

    if (g_failures == 0) {
        printf("\n=== ALL libps2cell HOST TESTS PASSED (0 failures) ===\n");
        return 0;
    }
    fprintf(stderr, "\n=== libps2cell HOST TESTS FAILED (%d failures) ===\n", g_failures);
    return 1;
}
