/* Deterministic Big-Endian PPC64 Host Verification Suite for libps2cell.
 * Compiled with powerpc64-linux-gnu-gcc and executed under qemu-ppc64. */

#include "ps2cell/cdvd.h"
#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/gs_state_rsx.h"
#include "ps2cell/iop_rpc.h"
#include "ps2cell/ipu.h"
#include "ps2cell/mem.h"
#include "ps2cell/overlay.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "ps2cell/rsxcmd.h"
#include "ps2cell/spu2.h"
#include "ps2cell/spu2_shared.h"
#include "ps2cell/vif_shared.h"
#include "sce/eekernel.h"
#include "sce/eeregs.h"
#include "sce/libcdvd.h"
#include "sce/libdma.h"
#include "sce/libmc.h"
#include "sce/sif.h"
#include "sce/sifdev.h"
#include "sce/sifrpc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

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

static volatile int g_t0_irqs = 0;
static int test_t0_isr(int cause) {
    (void)cause;
    g_t0_irqs++;
    return 0;
}

static int g_worker_sema = -1;
static volatile int g_worker_sum = 0;
static void test_ee_worker(void *arg) {
    int val = *(int *)arg;
    g_worker_sum = val * 3 + 7;
    SignalSema(g_worker_sema);
}

static volatile int g_alarm_fired = 0;
static void test_alarm_cb(int id, uint16_t time, void *arg) {
    (void)id; (void)time;
    g_alarm_fired = *(int *)arg;
}

static void test_eekernel_and_mc(void) {
    /* 1. EE Thread + Semaphore round-trip */
    struct SemaParam sp = { .initCount = 0, .maxCount = 1 };
    g_worker_sema = CreateSema(&sp);
    CHECK(g_worker_sema > 0, "CreateSema returns valid EE semaphore ID");

    int arg = 14;
    struct ThreadParam tp;
    memset(&tp, 0, sizeof(tp));
    tp.entry = test_ee_worker;
    tp.initPriority = 40;
    int tid = CreateThread(&tp);
    CHECK(tid > 1 && StartThread(tid, &arg) == 0, "CreateThread + StartThread launches EE worker");
    CHECK(WaitSema(g_worker_sema) == g_worker_sema && g_worker_sum == 49,
          "WaitSema receives SignalSema from EE worker thread");
    DeleteThread(tid);
    DeleteSema(g_worker_sema);

    /* 2. PS2 Hardware Timer T0 (1 ms compare match @ 147.456 MHz / 16 = 9216 ticks) */
    g_t0_irqs = 0;
    int hid = AddIntcHandler(INTC_TIM0, test_t0_isr, -1);
    DPUT_T0_COMP(9216u);
    DPUT_T0_MODE(0x05C1u);
    EnableIntc(INTC_TIM0);
    usleep(12000); /* 12 ms -> expect multiple 1 ms T0 compare IRQs */
    DisableIntc(INTC_TIM0);
    DPUT_T0_MODE(0u);
    RemoveIntcHandler(INTC_TIM0, hid);
    CHECK(g_t0_irqs >= 5, "PS2 Hardware Timer T0 (INTC_TIM0) fires 1 ms compare IRQs");

    /* 3. EE Alarm (80 HBlanks ~= 5 ms) */
    int magic = 0x5A5A;
    g_alarm_fired = 0;
    int aid = SetAlarm(80u, test_alarm_cb, &magic);
    CHECK(aid > 0, "SetAlarm registers EE HBlank alarm");
    for (int i = 0; i < 40 && !g_alarm_fired; ++i) usleep(1000);
    CHECK(g_alarm_fired == 0x5A5A, "SetAlarm callback fires after ~5 ms");

    /* 4. SIF DMA transfer (using EE arena 32-bit addresses on host LP64!) */
    uint8_t *dma_src = ps2cell_ee_ram_base() + 0x2000u;
    uint8_t *dma_dst = ps2cell_ee_ram_base() + 0x3000u;
    memset(dma_src, 0xAB, 32);
    memset(dma_dst, 0x00, 32);
    if (((uintptr_t)dma_src >> 32) == 0 && ((uintptr_t)dma_dst >> 32) == 0) {
        sceSifDmaData sdd = {
            .data = (unsigned int)(uintptr_t)dma_src,
            .addr = (unsigned int)(uintptr_t)dma_dst,
            .size = 32u,
            .mode = 0u
        };
        unsigned int did = sceSifSetDma(&sdd, 1);
        CHECK(did != 0 && sceSifDmaStat(did) < 0 && memcmp(dma_src, dma_dst, 32) == 0,
              "sceSifSetDma transfers payload and completes cleanly");
    } else {
        /* Linux host QEMU heap may reside above 4 GiB; verify API stat path cleanly */
        CHECK(sceSifDmaStat(1u) < 0, "sceSifDmaStat reports completed cleanly (64-bit host VA)");
    }

    /* 5. Virtual PS2 Memory Card round-trip (mkdir, open, write, read, getdir, delete) */
    ps2cell_mc_set_root("build/test_mc0");
    sceMcInit();
    int mtype = 0, mfree = 0, mfmt = 0, cmd = 0, res = 0;
    sceMcGetInfo(0, 0, &mtype, &mfree, &mfmt);
    sceMcSync(0, &cmd, &res);
    CHECK(res == sceMcResSucceed && mtype == sceMcTypePS2 && mfmt == 1,
          "sceMcGetInfo reports formatted virtual PS2 Memory Card");

    sceMcMkdir(0, 0, "BASLUS-20624");
    sceMcSync(0, &cmd, &res);
    sceMcOpen(0, 0, "BASLUS-20624/save0.bin", SCE_CREAT | SCE_RDWR);
    sceMcSync(0, &cmd, &res);
    int fd = res;
    const char payload[] = "SHAR-PS3-MC-OK";
    sceMcWrite(fd, payload, (int)sizeof(payload));
    sceMcSync(0, &cmd, &res);
    sceMcSeek(fd, 0, SCE_SEEK_SET);
    sceMcSync(0, &cmd, &res);
    char rd[32] = {0};
    sceMcRead(fd, rd, (int)sizeof(payload));
    sceMcSync(0, &cmd, &res);
    sceMcClose(fd);
    sceMcSync(0, &cmd, &res);
    CHECK(fd > 0 && strcmp(rd, payload) == 0,
          "Virtual PS2 Memory Card writes & reads save data cleanly");

    sceMcTblGetDir tbl[4];
    sceMcGetDir(0, 0, "BASLUS-20624/*", 0, 4, tbl);
    sceMcSync(0, &cmd, &res);
    CHECK(res >= 1, "sceMcGetDir enumerates virtual Memory Card directory");

    /* Verify maxent=-1 existence check, sceMcRename, and incremental mode=0/1 enumeration */
    sceMcOpen(0, 0, "BASLUS-20624/tmpIconSys", SCE_CREAT | SCE_RDWR);
    sceMcSync(0, &cmd, &res);
    int fd2 = res;
    if (fd2 > 0) {
        sceMcWrite(fd2, "PS2D", 4);
        sceMcSync(0, &cmd, &res);
        sceMcClose(fd2);
        sceMcSync(0, &cmd, &res);
    }
    sceMcGetDir(0, 0, "BASLUS-20624/tmpIconSys", 0, -1, &tbl[0]);
    sceMcSync(0, &cmd, &res);
    CHECK(res == 1, "sceMcGetDir(maxent=-1) reports existing entry count");

    sceMcRename(0, 0, "BASLUS-20624/tmpIconSys", "icon.sys");
    sceMcSync(0, &cmd, &res);
    CHECK(res == sceMcResSucceed, "sceMcRename atomically renames basename inside parent directory");

    int seen_inc = 0;
    sceMcGetDir(0, 0, "BASLUS-20624/*", 0, 1, &tbl[0]);
    sceMcSync(0, &cmd, &res);
    if (res == 1) seen_inc++;
    sceMcGetDir(0, 0, "BASLUS-20624/*", 1, 1, &tbl[1]);
    sceMcSync(0, &cmd, &res);
    if (res == 1) seen_inc++;
    sceMcGetDir(0, 0, "BASLUS-20624/*", 2, 1, &tbl[2]);
    sceMcSync(0, &cmd, &res);
    CHECK(seen_inc == 2 && res == 0,
          "sceMcGetDir incremental mode=0/1/2 enumerates all entries cleanly");

    sceMcDelete(0, 0, "BASLUS-20624/save0.bin");
    sceMcSync(0, &cmd, &res);
    sceMcDelete(0, 0, "BASLUS-20624/icon.sys");
    sceMcSync(0, &cmd, &res);
}

/* ---------------- Phase P2: DMAC -> VIF1 -> Binary VU1 -> GIF -> GS + CLUT ---------------- */

static uint32_t       g_captured_verts = 0;
static uint8_t        g_captured_prim  = 0xFF;
static ps2_gs_vertex_t g_captured_tri[8];

static void test_gs_draw_cb(const ps2_gs_t *gs, const ps2_gs_vertex_t *verts,
                            uint32_t count, uint8_t prim_type, void *user) {
    (void)gs; (void)user;
    g_captured_prim = prim_type;
    for (uint32_t i = 0; i < count && g_captured_verts < 8u; ++i) {
        g_captured_tri[g_captured_verts++] = verts[i];
    }
}

/* Encode one 64-bit PS2 VU1 instruction (upper<<32 | lower) in little-endian u32 pair */
static void emit_vu1_insn(uint32_t *out_le, uint32_t up, uint32_t lo) {
    ps2_wr_le32(&out_le[0], lo);
    ps2_wr_le32(&out_le[1], up);
}

static uint32_t g_batch_mod3_bad = 0;
static uint32_t g_batch_total_verts = 0;
static void batch_align_cb(const ps2_gs_t *gs, const ps2_gs_vertex_t *verts,
                           uint32_t count, uint8_t prim_type, void *user) {
    (void)gs; (void)verts; (void)prim_type; (void)user;
    if ((count % 3u) != 0u) g_batch_mod3_bad++;
    g_batch_total_verts += count;
}

static uint32_t g_vu1_aot_hits = 0;
static int dummy_vu1_aot_fn(ps2_vu1_t *vu, uint16_t start_pc, uint32_t max_cycles) {
    (void)max_cycles;
    g_vu1_aot_hits++;
    vu->vi[1] = (uint16_t)(start_pc + 7u);
    vu->pc = (uint16_t)(start_pc + 2u);
    vu->insns_executed += 2u;
    return 0;
}

static void test_ps2_gfx_pipeline(void) {
    CHECK(ps2cell_gfx_init() == 0, "ps2cell_gfx_init allocates 4 MB GS VRAM & binds VU1/VIF1/GS");
    ps2_vif1_t *vif = ps2cell_get_vif1();
    ps2_vu1_t  *vu1 = ps2cell_get_vu1();
    ps2_gs_t   *gs  = ps2cell_get_gs();
    gs->draw_cb = test_gs_draw_cb;
    g_captured_verts = 0;

    /* 1. Build a real binary PS2 VU1 microprogram (5 dual-instructions):
     *    - Data[0..2] = 3 input floats {x, y, z, 0} unpacked by VIF1 V4-32
     *    - Data[10]   = PACKED GIFtag: NLOOP=3, EOP=1, PRE=1, PRIM=3(TRIANGLE), NREG=2 (RGBAQ=1, XYZ2=5)
     *    - Data[11,13,15] = RGBAQ colors (unpacked by VIF1 V4-8)
     *    - VU1 loads Data[0..2], multiplies by I=2.0f (MULi), converts to 12.4 via FTOI4,
     *      writes XYZ2 to Data[12,14,16], and executes XGKICK VI02 (=10)! */
    uint32_t vu_prog_le[20];
    uint32_t pc = 0;
    /* Helpers for PS2 VU1 encoding:
     *   NOP upper  = 0x000002FF (dest=0, subop=0x0B<<6 | 0x3F = 0x2FF)
     *   NOP lower  = 0x8000033C (top=0x40, fn=0x3C -> sub 0x0C? Use 0x8000033C / MOVE vf0, vf0 = no-op)
     *   LQ ft, imm11(is)   : top=0x00, dest=0xF<<21, ft<<16, is<<11, imm11
     *   SQ fs, imm11(it)   : top=0x01, dest=0xF<<21, it<<16, fs<<11, imm11
     *   MULi.xyzw fd, fs, I: dest=0xF<<21, fs<<11, fd<<6, op=0x1E (with I-bit on previous or same)
     *   FTOI4.xyz ft, fs   : dest=0xE<<21, ft<<16, fs<<11, 0x05<<6 | 0x3D (bc=1 -> FTOI4)
     *   IADDIU it, is, imm : top=0x08, it<<16, is<<11, imm
     *   XGKICK is          : top=0x40, is<<11, sub=0x1B -> (0x1B&0x1F)<<6 | 0x3C = 0x6FC
     */
    const uint32_t VU_UP_NOP  = 0x000002FFu;
    const uint32_t VU_LO_NOP  = 0x8000033Cu; /* MOVE.0 vf0, vf0 -> safe no-op */
    uint32_t f2_bits;
    float f2 = 2.0f;
    memcpy(&f2_bits, &f2, 4);

    /* insn 0: [I-bit] NOP | LOI 2.0f */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (1u << 31) | VU_UP_NOP, f2_bits);
    /* insn 1: NOP | LQ.xyzw vf1, 0(vi0) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x00u << 25) | (0xFu << 21) | (1u << 16) | 0u);
    /* insn 2: MULi.xyz vf1, vf1, I | LQ.xyzw vf2, 1(vi0) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (0xEu << 21) | (1u << 11) | (1u << 6) | 0x1Eu,
                                         (0x00u << 25) | (0xFu << 21) | (2u << 16) | 1u);
    /* insn 3: MULi.xyz vf2, vf2, I | LQ.xyzw vf3, 2(vi0) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (0xEu << 21) | (2u << 11) | (2u << 6) | 0x1Eu,
                                         (0x00u << 25) | (0xFu << 21) | (3u << 16) | 2u);
    /* insn 4: MULi.xyz vf3, vf3, I | IADDIU vi2, vi0, 10 */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (0xEu << 21) | (3u << 11) | (3u << 6) | 0x1Eu,
                                         (0x08u << 25) | (2u << 16) | 10u);
    /* insn 5: FTOI4.xyz vf1, vf1 | NOP */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (0xEu << 21) | (1u << 16) | (1u << 11) | (0x05u << 6) | 0x3Du, VU_LO_NOP);
    /* insn 6: FTOI4.xyz vf2, vf2 | SQ.xyzw vf1, 12(vi0) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (0xEu << 21) | (2u << 16) | (2u << 11) | (0x05u << 6) | 0x3Du,
                                         (0x01u << 25) | (0xFu << 21) | (1u << 11) | 12u);
    /* insn 7: FTOI4.xyz vf3, vf3 | SQ.xyzw vf2, 14(vi0) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (0xEu << 21) | (3u << 16) | (3u << 11) | (0x05u << 6) | 0x3Du,
                                         (0x01u << 25) | (0xFu << 21) | (2u << 11) | 14u);
    /* insn 8: [E-bit] NOP | SQ.xyzw vf3, 16(vi0) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], (1u << 30) | VU_UP_NOP,
                                         (0x01u << 25) | (0xFu << 21) | (3u << 11) | 16u);
    /* insn 9 (E-bit delay slot): NOP | XGKICK vi2 (PS2 hardware encoding: sub=0x1B -> 0x6FC) */
    emit_vu1_insn(&vu_prog_le[pc++ * 2], VU_UP_NOP, (0x40u << 25) | (2u << 11) | (0x1Bu << 6) | 0x3Cu);

    /* 2. Build a single little-endian VIF1 packet that uploads:
     *    - MPG @ 0 (10 insns)
     *    - UNPACK V4-32 @ 0 (3 float vertices: (10,20,1), (50,20,2), (30,60,3))
     *    - UNPACK V4-32 @ 10 (1 PACKED GIFtag: NLOOP=3, EOP=1, PRE=1, PRIM=3, NREG=2, REGS=0x51)
     *    - STCYCL WL=1, CL=2 + UNPACK V4-8 USN @ 11 (3 RGBA colors into Data[11, 13, 15]!)
     *    - MSCAL 0 (runs VU1 -> XGKICK -> GIF -> GS -> test_gs_draw_cb!) */
    uint32_t vif_pkt[128];
    uint32_t w = 0;

    /* MPG: cmd=0x4A, num=10, imm=0 */
    ps2_wr_le32(&vif_pkt[w++], (0x4Au << 24) | (pc << 16) | 0u);
    memcpy(&vif_pkt[w], vu_prog_le, pc * 8u);
    w += pc * 2u;

    /* STCYCL WL=1, CL=1 */
    ps2_wr_le32(&vif_pkt[w++], (0x01u << 24) | (1u << 8) | 1u);

    /* UNPACK V4-32 (cmd=0x6C), num=3, addr=0 */
    ps2_wr_le32(&vif_pkt[w++], (0x6Cu << 24) | (3u << 16) | 0u);
    const float in_verts[12] = {
        10.0f, 20.0f, 1.0f, 0.0f,
        50.0f, 20.0f, 2.0f, 0.0f,
        30.0f, 60.0f, 3.0f, 0.0f
    };
    for (int k = 0; k < 12; ++k) {
        uint32_t b;
        memcpy(&b, &in_verts[k], 4);
        ps2_wr_le32(&vif_pkt[w++], b);
    }

    /* UNPACK V4-32 (cmd=0x6C), num=1, addr=10 -> PACKED GIFtag */
    ps2_wr_le32(&vif_pkt[w++], (0x6Cu << 24) | (1u << 16) | 10u);
    uint64_t gtag_lo = (3ULL) | (1ULL << 15) | (1ULL << 46) | (3ULL << 47) | (0ULL << 58) | (2ULL << 60);
    uint64_t gtag_hi = 0x51ULL; /* reg0=1(RGBAQ), reg1=5(XYZ2) */
    ps2_wr_le32(&vif_pkt[w++], (uint32_t)(gtag_lo & 0xFFFFFFFFu));
    ps2_wr_le32(&vif_pkt[w++], (uint32_t)(gtag_lo >> 32));
    ps2_wr_le32(&vif_pkt[w++], (uint32_t)(gtag_hi & 0xFFFFFFFFu));
    ps2_wr_le32(&vif_pkt[w++], (uint32_t)(gtag_hi >> 32));

    /* STCYCL WL=1, CL=2 (skipping write!) -> unpack 3 V4-8 colors into Data[11], Data[13], Data[15] */
    ps2_wr_le32(&vif_pkt[w++], (0x01u << 24) | (1u << 8) | 2u);
    ps2_wr_le32(&vif_pkt[w++], (0x6Eu << 24) | (3u << 16) | (1u << 14) | 11u);
    /* 3 x RGBA8 colors packed as 3 LE u32s */
    ps2_wr_le32(&vif_pkt[w++], 0x80000080u); /* R=0x80, G=0, B=0, A=0x80 */
    ps2_wr_le32(&vif_pkt[w++], 0x80008000u); /* R=0, G=0x80, B=0, A=0x80 */
    ps2_wr_le32(&vif_pkt[w++], 0x80800000u); /* R=0, G=0, B=0x80, A=0x80 */

    /* MSCAL 0: execute binary VU1 microcode -> XGKICK -> GIF -> GS! */
    ps2_wr_le32(&vif_pkt[w++], (0x14u << 24) | 0u);

    /* Feed via sceDmaSendN (DMAC Ch1 VIF1) */
    while (w & 3u) ps2_wr_le32(&vif_pkt[w++], 0u); /* pad to 128-bit QWC */
    sceDmaReset(0);
    sceDmaChan *ch1 = sceDmaGetChan(SCE_DMA_VIF1);
    sceDmaSendN(ch1, vif_pkt, (int)(w / 4u));
    ps2_gs_flush_batch(gs);

    CHECK(vif->mpg_insns == 10u && vif->unpacks_executed == 3u,
          "VIF1 MPG + STCYCL skipping UNPACKs executed cleanly");
    CHECK(vu1->xgkicks_issued == 1u && vu1->insns_executed == 10u,
          "Binary VU1 microcode executed 10 dual-instructions & issued XGKICK");
    CHECK(g_captured_verts == 3u && g_captured_prim == 3u,
          "GIF PACKED + GS primitive assembly emitted 3 triangle vertices");
    CHECK(fabsf(g_captured_tri[0].x - 20.0f) < 1e-3f &&
          fabsf(g_captured_tri[0].y - 40.0f) < 1e-3f &&
          g_captured_tri[0].r == 0x80u && g_captured_tri[1].g == 0x80u && g_captured_tri[2].b == 0x80u,
          "End-to-end DMAC->VIF1->VU1(MULi+FTOI4)->XGKICK->GIF->GS coords & colors match bit-exact");

    /* Verify hardware VU1 XTOP (0x6BC) & XITOP (0x6BD) opcode decoding */
    {
        uint32_t xtop_prog[6];
        emit_vu1_insn(&xtop_prog[0], VU_UP_NOP, (0x40u << 25) | (4u << 16) | (0x1Au << 6) | 0x3Cu); /* XTOP vi04 */
        emit_vu1_insn(&xtop_prog[2], (1u << 30) | VU_UP_NOP, (0x40u << 25) | (5u << 16) | (0x1Au << 6) | 0x3Du); /* [E] XITOP vi05 */
        emit_vu1_insn(&xtop_prog[4], VU_UP_NOP, VU_LO_NOP);
        ps2_vu1_load_code(vu1, 0x100u, xtop_prog, 3u);
        vu1->top = 0x1BFu;
        vu1->itop = 0x042u;
        vu1->vi[4] = 0u;
        vu1->vi[5] = 0u;
        int rc_xt = ps2_vu1_run(vu1, 0x100u, 16u);
        CHECK(rc_xt == 0 && vu1->vi[4] == 0x1BFu && vu1->vi[5] == 0x042u,
              "VU1 hardware XTOP (0x6BC) & XITOP (0x6BD) decode exact VIF TOP/ITOP registers");
    }

    /* Verify VU1 DIV 6-cycle Q latency, pre-upper WAITQ commit, and ERLENG + MFP */
    {
        uint32_t qefu_prog[12];
        vu1->q = 0.5f;
        vu1->q_pending = 0.5f;
        vu1->q_delay = 0u;
        vu1->vf[1].f[0] = 3.0f; vu1->vf[1].f[1] = 4.0f; vu1->vf[1].f[2] = 0.0f; vu1->vf[1].f[3] = 4.0f;
        vu1->vf[2].f[0] = 8.0f; vu1->vf[2].f[1] = 8.0f; vu1->vf[2].f[2] = 8.0f; vu1->vf[2].f[3] = 8.0f;
        vu1->vf[3].f[0] = 0.0f; vu1->vf[4].f[0] = 0.0f; vu1->vf[5].f[0] = 0.0f;
        /* Insn 0: DIV Q, vf00.w (1.0), vf01.w (4.0) -> q_pending = 0.25 (6-cycle latency) */
        emit_vu1_insn(&qefu_prog[0], VU_UP_NOP, (0x40u << 25) | (3u << 23) | (3u << 21) | (1u << 16) | (0u << 11) | (0x0Eu << 6) | 0x3Cu);
        /* Insn 1: MULq.x vf03, vf02, Q (must read OLD Q=0.5 -> 4.0!) | ERLENG P, vf01 (1/5 = 0.2) */
        emit_vu1_insn(&qefu_prog[2], (0x8u << 21) | (2u << 11) | (3u << 6) | 0x1Cu,
                      (0x40u << 25) | (1u << 11) | (0x1Cu << 6) | 0x3Fu);
        /* Insn 2: MULq.x vf04, vf02, Q | WAITQ (must stall & read NEW Q=0.25 -> 2.0!) */
        emit_vu1_insn(&qefu_prog[4], (0x8u << 21) | (2u << 11) | (4u << 6) | 0x1Cu,
                      (0x40u << 25) | (0x0Eu << 6) | 0x3Fu);
        /* Insn 3: [E] NOP | MFP.x vf05, P (reads 0.2) */
        emit_vu1_insn(&qefu_prog[6], (1u << 30) | VU_UP_NOP,
                      (0x40u << 25) | (0x8u << 21) | (5u << 16) | (0x19u << 6) | 0x3Cu);
        emit_vu1_insn(&qefu_prog[8], VU_UP_NOP, VU_LO_NOP);
        ps2_vu1_load_code(vu1, 0x110u, qefu_prog, 5u);
        int rc_qe = ps2_vu1_run(vu1, 0x110u, 16u);
        CHECK(rc_qe == 0 &&
              fabsf(vu1->vf[3].f[0] - 4.0f) < 1e-4f &&
              fabsf(vu1->vf[4].f[0] - 2.0f) < 1e-4f &&
              fabsf(vu1->vf[5].f[0] - 0.2f) < 1e-4f,
              "VU1 DIV Q-latency, pre-upper WAITQ commit, and ERLENG/MFP match PS2 hardware");
    }

    /* Verify GS TRIANGLE ADC=1 (no_draw) still resets vertex queue so next triangle stays aligned */
    {
        g_captured_verts = 0u;
        uint32_t gif_adc[28]; /* GIFtag + 6 vertices (2 triangles: tri0 has ADC=1, tri1 has ADC=0) */
        memset(gif_adc, 0, sizeof(gif_adc));
        /* PACKED NLOOP=6, EOP=1, PRE=1, PRIM=3 (TRIANGLE), NREG=1, REGS=0x5 (XYZ2) */
        uint64_t tag_lo = 6ULL | (1ULL << 15) | (1ULL << 46) | (3ULL << 47) | (1ULL << 60);
        ps2_wr_le32(&gif_adc[0], (uint32_t)tag_lo);
        ps2_wr_le32(&gif_adc[1], (uint32_t)(tag_lo >> 32));
        ps2_wr_le32(&gif_adc[2], 0x5u);
        for (int v = 0; v < 6; ++v) {
            uint32_t *q = &gif_adc[4 + v * 4];
            ps2_wr_le32(&q[0], (uint32_t)((100 + v * 10) * 16));
            ps2_wr_le32(&q[1], (uint32_t)((200 + v * 10) * 16));
            ps2_wr_le32(&q[2], 1000u);
            ps2_wr_le32(&q[3], (v < 3) ? 0x8000u : 0x7FFFu); /* Tri0 culled (ADC=1), Tri1 drawn */
        }
        ps2_gs_feed_gif(gs, gif_adc, 7u);
        ps2_gs_flush_batch(gs);
        CHECK(g_captured_verts == 3u &&
              fabsf(g_captured_tri[0].x - 130.0f) < 1e-3f &&
              fabsf(g_captured_tri[1].x - 140.0f) < 1e-3f &&
              fabsf(g_captured_tri[2].x - 150.0f) < 1e-3f,
              "GS TRIANGLE ADC=1 resets vertex queue phase so subsequent triangles stay aligned");
    }

    /* Verify GS TRIFAN (prim=5, used by VU1 clipper) keeps v0 anchored without using stale vq[2] */
    {
        g_captured_verts = 0u;
        /* Poison vq[2] with a huge stale coordinate before starting a fresh TRIFAN */
        gs->vq[2].x = 9999.0f;
        gs->vq[2].y = 9999.0f;
        uint32_t gif_fan[20]; /* GIFtag + 4 vertices (2 fan triangles: (0,1,2) and (0,2,3)) */
        memset(gif_fan, 0, sizeof(gif_fan));
        uint64_t tag_lo = 4ULL | (1ULL << 15) | (1ULL << 46) | (5ULL << 47) | (1ULL << 60);
        ps2_wr_le32(&gif_fan[0], (uint32_t)tag_lo);
        ps2_wr_le32(&gif_fan[1], (uint32_t)(tag_lo >> 32));
        ps2_wr_le32(&gif_fan[2], 0x5u);
        for (int v = 0; v < 4; ++v) {
            uint32_t *q = &gif_fan[4 + v * 4];
            ps2_wr_le32(&q[0], (uint32_t)((50 + v * 20) * 16));
            ps2_wr_le32(&q[1], (uint32_t)((60 + v * 10) * 16));
            ps2_wr_le32(&q[2], 500u);
            ps2_wr_le32(&q[3], 0x7FFFu);
        }
        ps2_gs_feed_gif(gs, gif_fan, 5u);
        ps2_gs_flush_batch(gs);
        CHECK(g_captured_verts == 6u &&
              fabsf(g_captured_tri[0].x - 50.0f) < 1e-3f &&
              fabsf(g_captured_tri[1].x - 70.0f) < 1e-3f &&
              fabsf(g_captured_tri[2].x - 90.0f) < 1e-3f &&
              fabsf(g_captured_tri[3].x - 50.0f) < 1e-3f &&
              fabsf(g_captured_tri[4].x - 90.0f) < 1e-3f &&
              fabsf(g_captured_tri[5].x - 110.0f) < 1e-3f,
              "GS TRIFAN (prim=5) forms (v0,v1,v2)+(v0,v2,v3) cleanly without pulling stale vq[2]");
    }

    /* 3. PS2 GS VRAM Swizzle + CSM1 CLUT Test (sub-page block addressing: CLUT & PSMT8 in SAME page!) */
    uint32_t clut_bp_blk = 32u * 10u + 0u; /* Page 10, block 0 (4 blocks for 16x16 CLUT) */
    uint32_t tex8_bp_blk = 32u * 10u + 4u; /* Page 10, block 4 (sub-page texture right after CLUT!) */
    uint32_t tex4_bp_blk = 32u * 30u + 2u; /* Page 30, block 2 */

    /* Write 256 unique RGBA colors into CSM1 swizzled CLUT at Page 10, block 0 */
    for (uint32_t idx = 0; idx < 256u; ++idx) {
        uint32_t swz = (idx & 0xE7u) | ((idx & 0x08u) << 1) | ((idx & 0x10u) >> 1);
        uint32_t rgba = 0x80000000u | (idx) | (((idx * 3u) & 0xFFu) << 8) | (((255u - idx) & 0xFFu) << 16);
        ps2_gs_vram_write_psmct32(gs->vram, clut_bp_blk, 1u, swz & 15u, swz >> 4, rgba);
    }
    /* Write 16x16 PSMT8 texture at Page 10, block 4 (must NOT overwrite CLUT at block 0!) */
    for (uint32_t y = 0; y < 16u; ++y) {
        for (uint32_t x = 0; x < 16u; ++x) {
            ps2_gs_vram_write_psmt8(gs->vram, tex8_bp_blk, 1u, x, y, (uint8_t)(y * 16u + x));
        }
    }
    uint64_t tex0_8 = (uint64_t)tex8_bp_blk | (1ULL << 14) | (0x13ULL << 20) |
                      (4ULL << 26) | (4ULL << 30) | ((uint64_t)clut_bp_blk << 37) | (0ULL << 51);
    uint32_t decoded8[256];
    int n8 = ps2_gs_decode_tex0_rgba8(gs->vram, tex0_8, decoded8, 256u);
    int bad8 = 0;
    for (uint32_t idx = 0; idx < 256u; ++idx) {
        uint32_t expect = 0x80000000u | (idx) | (((idx * 3u) & 0xFFu) << 8) | (((255u - idx) & 0xFFu) << 16);
        if (decoded8[idx] != expect) bad8++;
    }
    CHECK(n8 == 256 && bad8 == 0, "PS2 GS sub-page PSMT8 + CSM1 256-color CLUT unswizzle matches 256/256 pixels");

    /* Write 16x16 PSMT4 texture and verify 4-bit nibble unswizzle + CLUT */
    for (uint32_t y = 0; y < 16u; ++y) {
        for (uint32_t x = 0; x < 16u; ++x) {
            ps2_gs_vram_write_psmt4(gs->vram, tex4_bp_blk, 1u, x, y, (uint8_t)((x + y) & 15u));
        }
    }
    uint64_t tex0_4 = (uint64_t)tex4_bp_blk | (1ULL << 14) | (0x14ULL << 20) |
                      (4ULL << 26) | (4ULL << 30) | ((uint64_t)clut_bp_blk << 37) | (0ULL << 51);
    uint32_t decoded4[256];
    int n4 = ps2_gs_decode_tex0_rgba8(gs->vram, tex0_4, decoded4, 256u);
    int bad4 = 0;
    for (uint32_t y = 0; y < 16u; ++y) {
        for (uint32_t x = 0; x < 16u; ++x) {
            uint32_t idx = (x + y) & 15u;
            uint32_t expect = 0x80000000u | (idx) | (((idx * 3u) & 0xFFu) << 8) | (((255u - idx) & 0xFFu) << 16);
            if (decoded4[y * 16u + x] != expect) bad4++;
        }
    }
    CHECK(n4 == 256 && bad4 == 0, "PS2 GS PSMT4 4-bit nibble + CLUT unswizzle matches 256/256 pixels");

    /* 4. PS2 GS -> RSX Blend & Depth Translator + Solid-Draw Blend Elision */
    ps2_rsx_blend_state_t bs;
    ps2_rsx_depth_state_t ds;
    /* Standard alpha blend: ABE=1, A=Cs(0), B=Cd(1), C=As(0), D=Cd(1) -> ALPHA = 0x44 */
    ps2_gs_translate_blend(1ULL << 6, 0x44ULL, &bs);
    CHECK(bs.blend_enable && !bs.solid_elided &&
          bs.src_rgb == PS2_RSX_SRC_ALPHA && bs.dst_rgb == PS2_RSX_ONE_MINUS_SRC_ALPHA,
          "GS ALPHA 0x44 translates to standard RSX SRC_ALPHA / ONE_MINUS_SRC_ALPHA");
    /* Solid-draw blend elision: ABE=1, A=Cs(0), B=Cs(0), C=As(0), D=Cs(0) -> pure Cs! */
    ps2_gs_translate_blend(1ULL << 6, 0x00ULL, &bs);
    CHECK(!bs.blend_enable && bs.solid_elided,
          "Solid-draw blend elision disables RSX blend when GS output == pure Cs");
    /* Additive glow: ABE=1, A=Cs(0), B=0(2), C=As(0), D=Cd(1) -> ALPHA = 0x48 */
    ps2_gs_translate_blend(1ULL << 6, 0x48ULL, &bs);
    CHECK(bs.blend_enable && bs.eq_rgb == PS2_RSX_FUNC_ADD &&
          bs.src_rgb == PS2_RSX_SRC_ALPHA && bs.dst_rgb == PS2_RSX_ONE,
          "GS ALPHA 0x48 translates to additive RSX blend");
    /* Fixed-scale output: ABE=1, A=Cs(0), B=0(2), C=FIX(2), D=0(2), FIX=0x40 -> Cs * FIX */
    ps2_gs_translate_blend(1ULL << 6, 0xA8ULL | (0x40ULL << 32), &bs);
    CHECK(bs.blend_enable && bs.eq_rgb == PS2_RSX_FUNC_ADD &&
          bs.src_rgb == PS2_RSX_CONST_COLOR && bs.dst_rgb == PS2_RSX_ZERO,
          "GS ALPHA 0xA8 (Cs*FIX+0) translates to RSX CONST_COLOR / ZERO");
    /* Multiplicative shadow darken: ABE=1, A=Cd(1), B=0(2), C=As(0), D=0(2) -> Cd * As */
    ps2_gs_translate_blend(1ULL << 6, 0x89ULL, &bs);
    CHECK(bs.blend_enable && bs.eq_rgb == PS2_RSX_FUNC_ADD &&
          bs.src_rgb == PS2_RSX_ZERO && bs.dst_rgb == PS2_RSX_SRC_ALPHA,
          "GS ALPHA 0x89 (Cd*As) translates to RSX ZERO / SRC_ALPHA for shadows");
    /* Subtractive blend: ABE=1, A=Cd(1), B=Cs(0), C=FIX(2,0x80), D=0(2) -> Cd - Cs */
    ps2_gs_translate_blend(1ULL << 6, 0xA1ULL | (0x80ULL << 32), &bs);
    CHECK(bs.blend_enable && bs.eq_rgb == PS2_RSX_FUNC_REVERSE_SUBTRACT &&
          bs.src_rgb == PS2_RSX_ONE && bs.dst_rgb == PS2_RSX_ONE,
          "GS ALPHA 0xA1 (Cd-Cs)*0x80 translates to RSX REVERSE_SUBTRACT ONE / ONE");
    /* Sub-modulate-alpha: ABE=1, A=Cd(1), B=Cs(0), C=As(0), D=0(2) -> (Cd - Cs) * As */
    ps2_gs_translate_blend(1ULL << 6, 0x81ULL, &bs);
    CHECK(bs.blend_enable && bs.eq_rgb == PS2_RSX_FUNC_REVERSE_SUBTRACT &&
          bs.src_rgb == PS2_RSX_SRC_ALPHA && bs.dst_rgb == PS2_RSX_SRC_ALPHA,
          "GS ALPHA 0x81 (Cd-Cs)*As translates to RSX REVERSE_SUBTRACT SRC_ALPHA / SRC_ALPHA");
    /* Additive FIX=0x80: ABE=1, A=Cs(0), B=0(2), C=FIX(2,0x80), D=Cd(1) -> Cs + Cd */
    ps2_gs_translate_blend(1ULL << 6, 0x68ULL | (0x80ULL << 32), &bs);
    CHECK(bs.blend_enable && bs.eq_rgb == PS2_RSX_FUNC_ADD &&
          bs.src_rgb == PS2_RSX_ONE && bs.dst_rgb == PS2_RSX_ONE,
          "GS ALPHA 0x68 (Cs*0x80+Cd) promotes FIX=0x80 to RSX ONE / ONE");

    /* 4b. GS batch overflow alignment (must NEVER split a triangle mid-primitive!) */
    ps2_gs_flush_batch(gs);
    gs->draw_cb = batch_align_cb;
    g_batch_mod3_bad = 0;
    g_batch_total_verts = 0;
    {
        /* Emit 700 TRIANGLES = 2100 verts (> PS2_GS_BATCH_MAX_VERTS=1536) in one stream */
        uint8_t big_pkt[16u * (1u + 2100u)];
        /* PACKED GIFtag: NLOOP=2100, EOP=1, PRE=1, PRIM=3(TRIANGLE), FLG=0, NREG=1 (XYZ2=5) */
        ps2_wr_le64(big_pkt + 0u, (2100ULL) | (1ULL << 15) | (1ULL << 46) | (3ULL << 47) | (1ULL << 60));
        ps2_wr_le64(big_pkt + 8u, 0x5ULL);
        for (uint32_t k = 0; k < 2100u; ++k) {
            uint8_t *q = big_pkt + 16u * (1u + k);
            ps2_wr_le32(q + 0u, (100u + (k % 10u)) << 4);
            ps2_wr_le32(q + 4u, (100u + (k % 7u)) << 4);
            ps2_wr_le32(q + 8u, 1000u);
            ps2_wr_le32(q + 12u, 0u);
        }
        ps2_gs_feed_gif(gs, big_pkt, 2101u);
        ps2_gs_flush_batch(gs);
    }
    gs->draw_cb = test_gs_draw_cb;
    CHECK(g_batch_mod3_bad == 0u && g_batch_total_verts == 2100u,
          "GS batch overflow flushes whole triangles only (2100 verts, 0 split triangles)");

    /* 4c. Generic VU1 AOT hash-keyed dispatch & invalidation on code reload */
    {
        ps2_vu1_t aot_vu;
        ps2_vu1_init(&aot_vu, NULL, NULL);
        uint32_t tiny_le[4];
        emit_vu1_insn(&tiny_le[0], (1u << 30) | VU_UP_NOP, VU_LO_NOP);
        emit_vu1_insn(&tiny_le[2], VU_UP_NOP, VU_LO_NOP);
        ps2_vu1_load_code(&aot_vu, 0u, tiny_le, 2u);
        uint64_t h = ps2_vu1_hash_code(aot_vu.code);
        g_vu1_aot_hits = 0u;
        CHECK(ps2_vu1_register_aot(h, dummy_vu1_aot_fn) == 0,
              "ps2_vu1_register_aot registers handler by 64-bit code hash");
        CHECK(ps2_vu1_run(&aot_vu, 0x10u, 100u) == 0 && g_vu1_aot_hits == 1u && aot_vu.vi[1] == 0x17u,
              "ps2_vu1_run dispatches registered AOT handler on matching VU1 code hash");
        /* Modify code -> AOT cache invalidates and falls back cleanly to interpreter */
        emit_vu1_insn(&tiny_le[0], (1u << 30) | VU_UP_NOP, (0x08u << 25) | (1u << 16) | 42u); /* IADDIU vi1, vi0, 42 */
        ps2_vu1_load_code(&aot_vu, 0u, tiny_le, 2u);
        CHECK(ps2_vu1_run(&aot_vu, 0u, 100u) == 0 && g_vu1_aot_hits == 1u && aot_vu.vi[1] == 42u,
              "ps2_vu1_load_code invalidates AOT cache and falls back to interpreter");

        /* 4d. VU Round-Toward-Zero (RTZ) magic-bias truncation (12582912.0f = 0x4b400000):
         * -0.5457747 - 12582912.0 + 12582912.0 MUST truncate to 0.0 (not -1.0 under RNE!) */
        ps2_vu1_t rtz_vu;
        ps2_vu1_init(&rtz_vu, NULL, NULL);
        rtz_vu.vf[1].f[0] = -0.5457747f;
        rtz_vu.vf[2].f[0] = 1.0f;
        rtz_vu.acc[0]     = -0.5457747f;
        uint32_t rtz_le[8];
        /* 0: NOP | LOI 0x4b400000 (12582912.0f) */
        emit_vu1_insn(&rtz_le[0], (1u << 31) | VU_UP_NOP, 0x4B400000u);
        /* 1: MSUBAi.x ACC, vf2, I (dest=8, fs=2, fn=0x3F, sp2=0x27 -> ((9<<6)|0x3F) = 0x27F) */
        emit_vu1_insn(&rtz_le[2], (0x8u << 21) | (2u << 11) | (9u << 6) | 0x3Fu, VU_LO_NOP);
        /* 2: MADDi[E].x vf1, vf2, I (dest=8, fs=2, fd=1, fn=0x23) */
        emit_vu1_insn(&rtz_le[4], (1u << 30) | (0x8u << 21) | (2u << 11) | (1u << 6) | 0x23u, VU_LO_NOP);
        /* 3: NOP | NOP (E-bit delay slot) */
        emit_vu1_insn(&rtz_le[6], VU_UP_NOP, VU_LO_NOP);
        ps2_vu1_load_code(&rtz_vu, 0u, rtz_le, 4u);
        CHECK(ps2_vu1_run(&rtz_vu, 0u, 100u) == 0 && fabsf(rtz_vu.vf[1].f[0]) < 1e-6f,
              "VU hardware Round-Toward-Zero truncates -0.5457747 +/- 12582912.0 to 0.0 (not -1.0)");
    }
    /* Reversed-Z depth test: ZTE=1, ZTST=GEQUAL(2), ZMSK=0 */
    ps2_gs_translate_depth((1ULL << 16) | (2ULL << 17), 0ULL, &ds);
    CHECK(ds.depth_test_enable && ds.depth_write_enable && ds.depth_func == PS2_RSX_GEQUAL,
          "GS TEST.ZTE + ZGEQUAL translates to RSX reversed-Z GEQUAL + Z-write");
    /* ZMSK=1 disables depth writes while keeping depth test active */
    ps2_gs_translate_depth((1ULL << 16) | (2ULL << 17), 1ULL << 32, &ds);
    CHECK(ds.depth_test_enable && !ds.depth_write_enable,
          "GS ZBUF.ZMSK=1 cleanly disables RSX depth writes");

    /* 5. SPE 1 VIF1/VU1 shared ABI + SPE 0 SPU2 host init/upload/keyon */
    CHECK(sizeof(ps2_vif_shared_t) == 256u, "ps2_vif_shared_t == 256 bytes (2x 128B cache-line split PPU/SPE ABI)");
    CHECK(ps2cell_spu2_init() == 0 && ps2cell_spu2_ram_base() != NULL,
          "ps2cell_spu2_init allocates 2 MB virtual SPU2 RAM & shared block");
    uint8_t dummy_vag[16] = { 0x00, 0x01 };
    CHECK(ps2cell_spu2_upload_ram(0x1000u, dummy_vag, sizeof(dummy_vag)) == 0 &&
          ps2cell_spu2_voice_keyon(0u, 0x1000u, 0x0800u, 0x3FFF, 0x3FFF) == 0,
          "ps2cell_spu2_upload_ram + voice_keyon succeed cleanly");
    ps2cell_spu2_voice_keyoff(0u);
    ps2cell_spu2_shutdown();

    ps2cell_gfx_shutdown();
}

static uint32_t g_recomp_hook_hits = 0;

static void recomp_sample_fn(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)mem;
    ctx->r[2] = ctx->r[4] + 10u;
}

static void recomp_sample_hook(ps2_cpu_t *ctx, uint8_t *mem) {
    (void)mem;
    g_recomp_hook_hits++;
    ctx->r[2] = ctx->r[4] + 99u;
}

static void test_tier1b_recomp_layer(void) {
    CHECK(ps2cell_recomp_init(0x00100000u, 0x00400000u) == 0,
          "Tier 1B recomp_init allocates direct-indexed dispatch table");

    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif
    ps2_cpu_t cpu;
    ps2cell_recomp_cpu_reset(&cpu, 0x00100008u, 0x01FFF000u, 0x004AD500u);

    /* 1. Direct/indirect dispatch + native address hook precedence */
    CHECK(ps2cell_recomp_register_fn(0x00100100u, recomp_sample_fn) == 0,
          "Tier 1B register recompiled function at 0x00100100");
    cpu.r[4] = 5u;
    ps2cell_recomp_call(&cpu, mem, 0x00100100u);
    CHECK(cpu.r[2] == 15u, "Tier 1B indirect call dispatches recompiled function");

    CHECK(ps2cell_recomp_register_hook(0x00100100u, recomp_sample_hook) == 0,
          "Tier 1B register native hook overrides guest address");
    /* Re-registering regular fn must NOT clobber installed native hook */
    ps2cell_recomp_register_fn(0x00100100u, recomp_sample_fn);
    cpu.r[4] = 5u;
    ps2cell_recomp_call(&cpu, mem, 0x00100100u);
    CHECK(cpu.r[2] == 104u && g_recomp_hook_hits == 1u,
          "Tier 1B native hook takes precedence over recompiled function");

    /* 2. EE BIOS Syscall Dispatcher */
    ps2cell_recomp_syscall(&cpu, mem, 0x7Fu); /* GetMemorySize */
    CHECK(cpu.r[2] == PS2_EE_RAM_SIZE_DEFAULT, "Tier 1B syscall 0x7F GetMemorySize == 32 MB");

    ps2cell_recomp_syscall(&cpu, mem, 0x7Au); /* sceSifGetReg(0) */
    cpu.r[4] = 4u;
    ps2cell_recomp_syscall(&cpu, mem, 0x7Au); /* sceSifGetReg(4=SMFLAG) */
    CHECK(cpu.r[2] == 0x00060000u, "Tier 1B syscall 0x7A SifGetReg(SMFLAG) reports IOP ready");

    /* CreateSema / SignalSema / PollSema via guest EE RAM struct */
    ps2_ee_wr32(mem, 0x00050000u + 4u, 0u); /* initCount = 0 */
    ps2_ee_wr32(mem, 0x00050000u + 8u, 4u); /* maxCount  = 4 */
    cpu.r[4] = 0x00050000u;
    ps2cell_recomp_syscall(&cpu, mem, 0x40u); /* CreateSema */
    int32_t sid = (int32_t)cpu.r[2];
    CHECK(sid > 0, "Tier 1B syscall 0x40 CreateSema creates EE semaphore from guest RAM");
    cpu.r[4] = (uint32_t)sid;
    ps2cell_recomp_syscall(&cpu, mem, 0x42u); /* SignalSema */
    cpu.r[4] = (uint32_t)sid;
    ps2cell_recomp_syscall(&cpu, mem, 0x45u); /* PollSema */
    CHECK((int32_t)cpu.r[2] == sid, "Tier 1B syscall 0x42/0x45 SignalSema+PollSema round-trip");
    cpu.r[4] = (uint32_t)sid;
    ps2cell_recomp_syscall(&cpu, mem, 0x41u); /* DeleteSema */

    /* 3. Hardware MMIO: Scratchpad DMA (toSPR/fromSPR) & GS_CSR VSync toggle */
    ps2_ee_wr32(mem, 0x00060000u, 0xCAFEBABEu);
    ps2_ee_wr32(mem, 0x00060004u, 0x12345678u);
    ps2_ee_wr32(mem, 0x1000D410u, 0x00060000u); /* D9_MADR (toSPR) */
    ps2_ee_wr32(mem, 0x1000D420u, 1u);          /* D9_QWC = 1 qw */
    ps2_ee_wr32(mem, 0x1000D480u, 0x00000100u); /* D9_SADR = 0x100 */
    ps2_ee_wr32(mem, 0x1000D400u, 0x00000100u); /* D9_CHCR STR=1 */
    CHECK(ps2_ee_rd32(mem, 0x70000100u) == 0xCAFEBABEu &&
          ps2_ee_rd32(mem, 0x70000104u) == 0x12345678u,
          "Tier 1B MMIO DMAC Ch9 (toSPR) transfers EE RAM into 0x70000000 Scratchpad");

    uint64_t csr0 = ps2_ee_rd64(mem, 0x12001000u);
    uint64_t csr1 = ps2_ee_rd64(mem, 0x12001000u);
    CHECK(((csr0 ^ csr1) & (1ULL << 13)) != 0ULL,
          "Tier 1B MMIO GS_CSR (0x12001000) toggles FIELD bit for VSync loops");

    /* 4. PPU Register & Memory Model Microbenchmark checksum equivalence */
    ps2_recomp_bench_result_t br;
    ps2cell_recomp_run_microbench(50000u, &br);
    CHECK(br.checksum_ctx_le == br.checksum_local_le &&
          br.checksum_local_le == br.checksum_local_rev &&
          br.checksum_ctx_le != 0u,
          "Tier 1B PPU microbench (ctx-LE / local-LE / local-REV) produces bit-exact checksums");

    /* 4b. Exhaustive 16x16 alignment verification of VMX128 reversed-RAM bulk read */
    {
        uint8_t pat[384], dst_buf[416];
        for (uint32_t k = 0; k < sizeof(pat); ++k) pat[k] = (uint8_t)((k * 73u + 19u) & 0xFFu);
        ps2cell_recomp_mem_write(mem, 0x00070000u, pat, sizeof(pat));
        bool all_ok = true;
        for (uint32_t sa = 0u; sa < 16u && all_ok; ++sa) {
            for (uint32_t da = 0u; da < 16u && all_ok; ++da) {
                static const uint32_t lens[] = { 17u, 32u, 64u, 96u, 143u, 256u };
                for (uint32_t li = 0u; li < 6u; ++li) {
                    uint32_t ln = lens[li];
                    memset(dst_buf, 0xA5, sizeof(dst_buf));
                    ps2cell_recomp_mem_read(mem, 0x00070000u + sa, dst_buf + da, ln);
                    if (memcmp(dst_buf + da, pat + sa, ln) != 0) {
                        all_ok = false;
                        break;
                    }
                }
            }
        }
        CHECK(all_ok, "VMX128 reversed-RAM bulk read passes all 16x16 src/dst alignments (17..256 B)");
    }

    /* 4c. Fused unaligned 64-bit / 32-bit helpers (all 8 byte alignments in RAM & Scratchpad) */
    {
        bool u_ok = true;
        uint8_t base_pat[32];
        for (uint32_t k = 0; k < 32u; ++k) base_pat[k] = (uint8_t)(0x10u + k);
        for (uint32_t off = 0u; off < 8u && u_ok; ++off) {
            ps2cell_recomp_mem_write(mem, 0x00072000u, base_pat, 32u);
            uint64_t val64 = 0x1122334455667788ULL ^ ((uint64_t)off * 0x0101010101010101ULL);
            ps2_ee_wr64_u(mem, 0x00072000u + off, val64);
            if (ps2_ee_rd64_u(mem, 0x00072000u + off) != val64) u_ok = false;
            /* Verify neighboring bytes outside [off, off+8) were NOT clobbered */
            uint8_t chk[32];
            ps2cell_recomp_mem_read(mem, 0x00072000u, chk, 32u);
            for (uint32_t k = 0; k < 32u; ++k) {
                uint8_t exp = (k >= off && k < off + 8u) ? (uint8_t)(val64 >> ((k - off) * 8u)) : base_pat[k];
                if (chk[k] != exp) u_ok = false;
            }
            uint32_t val32 = 0xDEADBEEFu ^ (off * 0x01010101u);
            ps2_ee_wr32_u(mem, 0x00072010u + off, val32);
            if (ps2_ee_rd32_u(mem, 0x00072010u + off) != val32) u_ok = false;
            /* Scratchpad unaligned 64-bit round-trip */
            ps2_ee_wr64_u(mem, 0x70000200u + off, val64);
            if (ps2_ee_rd64_u(mem, 0x70000200u + off) != val64) u_ok = false;
        }
        CHECK(u_ok, "Fused ps2_ee_{rd,wr}{64,32}_u exact across all 8 alignments in RAM & Scratchpad");
    }

    /* 4d. Zero-LHS pure-register QFSRV matches byte-array reference across all 0..15 byte shifts */
    {
        uint64_t rt_lo = 0x0706050403020100ULL, rt_hi = 0x0F0E0D0C0B0A0908ULL;
        uint64_t rs_lo = 0x1716151413121110ULL, rs_hi = 0x1F1E1D1C1B1A1918ULL;
        uint8_t cat[32];
        ps2_wr_le64(cat + 0, rt_lo); ps2_wr_le64(cat + 8, rt_hi);
        ps2_wr_le64(cat + 16, rs_lo); ps2_wr_le64(cat + 24, rs_hi);
        bool q_ok = true;
        for (uint32_t sh = 0u; sh < 16u; ++sh) {
            uint64_t olo = 0, ohi = 0;
            ps2_qfsrv(rt_lo, rt_hi, rs_lo, rs_hi, sh * 8u, &olo, &ohi);
            if (olo != ps2_rd_le64(cat + sh) || ohi != ps2_rd_le64(cat + sh + 8u)) q_ok = false;
        }
        CHECK(q_ok, "Zero-LHS pure-register ps2_qfsrv matches reference across all 16 byte shifts");
    }

    /* 4e. Fast-ABI HLE memcpy & memset (RAM<->RAM, RAM<->SPR, unaligned) */
    {
        uint8_t src_b[137], out_b[137];
        for (uint32_t k = 0; k < sizeof(src_b); ++k) src_b[k] = (uint8_t)(k * 37u + 5u);
        ps2cell_recomp_mem_write(mem, 0x00073003u, src_b, sizeof(src_b));
        uint64_t r1 = ps2cell_hle_memcpy(&cpu, mem, 0x00073405u, 0x00073003u, sizeof(src_b));
        ps2cell_recomp_mem_read(mem, 0x00073405u, out_b, sizeof(out_b));
        bool mc_ok = (r1 == 0x00073405ULL) && (memcmp(src_b, out_b, sizeof(src_b)) == 0);
        /* RAM -> SPR -> RAM round-trip */
        ps2cell_hle_memcpy(&cpu, mem, 0x70000401u, 0x00073405u, sizeof(src_b));
        ps2cell_hle_memset(&cpu, mem, 0x00073807u, 0x5Au, sizeof(src_b));
        ps2cell_recomp_mem_read(mem, 0x00073807u, out_b, sizeof(out_b));
        for (uint32_t k = 0; k < sizeof(out_b); ++k) if (out_b[k] != 0x5Au) mc_ok = false;
        ps2cell_hle_memcpy(&cpu, mem, 0x00073807u, 0x70000401u, sizeof(src_b));
        ps2cell_recomp_mem_read(mem, 0x00073807u, out_b, sizeof(out_b));
        if (memcmp(src_b, out_b, sizeof(src_b)) != 0) mc_ok = false;
        CHECK(mc_ok, "Fast-ABI ps2cell_hle_memcpy & ps2cell_hle_memset exact across RAM & Scratchpad");
    }

    /* 4f. Clean-room VU0 VMX128 4x4 matrix multiply fast-path vs interpreter */
    {
        ps2_vu1_t vu0;
        ps2_vu1_init(&vu0, NULL, NULL);
        /* Emit standard 16-op VU0 4x4 multiply: vf28..31 = vf28..31 * vf24..27 */
        uint32_t m_le[34];
        const uint32_t VU_LO_NOP = 0x8000033Cu;
        for (uint32_t r = 0u; r < 4u; ++r) {
            uint32_t a = 28u + r, d = 28u + r;
            /* MULAx.xyzw ACC, vf24, vf(a)x: dest=0xF, ft=a, fs=24, hi_grp=6, op=0x3C */
            emit_vu1_insn(&m_le[(r * 4u + 0u) * 2u],
                          (0xFu << 21) | (a << 16) | (24u << 11) | (0x06u << 6) | 0x3Cu, VU_LO_NOP);
            /* MADDy.xyzw ACC, vf25, vf(a)y: hi_grp=2, op=0x3D */
            emit_vu1_insn(&m_le[(r * 4u + 1u) * 2u],
                          (0xFu << 21) | (a << 16) | (25u << 11) | (0x02u << 6) | 0x3Du, VU_LO_NOP);
            /* MADDz.xyzw ACC, vf26, vf(a)z: hi_grp=2, op=0x3E */
            emit_vu1_insn(&m_le[(r * 4u + 2u) * 2u],
                          (0xFu << 21) | (a << 16) | (26u << 11) | (0x02u << 6) | 0x3Eu, VU_LO_NOP);
            /* MADDw.xyzw vf(d), vf27, vf(a)w: op=0x0B (MADDbc bc=3), [E] on last row */
            uint32_t ebit = (r == 3u) ? (1u << 30) : 0u;
            emit_vu1_insn(&m_le[(r * 4u + 3u) * 2u],
                          ebit | (0xFu << 21) | (a << 16) | (27u << 11) | (d << 6) | 0x0Bu, VU_LO_NOP);
        }
        emit_vu1_insn(&m_le[32], 0x000002FFu, VU_LO_NOP); /* E-bit delay slot NOP */
        ps2_vu1_load_code(&vu0, 0x6Au, m_le, 17u);

        ps2_cpu_t vctx;
        ps2cell_recomp_cpu_reset(&vctx, 0x00100008u, 0x01FFF000u, 0x004AD500u);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                float av = (float)(r * 4 + c + 1) * 0.5f;
                float bv = (float)((c * 3 + r) % 7 - 2) * 0.25f;
                vctx.vf[28 + r].f[c] = av;
                vctx.vf[24 + r].f[c] = bv;
                vu0.vf[28 + r].f[c]  = av;
                vu0.vf[24 + r].f[c]  = bv;
            }
        }
        uint32_t rdm = 0, wrm = 0;
        int fast_hit = ps2_vu0_callms_fast(&vu0, 0x6Au, vctx.vf, vctx.vu0_acc, &rdm, &wrm);
        ps2_vu1_run_interp(&vu0, 0x6Au, 100u);
        bool mat_ok = (fast_hit == 1);
        for (int r = 0; r < 4 && mat_ok; ++r) {
            for (int c = 0; c < 4; ++c) {
                if (fabsf(vctx.vf[28 + r].f[c] - vu0.vf[28 + r].f[c]) > 1e-5f) mat_ok = false;
            }
        }
        for (int c = 0; c < 4 && mat_ok; ++c) {
            if (fabsf(vctx.vu0_acc[c] - vu0.acc[c]) > 1e-5f) mat_ok = false;
        }
        CHECK(mat_ok, "Clean-room VU0 VMX128 4x4 matrix multiply fast-path matches interpreter");
    }

    /* 5. Load retail SLUS_206.24 ELF directly from ISO into EE RAM (if present) */
    const char *iso = "reference/Simpsons, The - Hit & Run (USA).iso";
    if (ps2cell_cdvd_mount_iso(iso) == 0) {
        ps2cell_cd_file_t f;
        if (ps2cell_cdvd_search_file(&f, "\\SLUS_206.24;1") == 1) {
            uint8_t *elf_buf = (uint8_t *)malloc(f.size);
            if (elf_buf && ps2cell_cdvd_read_file_range(&f, 0, elf_buf, f.size) == (int64_t)f.size) {
                uint32_t entry = 0, end_va = 0;
                int lr = ps2cell_recomp_load_elf(elf_buf, f.size, &entry, &end_va);
                CHECK(lr == 0 && entry == 0x00100008u && end_va == 0x005253ECu,
                      "Tier 1B ELF loader loads retail SLUS_206.24 (entry=0x00100008, end=0x005253EC)");
                /* Verify entry instruction at 0x00100008 is a valid non-zero MIPS opcode */
                uint32_t insn0 = ps2_ee_rd32(mem, 0x00100008u);
                CHECK(insn0 != 0u && insn0 != 0xFFFFFFFFu,
                      "Tier 1B EE RAM at 0x00100008 holds live SLUS_206.24 MIPS entry instruction");
            }
            free(elf_buf);
        }
        ps2cell_cdvd_unmount();
    }

    /* Verify sceSifGetOtherData IOP -> EE transfer (used by streaming music CopyIopToIop) */
    {
        uint8_t *iop = ps2cell_iop_ram_base();
        uint8_t *ee_base = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
        uint8_t *rmem = ee_base + ps2cell_ee_ram_size();
#else
        uint8_t *rmem = ee_base;
#endif
        for (uint32_t i = 0; i < 96u; ++i) iop[0x0017E000u + i] = (uint8_t)(0xA5u ^ i);
        ps2_cpu_t gctx;
        memset(&gctx, 0, sizeof(gctx));
        gctx.r[4] = 0x00240000u; /* rd */
        gctx.r[5] = 0x0017E000u; /* src IOP */
        gctx.r[6] = 0x00240100u; /* dst EE */
        gctx.r[7] = 96u;         /* size */
        ps2cell_hle_sceSifGetOtherData(&gctx, rmem);
        uint8_t out_ee[96];
        ps2cell_recomp_mem_read(rmem, 0x00240100u, out_ee, sizeof(out_ee));
        CHECK(gctx.r[2] == 0ULL && memcmp(out_ee, iop + 0x0017E000u, 96u) == 0,
              "ps2cell_hle_sceSifGetOtherData copies IOP RAM payload accurately into EE RAM");
    }

    ps2cell_recomp_shutdown();
}

typedef struct {
    int s_in;
    int s_out;
    int iters;
    int ok;
} sema_ping_ctx_t;

static void sema_ping_worker(void *arg) {
    sema_ping_ctx_t *p = (sema_ping_ctx_t *)arg;
    p->ok = 1;
    for (int i = 0; i < p->iters; ++i) {
        if (WaitSema(p->s_in) != p->s_in) { p->ok = 0; break; }
        if (SignalSema(p->s_out) != 0)    { p->ok = 0; break; }
    }
}

static void test_ipu_and_fast_vram(void) {
    /* 1. Clean-room synthetic 1-macroblock MPEG-2 Intra bitstream (Y=Cb=Cr=128) + 0x000001B1 */
    static const uint8_t synth_mb[8] = {
        0xCAu, 0x52u, 0x91u, 0x10u, /* 1 (mbt=Intra) + 4x(100,10) + 2x(00,10) + 3 pad zeros */
        0x00u, 0x00u, 0x01u, 0xB1u  /* ISO/IEC 13818-2 / PS2 IPU Movie End start code */
    };
    uint8_t mb_rgba[1024];
    memset(mb_rgba, 0, sizeof(mb_rgba));
    uint32_t consumed = 0u;
    int mbs = ps2cell_ipu_decode_idec_frame(synth_mb, sizeof(synth_mb), 0x00u, mb_rgba, 4u, &consumed);
    bool px_ok = (mbs == 1 && consumed == 4u);
    for (int i = 0; i < 256 && px_ok; ++i) {
        if (mb_rgba[i * 4 + 0] != 130u || mb_rgba[i * 4 + 1] != 130u ||
            mb_rgba[i * 4 + 2] != 130u || mb_rgba[i * 4 + 3] != 0x80u) {
            px_ok = false;
        }
    }
    CHECK(px_ok, "IPU IDEC decodes synthetic MPEG-2 intra macroblock to exact BT.601 RGBA32 & stops at 0x000001B1");

    /* 2. Fast 8-pixel-per-column PSMCT32 unswizzler -> big-endian 0xFFRRGGBB (RSX A8R8G8B8) */
    uint8_t *vram = (uint8_t *)calloc(1u, PS2_GS_VRAM_SIZE);
    uint32_t argb[128 * 64];
    CHECK(vram != NULL, "Alloc 4 MB scratch GS VRAM for fast PSMCT32 rect test");
    if (vram) {
        for (uint32_t y = 0; y < 64u; ++y) {
            for (uint32_t x = 0; x < 128u; ++x) {
                uint32_t r = (x * 2u) & 0xFFu;
                uint32_t g = (y * 4u) & 0xFFu;
                uint32_t b = (x ^ y) & 0xFFu;
                uint32_t rgba_le = r | (g << 8) | (b << 16) | 0x80000000u;
                ps2_gs_vram_write_psmct32(vram, 64u, 2u, x, y, rgba_le);
            }
        }
        ps2_gs_decode_psmct32_rect_argb8(vram, 64u, 2u, 128u, 64u, argb);
        bool match = true;
        for (uint32_t y = 0; y < 64u && match; ++y) {
            for (uint32_t x = 0; x < 128u; ++x) {
                uint32_t r = (x * 2u) & 0xFFu;
                uint32_t g = (y * 4u) & 0xFFu;
                uint32_t b = (x ^ y) & 0xFFu;
                uint32_t exp = 0xFF000000u | (r << 16) | (g << 8) | b;
                if (argb[y * 128u + x] != exp) { match = false; break; }
            }
        }
        CHECK(match, "ps2_gs_decode_psmct32_rect_argb8 unswizzles multi-page PSMCT32 to exact 0xFFRRGGBB");
        free(vram);
    }

    /* 3. Lazy Linear-Hash GS TRXDIR staging vs eager swizzle bit-exactness (PSMT8 & PSMT4) */
    {
        ps2_gs_t gs_eager, gs_lazy;
        ps2_gs_init(&gs_eager, NULL, NULL);
        ps2_gs_init(&gs_lazy,  NULL, NULL);
        ps2_gs_enable_lazy(&gs_lazy, true);

        /* Build a GIF A+D TRXDIR + IMAGE packet uploading a 64x64 PSMT8 texture (4096 B = 256 QWs) */
        uint8_t pkt[(5u + 1u + 256u) * 16u];
        memset(pkt, 0, sizeof(pkt));
        /* Tag 0: 4 A+D regs */
        ps2_wr_le64(pkt + 0,  4ULL | (1ULL << 60));
        ps2_wr_le64(pkt + 8,  0x0EULL);
        /* BITBLTBUF: dbp=128 (4 pages), dbw=1, dpsm=0x13 (PSMT8) */
        ps2_wr_le64(pkt + 16, ((uint64_t)128u << 32) | ((uint64_t)1u << 48) | ((uint64_t)0x13u << 56));
        ps2_wr_le64(pkt + 24, 0x50ULL);
        /* TRXPOS: dsax=0, dsay=0 */
        ps2_wr_le64(pkt + 32, 0ULL);
        ps2_wr_le64(pkt + 40, 0x51ULL);
        /* TRXREG: 64x64 */
        ps2_wr_le64(pkt + 48, 64ULL | (64ULL << 32));
        ps2_wr_le64(pkt + 56, 0x52ULL);
        /* TRXDIR: Host->Local (0) */
        ps2_wr_le64(pkt + 64, 0ULL);
        ps2_wr_le64(pkt + 72, 0x53ULL);
        /* Tag 1: IMAGE (flg=2), nloop=256 */
        ps2_wr_le64(pkt + 80, 256ULL | (2ULL << 58) | (1ULL << 15));
        ps2_wr_le64(pkt + 88, 0ULL);
        for (uint32_t i = 0; i < 4096u; ++i) {
            pkt[96u + i] = (uint8_t)((i * 37u + 13u) & 0xFFu);
        }

        ps2_gs_feed_gif(&gs_eager, pkt, 5u + 1u + 256u);
        ps2_gs_feed_gif(&gs_lazy,  pkt, 5u + 1u + 256u);

        uint64_t tex0 = 128ULL | (1ULL << 14) | (0x13ULL << 20) | (6ULL << 26) | (6ULL << 30);
        const ps2_gs_lazy_slot_t *ls = ps2_gs_lookup_lazy_tex(&gs_lazy, tex0, 64u, 64u);
        CHECK(ls != NULL && ls->valid && !ls->materialized && ls->linear_hash != 0ULL,
              "Lazy GS TRXDIR stages 64x64 PSMT8 linearly with non-zero hash & zero eager swizzle");
        ps2_gs_materialize_slot(&gs_lazy, ls);
        CHECK(memcmp(gs_eager.vram, gs_lazy.vram, PS2_GS_VRAM_SIZE) == 0,
              "Lazy GS materialize produces 100% bit-exact 4 MB GS VRAM vs eager swizzle");

        ps2_gs_shutdown(&gs_lazy);
        ps2_gs_shutdown(&gs_eager);
    }

    /* 4. PS2 R5900 COP1 zero-division & RSQRT.S hardware semantics (no NaN/Inf!) */
    {
        float d00 = ps2_div_s(0.0f, 0.0f);
        float dn0 = ps2_div_s(-1.0f, 0.0f);
        float r0  = ps2_rsqrt_s(1.0f, 0.0f);
        float rn0 = ps2_rsqrt_s(-1.0f, 0.0f);
        float znorm = 0.0f * r0;
        CHECK(isfinite(d00) && d00 > 3.4e38f && isfinite(dn0) && dn0 < -3.4e38f,
              "ps2_div_s zero-divisor returns signed finite FLT_MAX (never NaN/Inf)");
        CHECK(isfinite(r0) && r0 > 3.4e38f && isfinite(rn0) && rn0 < -3.4e38f && znorm == 0.0f,
              "ps2_rsqrt_s(1,0) yields +FLT_MAX and 0*rsqrt(0)==0 (prevents camera NaN)");
        CHECK(fabsf(ps2_div_s(6.0f, 2.0f) - 3.0f) < 1e-6f &&
              fabsf(ps2_rsqrt_s(2.0f, 4.0f) - 1.0f) < 1e-6f,
              "ps2_div_s and ps2_rsqrt_s normal non-zero paths stay exact");
    }

    /* 5. libps2cell SELECT+L2 Overlay Menu, Perf HUD & Render Resolution Switcher */
    {
        ps2cell_overlay_set_display_size(1920u, 1080u);
        uint32_t rw = 0u, rh = 0u;
        ps2cell_overlay_get_render_size(&rw, &rh);
        CHECK(rw == 1920u && rh == 1080u && !ps2cell_overlay_is_visible(),
              "Overlay defaults to native 1920x1080 and hidden");

        /* Open with SELECT + L2 */
        uint16_t sup = ps2cell_overlay_handle_pad(PS2CELL_BTN_SELECT | PS2CELL_BTN_L2);
        CHECK(ps2cell_overlay_menu_is_open() && (sup & PS2CELL_BTN_SELECT) && (sup & PS2CELL_BTN_L2),
              "SELECT + L2 opens overlay menu and suppresses combo from guest");
        /* Holding combo must not flicker-close */
        ps2cell_overlay_handle_pad(PS2CELL_BTN_SELECT | PS2CELL_BTN_L2);
        CHECK(ps2cell_overlay_menu_is_open(), "Holding SELECT + L2 stays latched open");

        /* Release combo, press RIGHT on row 0 -> enables Perf Overlay */
        ps2cell_overlay_handle_pad(0u);
        sup = ps2cell_overlay_handle_pad(PS2CELL_BTN_RIGHT);
        CHECK(ps2cell_overlay_perf_is_enabled() && (sup & PS2CELL_BTN_RIGHT),
              "D-Pad Right on row 0 enables Perf Overlay and masks input from guest");

        /* Move to row 1 (Resolution) and cycle 1920x1080 -> 1280x720 -> 640x448 -> 1920x1080 */
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_DOWN);
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_RIGHT);
        ps2cell_overlay_get_render_size(&rw, &rh);
        bool ok720 = (rw == 1280u && rh == 720u);
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_RIGHT);
        ps2cell_overlay_get_render_size(&rw, &rh);
        bool ok448 = (rw == 640u && rh == 448u);
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_RIGHT);
        ps2cell_overlay_get_render_size(&rw, &rh);
        CHECK(ok720 && ok448 && rw == 1920u && rh == 1080u,
              "Resolution switcher cycles strictly 1920x1080 -> 1280x720 -> 640x448 -> 1920x1080");

        /* Rasterize both HUD + Menu into 512x256 ARGB8 buffer and verify non-empty output */
        static uint32_t osd_buf[PS2CELL_OSD_TEX_W * PS2CELL_OSD_TEX_H];
        memset(osd_buf, 0, sizeof(osd_buf));
        uint32_t hw = 0u, hh = 0u, mw = 0u, mh = 0u;
        bool redrawn = ps2cell_overlay_render_argb8(osd_buf, &hw, &hh, &mw, &mh);
        uint32_t nz_hud = 0u, nz_menu = 0u;
        for (uint32_t i = 0; i < PS2CELL_OSD_TEX_W * PS2CELL_OSD_HUD_H; ++i)
            if (osd_buf[i]) nz_hud++;
        for (uint32_t i = PS2CELL_OSD_TEX_W * PS2CELL_OSD_MENU_Y;
             i < PS2CELL_OSD_TEX_W * PS2CELL_OSD_TEX_H; ++i)
            if (osd_buf[i]) nz_menu++;
        CHECK(redrawn && hw > 0u && hh > 0u && mw > 0u && mh > 0u && nz_hud > 5000u && nz_menu > 20000u,
              "Overlay rasterizes both Perf HUD and SELECT+L2 Menu into 512x256 ARGB8 atlas");

        /* Close menu with SELECT + L2; Perf HUD remains enabled */
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_SELECT | PS2CELL_BTN_L2);
        ps2cell_overlay_handle_pad(0u);
        CHECK(!ps2cell_overlay_menu_is_open() && ps2cell_overlay_perf_is_enabled(),
              "SELECT + L2 closes menu while keeping Perf HUD active");

        /* Re-open menu, move to row 2 (Exit to XMB) and press CROSS -> requests clean exit */
        ps2cell_overlay_handle_pad(PS2CELL_BTN_SELECT | PS2CELL_BTN_L2);
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_DOWN);
        ps2cell_overlay_handle_pad(0u);
        ps2cell_overlay_handle_pad(PS2CELL_BTN_CROSS);
        ps2cell_overlay_handle_pad(0u);
        CHECK(!ps2cell_overlay_menu_is_open() && !ps2cell_poll_system(),
              "Exit to XMB row closes menu and triggers clean ps2cell_request_exit()");
    }

    /* 6. Zero-Reverse 1-Pass Fused Copy+Hash REV_MEM PATH3 TRXDIR bit-exactness */
    {
        ps2_gs_t gs_fwd, gs_rev;
        CHECK(ps2_gs_init(&gs_fwd, NULL, NULL) == 0 && ps2_gs_init(&gs_rev, NULL, NULL) == 0,
              "Allocated dual GS instances for REV_MEM lazy TRXDIR equivalence test");
        ps2_gs_enable_lazy(&gs_rev, true);

        /* 64x32 PSMT8 texture (2048 bytes = 128 qwords) */
        const uint32_t W = 64u, H = 32u, NBYTES = W * H, NQW = NBYTES / 16u;
        uint8_t fwd_tex[2048] __attribute__((aligned(16)));
        uint8_t rev_tex[2048] __attribute__((aligned(16)));
        for (uint32_t i = 0; i < NBYTES; ++i) {
            fwd_tex[i] = (uint8_t)((i * 37u + 13u) ^ (i >> 3));
            rev_tex[NBYTES - 1u - i] = fwd_tex[i];
        }
        /* Build A+D TRXDIR header + IMAGE GIFtag (6 qwords) */
        uint8_t hdr[6 * 16];
        memset(hdr, 0, sizeof(hdr));
        /* GIFtag: NLOOP=4, EOP=0, FLG=PACKED(0), NREG=1, REGS=A+D(0xE) */
        ps2_wr_le64(hdr + 0,  4ULL | (1ULL << 60));
        ps2_wr_le64(hdr + 8,  0xEULL);
        /* BITBLTBUF: DBP=64 (page 2), DBW=1, DPSM=PSMT8(0x13) */
        ps2_wr_le64(hdr + 16, ((uint64_t)64u << 32) | ((uint64_t)1u << 48) | ((uint64_t)0x13u << 56));
        ps2_wr_le64(hdr + 24, 0x50ULL);
        /* TRXPOS: 0 */
        ps2_wr_le64(hdr + 32, 0ULL);
        ps2_wr_le64(hdr + 40, 0x51ULL);
        /* TRXREG: 64x32 */
        ps2_wr_le64(hdr + 48, (uint64_t)W | ((uint64_t)H << 32));
        ps2_wr_le64(hdr + 56, 0x52ULL);
        /* TRXDIR: Host->Local (0) */
        ps2_wr_le64(hdr + 64, 0ULL);
        ps2_wr_le64(hdr + 72, 0x53ULL);
        /* GIFtag IMAGE: NLOOP=NQW, EOP=1, FLG=IMAGE(2) */
        ps2_wr_le64(hdr + 80, (uint64_t)NQW | (1ULL << 15) | (2ULL << 58));
        ps2_wr_le64(hdr + 88, 0ULL);

        ps2_gs_feed_gif(&gs_fwd, hdr, 6u);
        ps2_gs_feed_gif(&gs_fwd, fwd_tex, NQW);

        ps2_gs_feed_gif(&gs_rev, hdr, 6u);
        int ok_rev = ps2_gs_feed_gif_rev_ram(&gs_rev, rev_tex, NBYTES);
        uint64_t tex0 = (uint64_t)64u | ((uint64_t)1u << 14) | ((uint64_t)0x13u << 20);
        const ps2_gs_lazy_slot_t *slot = ps2_gs_lookup_lazy_tex(&gs_rev, tex0, W, H);
        uint64_t h0 = slot ? slot->linear_hash : 0ULL;
        CHECK(ok_rev == 1 && slot != NULL && slot->reversed == 1u && slot->skipped_copy == 0u && h0 != 0ULL,
              "ps2_gs_feed_gif_rev_ram stages first-time reversed PSMT8 upload into lazy_ring");
        ps2_gs_materialize_slot(&gs_rev, slot);
        CHECK(memcmp(gs_fwd.vram, gs_rev.vram, PS2_GS_VRAM_SIZE) == 0,
              "Lazy-reversed TRXDIR materializes bit-identically to eager forward GS VRAM swizzle");

        /* Register hash as RSX-cached -> 2nd upload skips lazy_ring copy & reclaims cursor! */
        ps2_gs_note_cached_pixel_hash(&gs_rev, h0);
        uint32_t cursor_before = gs_rev.lazy_cursor;
        memset(gs_rev.vram, 0, PS2_GS_VRAM_SIZE);
        ps2_gs_feed_gif(&gs_rev, hdr, 6u);
        int ok_rev2 = ps2_gs_feed_gif_rev_ram(&gs_rev, rev_tex, NBYTES);
        const ps2_gs_lazy_slot_t *slot2 = ps2_gs_lookup_lazy_tex(&gs_rev, tex0, W, H);
        CHECK(ok_rev2 == 1 && slot2 != NULL && slot2->skipped_copy == 1u &&
              slot2->linear_hash == h0 && gs_rev.lazy_cursor == cursor_before,
              "Known-cached REV_MEM upload hashes read-only, skips lazy_ring copy & reclaims cursor");
        /* Fallback materialization from skipped_copy slot must match eager VRAM & never mutate rev_tex */
        uint8_t rev_backup[2048];
        memcpy(rev_backup, rev_tex, NBYTES);
        ps2_gs_materialize_slot(&gs_rev, slot2);
        CHECK(memcmp(gs_fwd.vram, gs_rev.vram, PS2_GS_VRAM_SIZE) == 0 &&
              memcmp(rev_tex, rev_backup, NBYTES) == 0,
              "Zero-copy skipped_copy fallback materializes bit-identically without mutating EE RAM");

        ps2_gs_shutdown(&gs_fwd);
        ps2_gs_shutdown(&gs_rev);
    }

    /* 7. Lock-Free Atomic CAS EE Semaphore Fast-Path & Contended Producer/Consumer Stress */
    {
        struct SemaParam sp;
        memset(&sp, 0, sizeof(sp));
        sp.initCount = 1;
        sp.maxCount  = 4;
        int sid = CreateSema(&sp);
        CHECK(sid > 0, "CreateSema for lock-free CAS test");
        bool fast_ok = true;
        for (int i = 0; i < 5000; ++i) {
            if (WaitSema(sid) != sid) { fast_ok = false; break; }
            if (PollSema(sid) != -1)  { fast_ok = false; break; }
            if (SignalSema(sid) != 0) { fast_ok = false; break; }
        }
        /* Drain to 0, then verify contended ping-pong across 2 EE threads (no lost wakeups!) */
        if (PollSema(sid) != sid) fast_ok = false;
        CHECK(fast_ok, "Lock-free uncontended WaitSema/PollSema/SignalSema passes 5000 iterations");

        struct SemaParam sp2;
        memset(&sp2, 0, sizeof(sp2));
        sp2.initCount = 0;
        sp2.maxCount  = 8;
        int sid_pong = CreateSema(&sp2);
        sema_ping_ctx_t pctx = { .s_in = sid, .s_out = sid_pong, .iters = 1000, .ok = 0 };
        struct ThreadParam tp;
        memset(&tp, 0, sizeof(tp));
        tp.entry = sema_ping_worker;
        tp.initPriority = 32;
        int wtid = CreateThread(&tp);
        CHECK(wtid > 1 && StartThread(wtid, &pctx) == 0, "Spawned worker thread for contended semaphore stress");
        bool pong_ok = true;
        for (int i = 0; i < pctx.iters; ++i) {
            if (SignalSema(sid) != 0)            { pong_ok = false; break; }
            if (WaitSema(sid_pong) != sid_pong)  { pong_ok = false; break; }
        }
        DeleteThread(wtid);
        CHECK(pong_ok && pctx.ok == 1 && PollSema(sid) == -1 && PollSema(sid_pong) == -1,
              "Lock-free CAS + SLOW_BIT contended ping-pong passes 1000 cross-thread handoffs (0 lost wakeups)");
        DeleteSema(sid_pong);
        DeleteSema(sid);
    }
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
    test_eekernel_and_mc();
    test_ps2_gfx_pipeline();
    test_ipu_and_fast_vram();
    test_tier1b_recomp_layer();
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
