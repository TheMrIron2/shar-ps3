/* PPU Host/PS3 Launcher for Dedicated SPE 0 48-Voice PS2 SPU2 Synthesizer.
 * On PS3 (PSL1GHT): opens 48 kHz 2-ch LV2 audioPort, allocates 128-byte aligned
 * shared state + 2 MB virtual SPU2 RAM (< 0xC0000000), and launches spu2_spu.elf
 * on its own dedicated SPE thread (strictly isolated from multi-ms SPE jobs!). */

#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/spu2.h"

#include <string.h>
#include <unistd.h>

static ps2_spu2_shared_t *g_spu2_sh  = NULL;
static uint8_t           *g_spu2_ram = NULL;
static int                g_spu2_inited = 0;

#if defined(PS2CELL_PS3)
#include <audio/audio.h>
#include <lv2/spu.h>
#include <sys/spu.h>

extern const uint8_t spu2_spu_elf[];

static sysSpuImage       g_spu2_img;
static sys_spu_group_t   g_spu2_grp;
static sys_spu_thread_t  g_spu2_thr;
static u32               g_audio_port = 0;
static int               g_audio_started = 0;
static int               g_spu_started = 0;
#endif

int ps2cell_spu2_init(void) {
    if (g_spu2_inited) return 0;

    g_spu2_sh  = (ps2_spu2_shared_t *)ps2cell_dma_alloc(128u, sizeof(ps2_spu2_shared_t));
    g_spu2_ram = (uint8_t *)ps2cell_dma_alloc(128u, PS2_SPU2_RAM_SIZE);
    if (!g_spu2_sh || !g_spu2_ram) {
        ps2cell_spu2_shutdown();
        return -1;
    }

    g_spu2_sh->spu2_ram_ea  = (uint64_t)(uintptr_t)g_spu2_ram;
    g_spu2_sh->master_vol_l = 0x3FFFu;
    g_spu2_sh->master_vol_r = 0x3FFFu;

#if defined(PS2CELL_PS3)
    audioPortParam  params;
    audioPortConfig config;
    memset(&params, 0, sizeof(params));
    params.numChannels = AUDIO_PORT_2CH;
    params.numBlocks   = AUDIO_BLOCK_16;

    if (audioInit() == 0 &&
        audioPortOpen(&params, &g_audio_port) == 0 &&
        audioGetPortConfig(g_audio_port, &config) == 0 &&
        audioPortStart(g_audio_port) == 0)
    {
        g_audio_started = 1;
        g_spu2_sh->port_data_ea = (uint64_t)config.audioDataStart;
        g_spu2_sh->port_read_ea = (uint64_t)config.readIndex;
        g_spu2_sh->port_blocks  = (uint32_t)config.numBlocks;

        /* GameOS provides 6 user SPEs (already initialized if called twice -> safe to ignore err) */
        sysSpuInitialize(6, 0);
        if (sysSpuImageImport(&g_spu2_img, spu2_spu_elf, SPU_IMAGE_PROTECT) == 0) {
            sysSpuThreadGroupAttribute gattr;
            sysSpuThreadAttribute      tattr;
            sysSpuThreadArgument       arg;

            sysSpuThreadGroupAttributeInitialize(gattr);
            sysSpuThreadGroupAttributeName(gattr, "ps2_spu2");
            sysSpuThreadAttributeInitialize(tattr);
            sysSpuThreadAttributeName(tattr, "ps2_spu2");
            sysSpuThreadArgumentInitialize(arg);
            arg.arg0 = (u64)(uintptr_t)g_spu2_sh;

            if (sysSpuThreadGroupCreate(&g_spu2_grp, 1, 100, &gattr) == 0 &&
                sysSpuThreadInitialize(&g_spu2_thr, g_spu2_grp, 0, &g_spu2_img, &tattr, &arg) == 0 &&
                sysSpuThreadGroupStart(g_spu2_grp) == 0)
            {
                g_spu_started = 1;
                ps2cell_log("ps2cell_spu2: SPE 0 48-voice SPU2 active (48 kHz, %u blocks, ram=%p)\n",
                            g_spu2_sh->port_blocks, (void *)g_spu2_ram);
            }
        }
    } else {
        ps2cell_log("ps2cell_spu2: warning: audioPort open failed (running silent)\n");
    }
#endif

    g_spu2_inited = 1;
    return 0;
}

void ps2cell_spu2_shutdown(void) {
#if defined(PS2CELL_PS3)
    if (g_spu_started && g_spu2_sh) {
        g_spu2_sh->shutdown_req = 1u;
        __asm__ volatile("sync" ::: "memory");
        sysSpuThreadWriteMb(g_spu2_thr, 1u);
        u32 cause = 0, status = 0;
        sysSpuThreadGroupJoin(g_spu2_grp, &cause, &status);
        sysSpuThreadGroupDestroy(g_spu2_grp);
        sysSpuImageClose(&g_spu2_img);
        g_spu_started = 0;
    }
    if (g_audio_started) {
        audioPortStop(g_audio_port);
        audioPortClose(g_audio_port);
        audioQuit();
        g_audio_started = 0;
    }
#endif
    ps2cell_dma_free(g_spu2_ram);
    ps2cell_dma_free(g_spu2_sh);
    g_spu2_ram = NULL;
    g_spu2_sh  = NULL;
    g_spu2_inited = 0;
}

int ps2cell_spu2_upload_ram(uint32_t spu2_addr, const void *src, size_t bytes) {
    if (!g_spu2_ram || !src) return -1;
    if (spu2_addr >= PS2_SPU2_RAM_SIZE || bytes > (PS2_SPU2_RAM_SIZE - spu2_addr)) {
        return -1;
    }
    memcpy(g_spu2_ram + spu2_addr, src, bytes);
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
    return 0;
}

int ps2cell_spu2_zero_ram(uint32_t spu2_addr, size_t bytes) {
    if (!g_spu2_ram) return -1;
    if (spu2_addr >= PS2_SPU2_RAM_SIZE) return -1;
    if (bytes > (PS2_SPU2_RAM_SIZE - spu2_addr)) bytes = PS2_SPU2_RAM_SIZE - spu2_addr;
    memset(g_spu2_ram + spu2_addr, 0, bytes);
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
    return 0;
}

uint8_t *ps2cell_spu2_ram_base(void) {
    return g_spu2_ram;
}

void ps2cell_spu2_voice_set_pitch(uint32_t voice, uint32_t pitch) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return;
    g_spu2_sh->voices[voice].pitch = pitch;
}

void ps2cell_spu2_voice_set_vol(uint32_t voice, int16_t vol_l, int16_t vol_r) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return;
    g_spu2_sh->voices[voice].vol_left  = vol_l;
    g_spu2_sh->voices[voice].vol_right = vol_r;
}

void ps2cell_spu2_voice_set_start(uint32_t voice, uint32_t start_addr) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return;
    ps2_spu2_voice_t *vc = &g_spu2_sh->voices[voice];
    uint32_t aligned = start_addr & 0x1FFFF0u;
    vc->start_addr = aligned;
    if (!(vc->flags & PS2_SPU2_VOICE_ACTIVE)) {
        vc->cur_addr = aligned;
        vc->spu_nax  = aligned;
    }
}

void ps2cell_spu2_voice_set_loop(uint32_t voice, uint32_t loop_addr) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return;
    g_spu2_sh->voices[voice].loop_addr = loop_addr & 0x1FFFF0u;
}

void ps2cell_spu2_voice_keyon_current(uint32_t voice) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return;
    ps2_spu2_voice_t *vc = &g_spu2_sh->voices[voice];
    vc->spu_nax  = vc->start_addr;
    vc->spu_endx = 0u;
    vc->flags = PS2_SPU2_VOICE_ACTIVE | PS2_SPU2_VOICE_KEYON;
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
    vc->keyon_seq++;
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
}

int ps2cell_spu2_voice_keyon(uint32_t voice, uint32_t start_addr, uint32_t pitch,
                             int16_t vol_l, int16_t vol_r) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return -1;
    ps2_spu2_voice_t *vc = &g_spu2_sh->voices[voice];
    vc->start_addr = start_addr & 0x1FFFF0u;
    vc->loop_addr  = vc->start_addr;
    vc->cur_addr   = vc->start_addr;
    vc->spu_nax    = vc->start_addr;
    vc->spu_endx   = 0u;
    vc->pitch      = pitch;
    vc->vol_left   = vol_l;
    vc->vol_right  = vol_r;
    vc->phase      = PS2_SPU2_VAG_BLOCK_SAMPS << 12;
    vc->s_1        = 0;
    vc->s_2        = 0;
    vc->flags      = PS2_SPU2_VOICE_ACTIVE | PS2_SPU2_VOICE_KEYON;
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
    vc->keyon_seq++;
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
    return 0;
}

void ps2cell_spu2_voice_keyoff(uint32_t voice) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return;
    ps2_spu2_voice_t *vc = &g_spu2_sh->voices[voice];
    vc->flags &= ~PS2_SPU2_VOICE_ACTIVE;
    vc->flags |= PS2_SPU2_VOICE_KEYOFF;
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
    vc->keyoff_seq++;
#if defined(PS2CELL_PS3)
    __asm__ volatile("lwsync" ::: "memory");
#endif
}

uint32_t ps2cell_spu2_voice_get_nax(uint32_t voice) {
    if (!g_spu2_sh || voice >= PS2_SPU2_TOTAL_VOICES) return 0u;
    ps2_spu2_voice_t *vc = &g_spu2_sh->voices[voice];
    /* Stopped voices report start_addr (SSA) so streaming audio players that
     * reuse a voice channel before KeyOn never observe a stale NAX from a prior clip! */
    if (!(vc->flags & PS2_SPU2_VOICE_ACTIVE)) {
        return vc->start_addr;
    }
    uint32_t nax = vc->spu_nax;
    return nax ? nax : vc->start_addr;
}

uint32_t ps2cell_spu2_get_endx(uint32_t core) {
    if (!g_spu2_sh || core >= PS2_SPU2_CORES) return 0u;
    uint32_t mask = 0u;
    uint32_t base = core * PS2_SPU2_VOICES_PER_CORE;
    for (uint32_t v = 0; v < PS2_SPU2_VOICES_PER_CORE; ++v) {
        if (g_spu2_sh->voices[base + v].spu_endx) {
            mask |= (1u << v);
        }
    }
    return mask;
}

uint32_t ps2cell_spu2_blocks_mixed(void) {
    return g_spu2_sh ? g_spu2_sh->blocks_mixed : 0u;
}
