/* Clean-Room PS2 Static Recompilation Launcher over libps2cell Tier 1B.
 * Mounts the user-supplied PS2 ISO9660 disc image, loads the retail ELF into
 * the 32-bit EE RAM arena, registers all statically lifted functions + any
 * optional native hooks, and begins execution at PS2_RECOMP_ENTRY_PC.
 *
 * Works identically on Big-Endian PPC64 Host (QEMU bring-up & trace) and
 * real PlayStation 3 hardware (PSL1GHT + Cell + RSX + SPE 0 SPU2). */

#include "ps2cell/cdvd.h"
#include "ps2cell/gfx_pipeline.h"
#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/recomp.h"
#include "ps2cell/spu2.h"
#include "sce/libcdvd.h"
#include "sce/libmc.h"

#include "recomp_decls.h"

extern void shar_radsound_rpc_register(void);
#if defined(PS2CELL_PS3)
extern const uint8_t shar_vif_vu1_spu_elf[];
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if !defined(PS2CELL_PS3)
#include <signal.h>
#include <unistd.h>
static ps2_cpu_t *g_watchdog_cpu = NULL;
static void watchdog_handler(int sig) {
    (void)sig;
    if (g_watchdog_cpu) {
        fprintf(stderr, "\n[WATCHDOG] pc=0x%08x ra=0x%08x syscalls=%llu indirect=%llu\n",
                g_watchdog_cpu->pc, (uint32_t)g_watchdog_cpu->r[31],
                (unsigned long long)g_watchdog_cpu->syscalls_executed,
                (unsigned long long)g_watchdog_cpu->indirect_calls);
        fflush(stderr);
    }
    _exit(124);
}
#endif

#if defined(PS2CELL_PS3)
#include <sys/process.h>
SYS_PROCESS_PARAM(1001, 0x100000);
#endif

#ifndef PS2_RECOMP_DEFAULT_ISO
#if defined(PS2CELL_PS3)
#define PS2_RECOMP_DEFAULT_ISO "/dev_hdd0/game/SHAR00001/USRDIR/disc.iso"
#else
#define PS2_RECOMP_DEFAULT_ISO "reference/Simpsons, The - Hit & Run (USA).iso"
#endif
#endif

#ifndef PS2_RECOMP_DEFAULT_ELF
#define PS2_RECOMP_DEFAULT_ELF "\\SLUS_206.24;1"
#endif

int main(int argc, char **argv) {
    const char *iso_path = PS2_RECOMP_DEFAULT_ISO;
    if (argc > 1 && argv[1] && argv[1][0]) {
#if defined(PS2CELL_PS3)
        /* PS3loadX passes the launched SELF filename as argv[1]; only treat
         * argv[1] as an ISO path on PS3 if it is an explicit /dev_* path. */
        if (strncmp(argv[1], "/dev_", 5) == 0) {
            iso_path = argv[1];
        }
#else
        iso_path = argv[1];
#endif
    }

    ps2cell_config_t cfg = {
        .mode           = PS2CELL_MODE_TIER1_UNIVERSAL,
        .ee_arena_bytes = PS2_EE_RAM_SIZE_DEFAULT,
        .iso_path       = iso_path,
        .hdd_root       = "/dev_hdd0/game/SHAR00001/USRDIR",
#ifdef PS2CELL_LOG_IP
        .udp_log_host   = PS2CELL_LOG_IP,
        .udp_log_port   = 18194u
#else
        .udp_log_host   = NULL,
        .udp_log_port   = 0
#endif
    };

    if (ps2cell_init(&cfg) != 0) {
        return 1;
    }
#if defined(PS2CELL_PS3)
    ps2cell_mc_set_root("/dev_hdd0/game/SHAR00001/USRDIR/mc0");
#else
    ps2cell_mc_set_root("build/mc0");
#endif
    sceMcInit();

    ps2cell_spu2_init();
    ps2cell_gfx_init();
    ps2cell_rsx_init(0u, 0u);
    ps2cell_rsx_attach_gs(ps2cell_get_gs());
    ps2cell_rsx_begin_frame(0xFF000000u);
#if defined(PS2CELL_PS3)
    ps2cell_vif_spu_init(shar_vif_vu1_spu_elf);
#endif

    if (ps2cell_recomp_init(PS2_RECOMP_TEXT_BASE, PS2_RECOMP_TEXT_SIZE) != 0) {
        ps2cell_log("recomp_main: failed to init Tier 1B dispatch table\n");
        return 2;
    }
    shar_radsound_rpc_register();
    ps2_recomp_register_all();

    /* Load retail ELF segments directly into EE RAM */
    ps2cell_cd_file_t elf_file;
    if (ps2cell_cdvd_search_file(&elf_file, PS2_RECOMP_DEFAULT_ELF) != 1) {
        ps2cell_log("recomp_main: ELF '%s' not found in ISO '%s'\n",
                    PS2_RECOMP_DEFAULT_ELF, iso_path);
        return 3;
    }

    uint8_t *elf_buf = (uint8_t *)malloc(elf_file.size);
    if (!elf_buf) {
        ps2cell_log("recomp_main: OOM reading ELF (%u bytes)\n", (unsigned)elf_file.size);
        return 4;
    }
    if (ps2cell_cdvd_read_file_range(&elf_file, 0, elf_buf, elf_file.size) != (int64_t)elf_file.size) {
        free(elf_buf);
        ps2cell_log("recomp_main: failed reading ELF from ISO\n");
        return 5;
    }

    uint32_t entry_pc = 0, end_addr = 0;
    if (ps2cell_recomp_load_elf(elf_buf, elf_file.size, &entry_pc, &end_addr) != 0) {
        free(elf_buf);
        ps2cell_log("recomp_main: ELF32 load failed\n");
        return 6;
    }
    free(elf_buf);

    ps2_cpu_t cpu;
    ps2cell_recomp_cpu_reset(&cpu, entry_pc, 0x01FFF000u, 0x004AD500u);

    uint8_t *mem = ps2cell_ee_ram_base();
#if PS2CELL_RECOMP_REV_MEM
    mem += ps2cell_ee_ram_size();
#endif

    ps2cell_log("recomp_main: booting guest ELF entry=0x%08x end=0x%08x (text=0x%08x..0x%08x)\n",
                entry_pc, end_addr, PS2_RECOMP_TEXT_BASE,
                PS2_RECOMP_TEXT_BASE + PS2_RECOMP_TEXT_SIZE);

#if !defined(PS2CELL_PS3)
    const char *wd = getenv("SHAR_WATCHDOG_SEC");
    if (wd && atoi(wd) > 0) {
        g_watchdog_cpu = &cpu;
        signal(SIGALRM, watchdog_handler);
        alarm((unsigned)atoi(wd));
    }
#endif

    ps2cell_recomp_prof_start(&cpu);
    ps2cell_ee_cpu_acquire();
    ps2cell_recomp_call(&cpu, mem, entry_pc);
    ps2cell_ee_cpu_release();
    ps2cell_recomp_prof_stop();

    ps2cell_log("recomp_main: guest exited (halt=%u, pc=0x%08x, syscalls=%llu, indirect=%llu)\n",
                cpu.halt, cpu.pc,
                (unsigned long long)cpu.syscalls_executed,
                (unsigned long long)cpu.indirect_calls);

    ps2cell_recomp_shutdown();
    ps2cell_vif_spu_shutdown();
    ps2cell_rsx_shutdown();
    ps2cell_gfx_shutdown();
    ps2cell_spu2_shutdown();
    ps2cell_shutdown();
    return 0;
}
