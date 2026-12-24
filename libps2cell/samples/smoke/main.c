/* P0 PS3 Hardware Smoke Test for libps2cell (compiles via ppu-gcc + PSL1GHT + sprxlinker). */

#include "ps2cell/mem.h"
#include "ps2cell/ps2cell.h"
#include "ps2cell/rsxcmd.h"
#include "ps2cell/spu2_shared.h"

#include <unistd.h>

extern const uint8_t spu2_spu_elf[];

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    ps2cell_config_t cfg = {
        .mode           = PS2CELL_MODE_TIER1_UNIVERSAL,
        .ee_arena_bytes = PS2_EE_RAM_SIZE_DEFAULT,
        .iso_path       = "/dev_hdd0/game/SHAR00001/USRDIR/disc.iso",
        .hdd_root       = "/dev_hdd0/game/SHAR00001/USRDIR",
        .udp_log_host   = NULL,
        .udp_log_port   = 0
    };

    if (ps2cell_init(&cfg) != 0) {
        return 1;
    }

    int rsx_ok = ps2cell_rsxcmd_selftest();
    ps2cell_log("ps2cell P0 smoke: ee_ram=%p (dma_safe=%d), spr=%p, spu2_elf=%p, rsxcmd=%d\n",
                (void *)ps2cell_ee_ram_base(),
                (int)ps2cell_ea_is_dma_safe(ps2cell_ee_ram_base()),
                (void *)ps2cell_scratchpad_base(),
                (const void *)spu2_spu_elf,
                rsx_ok);

    /* Wait briefly while polling XMB exit callbacks */
    for (int i = 0; i < 60 && ps2cell_poll_system(); ++i) {
        usleep(16667);
    }

    ps2cell_shutdown();
    return rsx_ok == 0 ? 0 : 2;
}
