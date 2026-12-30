# shar-ps3 & libps2cell Master Makefile
# Run inside the Docker toolchain container (shar-host:1 or ppc64-qemu-test:6):
#   make host-test    # Build & run deterministic big-endian PPC64 QEMU tests
#   make ps3          # Cross-compile libps2cell (PPU + SPU ELFs) + P0 PS3 smoke ELF
#   make all          # Both host-test and ps3
#   make clean

SHAR_BACKEND ?= ps2_tier1

BUILD_DIR    := build
HOST_DIR     := $(BUILD_DIR)/host
PS3_DIR      := $(BUILD_DIR)/ps3
SPU_DIR      := $(BUILD_DIR)/spu

# Toolchain binaries (available inside shar-host / ppc64-qemu-test)
HOST_CC      := powerpc64-linux-gnu-gcc
HOST_CXX     := powerpc64-linux-gnu-g++
QEMU_PPC64   := qemu-ppc64 -L /usr/powerpc64-linux-gnu

PPU_CC       := ppu-gcc
PPU_CXX      := ppu-g++
PPU_AR       := ppu-ar
PPU_STRIP    := ppu-strip
PPU_OBJCOPY  := ppu-objcopy
SPU_CC       := spu-gcc
SPU_SIZE     := spu-size
RSX_CGC      := rsx-cgc
BIN2S        := bin2s
SPRXLINKER   := sprxlinker
MAKE_SELF    := make_self
FSELF        := fself
MAKE_SELF_NP := make_self_npdrm
PKG_FINALIZE := package_finalize
SFO_TOOL     := sfo
PKG_TOOL     := pkg

PS3_APPID    := PS2C00001
PS3_CONTENT  := UP0001-$(PS3_APPID)_00-0000000000000000

PS3DEV       ?= /usr/local/ps3dev
PSL1GHT      ?= $(PS3DEV)

# Common include paths (strictly one-way: libps2cell NEVER includes src/ or reference/)
LIB_INC      := -Ilibps2cell/include -Ilibps2cell/include/sce
LIB_HDRS     := $(wildcard libps2cell/include/ps2cell/*.h libps2cell/include/sce/*.h)

WARN_FLAGS   := -Wall -Wextra -Werror=implicit-function-declaration -Wno-unused-parameter
REV_MEM      ?= 1
HOST_CFLAGS  := -O2 -g -std=gnu11 -fno-strict-aliasing $(WARN_FLAGS) $(LIB_INC) -DPS2CELL_HOST=1 -DPS2CELL_RECOMP_REV_MEM=$(REV_MEM)
PPU_CFLAGS   := -O2 -g -std=gnu11 -mcpu=cell -mhard-float -ffunction-sections -fdata-sections \
                -fno-strict-aliasing $(WARN_FLAGS) $(LIB_INC) \
                -I$(PSL1GHT)/ppu/include -DPS2CELL_PS3=1 -DPS2CELL_RECOMP_REV_MEM=$(REV_MEM) \
                $(if $(LOG_IP),-DPS2CELL_LOG_IP='"$(LOG_IP)"')
PPU_CXXFLAGS := -O2 -g -std=gnu++11 -mcpu=cell -mhard-float -ffunction-sections -fdata-sections \
                -frtti -fno-exceptions -fno-strict-aliasing \
                $(WARN_FLAGS) $(LIB_INC) -I$(PSL1GHT)/ppu/include -DPS2CELL_PS3=1
PPU_LDFLAGS  := -L$(PSL1GHT)/ppu/lib
PPU_LIBS     := -laudio -lrsx -lgcm_sys -lio -lnet -lsysutil -lsysmodule -lrt -llv2 -lm

SPU_CFLAGS   := -O2 -std=gnu11 -Wall -Wextra -Wno-unused-parameter -ffunction-sections -fdata-sections \
                -I$(PS3DEV)/spu/include -Ilibps2cell/include

# Core platform-independent libps2cell C sources
LIB_CORE_SRCS := \
	libps2cell/src/mem/ee_mem.c \
	libps2cell/src/kernel/eekernel.c \
	libps2cell/src/iop/sif_rpc.c \
	libps2cell/src/cdvd/iso9660.c \
	libps2cell/src/mc/memcard.c \
	libps2cell/src/spu/spu2_vag.c \
	libps2cell/src/spu/spu2_host.c \
	libps2cell/src/spu/vif_spu_host.c \
	libps2cell/src/gfx/rsxcmd_verify.c \
	libps2cell/src/gfx/gs_state_rsx.c \
	libps2cell/src/gfx/dmac_vif.c \
	libps2cell/src/gfx/vu1_exec.c \
	libps2cell/src/gfx/gif_gs.c \
	libps2cell/src/gfx/rsx_backend.c \
	libps2cell/src/ipu/ipu_mpeg2.c \
	libps2cell/src/recomp/recomp_mmio.c \
	libps2cell/src/recomp/recomp_runtime.c \
	libps2cell/src/recomp/recomp_sif_hle.c \
	libps2cell/src/platform/overlay.c

LIB_HOST_SRCS := $(LIB_CORE_SRCS) libps2cell/src/platform/ps2cell_host.c
LIB_PS3_SRCS  := $(LIB_CORE_SRCS) libps2cell/src/platform/ps2cell_ps3.c
LIB_ASM_SRCS  := libps2cell/src/kernel/fiber_ppc64.S

HOST_OBJS     := $(patsubst %.c,$(HOST_DIR)/%.o,$(LIB_HOST_SRCS)) \
                 $(patsubst %.S,$(HOST_DIR)/%.o,$(LIB_ASM_SRCS))
PS3_OBJS      := $(patsubst %.c,$(PS3_DIR)/%.o,$(LIB_PS3_SRCS)) \
                 $(patsubst %.S,$(PS3_DIR)/%.o,$(LIB_ASM_SRCS))

# SPU programs & NV40 shaders (compiled with spu-gcc / rsx-cgc and embedded via bin2s)
SPU2_ELF      := $(SPU_DIR)/spu2_spu.elf
SPU2_ASM      := $(SPU_DIR)/spu2_spu_elf.S
SPU2_PPU_OBJ  := $(PS3_DIR)/spu2_spu_elf.o

VIF_SPU_ELF   := $(SPU_DIR)/vif_vu1_spu.elf
VIF_SPU_ASM   := $(SPU_DIR)/vif_vu1_spu_elf.S
VIF_SPU_OBJ   := $(PS3_DIR)/vif_vu1_spu_elf.o

SHADER_DIR    := $(BUILD_DIR)/shaders
GS_BASE_VPO   := $(SHADER_DIR)/gs_base.vpo
GS_BASE_FPO   := $(SHADER_DIR)/gs_base.fpo
GS_VPO_OBJ    := $(PS3_DIR)/gs_base_vpo.o
GS_FPO_OBJ    := $(PS3_DIR)/gs_base_fpo.o

HOST_TEST_BIN := $(HOST_DIR)/test_core
LIBPS2CELL_A  := $(PS3_DIR)/libps2cell.a
SMOKE_ELF     := $(PS3_DIR)/ps2cell_smoke.elf
SMOKE_SELF    := $(PS3_DIR)/ps2cell_smoke.self
SMOKE_PKG     := $(PS3_DIR)/ps2cell_smoke.pkg

.PHONY: all host-test ps3 spu clean check-shar stage-shar ftech-radmath ftech-radcore recomp-gen recomp-host recomp-ps3

all: host-test ps3

# ---------------------------------------------------------------------------
# Tier 1B Static Recompilation Targets (clean-room recompiler -> gitignored build/recomp/)
# ---------------------------------------------------------------------------
RECOMP_ISO    ?= reference/Simpsons, The - Hit & Run (USA).iso
RECOMP_ELF    ?= SLUS_206.24
RECOMP_DIR    := $(BUILD_DIR)/recomp/shar
RECOMP_CHUNKS := 32
RECOMP_PROF_PC ?= 1

recomp-gen:
	python3 tools/ps2recomp_cell/ps2recomp.py --iso "$(RECOMP_ISO)" --elf "$(RECOMP_ELF)" --out "$(RECOMP_DIR)" --chunks $(RECOMP_CHUNKS) $(if $(filter 1,$(RECOMP_PROF_PC)),--prof-pc,)

RECOMP_SRCS       := $(wildcard $(RECOMP_DIR)/recomp_chunk_*.c) $(RECOMP_DIR)/recomp_table.c $(RECOMP_DIR)/recomp_vu1.c
RECOMP_HOST_OBJS  := $(patsubst %.c,$(HOST_DIR)/%.o,$(RECOMP_SRCS))
RECOMP_PS3_OBJS   := $(patsubst %.c,$(PS3_DIR)/%.o,$(RECOMP_SRCS))
RECOMP_CFLAGS     := -O2 -fno-inline-functions -fno-align-functions -fno-align-loops -fno-align-jumps -fno-align-labels -std=gnu11 -fno-strict-aliasing -Wno-unused-variable -Wno-unused-label -Wno-unused-parameter $(LIB_INC) -I$(RECOMP_DIR) -DPS2CELL_RECOMP_REV_MEM=$(REV_MEM)
RECOMP_VU1_CFLAGS := -O2 -std=gnu11 -fno-strict-aliasing -Wno-unused-variable -Wno-unused-label -Wno-unused-parameter $(LIB_INC) -I$(RECOMP_DIR) -maltivec -mabi=altivec

SHAR_APPID        := SHAR00001
SHAR_CONTENT      := UP0001-$(SHAR_APPID)_00-0000000000000000

$(HOST_DIR)/$(RECOMP_DIR)/recomp_vu1.o: $(RECOMP_DIR)/recomp_vu1.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) -mcpu=970 $(RECOMP_VU1_CFLAGS) -DPS2CELL_HOST=1 -c $< -o $@

$(PS3_DIR)/$(RECOMP_DIR)/recomp_vu1.o: $(RECOMP_DIR)/recomp_vu1.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(PPU_CC) -mcpu=cell -mhard-float -ffunction-sections -fdata-sections $(RECOMP_VU1_CFLAGS) -I$(PSL1GHT)/ppu/include -DPS2CELL_PS3=1 -c $< -o $@

RECOMP_HDRS       := libps2cell/include/ps2cell/recomp.h libps2cell/include/ps2cell/mem.h

$(HOST_DIR)/$(RECOMP_DIR)/%.o: $(RECOMP_DIR)/%.c $(RECOMP_HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) $(RECOMP_CFLAGS) -DPS2CELL_HOST=1 -c $< -o $@

$(PS3_DIR)/$(RECOMP_DIR)/%.o: $(RECOMP_DIR)/%.c $(RECOMP_HDRS)
	@mkdir -p $(dir $@)
	$(PPU_CC) -mcpu=cell -mhard-float -ffunction-sections -fdata-sections $(RECOMP_CFLAGS) -I$(PSL1GHT)/ppu/include -DPS2CELL_PS3=1 -c $< -o $@

recomp-host: $(HOST_OBJS) $(RECOMP_HOST_OBJS) src/recomp_main.c src/shar_radsound_rpc.c
	$(HOST_CC) $(HOST_CFLAGS) -I$(RECOMP_DIR) src/recomp_main.c src/shar_radsound_rpc.c $(HOST_OBJS) $(RECOMP_HOST_OBJS) -lpthread -lm -o $(HOST_DIR)/shar_recomp_host
	@echo "=== Built PPC64 QEMU Recomp Host Binary: $(HOST_DIR)/shar_recomp_host (REV_MEM=$(REV_MEM)) ==="

SHAR_VIF_SPU_ELF  := $(SPU_DIR)/shar_vif_vu1_spu.elf
SHAR_VIF_SPU_OBJ  := $(PS3_DIR)/shar_vif_vu1_spu_elf.o

$(SHAR_VIF_SPU_ELF): libps2cell/src/spu/vif_vu1_spu.c libps2cell/src/gfx/dmac_vif.c libps2cell/src/gfx/vu1_exec.c $(RECOMP_DIR)/recomp_vu1_spu.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(SPU_CC) $(SPU_CFLAGS) -DPS2_VU1_SPU_AOT_ONLY=1 -Wno-unused-label -Wno-unused-variable -Wno-unused-function -Wl,--gc-sections -s libps2cell/src/spu/vif_vu1_spu.c libps2cell/src/gfx/dmac_vif.c libps2cell/src/gfx/vu1_exec.c $(RECOMP_DIR)/recomp_vu1_spu.c -L$(PS3DEV)/spu/lib -lsputhread -lm -o $@
	$(SPU_SIZE) $@

$(SHAR_VIF_SPU_OBJ): $(SHAR_VIF_SPU_ELF)
	@mkdir -p $(dir $@)
	echo '.section .spu_image,"a"; .balign 128; .globl shar_vif_vu1_spu_elf; shar_vif_vu1_spu_elf: .incbin "$<"' | $(PPU_CC) -mcpu=cell -mhard-float -x assembler -c - -o $@

recomp-ps3: $(LIBPS2CELL_A) $(RECOMP_PS3_OBJS) $(SHAR_VIF_SPU_OBJ) src/recomp_main.c src/shar_radsound_rpc.c
	$(PPU_CC) $(PPU_CFLAGS) -I$(RECOMP_DIR) src/recomp_main.c src/shar_radsound_rpc.c $(RECOMP_PS3_OBJS) $(SHAR_VIF_SPU_OBJ) $(LIBPS2CELL_A) $(PPU_LDFLAGS) $(PPU_LIBS) -o $(PS3_DIR)/shar_recomp.elf
	@! ppu-readelf -SW $(PS3_DIR)/shar_recomp.elf | grep -E ' \.(lib\.stub|data\.sceFStub|rodata\.sceFNID)\.' || \
	  { echo "ERROR: stray PRX import sections outside import table!"; rm -f $(PS3_DIR)/shar_recomp.elf; exit 1; }
	$(SPRXLINKER) $(PS3_DIR)/shar_recomp.elf
	$(PPU_STRIP) -o $(PS3_DIR)/shar_recomp.strip.elf $(PS3_DIR)/shar_recomp.elf
	$(MAKE_SELF) $(PS3_DIR)/shar_recomp.strip.elf $(PS3_DIR)/shar_recomp.self
	$(FSELF) $(PS3_DIR)/shar_recomp.strip.elf $(PS3_DIR)/shar_recomp.fake.self
	rm -rf $(PS3_DIR)/shar_pkg
	mkdir -p $(PS3_DIR)/shar_pkg/USRDIR
	$(MAKE_SELF_NP) $(PS3_DIR)/shar_recomp.strip.elf $(PS3_DIR)/shar_pkg/USRDIR/EBOOT.BIN $(SHAR_CONTENT) > /dev/null
	cp $(PS3DEV)/bin/ICON0.PNG $(PS3_DIR)/shar_pkg/ICON0.PNG
	$(SFO_TOOL) --title "Simpsons Hit & Run PS3" --appid $(SHAR_APPID) -f $(PS3DEV)/bin/sfo.xml $(PS3_DIR)/shar_pkg/PARAM.SFO
	$(PKG_TOOL) --contentid $(SHAR_CONTENT) $(PS3_DIR)/shar_pkg/ $(PS3_DIR)/shar_recomp.pkg > /dev/null
	cp $(PS3_DIR)/shar_recomp.pkg $(PS3_DIR)/shar_recomp.gnpdrm.pkg
	$(PKG_FINALIZE) $(PS3_DIR)/shar_recomp.gnpdrm.pkg > /dev/null
	@echo "=== Built PS3 SHAR Recomp SELF & PKG: $(PS3_DIR)/shar_recomp.self + .pkg (REV_MEM=$(REV_MEM)) ==="

# ---------------------------------------------------------------------------
# Track A SHAR staging & Radical FTech library cross-builds (ppu-g++ LP64)
# ---------------------------------------------------------------------------
STAGED_GAME   := build/staged/game
SHAR_DEFINES  := -DRAD_PS2=1 -DRAD_PS3=1 -DRAD_CONSOLE=1 -DRAD_RELEASE=1 -DRAD_BIG_ENDIAN=1
SHAR_CXXFLAGS := -O2 -g -std=gnu++98 -mcpu=cell -frtti -fno-exceptions -fno-strict-aliasing \
                 -fpermissive -Wno-write-strings -Wno-unused-value -Wno-deprecated -Wno-reorder \
                 $(SHAR_DEFINES) $(LIB_INC) -I$(PSL1GHT)/ppu/include \
                 -I$(STAGED_GAME)/code \
                 -I$(STAGED_GAME)/libs/radmath \
                 -I$(STAGED_GAME)/libs/radcore/inc \
                 -I$(STAGED_GAME)/libs/radcore/src/pch \
                 -I$(STAGED_GAME)/libs/radcore/src/radcontroller \
                 -I$(STAGED_GAME)/libs/radcore/src/raddispatch \
                 -I$(STAGED_GAME)/libs/radcore/src/radfile/common \
                 -I$(STAGED_GAME)/libs/radcore/src/radfile/ps2 \
                 -I$(STAGED_GAME)/libs/radcore/src/radmemory \
                 -I$(STAGED_GAME)/libs/radcore/src/radobjectbtree \
                 -I$(STAGED_GAME)/libs/radcore/src/radstats \
                 -I$(STAGED_GAME)/libs/radcore/src/radtextdisplay \
                 -I$(STAGED_GAME)/libs/radcore/src/radtime \
                 -I$(STAGED_GAME)/libs/radcore/src/radthread \
                 -I$(STAGED_GAME)/libs/radcore/src/radmemorymonitor \
                 -I$(STAGED_GAME)/libs/radcore/src/radprofiler

RADMATH_SRCS := \
	$(STAGED_GAME)/libs/radmath/radmath/radmath.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/matrix.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/numerical.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/plane.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/quaternion.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/random.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/spline.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/triangle.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/trig.cpp \
	$(STAGED_GAME)/libs/radmath/radmath/vector.cpp

RADCORE_NAMES := \
	raddebug/debug radobject/object raddispatch/dispatcher radtime/time radtime/stopwatch \
	radmemory/align radmemory/twowayallocator radmemory/binallocator radmemory/dlheap \
	radmemory/externalmemoryheap radmemory/externalmemoryobject radmemory/memorymanager \
	radmemory/memoryobject radmemory/memoryspaceps2 radmemory/memorypool radmemory/platalloc \
	radmemory/staticheap radmemory/trackingheap radstring/string radobjectbtree/objectbtree \
	radobjectbtree/objectavltree radobjectlist/dynamicarray radobjectlist/objectlist \
	radobjectlist/weakcallbackwrapper radobjectlist/weakinterfacewrapper \
	radcontroller/controllerbuffer radcontroller/ps2controller radkey/radkey \
	radfile/common/requests radfile/common/file radfile/common/instancedrive radfile/common/drive \
	radfile/common/filesystem radfile/common/platformdrives radfile/common/radfile \
	radfile/common/buffereddrive radfile/common/drivethread radfile/common/signeddrive \
	radfile/common/remotedrive radfile/common/cementer radfile/common/filecache \
	radfile/ps2/ps2cddrive radfile/ps2/ps2hostdrive radfile/ps2/ps2memcarddrive \
	radplatform/platform radthread/system radthread/mutex radthread/semaphore radthread/thread \
	radstats/simplestat radstats/statmanager radtextdisplay/textdisplay

RADCORE_SRCS := $(patsubst %,$(STAGED_GAME)/libs/radcore/src/%.cpp,$(RADCORE_NAMES))

RADMATH_OBJS := $(patsubst $(STAGED_GAME)/%.cpp,$(PS3_DIR)/ftech/%.o,$(RADMATH_SRCS))
RADCORE_OBJS := $(patsubst $(STAGED_GAME)/%.cpp,$(PS3_DIR)/ftech/%.o,$(RADCORE_SRCS))
LIBRADMATH_A := $(PS3_DIR)/libradmath.a
LIBRADCORE_A := $(PS3_DIR)/libradcore.a

stage-shar:
	python3 tools/shar_stage.py

$(PS3_DIR)/ftech/%.o: $(STAGED_GAME)/%.cpp
	@mkdir -p $(dir $@)
	$(PPU_CXX) $(SHAR_CXXFLAGS) -c $< -o $@

$(LIBRADMATH_A): $(RADMATH_OBJS)
	@mkdir -p $(dir $@)
	$(PPU_AR) rcs $@ $^
	@echo "=== Built Track A FTech library: $@ ==="

$(LIBRADCORE_A): $(RADCORE_OBJS)
	@mkdir -p $(dir $@)
	$(PPU_AR) rcs $@ $^
	@echo "=== Built Track A FTech library: $@ ==="

ftech-radmath: $(LIBRADMATH_A)
ftech-radcore: $(LIBRADCORE_A)

# ---------------------------------------------------------------------------
# Host big-endian PPC64 verification tests (QEMU)
# ---------------------------------------------------------------------------

$(HOST_DIR)/%.o: %.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) -c $< -o $@

$(HOST_DIR)/%.o: %.S
	@mkdir -p $(dir $@)
	$(HOST_CC) -g -c $< -o $@

$(HOST_TEST_BIN): $(HOST_OBJS) libps2cell/tests/test_core.c
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) $(HOST_OBJS) libps2cell/tests/test_core.c -lpthread -lm -o $@

host-test: $(HOST_TEST_BIN) $(SPU2_ELF) $(VIF_SPU_ELF)
	@echo "=== Checking SPE 0 (SPU2) & SPE 1 (VIF1/VU1) Local Store footprints (limit: 256 KB) ==="
	$(SPU_SIZE) $(SPU2_ELF) $(VIF_SPU_ELF)
	@echo "=== Running libps2cell big-endian PPC64 host tests under QEMU ==="
	$(QEMU_PPC64) $(HOST_TEST_BIN)

# ---------------------------------------------------------------------------
# SPU ELFs & NV40 Shaders (linked with -lsputhread -s, embedded via .incbin)
# ---------------------------------------------------------------------------
$(SPU2_ELF): libps2cell/src/spu/spu2_spu.c libps2cell/src/spu/spu2_vag.c
	@mkdir -p $(dir $@)
	$(SPU_CC) $(SPU_CFLAGS) -Wl,--gc-sections -s $^ -L$(PS3DEV)/spu/lib -lsputhread -o $@

$(SPU2_PPU_OBJ): $(SPU2_ELF)
	@mkdir -p $(dir $@)
	echo '.section .spu_image,"a"; .balign 128; .globl spu2_spu_elf; spu2_spu_elf: .incbin "$<"' | $(PPU_CC) -mcpu=cell -mhard-float -x assembler -c - -o $@

$(VIF_SPU_ELF): libps2cell/src/spu/vif_vu1_spu.c libps2cell/src/gfx/dmac_vif.c libps2cell/src/gfx/vu1_exec.c
	@mkdir -p $(dir $@)
	$(SPU_CC) $(SPU_CFLAGS) -Wl,--gc-sections -s $^ -L$(PS3DEV)/spu/lib -lsputhread -lm -o $@

$(VIF_SPU_OBJ): $(VIF_SPU_ELF)
	@mkdir -p $(dir $@)
	echo '.section .spu_image,"a"; .balign 128; .globl vif_vu1_spu_elf; vif_vu1_spu_elf: .incbin "$<"' | $(PPU_CC) -mcpu=cell -mhard-float -x assembler -c - -o $@

$(GS_BASE_VPO): libps2cell/src/gfx/shaders/gs_base.vcg
	@mkdir -p $(dir $@)
	$(RSX_CGC) -quiet -profile rsx_vp -bin $< -o $@

$(GS_BASE_FPO): libps2cell/src/gfx/shaders/gs_base.fcg
	@mkdir -p $(dir $@)
	$(RSX_CGC) -quiet -profile rsx_fp -bin $< -o $@

$(GS_VPO_OBJ): $(GS_BASE_VPO)
	@mkdir -p $(dir $@)
	echo '.data; .balign 64; .globl gs_base_vpo; gs_base_vpo: .incbin "$<"' | $(PPU_CC) -mcpu=cell -mhard-float -x assembler -c - -o $@

$(GS_FPO_OBJ): $(GS_BASE_FPO)
	@mkdir -p $(dir $@)
	echo '.data; .balign 64; .globl gs_base_fpo; gs_base_fpo: .incbin "$<"' | $(PPU_CC) -mcpu=cell -mhard-float -x assembler -c - -o $@

spu: $(SPU2_ELF) $(VIF_SPU_ELF)

# ---------------------------------------------------------------------------
# PS3 PPU static library (libps2cell.a) + P2 PS3 showcase SELF & PKG
# ---------------------------------------------------------------------------
$(PS3_DIR)/libps2cell/src/recomp/recomp_runtime.o: libps2cell/src/recomp/recomp_runtime.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) -maltivec -mabi=altivec -c $< -o $@

$(HOST_DIR)/libps2cell/src/recomp/recomp_runtime.o: libps2cell/src/recomp/recomp_runtime.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) -mcpu=970 $(HOST_CFLAGS) -maltivec -mabi=altivec -c $< -o $@

$(PS3_DIR)/libps2cell/src/gfx/gif_gs.o: libps2cell/src/gfx/gif_gs.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) -maltivec -mabi=altivec -c $< -o $@

$(HOST_DIR)/libps2cell/src/gfx/gif_gs.o: libps2cell/src/gfx/gif_gs.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) -mcpu=970 $(HOST_CFLAGS) -maltivec -mabi=altivec -c $< -o $@

$(PS3_DIR)/libps2cell/src/gfx/vu1_exec.o: libps2cell/src/gfx/vu1_exec.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) -maltivec -mabi=altivec -c $< -o $@

$(HOST_DIR)/libps2cell/src/gfx/vu1_exec.o: libps2cell/src/gfx/vu1_exec.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) -mcpu=970 $(HOST_CFLAGS) -maltivec -mabi=altivec -c $< -o $@

$(PS3_DIR)/%.o: %.c $(LIB_HDRS)
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) -c $< -o $@

$(PS3_DIR)/%.o: %.S
	@mkdir -p $(dir $@)
	$(PPU_CC) -mcpu=cell -mhard-float -g -c $< -o $@

$(LIBPS2CELL_A): $(PS3_OBJS) $(SPU2_PPU_OBJ) $(VIF_SPU_OBJ) $(GS_VPO_OBJ) $(GS_FPO_OBJ)
	@mkdir -p $(dir $@)
	$(PPU_AR) rcs $@ $^

$(SMOKE_ELF): $(LIBPS2CELL_A) libps2cell/samples/smoke/main.c
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) libps2cell/samples/smoke/main.c $(LIBPS2CELL_A) $(PPU_LDFLAGS) $(PPU_LIBS) -o $@
	@! ppu-readelf -SW $@ | grep -E ' \.(lib\.stub|data\.sceFStub|rodata\.sceFNID)\.' || \
	  { echo "ERROR: stray PRX import sections outside import table!"; rm -f $@; exit 1; }
	$(SPRXLINKER) $@

$(SMOKE_SELF): $(SMOKE_ELF)
	$(PPU_STRIP) -o $(PS3_DIR)/ps2cell_smoke.strip.elf $<
	$(MAKE_SELF) $(PS3_DIR)/ps2cell_smoke.strip.elf $@
	$(FSELF) $(PS3_DIR)/ps2cell_smoke.strip.elf $(PS3_DIR)/ps2cell_smoke.fake.self
	@echo "=== Built PS3 CEX SELF: $@ (+ .fake.self, backend=$(SHAR_BACKEND)) ==="

$(SMOKE_PKG): $(SMOKE_SELF)
	rm -rf $(PS3_DIR)/pkg
	mkdir -p $(PS3_DIR)/pkg/USRDIR
	$(MAKE_SELF_NP) $(PS3_DIR)/ps2cell_smoke.strip.elf $(PS3_DIR)/pkg/USRDIR/EBOOT.BIN $(PS3_CONTENT) > /dev/null
	cp $(PS3DEV)/bin/ICON0.PNG $(PS3_DIR)/pkg/ICON0.PNG
	$(SFO_TOOL) --title "libps2cell Smoke Test" --appid $(PS3_APPID) -f $(PS3DEV)/bin/sfo.xml $(PS3_DIR)/pkg/PARAM.SFO
	$(PKG_TOOL) --contentid $(PS3_CONTENT) $(PS3_DIR)/pkg/ $@ > /dev/null
	cp $@ $(PS3_DIR)/ps2cell_smoke.gnpdrm.pkg
	$(PKG_FINALIZE) $(PS3_DIR)/ps2cell_smoke.gnpdrm.pkg > /dev/null
	@echo "=== Built PS3 PKG : $@ (+ .gnpdrm.pkg + EBOOT.BIN) ==="

ps3: $(LIBPS2CELL_A) $(SMOKE_SELF) $(SMOKE_PKG)

check-shar:
	python3 tools/shar_prep_check.py

clean:
	rm -rf $(BUILD_DIR)
