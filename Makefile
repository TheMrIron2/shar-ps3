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
PPU_OBJCOPY  := ppu-objcopy
SPU_CC       := spu-gcc
BIN2S        := bin2s
SPRXLINKER   := sprxlinker
SELF_MAKE    := make_self

PS3DEV       ?= /usr/local/ps3dev
PSL1GHT      ?= $(PS3DEV)

# Common include paths (strictly one-way: libps2cell NEVER includes src/ or reference/)
LIB_INC      := -Ilibps2cell/include -Ilibps2cell/include/sce

WARN_FLAGS   := -Wall -Wextra -Werror=implicit-function-declaration -Wno-unused-parameter
HOST_CFLAGS  := -O2 -g -std=gnu11 -fno-strict-aliasing $(WARN_FLAGS) $(LIB_INC) -DPS2CELL_HOST=1
PPU_CFLAGS   := -O2 -g -std=gnu11 -mcpu=cell -fno-strict-aliasing $(WARN_FLAGS) $(LIB_INC) \
                -I$(PSL1GHT)/ppu/include -I$(PS3DEV)/portlibs/ppu/include -DPS2CELL_PS3=1
PPU_CXXFLAGS := -O2 -g -std=gnu++11 -mcpu=cell -frtti -fno-exceptions -fno-strict-aliasing \
                $(WARN_FLAGS) $(LIB_INC) -I$(PSL1GHT)/ppu/include -DPS2CELL_PS3=1
PPU_LDFLAGS  := -L$(PSL1GHT)/ppu/lib -L$(PS3DEV)/portlibs/ppu/lib
PPU_LIBS     := -lrsx -lgcm_sys -laudio -lio -lnet -lsysutil -lsysmodule -lrt -llv2 -lm

SPU_CFLAGS   := -O2 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Ilibps2cell/include

# Core platform-independent libps2cell C sources
LIB_CORE_SRCS := \
	libps2cell/src/mem/ee_mem.c \
	libps2cell/src/iop/sif_rpc.c \
	libps2cell/src/cdvd/iso9660.c \
	libps2cell/src/spu/spu2_vag.c \
	libps2cell/src/gfx/rsxcmd_verify.c

LIB_HOST_SRCS := $(LIB_CORE_SRCS) libps2cell/src/platform/ps2cell_host.c
LIB_PS3_SRCS  := $(LIB_CORE_SRCS) libps2cell/src/platform/ps2cell_ps3.c

HOST_OBJS     := $(patsubst %.c,$(HOST_DIR)/%.o,$(LIB_HOST_SRCS))
PS3_OBJS      := $(patsubst %.c,$(PS3_DIR)/%.o,$(LIB_PS3_SRCS))

# SPU programs (compiled with spu-gcc and embedded into PPU library via bin2s)
SPU2_ELF      := $(SPU_DIR)/spu2_spu.elf
SPU2_ASM      := $(SPU_DIR)/spu2_spu_elf.S
SPU2_PPU_OBJ  := $(PS3_DIR)/spu2_spu_elf.o

HOST_TEST_BIN := $(HOST_DIR)/test_core
LIBPS2CELL_A  := $(PS3_DIR)/libps2cell.a
SMOKE_ELF     := $(PS3_DIR)/ps2cell_smoke.elf

.PHONY: all host-test ps3 spu clean check-shar

all: host-test ps3

# ---------------------------------------------------------------------------
# Host big-endian PPC64 verification tests (QEMU)
# ---------------------------------------------------------------------------
$(HOST_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) -c $< -o $@

$(HOST_TEST_BIN): $(HOST_OBJS) libps2cell/tests/test_core.c
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) $(HOST_OBJS) libps2cell/tests/test_core.c -lm -o $@

host-test: $(HOST_TEST_BIN) $(SPU2_ELF)
	@echo "=== Running libps2cell big-endian PPC64 host tests under QEMU ==="
	$(QEMU_PPC64) $(HOST_TEST_BIN)

# ---------------------------------------------------------------------------
# SPU ELFs (compiled with spu-gcc, ABI-verified against PPU)
# ---------------------------------------------------------------------------
$(SPU2_ELF): libps2cell/src/spu/spu2_spu.c libps2cell/src/spu/spu2_vag.c
	@mkdir -p $(dir $@)
	$(SPU_CC) $(SPU_CFLAGS) $^ -o $@

$(SPU2_ASM): $(SPU2_ELF)
	$(BIN2S) -a 128 $< > $@

$(SPU2_PPU_OBJ): $(SPU2_ASM)
	@mkdir -p $(dir $@)
	$(PPU_CC) -mcpu=cell -c $< -o $@

spu: $(SPU2_ELF)

# ---------------------------------------------------------------------------
# PS3 PPU static library (libps2cell.a) + P0 PS3 smoke-test ELF
# ---------------------------------------------------------------------------
$(PS3_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) -c $< -o $@

$(LIBPS2CELL_A): $(PS3_OBJS) $(SPU2_PPU_OBJ)
	@mkdir -p $(dir $@)
	$(PPU_AR) rcs $@ $^

$(SMOKE_ELF): $(LIBPS2CELL_A) libps2cell/samples/smoke/main.c
	@mkdir -p $(dir $@)
	$(PPU_CC) $(PPU_CFLAGS) libps2cell/samples/smoke/main.c $(LIBPS2CELL_A) $(PPU_LDFLAGS) $(PPU_LIBS) -o $@
	$(SPRXLINKER) $@
	@echo "=== Built PS3 P0 smoke ELF: $@ (backend=$(SHAR_BACKEND)) ==="

ps3: $(LIBPS2CELL_A) $(SMOKE_ELF)

check-shar:
	python3 tools/shar_prep_check.py

clean:
	rm -rf $(BUILD_DIR)
