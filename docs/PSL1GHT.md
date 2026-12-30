# PSL1GHT & `ps3toolchain` — Hardening Log & Upstream Patch Tracker

Every bug, real-hardware RSX/Cell trap, header inaccuracy, or GCC/newlib/toolchain shortcoming encountered while building `libps2cell` and `shar-ps3` is documented here. Clean, upstream-ready patches live under `upstream/<repo>/` (`upstream/psl1ght/`, `upstream/ps3toolchain/`, `upstream/ps3dev/`) for submission back to `ps3dev`.

Checked against: **PSL1GHT `4c139d963` (2026-12-22)**, **ps3toolchain `nightly-2026-12-17`** (PPU GCC 13.2.0, SPU GCC 9.5.0, newlib 1.20.0).

---

## Rules

1. Record every toolchain or SDK defect here as soon as it is confirmed—even when `libps2cell` works around it locally.
2. Clearly distinguish **Tested on real PS3**, **Tested in RPCS3 / QEMU**, and **Read from header/disassembly**. RPCS3 is never hardware proof for RSX or Cell PPU microarchitecture behavior.
3. Place clean unified patches in `upstream/<repo>/` and disclose AI assistance per PSL1GHT's AI policy when submitting upstream PRs.

---

## Summary Table

| # | Target | Issue / Feature Improvement | Proof | Upstream Patch |
|---|---|---|---|---|
| 1 | `ps3toolchain` (GCC 13.2 PPU) | `memcpy(&f, p, 4)` with `-fno-strict-aliasing` emits `lwzx` + stack `stw`/`lfs` (40-cycle Cell LHS stall) instead of `lfsx` | **Tested on real PS3**: **6.81×** speedup (`41.81 ms` → `6.36 ms`) | Investigating GCC `rs6000` / `movsf` pattern (`upstream/ps3toolchain/`) |
| 2 | `PSL1GHT` (`librsx` / `gcm_sys.h`) | `gcmSurface.colorPitch[1..3] == 0` faults real RSX FIFO even when only `TARGET_0` is enabled; header does not document `>= 64` floor | **Tested on real PS3** (hard reboot on Frame 0 vs clean 1080p60 after setting `colorPitch[1..3] = 64`) | Candidate doc + `rsxSetSurface` guard (`upstream/psl1ght/`) |
| 3 | `PSL1GHT` (`librsx` / `gcm_sys.h`) | Linear `gcmTexture.pitch < 64` (e.g. `4` for 1×1 texture) faults real RSX hardware while working in RPCS3 | **Tested on real PS3** | Candidate doc warning (`upstream/psl1ght/`) |
| 4 | `PSL1GHT` (`libaudio` / `audio.h`) | `audioPortConfig.readIndex` is documented as `u32` (an EA), but the memory it points to is a **64-bit big-endian `u64`**; reading 32 bits from an SPU reads the upper word (`0`) | **Read + Verified** against `fzgx-ps3` & real PS3 SPE 0 SPU2 | [audio-readindex-doc.patch](../upstream/psl1ght/audio-readindex-doc.patch) |
| 5 | `PSL1GHT` (`sys/cond.h`) | `<sys/cond.h>` uses `LV2_SYSCALL` macros without `#include <ppu-lv2.h>`, causing compile errors if included standalone | **Tested** (`ppu-gcc` build failure in `eekernel.c`) | [sys-cond-include-ppu-lv2.patch](../upstream/psl1ght/sys-cond-include-ppu-lv2.patch) |
| 6 | `PSL1GHT` (`librsx` / `gcm_sys.h`) | `gcmGetFlipStatus()` Doxygen is inverted (says `0` = no flip occurred, when `0` actually means flip completed and `gcmResetFlipStatus()` sets it to `1` pending) | **Tested on real PS3 & RPCS3** | [gcm-flip-status-doc.patch](../upstream/psl1ght/gcm-flip-status-doc.patch) |
| 7 | `PSL1GHT` (`sprxlinker` / `ppu_rules`) | Unlinked `.elf` (without `sprxlinker`) leaves `OS/ABI=0` and zeroed `.opd+16` OPD32 slots; running `sprxlinker` on `.elf` before `ppu-strip` keeps both `.elf` and `.self` bootable | **Tested on RPCS3 & real PS3** | Documented in `Makefile`; candidate `ppu_rules` note |
| 8 | `ps3toolchain` (newlib 1.20.0 `sys/reent.h`) | `struct __sFILE` declares 32-bit `int _offset;` despite 64-bit `_off_t`/`_fpos_t`, causing `fseeko()`/`fread()` to silently corrupt seeks past **2 GiB (`0x80000000`)** | **Tested on real PS3 & RPCS3** + `__sseek`/`_fseek_r` disassembly | [newlib-sfile-64bit-offset.patch](../upstream/ps3toolchain/newlib-sfile-64bit-offset.patch) |
| 9 | `ps3toolchain` (GCC 13.2 PPU `-mcpu=cell`) | `vec_splat(vector float, 1..3)` lowers to `stvx` → `lwz` → `stw` → `lvewx` → `vspltw 0` (**two 40-cycle Cell LHS stalls**) instead of a single 2-cycle `vspltw` | **Tested on real PS3** (`vu1`: `272.6 ms` → `28.7 ms`, **10.3 FPS** living room) + `ppu-objdump` | Candidate `rs6000` / `<altivec.h>` fix (`upstream/ps3toolchain/`) |
| 10 | `ps3toolchain` (GCC 13.2 PPU `-mcpu=cell`) | `(float)(int32_t)` emits 11-insn 64-bit double-rounding guard + `std`/`lfd` (**40-cycle Cell LHS stall** per int→float) even though `int32_t` has only 32 bits (never double-rounds through `double`) | **`ppu-objdump`** (`gif_gs.o` `gs_feed_vu1_xgkick`: 3× back-to-back `std`/`lfd` on `208(r1)`) | Candidate `rs6000` `floatsisf2` fix (`upstream/ps3toolchain/`) |
| 11 | `PSL1GHT` (`librsx` / `gcm_sys.h`) | `gcmSetFlipHandler` coalesces multiple flips queued before a single VSync retrace into ONE callback, permanently drifting naive `flips_queued - flips_done` counters and causing a 16.7 ms/frame VSync stall | **Tested on real PS3** (`flip` dropped from `15–25 ms` back to `< 0.1 ms` once resynced via `RSX_LABEL_FLIP` in `gcmSetVBlankHandler`) | Candidate `gcm_sys.h` doc warning (`upstream/psl1ght/`) |

*(Also tracking all 20 upstream `PSL1GHT`/`ps3toolchain` issues previously identified in `fzgx-ps3/docs/PSL1GHT-fixes.md`, including `rsxSetVertexProgramConstants`, `rsxSetupContextData` 4× end bug, `rsxSetUserCallback` OPD32 bug, newlib 32-bit `setjmp`, `sin_len`, post-flip state reset, and `rsxHeap` uncached VRAM free-list degradation.)*

---

## Detailed Findings

### 1. GCC 13.2 PPU (`-mcpu=cell`): `memcpy` into `float` Triggers 40-Cycle Load-Hit-Store Stalls
- **Symptom**: Portable strict-aliasing-safe float loads (`float v; memcpy(&v, ptr, 4);`) on big-endian Cell PPU compile with `ppu-gcc -O2 -mcpu=cell -mhard-float -fno-strict-aliasing` into:
  ```asm
  lwzx   r7, r4, r7       # load float bits into GPR!
  stw    r7, -16(r1)      # store to stack
  lfs    f10, -16(r1)     # immediately load back into FPR -> ~40-cycle Cell LHS stall!
  ```
  and similarly `stfs f0, -16(r1)` → `lwz r10, -16(r1)` → `stwx` on float stores!
- **Real PS3 Hardware Measurement** (`recomp_bench`, 500,000 iterations of mixed 3-float + 1-int loop, bit-exact checksum `0x51648f26`, 2026-12-25):
  - `ctx_le` (`ctx->` struct + `lwbrx` + stack spill): **43.29 ms**
  - `local_le` (C locals + `lwbrx` + stack spill): **41.81 ms** (`1.04×`)
  - `local_rev` with `memcpy(&v, top - a - 4, 4)` (`lwzx` + stack spill): **39.58 ms** (`1.04×`)
  - `local_rev` with direct `*(const float *)(top - a - 4)` (`lfsx` / `stfsx`, zero stack spills): **6.36 ms** (**6.81× faster!**)
- **Workaround in `libps2cell`**: `ps2_rev_rdf32` / `ps2_rev_wrf32` in `libps2cell/include/ps2cell/recomp.h` use direct aligned float loads/stores (`-fno-strict-aliasing`).
- **Upstream opportunity (`ps3toolchain` / `gcc-PS3`)**: On `-mcpu=cell` (where GPR→FPR transfer has no direct instruction and stack forwarding suffers a ~40-cycle LHS penalty), GCC's `cpymemsi` / `expand_builtin_memcpy` for 4-byte copies whose sole destination/source is an `SFmode` pseudo should lower directly to `lfs`/`lfsx`/`stfs`/`stfsx` instead of routing through an `SImode` GPR + stack slot.

### 2. Real-PS3 RSX FIFO Fault on `gcmSurface.colorPitch[1..3] == 0`
- **Symptom**: Zero-initializing `gcmSurface` (`memset(&sf, 0, sizeof(sf))`) and filling only `colorOffset[0]` / `colorPitch[0]` with `colorTarget = GCM_SURFACE_TARGET_0` leaves `colorPitch[1..3] = 0`. On real PS3 RSX hardware, this causes a black screen and hard console reboot on Frame 0 (silently ignored in RPCS3).
- **Fix / Upstream opportunity (`PSL1GHT`)**: Set `colorLocation[1..3] = GCM_LOCATION_RSX` and `colorPitch[1..3] = 64` (and call `rsxSetViewportClip(0..7)`). Upstream `rsxSetSurface` (or `gcm_sys.h` docs) should either clamp zero pitches for inactive MRT slots to `64` or clearly document the hardware requirement.

### 3. Real-PS3 Linear `gcmTexture.pitch < 64` Fault
- **Symptom**: Binding a linear (`GCM_TEXTURE_FORMAT_LIN`) 1×1 texture with `pitch = 4` faults real RSX hardware.
- **Fix / Upstream opportunity (`PSL1GHT`)**: Always pad linear texture pitch to `>= 64` bytes (with a 64-byte backing line) and document the minimum linear pitch in `gcm_sys.h`.

### 4. `audioPortConfig.readIndex` Points to a 64-Bit Big-Endian Counter
- **Symptom**: `audio.h` declares `u32 readIndex;` with comment `index of currently read block in audio port buffer`. In reality, `readIndex` is a 32-bit effective address pointing to a **64-bit big-endian `u64`** block counter in XDR RAM. Reading 32 bits from an SPU via MFC DMA reads the upper 32 bits (`0`), freezing audio ring tracking.
- **Upstream opportunity (`PSL1GHT`)**: Clarify the comment in `ppu/include/audio/audio.h` (`EA of 64-bit big-endian read block index`).

**PR draft: Document the audio read index address**

Clarify that `audioPortConfig.readIndex` is a 32-bit effective address of a 64-bit big-endian block counter in
main memory. A 32-bit SPU DMA read sees only the high word and can leave the audio ring tracker stuck. The
counter width was verified on real PS3 hardware with the SPU2 implementation.

**Branch:** PSL1GHT `docs/audio-readindex`.

### 5. `<sys/cond.h>` Missing `#include <ppu-lv2.h>`
- **Symptom**: Including `<sys/cond.h>` before `<ppu-lv2.h>` fails to compile because inline syscall wrappers reference `LV2_SYSCALL` without pulling in `<ppu-lv2.h>`.
- **Upstream opportunity (`PSL1GHT`)**: Add `#include <ppu-lv2.h>` to `ppu/include/sys/cond.h`.

**PR draft: Make sys/cond.h self-contained**

Include `<ppu-lv2.h>` from `<sys/cond.h>` so its inline condition-variable wrappers can use `LV2_SYSCALL`
regardless of include order. The missing dependency surfaced in the PPU build of `eekernel.c`.

**Branch:** PSL1GHT `fix/sys-cond-standalone`. The same include is in the broader `fix/standalone-headers`
branch. Submit it once.

### 6. `gcmResetFlipStatus()` Semantics Trap
- **Symptom**: `gcmResetFlipStatus()` sets flip status to `1` (flip pending), not `0` (ready). Calling it at the end of display init without issuing an initial `gcmSetFlip()` causes `while (gcmGetFlipStatus() != 0)` on Frame 0 to deadlock indefinitely.
- **Upstream opportunity (`PSL1GHT`)**: Clarify in `gcm_sys.h` that `gcmResetFlipStatus()` arms the status flag to `1` immediately before calling `gcmSetFlip()`.

### 8. newlib 1.20.0 (`sys/reent.h`): 32-Bit `FILE->_offset` Silently Corrupts `fseeko()` Past 2 GiB
- **Symptom**: On `powerpc64-ps3-elf`, `off_t` / `_off_t` / `_fpos_t` are 64-bit (`long long`) and LV2 `sys_fs_lseek` (syscall 818) is natively 64-bit, **but** `__LARGE64_FILES` is not enabled and `newlib/libc/include/sys/reent.h:206` declares `struct __sFILE { ... int _offset; ... };` as a signed 32-bit `int`.
- **Disassembly Proof** (`powerpc64-ps3-elf` `libc.a` linked into `shar_recomp.elf`):
  ```asm
  # __sseek (0x1f951b0..0x1f951c8):
  bl    ._lseek_r          # returns 64-bit offset 0x0000000080366800 in r3
  cmpdi r3, -1
  stw   r3, 140(r31)       # TRUNCATES 64-bit offset to 32-bit int fp->_offset!

  # _fseek_r (0x1f91a84):
  lwa   r3, 140(r31)       # SIGN-EXTENDS 32-bit fp->_offset -> 0xFFFFFFFF80366800 (-2.14 GiB)!
  ```
- **Observed Failure (Real PS3 & RPCS3)**: Reading a PS2 DVD ISO (`SLUS_206.24`) via `fopen`/`fseeko`/`fread` succeeded for every sector below 2 GiB (`lsn <= 833,052`), then on the very first read past 2 GiB (`CDVD_READ #220`, `lsn = 1,050,269`, offset `0x80366800`), `__sseek` truncated `fp->_offset` and the next 11 `fseeko()` calls (`#221..#231`, up to `0x80629000`) failed to invoke `sys_fs_lseek` (confirmed via RPCS3 syscall counter staying stuck at `sys_fs_lseek = 218`), delivering corrupted bytes into the movie audio header and crashing/hanging both real PS3 and RPCS3 while Host Linux (`glibc`) ran cleanly.
- **Workaround in `libps2cell`**: `libps2cell/src/cdvd/iso9660.c` uses unbuffered POSIX `open()`/`lseek()`/`read()` (`lseek()` → `_lseek_r` → `__librt_lseek_r` → LV2 syscall 818 is verified 100% 64-bit clean), supporting full 4.7 GB / 8.5 GB DVD ISOs.
- **Upstream Patch (`ps3toolchain` / `newlib`)**: [upstream/ps3toolchain/newlib-sfile-64bit-offset.patch](../upstream/ps3toolchain/newlib-sfile-64bit-offset.patch) changes `int _offset;` to `_off_t _offset;` in `struct __sFILE`.

### 9. GCC 13.2 PPU (`-mcpu=cell -maltivec`): `vec_splat(vector float, lane)` Emits Double-LHS Stack Spill
- **Symptom**: Calling standard AltiVec `vec_splat(v, lane)` on `__vector float` with `lane` in `{1, 2, 3}` under `ppu-gcc -O2 -mcpu=cell -maltivec -mabi=altivec` fails to emit `vspltw vD, vA, lane` and instead routes the scalar element through the stack twice:
  ```asm
  stvx   v2, r1, r9       # spill vector to stack
  lwz    r7, 4(r1)        # 40-cycle Cell LHS stall!
  stw    r7, 32(r1)       # store scalar back to stack
  lvewx  v12, r1, r10     # SECOND 40-cycle Cell LHS stall!
  vspltw v12, v12, 0      # splat lane 0
  ```
  In VU1 AOT vertex-transform and lighting inner loops (`MULAbc`/`MADDAbc`), this injected ~80+ stall cycles per broadcast (over 1,000 stall cycles per vertex), inflating real-PS3 VU1 time to **272.6 ms/frame** (~198 PPU cycles/VU1 insn).
- **Disassembly & Real-PS3 Proof** (`ppu-objdump -d build/ps3/build/recomp/shar/recomp_vu1.o` + real PS3 `ps2cell.log`):
  - Replacing `vec_splat((v), (l))` with inline `__asm__("vspltw %0, %1, %2" : "=v"(_vr) : "v"(v), "i"(l))` (plus `vcmpbfp.` `CLIP` and VMX128 `Q`) dropped `recomp_vu1.o` `stvx` count from **3,236 → 1,633** and `lvewx` to **63**, emitting a single 2-cycle `vspltw` per broadcast with zero stack traffic in the hot inner loop (`.ps2_vu1_loop_ceda09958d64f7a9_0a8`).
  - On real PS3 hardware (SHAR 3D living room), pure VU1 time dropped from **272.6 ms → 28.7 ms** (**~9.5× faster**, jumping overall 3D framerate to **10.3 FPS**, with all recompiled MIPS game logic taking only **2.6 ms/frame**).
- **Workaround in `tools/ps2recomp_cell/vu1_lift.py`**: `VU_SPLAT_LANE(v, l)` uses direct `vspltw` inline assembly under `#if defined(__ALTIVEC__)`.
- **Upstream opportunity (`ps3toolchain` / `gcc-PS3`)**: Ensure `vec_splat` on `V4SFmode` matches the `altivec_vspltw` pattern directly on `-mcpu=cell` instead of extracting via `vec_extract` + `vec_splats` through memory.

### 10. GCC 13.2 PPU (`-mcpu=cell`): `(float)(int32_t)` Emits Unnecessary 64-Bit Double-Rounding Guard + 40-Cycle LHS Stall
- **Symptom**: Converting a 32-bit signed integer to `float` (`(float)((int32_t)raw_x - ofx)`) under `ppu-gcc -O2 -mcpu=cell -mhard-float` lowers to an 11-instruction 64-bit `fcfid` double-rounding workaround (`sradi`/`cmpdi`/`bne`/`rldicr`/`or` + `std` → `lfd` **40-cycle Cell LHS stall** → `fcfid` → `frsp`), even though every `int32_t` is exact in IEEE-754 `double` (53-bit significand) and can NEVER double-round through `fcfid` + `frsp`!
- **Disassembly Proof** (`ppu-objdump -d build/ps3/libps2cell/src/gfx/gif_gs.o` before AltiVec vectorization):
  ```asm
  # Emitted 3x in a row per vertex (x, y, z) on the EXACT same stack slot 208(r1)!
  extsw  r8, r8
  sradi  r6, r8, 53
  addi   r6, r6, 1
  cmpldi r6, 1
  ble    +20              # unnecessary for 32-bit int!
  ...
  std    r8, 208(r1)      # store GPR to stack
  lfd    f0, 208(r1)      # 40-cycle Cell Load-Hit-Store stall!
  fcfid  f0, f0
  frsp   f0, f0
  ```
- **Workaround in `libps2cell`**: `gs_feed_vu1_xgkick` in `libps2cell/src/gfx/gif_gs.c` vectorizes `STQ + RGBAQ + XYZ(F)2` vertex unpacking in pure VMX128 using 4-cycle hardware `vec_ctf` (`vcfsx`/`vcfux`) and register-resident `vq0..vq2` vectors — eliminating all `fcfid`, `std`/`lfd` LHS stalls, and stack vertex traffic.
- **Upstream opportunity (`ps3toolchain` / `gcc-PS3`)**: In `rs6000` `floatsisf2` / `floatunssisf2` for `-mcpu=cell` (no `fcfids`), skip the 53-bit double-rounding guard whenever the input is `SImode` (<= 32 bits, strictly exact in `DFmode`), and when `-maltivec` is active consider `vcfsx`/`vcfux` for vectorizable loops.

**PR draft: Clarify the GCM flip status flag**

Document that `gcmResetFlipStatus()` sets the flag to nonzero before enqueueing a flip and that
`gcmGetFlipStatus()` returns zero on completion. Resetting without enqueueing a flip can leave the initial
wait stuck. This sequence was verified on PS3 hardware and in RPCS3.

**Branch:** PSL1GHT `docs/gcm-flip-status`. The broader `docs/fix-api-comments` branch overlaps with the
return-value correction.

OpenAI Codex prepared the local branches and drafted the PR descriptions. Review and edit the drafts
before submission and disclose any assistance used to prepare or validate the original patches.
