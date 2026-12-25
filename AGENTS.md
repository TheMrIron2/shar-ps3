# AGENTS.md — Engineering Guide for `shar-ps3` & `libps2cell`

Welcome to **`shar-ps3`**. Read this file and [docs/README.md](docs/README.md) before making architectural or code changes.

---

## 1. Triple Mission (Read First)

This repository has **three co-equal engineering goals**:

1. **`shar-ps3` (The Flagship Showcase)**: Deliver a **1920×1080 / high-framerate** native PlayStation 3 port of *The Simpsons: Hit & Run* (PS2 `SLUS_206.24`) via **clean-room static recompilation** over `libps2cell` (zero copyrighted source ever published or required to build; users supply their own retail PS2 ISO), with optional **4-SPE MLAA** or **2x MSAA**, 16x anisotropic filtering, 16:9 widescreen, native DualShock 3 pressure buttons & rumble, and instant HDD streaming.
2. **`libps2cell` (The Reusable Gold-Standard PS2-to-PS3 Platform Layer)**: Build a clean, open-source, game-agnostic PS2-to-PS3 library on **PSL1GHT + Cell + RSX** serving **both** PS2 source/decompilation ports (Tier 1A SDK C-API + Tier 2 native hooks) **and** static recompilations (Tier 1B Hardware MMIO/Syscall/Hook layer + companion Cell-PPU recompiler `tools/ps2recomp_cell/`).
3. **Hardening `PSL1GHT` & `ps3toolchain`**: Actively discover, verify on real PS3 hardware, and fix bugs, documentation traps, and GCC/newlib/librsx shortcomings in the open-source PS3 toolchain. Record every finding in [docs/PSL1GHT.md](docs/PSL1GHT.md) and place clean, upstream-ready patches in `upstream/<repo>/` for submission back to `ps3dev`.

**Development of SHAR PS3 must continuously drive and harden both `libps2cell` and `PSL1GHT`/`ps3toolchain`.**

---

## 2. How to Balance `libps2cell` Purity vs. SHAR-Specific Performance

Do **NOT** maintain a separate, long-lived diverging git branch for `libps2cell`. Long-lived branches bit-rot and prevent RSX, SPE, SPU2, and bug fixes from flowing between the game and the library.

Instead, enforce **Three Architectural Invariants on `main`**:

### Invariant A — Strict One-Way Dependency Boundary
- `src/` (SHAR-specific code) depends on `libps2cell/`.
- **`libps2cell/` MUST NEVER `#include`, reference, or hardcode anything from `src/` or `reference/SHAR/`.**
- Game-specific custom IOP modules (like SHAR's `RADSOUND.IRX`) plug into `libps2cell` via its generic `ps2cell_iop_register_rpc()` interface from `src/` — never inside `libps2cell/`.

### Invariant B — Dual-Backend Build Matrix on `main` (No Branch Drift)
SHAR supports two buildable backends on the same `main` branch:
- **`SHAR_BACKEND=ps2_tier1` (Reference `libps2cell` Build)**: Compiles SHAR's unmodified PS2 PDDI (`pddi/ps2/`, VU1 overlays, VIF1/GIF/GS) straight through `libps2cell` Tier 1. **This target MUST remain compiling and visually verified across milestones** (and tagged at Stage 1 completion as `v0.1-tier1-reference`) so `libps2cell` stays a living, battle-tested PS2 reference.
- **`SHAR_BACKEND=native_tier2` (Showcase Performance Build)**: Replaces only the PS2 geometry/GS path with SHAR's native `pddi/ps3/` (PDDI-RSX) fast-path against `libps2cell` Tier 2, freeing SPE 1–2 for 4-SPE MLAA and async `P3DZ` decompression while still sharing 100% of `libps2cell`'s RSX surface/tiled/ZCull/MLAA/MSAA engine, SPE 0 SPU2 audio, SPE IPU MPEG-2, EE kernel, IOP RPC, CDVD, DS3 input, saves, and profiler.

### Invariant C — The "Push-Down First" Optimization Rule
Whenever you optimize SHAR, **first ask whether the optimization belongs inside `libps2cell` so every PS2-to-PS3 port benefits**:
- **Push down into `libps2cell`**: Tiled VRAM + Z32 compression + ZCull, 64-line surface padding, zero-copy display flips, 64 MB RSX-mapped Main Memory texture pool, inline `rsxcmd.h` + method `0x1738`, compact NV40 `vpgen`/`fpgen`, solid-draw blend elision, SPE frustum culling, AOT VU1 lifting, 4-SPE MLAA, 2x MSAA slab management, SPE SPU2 synth, SPE IPU MPEG-2, async CDVD caching, and telemetry/profiling.
- **Keep in `src/` (SHAR-only)**: `pddi/ps3/` Pure3D-specific driver, `RADSOUND.IRX` RPC handler, SHAR `LensFlareDSG` occlusion wiring, SHAR 60 FPS `coinmanager.cpp` constants, `locatorloader.cpp` BE fixes, and Scrooby 2x HUD scaling.

### Invariant D — Decomp-Grade Fidelity (Never Lean on Source Luxury Inside `libps2cell`)
SHAR gives us the rare luxury of a complete original C++ source tree (including `.vsm` VU1 source and `RADSOUND.IRX` C source), whereas most future PS2-to-PS3 ports will come from partial/full decompilations or `PS2Recomp` binaries with opaque VU1 microcode, raw VIF1/DMA chains, raw GIF/GS packets, and raw EE kernel/SDK calls.
- **Always solve at the PS2 hardware & Sony EE SDK boundary inside `libps2cell` first** (`eekernel` threads/semas/intrs/timers, DMAC/MFIFO, binary VIF1/VU1 microcode lifting/execution, GIF/GS→RSX, SPU2, IPU, `libcdvd`, `libpad`, `libmc`, `sifrpc`), rather than bypassing PS2 layers with SHAR-specific middleware rewrites during Tier 1.
- Treat SHAR's `.vsm` VU1 source and middleware source as **ground-truth verification oracles** for testing `libps2cell`'s generic binary/SDK layers — ensuring that if SHAR works on `SHAR_BACKEND=ps2_tier1`, future decompilations without source luxury will work too.

When ready, `libps2cell/` is self-contained enough to publish directly via `git subtree` with zero refactoring.

---

## 3. Repository Map & Current Track

- **Execution Track**: **Clean-Room Static Recompilation (`SLUS_206.24` → `tools/ps2recomp_cell/` → `libps2cell` Tier 1B)** — using local `reference/SHAR/` strictly as a private correctness & verification oracle, while keeping `libps2cell` Tier 1A (`include/sce/`) and Tier 2 native hooks green for source/decompilation ports as well.
- **Key Documentation**:
  - [docs/README.md](docs/README.md) — Master overview & system diagram.
  - [docs/PS2_TO_PS3_PLATFORM_LAYER.md](docs/PS2_TO_PS3_PLATFORM_LAYER.md) — Full `libps2cell` Cell/6-SPE/RSX spec (Tier 1A SDK C-API, Tier 1B Hardware MMIO/Syscall entry, Tier 2 native hooks).
  - [docs/SHAR_PORT_PLAN.md](docs/SHAR_PORT_PLAN.md) — SHAR audit, budgets, and game-level specs.
  - [docs/STATIC_RECOMP_FEASIBILITY.md](docs/STATIC_RECOMP_FEASIBILITY.md) — Feasibility study & measured real-PS3 Cell PPU benchmark for static recompilation on `libps2cell`.
  - [docs/PSL1GHT.md](docs/PSL1GHT.md) — Tracker of `PSL1GHT` and `ps3toolchain` bugs, GCC codegen findings, hardware proofs, and `upstream/` patches.
  - [docs/TOOLCHAIN_AND_VERIFICATION.md](docs/TOOLCHAIN_AND_VERIFICATION.md) — Docker toolchain, test suites, P0–P8 roadmap.

---

## 4. Non-Negotiable Technical & Legal Invariants

### Legal & Clean-Room Repository Hygiene (STRICT)
1. **Open-Source Toolchain Only**: Build exclusively with **PSL1GHT** + **ps3dev** (`powerpc64-ps3-elf-g++`, `spu-gcc`, `newlib`). **NEVER** use Sony's proprietary Cell SDK (`ppu-lv2-gcc`, SNC) or commit Sony SDK headers/binaries.
2. **Zero Original Source Leakage**: `/reference` and `/patches` are gitignored. **NEVER** commit copyrighted game data, retail ISOs, `.RCF` archives, `.P3D` assets, audio, movies, PS2 BIOS dumps, Radical source files, `.vsm` microcode, `RADSOUND.IRX` source, **or even unified diff context lines quoting original source** into any git-tracked folder (`libps2cell/`, `src/`, `tools/`, `docs/`).
3. **Clean-Room Authoring Rule**: Write all committed code in `libps2cell/` and `src/` **as if we did not have the original source** — relying strictly on public PS2/PS3 hardware specifications and clean-room engineering, using local `reference/` solely as a private correctness & verification oracle.

### Cell / PS3 / PSL1GHT Hardware Rules (Hard-Won from `fzgx-ps3` & `ps2_netemu`)
1. **GameOS Gives 6 User SPEs** (`sysSpuInitialize(6, 0)`):
   - **SPE 0 (Dedicated Real-Time Audio)**: 48-voice SPU2 synthesizer → native 48 kHz LV2 `audioPort`. **NEVER** schedule multi-millisecond jobs (MLAA, IPU MPEG-2, LZ decompression) on SPE 0 — sharing `libspumars` with audio causes dropouts!
   - **SPE 1–2**: Mode A (Tier 1) = DMAC/VIF1/VU1 + GIF/GS FE; Mode B (Tier 2) = reclaimed into the shared job pool.
   - **SPE 3–5 (expands to 1–5 in Tier 2)**: Shared pool for **4-SPE MLAA** (3.16 ms @ 1080p), time-shared **IPU MPEG-2** (FMVs never run 3D MLAA), and async **`P3DZ` decompression**.
2. **ABI & Address Space**:
   - Open-source PSL1GHT `ppu-g++` is **LP64** (`sizeof(void*) == 8`, `sizeof(long) == 8`, **Big-Endian**), while `spu-gcc` is **ILP32** (`sizeof(void*) == 4`).
   - SHAR requires **`-frtti`** (198 `dynamic_cast`/`typeid` sites) and **`-fno-strict-aliasing`**; **`-fno-exceptions`** is safe (0 `catch` blocks).
   - **NEVER SPE-DMA to/from PPU thread stacks** (`0xD0000000`–`0xE0000000` is unreachable by SPE MFC DMA!). All shared buffers and the 32-bit EE virtual arena MUST be 128-byte aligned in heap memory `< 0xC0000000`.
   - Every PPU↔SPE shared struct (`*_shared.h`) MUST use fixed-width types (`uint32_t`/`uint64_t`, never raw pointers or `long`) and be verified with `_Static_assert` / `abicheck`.
3. **RSX Real-Hardware Pitfalls (Invisible in RPCS3!)**:
   - **64-Line Height Padding**: Every RSX render target height MUST be a multiple of 64 lines (`1080 → 1088` or `1152`; `720 → 768`) — real PS3 RSX clears whole 64-line blocks and otherwise corrupts adjacent VRAM shader memory!
   - **MRT Pitch & Linear Texture Pitch Floors**: Always set `gcmSurface.colorPitch[1..3] = 64` (and `colorLocation[1..3] = GCM_LOCATION_RSX`) even when only `TARGET_0` is active, call `rsxSetViewportClip(0..7)`, and keep linear `gcmTexture.pitch >= 64` — `0` or `< 64` faults real RSX hardware (causing a black screen & reboot) while passing silently in RPCS3!
   - **No `memcpy` Float Loads on Cell PPU**: With `-fno-strict-aliasing`, `memcpy(&f, ptr, 4)` causes GCC 13.2 to load via `lwzx` and spill through the stack (`stw`/`lfs`), causing ~40-cycle Load-Hit-Store stalls (**6.81× slower** measured on real PS3 in `recomp_bench`: `41.81 ms` vs `6.36 ms`). Use direct typed `*(const float *)` loads on aligned reversed-RAM addresses so GCC emits `lfsx`/`stfsx`.
   - **Tiled Memory + ZCull**: Always place color/depth targets in tiled GDDR3 VRAM with Z32 compression + ZCull; keep textures in the 64 MB RSX-mapped Main Memory pool (`GCM_LOCATION_CELL`, 0.0 ms real-PS3 penalty).
   - **Pre-Reserve MSAA Slab**: Reserve the 40 MB contiguous MSAA 2x VRAM slab at boot so runtime toggling never fails due to fragmentation.
   - **Post-Flip Rebind**: Invalidate cached RSX surface/viewport/vertex-attribute bindings after every `gcmSetFlip`.
   - **Inline `rsxcmd.h`**: Bypass `librsx`'s slow per-call overhead and buggy functions (`rsxSetVertexProgramConstants`, `rsxSetupContextData` 4x end bug, `rsxSetUserCallback` OPD32 bug); always use `rsxcmd.h` + method `0x1738` (Vertex Data Base Offset).
4. **LV2 / Toolchain Traps**:
   - **Never use stock newlib `setjmp`/`longjmp`** (corrupts upper 32 bits of `r14–r31`); use the patched 64-bit `setjmp.S`.
   - **`CELL_TB_BUG`**: Always wrap `mftb` timebase reads with the low-word-zero retry loop.
   - **UDP Telemetry (`sin_len`)**: Always set `addr.sin_len = sizeof(addr)` on `sockaddr_in` or real PS3 `sendto()` fails with `ENOENT`.
   - **Clean XMB Exit**: Always register `sysUtilRegisterCallback` for `SYSUTIL_EXIT_GAME` and tear down tiled RSX memory cleanly.
5. **Verification Rule**:
   - **Host PPC64-QEMU tests run first** (`make host-test`) on every change — catching endianness, alignment, GS/VU1/SPU2, and ABI bugs in seconds.
   - **RPCS3 is a visual sanity check ONLY.** Never claim 60 FPS performance or RSX hardware correctness from RPCS3 numbers — real PS3 hardware is the sole authority.

---

## 5. Known SHAR Source Landmines (Keep Handy When Integrating `game/code/` + `game/libs/`)

- **`loading/locatorloader.cpp` (L228, 269, 342, 424, 687)**: Enable all 5 `#ifdef RAD_GAMECUBE` `Swap()` string un-swaps for big-endian `RAD_PS3`!
- **`main/globaltypes.h` & `main/tuidunaligned.h`**: Add `RAD_PS3` `uint64_t` typedefs.
- **`memory/memoryutilities.cpp` (L475, 535) & `sound/soundrenderer/soundresourcemanager.cpp` (L62)**: Hard `#else` compile errors — add `RAD_PS3` branches (`VAG` audio format for PS2 `.RCF` assets).
- **`memory/map.h` & `memory/stlallocators.h`**: Add missing `typename` and `s2alloc<void>` / `operator==` / `<new>` for GCC 13 `libstdc++`.
- **Include hygiene**: 59 backslash `#include`s and 406 case-mismatched `#include`s in `game/code/` break Linux Docker builds — handle cleanly via `tools/shar_prep_check.py` / header normalization.
- **60 FPS & Widescreen**: Use Xbox 60 FPS rates in `worldsim/coins/coinmanager.cpp`, disable forced `MIN_PS2_BLUR` at 60 FPS, wire `p3d::display->IsWidescreen()`, and fix hardcoded `480` Y-coordinates in `presentation/gui/utility/transitions.cpp`.

---

## 6. Build & Test Commands

```bash
# Run deterministic big-endian PPC64 host tests under QEMU (fast CI loop)
make host-test

# Cross-compile libps2cell (PPU + SPU ELFs) and PS3 smoke SELF/PKG via Docker
make ps3

# Lift retail PS2 ELF -> Cell-PPU C chunks (gitignored build/recomp/) & build host/PS3 recomp binaries
make recomp-gen && make recomp-host
make recomp-ps3
```

When fixing bugs or adding feature improvements to PSL1GHT, `newlib`, or `ps3toolchain`, document the finding (including disassembly/hardware proof) in [docs/PSL1GHT.md](docs/PSL1GHT.md) and place clean patches in `upstream/<repo>/` so they can be contributed back to `ps3dev`. Commit when a suitable opportunity appears but do not push. (For commits: keep titles concise and non-technical and use lowercase writing; details can be in the full message)
