# `shar-ps3` & `libps2cell` — Master Architecture Plan

> **Mission**: Deliver a showcase **1080p / 60 FPS** native PlayStation 3 port of *The Simpsons: Hit & Run* (PS2 `SLUS_206.24`) while simultaneously architecting **`libps2cell`** — a reusable, open-source, reference-quality **PS2-to-PS3 platform layer** built on **PSL1GHT** that establishes a new gold standard for 6th-generation PlayStation 2 ports (source ports, decompilations, and static recompilations) on Cell + RSX hardware.

---

## 1. Document Index

| Document | Scope |
|---|---|
| **[README.md](./README.md)** *(this document)* | Vision, executive summary, critical repository prerequisite (`game/libs/`), Track A vs. Track B strategy, and architectural comparison (`fzgx-ps3` vs. `ps2_netemu` vs. `libps2cell`). |
| **[PS2_TO_PS3_PLATFORM_LAYER.md](./PS2_TO_PS3_PLATFORM_LAYER.md)** | Full systems specification of the reusable **`libps2cell`** library: Cell PPU + 6-SPE + RSX architecture, EE kernel/memory/endianness, VU0/VMX, DMAC/VIF1/VU1/GIF/GS→RSX pipeline, NV40 GS shader synthesis, 48-voice SPE SPU2 audio, SPE IPU MPEG-2, IOP SIF RPC bridge, storage, DualShock 3 input, and saves. |
| **[SHAR_PORT_PLAN.md](./SHAR_PORT_PLAN.md)** | Concrete engineering plan for *The Simpsons: Hit & Run* (`SLUS_206.24`): forensic findings from all 1,256 source files and the retail PS2 ISO, C++98/LP64/big-endian modernization checklist, Two-Stage rendering (Tier 1 universal proof → Tier 2 native PDDI-RSX fast-path), 60 FPS & 1080p showcase enhancements, memory map, and 16.67 ms frame budget. |
| **[STATIC_RECOMP_FEASIBILITY.md](./STATIC_RECOMP_FEASIBILITY.md)** | Independent desk study + measured real-PS3 Cell PPU hardware benchmarks (`6.81×` byte-reversed EE RAM speedup) assessing `libps2cell` as a backend for PS2 static recompilation on PS3. |
| **[PSL1GHT.md](./PSL1GHT.md)** | Hardening log and upstream patch tracker (`upstream/psl1ght/`, `upstream/ps3toolchain/`) documenting real-PS3 RSX/Cell/GCC/PSL1GHT bugs, header traps, and hardware proofs. |
| **[optimisations.md](./optimisations.md)** | Low-level Cell PPE/SPE/RSX optimisation catalogue covering every memory, recompiler, SMT/SPE, VU0/VU1 AOT, DMAC/VIF1/XGKICK, RSX, and IPU optimisation with measured real-PS3 speedups. |
| **[TOOLCHAIN_AND_VERIFICATION.md](./TOOLCHAIN_AND_VERIFICATION.md)** | Dockerized open-source PSL1GHT/GCC 13.2.0 toolchain, critical upstream PSL1GHT/ps3dev bug fixes inherited from `fzgx-ps3`, host-first deterministic QEMU/software-RSX/VU1/SPU2 verification suite, PGO workflow, real-PS3 telemetry/profiling, risk register, and phased P0–P9 roadmap. |

---

## 2. Why PS2 → PS3 (and Why SHAR as the Proving Vehicle)

While GameCube/Wii-to-PS3 ports already benefit from mature PowerPC-to-PowerPC wrappers (exemplified by `fzgx-ps3` hitting 1080p / 60 FPS with 4-SPE MLAA or 2x MSAA on real PS3 hardware), **no equivalent open-source, hardware-accelerated PS2-to-PS3 platform layer exists** for the PS3 homebrew ecosystem. Existing PS2 playback on PS3 relies on Sony's closed-source `ps2_netemu` LV1 Guest OS, which software-rasterizes the GS on SPEs, omits mipmapping, cannot render native 1080p, and wastes Cell cycles emulating MIPS R5900 and IOP R3000A CPUs.

*The Simpsons: Hit & Run* (PS2) is an ideal flagship proving vehicle for **`libps2cell`**:

1. **Moderate, Representative PS2 Complexity**: Its retail ELF (`SLUS_206.24`) links the standard Sony EE SDK 2.5.x suite (`libkernl`, `libdma`, `libgraph`, `libpkt`, `libipu`, `libcdvd`, `libpad`, `libmtap`, `libmc`, `libscf`, `libsdr`), uses **9 VU1 microcode overlays** (total `.vutext` = **16,992 bytes** — fits entirely inside a single SPE's 256 KB Local Store), runs a **custom IOP module** (`RADSOUND.IRX`) over SIF RPC, streams **SPU2 VAG ADPCM** audio and **IPU MPEG-2** FMVs (`rmvps212`), and renders GS-swizzled 4-bit/8-bit palettized textures with framebuffer motion blur.
2. **Big-Endian Provenance**: Because SHAR also shipped on big-endian GameCube, `game/code/` is already ~99% big-endian clean, letting us separate true PS2-to-PS3 platform engineering from generic endianness bug-hunting (while still rigorously solving little-endian PS2 disc/VIF/GS/VAG binary streams inside `libps2cell`).
3. **1:1 PlayStation Hardware Affinity**:
   - **Controls**: DualShock 2 → DualShock 3 is an exact native match (all 12 pressure-sensitive analog buttons, dual rumble motors, 4-player Super Sprint without Multitap friction, and native PlayStation button icons already in `ART.RCF`).
   - **Audio Sample Rate**: PS2 SPU2 mixes natively at **48 kHz**, matching PS3 LV2 `audioPort` 1:1 with zero sample-rate conversion (unlike GameCube's 32 kHz → 48 kHz path).
   - **Simulation & Aspect Ratio**: `WorldPhysicsManager::Update` is variable-timestep with adaptive substepping (natively supports locked 60 FPS), and `SuperCam` already has built-in `p3d::display->IsWidescreen()` 16:9 support.
4. **Hardware Showcase Headroom**: SHAR's entire PS2 RAM footprint is **23–28 MB** versus **~205 MB** usable PS3 XDR RAM and **249 MB** RSX GDDR3 VRAM, giving ample room for tiled 1080p targets, ZCull, 16x anisotropic filtering, 4-SPE MLAA / 2x MSAA, and SPE-accelerated asset streaming.

---

## 3. Critical Upfront Finding: `reference/SHAR/game/libs/` Status

A forensic inspection of `reference/` revealed a critical prerequisite before compilation of the game source can begin:

| Location in `reference/` | Present? | Verified Contents |
|---|---|---|
| `reference/Simpsons, The - Hit & Run (USA).iso` | **Yes** | Retail NTSC-U PS2 DVD (`SLUS_206.24`, 2,154,266,624 bytes), complete with `ART.RCF`, `MUSIC.RCF`, `DIALOG.RCF`, `AMBIENCE.RCF`, `SOUNDFX.RCF`, `CARSOUND.RCF`, `NIS.RCF`, `SCRIPTS.RCF`, and `IRX/` (`IOPRP254.IMG`, `RADSOUND.IRX`, etc.). |
| `reference/SHAR/game/code/` | **Yes** | Complete game C++ source: **1,256 C/C++ files** across 28 subsystems (`main`, `render`, `worldsim`, `sound`, `input`, `presentation`, `loading`, `memory`, etc.). |
| `reference/SHAR/game/build/` & `tools/` | **Yes** | Build scripts (`ps2/Makefile`, `ps2/files.txt`, `ps2/srr2linkr.cmd`, `ps2/simpsonscrt0.s`, `gc/files.txt`, `win32/SRR2.sln`, `xbox/SRR2.sln`) and 78 PS2 `.d` dependency manifests. |
| **`reference/SHAR/game/libs/`** | **MISSING** | **13 Radical FTech middleware libraries** required by all 4 platforms: `pure3d` (90 headers), `pddi`, `radcore` (30), `sim` (34), `scrooby` (22), `choreo` (18), `radmath` (11), `poser` (7), `radcontent` (7), `radscript` (5), `radmusic` (4), `radsound` (4), `radmovie` (1), plus `png`/`zlib`/`radbuild`. |

### Dual-Track Execution Strategy

Rather than blocking architecture on `game/libs/`, **`libps2cell` is deliberately architected at the PS2 hardware + Sony EE SDK boundary**, making the platform layer cleanly support **both** execution tracks:

- **Track A (Primary — Full Native Source Port, once `reference/SHAR/game/libs/` is supplied)**:
  1. Compile the full PS2 C++ codebase (`game/code/` + `game/libs/`, including PS2 PDDI, `radcore`, `radsound`, `radmovie`, `radmath`) natively with PSL1GHT `ppu-g++` against **`libps2cell` (Tier 1)**. This validates `libps2cell` end-to-end on real PS2 game + middleware code (VU1 microcode, VIF1 chains, GS registers, SPU2 VAG, IPU MPEG-2, IOP SIF RPC).
  2. Layer **Tier 2 Native Fast-Path Hooks** (PDDI-RSX native renderer, RSX hardware occlusion queries for lens flares, SPE `P3DZ` decompression, optional offline native asset packs) to maximize 1080p60 + MLAA/MSAA headroom.
- **Track B (Ecosystem Goal — Static Binary Recompilation on `libps2cell`)**:
  - A statically recompiled PS2 ELF has Sony's EE SDK statically linked inside it, so it does **not** enter through `include/sce/` C headers. Instead, it requires a **second, lower entry layer** (EE `syscall` dispatcher, `0x10000000`–`0x12001000` MMIO decoder, guest interrupt/alarm trampoline, SIF DMA/signature hooks, and a Cell-friendly PPU recompiler emitting C-local registers rather than a `ctx->` struct) feeding into the exact same **`libps2cell` core engines** (DMAC/VIF1, AOT-lifted VU1, GIF/GS→RSX, SPU2, IPU, CDVD, MC, fibers) plus generic address-based function hooks.
  - See **[STATIC_RECOMP_FEASIBILITY.md](./STATIC_RECOMP_FEASIBILITY.md)** for the full boundary analysis, Cell PPU performance estimates, and what must be built to support static recompilations cleanly alongside source/decomp ports.

*(See [SHAR_PORT_PLAN.md §2](./SHAR_PORT_PLAN.md#2-resolving-missing-gameslibs-track-a-vs-track-b) for the full library dependency breakdown.)*

---

## 4. Architectural Synthesis: Learning from `fzgx-ps3` & Sony `ps2_netemu`

Our architecture synthesizes two proven bodies of real-PS3 hardware engineering:

1. **Sony's `ps2_netemu` (LV1 Guest OS)** — proves how to decompose PS2's asymmetric hardware pipelines (EE, DMAC/VIF1, VU1, GIF/GS FE, SPU2, IPU) across Cell's SPEs, and exposes exact PS2 hardware pitfalls (VU1 memory in SPE LS, time-sharing IPU with post-processing/GS work, `XGKick` sync, FPU/VU FTZ/RTZ, GS mipmap & `SCANMSK` hazards).
2. **`fzgx-ps3` (GameOS PSL1GHT)** — proves what real PS3 RSX + 6-SPE hardware can sustain at **1920×1080 / 60 FPS** under GameOS: tiled color/depth + Z32 compression + ZCull (40 ms → 17.2 ms on bandwidth-bound scenes), zero-copy display flip (saving 2.4 ms), 64 MB RSX-mapped Main Memory texture pool (0.0 ms penalty vs VRAM), inline RSX command writers (`rsxcmd.h` + `0x1738` base offset), 64-line surface height alignment (preventing RSX clear-block corruption), dedicated real-time audio SPE isolation, and **4-SPE MLAA** in **3.16 ms** writing modified rows directly back to tiled VRAM.

| Dimension | `fzgx-ps3` (GC → PS3) | Sony `ps2_netemu` (PS2 Emu) | **`libps2cell` + `shar-ps3` (Native PS2 → PS3)** |
|---|---|---|---|
| **Execution Environment** | GameOS (PSL1GHT, **6 user SPEs**) | LV1 Guest OS (7 SPEs) | GameOS (PSL1GHT, **6 user SPEs**) |
| **Main CPU (EE / Gecko)** | Native PPC (`ppu-gcc -mptr32 -mlong32`) | MIPS R5900 JIT on PPU:1 | Native C++ (`ppu-g++` LP64) or `PS2Recomp` on **PPU HW0** |
| **IOP (R3000A)** | N/A | Full R3000A emu on **SPU0** | **Eliminated** — lightweight HLE IOP/SIF RPC on PPU HW1 |
| **Audio (DSP / SPU2)** | AX DSP on 1 SPE (32→48 kHz) | SPU2 on **SPU1** (48 kHz) | Bit-accurate 48-voice **SPU2 on SPE 0** (native 48 kHz, zero resample) |
| **Geometry / Microcode** | GX FIFO + FE culler on 1 SPE | VU1 (**SPU2**) + EEDMA/VIF1 (**SPU3**) | **SPE 1**: DMAC/VIF1 + AOT-lifted VU1 (16 KB data + 16 KB code in LS); **bypassed in Tier 2** |
| **GPU Frontend** | `fespu.c` + PPU `rsxcmd.h` | GIF/GS FE on **SPU4** | **SPE 2**: GIF tag parser, GS state reducer, frustum culler, CLUT/swizzle decoder |
| **Rasterizer** | Hardware **RSX** (1080p60) | Software GS BE on **SPU5 + SPU6/7** (480i/p, no mipmaps) | Hardware **RSX** (tiled, ZCull, NV40 `fpgen`/`vpgen`, **1080p60** + 16x AF + mipmaps) |
| **Video Decode (THP/IPU)** | Time-shared SPE worker | IPU MPEG-2 on **SPU6** (time-shared w/ GS BE) | **SPE 3–5** shared job queue: **IPU MPEG-2** time-shared with **SPE MLAA** & **P3DZ LZ** |
| **Antialiasing** | 4-SPE MLAA (~3.16 ms) or 2x MSAA (40 MB) | None (software smooth filter) | **4-SPE MLAA** (3–4 SPEs in Tier 2; 3 SPEs in Tier 1) or **2x MSAA** (40 MB slab) |
| **ABI / Toolchain** | C-only (`-mptr32 -mlong32` GCC 13.2) | Sony internal | Open-source **PSL1GHT + GCC 13.2** (LP64 C++ w/ `-frtti -fno-exceptions` + 32-bit EE arena) |

---

## 5. High-Level System Architecture

```mermaid
flowchart TB
    subgraph GameLayer["Game Layer (SHAR / Any PS2 Source, Decomp, or PS2Recomp Title)"]
        GameCode["Game Logic + Engine\n(SHAR game/code + FTech / or PS2Recomp C++)"]
        Tier2Hook["Optional Tier 2 Fast-Path\n(PDDI-RSX Native Geometry, Occlusion, Native Packs)"]
    end

    subgraph LibPS2Cell["libps2cell — Reusable PS2-to-PS3 Platform Layer (Open-Source PSL1GHT)"]
        direction TB
        subgraph PPU0["PPU HW Thread 0 — Emotion Engine Domain"]
            EEKern["EE Kernel Scheduler\n(Threads, Semas, Intrs, Timers)"]
            EEMem["32-bit EE Virtual Arena\n(32–64 MB < 4 GiB + 16 KB SPR)"]
            VU0["VU0 Macro/Micro\n(PPU VMX/AltiVec SIMD)"]
        end

        subgraph PPU1["PPU HW Thread 1 — RSX & I/O Domain"]
            RSXSub["RSX Backend (rsxcmd.h)\nNV40 vpgen/fpgen Cache + Tiled/ZCull"]
            IOPHLE["IOP SIF RPC HLE Registry\n(libsd, pad, mc, cdvd + Custom IRX Plugins)"]
            SysIO["CDVD ISO/HDD + DS3 Pad/Press + Memcard"]
        end

        subgraph SPEs["6 User SPEs (GameOS) over 204.8 GB/s EIB"]
            SPE0["SPE 0 (Dedicated)\n48-Voice SPU2 Synth\n(VAG, Gaussian, ADSR, Reverb → 48 kHz)"]
            SPE1["SPE 1 (Tier 1 Dedicated / Tier 2 Worker)\nDMAC/MFIFO + VIF1 Unpack\n+ AOT VU1 Microcode (32 KB in LS)"]
            SPE2["SPE 2 (Tier 1 Dedicated / Tier 2 Worker)\nGIF Parser + GS State Reducer\n+ Frustum Culler + GS Swizzle/CLUT"]
            SPEPool["SPE 3–5 (Shared Job Queue — Expands to 1–5 in Tier 2)\n• 4-SPE MLAA (3.16 ms @ 1080p)\n• IPU MPEG-2 FMV Decode (time-shared)\n• P3DZ / Asset LZ Decompression"]
        end
    end

    subgraph PS3HW["PlayStation 3 Hardware (GameOS / LV2)"]
        RSX["RSX Reality Synthesizer (NV40)\n249 MB GDDR3 VRAM (Tiled Targets + 40 MB MSAA Slab)"]
        XDR["205 MB Usable XDR Main RAM\n(64 MB RSX-Mapped Texture Pool + EE Arena + Rings)"]
        AudioOut["LV2 audioPort (48 kHz 2ch/5.1)"]
    end

    GameCode --> EEKern
    GameCode --> EEMem
    GameCode --> VU0
    GameCode --> IOPHLE
    GameCode -. "Tier 2 Bypass" .-> Tier2Hook
    Tier2Hook --> RSXSub
    EEMem -- "DMA Chains / VIF1" --> SPE1
    SPE1 -- "XGKICK GIF Packets" --> SPE2
    SPE2 -- "Reduced Draw Lists" --> RSXSub
    SPE2 -- "Decoded Textures" --> XDR
    RSXSub -- "Inline FIFO + 0x1738" --> RSX
    RSX -- "1.02 ms rsxSetTransferImage" --> SPEPool
    SPEPool -- "Modified Rows Direct to VRAM" --> RSX
    IOPHLE -- "SPU2 Regs / VAG DMA" --> SPE0
    SPE0 -- "48 kHz PCM" --> AudioOut
    SysIO --> XDR
```

---

## 6. Branching, Maintainability & Engineering Principles

### Keeping `libps2cell` Pure Without a Diverging Branch
Rather than maintaining a long-lived `libps2cell-reference` branch (which inevitably bit-rots as RSX, SPE, SPU2, and bug fixes land on `main`), **`main` stays unified via three strict architectural rules** (codified in [AGENTS.md](../AGENTS.md)):
1. **Strict One-Way Dependency**: `src/` depends on `libps2cell/`; `libps2cell/` never references SHAR or `src/`.
2. **Dual-Backend Build Matrix on `main`**: SHAR builds cleanly under both `SHAR_BACKEND=ps2_tier1` (unmodified PS2 PDDI → `libps2cell` Tier 1, kept green in CI and milestone-tagged as `v0.1-tier1-reference`) and `SHAR_BACKEND=native_tier2` (SHAR's native `pddi/ps3/` fast-path sharing 100% of `libps2cell`'s RSX surface/tiled/ZCull/MLAA/MSAA, SPU2, IPU, IOP RPC, CDVD, pad, and profiler infrastructure).
3. **"Push-Down First" Rule**: Every optimization that benefits PS2 ports generally (tiled VRAM, ZCull, solid-draw elision, SPE culling, AOT VU1 lifting, 4-SPE MLAA, 64 MB Main-Mem textures, `rsxcmd.h` + `0x1738`) is implemented inside `libps2cell/`, leaving only truly engine-specific shortcuts in `src/`. When ready, `libps2cell/` publishes directly as a standalone library via `git subtree`.

## 7. Legal, Open-Source & Engineering Principles

1. **100% Open-Source Toolchain**: Built exclusively on **PSL1GHT** + **ps3dev** (`powerpc64-ps3-elf-g++` GCC 13.2.0, `spu-gcc`, `newlib`, `rsx` / `gcm_sys`). Zero dependency on Sony's proprietary Cell SDK or leaked SCE headers/binaries.
2. **Zero Copyrighted Assets Distributed**: No game binaries, RCF archives, textures, audio, movies, or PS2 BIOS images are ever committed or shipped in `.pkg` releases. The user supplies their own retail PS2 disc image (`SLUS_206.24` / `SLES_518.97`), mounted directly or preprocessed locally by an optional open-source PC asset pack tool.
3. **Host-First Determinism, Hardware-Only Performance Truth**: Every `libps2cell` component (EE kernel, VIF1/VU1 lifter, GS→RSX compiler, SPU2 synth, IPU decoder) runs under deterministic host/QEMU-PPC64 unit tests before touching a PS3. RPCS3 serves as a rapid visual sanity check only; **all performance, memory-bandwidth, and RSX correctness claims require real PS3 hardware validation**.
4. **Upstream Everything**: Every PSL1GHT, `librsx`, `newlib`, and `ps3toolchain` fix discovered during development is maintained as clean patches in `upstream/` and contributed back to `ps3dev`, continuing the discipline established by `fzgx-ps3`.
