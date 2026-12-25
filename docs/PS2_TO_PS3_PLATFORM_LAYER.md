# `libps2cell` — Reusable PS2-to-PS3 Platform Library Specification

> **Goal**: Design a clean, modular, MIT/BSD-licensed PS2 hardware & SCE EE SDK compatibility layer for PlayStation 3 (**GameOS + PSL1GHT + Cell + RSX**) that runs any PS2 source port, decompilation, or static recompilation (`PS2Recomp`) at native HD resolutions and 60 FPS, while offering clean Tier 2 escape hatches for engine-native RSX/SPU acceleration.

---

## 1. Two-Tier Architecture Philosophy

A single-layer wrapper forces an undesirable trade-off between **universality** (running unmodified PS2 VIF/VU1/GS/IOP code) and **peak PS3 performance** (exploiting RSX vertex buffers, native shaders, and all 6 SPEs). `libps2cell` solves this cleanly with two explicit tiers:

| Tier | Purpose | What Games Plug Into | Target Use Cases |
|---|---|---|---|
| **Tier 1A: Sony EE SDK C-API Entry** | Clean-room C/C++ implementation of Sony EE SDK functions over `libps2cell`'s hardware engines. | `libps2cell/include/sce/` (`eekernel.h`, `libdma.h`, `libgraph.h`, `libpkt.h`, `libipu.h`, `libcdvd.h`, `libpad.h`, `libmtap.h`, `libmc.h`, `libscf.h`, `libsdr.h`, `sifrpc.h`). | Source ports (SHAR Stage 1) and full/partial C/C++ decompilations (Jak, Sly, Ratchet, MGS, KH). |
| **Tier 1B: Hardware Boundary Entry *(Planned — see [STATIC_RECOMP_FEASIBILITY.md](./STATIC_RECOMP_FEASIBILITY.md))*** | Lower-level runtime entry for statically recompiled PS2 ELFs whose Sony SDK is compiled inside guest code. | EE `syscall` dispatcher, `0x10000000`–`0x12001000` MMIO decoder, guest interrupt/alarm trampolines, SIF DMA/signature hooks, and generic address-based function hooks — routing directly into the same DMAC/VIF1/VU1/GIF/GS/RSX/SPU2/IPU/kernel cores. | Static binary recompilations targeting Cell PPU + RSX. |
| **Tier 2: Optional Native Engine Fast-Path Hooks** | Opt-in C/C++ entry points that share Tier 1's RSX context, tiled surface pool, ZCull, MLAA/MSAA, SPE job queue, SPU2 audio, I/O, input, and profiler — while bypassing VIF1/VU1/GS translation for high-frequency draws or asset streaming. | Direct RSX mesh/material submission (`ps2cell_rsx_*`), hardware occlusion queries (`ps2cell_rsx_occlusion_*`), async SPE worker queue (`ps2cell_spu_submit`), and native texture/vertex registration (or address hooks for recompilations). | Showcase 1080p60+AA ports (SHAR Stage 2 PDDI-RSX), freeing SPE 1–2 for 4-SPE MLAA & SPE decompression. |

**Architectural Rule (from `fzgx-ps3`)**: *`ORIGINAL` fidelity means the game's visual result, not forcing legacy PS2 bus bottlenecks where a native path produces identical or superior output.* Tier 1 guarantees every PS2 game boots and renders accurately out of the box; Tier 2 lets flagship source ports bypass the PS2 geometry bottleneck without rebuilding OS, audio, input, display, AA, or profiling glue.

---

## 2. Cell Broadband Engine Workload Architecture (PPU + 6 SPEs + RSX)

### 2.1 Lessons from Sony `ps2_netemu` and `fzgx-ps3`

Under LV1 Guest OS, Sony's `ps2_netemu` had **7 usable SPEs** and **did not use RSX for GS rasterization** (only for final blitting/scaling). Under **GameOS (PSL1GHT)**, applications have **6 usable SPEs** (`sysSpuInitialize(6, 0)`), **2 PPU hardware threads** (SMT on one dual-issue in-order PowerPC core), and **full direct access to the RSX GPU**.

Comparing `ps2_netemu`'s 7-SPE layout against our 6-SPE native design reveals why native PS2-to-PS3 ports can achieve **1080p60 + MLAA** where `ps2_netemu` struggled at 480i:

| Sony `ps2_netemu` Core (7 SPEs, LV1) | What `ps2_netemu` Did | Fate in `libps2cell` (6 SPEs, GameOS) |
|---|---|---|
| **PPU:1** — Emotion Engine JIT | JIT-compiled MIPS R5900 → PPC64 | **PPU HW0**: Native compiled C/C++ game code + EE Kernel + VU0 VMX (**3–6× faster**, no JIT cache or translation overhead). |
| **PPU:0** — Mostly idle / devices | Minimal device plumbing | **PPU HW1**: Dedicated **RSX Submission Thread** (`rsxcmd.h` + NV40 shader cache) + low-CPU I/O & IOP HLE threads. |
| **SPU0** — IOP (PS1 R3000A emu) | Emulated entire 36.8 MHz MIPS IOP | **ELIMINATED** — replaced by lightweight HLE IOP SIF RPC handlers on PPU HW1 (< 1% CPU). |
| **SPU1** — SPU2 + GS alpha/smooth | 48-voice SPU2 + minor GS assist | **SPE 0 (Dedicated)**: Bit-accurate 48-voice **SPU2 Synthesizer** (48 kHz direct to LV2 `audioPort`, ~8–12% SPE load; strictly isolated from long `libspumars` jobs!). |
| **SPU2** — VU1 (translated on PPU) | Ran VU1 microcode with 16 KB VU1 mem at LS `0x0` | **SPE 1 (Mode A)**: **DMAC/MFIFO + VIF1 Unpacker + AOT-lifted VU1 Executor** (16 KB VU1 data + 16 KB code permanently resident in 256 KB LS). Reclaimed into worker pool in **Mode B (Tier 2)**. |
| **SPU3** — EEDMA + VIF1 | Channel 1/2 DMA + VIF1 unpacks | Coalesced with **SPE 1** (or optional 2-SPE split for extreme VU1-bound games like *Shadow of the Colossus* / *God of War II*). |
| **SPU4** — GS FrontEnd (GIF/Regs) | GIF tag parsing & GS register shadow | **SPE 2 (Mode A)**: **GIF Parser + GS State Reducer + Frustum Culler + GS Swizzle/CLUT Decoder** (analogous to `fzgx-ps3/ps3/gx/fespu.c`). Reclaimed into worker pool in **Mode B (Tier 2)**. |
| **SPU5** — GS BackEnd (SW Raster) | Software triangle rasterizer on SPE | **REPLACED BY HARDWARE RSX GPU** — unlocking native 1080p, 16x AF, hardware mipmaps, tiled VRAM, ZCull, and 2x MSAA. |
| **SPU6 (+ virtual SPU7)** — IPU / GS BE | IPU MPEG-2 time-shared with 2nd GS BE thread | **SPE 3–5 (Shared Job Pool)**: **SPE MLAA** (3 SPEs in Mode A; **4 SPEs** in Mode B = **3.16 ms @ 1080p**), **time-shared** with **IPU MPEG-2 FMV Decode** (FMVs never run 3D MLAA!) and **LZ/Asset Decompression**. |

### 2.2 Detailed Cell Pipeline Diagram

```mermaid
flowchart LR
    subgraph PPU["Cell PPU (Dual-Threaded SMT, 3.2 GHz)"]
        HW0["PPU HW0\n• Game C++ / Recomp\n• EE Kernel Scheduler\n• VU0 via VMX128"]
        HW1["PPU HW1\n• RSX Command Builder (rsxcmd.h)\n• NV40 vpgen / fpgen Cache\n• IOP SIF RPC HLE + Async CDVD/MC"]
    end

    subgraph EIB["Element Interconnect Bus (204.8 GB/s) + XDR RAM"]
        Arena["32-bit EE Arena (<4 GiB)\nDMAC Rings + 64 MB RSX Tex Pool"]
    end

    subgraph SPUs["6 User SPEs (256 KB Local Store Each)"]
        S0["SPE 0 (Isolated RT)\nSPU2 48-Voice Synth\n(VAG + Gaussian + Reverb)"]
        S1["SPE 1 (Tier 1)\nDMAC/MFIFO + VIF1\n+ AOT VU1 (32 KB LS)"]
        S2["SPE 2 (Tier 1)\nGIF + GS State Reducer\n+ Frustum Cull + CLUT"]
        S35["SPE 3..5 (libspumars Pool)\n• MLAA (3–4 SPEs)\n• IPU MPEG-2 (FMV)\n• LZ Decomp / Skinning"]
    end

    subgraph GPU["RSX (500 MHz NV40) + 249 MB GDDR3"]
        Tiled["Tiled Color/Z32 + ZCull\nZero-Copy Flip Pool\n40 MB Pre-Reserved MSAA Slab"]
    end

    HW0 --> Arena
    Arena --> S1
    S1 -- "XGKICK Ring" --> S2
    S2 -- "Compact Draw Cmds" --> HW1
    S2 -- "Unswizzled Tex" --> Arena
    HW1 -- "Inline FIFO + 0x1738" --> Tiled
    Tiled -- "1.02 ms TransferImage" --> S35
    S35 -- "Modified Rows Direct" --> Tiled
    HW1 -- "SPU2 Mailbox" --> S0
    S0 -- "48 kHz DMA" --> Audio["LV2 audioPort"]
```

### 2.3 Hard SPE Scheduling Rules (Proven on Real Hardware)

1. **Real-Time Audio Isolation**: Both `nucleus-ps3` and `fzgx-ps3` proved that sharing `libspumars` between real-time audio and multi-millisecond jobs (MLAA, video decode) causes audible dropouts. **SPE 0 runs a dedicated `sysSpuThread` loop driven by `audioPort` read-index polling and inbound mailbox notifications**. Only bounded sub-50 µs micro-jobs (if ever needed, like `fzgx-ps3`'s 0.01 ms vertex conversions) may piggyback on SPE 0 — never MLAA or MPEG-2.
2. **No SPE DMA to PPU Stacks**: On PS3 LV2, PPU thread stacks live in `0xD0000000`–`0xE0000000`, which **SPE MFC DMA cannot access**. Every buffer passed between PPU and SPE (`DMAC` packets, `VIF1` buffers, `SIF` RPC payloads, `SPU2` RAM, `IPU` bitstreams) **must** reside in 128-byte-aligned heap / EE Arena memory below `0xC0000000`.
3. **Mode A vs. Mode B Dynamic Reconfiguration**:
   - **Mode A (Tier 1 Universal PS2)**: SPE 0 = SPU2, SPE 1 = DMAC/VIF1/VU1, SPE 2 = GIF/GS FE, SPE 3–5 = Shared Pool (3-SPE MLAA ≈ **3.79 ms** @ 1080p, or IPU MPEG-2 during FMVs).
   - **Mode B (Tier 2 Native Renderer Bypass)**: SPE 1 & SPE 2 idle out of VU1/GS and join the Shared Pool → **4-SPE MLAA** (**3.16 ms** @ 1080p, measured on real PS3 in `fzgx-ps3`) + 1 SPE for async `P3DZ` decompression / skinning / particle updates.
4. **SPSC Lock-Free Rings + SPU Signal Notifications**: Use 128-byte cache-line-aligned ring buffers with `lwsync`/`sync` on PPU and `mfc_get`/`mfc_put` with fence tags on SPE, mirroring `fzgx-ps3/ps3/gx/vxjob.c` (atomic head/tail with watchdog fallback and zero mutexes on the hot path).

---

## 3. Subsystem Specifications

### 3.1 ABI, Endianness & EE Memory Model (`libps2_mem`)

#### ABI Reality on Open-Source PSL1GHT
Unlike Sony's proprietary Cell SDK (`ILP32`), open-source PSL1GHT (`powerpc64-ps3-elf-g++` GCC 13.2.0) uses **LP64** (`sizeof(void*) == 8`, `sizeof(long) == 8`), while PS2's `ee-gcc` used **EABI64** (`sizeof(void*) == 4`, `sizeof(long) == 8`):

| Type / Property | PS2 `ee-gcc` | GC `mwcc` | PSL1GHT `ppu-g++` (Stock LP64) | `fzgx-ps3` `ppu-gcc -mptr32 -mlong32` |
|---|---|---|---|---|
| Endianness | Little-Endian | Big-Endian | Big-Endian | Big-Endian |
| `sizeof(int)` | 4 | 4 | 4 | 4 |
| `sizeof(long)` | **8** | 4 | **8** *(matches PS2!)* | 4 |
| `sizeof(void*)` | 4 | 4 | **8** *(LV2 user EAs always `< 4 GiB`)* | 4 *(C only; `g++` unsupported)* |
| C++ RTTI / `libstdc++` | Yes | Yes | **Full Support** | Not yet supported in `g++` |

**Design Decision**:
- **`libps2cell` compiles cleanly as stock PSL1GHT LP64 C/C++** so C++ games (like SHAR with 198 `dynamic_cast` calls) work immediately with full `libstdc++` and RTTI (`-frtti -fno-exceptions`).
- **32-Bit EE Virtual Address Arena (`ps2_ee_arena`)**: `libps2cell` allocates a contiguous, 1 MB-aligned **32 MB** (or expandable 64 MB) EE RAM block guaranteed `< 4 GiB` (`((u64)(uintptr_t)base >> 32) == 0`).
  - For **binary recompilation (`PS2Recomp`) / decomp ports**: EE addresses `0x00000000`–`0x01FFFFFF` index directly into `ee_ram_base + (ea & 0x01FFFFFF)` (with uncached mirrors `0x20000000`/`0x30000000` masked identically).
  - For **native LP64 source ports (SHAR)**: Since every PS3 GameOS heap address already fits in 32 bits (`< 0xC0000000`), `ps2_ea_to_u32(void* p)` and `ps2_u32_to_ptr(uint32_t a)` are zero-cost truncations/zero-extensions with a debug assertion checking `a < 0xD0000000` (catching stack-pointer DMA mistakes immediately!).
- **PS2 Scratchpad RAM (`0x70000000`, 16 KB)**: Mapped to a dedicated 16 KB, 128-byte-aligned buffer pinned hot in PPU L2 cache (`ps2_spr_base`). `libps2_dma` channels `fromSPR` (ch 8) and `toSPR` (ch 9) recognize both `0x70000000`–`0x70003FFF` and `ps2_spr_base` (explicitly avoiding `ps2_netemu`'s known panic bug on SPR↔VU1 DMA transfers!).

#### Endianness Boundary
Rather than scattering ad-hoc byte swaps throughout game code, `libps2cell` enforces a clean endianness contract:
- **Host-Endian (Big-Endian)** in PPU C++ game memory & `libps2cell` C structs.
- **Little-Endian Stream Boundary** at disc I/O (ISO9660/RCF/P3D/VAG/RMV), raw PS2 DMA chains (`PRIM_GROUP_MEMORY_IMAGE` VIF packets), GS texture uploads, and `PS2Recomp` `rdram[]` loads/stores.
- Hardware-accelerated byte-swapping:
  - **PPU**: Single-cycle PowerPC `lwbrx` / `lhbrx` / `stwbrx` / `sthbrx` (`__builtin_bswap32` / `__builtin_bswap16`).
  - **SPE**: Zero-branch 16-byte SIMD `spu_shuffle(vec, vec, SHUF_BSWAP32_X4)` — byte-swapping **4 floats or 4 uint32s per cycle** inline inside VIF1 `UNPACK` and GS texture unswizzling!

#### PS2 Floating-Point & VU Semantics (Learned from `ps2_netemu`)
PS2 EE COP1 (FPU) and VU0/VU1 use **non-IEEE-754 single-precision floats**: no NaN/Inf (clamped to `±FLT_MAX`, exponent `0xFF` is a valid number!), denormals flushed to zero (**FTZ**), and **round-toward-zero (RTZ)**.
- **Good news for Cell SPEs**: Cell's SPU single-precision vector pipeline natively implements **FTZ, RTZ, and extended exponent range without NaN/Inf** — an almost **exact hardware match for PS2 VU1**! (The one subtlety `ps2_netemu` documented: SPU single-precision `fa`/`fs` do not set IEEE overflow/underflow flags, which virtually zero PS2 games inspect.)
- **On PPU**: Enable `-fno-strict-aliasing` and `-ffp-contract=on` (via `fzgx-ps3`'s GCC 13.2 patch) for consistent FMA behavior; VMX128 runs in Java-off (NJ=1, FTZ) mode to match VU0 FTZ semantics.

---

### 3.2 EE Kernel, Threads, Interrupts & Timers (`libps2_kernel`)

PS2's EE Kernel (`eekernel.h`) implements a **single-core, strictly priority-preemptive + cooperative (`RotateThreadReadyQueue`)** thread model where threads of equal priority never preempt each other unless they block or yield. Running PS2 game threads simultaneously across multiple host threads creates race conditions that never existed on single-core EE!

**Architecture (adapted from `fzgx-ps3/ps3/os/thread.c` & `intr.c`)**:
- **Single-Active EE Thread Scheduler** (default mode, matching `fzgx-ps3` / `melee-ps3`):
  - All EE game threads run on PPU HW0 under a lightweight cooperative/priority scheduler backed by `sysThread` + a global scheduler token (or custom 64-bit `setjmp`/`longjmp` / `swapcontext` coroutines — using `fzgx-ps3`'s patched 64-bit `setjmp.S`, NEVER stock PSL1GHT newlib `setjmp` which corrupts upper 32 bits of `r14–r31`!).
  - Full EE API coverage: `CreateThread`, `StartThread`, `DeleteThread`, `ChangeThreadPriority`, `RotateThreadReadyQueue`, `SleepThread`, `WakeupThread`, `iWakeupThread`, `SuspendThread`, `ResumeThread`, `CreateSema`, `DeleteSema`, `SignalSema`, `iSignalSema`, `WaitSema`, `PollSema`, `ReferSemaStatus`, `ReferThreadStatus`, `DI`/`EI` (critical section mask).
- **Interrupt & Alarm Dispatch**:
  - `AddIntcHandler` / `RemoveIntcHandler` (`INTC_VBLANK_S`, `INTC_VBLANK_E`, `INTC_GS`, `INTC_TIM0..3`), `AddDmacHandler` (`DMAC_VIF1`, `DMAC_GIF`, `DMAC_SIF0/1`, `DMAC_TO_IPU`, `DMAC_FROM_IPU`), `SetAlarm` / `ReleaseAlarm`.
  - VBlank interrupt synthesized cleanly from RSX flip / VBlank callback (`gcmSetVBlankHandler`) at 59.94 Hz (or 50 Hz PAL mode), safely waking VBlank semaphores (`iSignalSema`) via atomic interrupt flags checked at scheduler yield/timer points.
- **Timers & `CELL_TB_BUG` Safety**:
  - PS2 EE Bus Clock (147.456 MHz) / CPU Clock (294.912 MHz) derived from Cell Timebase (79.8 MHz) via `mftb` wrapped in the mandatory **`CELL_TB_BUG` workaround** (re-reading whenever the low 32-bit word is `0`, proven in `fzgx-ps3/ps3/os/prof.h`).
- **`FlushCache(0)`**: Translates to a lightweight PPU `lwsync` (since Cell PPU & SPE MFC are hardware cache-coherent with XDR RAM, unlike EE's non-coherent DMA cache!).

---

### 3.3 VU0 Macro & Micro Execution (`libps2_vu0`)

PS2 games use VU0 in two modes:
1. **VU0 Macro Mode (COP2 inline instructions in EE code — matrix multiplies, dot/cross products, ray-triangle tests)**:
   - Translated to inline **PPU AltiVec/VMX128** (`<altivec.h>`) intrinsics in `libps2_vu0_vmx.h`:
     - `vmul`/`vadd`/`vsub`/`vmadd` → `vec_madd` / `vec_add` / `vec_sub` (single-cycle 4-wide float SIMD!).
     - `vopmula` + `vopmsub` (outer product / cross product, e.g., SHAR's `IntersectManager.cpp`!) → two `vec_perm` + `vec_madd` + `vec_nmsub` (4 instructions total!).
     - `lqc2`/`sqc2` → `vec_ld`/`vec_st` with **explicit alignment hygiene** (explicitly avoiding `ps2_netemu`'s `stvx` low-4-bit truncation bug!).
   - For source ports like SHAR, portable C++ fallbacks already exist (and benefit automatically from VMX auto-vectorization or targeted VMX math overrides in `radmath`).
2. **VU0 Micro Mode (`vcallms` / `vcallmsr`, 4 KB Code + 4 KB Data)**:
   - Handled by an **AOT VU-to-C/VMX lifter** (sharing the exact same IR as our VU1 lifter!) with an accurate PPU interpreter fallback for dynamically patched VU0 microprograms.
   - Explicitly models the real-hardware VU0 quirks documented in `ps2_netemu`:
     - `CTC2`/`CFC2` to the `R` (random) register masks strictly to the **lower 23 bits** with upper bits fixed to `0x3F800000`.
     - Accurate `MAC`/`CLIP`/`STATUS` 4-cycle flag pipeline tracking (and branch delay slot flag propagation) so games relying on sticky flags never suffer SPS (spiky polygon syndrome).
     - Full `T-Bit` and `E-Bit` handling (`TPC` accurately updated on halt).

---

### 3.4 Graphics Pipeline: DMAC/MFIFO → VIF1 → VU1 → GIF → GS → RSX (`libps2_gfx`)

This is the centerpiece of `libps2cell` — turning PS2's notoriously idiosyncratic vector-and-rasterizer pipeline into a **1080p60 hardware-accelerated RSX showcase**.

#### Stage A — SPE 1: DMAC / MFIFO + VIF1 Unpacker + VU1 Executor
Modeled directly on Sony `ps2_netemu`'s SPU2 (VU1) + SPU3 (EEDMA/VIF1), combined onto **SPE 1** to eliminate cross-SPE DMA latency on typical titles (with an optional 2-SPE split flag for ultra-VU1-heavy titles):

- **Permanent Local Store Residency (Zero VU1 Memory Latency)**:
  - PS2 VU1 has **16 KB VU1 Data Memory** (`0x1100C000`) and **16 KB VU1 Micro Memory** (`0x11008000`).
  - Just like `ps2_netemu` placed VU1 at the base of SPU2's Local Store, **SPE 1 permanently pins all 16 KB VU1 Data Mem + 16 KB VU1 Code Mem inside its 256 KB Local Store** (using only 12.5% of LS!).
- **DMAC Channel 1 (VIF1), Channel 2 (GIF) & MFIFO**:
  - Walks EE DMA source-chain tags (`REFE`, `CNT`, `NEXT`, `REF`, `REFS`, `CALL`, `RET`, `END`) directly via `mfc_get` double-buffered DMA into SPE 1 LS.
  - Supports **MFIFO** (ring buffer in EE RAM using `D8_MADR`/`RBOR`/`RBSR`) as well as direct `sceDmaSend` / `sceDmaSendN` / `sceGsSyncPath`.
- **VIF1 Command Decoder & SIMD `UNPACK`**:
  - Full VIF1 state machine: `NOP`, `STCYCL` (`CL`/`WL` skipping & filling writes), `OFFSET`, `BASE`, `ITOP`, `STMOD` (normal / offset / difference decompression!), `MSKPATH3`, `MARK`, `FLUSHE`, `FLUSH`, `FLUSHA`, `MSCAL`, `MSCALF`, `MSCNT`, `STMASK`, `STROW`, `STCOL`, `MPG`, `DIRECT`, `DIRECTHL`, and all 12 `UNPACK` formats (`S-32`, `S-16`, `S-8`, `V2-32/16/8`, `V3-32/16/8`, `V4-32/16/8`, `V4-5` RGB5A1!).
  - **SIMD Unpack + Endian Swap**: SPE 1 unpacks little-endian `V4-8`/`V4-16`/`V3-32`/`V4-32` vertices into native big-endian 128-bit VU1 quadwords using `spu_shuffle` + `spu_convtf` at **> 2 GB/s inside Local Store**.
  - **Double-Buffering (`TOP`/`TOPS`)**: Correctly toggles `TOP = BASE` / `BASE + OFFSET` on `MSCAL`/`MSCNT` and queues `XGKICK` packets to SPE 2 without overwriting active kick buffers (solving `ps2_netemu`'s instant-`XGKick` hazard!).
- **VU1 Microcode Execution — Two-Mode Strategy**:
  1. **AOT VU1-to-SPU-C Lifter (Primary — Zero Runtime JIT Overhead)**:
     - At build time (for known `.vutext` / `.DVP.overlay.*` overlays — e.g. SHAR's 9 overlays totaling only 16,992 bytes!), an offline Python/C++ tool lifts each VU1 microprogram into a clean, register-allocated **SPE C function using `<spu_intrinsics.h>`** (`spu_madd`, `spu_shuffle`, `spu_sel` for XYZW write masks!).
     - Upper + Lower dual-issue VU1 instructions map naturally to SPE's dual-issue odd/even pipelines (even pipe: float SIMD `fm`/`fma`/`fa`; odd pipe: `lqd`/`stqd`/`shufb`/branches).
     - Each `MPG` upload hashes the uploaded VU1 code with a **64-bit FNV-1a / xxHash over the ENTIRE loaded microprogram** (explicitly avoiding `ps2_netemu`'s notorious 4-opcode hash collision bug!) and dispatches directly to the native compiled SPE handler if matched.
  2. **Cached Interpreter / Threaded Dispatch Fallback**:
     - For unknown or dynamically synthesized VU1 microprograms, SPE 1 runs a compact threaded VU1 interpreter directly in LS — guaranteeing 100% compatibility out of the box even before AOT lifting.
- **High-Precision Vertex Preservation (HD Scaling Secret)**:
  - On real PS2 hardware, VU1 microprograms transform vertices into **12.4 fixed-point GS screen coordinates** (`2048.0 + x`, `2048.0 + y`, 16-bit/24-bit integer Z) right before `XGKICK`.
  - To avoid **1/16th-SD-pixel vertex jitter at 1080p** (where 1 PS2 640×448 pixel = 3×2.4 PS3 pixels!), `libps2cell`'s AOT VU1 lifter optionally detects `FTOI4` screen-conversion outputs (or retains full float `XYZF2` / clip-space `XYZW` side-channel attributes when hooks are registered), delivering **sub-pixel-accurate 1080p geometry**!

#### Stage B — SPE 2: GIF Parser + GS State Reducer + Frustum Culler + Texture/CLUT Decoder
Modeled on `ps2_netemu` SPU4 (GS FE) + `fzgx-ps3`'s `fespu.c`:

- **GIFtag Engine**: Full support for **PATH1 (`XGKICK`)**, **PATH2 (`VIF1 DIRECT`)**, and **PATH3 (DMAC Ch2)** with `MSKPATH3` arbitration, `PACKED` / `REGLIST` / `IMAGE` modes, `PRE` (PRIM override), `NLOOP`, `EOP`, and `A+D` register writes.
- **GS State Deduplication**: Shadows all GS contexts (Context 1 & Context 2 via `PRIM.CTXT`) and emits compact RSX delta packets to PPU HW1 only when effective state actually changes — cutting PPU RSX draw overhead by 35–50%.
- **SPE Frustum Culling (`fe_unseen` Pattern from `fzgx-ps3`)**: Computes per-kick AABB in GS/NDC space and discards completely off-screen or degenerate primitives on SPE 2 before PPU HW1 or RSX ever sees them (in `fzgx-ps3`, SPE culling dropped 13–66% of display lists and eliminated late frames on heavy scenes!).
- **4 MB Virtual GS VRAM + Texture/CLUT Decoder**:
  - Maintains a **4 MB virtual GS VRAM** image in XDR RAM (page-tracked with 8 KB dirty bitmasks per GS page) to accurately handle `BITBLTBUF` / `TRXPOS` / `TRXREG` / `TRXDIR` host→local, local→local, and local→host transfers, plus render-to-texture aliasing!
  - **PS2 GS Swizzle & CLUT Decode on SPE 2**: Decodes PS2's infamous tiled page/block/column layouts (`PSMCT32`, `PSMCT24`, `PSMCT16`, `PSMCT16S`, `PSMT8`, `PSMT4`, `PSMT8H`, `PSMT4HL`, `PSMT4HH`) and **CSM1 / CSM2 CLUT** lookup tables (`TEX0.CBP`/`CPSM`/`CSM`/`CSA`/`CLD`) directly into **RSX-swizzled RGBA8888 / A8R8G8B8 textures** in the **64 MB RSX-mapped Main Memory texture pool (`GCM_LOCATION_CELL`)**, cached in an LRU table of **4,096 texture slots** (matching `fzgx-ps3`'s real-PS3 fix for texture cache thrashing!).
  - **Crucial `fzgx-ps3` Real-PS3 Proof**: Placing textures in RSX-mapped Main Memory (`GCM_LOCATION_CELL`) had **0.0 ms performance penalty** vs VRAM (7.01 ms vs 7.04 ms mean RSX time at 1080p 16x AF!), leaving virtually all **249 MB GDDR3 VRAM** free for tiled 1080p color/depth targets and 2x MSAA!

#### Stage C — PPU HW1 + RSX Backend: NV40 Shader Synthesis & GS Fidelity
Every PS2 GS register state compiles dynamically into cached, compact **NV40 Vertex & Fragment Programs** (`vpgen` + `fpgen`, modeled directly on `fzgx-ps3/ps3/gx/vpgen.c` & `fpgen.c` with half-precision `H` register compaction and peephole optimization — which cut RSX shader time by ~23% on real PS3!):

| PS2 GS Hardware Feature | Why It Breaks Naive Ports | `libps2cell` NV40 RSX Implementation |
|---|---|---|
| **GS `0x80` = 1.0 Color/Alpha Scale** | PS2 GS treats `128` (`0x80`), NOT `255`, as `1.0` for vertex colors, texture modulation, and blend factors! | Vertex shader scales incoming `RGBA8` by `255.0/128.0` (`1.9921875`); FP applies exact GS `TEX0.TFX` math (`MODULATE`: `min(Ct*Cf*2, 1)`, `DECAL`, `HIGHLIGHT`, `HIGHLIGHT2`). |
| **GS Alpha Blend `(A - B) * C + D`** (`ALPHA_1/2`) | Supports arbitrary `Cs`/`Cd`/`0` for `A,B,D` and `As`/`Ad`/`FIX` for `C`, including `C=FIX` (0–255 → 0.0–2.0!) and subtractive blends (`Cd - Cs`). | Maps common modes directly to single-pass RSX hardware blend (`GL_FUNC_ADD`/`SUBTRACT`/`REVERSE_SUBTRACT` + `GCM_CONSTANT_COLOR` for `FIX`, premultiplying `Cs` in FP when `FIX > 0x80`); **Solid-Draw Blend Elision** (from `fzgx-ps3`) disables RSX blending completely whenever effective blend = `Cs` (huge 1080p bandwidth win!). |
| **Alpha Test `AFAIL` Modes** (`TEST_1/2`) | GS supports `AFAIL = KEEP`, `FB_ONLY` (skip Z write on alpha fail), `ZB_ONLY` (skip color write on alpha fail), `RGB_ONLY` (skip alpha & Z write)! | `KEEP` → hardware RSX `GCM_ALPHA_FUNC` + `KIL` in FP; `FB_ONLY`/`ZB_ONLY`/`RGB_ONLY` → automatic clean 2-pass RSX draw with complementary alpha compare & color/depth masks. |
| **Destination Alpha Test (`DATE` / `DATM`)** | Tests bit 7 of framebuffer alpha (`Ad == 0` or `Ad >= 0x80`) before writing — used for shadows, decals, & double-blend prevention. | Maps to **RSX Stencil Buffer** (mirroring GS `FBA`/alpha bit 7 into stencil bit 0, using hardware `GCM_STENCIL_FUNC`) with zero framebuffer readback! |
| **Texture `CLAMP_1/2` (`REGION_CLAMP` / `REGION_REPEAT`)** | PS2 supports arbitrary bit-masked sub-rect wrapping `(u & MINU) | MAXU` and sub-rect clamping inside texture atlases! | `REPEAT`/`CLAMP` → native RSX sampler wrap; `REGION_CLAMP`/`REGION_REPEAT` → 3-instruction `fpgen` UV wrap/clamp before `TEX`. |
| **Mipmaps (`TEX1`, `MIPTBP1/2`)** | Sony's `ps2_netemu` **completely dropped mipmaps**, breaking dozens of games! | Full **hardware RSX mipmap chains** + **user-selectable 2x–16x Anisotropic Filtering** + `TEX1.L`/`K` LOD bias mapping. |
| **`UV` (Texel Coords) vs `STQ` (Perspective)** (`PRIM.FST`) | `FST=1` uses 12.4 fixed-point texel coordinates with no perspective divide; `FST=0` uses `S/Q, T/Q`. | `vpgen` normalizes `UV` by `(1/tw, 1/th)` and forces `Q=1.0`, or passes `S, T, 0, Q` directly to RSX hardware `TXP` (perspective texture fetch). |
| **GS Z-Buffer (`ZBUF` 16/24/32-bit, Reversed-Z)** | PS2 games almost universally use `ZGEQUAL` (larger Z = closer, 0 = far, `0xFFFFFF` = near). | Native **RSX Tiled Z24S8** (`GCM_SURFACE_ZETA_Z24S8`) with **ZCull** configured for the game's active `ZTST` direction (`GCM_GREATER`/`GCM_GEQUAL`) + compressed depth! |
| **Render-to-Texture / Motion Blur (`FRAME` ↔ `TEX0`)** | Games bind a previous `FRAME` FBP as a `TEX0` texture for motion blur, refraction, reflections, or glow. | Virtual GS VRAM FBP registry resolves `TEX0.TBP0` directly to an **existing RSX render target in VRAM** (zero CPU readback!), supporting native-resolution or half-resolution feedback passes. |
| **`SCANMSK` Interlace Mask** | `ps2_netemu` ignored `SCANMSK`, breaking MGS/GT transparency. | Implemented via 2-instruction `fpgen` screen-Y parity `KIL` when `SCANMSK != 0`. |

#### Stage D — RSX Bandwidth, Tiling & Antialiasing Architecture (Hardware-Proven)
Directly incorporating every real-PS3 RSX lesson proved in `fzgx-ps3`:

1. **Inline RSX Command Stream (`rsxcmd.h`)**:
   - Eliminates `librsx` per-call stack-frame overhead (~40 instructions per 2-word register write), writes directly via a local `u32* p` pointer with single batch space reservation, `dcbz` cache-line pre-clearing on ring advance, and **NV40 method `0x1738` (Vertex Data Base Offset)** so shared vertex layouts emit 1 word per mesh instead of N attribute words.
2. **Mandatory Tiled Memory + ZCull + 64-Line Alignment**:
   - All color and depth render targets are placed in **tiled GDDR3 VRAM** (`gcmSetTileInfo`) with **ZCull** (`gcmBindZcull`) and **Z-compression** enabled. (In `fzgx-ps3`, disabling tiled memory made 1080p RSX time explode from **17.2 ms → 40.0 ms**!)
   - **64-Line Height Padding Rule**: Every render target height is rounded up to a **multiple of 64 lines** (e.g., 1080 → **1088** or **1152**; 720 → **768**) because the real PS3 RSX clears whole 64-line blocks — failing to pad silently overwrote adjacent fragment programs on real hardware (invisible in RPCS3!).
   - **Zero-Copy Display Surface Pool**: Full-screen color targets are allocated from a ring pool that never hands out the currently displayed scanout surface, enabling **direct `gcmSetFlip` with zero full-screen copy** (saving **2.4 ms/frame** at 1080p on real PS3!).
   - **Post-Flip State Rebind**: Automatically invalidates cached RSX surface/viewport/vertex-attribute bindings after every `gcmSetFlip` (real-hardware/RPCS3 RSX requirement documented in `fzgx-ps3/docs/PSL1GHT-fixes.md #10`).
3. **Antialiasing Modes (Runtime-Selectable)**:
   - **OFF**: Pure native 480p / 720p / 1080p.
   - **SPE MLAA (Recommended 1080p60 Default)**:
     - RSX blits finished 3D color buffer to XDR main memory via **`rsxSetTransferImage`** (**1.02 ms** at 1080p — 2.7× faster than `rsxSetTransferData` at 2.80 ms and 3.5× faster than a quad draw at 3.59 ms!).
     - **3 SPEs (Mode A)** or **4 SPEs (Mode B)** execute bitmask edge detection (16 px/iter) + 64×64 tile smoothing, writing **only modified rows directly back into tiled GDDR3 VRAM** (0.0 ms RSX copy-back!).
     - Measured real-PS3 cost (`fzgx-ps3`): **3.16 ms** (4 SPEs) / **3.79 ms** (3 SPEs) on typical scenes, **5.72 ms** on extreme high-frequency scenes — overlapped 1 frame behind 3D while 2D HUD renders crisp on top with zero latency! Includes a 13 ms safety deadline so MLAA can never stall 60 FPS.
   - **RSX 2x MSAA**:
     - Pre-reserves a **contiguous 40 MB VRAM slab at boot** (preventing fragmentation failures when toggled at runtime, learned from `fzgx-ps3`!).
     - Tiled, compressed 2x MSAA color + depth resolved cleanly on present; zero frame latency (~2.2–2.5 ms RSX overhead at 1080p).

---

### 3.5 Audio: 48-Voice SPU2 Synthesizer + Modular IOP SIF RPC (`libps2_spu2` & `libps2_iop`)

PS2's audio architecture splits cleanly into two halves: the **SPU2 hardware synthesizer** (running on **SPE 0**) and the **IOP RPC control layer** (running as lightweight HLE on **PPU HW1**).

#### Dedicated SPE 0 — Bit-Accurate PS2 SPU2 Synthesizer
PS2 SPU2 has **2 cores × 24 voices = 48 ADPCM voices**, **2 MB SPU2 local RAM**, and a fixed **48,000 Hz** hardware output rate — matching PS3's LV2 `audioPort` (**48,000 Hz**, 2ch stereo or 5.1 surround) with **zero sample-rate conversion**!

- **2 MB Virtual SPU2 RAM**: Allocated 128-byte aligned in XDR RAM. SPE 0 fetches VAG ADPCM blocks (16 bytes = 28 samples) via async MFC DMA double-buffering per active voice (48 voices × 2 × 16 B = 1.5 KB active voice cache — tiny!).
- **Full Hardware Voice Pipeline in SPE SIMD**:
  - **Sony 4-bit VAG ADPCM Decoder**: Exact 5-filter predictor table (`(0,0), (60,0), (115,-52), (98,-55), (122,-60)`), loop start (`flag 0x04`), loop jump (`flag 0x02`), and loop end (`flag 0x01`) handling.
  - **512-Entry Gaussian Pitch Interpolation** (`PITCH` 4.12 fixed-point, `0x1000` = 48 kHz; `0x0800` = 24 kHz as used by SHAR!).
  - **ADSR Envelope Generator** (Attack/Decay/Sustain/Release exponential/linear rates) + Pitch Modulation (`PMON`) + Noise Generator (`NON`).
  - **Dual Hardware Reverb Cores (Core 0 & Core 1)**: Exact PS2 SPU2 Schroeder/all-pass/comb delay network operating inside the reverb work area (`ESA`–`EEA`) of the 2 MB virtual SPU2 RAM — supporting all 10 standard Sony `libsd` reverb presets (`ROOM`, `STUDIO_A/B/C`, `HALL`, `SPACE`, `ECHO`, `DELAY`, `PIPE`) bit-accurately!
  - **Audio Output**: Streams 256-sample (`5.33 ms`) stereo float32 blocks directly into LV2 `audioPort` ring buffer (`config.audioDataStart`) via MFC DMA, waking on `readIndex` progress (identical proven mechanism to `fzgx-ps3/ps3/audio/audio_cell.c`).
- **Expected SPE 0 Load**: ~**6–10% of one SPE** for all 48 voices + dual reverb (even lighter than `fzgx-ps3`'s 10.7% GC DSP because no 32→48 kHz resampler or arbitrary DSP microcode interpretation is required!).

#### Modular IOP SIF RPC HLE Bridge (`libps2_iop`)
Instead of wasting an entire SPE emulating the 36.8 MHz IOP R3000A CPU (as `ps2_netemu` did on SPU0), `libps2cell` implements a **pluggable SIF RPC dispatcher** (`sceSifInitRpc`, `sceSifBindRpc`, `sceSifCallRpc`, `sceSifLoadModule`, `sceSifAllocIopHeap`, `sceSifSetDma`):
- **Built-in Standard Sony IRX Servers**:
  - `SDRDRV` (`0x80000701`) / `LIBSD`: Translates standard `sceSd*` RPC calls directly to SPE 0 SPU2 register writes and SPU2 RAM DMA transfers.
  - `PADMAN` (`0x80000100`/`0x80000101`), `MTAPMAN`, `MCMAN`/`MCSERV`, `CDVDMAN`/`CDVDFSV`: Route natively to PS3 LV2 subsystems.
- **Game-Specific Custom IRX Plugin API**:
  - Games frequently ship custom IOP sound/streaming IRXs (e.g., SHAR's **`RADSOUND.IRX`**, CRI `ADXSIRX`, Miles, FMOD).
  - `libps2_iop_register_rpc(uint32_t sid, ps2_rpc_handler_fn fn)` allows any port to drop in a clean 200-line C HLE handler for its custom IRX (e.g., `IopLoadServer` + `IopVoiceServer` for Radical's `RADSOUND.IRX`) that feeds SPE 0's SPU2 directly — completely eliminating IOP CPU emulation forever!

---

### 3.6 Video: IPU MPEG-2 Hardware Decoder (`libps2_ipu`)

PS2 FMVs (including SHAR's 17 `rmvps212` movies at 640×448) are elementary **MPEG-2 Main Profile @ Main Level** video streams decoded via the EE **Image Processing Unit (IPU)** (`libipu` / `libmpeg` / DMAC ch3 `fromIPU` & ch4 `toIPU`).

- **SPE Time-Shared Worker (Modeled on `ps2_netemu` SPU6 + `fzgx-ps3` `smoothspu`/`jpegspu`)**:
  - Because full-screen FMVs never run 3D SPE MLAA simultaneously, the IPU MPEG-2 decoder executes as jobs on the **SPE 3–5 shared pool** — using **zero extra dedicated SPEs**!
  - Implements MPEG-2 bitstream parsing (`BDEC`, `VDEC`, `FDEC`, `SETIQ`, `SETVQ`, `CSC`), SPE SIMD 8×8 IDCT (`spu_madd` 8-point butterflies), and half-pel motion compensation.
  - **RSX Hardware CSC Optimization**: Instead of performing YCbCr→RGB32 color-space conversion on CPU/SPE (the slow `IPU CSC` command), `libps2_ipu` optionally uploads planar **Y, Cb, Cr** textures (`GCM_TEXTURE_FORMAT_B8`, 1.5 bytes/pixel instead of 4 bytes/pixel!) to RSX-mapped Main Memory and converts YCbCr→RGB + bicubic/bilinear 1080p upscale in a **5-instruction NV40 fragment shader**! (Falls back to SPE CSC when a game inspects raw RGB pixels via `fromIPU`.)

---

### 3.7 Storage, Input, Saves & System Services

| PS2 Subsystem | SCE SDK Surface | `libps2cell` PS3 Implementation (PSL1GHT) |
|---|---|---|
| **Optical / File I/O** (`libps2_cdvd`) | `libcdvd` (`sceCdRead`, `sceCdSearchFile`, `sceCdSync`, `sceCdDiskReady`, `sceOpen`/`sceRead` `cdrom0:` & `host0:`) | Unified Virtual Filesystem mounting either the user's **PS2 ISO9660 image** (`/dev_hdd0/game/<TITLEID>/USRDIR/disc.iso` or `/dev_usb000/`) OR an extracted HDD directory tree. Asynchronous PPU I/O worker thread with **8 MB read-ahead ring cache** eliminates optical seek stalls (20–50× faster than PS2 4× DVD!). |
| **Input & Rumble** (`libps2_pad`) | `libpad`, `libmtap`, `liblgdev` (`scePadPortOpen`, `scePadRead`, `scePadSetActDirect`, `scePadInfoPressMode`, `sceMtapGetConnection`) | Native **DualShock 3** via PSL1GHT `ioPadInit(4)` + **`ioPadSetPressMode(port, 1)`** exposing all **12 pressure-sensitive buttons** (`D-pad, △○×□, L1/R1/L2/R2`) 1:1 with DualShock 2! Maps DualShock 3 small/large motors directly to `scePadSetActDirect`. Maps PS3 controllers 0–3 seamlessly to either 4 Multitap slots or 4 direct ports. |
| **Memory Cards & Saves** (`libps2_mc`) | `libmc` (`sceMcOpen`, `sceMcRead`, `sceMcWrite`, `sceMcGetDir`, `sceMcMkdir`, `sceMcGetInfo`) | Dual backend: (1) **HDD Virtual Memory Card Folder** (`/dev_hdd0/game/<TITLEID>/USRDIR/saves/mc0/`) for instant, zero-friction saves with `BASLUS-*` directory compatibility, plus (2) optional **PS3 XMB `sysSaveData`** export/import so saves appear cleanly in the PS3 Saved Data Utility. |
| **System Config & OS** (`libps2_scf`) | `libscf` (`sceScfGetLanguage`, `sceScfGetAspect`, `sceScfGetTimeZone`, `sceScfGetDateNotation`), `LoadExecPS2` | Queries PSL1GHT `sysUtilGetSystemParamInt` (`SYSUTIL_SYSTEMPARAM_ID_LANG`, `ID_DATE_FORMAT`, `ID_TIMEZONE`) + `videoGetState` (480p/720p/1080p + 4:3/16:9). Hooks `sysUtilRegisterCallback` for clean **PS-button XMB exit** (`SYSUTIL_EXIT_GAME`) without hanging RSX tiled surfaces! |

---

## 4. Clean Repository Layout for Reusability

To ensure **`libps2cell`** can be extracted into a standalone upstream library for any future PS2-to-PS3 port without carrying a single line of SHAR-specific code:

```text
shar-ps3/
├── libps2cell/                    # 100% game-agnostic, reusable PS2-to-PS3 platform library
│   ├── include/
│   │   ├── ps2cell/               # Native Tier 2 + init/config/profiler public API
│   │   │   ├── ps2cell.h          # Master init, mode select (Tier 1 / Tier 2), XMB lifecycle
│   │   │   ├── rsx_fastpath.h     # Tier 2 native mesh/shader/occlusion/surface hooks
│   │   │   ├── spu_jobs.h         # Shared SPE worker queue (MLAA, IPU, custom LZ/skinning)
│   │   │   ├── iop_rpc.h          # Custom IRX HLE RPC registration API
│   │   │   ├── prof.h             # Per-category RSX timestamps, SPE load, UDP telemetry
│   │   │   └── overlay.h          # Built-in SELECT debug/graphics/benchmark overlay
│   │   └── sce/                   # Drop-in open-source Tier 1 PS2 EE SDK headers
│   │       ├── eekernel.h, eetypes.h, libdma.h, libgraph.h, libpkt.h
│   │       ├── libvu0.h, libipu.h, libcdvd.h, libpad.h, libmtap.h
│   │       ├── libmc.h, libscf.h, libsdr.h, sifrpc.h, sifdev.h, sifcmd.h
│   ├── src/
│   │   ├── kernel/                # EE threads, semas, intrs, timers, 64-bit setjmp.S
│   │   ├── mem/                   # 32-bit EE arena, scratchpad, endian helpers
│   │   ├── vu0/                   # VMX128 macro + micro lifter/interpreter
│   │   ├── gfx/                   # RSX backend, rsxcmd.h, vpgen/fpgen, tiled/ZCull/MSAA
│   │   ├── spu/                   # SPE ELF sources compiled with spu-gcc:
│   │   │   ├── spu2_spu.c         # SPE 0: 48-voice SPU2 synth
│   │   │   ├── vif_vu1_spu.c      # SPE 1: DMAC/MFIFO + VIF1 + VU1 executor
│   │   │   ├── gif_gs_spu.c       # SPE 2: GIF + GS FE + culler + CLUT/swizzle
│   │   │   ├── mlaa_spu.c         # SPE 3-5: 4-SPE bitmask+tile MLAA
│   │   │   └── ipu_spu.c          # SPE 3-5: MPEG-2 VLC/IDCT/MC decoder
│   │   ├── iop/                   # SIF RPC dispatcher + standard IRX HLE servers
│   │   ├── cdvd/                  # ISO9660 + HDD VFS + async read-ahead
│   │   ├── pad/                   # DS3 pressure-sensitive + rumble + multitap
│   │   └── mc/                    # Virtual MC + PS3 XMB save bridge
│   ├── tools/
│   │   └── vu1lift/               # Offline PS2 VU1 microcode → SPE C intrinsics AOT lifter
│   └── tests/                     # Deterministic host/QEMU software-RSX, VU1, GS, SPU2 tests
├── src/                           # SHAR-specific PS3 integration (ps3main, RADSOUND HLE, PDDI-RSX)
├── tools/                         # SHAR ISO inspector, optional PC asset pack converter, abicheck
├── docker/                        # Pinned ps3dev (GCC 13.2 + PSL1GHT) & host-QEMU Dockerfiles
├── upstream/                      # Upstreamable patches for PSL1GHT, ps3toolchain, ps3dev
└── docs/                          # Architectural documentation suite
```
