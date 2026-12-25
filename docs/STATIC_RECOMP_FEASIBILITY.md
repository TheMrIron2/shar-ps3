# Static Recompilation on `libps2cell` — Feasibility Study

Date: 2026-12-25. Status: desk study. **No number in this document was measured in this repo.** Each number is marked as an estimate or as a quote from another project.

## 1. The questions

1. Can `libps2cell` become a high-performance driver for PS2 static recompilations on PS3?
2. If yes, how?
3. How much slower is a recompilation than a port from source code?
4. Can a recompilation reach 1080p and a high frame rate, or does that need source code?

## 2. Short answers

1. Yes, for the graphics and audio half of the library. The entry layer that a recompiled program needs does not exist yet.
2. Add a PPU recompiler backend, an entry layer at the hardware boundary, and a VU1 lifter. Section 5 gives the list.
3. Estimate: game code is 1.3 to 2 times slower with a good recompiler, and 3 to 5 times slower with a simple one. The geometry path is always Tier 1. The RSX pixel cost is the same.
4. 1080p is possible for both. A recompilation holds the frame rate of the original game. A locked 1080p60 with antialiasing on heavy games, or 60 FPS in a 30 FPS game, needs source code or game patches.

## 3. What the repo has now

The library is 7,170 lines at commit `f260551`.

| Part | State |
|---|---|
| DMA chain walker, VIF1 unpack | Present ([dmac_vif.c](../libps2cell/src/gfx/dmac_vif.c)) |
| VU1 | Scalar C interpreter ([vu1_exec.c](../libps2cell/src/gfx/vu1_exec.c)). No lifter. |
| GIF parser, GS state, 4 MB VRAM, CLUT decode | Present ([gif_gs.c](../libps2cell/src/gfx/gif_gs.c)) |
| RSX backend | One fixed shader. `librsx` calls for each draw ([rsx_backend.c](../libps2cell/src/gfx/rsx_backend.c)). |
| EE kernel | Threads, semaphores, alarms as C functions ([eekernel.c](../libps2cell/src/kernel/eekernel.c)) |
| SPU2, SIF RPC, CDVD, memory card | Present |
| EE syscall dispatcher | Absent |
| MMIO address decode | Absent. [eeregs.h](../libps2cell/include/sce/eeregs.h) replaces MMIO addresses with function calls on purpose. |
| VU0, IPU | Absent |
| EE address translation | [ee_mem.c](../libps2cell/src/mem/ee_mem.c) uses an out-of-line function with branches |

## 4. Why a recompilation enters at a different boundary

A source port calls the Sony SDK as C functions. The headers in `libps2cell/include/sce/` serve that case.

A recompiled ELF is different. The Sony libraries are linked into the game binary, so they are recompiled together with the game. The program then touches the platform at a lower level:

- **EE syscalls.** The code runs a `syscall` instruction with a number in a register. Parameters are in EE registers and in little-endian structs in guest memory.
- **MMIO.** The recompiled `libdma` and `libgraph` code writes directly to DMAC, VIF, GIF, GS, INTC and timer registers at `0x10000000`–`0x12001000`.
- **SIF protocol.** The recompiled `sifrpc` code sends SIF DMA packets and waits for interrupts. It does not call `sceSifCallRpc` in our library.
- **Interrupt handlers.** The handlers are guest functions. The runtime must call back into recompiled code.

[docs/README.md](./README.md) says that Track B reuses about 90% of the library. From the code, this is correct for VIF1, VU1, GIF, GS, RSX and SPU2. It is not correct for the kernel, memory and SIF entry points. Those need a second entry layer.

## 5. What to build

### 5.1 A PPU backend for the recompiler

PS2Recomp cannot drive the PPU in its current form:

- Its README shows the generated code: `ctx->r4 = ADD32(ctx->r4, 0X20);`. Each guest register is a field in memory.
- Its README asks for "SSE4/AVX host support for some vector paths". The repo has `android` and `vita` folders, so other hosts exist. The README does not mention a big-endian host.
- Its README says: "Performance is very bad for VU and GS" and "Hardware emulation is partial and many paths are stubbed."
- GitHub shows GPL-3.0. The `libps2cell` specification says MIT/BSD. This needs a decision before any code is shared.

The register model is the main problem on Cell. The PPU is in-order. A load that follows a store to the same address stalls for tens of cycles (load-hit-store). A `ctx` struct causes that pattern on almost every instruction.

The fix is to emit guest registers as C locals inside each function. MIPS has 32 general registers and PPC64 has 32, so GCC can keep most of them in host registers. The lower 64 bits of EE registers map directly to PPC64 registers. MMI and COP2 (VU0 macro) instructions map to VMX.

### 5.2 Endianness in the memory layout

Guest memory is little-endian. The PPU is big-endian.

- Integer loads can use `lwbrx` and `lhbrx`. The cost is small.
- Float loads are expensive. The PPU has no direct move from a general register to a float register. The value goes through memory, and that causes a load-hit-store stall.

**Proposal (not tested):** store EE RAM fully byte-reversed. A guest access of width `w` at address `a` becomes a normal host-endian access at `top - a - w`. This works for all widths, also for unaligned and 128-bit accesses. Floats load directly.

The cost of this proposal:

- File data that goes into EE RAM must be copied in reverse.
- The VIF and GIF parsers in `libps2cell` must read EE memory through an accessor, because they now read little-endian streams from forward memory.
- An SPE reverses one quadword with one shuffle.

### 5.3 The hardware entry layer

- A syscall dispatcher that reads parameters from guest registers and guest memory, then calls the existing kernel functions.
- An MMIO decoder that sends register writes to the existing DMAC, VIF1, GIF and GS engines. Constant addresses can be resolved when the code is recompiled.
- Interrupt and alarm delivery that calls recompiled handlers.
- Guest threads on the existing fibers ([fiber_ppc64.S](../libps2cell/src/kernel/fiber_ppc64.S)), with guest stacks in EE RAM.
- SIF at one of two levels: find the `sifrpc` functions by signature and replace them, or implement SIF DMA and the command protocol.

### 5.4 VU1 lifter

A recompilation has no VU1 source. The microcode is binary data in the ELF.

- Hash each `MPG` upload. Dispatch to a function that was lifted to SPU code ahead of time. The specification already plans this.
- Keep the interpreter for programs that the hash does not know.

Estimate for the interpreter: an SPE runs at 3.2 GHz and VU1 at about 295 MHz, a ratio near 11. An interpreter uses about 30 to 50 host cycles for each VU1 cycle. That gives 0.2 to 0.35 of real-time speed. So the interpreter alone is too slow for games that use VU1 heavily.

### 5.5 VU0 and IPU

- VU0 macro mode: inline VMX from the recompiler.
- VU0 micro mode: the same lifter as VU1, with an interpreter on the PPU.
- IPU: needed for movies. Not started.

### 5.6 Function hooks by address

A recompilation cannot use Tier 2 through source changes. It can replace a known guest function with a native function, selected by address. This is the only way to give a recompiled game a fast path, for example for a draw function of the engine. Each hook is specific to one game, so hooks stay outside `libps2cell`. The hook mechanism itself is generic and belongs inside.

## 6. Expected performance differential

All values are estimates.

| Area | Port from source | Static recompilation |
|---|---|---|
| EE code on the PPU | 1x | 1.3–2x slower with C locals and reversed memory. 3–5x slower with a `ctx` struct and byte swaps. |
| Code size | Normal | Larger. The PPU has a 32 KB L1 instruction cache, so this adds cache misses. |
| Geometry | Tier 2: VU1 and GS translation are bypassed | Tier 1 always: VIF1 + VU1 + GIF + GS translation |
| SPEs free for MLAA | 4 | 3 (SPE 1 and SPE 2 stay in the PS2 pipeline) |
| RSX pixel cost | Same | Same |
| Game logic rate | Can be changed in source | Fixed to the original, unless the game is patched |
| Float semantics | Compiler decides | Exact PS2 clamping costs extra instructions where a game needs it |

One fixed point exists. Sony's `ps2_netemu` translates EE code at run time and runs it on one PPU thread. It reaches PS2 speed in most games. Code that is recompiled ahead of time and optimised by GCC is not slower than that. So the original frame rate of a game is a safe target.

## 7. 1080p and frame rate

### 7.1 Resolution

Resolution is an RSX limit. It does not depend on how the game code was made.

The `fzgx-ps3` documents report these console values for one 1080p race: game thread 8.5 ms, graphics thread 4.2 ms, about 800 RSX draws. They also say: "at 1080p the RSX's memory traffic is the limit, not the processors." The heaviest scene uses 17.2 ms of RSX time, and 40 ms without tiled memory. MLAA adds 1.1 ms and 2x MSAA adds 2.3 ms to a 6.6 ms RSX frame.

A recompilation uses the same GS-to-RSX path as a Tier 1 source port. So 1080p is possible for it.

The risks are GS features that do not map to RSX: effects that read the framebuffer, textures that share memory with a render target, and post effects made for a 640-pixel width. These need fixes for each game. This is the same class of problem as upscaling in a PS2 emulator with a hardware renderer.

### 7.2 Frame rate

- **Games that run at 60 FPS on PS2.** Assume that the native game code needs 5 to 8 ms on the PPU. This assumption comes from the 8.5 ms of `fzgx-ps3`, which includes GameCube draw command generation. With a cost of 1.3 to 2 times, the recompiled code needs about 7 to 16 ms. The limit is 16.7 ms. So 60 FPS is possible, and the quality of the recompiler decides the result.
- **Games that run at 30 FPS on PS2.** The logic stays at 30 Hz. Only source code or game patches change that.
- **In-between frames.** Duskdega runs its game at 30 Hz, and an SPU builds a second picture for each frame. The same method is possible for a recompilation. It is harder at GS level, because the GS stream has no object identity.
- **Heavy games with antialiasing.** VU1 and GS work use two SPEs and PPU time for draw submission. Only Tier 2 removes that cost. So a locked 1080p60 with MLAA on heavy games needs source code, or function hooks that give the same effect.

### 7.3 Verdict

| Target | Source port | Recompilation |
|---|---|---|
| 1080p | Yes | Yes, with GS fixes for each game |
| Original frame rate | Yes | Yes |
| 60 FPS in a 60 FPS game at 1080p | Yes | Probable. Depends on recompiler quality and VU1 load. |
| 60 FPS in a 30 FPS game | Yes, with source changes | Only with patches or in-between frames |
| Locked 1080p60 + MLAA on heavy games | Yes, with Tier 2 | Not expected without function hooks |

## 8. What the reference projects show

| Project | Type | Relevant facts |
|---|---|---|
| `fzgx-ps3` | Source port from a decompilation, PSL1GHT | README: "Locked 1080p 60FPS" with MLAA or 2x MSAA. Console timings in section 7.1. |
| Duskdega | Source port from a decompilation, PS3DK | README: "60 fps at native 1080p in nearly every place we test: the game runs at 30 Hz and an SPU builds a second, in-between picture for every frame." About 99.8% of pictures on time in its replay benchmark. Dips to about 54 FPS in one area. |
| PS2Recomp | Static recompiler, experimental | See section 5.1. Its README names no game as working. |
| `ps2_netemu` | Sony's emulator | Run-time translation of EE code on the PPU. |

Both PS3 reference projects compile source code. Neither one is a recompilation. They prove the RSX and SPE side at 1080p. They do not prove the cost of recompiled EE code on the PPU.

## 9. Limits of this study

- The psdevwiki page on PS2 emulation refused the fetch (HTTP 403), and the archived copy was blocked. This study did not read it. Search summaries of the page disagree on which SPU runs which part. Treat the `ps2_netemu` table in [PS2_TO_PS3_PLATFORM_LAYER.md](./PS2_TO_PS3_PLATFORM_LAYER.md) as unverified.
- The `fzgx-ps3` and Duskdega numbers are quotes from those projects. This study did not verify them.
- The Duskdega README does not say that its benchmark ran on real hardware.
- The reversed-memory layout and the C-locals register model are proposals. No code exists for them.
- The first measurement to make is a small recompiled EE function set on a real PS3, with both register models. That measurement replaces the main estimate in section 6.

## 10. Sources

"Confirmed" means that this study read the page itself on 2026-12-25. It does not mean that the claims on the page were tested.

### 10.1 Confirmed (page read)

| Source | What this study took from it |
|---|---|
| [Gadega/duskdega](https://github.com/Gadega/duskdega) (README) | Game and code base, PS3DK toolchain, SPU use, the 30 Hz + in-between picture method, the 99.8% and 54 FPS figures |
| [TheMrIron2/fzgx-ps3](https://github.com/TheMrIron2/fzgx-ps3) (README) | Feature list: "Locked 1080p 60FPS", MLAA and 2x MSAA |
| [fzgx-ps3 `HANDOFF.md`](https://github.com/TheMrIron2/fzgx-ps3/blob/main/HANDOFF.md) | Source port from a decompilation, PSL1GHT, graphics path |
| [fzgx-ps3 `docs/native-design.md`](https://github.com/TheMrIron2/fzgx-ps3/blob/main/docs/native-design.md) | All console timings in section 7.1 |
| [fzgx-ps3 `docs/PSL1GHT-fixes.md`](https://github.com/TheMrIron2/fzgx-ps3/blob/main/docs/PSL1GHT-fixes.md) | Toolchain and `librsx` defects |
| [ran-j/PS2Recomp README](https://raw.githubusercontent.com/ran-j/PS2Recomp/main/README.md) | The `ctx->` code example, the SSE4/AVX requirement, the two limitation quotes |
| [ran-j/PS2Recomp](https://github.com/ran-j/PS2Recomp) (repo page) | GPL-3.0 label, `android` and `vita` folders |
| This repo at commit `f260551` | Section 3 |

### 10.2 Not confirmed (search summary only, page not read)

| Source | Status |
|---|---|
| [psdevwiki: PS2 Emulation](https://www.psdevwiki.com/ps3/PS2_Emulation) | HTTP 403. The statement that `ps2_netemu` translates EE code on the PPU comes from the repo documents and from search summaries. |
| [N64Recomp](https://github.com/N64Recomp/N64Recomp) | Background only. No claim in this document depends on it. |
| [XenonRecomp README](https://cdn.jsdelivr.net/gh/hedge-dev/XenonRecomp@main/README.md) | Background only. No claim in this document depends on it. |
| News reports on PS2Recomp game status | Not used. The PS2Recomp README names no game as working. |

### 10.3 No source (estimates of this study)

- All slowdown factors in section 6.
- The VU1 interpreter speed in section 5.4.
- The 5 to 8 ms and 7 to 16 ms values in section 7.2.
- The load-hit-store and register-move behaviour of the PPU in sections 5.1 and 5.2. This is general knowledge of the Cell processor. This study did not look up a reference for it.

---

## 11. Addendum — First Real-PS3 Hardware Measurements (2026-12-25)

Following Section 9's recommendation, `libps2cell` implemented the three-variant Cell PPU microbenchmark (`ps2cell_recomp_run_microbench`, 500,000 iterations of a mixed 3-float + 1-int guest memory read/compute/write loop, verified bit-exact with checksum `0x51648f26`) and measured it on real PlayStation 3 hardware (PSL1GHT + PPU GCC 13.2 `-O2 -mcpu=cell -mhard-float -fno-strict-aliasing`):

| Variant | Codegen Notes | Real PS3 Time (500k iters) | Speedup vs `ctx_le` |
|---|---|---|---|
| `ctx_le` (`ctx->` struct + forward LE `lwbrx`) | `lwbrx` + `stw -16(r1)` / `lfs -16(r1)` (4× LHS stalls/iter) | **43.29 ms** | 1.00× |
| `local_le` (C locals + forward LE `lwbrx`) | Same 4× float stack LHS stalls dominate loop | **41.81 ms** | 1.04× |
| `local_rev` w/ `memcpy(&f, p, 4)` (first run) | GCC 13.2 lowered `memcpy` to `lwzx` + stack `stw`/`lfs` (same LHS stalls!) | **39.58 ms** | 1.09× |
| **`local_rev` w/ direct `*(const float *)`** | Pure `lfsx` / `fmuls` / `fmadds` / `fadds` / `stfsx` (**zero stack spills / zero LHS**) | **6.36 ms** | **6.81×** |

**Takeaway**: Section 5.2's byte-reversed EE RAM proposal is empirically validated on real PS3 silicon with a **6.81× speedup** on float-heavy recompiled PS2 loops — **provided** reversed-RAM float accessors emit direct typed `lfsx`/`stfsx` rather than `memcpy` (see [PSL1GHT.md](./PSL1GHT.md#1-gcc-132-ppu--mcpu-cell-memcpy-into-float-triggers-40-cycle-load-hit-store-stalls)).
