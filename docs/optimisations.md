# Low-Level Cell & RSX Optimisations in `libps2cell` and `ps2recomp_cell`

This document is an engineering deep dive into every low-level optimisation performed so far to make statically recompiled PlayStation 2 games run fast on **real PlayStation 3 hardware** (Cell Broadband Engine + RSX Reality Synthesizer under open-source **PSL1GHT** + **GCC 13.2 PPU / GCC 9.5 SPU**).

Every optimisation here lives inside the reusable, game-agnostic platform layer (`libps2cell/` and `tools/ps2recomp_cell/`), is verified under big-endian PPC64 QEMU regression tests, and is driven by real-PS3 profiling data (`ps2cell.log`) and `ppu-objdump`/`spu-objdump` assembly inspection.

---

## 0. Hardware Mental Model: Why Naive Code Crawls on Cell

Understanding *why* these optimisations matter starts with the exact microarchitectural constraints of the PS3:

| Unit | Hardware Reality | Consequence for Porting / Recompilation |
|---|---|---|
| **Cell PPE (PPU)** | 3.2 GHz **2-way in-order** PowerPC64 with 2 hardware SMT threads (SMT0/SMT1), **32 KB L1I**, **32 KB write-through L1D**, **8-entry store queue**, 512 KB L2. | Zero out-of-order hiding. Branch mispredicts cost ~23 cycles; dependent integer/float stalls halt the pipe immediately. Every store goes through L1D to the 8-entry write-through queue, so bursty spills stall the whole core. |
| **Load-Hit-Store (LHS)** | Forwarding a recently stored value from the write-through store queue back into a load (especially across GPR ↔ FPR/VMX via stack) costs **~40 cycles** per hit. | Because PPE has **no direct GPR↔FPR move instruction**, any `lwbrx`→`stw`→`lfs`, `(float)(int32_t)` via `std`→`lfd`, `vec_splat` via stack, or `ctx->r[]` call-boundary spill/reload burns 40+ cycles *every time*. |
| **Cell SPEs (6 user)** | 3.2 GHz dual-issue in-order 128-bit SIMD cores with **128 × 128-bit registers**, **256 KB private Local Store**, hardware **RTZ** float rounding, single-cycle `shufb`/`selb`, and async **MFC DMA** over the 204.8 GB/s EIB. | Ideal for VU1 microcode (PS2 VU1 has 32×128-bit VF + 16×16-bit VI + 32 KB total mem—fits completely inside one SPE with 96+ registers to spare!), VIF1 unpacking, GIF/XGKICK packing, and 48-voice SPU2 mixing. |
| **RSX (NV40)** | 249 MB GDDR3 VRAM (tiled targets + Z32 compression + ZCull) + 64 MB RSX-mapped XDR Main Memory pool. | Real PS3 RSX requires 64-line RT height alignment, `>= 64` B linear texture and inactive MRT pitches, and coalesces multiple queued flips into a single VBlank callback. |

---

## Measured Real-PS3 Progression

All timings below are from real PS3 console runs of the clean-room static recompilation of *The Simpsons: Hit & Run* (`SLUS_206.24`) at **1920×1080**:

| Milestone / Commit | Key Bottleneck Crushed | Real-PS3 Result |
|---|---|---|
| `8ac8233` (`recomp_bench`) | Byte-reversed EE RAM + direct aligned float loads (`REV_MEM=1`) | **6.81×** inner-loop speedup (`41.81 ms` → `6.36 ms`) |
| `353024d` → `c65956c` | Lock-free T0 seqlock, C-local regs, 512×4 texture cache | 52× fewer LV2 mutex locks; eliminated `10.6 ms/f` texture cache thrashing; `.text` −5.0 MB |
| `54efac5` → `5b85445` | IPU MPEG-2 bit-cache/LUT/IDCT + skipped 42 ms FMV self-blit | FMVs jumped from choppy/stalling to smooth **29–30 FPS** |
| `5b85445` | Inline `vspltw` workaround for GCC 13.2 `vec_splat` double-LHS | Living room VU1: **`272.6 ms` → `28.7 ms`** (**9.5×**), hitting **10.3 FPS** |
| `bbd0c91` | Outlined VU1 clipper/skinning `entry_pc` re-entry + VMX byte-rev | Outdoors VU1: **`256.6 ms` → `41.6 ms`** (**6.2×**); Living room **15.0 FPS**; slow UNPACKs `15,180 → 0` |
| `a3d7901` | Cache-line `ps2_cpu_t`, `ps2_ram_*`, COP1 `fp_c`, VMX `vec_ctf` XGKICK | `.text` `31.97 MB → 25.78 MB` (**−19.4%**) |
| `bb23678` → `26a528c` | Full VIF1 + SPU-AOT VU1 + SPU-SIMD XGKICK offloaded to **SPE 1** | Entire PS2 geometry pipeline moved off PPE into 185–193 KB Local Store |
| `578e3fd` → `cfefb00` | `RSX_LABEL_FLIP` VBlank resync + Phase A ABI + Phase B zero-copy + **PPE SMT1** RSX worker | `flip` `15–25 ms → <0.1 ms`; zero-repack verts; lazy linear-hash `TRXDIR`; concurrent SMT0+SMT1+SPE 1 |
| `9989e6d` → `ae2f903` | Full CFG backward liveness + fast `JALR` register ABI + SMT1 `HMT_LOW` | Cut `ctx->r[]` LHS traffic **−63.6%**; `.text` down to **24.53 MB** |
| `9da9ef2` | 9-insn leaf `slow` SPR accessors, native `memcpy`/`memset`, 9,847 fused unaligned pairs, VMX128 VU0 `CALLMS` | Level 1 (~510–570 draws): **`cpu` `51.5 ms → 31.4 ms` (−20 ms/f)**, **FPS `15.8 → 21.9` (+37%)**; `.text` **22.56 MB** |
| `476f7c2` | Re-entrant 4-deep static ISR pool, waiter-guarded `EI()` yields, direct-from-SPR MFIFO, backward SPU `mac_flags` liveness (−89%), batched 16B SPU UNPACK & branchless XGKICK | **Measured on real PS3**: Menu **59.9 FPS**, Living Room **23.0 FPS**, Level 1 Outdoors **22.1–31.4 FPS** (SPE 1 UNPACK `5.2 → 3.4 ms`, −35%; heavy 850-draw scene `15.6–18.0 FPS`, `u=5.0 ms` vs `10.3 ms`) |
| `04b5380` | EABI64 `JALR` flush narrowing (13,219 fns), 9 fast-ABI BIOS syscall stubs, `LQ`/`SQ` `r_hi` localization, 1-pass zero-reverse `REV_MEM` PATH3 + 8 MB / 1024-slot lazy ring | **Measured on real PS3**: Living Room **25.0–25.9 FPS** (+10%, `cpy` `4.2 → 0.5 ms` **8.4×**, `dmac` `17.5 → 14.1 ms`); Level 1 **22.9–23.8 FPS** (`cpy` `1.6 → 0.3 ms` **5.3×**, `0x0035ac18` **3× faster**, `GetThreadId` gone from Top 15, `sys` `300–530/f → 0–4/f`); `.text` **20.76 MB** |
| *latest* | Zero-copy read-only `known_pixel_hashes` PATH3 fast path, lock-free CAS + `SLOW_BIT` EE semaphores, closed `.rodata` switch-table liveness (13,336 fns), O(1) FP hash table + inline RSX `0x1738`/texture/state FIFO | Built & QEMU-verified (`fn_00335860`/`fn_00335278` call spills cut **~75%**, **0** FPR spills across `fn_003742f0`; PS3 `.text` **20.67 MB**, −35.4% total); awaiting real-PS3 measurement |

---

## 1. Memory Architecture & Endianness (The 6.81× Reversed-RAM Trick)

### 1.1 Fully Byte-Reversed 32 MB EE RAM (`PS2CELL_RECOMP_REV_MEM=1`)
PS2's Emotion Engine is **little-endian**; PS3's Cell PPU is **big-endian**. In a naive recompiler, every 32-bit float load from guest RAM must byte-swap through an integer GPR because PowerPC has `lwbrx` (load word byte-reversed) but **no byte-reversing float load (`lfsbrx`)**:

```asm
# Naive little-endian EE RAM float load on Cell PPU (~44+ cycles):
lwbrx  r7, r4, r7       # byte-swap into GPR
stw    r7, -16(r1)      # spill to stack
lfs    f10, -16(r1)     # 40-CYCLE LOAD-HIT-STORE STALL!
```

Instead, `libps2cell` stores the entire 32 MB EE RAM **completely reversed byte-for-byte** (`mem` points to `ee_ram_base + 32 MB`). An aligned little-endian access of width $W \in \{1,2,4,8\}$ at guest address $a$ is simply a **native big-endian access** at `mem - a - W` (`recomp.h`). Every `LWC1`/`SWC1` becomes a single 1-instruction `lfsx`/`stfsx` with zero byte-swapping and zero stack spills.

### 1.2 Defeating GCC 13.2's `memcpy(&f, ptr, 4)` LHS Trap
Even with reversed RAM, writing strict-aliasing-safe `float v; memcpy(&v, mem - a - 4, 4);` caused `ppu-gcc 13.2 -O2 -mcpu=cell -fno-strict-aliasing` to lower the 4-byte `memcpy` into `lwzx` + stack `stw` + `lfs` — re-introducing the exact 40-cycle LHS stall (`39.58 ms` vs `41.81 ms` in `recomp_bench`). Switching `ps2_rev_rdf32`/`ps2_rev_wrf32` to direct typed `*(const float *)(mem - a - 4)` under `-fno-strict-aliasing` emits raw `lfsx`/`stfsx` and dropped `recomp_bench` from **`41.81 ms` → `6.36 ms` (6.81× faster)** on real PS3 (documented in [PSL1GHT.md §1](./PSL1GHT.md#1-gcc-132-ppu--mcpucell-memcpy-into-float-triggers-40-cycle-load-hit-store-stalls)).

### 1.3 Single-Mask Mirror Checks & Branchless `ps2_ram_*`
- PS2 maps 32 MB main RAM at `0x00000000` (cached), `0x20000000` (uncached), and `0x30000000` (UCAB, used heavily for VIF1/GS packet construction).
- `ps2_ee_rd*`/`ps2_ee_wr*` fold cached + uncached into a single bitmask test `((a & 0xDE000000u) == 0u)` and also inline `0x30xxxxxx` UCAB writes (`9989e6d`, `3f98ef6`), keeping DMA packet builders completely off the slow path.
- In `ps2recomp.py`, static address-origin analysis identifies memory ops derived from `$sp`, `$gp`, or RAM-range `lui` constants (**40.3% of all guest loads/stores**) and emits branchless `ps2_ram_*` with zero bounds/mirror check (`a3d7901`, `578e3fd`).
- For small leaf functions (`<= 640 B`, **1,725 functions**), the recompiler hoists a single pointer-range check at function entry to dispatch an unchecked `ps2_ram_*` fast clone vs a checked fallback (`578e3fd`, `9989e6d`).

### 1.4 9-Instruction Zero-Stack-Frame Slow Accessors & `.text.unlikely`
- Slow-path declarations (`ps2_ee_*_slow` for 16 KB Scratchpad `0x70000000` and hardware MMIO `0x10000000..0x12FFFFFF`) are annotated `__attribute__((cold))` in recompiled callers so GCC moves all slow call stubs out of hot basic blocks into `.text.unlikely`, preserving Cell's 32 KB L1 I-cache (`578e3fd`).
- Inside `recomp_runtime.c`, all 12 `ps2_ee_*_slow` definitions are compiled at full `-O3` as **9-instruction zero-stack-frame Cell PPU leaves** accessing `g_ps2cell_scratchpad` directly via PowerPC's native 64-bit byte-reversed `stdbrx`/`ldbrx` + `blr` (`9da9ef2`). Previously, Scratchpad packet building (`0x0037c9b8`) took **13.4%** of total CPU samples due to nested function frames and write-through telemetry counter LHS stalls; this dropped it to **2.7%** (**~6× faster**).

### 1.5 VMX128 Arbitrary-Alignment Reversed-RAM Bulk Copy
Bulk host↔EE transfers (`ps2cell_recomp_mem_read`/`write`, used by CDVD, SIF DMA, and DMAC) process 64 bytes per iteration with AltiVec `vec_perm` byte-reversal (`bbd0c91`), extended to arbitrary unaligned head/tail offsets (`03c74d9`) to eliminate scalar fallbacks on 8-byte TTE DMAC payloads.

---

## 2. Static Recompiler (`ps2recomp.py`) & Cell PPU Register / Cache Discipline

Early builds showed identical FPS at 1080p and 448p (`11.6` vs `11.7 FPS`, `flip=0.3 ms`), proving execution was 100% PPE CPU-bound. Every pass since has systematically eliminated Cell PPU's two deadliest enemies: **L1D write-through LHS traffic** and **32 KB L1I thrashing**.

### 2.1 Cache-Line-Packed `ps2_cpu_t` & C-Local Register Model
- Inside every recompiled function, live MIPS GPRs and FPRs live in **C local variables** mapped directly to Cell PPU's 32 GPRs and 32 FPRs (`353024d`).
- `ps2_cpu_t` (`recomp.h`) is 128-byte aligned and packed to Cell's 128-byte L1D cache lines (`a3d7901`):
  - **Lines 0–1 (0..255 B)**: `r[32]` (low 64-bit MIPS GPRs)
  - **Line 2 (256..383 B)**: `f[32]` (COP1 single-precision FPRs)
  - **Line 3 (384..511 B)**: `hi`, `lo`, `f_acc`, `fcr31`, `sa`, `pc`, `cop0_status`
  - **Lines 4–5 (512..767 B)**: cold `r_hi[32]` (128-bit MMI upper halves)
  - **Lines 6+**: cold COP2 VU0 macro state
  - **Dedicated 128 B line**: `prof_pc` (prevents statistical sampler reads from causing false sharing with hot regs).

### 2.2 Full CFG Backward Liveness + Direct PPC64 Register-Passing ABI
- **Direct `JAL` Fast ABI** (`578e3fd`, `ae2f903`): Rather than writing `$a0..$a3`, `$sp`, `$f12..$f15` into `ctx->r[]` (spilling to the 8-entry write-through store queue and immediately stalling 40 cycles on callee load), direct calls pass `(ctx, mem, a0..a3, sp, f12..f15)` in **PPC64 hardware registers `r3..r9` and `f1..f4`** and return `$v0`/`$f0` in `r3`/`f1`.
- **Fast Indirect `JALR` Dispatch (`ps2_recomp_fast_fn_t`)** (`ae2f903`): C++ virtual calls (~14,343 sites) previously spilled every argument through `ctx->r[]`. Upgrading `g_ps2_recomp_table[]` to `ps2_recomp_fast_fn_t(ctx, mem, a0, a1, a2, a3, sp) -> v0` passes 5 hot GPRs and the return value purely in PPC64 registers (with 64-slot trampolines preserving compatibility for legacy C hooks).
- **Intraprocedural CFG Backward Liveness + Interprocedural Summaries** (`a3d7901`, `ae2f903`): Full basic-block CFG analysis (`build_fn_cfg` + `solve_cfg_liveness`) combined with sound interprocedural `may_read`/`may_write` fixed-point summaries:
  - Eliminates bogus entry loads of dead temporaries (`r1`, `r3`, `r8..r11`).
  - Restricts post-call reloads strictly to registers actually live after the call.
  - Never flushes dead caller-saved scratch/arg registers on function exit.
  - Combined with `ae2f903`, this cut `ctx->r[]` LHS memory traffic by **~63.6%**.

### 2.3 Callee-Saved Preservation, Dead Stack Elision & 64-Bit `sq`/`lq` Lowering
- `analyze_preserved_regs()` strips trailing NOPs and recognizes 64-bit `DADDI`/`DADDIU` prologues/epilogues, proving callee-saved register preservation across **15,865 / 17,523 functions** (**44,197 preserved regs**, `9989e6d`).
- Separating `JALR` (C++ virtual calls) from unknown indirect jumps (`FLUSH_JALR`/`RELOAD_JALR`) keeps MIPS `$s0–$s7`, `$gp`, `$sp`, `$fp`, and `$f20–$f31` resident in PPU registers across virtual calls (`9989e6d`).
- Exact `funcs_needing_ra` detection finds only **3 / 17,523 functions** that inspect `$ra` non-trivially, skipping dead `r31` stores on calls and eliding **11,924 private callee-saved EE stack save/restore pairs** (`ae2f903`).
- On PS2, GCC saves 128-bit `$s0–$s7` registers to the stack with `sq`/`lq` even when only the lower 64 bits are ever touched. Lowering **38,957** such stack spills to 64-bit ops keeps cold `ctx->r_hi[]` completely out of L1D (`578e3fd`).

### 2.4 COP1 Register Localization, Unaligned Pair Fusion & Native `memcpy`/`memset`
- **COP1 `f_acc` & `fcr31` (`fp_c`)** (`a3d7901`): Keeping the R5900 multiply-accumulate float accumulator and FP compare condition bit in C locals eliminates 40-cycle LHS stalls on every float branch (`bc1t`/`bc1f`) and `MULA.S`/`MADDA.S` dot product.
- **Unaligned Load/Store Pair Fusion** (`9da9ef2`): MIPS compilers emit adjacent `LDL+LDR`, `SDL+SDR`, `LWL+LWR`, and `SWL+SWR` pairs for unaligned structs and matrices. Fusing **9,847 pairs** into single `ps2_{ee,ram}_{rd,wr}{64,32}_u` helpers eliminates read-modify-write masking and LHS stalls on 4-byte-aligned matrix copies.
- **Register-Shift `QFSRV`** (`9da9ef2`): Replaced a 32-byte stack bounce `_cat[32]` in R5900's funnel shift (`QFSRV`) with pure 64-bit register shifts (`ps2_qfsrv`).
- **Auto-Detected PS2 Newlib `memcpy`/`memset` & EE BIOS Syscall Stubs** (`9da9ef2` + latest):
  - Standard PS2 SDK `memcpy`/`memset` routines are signature-detected automatically in `ps2recomp.py` and routed via fast-ABI to native `ps2cell_hle_memcpy`/`memset` — which execute a **single zero-swap `memmove`/`memset` on reversed EE RAM** (`(mem - dst - len)` ← `(mem - src - len)`!), dropping `memcpy` from **3.8–6.0%** of total CPU down to **<0.5%**.
  - Standard 3–4-instruction Sony PS2 EE BIOS syscall stubs (`addiu $v1, $zero, IMM; syscall; jr $ra; nop`) for `GetThreadId` (`0x2F`), `SignalSema` (`0x42`), `iSignalSema` (`0x43`), `WaitSema` (`0x44`), `PollSema`/`iPollSema` (`0x45`/`0x46`), `FlushCache` (`0x64`), and `GsGetIMR`/`GsPutIMR` (`0x70`/`0x71`) are auto-detected and routed via fast-ABI directly to zero-spill native helpers (`GetThreadId()` compiles to 2 instructions; uncontended `WaitSema` takes a single `PollSema` with zero `mftb`/heartbeat/`ctx->` traffic, cutting generic syscall dispatch from `202/f` → `2/f` and preventing callers from being poisoned by conservative `ALL_R_MASK` syscall summaries).
- **Strict MIPS EABI64 `JALR` Flush Narrowing, Closed Switch-Table Liveness & `LQ`/`SQ` `r_hi` Localization**:
  - Narrowed `JALR_READ_{R,F,M}_MASK` strictly to true MIPS EABI64 indirect-call arguments (`r4..r11, gp, sp, ra`, `f12..f19`, `0` for `f_acc`/`fcr31`), cutting virtual-call flushes on hot functions like `0x0035ac18` from **20 stores → 6 stores** (fitting inside Cell's 8-entry write-through store queue!) and expanding interprocedurally narrowed functions from `8,283` → **`13,219 / 17,523` (+59.6%)**.
  - Verified closed in-function `.rodata` `switch (_tgt)` jump tables (`LUI` + `LW rs` within 12 instructions + local `.rodata` case labels, matching 155/155 switch sites while preserving full conservative handling for all 4 indirect tail-call `JR` sites) no longer set `has_unknown = True` or emit a poisoning `tail` CFG edge on their fallback `default:` — un-poisoning another **117 functions** (`13,336` narrowed, `12,087` elided stack saves) and cutting register spills inside `#2`/`#3` Level 1 hotspots (`fn_00335860_f`, `fn_00335278_f`) from **17–23 flushes + 12 reloads → 6 flushes + 3 reloads with zero FPR spills**.
  - Localized `ctx->r_hi[k]` into C locals `r{k}_hi` inside functions performing 128-bit `LQ`→`SQ` copies, eliminating 40-cycle Cell LHS stalls on every 16-byte quadword copy in packet/matrix builders.

### 2.5 32 KB L1 Instruction-Cache Discipline
Disabling GCC `-O2` cross-function inlining and 16-byte function/loop alignment padding on generated chunks (`a3d7901`), combined with the ABI and liveness passes above, shrunk the PS3 `.text` segment from **31.97 MB → 20.67 MB (−35.4%)**, directly improving L1I hit rate across deep C++ call graphs.

---

## 3. Heterogeneous Cell Multi-Core & SMT Concurrency

`libps2cell` maps PS2's asymmetric hardware cleanly onto Cell's heterogeneous silicon:

```
┌────────────────────────────────── Cell PPE (3.2 GHz, 2-way SMT) ──────────────────────────────────┐
│  SMT0 (Guest EE Thread)                      │  SMT1 (ps2_rsx_smt1, HMT_LOW during idle polls)    │
│  • Recompiled MIPS R5900 game logic          │  • Drains SPE 1's 8 MB output ring                 │
│  • VU0 VMX128 fast-path                      │  • Feeds GS state + zero-repack verts to RSX FIFO  │
│  • Writes 16B DMA descriptors to SPE 1 ring  │  • Synchronously runs VIF1 IRQs (PATH3 uploads)    │
└───────────────────┬──────────────────────────┴─────────────────────────▲──────────────────────────┘
                    │ 4 MB Input Ring (Inline + 16B REV_REF descriptors) │ 8 MB Output Ring (32B verts + MARK/IRQ)
                    ▼                                                    │
┌───────────────────┴─────────────────────────┐  ┌───────────────────────┴──────────────────────────┐
│  SPE 1 (Dedicated Geometry Engine, 192.5KB) │  │  SPE 0 (Dedicated Real-Time Audio, 48 kHz)       │
│  • Double-buffered MFC DMA (2×8KB / 2×16KB) │  │  • 48-voice SPU2 VAG ADPCM + ADSR + Gaussian     │
│  • Direct reversed-RAM REF fetch + SIMD rev │  │  • Lock-free KeyOn/KeyOff + 8B NAX/ENDX writeback│
│  • Batched 16B SPU-SIMD VIF1 UNPACK         │  │  • Zero sharing with multi-ms jobs (no dropouts) │
│  • SPU-AOT VU1 microcode (128 SIMD regs!)   │  └──────────────────────────────────────────────────┘
│  • Branchless SPU-SIMD XGKICK vertex packer │
└─────────────────────────────────────────────┘
```

### 3.1 Offloading Geometry to SPE 1 (`bb23678`)
Moving DMAC/VIF1 + VU1 + XGKICK off the PPE onto **SPE 1** freed the PPE from the entire PS2 geometry pipeline. To stay well inside SPE 1's **256 KB Local Store**, `-DPS2_VU1_SPU_AOT_ONLY=1` strips out the 32 KB pre-decode cache and scalar VU1 interpreter whenever AOT microprograms are linked, keeping `shar_vif_vu1_spu.elf` at **192.5 KB** (`text=95.8 KB`, `bss=100.5 KB`) with **~63.5 KB** of stack headroom. Shared control pointers (`ps2_vif_shared_t`) are split across two **128-byte cache lines** (one written by PPU, one written by SPE) to eliminate EIB cache-line ping-pong.

### 3.2 Concurrent PPE SMT1 Worker + Hardware SMT Priority Hints (`cfefb00`, `3f98ef6`)
- A dedicated thread (`ps2_rsx_smt1`) runs on the PPE's second hardware thread (SMT1) to consume SPE 1's 8 MB output ring and submit RSX draw calls *concurrently* with guest MIPS code on SMT0.
- On Cell, a tight spin-loop on SMT1 steals up to 50% of PPE instruction issue slots from SMT0. `ps2_rsx_smt1` therefore executes PowerPC **`or 1,1,1` (`HMT_LOW`)** throughout its SPE 1 idle poll loop and drops to `usleep(100)` after 64 spins (and condvar sleep when completely idle — 0% overhead during FMVs/loading), giving SMT0 **~85–90% of PPE issue slots** while SPE 1 is busy.

### 3.3 Synchronous `PS2_VIF_OUT_IRQ` Ordering, Static ISR Pool & Waiter-Guarded Yields
- On PS2 hardware, a VIF1 I-bit IRQ (`PS2_VIF_OUT_IRQ`) **synchronously pauses VIF1** so the guest `INTC_VIF1` handler can issue DMAC Ch2 (`GIF PATH3`) texture uploads strictly before subsequent draws consume those textures. Running `INTC_VIF1` synchronously on SMT1 under `g_ee_cpu_lock` preserves both texture-upload ordering and single-writer exclusivity over `g_gs` and the RSX command FIFO (an earlier attempt to defer `PS2_VIF_OUT_IRQ` onto SMT0 caused out-of-order 2D textures and concurrent RSX FIFO corruption).
- To keep `INTC_VIF_OUT_IRQ` overhead minimal without violating ordering, `guest_intc_trampoline()` reuses a 4-deep pre-initialized `static ps2_cpu_t s_ictx_pool[4]` under `isr_lock()` (eliminating ~1 MB/frame of 1,536-byte stack `memset`s while staying re-entrancy-safe), and `ps2cell_recomp_ei()`/`ps2cell_recomp_syscall()` guard `ps2cell_ee_cpu_yield_if_wanted()` behind an inline `g_ps2cell_ee_cpu_waiters != 0u` check.

### 3.4 Lock-Free Semaphores, Timers, Fast Timebase & Waiter-Guarded Yields
- **Lock-Free Atomic CAS + `SLOW_BIT` EE Semaphores** (`eekernel.c`): Replaced 2× LV2 `sysMutexLock`/`sysMutexUnlock` kernel syscalls on every uncontended `WaitSema`, `PollSema`, `SignalSema`, and `iSignalSema` (`14.9%` of sampled Living Room code in `04b5380`) with a single 32-bit atomic `fast_word` (`bit 31 = SLOW_BIT`, `bits [30:0] = count`) via PowerPC `lwarx`/`stwcx.` CAS (`~12 ns` in userspace, 0 syscalls). Contended threads atomically set `SLOW_BIT` under `s->lock` before re-checking `count`, preserving strict PS2 FIFO direct handoff with zero lost wakeups.
- **T0 Timer Seqlock** (`353024d`): Replaced mutex-protected PS2 hardware timer reads with a lock-free seqlock + fixed-point `mftb` conversion and empty-alarm skipping (**52× fewer LV2 `sys_mutex_lock` calls**).
- **4-Cycle Reciprocal Timebase** (`bbd0c91`): Replaced 70-cycle 64-bit `divdu` in `ps2cell_time_us()` with a 4-cycle `mulhdu` reciprocal multiply.
- **Split Slow I/O vs Fast SIF Mutexes** (`1cab5fa`): Blocking host CDVD/MC reads use a separate mutex from fast PADMAN/audio RPCs so input and audio never stall on disc I/O.
- **Waiter-Guarded Yield** (`9da9ef2`, `da739de`): `ps2cell_ee_cpu_yield_if_wanted()` checks `g_ps2cell_ee_cpu_waiters != 0u` inline before ever touching a lock or syscall.

---

## 4. Vector Unit Optimizations (VU0 Macro/Micro & VU1 Static AOT)

### 4.1 Four Generations of VU1 Execution
1. **Scalar Interpreter → 32 KB L1 Pre-Decode (`9d3d0ea`)**: Pre-decoded 64-bit dual-instructions into a compact L1-resident `ps2_vu1_dec_t` array with scalar-cached `ACC`/`Q`/`I` and lazy MAC flags.
2. **Binary VU1 → PPU AltiVec VMX128 Static AOT (`41aa5c1`)**: `tools/ps2recomp_cell/vu1_lift.py` lifts raw PS2 VU1 microcode binaries (auto-discovered via VIF1 `MPG` bundles, keyed by 64-bit code hash) into pure C SIMD functions with CFG basic-block pruning.
3. **Fixing GCC 13.2's `vec_splat` Double-LHS Bug (`5b85445`)**: Disassembly of `recomp_vu1.o` revealed `vec_splat(vector float, 1..3)` lowered to `stvx` → `lwz` (40-cycle LHS) → `stw` → `lvewx` (second 40-cycle LHS) → `vspltw 0` — over 1,000 stall cycles per vertex! Replacing it with inline `__asm__("vspltw %0, %1, %2")` plus AltiVec `vcmpbfp.` (`CLIP`) and VMX128 `Q` slashed real-PS3 living-room VU1 time from **`272.6 ms` → `28.7 ms` (9.5× faster)** (documented in [PSL1GHT.md §9](./PSL1GHT.md#9-gcc-132-ppu--mcpucell--maltivec-vec_splatvector-float-lane-emits-double-lhs-stack-spill)).
4. **Cell SPU 128-Register AOT (`bb23678`)**: `--spu` compiles the same generic VU1 IR to `<spu_intrinsics.h>` (`spu_shuffle`, `spu_convts`/`spu_convtf`, branchless `spu_gather` for `CLIP`/`MAC`, native SPU hardware RTZ rounding), fitting all 32 VF + 16 VI + ACC/Q/I/P registers simultaneously in SPU's 128-register file with **zero spills**.

### 4.2 Static Dataflow & Loop Optimisations in `vu1_lift.py`
- **Bounded `(q_exact, q_max)` Static Q-Pipeline Tracking** (`9a68e13`): Models PS2's 6-cycle `DIV`/`SQRT` and 12-cycle `RSQRT` latency statically across CFG paths, cutting runtime `q_delay` branches by **95%** (`1,478 → 73`).
- **Tarjan-SCC Natural Loop Outlining + `entry_pc` Re-Entry + Trivial-Reject Inlining** (`9a68e13`, `bbd0c91`, `a3d7901`): Outlines inner vertex/clipper/skinning loops so GCC keeps hot vector registers allocated across iterations, registers every `BAL` return address in `L_dispatch` so frustum-clipper returns stay in AOT instead of falling back to the interpreter (**`256.6 ms` → `41.6 ms`, 6.2× faster** outdoors), and inlines small `BAL` trivial-reject leaf guards directly into clipper loops with zero spill/reload.
- **Exact Backward `mac_flags` Liveness** (`da739de`): Computes exact per-instruction liveness from `FMAND`/`FMEQ`/`FSAND`/`FSEQ`/`FSOR` readers backward through the VU1 CFG, cutting dead MAC vector copies (`mac_v`) by **90.7% (`809 → 75`)** and `mac_dirty` stores by **88.5% (`829 → 95`)**.
- **Hardware RTZ Accuracy** (`8a94e4f`): Detects static `LOI` magic-bias rounding constants ($|I| \in [2^{23}, 2^{24})$) and uses hardware Round-Toward-Zero (`mffs`/`mtfsfi` on PPU, native on SPU) to keep VU trig routines bit-accurate (max error `0.2064 → 0.000001`).

### 4.3 Clean-Room VU0 `VCALLMS` VMX128 Fast Path (`9da9ef2`)
When guest MIPS code invokes `VCALLMS` for short VU0 microprograms (such as 4×4 matrix multiplication), `ps2_vu0_callms_fast()` in `vu1_exec.c` inspects the loaded microcode once, recognizes standard 1..4-row `MULAbc`/`MADDAbc`/`MADDbc` transform kernels, and executes them directly in Cell **VMX128** (`lvx`/`vspltw`/`vmaddfp`/`stvx`) with a touched-VF bitmask sync for fallback programs — cutting `0x00393e20` from **6.6% → 3.0%** of total CPU.

---

## 5. DMAC, VIF1 Unpacking, XGKICK & Zero-Copy Streaming

### 5.1 Zero-Copy SPE 1 Direct Reversed-RAM `REF` DMA (`08431b9`)
Previously, the PPU copied and byte-reversed every `REF`/`REFS`/`REFE` DMA payload out of reversed EE RAM into SPE 1's input ring. With **16-byte framed ring headers** (`PS2_VIF_IN_INLINE`, `PS2_VIF_IN_REV_REF`, `PS2_VIF_IN_WRAP`), the PPU now writes only a **16-byte descriptor** pointing straight into reversed EE RAM; SPE 1 double-buffers MFC DMA directly from reversed EE RAM and reverses the bytes in-place using SPU `shufb` at memory bandwidth speed. All tags in a DMAC kick are batched under a **single deferred `lwsync` + ring-head publish** (`9989e6d`).

### 5.2 Zero-Double-Byte-Reverse Direct-from-SPR MFIFO (`da739de`)
PS2 games build VIF1/GIF chains in 16 KB Scratchpad (`SPR`, stored little-endian), DMA them via `fromSPR` into the EE RAM MFIFO ring (reversed), and immediately kick `VIF1` from the MFIFO — causing the PPU to byte-reverse every byte *twice* (`SPR LE → EE RAM REV → SPE ring LE`). When `VIF1.tadr == fromSPR.madr`, `dmac_try_direct_spr_mfifo_vif1()` validates self-contained chains directly in `g_ps2cell_scratchpad`, streams inline payloads straight into SPE 1's ring via raw `memcpy`, and emits zero-copy `PS2_VIF_IN_REV_REF` descriptors for external `REF`/`REFS`/`REFE` buffers.

### 5.3 Batched 16B-Aligned SPU-SIMD VIF1 UNPACK (`26a528c`, `da739de`)
VIF1 UNPACK initially took `25.1 ms/f` on SPE 1 doing per-element scalar extraction. It was rewritten across linear, skipping (`CL < WL`), masked (`STMASK`/`STROW`/`STCOL`), and `STMOD=1` offset modes using branchless SPU `shufb`/`selb` SIMD loaders and **16B-aligned multi-vertex batchers**:
- **`V3_32`**: 3 `lqd` (48 B) → **4 complete XYZ vertices** per iteration.
- **`V2_32`**: 1 `lqd` (16 B) → **2 UV vertices** per iteration.
- **`V4_8` & `V2_16`**: 1 `lqd` (16 B) → **4 vertices** per iteration.
- **`V4_16`**: 2 `lqd` (32 B) → **2 vertices** per iteration.
This eliminates per-vertex 7-cycle multiplies (`al * 0x01010101`), redundant unaligned dual loads, and `& 0x3FFu` address masks inside the hot loop.

### 5.4 Zero-Repack Vertices, VMX `vec_ctf` & Branchless SPU XGKICK
- **Zero-Repack 32-Byte `ps2_gs_vertex_t`** (`08431b9`): RSX vertex attributes are bound directly to `ps2_gs_vertex_t` offsets (`+0` `xyz`, `+12` `stq`, `+24` `rgba`), allowing SMT1 to stream SPU vertex batches into the 20 MB RSX vertex ring via raw `memcpy` (bypassing `gs->batch[]` staging entirely for large batches `>= 256` verts).
- **Bypassing GCC 13.2's `(float)(int32_t)` Triple-LHS Stall** (`a3d7901`): `ppu-gcc` emitted an unnecessary 11-instruction 64-bit `fcfid` double-rounding guard + `std`/`lfd` 40-cycle LHS stall *three times in a row* per vertex (documented in [PSL1GHT.md §10](./PSL1GHT.md#10-gcc-132-ppu--mcpucell-floatint32_t-emits-unnecessary-64-bit-double-rounding-guard--40-cycle-lhs-stall)). Vectorizing PPU XGKICK with 4-cycle `vec_ctf` (`vcfsx`/`vcfux`) and moving primary XGKICK onto SPE 1 (`spu_convtf`) eliminated it completely.
- **Branchless Non-Wrapping SPU `XYZF2` `TRISTRIP` Loop** (`da739de`): Pre-chunks against remaining output-buffer capacity so the dominant 3D geometry loop runs with zero overflow checks, zero `& 0x3FFu` VU1 ring wraps, and zero primitive-type branches per vertex.

---

## 6. RSX GPU, Texture Caching, Presentation & Video (IPU MPEG-2)

### 6.1 Real-Hardware RSX Fast Path
- **Tiled Color/Depth + Z32 Compression + ZCull + 64-Line Height Padding**: Matches `fzgx-ps3`'s proven 1080p60 surface configuration (`1080 → 1088` padded lines, 64 B minimum linear/MRT pitches) with zero-copy native scanout (`flip < 0.1 ms`).
- **64 MB RSX-Mapped XDR Main Memory Pool + 20 MB Vertex Ring**: Zero real-PS3 bandwidth penalty vs GDDR3 for textures/vertices, with `RSX_LABEL_FLIP` wrap guards preventing GPU overwrite flicker.
- **Inline RSX FIFO (`rsx_cmd_begin`/`end`) + Method `0x1738` + O(1) FP Hash Table**:
  - Binds the invariant 32-byte `rsx_gs_vtx_t` attribute descriptors (`pos +0`, `stq +12`, `col +24`, `GCM_LOCATION_CELL`) **once per frame** in `bind_render_target()`. Each draw emits one single inline FIFO burst: method **`0x1738`** (`VERTEX_BASE_OFFSET`), the NV40 hardware vertex-cache invalidate (`0x1710` + 4×`0x1714`), `BEGIN_END`, `DRAW_ARRAYS`, and `BEGIN_END_STOP` — eliminating 3× `rsxBindVertexArrayAttrib` + `rsxInvalidateVertexCache` + `rsxDrawVertexArray` `librsx` stack frames per draw.
  - Texture binds (`rsx_emit_texture_inline`), blend state, depth state, and scissor updates write directly into `g_rsx_ctx->current` using integer/bitmask state-diff keys (`g_bound_bkey`/`g_bound_dkey`) with zero `memset(&gtex, ...)` or `memcmp`.
  - Replaced the 125-entry linear `memcmp` fragment-program variant scan (~70,000 `memcmp`/frame) with a 1-compare `g_last_fp_key` fast check backed by a 1024-entry O(1) packed `uint64_t` open-addressed hash table.
- **Coalesced-Flip Drift Fix (`578e3fd`)**: Real PS3 RSX coalesces multiple flips queued before VBlank into a single `gcmSetFlipHandler` callback, permanently desynchronizing naive queued-vs-done counters and causing a `15–25 ms/f` VSync stall. Resyncing against `RSX_LABEL_FLIP` inside `gcmSetVBlankHandler` dropped `flip` back to **`< 0.1 ms`** while preserving tear/flicker protection (tracked as item #11 in [PSL1GHT.md](./PSL1GHT.md#summary-table)).

### 6.2 Lazy Linear-Hash GS `TRXDIR` & 512×4 Content-Addressed Texture Cache
- **512×4 Set-Associative Cache + Dual-Lane Rotate-XOR Hash** (`063281a`, `c65956c`): Replaced a high-latency `mulld` hash and a 1024-entry direct-mapped cache that suffered **`10.6 ms/f` of conflict-miss re-decoding** on real PS3 with a 512×4 set-associative cache + fast rotate-XOR hash + pre-unpacked CSM1 CLUTs (`62b6b41`).
- **Zero-Copy Read-Only `known_pixel_hashes` PATH3 Fast Path** (`04b5380` + latest):
  - Full-origin `PSMT8`/`PSMT4` texture uploads are staged in an **8 MB / 1024-slot** lazy ring (`ps2_gs_t`).
  - Even with 1-pass zero-reverse `REV_MEM` copying (`04b5380`), writing 2–4 MB/frame into the cold 8 MB `lazy_ring` still triggered Read-For-Ownership traffic and thrashed Cell's 512 KB L2 (`img = 3.5–5.0 ms/f`) despite 98–100% RSX cache hits (`c_hit = 357/f`, `dec = 0/f`).
  - `ps2_gs_t` now maintains a 32 KB L2-hot **2-way × 2048-set `known_pixel_hashes`** table populated whenever `rsx_backend.c` caches/hits a lazy slot (and cleared if the texture pool ever wraps). `ps2_gs_feed_gif_rev_ram()` first hashes `rev_src` **read-only** directly in EE RAM (16B-strided for `>4 KB` textures): on a hit, it **skips copying into `lazy_ring` completely**, reclaims `lazy_cursor`, and records `ext_rev_src` as a safe non-mutating fallback if materialization is ever requested (e.g., same pixels paired with a brand-new CLUT). Unseen or dynamically modified textures still copy into `lazy_ring` safely.
- **Self-Blit & Offscreen Blur Skipping** (`93f0c55`, `26a528c`): Skips redundant PS2 backbuffer→frontbuffer self-blit quads (which previously triggered a `42 ms` 1024×512 `PSMCT32` hash+decode on every FMV frame) and offscreen `FRAME_2` scratch blur passes (preventing 4 MB/draw texture-pool wrap storms).

### 6.3 PS2 IPU MPEG-2 FMV Decoder (`54efac5`, `9a68e13`)
Optimized to comfortably beat the `33.3 ms` (30 FPS) real-PS3 budget purely on PPU (leaving SPEs free):
- **64-bit Register Bit-Cache**: Refilled via native 32-bit big-endian word loads (replacing byte-by-byte peeking).
- **Division-Free Dequant & Sparse 8×8 IDCT**: Eliminates 36-cycle Cell PPU `divw` in intra AC dequantization, adds a DC-only fast path, and skips all-zero rows via an 8-bit `row_mask`.
- **LUT-Based 2×2 BT.601 YCbCr → RGBA32** + **8-Pixel-per-Column `PSMCT32 → ARGB8` Unswizzler** + **Lazy 256 KB FIFO Compaction** (eliminating a 1 MB `memmove` on every frame).

---

## 7. Telemetry, Profiling & Verification Discipline

Every optimisation above was identified—and confirmed—using built-in, low-overhead instrumentation:
- **2 kHz Statistical Guest-PC Profiler (`RECOMP_PROF_PC=1`, `3f98ef6`)**: Writes current guest PC to an isolated 128-byte cache line (`ctx->prof_pc`) sampled by a low-priority thread to print the live Top 15 hottest guest functions on real PS3 with negligible perturbation.
- **Per-Stage Breakdown**: 60-frame logs and the live `SELECT + L2` HUD report `cpu=`, `dmac=` (`img`/`cpy`/`dir`), `sync=`, `spu=` (`vu1`/`unp`/`xg`/`wait` via SPU decrementer), `rsx=`, `flip=`, `sys=`, and `sif=` separately.
- **PPC64 QEMU First, Real PS3 Always for Truth**: Every change must pass deterministic big-endian PPC64 unit tests (`make host-test`) and a multi-hundred-frame QEMU boot (`shar_recomp_host`) before touching hardware; all performance and RSX correctness numbers are validated strictly on real PS3 hardware.
