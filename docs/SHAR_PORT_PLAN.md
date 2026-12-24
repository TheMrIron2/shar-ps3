# *The Simpsons: Hit & Run* (`SLUS_206.24`) — Flagship PS2-to-PS3 Port Plan

> **Purpose**: Concrete, file-level engineering blueprint for porting *The Simpsons: Hit & Run* (PS2 NTSC `SLUS_206.24`) to PlayStation 3 at **1920×1080 / 60 FPS** with selectable **4-SPE MLAA** or **2x MSAA**, proving **`libps2cell`** on a full commercial 3D open-world PS2 title.

---

## 1. Forensic Profile of SHAR (Codebase + Retail PS2 ISO)

Every architectural decision below is grounded in direct inspection of all **1,256 C/C++ source files** in `reference/SHAR/game/code/` and binary dissection of `reference/Simpsons, The - Hit & Run (USA).iso` (2,154,266,624 bytes).

### 1.1 Retail PS2 Disc & Binary Inventory (`SLUS_206.24`)

| Component | Exact Measured Data | Architectural Implication |
|---|---|---|
| **Main ELF (`SLUS_206.24`)** | 3,878,572 bytes; MIPS R5900 LE 32-bit ELF; entry `0x00100008`; `.text` = `0x31dec0` B (~3.27 MB). | Compact executable; leaves vast room in PS3 XDR RAM. |
| **VU1 Microcode (`.vutext` + overlays)** | `.vutext` = **`0x4260` bytes (16,992 B = 2,124 VU1 dual-instructions)** across **9 `.DVP.overlay.*` sections** (8 × `0x800` B + 1 × `0x500` B). | **All 9 VU1 overlays fit simultaneously in < 7% of SPE 1's 256 KB Local Store!** Ideal candidate for AOT VU1-to-SPU-C lifting. |
| **Linked Sony EE SDK 2.5.x Libs** | `libkernl 2540`, `libdma 2500`, `libgraph 2500`, `libpkt 2500`, `libipu 2500`, `libcdvd 2530`, `libpad 2500`, `libmtap 2500`, `libmc 2540`, `libscf 2500`, `libsdr 2530`, `liblgdev`. | Every single one maps cleanly onto `libps2cell` Tier 1! |
| **Custom IOP Modules (`IRX/`)** | Standard Sony IRXs (`IOPRP254.IMG`, `LIBSD`, `MCMAN`, `MCSERV`, `MTAPMAN`, `PADMAN`, `SDRDRV`, `SIO2MAN`, `USBD`, `LGDEVW`) + **1 custom Radical IRX: `RADSOUND.IRX`**. | Only **one** custom IOP module (`IopLoadServer` + `IopVoiceServer`) needs a lightweight HLE SIF RPC plugin! |
| **Linked PS2 FTech/PDDI Classes** | `ps2Device`, `ps2Context`, `ps2Display`, `ps2Texture`, `ps2TexCache`, `ps2PrimBuffer`, `ps2Shader` (`Simple`, `Lightweight`, `Reflection`, `Refraction`, `Error`), `ps2ExtPS2Control`, `ps2ExtHardwareSkinning`, `ps2ExtFramebufferEffects`, `radPs2CdDrive`, `radPs2MemcardDrive`, `radSoundIopPs2`, `radSoundEffectPs2`, `radSoundVoiceAdpcmPs2`, `radMovieIpuPs2`. | Small, well-factored shader & extension surface (only 5 PDDI shaders!). |
| **Cement Archives (`.RCF` v1.2, LE)** | `ART.RCF` (594 MB, 1,917 files), `MUSIC.RCF` (261 MB), `DIALOG.RCF` (159 MB), `AMBIENCE.RCF` (29 MB), `SOUNDFX.RCF` (17 MB), `NIS.RCF` (6.5 MB), `CARSOUND.RCF` (6.3 MB), `SCRIPTS.RCF` (993 KB). | 1,154 `P3DZ` (LZ-compressed Pure3D), 134 `P3D\xff` (uncompressed LE Pure3D), **17 `rmvps212` movies** (640×448 IPU MPEG-2 + VAG), ~500+ `.mfk` ASCII scripts. |
| **Texture & Geometry Asset Mix** | Uncompressed P3D audit: **751 × 8-bit palettized**, **107 × 4-bit palettized**, 18 × 32-bit, 5 × 24-bit GS-swizzled images; **2,428 PS2 `PRIM_GROUP_MEMORY_IMAGE`** pre-built VIF/DMA buffers; PDDI shader distribution: `simple` (822), `spheremap` (27), `environment` (2), `lightweight` (1). | Palettized GS-swizzled textures + VIF memory images validate `libps2cell` SPE 1/2 directly, and convert trivially in Tier 2! |
| **Audio Format** | `RSD4VAG ` (Sony SPU2 VAG ADPCM, **24,000 Hz**, mono SFX/dialogue, stereo music). | Plays natively on **SPE 0 SPU2** at `PITCH = 0x0800` → 48 kHz LV2 `audioPort` with exact PS2 Gaussian filtering! |

### 1.2 Direct PS2 Entanglement in `game/code/` (Surprisingly Clean!)

Auditing all 1,256 files in `reference/SHAR/game/code/` shows that Radical cleanly isolated almost all Sony SDK calls inside `game/libs/`:

- **Direct Sony/SN/MW headers**: Only **12 headers across 9 files** (`ps2platform.cpp`, `ps2main.cpp`, `game.cpp`, `inputmanager.cpp`, `guiscreenmemorycard.cpp`, `guiscreenmessage.cpp`, `language.cpp`, `forceeffect.h`, `profiler.h`).
- **Inline MIPS/VU0 assembly**: Only **2 files**:
  - `render/IntersectManager/IntersectManager.cpp:1105-1138, 1312-1346` (VU0 macro-mode point-in-triangle test — **already has a portable `#else` C++ path** under `RAD_MW`, and accelerates cleanly with VMX128!).
  - `debug/ps2perf.hpp` (EE COP0 perf counters — **unused anywhere in `game/code/`**).
- **Direct Scratchpad (`0x70000000`) use**: Only **1 file** (`render/DSG/IntersectDSG.cpp:216-265`), which already has a clean `#else` fallback (`msbInScratchPad = false`).
- **PDDI Extensions used in `game/code/`**: Only **4 extensions**:
  1. `PDDI_EXT_PS2_CONTROL` (`MFIFOEnable`, `SyncScratchPad`, `DisableTexCache`) — PS2-only; omit in Tier 2 or satisfy via `libps2cell` in Tier 1.
  2. `PDDI_EXT_FRAMEBUFFER_EFFECTS` (`RenderManager.cpp:575-580`) — motion blur (`USE_BLUR` on PS2/Xbox; includes `ApplyPS2Blur()` minimum `0.15f` blur at 30 FPS and `0.8f` trippy cheat).
  3. `PDDI_EXT_VISIBILITY_TEST` (`LensFlareDSG.cpp:91,135,472`) — used on Xbox/Win32 (PS2 left it empty and drew flares unconditionally with `PDDI_COMPARE_ALWAYS`!). **PS3 RSX implements this natively via hardware Z-cull/occlusion queries (`rsxSetReport`)**, upgrading SHAR PS2's sun/lamp lens flares to true occlusion-tested flares!
  4. `PDDI_EXT_GAMMACONTROL` (`renderflow.cpp:166-174`) — Xbox/Win32 gamma; trivial RSX display/shader gamma control if desired.

---

## 2. Resolving Missing `game/libs/`: Track A vs. Track B

`reference/SHAR/game/build/ps2/Release/*.d` and `files.txt` prove that compiling `game/code/` requires **13 Radical FTech middleware libraries** (`../../libs/`), which are currently absent from `reference/SHAR/`:

| Middleware Library | Headers Referenced by `game/code/` | Role in SHAR |
|---|---|---|
| `pure3d` + `pddi` | 90 headers | Scene graph, P3D chunk loaders (`tChunkFile`), `tShader`, `tDrawable`, `tPolySkin`, `tShadowMesh`, `tParticleSystem`, PS2 PDDI renderer (`ps2Context`, VU1 microcode). |
| `sim` | 34 headers | Rigid-body & articulated vehicle/character physics, collision detection (`SimState`, `CollisionObject`). |
| `radcore` | 30 headers | `radFile` (RCF cement archive reader, async I/O), `radMemory` (DougLea/Static/Tracking heaps), `radController`, `radTime`, `radPlatform`, `radDebug`. |
| `scrooby` | 22 headers | Frontend & HUD 2D UI layout engine (`.prj` / `.pag` / `.scr` / text bibles). |
| `choreo` | 18 headers | Character locomotion, animation blending, footsteps, IK puppetry. |
| `radmath` | 11 headers | `rmt::Vector`, `rmt::Matrix`, `rmt::Quaternion`, `rmt::Sphere` (VU0/FPU math). |
| `poser` + `radcontent` | 7 + 7 headers | Skeleton pose evaluation & async asset load manager. |
| `radscript` + `radmusic` + `radsound` + `radmovie` | 5 + 4 + 4 + 1 headers | `.mfk` script parser, interactive music engine, VAG audio HAL (`RADSOUND.IRX` client), and IPU MPEG-2 movie player (`rmvps212`). |
| Third-party (`png`, `zlib`) | Standard | Screenshot/UI PNG & compression (directly available from `ps3libraries`!). |

### How Both Tracks Map onto `libps2cell`

```mermaid
flowchart LR
    ISO["User's Retail PS2 ISO\nSLUS_206.24 + *.RCF"]

    subgraph TrackA["Track A (Primary — Full Source Port)"]
        A1["game/code/ + game/libs/\n(C++98 → ppu-g++ LP64)"]
        A2["Stage 1: PS2 PDDI/FTech\nvia libps2cell Tier 1"]
        A3["Stage 2: Native PDDI-RSX\n+ SPE P3DZ via Tier 2"]
        A1 --> A2 --> A3
    end

    subgraph TrackB["Track B (Fallback — No game/libs/ Required)"]
        B1["SLUS_206.24 MIPS ELF\n→ PS2Recomp → C/C++"]
        B2["Compile with ppu-g++\n+ Flat 32 MB EE Arena"]
        B3["Run via libps2cell Tier 1\n+ Targeted Hook Overrides\n(60 FPS, 16:9, 1080p, MLAA)"]
        B1 --> B2 --> B3
    end

    Lib["libps2cell\n(EE Kernel, VU0/VMX, SPE1 VIF1/VU1,\nSPE2 GIF/GS, RSX NV40, SPE0 SPU2,\nSPE3-5 MLAA/IPU, RADSOUND.IRX HLE)"]

    ISO --> TrackA
    ISO --> TrackB
    TrackA --> Lib
    TrackB --> Lib
```

- **Track A (Strongly Recommended if `game/libs/` can be supplied)**: Full native C++ source port gives clean access to `WorldPhysicsManager`, `SuperCam`, `Scrooby` HUD scaling, `pddi`, and zero MIPS-recompilation overhead, culminating in **Stage 2 Native PDDI-RSX** at locked 1080p60 + 4-SPE MLAA.
- **Track B (Immediately Actionable if `game/libs/` is unavailable)**: Run `PS2Recomp` on `SLUS_206.24` (3.27 MB `.text`) and link against **`libps2cell` Tier 1** + our `RADSOUND.IRX` HLE handler + AOT-lifted 9 VU1 overlays (`16,992 B`). Even in Track B, `libps2cell` delivers **native 1080p RSX rendering, 16x AF, 16:9 camera patch, 60 FPS unlock, SPE MLAA / 2x MSAA, 48 kHz SPE SPU2 audio, and instant HDD streaming** — while battle-testing `libps2cell` for the entire PS2 recompilation community!

---

## 3. C++98, LP64 & Big-Endian Modernization Checklist (`game/code/`)

For **Track A**, our audit of all 1,256 files identified the **exact** compilation, ABI, and big-endian issues when moving `game/code/` from PS2 `ee-gcc 2.95.3` to PSL1GHT `powerpc64-ps3-elf-g++ 13.2.0` (LP64, Big-Endian):

### 3.1 Critical Big-Endian Bugs (Must Fix Before First Boot)
Because SHAR shipped on big-endian GameCube, 32 of 33 P3D chunk loaders (`tChunkFile`) already auto-swap cleanly. **There are exactly 3 big-endian traps in `game/code/`**:

1. **`loading/locatorloader.cpp` (Lines 228, 269, 342, 424, 687) — CRITICAL**:
   - `LocatorLoader` reads locator payloads via `f->GetUInt()` (32-bit word-swapping each word on big-endian hosts), then un-swaps packed ASCII strings (`DYNAMIC_ZONE`, `CAR_START`, `ACTION`, `INTERIOR_ENTRANCE`, `SCRIPT`) via `Swap()` **guarded ONLY by `#ifdef RAD_GAMECUBE`**!
   - **Fix**: Change all 5 guards to `#if defined(RAD_GAMECUBE) || defined(RAD_PS3)` (or `#ifdef RAD_BIG_ENDIAN`). Also fix latent `delete carName;` → `delete[] carName;` at line 274.
2. **`main/tuidunaligned.h:42-55` & `tuidunaligned.cpp:42,158-265`**:
   - Type-puns `radInt64` via `reinterpret_cast<unsigned int*>(&right)` (**requires `-fno-strict-aliasing`**). Verify default constructor `u0(0), u1(1)` semantics on big-endian vs. GameCube's `RAD_GAMECUBE` path.
3. **`sound/soundrenderer/soundresourcemanager.cpp:56-64` & `soundnucleus.cpp:10-85`**:
   - Line 62 has a hard compile trap (`#else Uh oh. #endif`)! Add `RAD_PS3` selecting `IRadSoundHalAudioFormat::VAG` (matching retail PS2 `.RCF` `RSD4VAG ` assets directly into SPE 0 SPU2!).

### 3.2 Hard GCC 13.2 / LP64 / Newlib Compilation Fixes

| Category | Exact Files & Lines | Concrete Fix |
|---|---|---|
| **64-bit Integer Typedefs** | `main/globaltypes.h:18-28` (`simpsonsUInt64`), `main/tuidunaligned.h:20-29` (`#error` on unknown platform) | Add `defined(RAD_PS3)` → `typedef uint64_t simpsonsUInt64;` / `typedef uint64_t radInt64;`. |
| **Hard `#pragma error` Traps** | `memory/memoryutilities.cpp:475,535` (`GetTotalMemoryFree`/`Unavailable`) | Add `RAD_PS3` branch calling LV2 `sysMemoryGetUserMemorySize` + remove PS2 `<malloc.h>` `mallinfo()` dependency. |
| **Missing `typename` in Templates** | `memory/map.h:158,179,193,211,241,253` | Add `typename` to `MapElementVector::iterator` and out-of-line `Map<KeyClass, T>::iterator` / `const_iterator`. |
| **Incomplete STL Allocator** | `memory/stlallocators.h` (`s2alloc<T>`) | Add `#include <new>`, `operator==`/`operator!=`, and `template<> class s2alloc<void>` specialization for GCC 13 `libstdc++`. |
| **Anonymous Struct in Union** | `worldsim/coins/coinmanager.h:121-138` | Enable the existing `#ifdef RAD_GAMECUBE` named-member workaround for `RAD_PS3`. |
| **30 Pointer↔Int Casts (LP64)** | `memory/allocpool.h:107`, `memorycardmanager.cpp:355,871`, `loadingmanager.cpp:292`, `scroobyfilehandler.cpp:126`, `interiormanager.cpp:735,929`, `vehicle.cpp:2593,2627`, `guiscreenhud.cpp:1303,1314,1402`, etc. | Replace `(unsigned int)ptr` / `reinterpret_cast<unsigned int>(ptr)` with `uintptr_t`. Fix `reinterpret_cast<bool>(pEventData)` in `RenderManager.cpp:1357` and `musicplayer.cpp:651` → `(pEventData != NULL)`. |
| **Case & Backslash `#include`s** | **59 backslash** + **406 case-mismatched** `#include`s across `game/code/` (breaks Linux Docker cross-builds!) | Run an automated Python header-normalization pass (or generate a canonical lowercase/exact-case symlink/shim header mirror in the build tree so upstream source diffs stay minimal). |
| **Non-POSIX C Functions** | `strupr()` (40+ calls in `commandlineoptions.cpp` + 5 GUI files), `_stricmp()` (`soundmanager.cpp:1837-1869`, etc.) | Provide thin inline `ps3_compat.h` implementations (`strupr`, `_stricmp`) injected via `-include`. |
| **GCC 13 Hygiene** | 43 comma-op `delete(GMA_*, ptr)`, 3 stray `#endif;` (`*main.cpp`), 9 bare `#elif RAD_*` (define macros as `=1`), 61 non-const `char* = "lit"`, 6 Latin-1 files | Compile `game/code/` with `-std=gnu++98 -frtti -fno-exceptions -fno-strict-aliasing -Wno-write-strings -Wno-unused-value -DRAD_PS3=1`; fix the 3 `#endif;` and bare `#elif` cleanly. |

**Compiler Flags Validation**:
- **`-frtti` is MANDATORY**: 198 live gameplay uses of `dynamic_cast` / `typeid` (`ai/state.cpp`, `flyingactor.cpp`, `guiscreencontroller.cpp`).
- **`-fno-exceptions` is SAFE**: 0 `try`/`catch` blocks anywhere in `game/code/` (only `throw(std::bad_alloc)` on `#ifdef RAD_PS2` `operator new`, which is omitted for `RAD_PS3`).

---

## 4. Two-Stage Rendering Architecture (Tier 1 Proof → Tier 2 Showcase)

### Stage 1: Tier 1 Universal PS2 Path (Proving `libps2cell`)
In Stage 1, SHAR's unmodified PS2 Pure3D/PDDI renderer (`ps2Context`, `ps2PrimBuffer`, `ps2TexCache`, and all 9 `.DVP.overlay.*` VU1 microprograms) executes directly through **`libps2cell` Mode A**:
- **SPE 1** runs SHAR's 9 AOT-lifted VU1 overlays (static meshes, hardware-skinned characters, reflections, refraction, shadow volumes, particles) out of permanent 32 KB LS residency, unpacking `PRIM_GROUP_MEMORY_IMAGE` VIF chains from `ART.RCF` directly!
- **SPE 2** parses GIF tags, deduplicates GS registers, culls off-screen geometry, and decodes SHAR's 751×8-bit & 107×4-bit GS-swizzled palettized textures + CSM1 CLUTs into the 64 MB RSX-mapped Main Memory texture pool.
- **PPU HW1 + RSX** renders at **640×448 → 1280×720 → 1920×1080** with tiled VRAM, ZCull, 16x AF, and 3-SPE MLAA.
- **Why Stage 1 Matters**: It validates 100% of `libps2cell`'s VIF1/VU1/GIF/GS→RSX pipeline against a real AAA open-world PS2 title, guaranteeing bit-accurate lighting, toon/simple materials, environment/sphere maps, vehicle refraction, projected shadows, and motion blur!

### Stage 2: Tier 2 Native PDDI-RSX Fast-Path (Peak 1080p60 + 4-SPE MLAA Showcase)
Once Stage 1 renders Springfield accurately, we activate **Tier 2** (`libps2cell` **Mode B**) — replacing the `ps2Context` PDDI backend with a thin, purpose-built **`pddi/ps3/` (`rsxContext`, `rsxPrimBuffer`, `rsxTexture`, `rsxShader`)** driver that calls straight into `libps2cell`'s RSX command writer (`rsxcmd.h`), tiled surface pool, ZCull, and `vpgen`/`fpgen` shader cache:

1. **Zero VIF1/VU1/GS Overhead for 3D Meshes & Skinning**:
   - SHAR only uses **5 PDDI shader types** (`simple`, `lightweight`, `environment`/`spheremap`, `refraction`, `error`). Each maps to a hand-tuned, compact **NV40 Vertex + Fragment Program** (≤ 12–18 FP instructions using half-precision `H` registers!).
   - Hardware matrix-palette skinning (`PDDI_EXT_HARDWARE_SKINNING`, up to 4 bone weights per vertex) executes natively in the **RSX NV40 Vertex Shader** (using RSX's 468 vertex constant registers — holding ~115 4×3 bone matrices per draw!) or batches onto SPE workers when vertex counts are huge.
   - `PRIM_GROUP_MEMORY_IMAGE` PS2 VIF buffers are decoded **once at chunk-load time** (on an SPE worker!) into native big-endian RSX vertex buffers in Main Memory / VRAM — eliminating per-frame VIF unpacking completely!
2. **Freeing SPE 1 & SPE 2 for 4-SPE MLAA & Instant Streaming**:
   - Bypassing Tier 1 VU1/GS frees SPE 1 and SPE 2 to join the shared job pool → **4 SPEs for MLAA** (**3.16 ms** at 1080p!) + **1 SPE for parallel `P3DZ` LZ decompression** so driving at full speed across Springfield zone seams has **zero frame hitches**!
3. **Upgraded Hardware Effects**:
   - **Lens Flares (`LensFlareDSG.cpp`)**: Implement **`PDDI_EXT_VISIBILITY_TEST`** via RSX hardware occlusion queries (`rsxSetClearReport` / `rsxSetReport(GCM_ZPASS_PIXEL_CNT)`), fixing the PS2 version's flare bleed-through through buildings!
   - **Motion Blur (`RenderManager.cpp`)**: Implement **`PDDI_EXT_FRAMEBUFFER_EFFECTS`** using RSX tiled half-res feedback texture (zero CPU readback). Disable PS2's forced `MIN_PS2_BLUR` (`0.15f`) by default at locked 60 FPS (keeping it toggleable in the options menu for purists, and preserving the `0.8f` trippy cheat!).
   - **Solid-Draw Blend Elision**: Automatically disable RSX alpha blending on opaque world/vehicle draws where alpha = 1.0 (proven huge 1080p bandwidth win in `fzgx-ps3`).
4. **Optional Offline PC Asset Pack Converter (`tools/shar_pack`)**:
   - Modeled directly on `fzgx-ps3/docs/native-design.md`: users may optionally run an open-source PC tool on their own `SLUS_206.24` ISO to produce a local `.pak` with pre-decompressed `P3DZ` chunks, pre-decoded RSX-swizzled/DXT1/DXT5 textures with high-quality mipmaps, and pre-converted big-endian vertex buffers — cutting PS3 load times to < 1 second while keeping 100% direct-ISO compatibility as the default!

---

## 5. Audio, Video, Input, Saves & 1080p60 Showcase Polish

### 5.1 Audio: `RADSOUND.IRX` HLE Plugin → SPE 0 SPU2
Inspection of `IRX/RADSOUND.IRX` and `SLUS_206.24` shows SHAR's entire PS2 audio stack funnels through two IOP SIF RPC servers inside `RADSOUND.IRX`:
- **`IopLoadServer`** (`Fx_LoadBufferAsync`, `Fx_ClearBufferAsync`, `DmaIopToSpu16/64`, `FixupVagData`): Copies `RSD4VAG ` audio streams and clips from EE RAM into 2 MB virtual SPU2 RAM.
- **`IopVoiceServer`**: Sets voice pitch, volume, loop points, key-on/key-off, and reverb parameters (`PS2ReverbController`).

**PS3 Implementation**:
- Register a clean ~300-line **`radsound_iop_hle.c`** plugin with `libps2_iop_register_rpc()`.
- Streams & clips flow straight from `.RCF` files (`MUSIC.RCF`, `DIALOG.RCF`, `SOUNDFX.RCF`, `CARSOUND.RCF`, `AMBIENCE.RCF`, `NIS.RCF`) into **`libps2cell` SPE 0 SPU2** at native **48 kHz** — preserving every original PS2 reverb room preset (`PS2ReverbController`), positional 3D sound, and interactive `radMusic` transition with **zero audio re-encoding**!

### 5.2 FMV Playback (`rmvps212` → SPE IPU + RSX YUV)
All 17 movies in `ART.RCF` (`movies/*.rmv`) use Radical's `rmvps212` container (640×448 MPEG-2 video + interleaved 24 kHz VAG audio).
- `radMovieIpuPs2` feeds compressed MPEG-2 slices into **`libps2cell` SPE IPU** (time-shared with MLAA workers since 3D gameplay pauses during FMVs), rendering via RSX hardware YCbCr→RGB shader at crisp 1080p aspect-correct scaling while audio streams to SPE 0 SPU2.

### 5.3 Controls, UI, Widescreen & Locked 60 FPS Polish

| Enhancement | Exact Codebase Hook | PS3 Showcase Behavior |
|---|---|---|
| **Locked 60 FPS Physics & Coins** | `worldsim/worldphysicsmanager.cpp:1195-1208` (already variable-timestep `dt`!) + `worldsim/coins/coinmanager.cpp:49-162` | Take Xbox's 60 FPS coin/sparkle constants (`FRAME_RATIO = 1/60`, `SPARKLE_FLOAT = 0.025f`, `Sparkle_Rate = 6`, `HUD_SPARKLE_RATE = 60`). Disable forced PS2 `MIN_PS2_BLUR` at 60 FPS. |
| **Native 16:9 Widescreen** | `camera/supercam.cpp:133-135` (`p3d::display->IsWidescreen()`), `presentation/gui/utility/transitions.cpp:2563-2750` | Report `IsWidescreen() = true` for 16:9 HDTV modes (`720p`/`1080p`), fix hardcoded `480` Y-coordinates in `transitions.cpp`, and pillarbox/anchor HUD elements cleanly without horizontal stretching. |
| **Sharp 2x Integer HUD (1080p)** | `scrooby` 2D quad submission (modeled on `fzgx-ps3` `RACE DISPLAY: 2X SMOOTH`) | Render 640×480 Scrooby UI elements at exact **2×2 screen pixels per texel** (89% height at 1080p, crisp & natural!) or full-height smooth, selectable in the PS3 Graphics menu. |
| **DualShock 3 Native 1:1** | `input/inputmanager.h`, `input/rumbleps2.cpp`, `dialog/dialogcoordinator.cpp:134` | Keep PS2 button glyphs (`_(PS2)`) and `"ps2"` tutorial audio, enable all **12 DS3 pressure-sensitive analog buttons** (analog throttle/brake on `×`/`□` just like PS2!), map `SmallMotor`/`LargeMotor` directly to DS3 actuators, and map 4 DS3 pads cleanly to 4-player Super Sprint without Multitap warnings (`guiscreenmemorycard.cpp`/`guiscreenmessage.cpp`). |
| **PS3 HDD Saves** | `data/memcard/memorycardmanager.cpp`, `presentation/gui/` | Replace PS2 8-slot `MEMCARD1A..2D` prompts with instant **PS3 HDD** saves (plus XMB `sysSaveData` export), removing artificial 3-second `MINIMUM_DELETE_TIME` / `MINIMUM_MEMCARD_CHECK_TIME` PS2 waits! |
| **In-Game `SELECT` Options & Profiler Overlay** | `libps2cell/overlay.h` (modeled on `fzgx-ps3`) | Runtime toggles without reboot: Resolution (`480p`/`720p`/`1080p`), Aspect (`16:9`/`4:3`), AA (`OFF`/`MLAA`/`MSAA 2X`), Anisotropic (`OFF`–`16X`), HUD Scale (`2X SHARP`/`2X SMOOTH`/`STRETCH`), Motion Blur (`OFF`/`ORIGINAL`), VSync, Live Performance HUD (PPU / RSX per-category / SPE 0–5 loads), and Automated Springfield Benchmark. |

---

## 6. PS3 Hardware Budgets (Memory & 16.67 ms Frame Time @ 1080p60)

### 6.1 Memory Budget — XDR Main RAM (~205 MB Usable) & RSX VRAM (249 MB)

| Memory Pool | Location | Size | Notes |
|---|---|---:|---|
| **SHAR Game Code + Heaps** (`GMA_DEFAULT`, `PERSISTENT`, `LEVEL_HUD`, `TEMP`, `AUDIO`) | XDR Main RAM | **64 MB** | Over **2.5×** PS2's entire 23–28 MB RAM budget (completely eliminates PS2 fragmentation & `CORRAL_SMALL_ALLOCS` pressure!). |
| **RSX-Mapped Texture Pool (`GCM_LOCATION_CELL`)** | XDR Main RAM | **64 MB** | 4,096 LRU decoded/swizzled textures + mipmaps; **0.0 ms RSX penalty** proven on real PS3 in `fzgx-ps3`! |
| **RSX Command FIFO + Dynamic Vertex Ring** | XDR Main RAM | **16 MB** | 4 MB FIFO + 12 MB double-buffered dynamic/HUD/particle vertex rings (128-byte aligned). |
| **SPE MLAA Staging Color Buffer (1920×1088×4)** | XDR Main RAM | **8.5 MB** | Target of 1.02 ms `rsxSetTransferImage` blit for 4-SPE MLAA. |
| **CDVD Read-Ahead Cache + P3DZ Decomp Scratch** | XDR Main RAM | **16 MB** | Eliminates DVD seek stalls while driving across Springfield zones. |
| **`libps2cell` Core (Virtual GS 4 MB + SPU2 2 MB + EE/SPE Rings + Stacks)** | XDR Main RAM | **16 MB** | Guaranteed `< 0xC0000000` for MFC DMA safety. |
| **Headroom (XDR)** | XDR Main RAM | **~20.5 MB** | Reserve for LV2/sysUtil/XMB dialogs & debug profiler. |
| **Pre-Reserved Contiguous MSAA 2x Slab** *(shared with 1x buffers when OFF)* | RSX GDDR3 VRAM | **40 MB** | Reserved at boot (prevents fragmentation on runtime MSAA toggle, learned from `fzgx-ps3`). |
| **Tiled 1080p Triple-Buffered Display Pool** (3 × 1920×1152×4, 64-line padded) | RSX GDDR3 VRAM | **26.5 MB** | Zero-copy `gcmSetFlip` scanout pool (saves 2.4 ms/frame!). |
| **Tiled Compressed Z24S8 + ZCull Depth** (1920×1152×4, 64-line padded) | RSX GDDR3 VRAM | **8.8 MB** | Mandatory ZCull + Z-compression for 1080p bandwidth headroom. |
| **Half-Res Motion Blur / Refraction Targets** (960×576×4 × 2) | RSX GDDR3 VRAM | **4.4 MB** | Tiled render-to-texture for `PDDI_EXT_FRAMEBUFFER_EFFECTS` & vehicle refraction. |
| **Static World Vertex/Index Buffers (Tier 2) + Shader Programs** | RSX GDDR3 VRAM | **64 MB** | Fast GDDR3 fetch for dense Springfield geometry & cached NV40 FP/VP microcode. |
| **Headroom (RSX VRAM)** | RSX GDDR3 VRAM | **~105 MB** | Vast safety margin for high-res mipmaps or future HD texture packs! |

### 6.2 Frame-Time Budget — Target: Locked 60 FPS (**16.67 ms**) @ 1920×1080 + 16x AF + MLAA

Based on measured real-PS3 timings from `fzgx-ps3` (which draws ~800–2,700 draws/frame with heavier multi-layer transparency than SHAR's ~350–700 draws/frame):

| Hardware Unit | Estimated Budget (Mode B Tier 2, 1080p60) | Real-PS3 Reference Anchor (`fzgx-ps3`) |
|---|---|---|
| **PPU HW0 (SHAR Simulation + Physics + AI + Cull)** | **5.0 – 8.5 ms** | SHAR ran on 295 MHz MIPS @ 30 FPS (~33 ms); native 3.2 GHz PPU + VMX runs 3.5–5× faster. |
| **PPU HW1 (PDDI-RSX Command Gen + I/O)** | **2.5 – 4.5 ms** | `fzgx-ps3` GP thread = **5.0 ms** for 800 draws with GX translation; Tier 2 PDDI-RSX does less work. |
| **RSX GPU — 3D World + Vehicles + Shadows + FX** | **6.5 – 10.5 ms** | `fzgx-ps3` 1080p 16x AF = **7.0–11.3 ms** (tiled + ZCull + short NV40 shaders + solid-draw blend elision). |
| **RSX GPU — MLAA Blit (`rsxSetTransferImage`) + 2D HUD + Zero-Copy Flip** | **1.02 + 1.2 + 0.2 = ~2.4 ms** | Measured real PS3: blit `1.02 ms`, zero-copy flip `0.1–0.5 ms`. |
| **RSX Total** | **~8.9 – 12.9 ms** (**3.8+ ms margin** under 16.67 ms!) | Comfortably below 16.67 ms even during peak Springfield chases & particles! |
| **SPE 0 (48-Voice SPU2 Audio @ 48 kHz)** | **~1.3 ms / frame (~8% SPE)** | `fzgx-ps3` AX DSP + resampler = 10.7% SPE (`0.65 ms` max chunk). |
| **SPE 1–4 (4-SPE MLAA, Overlapped 1 Frame Behind 3D)** | **3.16 – 5.72 ms** (parallel with next frame's RSX!) | Measured real PS3: `3.16 ms` typical, `5.72 ms` hardest scene — 0 ms RSX copy-back! |
| **SPE 5 (Async `P3DZ` Zone Decompression)** | **Background / On-Demand** | Runs completely off PPU critical path during zone streaming. |
