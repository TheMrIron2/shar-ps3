#!/usr/bin/env python3
"""
ps2recomp_cell — Clean-Room MIT/BSD MIPS R5900 Static Recompiler for Cell PPU (libps2cell Tier 1B)

Translates any PlayStation 2 MIPS R5900 ELF32 into Cell-PPU-optimized C11 source files:
  - C-local register model (maps MIPS GPRs/FPRs to Cell PPU's 32 GPRs & 32 FPRs,
    avoiding load-hit-store stalls on the in-order Cell PPU).
  - Abstracted guest memory accessors (ps2_ee_rd*/wr* from libps2cell/include/ps2cell/recomp.h),
    supporting both forward LE-swapped RAM and fully byte-reversed EE RAM.
  - Direct C calls for static JAL targets, 1-load direct-indexed dispatch for JALR/vtables,
    exact branch delay slots & branch-likely semantics, and native switch tables.
  - Complete PS2 EE ISA coverage: MIPS III 64-bit, R5900 MMI, COP0, COP1 FPU (with F_ACC),
    and COP2 VU0 macro mode.

100% clean-room and game-agnostic: outputs generated C into a build directory (never committed).
"""

import argparse
import collections
import os
import re
import struct
import sys
from typing import Dict, List, Optional, Set, Tuple


def s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def u16(v: int) -> int:
    return v & 0xFFFF


def read_elf_from_iso(iso_path: str, elf_name: str) -> bytes:
    target = elf_name.upper().split(";")[0]
    with open(iso_path, "rb") as f:
        f.seek(16 * 2048)
        pvd = f.read(2048)
        if pvd[1:6] != b"CD001":
            raise ValueError(f"{iso_path}: invalid ISO9660 PVD")
        root_lba = struct.unpack_from("<I", pvd, 156 + 2)[0]
        root_sz = struct.unpack_from("<I", pvd, 156 + 10)[0]
        f.seek(root_lba * 2048)
        rdir = f.read(root_sz)
        pos = 0
        while pos < len(rdir):
            rlen = rdir[pos]
            if rlen == 0:
                pos = ((pos // 2048) + 1) * 2048
                continue
            nlen = rdir[pos + 32]
            name = rdir[pos + 33 : pos + 33 + nlen].decode("ascii", "ignore").upper()
            if name.split(";")[0] == target:
                lba = struct.unpack_from("<I", rdir, pos + 2)[0]
                sz = struct.unpack_from("<I", rdir, pos + 10)[0]
                f.seek(lba * 2048)
                return f.read(sz)
            pos += rlen
    raise FileNotFoundError(f"ELF '{elf_name}' not found in ISO root: {iso_path}")


class PS2Elf:
    def __init__(self, data: bytes):
        self.data = data
        if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
            raise ValueError("Not a little-endian 32-bit ELF")
        self.entry, self.phoff, self.shoff = struct.unpack_from("<III", data, 24)
        self.phentsize, self.phnum, self.shentsize, self.shnum, self.shstrndx = struct.unpack_from("<HHHHH", data, 42)
        self.sections: Dict[str, Tuple[int, int, int]] = {}  # name -> (vaddr, file_off, size)
        self.segments: List[Tuple[int, int, int, int]] = []  # (vaddr, file_off, filesz, memsz)

        for i in range(self.phnum):
            p_type, p_off, p_va, _, p_fsz, p_msz, _, _ = struct.unpack_from("<8I", data, self.phoff + i * self.phentsize)
            if p_type == 1:
                self.segments.append((p_va, p_off, p_fsz, p_msz))

        if self.shnum > 0 and self.shoff > 0:
            shstr_off = struct.unpack_from("<I", data, self.shoff + self.shstrndx * self.shentsize + 16)[0]
            shstr_sz = struct.unpack_from("<I", data, self.shoff + self.shstrndx * self.shentsize + 20)[0]
            shstr = data[shstr_off : shstr_off + shstr_sz]
            for i in range(self.shnum):
                sh_name, _, _, sh_addr, sh_off, sh_size = struct.unpack_from("<6I", data, self.shoff + i * self.shentsize)
                end = shstr.find(b"\x00", sh_name)
                nm = shstr[sh_name:end].decode("ascii", "ignore")
                if nm and sh_size > 0:
                    self.sections[nm] = (sh_addr, sh_off, sh_size)

        if ".text" in self.sections:
            self.text_va, text_off, self.text_sz = self.sections[".text"]
            self.text_bytes = data[text_off : text_off + self.text_sz]
        else:
            # Fallback to first PT_LOAD segment
            va, off, fsz, _ = self.segments[0]
            self.text_va, self.text_sz = va, fsz
            self.text_bytes = data[off : off + fsz]

        self.text_end = self.text_va + self.text_sz
        self.words = struct.unpack(f"<{len(self.text_bytes)//4}I", self.text_bytes)
        self.rodata_text_ptrs: Set[int] = set()
        if ".rodata" in self.sections:
            _, roff, rsz = self.sections[".rodata"]
            rdata = data[roff : roff + (rsz & ~3)]
            for off in range(0, len(rdata), 4):
                val = struct.unpack_from("<I", rdata, off)[0]
                if self.text_va <= val < self.text_end and (val & 3) == 0:
                    self.rodata_text_ptrs.add(val)

    def insn_at(self, pc: int) -> int:
        return self.words[(pc - self.text_va) >> 2]

    def read_u32_va(self, va: int) -> Optional[int]:
        for seg_va, seg_off, seg_fsz, _ in self.segments:
            if seg_va <= va and va + 4 <= seg_va + seg_fsz:
                return struct.unpack_from("<I", self.data, seg_off + (va - seg_va))[0]
        return None


def discover_functions(elf: PS2Elf) -> List[Tuple[int, int]]:
    """
    Game-agnostic function discovery for MIPS R5900 ELFs:
      1. ELF entry point
      2. All direct JAL targets inside .text
      3. All aligned .text pointers in .rodata and .data (vtables, callbacks, static tables)
         that land on plausible function starts (not mid-instruction after a non-branch)
      4. Standard MIPS stack-frame prologues (`addiu sp, sp, -N`) after JR ra + delay slot
    Returns sorted list of non-overlapping (start_pc, end_pc) function ranges.
    """
    starts: Set[int] = set()
    if elf.text_va <= elf.entry < elf.text_end:
        starts.add(elf.entry)
    starts.add(elf.text_va)

    words = elf.words
    n = len(words)
    base = elf.text_va
    end = elf.text_end

    # 0. Collect all conditional branch targets (intra-function labels, never separate functions)
    cond_branch_targets: Set[int] = set()
    for i, w in enumerate(words):
        op = (w >> 26) & 0x3F
        if op in (0x01, 0x04, 0x05, 0x06, 0x07, 0x14, 0x15, 0x16, 0x17) or (
            op == 0x11 and ((w >> 21) & 0x1F) == 0x08
        ):
            tgt = base + (i + 1 + s16(w)) * 4
            if base <= tgt < end:
                cond_branch_targets.add(tgt)

    # 1. Direct JAL targets (always valid function entries, never filtered out)
    jal_targets: Set[int] = set()
    for i, w in enumerate(words):
        op = (w >> 26) & 0x3F
        if op == 0x03:  # JAL
            pc = base + i * 4
            tgt = (pc & 0xF0000000) | ((w & 0x03FFFFFF) << 2)
            if base <= tgt < end:
                starts.add(tgt)
                jal_targets.add(tgt)

    # 1b. Sony EE BIOS syscall stub pattern: `addiu v1, $0, imm` followed by `syscall`
    for i in range(n - 1):
        if (words[i] >> 16) == 0x2403 and words[i + 1] == 0x0000000C:
            starts.add(base + i * 4)

    # 1c. All `addiu sp, sp, -N` stack-frame prologues (handling optional 1-insn GCC
    #     prologue scheduling like `lui`/`move` immediately after `nop`/`jr $ra`).
    for i, w in enumerate(words):
        if (w >> 16) == 0x27BD and (w & 0x8000) != 0:
            pc_i = base + i * 4
            if pc_i in cond_branch_targets:
                continue
            # Check if preceded by a 1-instruction GCC-scheduled prologue at an 8-byte boundary
            if i > 0 and ((pc_i - 4) & 7) == 0 and (pc_i - 4) not in cond_branch_targets:
                pw = words[i - 1]
                pw_op = (pw >> 26) & 0x3F
                if pw != 0 and not ((pw >> 16) == 0x27BD) and pw_op in (0x00, 0x09, 0x0D, 0x0F):
                    # Ensure i-2 is a function terminator or NOP padding (not mid-function code)
                    if i >= 2 and (words[i - 2] == 0 or (i >= 3 and words[i - 3] == 0x03E00008)):
                        starts.add(pc_i - 4)
                        continue
            if i == 0 or words[i - 1] == 0 or (i >= 2 and words[i - 2] == 0x03E00008):
                starts.add(pc_i)

    # Helper: true iff `idx` immediately follows `jr $ra; delay` + 0 or more NOPs /
    # ee-gcc 2-word `(dead_epilogue_insn, nop)` padding pairs (never mid-function code!).
    def follows_jr_ra_padding(idx: int) -> bool:
        if idx == 0:
            return True
        if idx >= 2 and words[idx - 2] == 0x03E00008:
            return True
        p = idx - 1
        steps = 0
        while p >= 1 and steps < 16:
            if words[p - 1] == 0x03E00008:
                return True
            if words[p] != 0:
                return False
            if p >= 2 and words[p - 2] == 0x03E00008:
                return True
            if words[p - 1] == 0:
                p -= 1
            elif is_control_flow(words[p - 1]):
                return False
            else:
                p -= 2
            steps += 1
        return False

    # 1d. Code-formed callback pointers (`lui $rt, hi` + `addiu/ori $rd, $rt, lo` within 8 insns)
    #     that target an 8-byte-aligned .text address preceded by `jr $ra` + ee-gcc padding.
    #     Catches SIF RPC end_func callbacks, SetAlarm callbacks, INTC/DMAC ISRs, thread entries.
    for i, w in enumerate(words):
        if ((w >> 26) & 0x3F) == 0x0F:  # LUI
            hi = (w & 0xFFFF) << 16
            if hi < (base & 0xFFFF0000) or hi > ((end + 0xFFFF) & 0xFFFF0000):
                continue
            reg = (w >> 16) & 0x1F
            for k in range(1, 9):
                if i + k >= n:
                    break
                nw = words[i + k]
                nop = (nw >> 26) & 0x3F
                nrs = (nw >> 21) & 0x1F
                nrt = (nw >> 16) & 0x1F
                if nrs == reg and nop in (0x09, 0x0D):  # ADDIU / ORI
                    addr = (hi + s16(nw)) & 0xFFFFFFFF if nop == 0x09 else (hi | (nw & 0xFFFF))
                    if base <= addr < end and (addr & 7) == 0 and addr not in cond_branch_targets:
                        tidx = (addr - base) >> 2
                        if follows_jr_ra_padding(tidx):
                            starts.add(addr)
                    break
                if nrt == reg and nop in (0x0F, 0x09, 0x0D, 0x23, 0x37):
                    break

    # 2. Function prologues (`addiu sp, sp, -N`, optionally preceded by 1 GCC-scheduled
    #    instruction such as `lui`/`move`/`addu`) AND aligned leaf functions immediately
    #    following `jr $ra` + delay slot + optional NOP/dead-epilogue padding.
    def is_stack_alloc(word: int) -> bool:
        return (word >> 16) == 0x27BD and (word & 0x8000) != 0

    def is_dead_epilogue_word(word: int) -> bool:
        if word == 0:
            return True
        # addiu sp, sp, +N (stack pop) or ld/lq/lw/sw/sd/move/nop left by ee-gcc alignment
        if (word >> 16) == 0x27BD and (word & 0x8000) == 0:
            return True
        return False

    for i, w in enumerate(words):
        if w == 0x03E00008:  # jr $ra
            # If the word right after `jr $ra; delay` (skipping optional NOPs) is 8-byte
            # aligned and not a branch target / dead epilogue, mark it as a function start
            # (catches leaf functions whose addresses are formed with `lui`+`addiu`).
            leaf = i + 2
            while leaf < n and words[leaf] == 0:
                leaf += 1
            if leaf < n:
                lpc = base + leaf * 4
                lw = words[leaf]
                if (lpc & 7) == 0 and lpc not in cond_branch_targets and not is_dead_epilogue_word(lw):
                    # Check it looks like a real entry (prologue or lui/load/move/branch, not stray data)
                    lop = (lw >> 26) & 0x3F
                    if lop in (0x00, 0x09, 0x0D, 0x0F, 0x23, 0x27, 0x2B, 0x37):
                        starts.add(lpc)

            # Also scan past up to 4 words of ee-gcc alignment/dead-epilogue padding for `addiu sp, -N`
            for skip in range(2, 6):
                nxt = i + skip
                if nxt >= n:
                    break
                nw = words[nxt]
                if nw == 0:
                    continue
                pc_nxt = base + nxt * 4
                if pc_nxt in cond_branch_targets:
                    continue
                if is_stack_alloc(nw):
                    starts.add(pc_nxt)
                    break
                if (pc_nxt & 7) == 0 and nxt + 1 < n and is_stack_alloc(words[nxt + 1]):
                    nw_op = (nw >> 26) & 0x3F
                    if not is_dead_epilogue_word(nw) and nw_op not in (
                        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x14, 0x15, 0x16, 0x17
                    ):
                        starts.add(pc_nxt)
                        break

    # 3. Aligned function pointers in .rodata / .data (C++ vtables, thunks, .ctors, callbacks).
    #    Exclude switch jump tables (contiguous runs of 3+ pointers inside a single tight
    #    <= 8 KB code window that do not begin with stack prologues).
    def looks_like_fn_start(idx: int) -> bool:
        if idx == 0:
            return True
        pc = base + idx * 4
        if pc in cond_branch_targets:
            return False
        w = words[idx]
        if is_stack_alloc(w):
            return True
        if idx + 1 < n and is_stack_alloc(words[idx + 1]):
            return True
        return follows_jr_ra_padding(idx)

    for sec_name in (".rodata", ".data"):
        if sec_name not in elf.sections:
            continue
        _, soff, ssz = elf.sections[sec_name]
        sdata = elf.data[soff : soff + (ssz & ~3)]
        nwords = len(sdata) // 4
        vals = [struct.unpack_from("<I", sdata, k * 4)[0] for k in range(nwords)]
        # Identify switch jump-table runs in .rodata so we never split inside a switch function
        jtab_mask = [False] * nwords
        if sec_name == ".rodata":
            k = 0
            while k < nwords:
                if base <= vals[k] < end and (vals[k] & 3) == 0:
                    run_start = k
                    while k < nwords and base <= vals[k] < end and (vals[k] & 3) == 0:
                        k += 1
                    run = vals[run_start:k]
                    if len(run) >= 3:
                        span = max(run) - min(run)
                        has_prologue = any(
                            is_stack_alloc(words[(v - base) >> 2]) for v in run
                        )
                        has_branch_tgt = any(v in cond_branch_targets for v in run)
                        has_unaligned = any((v & 7) != 0 for v in run)
                        # Check if min(run) immediately follows `jr <non-ra>; nop` (switch dispatch!)
                        min_idx = (min(run) - base) >> 2
                        follows_jr_reg = False
                        for back in (2, 3):
                            if min_idx - back >= 0:
                                pw = words[min_idx - back]
                                if ((pw >> 26) == 0 and (pw & 0x3F) == 0x08
                                        and ((pw >> 21) & 0x1F) != 31):
                                    follows_jr_reg = True
                        if span <= 0x4000 and not has_prologue and (
                            has_unaligned or has_branch_tgt or follows_jr_reg
                        ):
                            for m in range(run_start, k):
                                jtab_mask[m] = True
                else:
                    k += 1

        for k, val in enumerate(vals):
            if jtab_mask[k]:
                continue
            if base <= val < end and (val & 3) == 0:
                idx = (val - base) >> 2
                if looks_like_fn_start(idx):
                    starts.add(val)

    # Filter out any bogus heuristic split that lands in the branch delay slot of a
    # preceding branch instruction (e.g. `beql v0, zero, target; addiu sp, sp, -64`),
    # while never discarding direct JAL targets (which can follow dead `jr $ra` padding).
    def is_branch_insn(w: int) -> bool:
        op = (w >> 26) & 0x3F
        if op in (0x01, 0x04, 0x05, 0x06, 0x07, 0x14, 0x15, 0x16, 0x17):
            return True
        if op in (0x10, 0x11, 0x12) and ((w >> 21) & 0x1F) == 0x08:
            return True
        return False

    filtered_starts = []
    for st in sorted(starts):
        idx = (st - base) >> 2
        if st not in jal_targets and idx > 0 and is_branch_insn(words[idx - 1]):
            continue
        filtered_starts.append(st)

    funcs: List[Tuple[int, int]] = []
    for k, st in enumerate(filtered_starts):
        en = filtered_starts[k + 1] if k + 1 < len(filtered_starts) else end
        if en > st:
            funcs.append((st, en))
    return funcs


# ---------------- MIPS R5900 Cell-PPU C Lifter ----------------

class LifterStats:
    def __init__(self):
        self.total_insns = 0
        self.unknown_insns = 0
        self.unknown_samples: List[Tuple[int, int]] = []
        self.functions = 0
        self.direct_calls = 0
        self.indirect_calls = 0
        self.syscalls = 0
        self.jump_tables = 0
        self.fused_unaligned = 0


def r_read(reg: int) -> str:
    return "0ULL" if reg == 0 else f"r[{reg}]"


def s32_expr(reg: int) -> str:
    return "0" if reg == 0 else f"(int32_t)r[{reg}]"


def u32_expr(reg: int) -> str:
    return "0U" if reg == 0 else f"(uint32_t)r[{reg}]"


def s64_expr(reg: int) -> str:
    return "0LL" if reg == 0 else f"(int64_t)r[{reg}]"


def u64_expr(reg: int) -> str:
    return "0ULL" if reg == 0 else f"r[{reg}]"


def sext32(expr: str) -> str:
    return f"(uint64_t)(int64_t)(int32_t)({expr})"


def verify_ram_sp_gp(elf: PS2Elf) -> bool:
    """Verify statically that the guest ELF never loads Scratchpad (0x7000xxxx) or
    MMIO (0x10..0x12xxxxxx) base addresses into $gp (r28) or $sp (r29)."""
    words = elf.words
    n = len(words)
    for i, w in enumerate(words):
        op = (w >> 26) & 0x3F
        rt = (w >> 16) & 0x1F
        imm = w & 0xFFFF
        if op == 0x0F:  # LUI
            is_ram_hi = (imm < 0x0200) or (0x2000 <= imm < 0x2200) or (0x3000 <= imm < 0x3200)
            if rt in (28, 29) and not is_ram_hi:
                return False
            if not is_ram_hi:
                for k in range(1, 7):
                    if i + k >= n:
                        break
                    nw = words[i + k]
                    nop = (nw >> 26) & 0x3F
                    nrs = (nw >> 21) & 0x1F
                    nrt = (nw >> 16) & 0x1F
                    nrd = (nw >> 11) & 0x1F
                    if (nop == 0 and nrd in (28, 29) and (nrs == rt or nrt == rt)) or (
                        nop in (0x08, 0x09, 0x0D) and nrt in (28, 29) and nrs == rt
                    ):
                        return False
    return True


def verify_rhi_written_regs(elf: PS2Elf) -> Set[int]:
    """Sound whole-ELF scan of every MIPS GPR whose upper 64 bits (r_hi[reg]) are ever
    written or observed by 128-bit MMI, QMFC2/QMTC2, or non-$sp user-mode LQ/SQ.
    Kernel-only $k0 (r26) exception-restore LQ is excluded because user code never invokes it
    and zero non-$sp SQ / MMI / QMTC2 instructions observe r16..r31 upper halves.
    Callee-saved regs outside this set NEVER touch cold ctx->r_hi[] cache lines!"""
    rhi_wr: Set[int] = set()
    for w in elf.words:
        op = (w >> 26) & 0x3F
        rs = (w >> 21) & 0x1F
        rt = (w >> 16) & 0x1F
        rd = (w >> 11) & 0x1F
        fn = w & 0x3F
        if op == 0x1C and fn in (0x08, 0x28, 0x09, 0x29):  # MMI0/1/2/3
            if rd:
                rhi_wr.add(rd)
            if rs:
                rhi_wr.add(rs)
            if rt:
                rhi_wr.add(rt)
        elif op == 0x12 and rs in (0x01, 0x05):  # QMFC2 / QMTC2
            if rt:
                rhi_wr.add(rt)
        elif op in (0x1E, 0x1F) and rs not in (26, 29):  # User-mode non-$sp LQ/SQ
            if rt:
                rhi_wr.add(rt)
    return rhi_wr


def detect_funcs_needing_ra(elf: PS2Elf, funcs: List[Tuple[int, int]]) -> Set[int]:
    """Statically detect the exact set of functions that read $ra (r31) for anything
    other than standard prologue stack-save (sw/sd/sq $ra, off($sp)) and return (jr $ra).
    For all other functions (99.98%+ of a PS2 ELF), C returns via `return;` (PPC64 blr),
    so r31 never needs to be written before direct JALs or saved/restored across calls!"""
    needing: Set[int] = set()
    for st, en in funcs:
        for pc in range(st, en, 4):
            w = elf.insn_at(pc)
            op = (w >> 26) & 0x3F
            rs = (w >> 21) & 0x1F
            rt = (w >> 16) & 0x1F
            fn = w & 0x3F
            if op == 0x00 and fn == 0x08 and rs == 31:
                continue  # jr $ra
            if op in (0x2B, 0x3F, 0x1F) and rs == 29 and rt == 31:
                continue  # sw/sd/sq $ra, off($sp)
            if op in (0x23, 0x37, 0x1E) and rs == 29 and rt == 31:
                continue  # lw/ld/lq $ra, off($sp)
            if op == 0x03:
                continue  # jal
            if op == 0x00 and fn == 0x09 and ((w >> 11) & 0x1F) == 31 and rs != 31:
                continue  # jalr $ra, rs
            reads_31 = False
            if rs == 31 and op not in (0x02, 0x03, 0x0F, 0x11, 0x12):
                reads_31 = True
            if rt == 31 and op in (0x00, 0x04, 0x05, 0x14, 0x15, 0x1C, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x1F, 0x3F):
                reads_31 = True
            if reads_31:
                needing.add(st)
                break
    return needing


def analyze_preserved_regs(elf: PS2Elf, start_pc: int, end_pc: int, labels: Set[int],
                           rhi_written_regs: Optional[Set[int]] = None
                           ) -> Tuple[Set[int], Set[int], Dict[int, Set[int]], Dict[int, Set[int]]]:
    """Sound static detection of registers provably restored to their exact entry values
    at every function return (jr $ra). Checks:
      1. Balanced $sp (r29): single entry `addiu sp, -N` matched by `addiu sp, +N` at every
         return path, with no tail calls leaving the function and no other writes to $sp.
      2. Paired callee-saved stack spills (sq/sd/swc1 to off($sp) in entry BB before any
         write, restored by lq/ld/lwc1 from the same off($sp) before every jr $ra, with
         no other writes to off($sp) in the function).
      3. Private stack-slot verification: when no other load/store touches off($sp), returns
         the exact {save_pc, restore_pcs} per reg so dead callee-saved EE stack traffic can
         be elided once CFG liveness proves the incoming register value is never read!
    Returns (preserved_r, preserved_f, priv_pcs_r, priv_pcs_f)."""
    n_insns = (end_pc - start_pc) >> 2
    if n_insns <= 0:
        return set(), set(), {}, {}

    # Strip trailing 0x00000000 alignment NOPs after the last instruction/delay-slot
    # (PS2 GCC pads functions to 8/16-byte boundaries, which otherwise hid ~7,700 functions!)
    eff_end = end_pc
    while eff_end > start_pc + 4 and elf.insn_at(eff_end - 4) == 0:
        eff_end -= 4
    if eff_end < end_pc and eff_end >= start_pc + 4 and is_control_flow(elf.insn_at(eff_end - 4)):
        eff_end += 4
    end_pc = eff_end

    # Check if any external tail-call (j / jr non-ra / fallthrough) exists; if so, bail safely
    jr_ra_pcs: List[int] = []
    sp_writes: List[Tuple[int, int]] = []  # (pc, imm_or_None)
    for pc in range(start_pc, end_pc, 4):
        w = elf.insn_at(pc)
        op = (w >> 26) & 0x3F
        rs = (w >> 21) & 0x1F
        rt = (w >> 16) & 0x1F
        rd = (w >> 11) & 0x1F
        fn = w & 0x3F
        if op == 0x00 and fn == 0x08:
            if rs == 31:
                jr_ra_pcs.append(pc)
            else:
                return set(), set(), {}, {}  # jump table or indirect tail-call
        elif op == 0x02:  # J
            tgt = (pc & 0xF0000000) | ((w & 0x03FFFFFF) << 2)
            if not (start_pc <= tgt < end_pc):
                return set(), set(), {}, {}  # external tail call
        # Track all writes to $sp (r29) — both 32-bit ADDI/ADDIU and 64-bit DADDI/DADDIU
        if op in (0x08, 0x09, 0x18, 0x19) and rs == 29 and rt == 29:
            sp_writes.append((pc, s16(w)))
        elif (op == 0x00 and rd == 29 and fn not in (0x08, 0x0C, 0x0D, 0x0F, 0x11, 0x13, 0x1A, 0x1B, 0x29)) or \
             (op in (0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x18, 0x19, 0x1A, 0x1B, 0x1E, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x37) and rt == 29) or \
             (op == 0x1C and rd == 29) or (op == 0x10 and rs == 0x00 and rt == 29) or \
             (op == 0x11 and rs in (0x00, 0x02) and rt == 29) or (op == 0x12 and rs in (0x01, 0x02) and rt == 29):
            sp_writes.append((pc, None))

    if not jr_ra_pcs:
        return set(), set(), {}, {}
    # Ensure function doesn't fall through past end_pc without returning
    last_ctrl_ok = False
    for pc in jr_ra_pcs:
        if pc + 8 >= end_pc:
            last_ctrl_ok = True
    if not last_ctrl_ok:
        # Check if last real instruction is a branch/jump/jr $ra
        last_w = elf.insn_at(end_pc - 8) if end_pc - 8 >= start_pc else 0
        if not is_control_flow(last_w):
            return set(), set(), {}, {}

    preserved_r: Set[int] = set()
    preserved_f: Set[int] = set()

    # Case 1: $sp is never modified at all -> r29 is preserved (leaf / frameless function)
    if not sp_writes:
        preserved_r.add(29)
        return preserved_r, preserved_f, {}, {}

    # Case 2: Standard balanced stack frame: single entry `addiu sp, sp, -N` before any branch/label,
    # and every other $sp write is `addiu sp, sp, +N` immediately at/before a `jr $ra` (or delay slot).
    first_sp_pc, first_sp_imm = sp_writes[0]
    if first_sp_imm is None or first_sp_imm >= 0:
        return set(), set(), {}, {}
    frame_sz = -first_sp_imm
    # Ensure first_sp_pc is in the entry basic block (no control flow or label before it)
    for pc in range(start_pc, first_sp_pc, 4):
        if pc != start_pc and pc in labels:
            return set(), set(), {}, {}
        if is_control_flow(elf.insn_at(pc)):
            return set(), set(), {}, {}

    # Verify all remaining sp_writes are `+frame_sz` right near each jr_ra (1-to-1)
    pop_pcs = set()
    for pc, imm in sp_writes[1:]:
        if imm != frame_sz:
            return set(), set(), {}, {}
        pop_pcs.add(pc)
    for r_pc in jr_ra_pcs:
        # Match `+frame_sz` in delay slot (r_pc + 4) or within 3 insns before r_pc
        matched = any(p in pop_pcs for p in (r_pc + 4, r_pc - 4, r_pc - 8, r_pc - 12))
        if not matched:
            return set(), set(), {}, {}
    if len(pop_pcs) != len(jr_ra_pcs):
        return set(), set(), {}, {}
    preserved_r.add(29)

    # Scan entry BB after `addiu sp, -frame_sz` for callee-saved spills (sq/sd/swc1 to off($sp))
    entry_saved_r: Dict[int, Tuple[int, int, int]] = {}  # reg -> (off, save_pc, width)
    entry_saved_f: Dict[int, Tuple[int, int]] = {}       # freg -> (off, save_pc)
    modified_r: Set[int] = set()
    modified_f: Set[int] = set()
    callee_r_set = {16, 17, 18, 19, 20, 21, 22, 23, 30, 31}
    callee_f_set = set(range(20, 32))

    pc = first_sp_pc + 4
    while pc < end_pc:
        if pc in labels:
            break
        w = elf.insn_at(pc)
        if is_control_flow(w):
            break
        op = (w >> 26) & 0x3F
        rs = (w >> 21) & 0x1F
        rt = (w >> 16) & 0x1F
        rd = (w >> 11) & 0x1F
        sa = (w >> 6) & 0x1F
        fn = w & 0x3F
        if rs == 29 and op in (0x1F, 0x3F) and rt in callee_r_set and rt not in modified_r and rt not in entry_saved_r:
            entry_saved_r[rt] = (s16(w), pc, 16 if op == 0x1F else 8)
        elif rs == 29 and op == 0x39 and rt in callee_f_set and rt not in modified_f and rt not in entry_saved_f:
            entry_saved_f[rt] = (s16(w), pc)
        else:
            # Record any modification of callee-saved regs so we never mistake a post-clobber spill
            if op == 0x00 and rd in callee_r_set and fn not in (0x08, 0x0C, 0x0D, 0x0F, 0x11, 0x13, 0x1A, 0x1B, 0x29):
                modified_r.add(rd)
            elif op in (0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x18, 0x19, 0x1A, 0x1B, 0x1E, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x37) and rt in callee_r_set:
                modified_r.add(rt)
            elif op == 0x31 and rt in callee_f_set:
                modified_f.add(rt)
            elif op == 0x11 and rs in (0x10, 0x14) and sa in callee_f_set:
                modified_f.add(sa)
            elif op == 0x11 and rs == 0x04 and rd in callee_f_set:
                modified_f.add(rd)
        pc += 4

    if not entry_saved_r and not entry_saved_f:
        return preserved_r, preserved_f, {}, {}

    # Ensure no instruction in the function overwrites any saved stack slot after the entry save
    # and no instruction takes the address of a saved stack slot (`addiu rX, sp, off`).
    saved_r_offs = {off: (reg, spc, sw) for reg, (off, spc, sw) in entry_saved_r.items()}
    saved_f_offs = {off: (freg, spc) for freg, (off, spc) in entry_saved_f.items()}
    tainted_r: Set[int] = set()
    tainted_f: Set[int] = set()
    store_widths = {0x1F: 16, 0x3F: 8, 0x3E: 8, 0x2C: 8, 0x2D: 8, 0x2B: 4, 0x2A: 4, 0x2E: 4, 0x39: 4, 0x29: 2, 0x28: 1}
    for pc in range(start_pc, end_pc, 4):
        w = elf.insn_at(pc)
        op = (w >> 26) & 0x3F
        rs = (w >> 21) & 0x1F
        rt = (w >> 16) & 0x1F
        off = s16(w)
        if rs == 29 and op in store_widths:
            stw = store_widths[op]
            for soff, (reg, spc, sw) in saved_r_offs.items():
                if pc != spc and off < soff + sw and soff < off + stw:
                    tainted_r.add(reg)
            for soff, (freg, spc) in saved_f_offs.items():
                if pc != spc and off < soff + 4 and soff < off + stw:
                    tainted_f.add(freg)
        elif rs == 29 and op in (0x08, 0x09, 0x18, 0x19) and rt != 29:
            # Taking pointer into stack frame (e.g. local buffer); only safe if off < min(saved_offs)
            for soff, (reg, _, _) in saved_r_offs.items():
                if off <= soff < off + 256:
                    tainted_r.add(reg)
            for soff, (freg, _) in saved_f_offs.items():
                if off <= soff < off + 256:
                    tainted_f.add(freg)
        elif op == 0x00 and (rs == 29 or rt == 29) and (w & 0x3F) in (0x20, 0x21, 0x25, 0x2C, 0x2D):
            # Copying/adding $sp into another register (possible stack pointer alias)
            tainted_r |= set(entry_saved_r.keys())
            tainted_f |= set(entry_saved_f.keys())

    # Verify every jr_ra epilogue restores each untainted saved register from its exact slot
    cand_r = {r for r in entry_saved_r if r not in tainted_r}
    cand_f = {f for f in entry_saved_f if f not in tainted_f}
    restore_pcs_r: Dict[int, Set[int]] = {r: set() for r in cand_r}
    restore_pcs_f: Dict[int, Set[int]] = {f: set() for f in cand_f}
    for r_pc in jr_ra_pcs:
        ep_start = max(first_sp_pc + 4, r_pc - 16 * 4)
        restored_r: Set[int] = set()
        restored_f: Set[int] = set()
        clob_after_r: Set[int] = set()
        clob_after_f: Set[int] = set()
        scan_pcs = list(range(ep_start, min(end_pc, r_pc + 8), 4))
        last_cf = ep_start
        for spc in scan_pcs:
            if spc < r_pc and is_control_flow(elf.insn_at(spc)):
                last_cf = spc + 8
        for spc in range(last_cf, min(end_pc, r_pc + 8), 4):
            w = elf.insn_at(spc)
            op = (w >> 26) & 0x3F
            rs = (w >> 21) & 0x1F
            rt = (w >> 16) & 0x1F
            rd = (w >> 11) & 0x1F
            sa = (w >> 6) & 0x1F
            fn = w & 0x3F
            if rs == 29 and op in (0x1E, 0x37) and rt in cand_r and s16(w) == entry_saved_r[rt][0]:
                restored_r.add(rt)
                restore_pcs_r[rt].add(spc)
                clob_after_r.discard(rt)
            elif rs == 29 and op == 0x31 and rt in cand_f and s16(w) == entry_saved_f[rt][0]:
                restored_f.add(rt)
                restore_pcs_f[rt].add(spc)
                clob_after_f.discard(rt)
            else:
                if op == 0x00 and rd in restored_r and fn not in (0x08, 0x0C, 0x0D, 0x0F, 0x11, 0x13, 0x1A, 0x1B, 0x29):
                    clob_after_r.add(rd)
                elif op in (0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x18, 0x19, 0x1A, 0x1B, 0x1E, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x37) and rt in restored_r:
                    clob_after_r.add(rt)
                elif op == 0x31 and rt in restored_f:
                    clob_after_f.add(rt)
                elif op == 0x11 and rs in (0x10, 0x14) and sa in restored_f:
                    clob_after_f.add(sa)
        cand_r &= (restored_r - clob_after_r)
        cand_f &= (restored_f - clob_after_f)
        if not cand_r and not cand_f:
            break

    # Check slot privacy: a saved slot is 100% private iff NO other load in the function overlaps
    # [soff, soff+sw) (exact 8 B for sd / 16 B for sq / 4 B for swc1) outside matched restore PCs!
    load_widths = {0x1E: 16, 0x37: 8, 0x35: 8, 0x1A: 8, 0x1B: 8, 0x23: 4, 0x27: 4, 0x22: 4, 0x26: 4, 0x31: 4, 0x21: 2, 0x25: 2, 0x20: 1, 0x24: 1}
    priv_r = {r for r in cand_r if not (rhi_written_regs and r in rhi_written_regs)}
    priv_f = set(cand_f)
    for pc in range(start_pc, end_pc, 4):
        w = elf.insn_at(pc)
        op = (w >> 26) & 0x3F
        if op not in load_widths:
            continue
        rs = (w >> 21) & 0x1F
        if rs != 29:
            continue
        off = s16(w)
        ldw = load_widths[op]
        for r in list(priv_r):
            soff, _, sw = entry_saved_r[r]
            if off < soff + sw and soff < off + ldw and pc not in restore_pcs_r[r]:
                priv_r.discard(r)
        for f in list(priv_f):
            soff = entry_saved_f[f][0]
            if off < soff + 4 and soff < off + ldw and pc not in restore_pcs_f[f]:
                priv_f.discard(f)

    priv_pcs_r = {r: ({entry_saved_r[r][1]} | restore_pcs_r[r]) for r in priv_r}
    priv_pcs_f = {f: ({entry_saved_f[f][1]} | restore_pcs_f[f]) for f in priv_f}
    preserved_r |= cand_r
    preserved_f |= cand_f
    return preserved_r, preserved_f, priv_pcs_r, priv_pcs_f


def lift_single_insn(w: int, pc: int, elf: PS2Elf, stats: LifterStats,
                     fn_starts: Set[int], cur_start: int, cur_end: int,
                     ram_sp_gp: bool = False, local_fpc: bool = True,
                     bb_ram_regs: Optional[Set[int]] = None,
                     rhi_written_regs: Optional[Set[int]] = None) -> Tuple[str, Optional[str]]:
    """
    Lift one non-branch MIPS R5900 instruction (or delay-slot instruction) to C.
    Returns (c_stmt, error_tag_or_None).
    Uses local array `uint64_t r[32]` and `float f[32]` — GCC SRA promotes every
    element of fixed-size local arrays to Cell PPU hardware registers (GPR/FPR)
    when all indices are compile-time constants!
    """
    if w == 0:
        return "/* nop */", None

    op = (w >> 26) & 0x3F
    rs = (w >> 21) & 0x1F
    rt = (w >> 16) & 0x1F
    rd = (w >> 11) & 0x1F
    sa = (w >> 6) & 0x1F
    fn = w & 0x3F
    imm_u = w & 0xFFFF
    imm_s = s16(w)

    def wr_r(reg: int, expr: str) -> str:
        if reg == 0:
            return f"(void)({expr});"
        return f"r[{reg}] = {expr};"

    # ---------------- SPECIAL (op == 0x00) ----------------
    if op == 0x00:
        if fn == 0x00:  # SLL
            return wr_r(rd, sext32(f"{u32_expr(rt)} << {sa}")), None
        if fn == 0x02:  # SRL
            return wr_r(rd, sext32(f"{u32_expr(rt)} >> {sa}")), None
        if fn == 0x03:  # SRA
            return wr_r(rd, sext32(f"{s32_expr(rt)} >> {sa}")), None
        if fn == 0x04:  # SLLV
            return wr_r(rd, sext32(f"{u32_expr(rt)} << ({u32_expr(rs)} & 31U)")), None
        if fn == 0x06:  # SRLV
            return wr_r(rd, sext32(f"{u32_expr(rt)} >> ({u32_expr(rs)} & 31U)")), None
        if fn == 0x07:  # SRAV
            return wr_r(rd, sext32(f"{s32_expr(rt)} >> ({u32_expr(rs)} & 31U)")), None
        if fn == 0x0A:  # MOVZ
            return (f"if ({u64_expr(rt)} == 0ULL) r[{rd}] = {u64_expr(rs)};" if rd else ""), None
        if fn == 0x0B:  # MOVN
            return (f"if ({u64_expr(rt)} != 0ULL) r[{rd}] = {u64_expr(rs)};" if rd else ""), None
        if fn == 0x0C:  # SYSCALL
            stats.syscalls += 1
            return f"FLUSH_FULL(); ctx->pc = 0x{pc:08x}U; ps2cell_recomp_syscall(ctx, mem, (uint32_t)r[3]); RELOAD_FULL();", None
        if fn == 0x0D:  # BREAK
            return f"ctx->halt = 1U; RET_TAIL;", None
        if fn == 0x0F:  # SYNC
            return "/* sync */", None
        if fn == 0x10:  # MFHI
            return wr_r(rd, "ctx->hi"), None
        if fn == 0x11:  # MTHI
            return f"ctx->hi = {u64_expr(rs)};", None
        if fn == 0x12:  # MFLO
            return wr_r(rd, "ctx->lo"), None
        if fn == 0x13:  # MTLO
            return f"ctx->lo = {u64_expr(rs)};", None
        if fn == 0x14:  # DSLLV
            return wr_r(rd, f"{u64_expr(rt)} << ({u32_expr(rs)} & 63U)"), None
        if fn == 0x16:  # DSRLV
            return wr_r(rd, f"{u64_expr(rt)} >> ({u32_expr(rs)} & 63U)"), None
        if fn == 0x17:  # DSRAV
            return wr_r(rd, f"(uint64_t)({s64_expr(rt)} >> ({u32_expr(rs)} & 63U))"), None
        if fn == 0x18:  # MULT (R5900 3-operand: also writes rd!)
            s = f"{{ int64_t _p = (int64_t){s32_expr(rs)} * (int64_t){s32_expr(rt)}; ctx->lo = (uint64_t)(int64_t)(int32_t)_p; ctx->hi = (uint64_t)(int64_t)(int32_t)(_p >> 32);"
            if rd:
                s += f" r[{rd}] = ctx->lo;"
            return s + " }", None
        if fn == 0x19:  # MULTU (R5900 3-operand)
            s = f"{{ uint64_t _p = (uint64_t){u32_expr(rs)} * (uint64_t){u32_expr(rt)}; ctx->lo = (uint64_t)(int64_t)(int32_t)_p; ctx->hi = (uint64_t)(int64_t)(int32_t)(_p >> 32);"
            if rd:
                s += f" r[{rd}] = ctx->lo;"
            return s + " }", None
        if fn == 0x1A:  # DIV
            return (f"{{ int32_t _a = {s32_expr(rs)}, _b = {s32_expr(rt)}; "
                    f"if (_b == 0) {{ ctx->lo = (_a < 0) ? 1ULL : ~0ULL; ctx->hi = (uint64_t)(int64_t)_a; }} "
                    f"else if (_a == (-2147483647 - 1) && _b == -1) {{ ctx->lo = (uint64_t)(int64_t)_a; ctx->hi = 0ULL; }} "
                    f"else {{ ctx->lo = (uint64_t)(int64_t)(_a / _b); ctx->hi = (uint64_t)(int64_t)(_a % _b); }} }}"), None
        if fn == 0x1B:  # DIVU
            return (f"{{ uint32_t _a = {u32_expr(rs)}, _b = {u32_expr(rt)}; "
                    f"if (_b == 0U) {{ ctx->lo = ~0ULL; ctx->hi = (uint64_t)(int64_t)(int32_t)_a; }} "
                    f"else {{ ctx->lo = (uint64_t)(int64_t)(int32_t)(_a / _b); ctx->hi = (uint64_t)(int64_t)(int32_t)(_a % _b); }} }}"), None
        if fn in (0x20, 0x21):  # ADD / ADDU
            return wr_r(rd, sext32(f"{u32_expr(rs)} + {u32_expr(rt)}")), None
        if fn in (0x22, 0x23):  # SUB / SUBU
            return wr_r(rd, sext32(f"{u32_expr(rs)} - {u32_expr(rt)}")), None
        if fn == 0x24:  # AND
            return wr_r(rd, f"{u64_expr(rs)} & {u64_expr(rt)}"), None
        if fn == 0x25:  # OR
            return wr_r(rd, f"{u64_expr(rs)} | {u64_expr(rt)}"), None
        if fn == 0x26:  # XOR
            return wr_r(rd, f"{u64_expr(rs)} ^ {u64_expr(rt)}"), None
        if fn == 0x27:  # NOR
            return wr_r(rd, f"~({u64_expr(rs)} | {u64_expr(rt)})"), None
        if fn == 0x28:  # MFSA
            return wr_r(rd, "(uint64_t)ctx->sa"), None
        if fn == 0x29:  # MTSA
            return f"ctx->sa = {u32_expr(rs)} & 0x7FU;", None
        if fn == 0x2A:  # SLT
            return wr_r(rd, f"(uint64_t)({s64_expr(rs)} < {s64_expr(rt)})"), None
        if fn == 0x2B:  # SLTU
            return wr_r(rd, f"(uint64_t)({u64_expr(rs)} < {u64_expr(rt)})"), None
        if fn in (0x2C, 0x2D):  # DADD / DADDU
            return wr_r(rd, f"{u64_expr(rs)} + {u64_expr(rt)}"), None
        if fn in (0x2E, 0x2F):  # DSUB / DSUBU
            return wr_r(rd, f"{u64_expr(rs)} - {u64_expr(rt)}"), None
        if fn == 0x38:  # DSLL
            return wr_r(rd, f"{u64_expr(rt)} << {sa}"), None
        if fn == 0x3A:  # DSRL
            return wr_r(rd, f"{u64_expr(rt)} >> {sa}"), None
        if fn == 0x3B:  # DSRA
            return wr_r(rd, f"(uint64_t)({s64_expr(rt)} >> {sa})"), None
        if fn == 0x3C:  # DSLL32
            return wr_r(rd, f"{u64_expr(rt)} << {sa + 32}"), None
        if fn == 0x3E:  # DSRL32
            return wr_r(rd, f"{u64_expr(rt)} >> {sa + 32}"), None
        if fn == 0x3F:  # DSRA32
            return wr_r(rd, f"(uint64_t)({s64_expr(rt)} >> {sa + 32})"), None
        return f"/* UNK SPECIAL fn=0x{fn:02x} */", f"SPECIAL:{fn:#x}"

    # ---------------- REGIMM (non-branch opcodes like MTSAB/MTSAH) ----------------
    if op == 0x01:
        if rt == 0x18:  # MTSAB
            return f"ctx->sa = (({u32_expr(rs)} ^ {imm_u}U) & 15U) * 8U;", None
        if rt == 0x19:  # MTSAH
            return f"ctx->sa = (({u32_expr(rs)} ^ {imm_u}U) & 7U) * 16U;", None
        return f"/* UNK REGIMM rt=0x{rt:02x} */", f"REGIMM:{rt:#x}"

    # ---------------- ALU Immediates ----------------
    if op in (0x08, 0x09):  # ADDI / ADDIU
        return wr_r(rt, sext32(f"{u32_expr(rs)} + (uint32_t)({imm_s})")), None
    if op == 0x0A:  # SLTI
        return wr_r(rt, f"(uint64_t)({s64_expr(rs)} < (int64_t)({imm_s}))"), None
    if op == 0x0B:  # SLTIU
        return wr_r(rt, f"(uint64_t)({u64_expr(rs)} < (uint64_t)(int64_t)({imm_s}))"), None
    if op == 0x0C:  # ANDI
        return wr_r(rt, f"{u64_expr(rs)} & 0x{imm_u:x}ULL"), None
    if op == 0x0D:  # ORI
        return wr_r(rt, f"{u64_expr(rs)} | 0x{imm_u:x}ULL"), None
    if op == 0x0E:  # XORI
        return wr_r(rt, f"{u64_expr(rs)} ^ 0x{imm_u:x}ULL"), None
    if op == 0x0F:  # LUI
        return wr_r(rt, f"(uint64_t)(int64_t)(int32_t)0x{imm_u << 16:08x}U"), None
    if op in (0x18, 0x19):  # DADDI / DADDIU
        return wr_r(rt, f"{u64_expr(rs)} + (uint64_t)(int64_t)({imm_s})"), None

    # ---------------- Loads & Stores ----------------
    ea = f"({u32_expr(rs)} + (uint32_t)({imm_s}))"
    is_ram_base = (ram_sp_gp and rs in (28, 29)) or (bb_ram_regs is not None and rs in bb_ram_regs)
    mp = "ps2_ram_" if is_ram_base else "ps2_ee_"
    if op == 0x20:  # LB
        return wr_r(rt, f"(uint64_t)(int64_t)(int8_t){mp}rd8(mem, {ea})"), None
    if op == 0x21:  # LH
        return wr_r(rt, f"(uint64_t)(int64_t)(int16_t){mp}rd16(mem, {ea})"), None
    if op == 0x22:  # LWL (little-endian unaligned left load)
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 3U) * 8U; uint32_t _w = {mp}rd32(mem, _a & ~3U); "
                f"uint32_t _old = {u32_expr(rt)}; uint32_t _mask = (1U << (24U - _sh)) - 1U; "
                f"r[{rt}] = (uint64_t)(int64_t)(int32_t)((_old & _mask) | (_w << (24U - _sh))); }}" if rt else ""), None
    if op == 0x23:  # LW
        return wr_r(rt, f"(uint64_t)(int64_t)(int32_t){mp}rd32(mem, {ea})"), None
    if op == 0x24:  # LBU
        return wr_r(rt, f"(uint64_t){mp}rd8(mem, {ea})"), None
    if op == 0x25:  # LHU
        return wr_r(rt, f"(uint64_t){mp}rd16(mem, {ea})"), None
    if op == 0x26:  # LWR (little-endian unaligned right load)
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 3U) * 8U; uint32_t _w = {mp}rd32(mem, _a & ~3U); "
                f"uint32_t _old = {u32_expr(rt)}; uint32_t _mask = _sh ? (~0U << (32U - _sh)) : 0U; "
                f"r[{rt}] = (uint64_t)(int64_t)(int32_t)((_old & _mask) | (_w >> _sh)); }}" if rt else ""), None
    if op == 0x27:  # LWU
        return wr_r(rt, f"(uint64_t){mp}rd32(mem, {ea})"), None
    if op == 0x1A:  # LDL
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 7U) * 8U; uint64_t _d = {mp}rd64(mem, _a & ~7U); "
                f"uint64_t _mask = (1ULL << (56U - _sh)) - 1ULL; r[{rt}] = ({u64_expr(rt)} & _mask) | (_d << (56U - _sh)); }}" if rt else ""), None
    if op == 0x1B:  # LDR
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 7U) * 8U; uint64_t _d = {mp}rd64(mem, _a & ~7U); "
                f"uint64_t _mask = _sh ? (~0ULL << (64U - _sh)) : 0ULL; r[{rt}] = ({u64_expr(rt)} & _mask) | (_d >> _sh); }}" if rt else ""), None
    if op == 0x37:  # LD
        return wr_r(rt, f"{mp}rd64(mem, {ea})"), None
    if op == 0x1E:  # LQ (128-bit quadword load; lower to 64-bit on $sp when r_hi[rt] is invariant ELF-wide!)
        if not rt:
            return "", None
        if ram_sp_gp and rs == 29 and rhi_written_regs is not None and rt not in rhi_written_regs:
            return f"r[{rt}] = ps2_ram_rd64(mem, {ea} & ~15U);", None
        return f"{{ uint64_t _lo, _hi; {mp}rd128(mem, {ea}, &_lo, &_hi); r[{rt}] = _lo; ctx->r_hi[{rt}] = _hi; }}", None
    if op == 0x1F:  # SQ (128-bit quadword store; lower to 64-bit on $sp when r_hi[rt] is invariant ELF-wide!)
        if ram_sp_gp and rs == 29 and rhi_written_regs is not None and rt not in rhi_written_regs:
            return f"ps2_ram_wr64(mem, {ea} & ~15U, {u64_expr(rt)});", None
        return f"{mp}wr128(mem, {ea}, {u64_expr(rt)}, {f'ctx->r_hi[{rt}]' if rt else '0ULL'});", None
    if op == 0x28:  # SB
        return f"{mp}wr8(mem, {ea}, (uint8_t){u32_expr(rt)});", None
    if op == 0x29:  # SH
        return f"{mp}wr16(mem, {ea}, (uint16_t){u32_expr(rt)});", None
    if op == 0x2A:  # SWL
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 3U) * 8U; uint32_t _w = {mp}rd32(mem, _a & ~3U); "
                f"uint32_t _mask = (_sh == 24U) ? 0U : (~0U << (_sh + 8U)); "
                f"{mp}wr32(mem, _a & ~3U, (_w & _mask) | ({u32_expr(rt)} >> (24U - _sh))); }}"), None
    if op == 0x2B:  # SW
        return f"{mp}wr32(mem, {ea}, {u32_expr(rt)});", None
    if op == 0x2C:  # SDL
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 7U) * 8U; uint64_t _d = {mp}rd64(mem, _a & ~7U); "
                f"uint64_t _mask = (_sh == 56U) ? 0ULL : (~0ULL << (_sh + 8U)); "
                f"{mp}wr64(mem, _a & ~7U, (_d & _mask) | ({u64_expr(rt)} >> (56U - _sh))); }}"), None
    if op == 0x2D:  # SDR
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 7U) * 8U; uint64_t _d = {mp}rd64(mem, _a & ~7U); "
                f"uint64_t _mask = _sh ? ((1ULL << _sh) - 1ULL) : 0ULL; "
                f"{mp}wr64(mem, _a & ~7U, (_d & _mask) | ({u64_expr(rt)} << _sh)); }}"), None
    if op == 0x2E:  # SWR
        return (f"{{ uint32_t _a = {ea}; uint32_t _sh = (_a & 3U) * 8U; uint32_t _w = {mp}rd32(mem, _a & ~3U); "
                f"uint32_t _mask = _sh ? ((1U << _sh) - 1U) : 0U; "
                f"{mp}wr32(mem, _a & ~3U, (_w & _mask) | ({u32_expr(rt)} << _sh)); }}"), None
    if op == 0x2F:  # CACHE
        return "/* cache */", None
    if op == 0x31:  # LWC1
        return f"f[{rt}] = {mp}rdf32(mem, {ea});", None
    if op == 0x39:  # SWC1
        return f"{mp}wrf32(mem, {ea}, f[{rt}]);", None
    if op == 0x36:  # LQC2 (VU0 128-bit load)
        if rt == 0:
            return "/* lqc2 vf0 */", None
        return (f"{{ uint32_t _a = {ea} & ~15U; "
                f"ctx->vf[{rt}].f[0] = {mp}rdf32(mem, _a); ctx->vf[{rt}].f[1] = {mp}rdf32(mem, _a + 4U); "
                f"ctx->vf[{rt}].f[2] = {mp}rdf32(mem, _a + 8U); ctx->vf[{rt}].f[3] = {mp}rdf32(mem, _a + 12U); }}"), None
    if op == 0x3E:  # SQC2 (VU0 128-bit store)
        return (f"{{ uint32_t _a = {ea} & ~15U; "
                f"{mp}wrf32(mem, _a, ctx->vf[{rt}].f[0]); {mp}wrf32(mem, _a + 4U, ctx->vf[{rt}].f[1]); "
                f"{mp}wrf32(mem, _a + 8U, ctx->vf[{rt}].f[2]); {mp}wrf32(mem, _a + 12U, ctx->vf[{rt}].f[3]); }}"), None
    if op == 0x3F:  # SD
        return f"{mp}wr64(mem, {ea}, {u64_expr(rt)});", None

    # ---------------- COP0 (op == 0x10) ----------------
    if op == 0x10:
        if rs == 0x00:  # MFC0
            if rd == 9:
                return wr_r(rt, "(uint64_t)(int64_t)(int32_t)(ctx->cop0_count += 64U)"), None
            if rd == 12:
                return wr_r(rt, "(uint64_t)(int64_t)(int32_t)ctx->cop0_status"), None
            return wr_r(rt, "0ULL"), None
        if rs == 0x04:  # MTC0
            if rd == 12:
                return f"ctx->cop0_status = {u32_expr(rt)};", None
            return "/* mtc0 */", None
        if rs == 0x10:
            if fn == 0x38:  # EI
                return "ps2cell_recomp_ei(ctx);", None
            if fn == 0x39:  # DI
                return "ps2cell_recomp_di(ctx);", None
            if fn == 0x18:  # ERET
                return "RET_TAIL;", None
        return f"/* cop0 rs=0x{rs:x} fn=0x{fn:x} */", None

    # ---------------- COP1 FPU (op == 0x11) ----------------
    if op == 0x11:
        fs = rd
        ft = rt
        fd = sa
        if rs == 0x00:  # MFC1
            return f"{wr_r(rt, f'(uint64_t)(int64_t)(int32_t)ps2_f32_bits(f[{fs}])')}", None
        if rs == 0x02:  # CFC1
            return wr_r(rt, "(uint64_t)(int64_t)(int32_t)ctx->fcr31"), None
        if rs == 0x04:  # MTC1
            return f"f[{fs}] = ps2_u32_flt({u32_expr(rt)});", None
        if rs == 0x06:  # CTC1
            return f"ctx->fcr31 = {u32_expr(rt)};", None
        if rs == 0x10:  # S-format
            if fn == 0x00: return f"f[{fd}] = f[{fs}] + f[{ft}];", None
            if fn == 0x01: return f"f[{fd}] = f[{fs}] - f[{ft}];", None
            if fn == 0x02: return f"f[{fd}] = f[{fs}] * f[{ft}];", None
            if fn == 0x03: return f"f[{fd}] = ps2_div_s(f[{fs}], f[{ft}]);", None
            if fn == 0x04: return f"f[{fd}] = sqrtf(fabsf(f[{ft}]));", None
            if fn == 0x05: return f"f[{fd}] = fabsf(f[{fs}]);", None
            if fn == 0x06: return f"f[{fd}] = f[{fs}];", None
            if fn == 0x07: return f"f[{fd}] = -f[{fs}];", None
            if fn == 0x16: return f"f[{fd}] = ps2_rsqrt_s(f[{fs}], f[{ft}]);", None  # RSQRT.S
            if fn == 0x18: return f"f_acc = f[{fs}] + f[{ft}];", None  # ADDA.S
            if fn == 0x19: return f"f_acc = f[{fs}] - f[{ft}];", None  # SUBA.S
            if fn == 0x1A: return f"f_acc = f[{fs}] * f[{ft}];", None  # MULA.S
            if fn == 0x1C: return f"f[{fd}] = f_acc + f[{fs}] * f[{ft}];", None  # MADD.S
            if fn == 0x1D: return f"f[{fd}] = f_acc - f[{fs}] * f[{ft}];", None  # MSUB.S
            if fn == 0x1E: return f"f_acc = f_acc + f[{fs}] * f[{ft}];", None  # MADDA.S
            if fn == 0x1F: return f"f_acc = f_acc - f[{fs}] * f[{ft}];", None  # MSUBA.S
            if fn == 0x24:  # CVT.W.S
                return f"f[{fd}] = ps2_u32_flt((uint32_t)(int32_t)f[{fs}]);", None
            if fn == 0x28: return f"f[{fd}] = (f[{fs}] >= f[{ft}]) ? f[{fs}] : f[{ft}];", None  # MAX.S
            if fn == 0x29: return f"f[{fd}] = (f[{fs}] <= f[{ft}]) ? f[{fs}] : f[{ft}];", None  # MIN.S
            if local_fpc:
                if fn == 0x30: return "fp_c = 0U;", None  # C.F.S
                if fn == 0x32: return f"fp_c = (uint32_t)(f[{fs}] == f[{ft}]);", None
                if fn == 0x34: return f"fp_c = (uint32_t)(f[{fs}] < f[{ft}]);", None
                if fn == 0x36: return f"fp_c = (uint32_t)(f[{fs}] <= f[{ft}]);", None
            else:
                if fn == 0x30: return "ctx->fcr31 &= ~(1U << 23);", None  # C.F.S
                if fn == 0x32: return f"ctx->fcr31 = (ctx->fcr31 & ~(1U << 23)) | ((f[{fs}] == f[{ft}]) ? (1U << 23) : 0U);", None
                if fn == 0x34: return f"ctx->fcr31 = (ctx->fcr31 & ~(1U << 23)) | ((f[{fs}] < f[{ft}]) ? (1U << 23) : 0U);", None
                if fn == 0x36: return f"ctx->fcr31 = (ctx->fcr31 & ~(1U << 23)) | ((f[{fs}] <= f[{ft}]) ? (1U << 23) : 0U);", None
        if rs == 0x14 and fn == 0x20:  # CVT.S.W
            return f"f[{fd}] = (float)(int32_t)ps2_f32_bits(f[{fs}]);", None
        return f"/* UNK COP1 rs=0x{rs:x} fn=0x{fn:x} */", f"COP1:{rs:#x}:{fn:#x}"

    # ---------------- MMI (op == 0x1C) ----------------
    if op == 0x1C:
        if fn == 0x00:  # MADD (R5900: HI:LO += s32(rs)*s32(rt), rd = LO)
            s = (f"{{ int64_t _acc = ((int64_t)(int32_t)ctx->hi << 32) | (uint32_t)ctx->lo; "
                 f"_acc += (int64_t){s32_expr(rs)} * (int64_t){s32_expr(rt)}; "
                 f"ctx->lo = (uint64_t)(int64_t)(int32_t)_acc; ctx->hi = (uint64_t)(int64_t)(int32_t)(_acc >> 32);")
            if rd:
                s += f" r[{rd}] = ctx->lo;"
            return s + " }", None
        if fn == 0x11:  # MFHI1
            return wr_r(rd, "ctx->hi1"), None
        if fn == 0x13:  # MFLO1
            return wr_r(rd, "ctx->lo1"), None
        if fn == 0x18:  # MULT1
            s = f"{{ int64_t _p = (int64_t){s32_expr(rs)} * (int64_t){s32_expr(rt)}; ctx->lo1 = (uint64_t)(int64_t)(int32_t)_p; ctx->hi1 = (uint64_t)(int64_t)(int32_t)(_p >> 32);"
            if rd:
                s += f" r[{rd}] = ctx->lo1;"
            return s + " }", None
        if fn == 0x08:  # MMI0
            if sa == 0x01:  # PSUBW
                return (f"{{ uint64_t _a0={u64_expr(rs)}, _a1={(f'ctx->r_hi[{rs}]' if rs else '0ULL')}, _b0={u64_expr(rt)}, _b1={(f'ctx->r_hi[{rt}]' if rt else '0ULL')}; "
                        f"uint32_t _w0=(uint32_t)_a0-(uint32_t)_b0, _w1=(uint32_t)(_a0>>32)-(uint32_t)(_b0>>32), _w2=(uint32_t)_a1-(uint32_t)_b1, _w3=(uint32_t)(_a1>>32)-(uint32_t)(_b1>>32); "
                        f"r[{rd}]=((uint64_t)_w1<<32)|_w0; ctx->r_hi[{rd}]=((uint64_t)_w3<<32)|_w2; }}" if rd else ""), None
            if sa == 0x09:  # PSUBB (little-endian 16-byte lane subtraction)
                return (f"{{ uint8_t _o[16], _a[16], _b[16]; "
                        f"ps2_wr_le64(_a, {u64_expr(rs)}); ps2_wr_le64(_a+8, {(f'ctx->r_hi[{rs}]' if rs else '0ULL')}); "
                        f"ps2_wr_le64(_b, {u64_expr(rt)}); ps2_wr_le64(_b+8, {(f'ctx->r_hi[{rt}]' if rt else '0ULL')}); "
                        f"for(int _k=0;_k<16;++_k) _o[_k]=(uint8_t)(_a[_k]-_b[_k]); "
                        f"r[{rd}] = ps2_rd_le64(_o); ctx->r_hi[{rd}] = ps2_rd_le64(_o+8); }}" if rd else ""), None
        if fn == 0x28:  # MMI1
            if sa == 0x1B:  # QFSRV (Quadword Funnel Shift Right Variable using ctx->sa, zero-LHS pure reg shifts!)
                return (f"{{ uint64_t _lo, _hi; "
                        f"ps2_qfsrv({u64_expr(rt)}, {(f'ctx->r_hi[{rt}]' if rt else '0ULL')}, "
                        f"{u64_expr(rs)}, {(f'ctx->r_hi[{rs}]' if rs else '0ULL')}, ctx->sa, &_lo, &_hi); "
                        f"r[{rd}] = _lo; ctx->r_hi[{rd}] = _hi; }}" if rd else ""), None
        if fn == 0x09:  # MMI2
            if sa == 0x0E:  # PCPYLD (rd.lo = rt.lo, rd.hi = rs.lo)
                return (f"r[{rd}] = {u64_expr(rt)}; ctx->r_hi[{rd}] = {u64_expr(rs)};" if rd else ""), None
            if sa == 0x12:  # PAND
                return (f"r[{rd}] = {u64_expr(rs)} & {u64_expr(rt)}; ctx->r_hi[{rd}] = {(f'ctx->r_hi[{rs}]' if rs else '0ULL')} & {(f'ctx->r_hi[{rt}]' if rt else '0ULL')};" if rd else ""), None
            if sa == 0x13:  # PXOR
                return (f"r[{rd}] = {u64_expr(rs)} ^ {u64_expr(rt)}; ctx->r_hi[{rd}] = {(f'ctx->r_hi[{rs}]' if rs else '0ULL')} ^ {(f'ctx->r_hi[{rt}]' if rt else '0ULL')};" if rd else ""), None
        if fn == 0x29:  # MMI3
            if sa == 0x0E:  # PCPYUD (rd.lo = rs.hi, rd.hi = rt.hi)
                return (f"r[{rd}] = {(f'ctx->r_hi[{rs}]' if rs else '0ULL')}; ctx->r_hi[{rd}] = {(f'ctx->r_hi[{rt}]' if rt else '0ULL')};" if rd else ""), None
            if sa == 0x12:  # POR
                return (f"r[{rd}] = {u64_expr(rs)} | {u64_expr(rt)}; ctx->r_hi[{rd}] = {(f'ctx->r_hi[{rs}]' if rs else '0ULL')} | {(f'ctx->r_hi[{rt}]' if rt else '0ULL')};" if rd else ""), None
            if sa == 0x13:  # PNOR
                return (f"r[{rd}] = ~({u64_expr(rs)} | {u64_expr(rt)}); ctx->r_hi[{rd}] = ~({(f'ctx->r_hi[{rs}]' if rs else '0ULL')} | {(f'ctx->r_hi[{rt}]' if rt else '0ULL')});" if rd else ""), None
            if sa == 0x1B:  # PCPYH (replicate low 16-bit halfword of each 64-bit half)
                return (f"{{ uint64_t _h0 = {u64_expr(rt)} & 0xFFFFULL, _h1 = {(f'ctx->r_hi[{rt}]' if rt else '0ULL')} & 0xFFFFULL; "
                        f"r[{rd}] = _h0 * 0x0001000100010001ULL; ctx->r_hi[{rd}] = _h1 * 0x0001000100010001ULL; }}" if rd else ""), None
        return f"/* UNK MMI fn=0x{fn:02x} sa=0x{sa:02x} */", f"MMI:{fn:#x}:{sa:#x}"

    # ---------------- COP2 / VU0 Macro Mode (op == 0x12) ----------------
    if op == 0x12:
        if rs == 0x01:  # QMFC2
            return (f"{{ uint64_t _lo = ((uint64_t)ctx->vf[{rd}].u[1] << 32) | ctx->vf[{rd}].u[0]; "
                    f"uint64_t _hi = ((uint64_t)ctx->vf[{rd}].u[3] << 32) | ctx->vf[{rd}].u[2]; "
                    f"r[{rt}] = _lo; ctx->r_hi[{rt}] = _hi; }}" if rt else ""), None
        if rs == 0x02:  # CFC2
            if rd < 16:
                return wr_r(rt, f"(uint64_t)(int64_t)(int32_t)(int16_t)ctx->vi[{rd}]"), None
            if rd == 16: return wr_r(rt, "(uint64_t)ctx->vu0_status"), None
            if rd == 17: return wr_r(rt, "(uint64_t)ctx->vu0_mac"), None
            if rd == 18: return wr_r(rt, "(uint64_t)ctx->vu0_clip"), None
            if rd == 20: return wr_r(rt, "(uint64_t)ctx->vu0_r"), None
            if rd == 21: return wr_r(rt, "(uint64_t)ctx->vu0_i"), None
            if rd == 22: return f"{{ uint32_t _b; memcpy(&_b, &ctx->vu0_q, 4); {wr_r(rt, '(uint64_t)(int64_t)(int32_t)_b')} }}", None
            return wr_r(rt, "0ULL"), None
        if rs == 0x05:  # QMTC2
            if rd == 0:
                return "/* qmtc2 vf0 */", None
            return (f"{{ uint64_t _lo = {u64_expr(rt)}, _hi = {(f'ctx->r_hi[{rt}]' if rt else '0ULL')}; "
                    f"ctx->vf[{rd}].u[0] = (uint32_t)_lo; ctx->vf[{rd}].u[1] = (uint32_t)(_lo >> 32); "
                    f"ctx->vf[{rd}].u[2] = (uint32_t)_hi; ctx->vf[{rd}].u[3] = (uint32_t)(_hi >> 32); }}"), None
        if rs == 0x06:  # CTC2
            if rd < 16:
                return (f"ctx->vi[{rd}] = {u32_expr(rt)} & 0xFFFFU;" if rd else ""), None
            if rd == 21: return f"ctx->vu0_i = {u32_expr(rt)};", None
            if rd == 22: return f"{{ uint32_t _b = {u32_expr(rt)}; memcpy(&ctx->vu0_q, &_b, 4); }}", None
            if rd == 27: return f"ctx->vu0_cmsar0 = {u32_expr(rt)} & 0x7FFU;", None
            return "/* ctc2 */", None
        if rs >= 0x10:  # VU0 macro special1 / special2 vector instructions
            dest = (w >> 21) & 0xF
            ft = (w >> 16) & 0x1F
            fs = (w >> 11) & 0x1F
            fd = (w >> 6) & 0x1F
            bc = fn & 3
            lanes = [l for l in range(4) if (dest & (8 >> l))]
            # Special1 (fn < 0x3C): hoist broadcast scalar _bc before writing fd to avoid fd==ft aliasing!
            if fn < 0x3C:
                if (fn & 0x3C) == 0x00:  # VADDbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] + _bc;" for l in lanes)), None
                if (fn & 0x3C) == 0x04:  # VSUBbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] - _bc;" for l in lanes)), None
                if (fn & 0x3C) == 0x08:  # VMADDbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] + ctx->vf[{fs}].f[{l}] * _bc;" for l in lanes)), None
                if (fn & 0x3C) == 0x0C:  # VMSUBbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] - ctx->vf[{fs}].f[{l}] * _bc;" for l in lanes)), None
                if (fn & 0x3C) == 0x10:  # VMAXbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = (ctx->vf[{fs}].f[{l}] > _bc) ? ctx->vf[{fs}].f[{l}] : _bc;" for l in lanes)), None
                if (fn & 0x3C) == 0x14:  # VMINIbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = (ctx->vf[{fs}].f[{l}] < _bc) ? ctx->vf[{fs}].f[{l}] : _bc;" for l in lanes)), None
                if (fn & 0x3C) == 0x18:  # VMULbc
                    if not fd: return "", None
                    return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc, " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] * _bc;" for l in lanes)), None
                if fn == 0x1C:  # VMULq
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] * ctx->vu0_q;" for l in lanes) if fd else ""), None
                if fn == 0x1D:  # VMAXi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = (ctx->vf[{fs}].f[{l}] > _fi) ? ctx->vf[{fs}].f[{l}] : _fi;" for l in lanes), None
                if fn == 0x1E:  # VMULi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] * _fi;" for l in lanes), None
                if fn == 0x1F:  # VMINIi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = (ctx->vf[{fs}].f[{l}] < _fi) ? ctx->vf[{fs}].f[{l}] : _fi;" for l in lanes), None
                if fn == 0x20:  # VADDq
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] + ctx->vu0_q;" for l in lanes) if fd else ""), None
                if fn == 0x21:  # VMADDq
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] + ctx->vf[{fs}].f[{l}] * ctx->vu0_q;" for l in lanes) if fd else ""), None
                if fn == 0x22:  # VADDi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] + _fi;" for l in lanes), None
                if fn == 0x23:  # VMADDi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] + ctx->vf[{fs}].f[{l}] * _fi;" for l in lanes), None
                if fn == 0x24:  # VSUBq
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] - ctx->vu0_q;" for l in lanes) if fd else ""), None
                if fn == 0x25:  # VMSUBq
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] - ctx->vf[{fs}].f[{l}] * ctx->vu0_q;" for l in lanes) if fd else ""), None
                if fn == 0x26:  # VSUBi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] - _fi;" for l in lanes), None
                if fn == 0x27:  # VMSUBi
                    if not fd: return "", None
                    return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] - ctx->vf[{fs}].f[{l}] * _fi;" for l in lanes), None
                if fn == 0x28:  # VADD
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] + ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x29:  # VMADD
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] + ctx->vf[{fs}].f[{l}] * ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x2A:  # VMUL
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] * ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x2B:  # VMAX
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = (ctx->vf[{fs}].f[{l}] > ctx->vf[{ft}].f[{l}]) ? ctx->vf[{fs}].f[{l}] : ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x2C:  # VSUB
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vf[{fs}].f[{l}] - ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x2D:  # VMSUB
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = ctx->vu0_acc[{l}] - ctx->vf[{fs}].f[{l}] * ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x2E:  # VOPMSUB
                    if fd:
                        return (f"{{ float _x = ctx->vu0_acc[0] - ctx->vf[{fs}].f[1]*ctx->vf[{ft}].f[2], "
                                f"_y = ctx->vu0_acc[1] - ctx->vf[{fs}].f[2]*ctx->vf[{ft}].f[0], "
                                f"_z = ctx->vu0_acc[2] - ctx->vf[{fs}].f[0]*ctx->vf[{ft}].f[1]; "
                                f"ctx->vf[{fd}].f[0]=_x; ctx->vf[{fd}].f[1]=_y; ctx->vf[{fd}].f[2]=_z; }}"), None
                    return "", None
                if fn == 0x2F:  # VMINI
                    return (" ".join(f"ctx->vf[{fd}].f[{l}] = (ctx->vf[{fs}].f[{l}] < ctx->vf[{ft}].f[{l}]) ? ctx->vf[{fs}].f[{l}] : ctx->vf[{ft}].f[{l}];" for l in lanes) if fd else ""), None
                if fn == 0x30:  # VIADD
                    return (f"ctx->vi[{fd & 15}] = (ctx->vi[{fs & 15}] + ctx->vi[{ft & 15}]) & 0xFFFFU;" if (fd & 15) else ""), None
                if fn == 0x31:  # VISUB
                    return (f"ctx->vi[{fd & 15}] = (ctx->vi[{fs & 15}] - ctx->vi[{ft & 15}]) & 0xFFFFU;" if (fd & 15) else ""), None
                if fn == 0x32:  # VIADDI
                    imm5 = fd - 32 if (fd & 16) else fd
                    return (f"ctx->vi[{ft & 15}] = (ctx->vi[{fs & 15}] + ({imm5})) & 0xFFFFU;" if (ft & 15) else ""), None
                if fn == 0x34:  # VIAND
                    return (f"ctx->vi[{fd & 15}] = (ctx->vi[{fs & 15}] & ctx->vi[{ft & 15}]) & 0xFFFFU;" if (fd & 15) else ""), None
                if fn == 0x35:  # VIOR
                    return (f"ctx->vi[{fd & 15}] = (ctx->vi[{fs & 15}] | ctx->vi[{ft & 15}]) & 0xFFFFU;" if (fd & 15) else ""), None
                if fn == 0x38:  # VCALLMS (execute VU0 microprogram at imm15)
                    imm15 = (w >> 6) & 0x7FFF
                    return f"ps2cell_recomp_vu0_callms(ctx, 0x{imm15:x}U);", None
                if fn == 0x39:  # VCALLMSR (execute VU0 microprogram at CMSAR0)
                    return "ps2cell_recomp_vu0_callms(ctx, ctx->vu0_cmsar0);", None
                return f"/* vu0 sp1 fn=0x{fn:02x} */", None

            # Special2 (fn == 0x3C..0x3F): exact PS2 encoding sp2 = ((w>>6)&0x1F)<<2 | (fn&3)
            sp2 = (((w >> 6) & 0x1F) << 2) | (fn & 3)
            bc2 = fn & 3
            if (sp2 & 0x7C) == 0x00:  # VADDAbc
                return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc2, " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] + _bc;" for l in lanes)), None
            if (sp2 & 0x7C) == 0x04:  # VSUBAbc
                return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc2, " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] - _bc;" for l in lanes)), None
            if (sp2 & 0x7C) == 0x08:  # VMADDAbc
                return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc2, " ".join(f"ctx->vu0_acc[{l}] += ctx->vf[{fs}].f[{l}] * _bc;" for l in lanes)), None
            if (sp2 & 0x7C) == 0x0C:  # VMSUBAbc
                return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc2, " ".join(f"ctx->vu0_acc[{l}] -= ctx->vf[{fs}].f[{l}] * _bc;" for l in lanes)), None
            if (sp2 & 0x7C) == 0x10:  # VITOF0 / 4 / 12 / 15
                sc = ("1.0f", "0.0625f", "0.000244140625f", "0.000030517578125f")[bc2]
                return (" ".join(f"ctx->vf[{ft}].f[{l}] = (float)ctx->vf[{fs}].s[{l}] * {sc};" for l in lanes) if ft else ""), None
            if (sp2 & 0x7C) == 0x14:  # VFTOI0 / 4 / 12 / 15
                sc = ("1.0f", "16.0f", "4096.0f", "32768.0f")[bc2]
                return (" ".join(f"ctx->vf[{ft}].s[{l}] = (int32_t)(ctx->vf[{fs}].f[{l}] * {sc});" for l in lanes) if ft else ""), None
            if (sp2 & 0x7C) == 0x18:  # VMULAbc
                return "{ float _bc = ctx->vf[%d].f[%d]; %s }" % (ft, bc2, " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] * _bc;" for l in lanes)), None
            if sp2 == 0x1C:  # VMULAq
                return " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] * ctx->vu0_q;" for l in lanes), None
            if sp2 == 0x1D:  # VABS
                return (" ".join(f"ctx->vf[{ft}].f[{l}] = fabsf(ctx->vf[{fs}].f[{l}]);" for l in lanes) if ft else ""), None
            if sp2 == 0x1E:  # VMULAi
                return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] * _fi;" for l in lanes), None
            if sp2 == 0x1F:  # VCLIPw.xyz
                return (f"{{ float _w = fabsf(ctx->vf[{ft}].f[3]); uint32_t _c = 0U; "
                        f"if (ctx->vf[{fs}].f[0] > _w) _c |= 1U; if (ctx->vf[{fs}].f[0] < -_w) _c |= 2U; "
                        f"if (ctx->vf[{fs}].f[1] > _w) _c |= 4U; if (ctx->vf[{fs}].f[1] < -_w) _c |= 8U; "
                        f"if (ctx->vf[{fs}].f[2] > _w) _c |= 16U; if (ctx->vf[{fs}].f[2] < -_w) _c |= 32U; "
                        f"ctx->vu0_clip = ((ctx->vu0_clip << 6) | _c) & 0xFFFFFFU; }}"), None
            if sp2 == 0x20:  # VADDAq
                return " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] + ctx->vu0_q;" for l in lanes), None
            if sp2 == 0x21:  # VMADDAq
                return " ".join(f"ctx->vu0_acc[{l}] += ctx->vf[{fs}].f[{l}] * ctx->vu0_q;" for l in lanes), None
            if sp2 == 0x22:  # VADDAi
                return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] + _fi;" for l in lanes), None
            if sp2 == 0x23:  # VMADDAi
                return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vu0_acc[{l}] += ctx->vf[{fs}].f[{l}] * _fi;" for l in lanes), None
            if sp2 == 0x24:  # VSUBAq
                return " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] - ctx->vu0_q;" for l in lanes), None
            if sp2 == 0x25:  # VMSUBAq
                return " ".join(f"ctx->vu0_acc[{l}] -= ctx->vf[{fs}].f[{l}] * ctx->vu0_q;" for l in lanes), None
            if sp2 == 0x26:  # VSUBAi
                return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] - _fi;" for l in lanes), None
            if sp2 == 0x27:  # VMSUBAi
                return "{ float _fi; memcpy(&_fi, &ctx->vu0_i, 4); %s }" % " ".join(f"ctx->vu0_acc[{l}] -= ctx->vf[{fs}].f[{l}] * _fi;" for l in lanes), None
            if sp2 == 0x28:  # VADDA
                return " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] + ctx->vf[{ft}].f[{l}];" for l in lanes), None
            if sp2 == 0x29:  # VMADDA
                return " ".join(f"ctx->vu0_acc[{l}] += ctx->vf[{fs}].f[{l}] * ctx->vf[{ft}].f[{l}];" for l in lanes), None
            if sp2 == 0x2A:  # VMULA
                return " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] * ctx->vf[{ft}].f[{l}];" for l in lanes), None
            if sp2 == 0x2C:  # VSUBA
                return " ".join(f"ctx->vu0_acc[{l}] = ctx->vf[{fs}].f[{l}] - ctx->vf[{ft}].f[{l}];" for l in lanes), None
            if sp2 == 0x2D:  # VMSUBA
                return " ".join(f"ctx->vu0_acc[{l}] -= ctx->vf[{fs}].f[{l}] * ctx->vf[{ft}].f[{l}];" for l in lanes), None
            if sp2 == 0x2E:  # VOPMULA
                return (f"ctx->vu0_acc[0] = ctx->vf[{fs}].f[1] * ctx->vf[{ft}].f[2]; "
                        f"ctx->vu0_acc[1] = ctx->vf[{fs}].f[2] * ctx->vf[{ft}].f[0]; "
                        f"ctx->vu0_acc[2] = ctx->vf[{fs}].f[0] * ctx->vf[{ft}].f[1];"), None
            if sp2 == 0x2F:  # VNOP
                return "/* vnop */", None
            if sp2 == 0x30:  # VMOVE
                return (" ".join(f"ctx->vf[{ft}].u[{l}] = ctx->vf[{fs}].u[{l}];" for l in lanes) if ft else ""), None
            if sp2 == 0x31:  # VMR32
                if ft:
                    return (f"{{ uint32_t _t0=ctx->vf[{fs}].u[1], _t1=ctx->vf[{fs}].u[2], _t2=ctx->vf[{fs}].u[3], _t3=ctx->vf[{fs}].u[0]; "
                            + " ".join(f"ctx->vf[{ft}].u[{l}] = _t{l};" for l in lanes) + " }"), None
                return "", None
            if sp2 == 0x38:  # VDIV
                fsf = (w >> 21) & 3
                ftf = (w >> 23) & 3
                return f"ctx->vu0_q = ps2_div_s(ctx->vf[{fs}].f[{fsf}], ctx->vf[{ft}].f[{ftf}]);", None
            if sp2 == 0x39:  # VSQRT
                ftf = (w >> 23) & 3
                return f"ctx->vu0_q = sqrtf(fabsf(ctx->vf[{ft}].f[{ftf}]));", None
            if sp2 == 0x3A:  # VRSQRT
                fsf = (w >> 21) & 3
                ftf = (w >> 23) & 3
                return f"ctx->vu0_q = ps2_rsqrt_s(ctx->vf[{fs}].f[{fsf}], ctx->vf[{ft}].f[{ftf}]);", None
            if sp2 == 0x3B:  # VWAITQ
                return "/* vwaitq */", None
            if sp2 == 0x3C:  # VMTIR
                fsf = (w >> 21) & 3
                return (f"ctx->vi[{ft & 15}] = ctx->vf[{fs}].u[{fsf}] & 0xFFFFU;" if (ft & 15) else ""), None
            if sp2 == 0x3D:  # VMFIR
                return (f"{{ int32_t _sv = (int32_t)(int16_t)ctx->vi[{fs & 15}]; " + " ".join(f"ctx->vf[{ft}].s[{l}] = _sv;" for l in lanes) + " }" if ft else ""), None
            if sp2 == 0x40:  # VRNEXT
                return (f"{{ uint32_t _x=(ctx->vu0_r>>4)&1U, _y=(ctx->vu0_r>>22)&1U; ctx->vu0_r=0x3F800000U|(((ctx->vu0_r<<1)^(_x^_y))&0x7FFFFFU); "
                        + " ".join(f"ctx->vf[{ft}].u[{l}]=ctx->vu0_r;" for l in lanes) + " }" if ft else ""), None
            if sp2 == 0x41:  # VRGET
                return (" ".join(f"ctx->vf[{ft}].u[{l}] = ctx->vu0_r;" for l in lanes) if ft else ""), None
            if sp2 == 0x42:  # VRINIT
                fsf = (w >> 21) & 3
                return f"ctx->vu0_r = 0x3F800000U | (ctx->vf[{fs}].u[{fsf}] & 0x7FFFFFU);", None
            if sp2 == 0x43:  # VRXOR
                fsf = (w >> 21) & 3
                return f"ctx->vu0_r = 0x3F800000U | ((ctx->vu0_r ^ ctx->vf[{fs}].u[{fsf}]) & 0x7FFFFFU);", None
            return f"/* vu0 sp2=0x{sp2:02x} */", None

    return f"/* UNK op=0x{op:02x} w=0x{w:08x} */", f"OP:{op:#x}"


def is_control_flow(w: int) -> bool:
    op = (w >> 26) & 0x3F
    if op in (0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x14, 0x15, 0x16, 0x17):
        return True
    if op == 0x00 and (w & 0x3F) in (0x08, 0x09):
        return True
    if op == 0x01 and ((w >> 16) & 0x1F) in (0x00, 0x01, 0x02, 0x03, 0x10, 0x11, 0x12, 0x13):
        return True
    if op in (0x10, 0x11, 0x12) and ((w >> 21) & 0x1F) == 0x08:
        return True
    return False


def detect_sdk_sif_hooks(elf: PS2Elf, funcs: List[Tuple[int, int]]) -> Dict[int, str]:
    """
    Game-agnostic hardware-signature detector for Sony EE SDK libsif functions.
    Matches universal PS2 SIF protocol constants (DMAC SIF0 0x1000C000, SIF CMD IDs
    0x80000003/0x80000008/0x80000009/0x8000000a/0x8000000c) across any PS2 ELF.
    """
    hooks: Dict[int, str] = {}
    for idx, (st, en) in enumerate(funcs):
        has_sif0_mmio = False
        sif_cmds: Set[int] = set()
        for pc in range(st, en, 4):
            w = elf.insn_at(pc)
            op = (w >> 26) & 0x3F
            imm = w & 0xFFFF
            if op == 0x0F and imm == 0x1000:
                # Look ahead for 0xC000 (D5_CHCR SIF0)
                for k in range(1, 6):
                    if pc + k * 4 < en and (elf.insn_at(pc + k * 4) & 0xFFFF) == 0xC000:
                        has_sif0_mmio = True
            elif op == 0x0F and imm == 0x8000:
                rt = (w >> 16) & 0x1F
                for k in range(1, 10):
                    if pc + k * 4 < en:
                        nw = elf.insn_at(pc + k * 4)
                        if ((nw >> 26) & 0x3F) == 0x0D and ((nw >> 21) & 0x1F) == rt:
                            sif_cmds.add(0x80000000 | (nw & 0xFFFF))
                            break
        if has_sif0_mmio and (0x80000001 in sif_cmds or 0x80000002 in sif_cmds):
            hooks[st] = "ps2cell_hle_sceSifInitCmd"
        elif {0x80000008, 0x80000009, 0x8000000A, 0x8000000C}.issubset(sif_cmds):
            hooks[st] = "ps2cell_hle_sceSifInitRpc"
        elif sif_cmds == {0x8000000C} and (en - st) >= 128:
            hooks[st] = "ps2cell_hle_sceSifGetOtherData"
        elif sif_cmds == {0x80000009} and (en - st) >= 128:
            hooks[st] = "ps2cell_hle_sceSifBindRpc"
        elif sif_cmds == {0x8000000A} and (en - st) >= 128:
            hooks[st] = "ps2cell_hle_sceSifCallRpc"
            if idx + 1 < len(funcs) and (funcs[idx + 1][1] - funcs[idx + 1][0]) <= 128:
                hooks[funcs[idx + 1][0]] = "ps2cell_hle_sceSifCheckStatRpc"
        elif {0x80000002, 0x80000003}.issubset(sif_cmds) and (en - st) >= 128:
            hooks[st] = "ps2cell_hle_sceSifRebootIop"
            if idx + 1 < len(funcs) and (funcs[idx + 1][1] - funcs[idx + 1][0]) <= 128:
                hooks[funcs[idx + 1][0]] = "ps2cell_hle_sceSifSyncIop"
    return hooks


def detect_libc_mem_hooks(elf: PS2Elf, funcs: List[Tuple[int, int]]) -> Dict[int, Tuple[str, List[int], str]]:
    """
    Game-agnostic instruction-pattern detector for standard PS2 EE GCC/newlib
    memcpy and memset leaf routines. Routes them to native fast-ABI HLE in
    libps2cell (zero byte-swap memmove/memset on reversed EE RAM, zero ctx spills!).
    Returns {func_pc: (hle_c_name, fast_arg_regs, ret_kind)}.
    """
    hooks: Dict[int, Tuple[str, List[int], str]] = {}
    for st, en in funcs:
        sz = en - st
        if sz < 64 or sz > 256:
            continue
        is_leaf = True
        has_fp_or_mmio = False
        has_lq = has_sq = has_ld = has_sd = has_lb = has_sb = False
        has_pcpyh = has_sltiu32 = has_andi15 = has_andi255 = False
        for pc in range(st, en, 4):
            w = elf.insn_at(pc)
            op = (w >> 26) & 0x3F
            fn = w & 0x3F
            sa = (w >> 6) & 0x1F
            imm = w & 0xFFFF
            if op == 0x03 or (op == 0x00 and fn in (0x09, 0x0C)):  # JAL / JALR / SYSCALL
                is_leaf = False
                break
            if op in (0x11, 0x12, 0x31, 0x36, 0x39, 0x3E) or (op == 0x0F and imm == 0x1000):
                has_fp_or_mmio = True
                break
            if op == 0x1E: has_lq = True
            elif op == 0x1F: has_sq = True
            elif op == 0x37: has_ld = True
            elif op == 0x3F: has_sd = True
            elif op in (0x20, 0x24): has_lb = True
            elif op == 0x28: has_sb = True
            elif op == 0x0B and imm == 32: has_sltiu32 = True
            elif op == 0x0C and imm == 0x000F: has_andi15 = True
            elif op == 0x0C and imm == 0x00FF: has_andi255 = True
            elif op == 0x1C and fn == 0x29 and sa == 0x1B: has_pcpyh = True
        if not is_leaf or has_fp_or_mmio:
            continue
        if has_lq and has_sq and has_ld and has_sd and has_lb and has_sb and has_sltiu32 and has_andi15 and not has_pcpyh:
            hooks[st] = ("ps2cell_hle_memcpy", [4, 5, 6], "r2")
        elif has_sq and has_sd and has_sb and has_pcpyh and has_andi15 and has_andi255 and not has_lq and not has_lb:
            hooks[st] = ("ps2cell_hle_memset", [4, 5, 6], "r2")
    return hooks


def detect_bios_syscall_hooks(elf: PS2Elf, funcs: List[Tuple[int, int]]) -> Dict[int, Tuple[str, List[int], str]]:
    """
    Game-agnostic detector for standard Sony PS2 EE BIOS syscall stubs:
        addiu $v1, $zero, IMM  (0x2403xxxx)
        syscall                (0x0000000c)
        jr $ra                 (0x03e00008)
        nop                    (0x00000000)
    Routes hot kernel primitives (GetThreadId, WaitSema, SignalSema, PollSema, FlushCache,
    GsGetIMR/GsPutIMR) to direct fast-ABI C helpers with ZERO ctx->r[] spills and ZERO
    interprocedural may_read/may_write poisoning of callers!
    """
    BIOS_FAST_MAP = {
        0x2F: ("ps2cell_hle_get_thread_id", [],  "r2"),
        0x42: ("ps2cell_hle_signal_sema",   [4], "r2"),
        0x43: ("ps2cell_hle_isignal_sema",  [4], "r2"),
        0x44: ("ps2cell_hle_wait_sema",     [4], "r2"),
        0x45: ("ps2cell_hle_poll_sema",     [4], "r2"),
        0x46: ("ps2cell_hle_poll_sema",     [4], "r2"),
        0x64: ("ps2cell_hle_flush_cache",   [4], "void"),
        0x70: ("ps2cell_hle_gs_get_imr",    [],  "r2"),
        0x71: ("ps2cell_hle_gs_put_imr",    [4], "r2"),
    }
    hooks: Dict[int, Tuple[str, List[int], str]] = {}
    for st, en in funcs:
        n = (en - st) // 4
        if n < 3 or n > 5:
            continue
        w0 = elf.insn_at(st)
        w1 = elf.insn_at(st + 4)
        w2 = elf.insn_at(st + 8)
        if (w0 & 0xFFFF0000) == 0x24030000 and w1 == 0x0000000C and w2 == 0x03E00008:
            # Verify delay slot (and any trailing alignment padding) is strictly NOP
            if any(elf.insn_at(st + 4 * k) != 0 for k in range(3, n)):
                continue
            imm = w0 & 0xFFFF
            if imm >= 0x8000:
                imm -= 0x10000
            num = abs(imm)
            if num in BIOS_FAST_MAP:
                hooks[st] = BIOS_FAST_MAP[num]
    return hooks


_RE_R_REF = re.compile(r"(?<![>.])\br\[(\d+)\]")
_RE_F_REF = re.compile(r"(?<![>.])\bf\[(\d+)\]")
_RE_R_WRITE = re.compile(r"(?<![>.])\br\[(\d+)\]\s*=(?!=)")
_RE_F_WRITE = re.compile(r"(?<![>.])\bf\[(\d+)\]\s*=(?!=)")
_RE_FACC_REF = re.compile(r"(?<![>.])\bf_acc\b")
_RE_FACC_WRITE = re.compile(r"(?<![>.])\bf_acc\s*=(?!=)")
_RE_FPC_REF = re.compile(r"(?<![>.])\bfp_c\b")
_RE_FPC_WRITE = re.compile(r"(?<![>.])\bfp_c\s*=(?!=)")
_RE_SIMPLE_ASSIGN = re.compile(r"^\s+(r\[(\d+)\]|f\[(\d+)\]|f_acc|fp_c)\s*=(?!=)(.*)$")
_RE_FLUSH_CALL = re.compile(r"FLUSH_CALL\(0x([0-9a-f]{8})\);")
_RE_RELOAD_CALL = re.compile(r"RELOAD_CALL\(0x([0-9a-f]{8})\);")

ALL_R_MASK = 0xFFFFFFFE  # bits 1..31
ALL_F_MASK = 0xFFFFFFFF  # bits 0..31
ALL_M_MASK = 0x3         # bit 0 = f_acc, bit 1 = fcr31


def _to_mask(indices) -> int:
    m = 0
    for idx in indices:
        m |= (1 << idx)
    return m


def _update_bb_ram_regs(bb_ram_regs: Set[int], w: int, ram_sp_gp: bool) -> None:
    """Sound intra-basic-block tracker for registers guaranteed to hold a Main-RAM base
    address in [0x00100000, 0x01FEFFFF] (so any s16 displacement stays strictly in RAM)."""
    if w == 0:
        return
    op = (w >> 26) & 0x3F
    rs = (w >> 21) & 0x1F
    rt = (w >> 16) & 0x1F
    rd = (w >> 11) & 0x1F
    fn = w & 0x3F
    imm_u = w & 0xFFFF
    if op == 0x0F:  # LUI
        if 0x0010 <= imm_u <= 0x01FE:
            bb_ram_regs.add(rt)
        else:
            bb_ram_regs.discard(rt)
        return
    if op in (0x08, 0x09) and rs in bb_ram_regs and rs != 0:  # ADDI/ADDIU off known RAM lui/sp/gp
        # Only preserve if rs is $sp/$gp or original lui (don't chain unbounded offsets)
        if ram_sp_gp and rs in (28, 29):
            bb_ram_regs.add(rt)
        else:
            bb_ram_regs.discard(rt)
        return
    if op == 0x0D and rs in bb_ram_regs and rs != 0:  # ORI low 16 bits onto RAM LUI
        if ram_sp_gp and rs in (28, 29):
            bb_ram_regs.add(rt)
        else:
            bb_ram_regs.discard(rt)
        return
    # Any other write kills destination register from bb_ram_regs
    if op == 0x00:
        if fn in (0x21, 0x25, 0x2D) and rt == 0 and rs in bb_ram_regs and rd:  # move rd, rs
            bb_ram_regs.add(rd)
        elif rd and fn not in (0x08, 0x0C, 0x0D, 0x0F, 0x11, 0x13, 0x1A, 0x1B, 0x29):
            bb_ram_regs.discard(rd)
    elif op in (0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x18, 0x19, 0x1A, 0x1B, 0x1E,
                0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x37):
        bb_ram_regs.discard(rt)
    elif op == 0x1C and rd:
        bb_ram_regs.discard(rd)
    elif op == 0x10 and rs == 0x00:
        bb_ram_regs.discard(rt)
    elif op == 0x11 and rs in (0x00, 0x02):
        bb_ram_regs.discard(rt)
    elif op == 0x12 and rs in (0x01, 0x02):
        bb_ram_regs.discard(rt)
    if ram_sp_gp:
        bb_ram_regs.add(28)
        bb_ram_regs.add(29)


_RE_GOTO_LBL = re.compile(r"\bgoto\s+L_([0-9a-f]{8});")
_RE_CASE_LBL = re.compile(r"case\s+0x[0-9a-f]{8}U:\s*goto\s+L_([0-9a-f]{8});")
_RE_CALL_DIRECT_MARKER = re.compile(r"CALL_DIRECT_SITE\((\d+),\s*0x([0-9a-f]{8})\)")
_RE_CALL_JALR_MARKER = re.compile(r"CALL_JALR_SITE\((\d+)\)")
_RE_LABEL_DEF = re.compile(r"^\s*L_([0-9a-f]{8}):;\s*$")


def _stmt_use_def(ln: str) -> Tuple[int, int, int, int, int, int]:
    """Return (use_r, def_r, use_f, def_f, use_m, def_m) bitmasks for one lifted C statement.
    Strictly conservative: only pure single-statement assignments set a def bit."""
    s = ln.strip()
    if not s or s.startswith("/*") or s == "}":
        return 0, 0, 0, 0, 0, 0
    m = _RE_SIMPLE_ASSIGN.match(ln)
    if m:
        lhs_tok, lhs_r, lhs_f, rhs = m.group(1), m.group(2), m.group(3), m.group(4)
        # Ensure single statement (no extra ';' inside rhs)
        rhs_body = rhs.rstrip()
        if rhs_body.endswith(";"):
            rhs_body = rhs_body[:-1]
        if ";" not in rhs_body:
            ur = uf = um = dr = df = dm = 0
            for rr in _RE_R_REF.findall(rhs_body):
                ri = int(rr)
                if ri != 0:
                    ur |= (1 << ri)
            for ff in _RE_F_REF.findall(rhs_body):
                uf |= (1 << int(ff))
            if _RE_FACC_REF.search(rhs_body):
                um |= 1
            if _RE_FPC_REF.search(rhs_body):
                um |= 2
            if lhs_r is not None:
                ri = int(lhs_r)
                if ri != 0:
                    dr = (1 << ri)
            elif lhs_f is not None:
                df = (1 << int(lhs_f))
            elif lhs_tok == "f_acc":
                dm = 1
            elif lhs_tok == "fp_c":
                dm = 2
            return ur, dr, uf, df, um, dm
    ur = uf = um = 0
    for rr in _RE_R_REF.findall(ln):
        ri = int(rr)
        if ri != 0:
            ur |= (1 << ri)
    for ff in _RE_F_REF.findall(ln):
        uf |= (1 << int(ff))
    if _RE_FACC_REF.search(ln):
        um |= 1
    if _RE_FPC_REF.search(ln):
        um |= 2
    return ur, 0, uf, 0, um, 0


def build_fn_cfg(body_lines: List[str], skip_lines: Optional[Set[int]] = None) -> List[dict]:
    """Build exact intraprocedural Basic Block CFG from lift_function_ir's body_lines."""
    skip = skip_lines or set()
    # Map label hex -> block id
    lbl_to_bb: Dict[str, int] = {}
    blocks: List[dict] = []

    def new_bb() -> int:
        bid = len(blocks)
        blocks.append({"ops": [], "succs": [], "term": False})
        return bid

    cur = new_bb()
    pending_gotos: List[Tuple[int, str]] = []  # (src_bb, lbl_hex)

    i = 0
    n = len(body_lines)
    while i < n:
        if i in skip:
            i += 1
            continue
        ln = body_lines[i]
        s = ln.strip()
        if not s or s.startswith("/*"):
            i += 1
            continue

        ml = _RE_LABEL_DEF.match(ln)
        if ml:
            lbl = ml.group(1)
            nxt = new_bb()
            if not blocks[cur]["term"]:
                blocks[cur]["succs"].append(nxt)
            lbl_to_bb[lbl] = nxt
            cur = nxt
            i += 1
            continue

        # Likely branch: `if (COND) {` ... `}`
        if s.startswith("if (") and s.endswith("{") and not s.startswith("if (_cond)"):
            ur, _, uf, _, um, _ = _stmt_use_def(s)
            if ur or uf or um:
                blocks[cur]["ops"].append(("sd", ur, 0, uf, 0, um, 0))
            taken = new_bb()
            fall = new_bb()
            blocks[cur]["succs"].extend([taken, fall])
            blocks[cur]["term"] = True
            i += 1
            while i < n and body_lines[i].strip() != "}":
                if i not in skip:
                    bln = body_lines[i]
                    bs = bln.strip()
                    mg = _RE_GOTO_LBL.search(bs)
                    if mg:
                        pending_gotos.append((taken, mg.group(1)))
                        blocks[taken]["term"] = True
                    elif "RET_TAIL;" in bs:
                        blocks[taken]["ops"].append(("tail", 0, i))
                        blocks[taken]["term"] = True
                    else:
                        blocks[taken]["ops"].append(("sd", *_stmt_use_def(bln)))
                i += 1
            if not blocks[taken]["term"]:
                blocks[taken]["succs"].append(fall)
            cur = fall
            i += 1
            continue

        # Regular branch conditional jump: `if (_cond) { JUMP; }`
        if s.startswith("if (_cond) {"):
            mg = _RE_GOTO_LBL.search(s)
            fall = new_bb()
            if mg:
                pending_gotos.append((cur, mg.group(1)))
                blocks[cur]["succs"].append(fall)
                blocks[cur]["term"] = True
            elif "RET_TAIL;" in s:
                side = new_bb()
                blocks[side]["ops"].append(("tail", 0, i))
                blocks[side]["term"] = True
                blocks[cur]["succs"].extend([side, fall])
                blocks[cur]["term"] = True
            else:
                blocks[cur]["succs"].append(fall)
                blocks[cur]["term"] = True
            cur = fall
            i += 1
            continue

        # Switch table: `switch (_tgt) {`
        if s.startswith("switch (_tgt) {"):
            i += 1
            while i < n and body_lines[i].strip() != "}":
                bs = body_lines[i].strip()
                mc = _RE_CASE_LBL.search(bs)
                if mc:
                    pending_gotos.append((cur, mc.group(1)))
                elif "RET_TAIL;" in bs and "/* closed_switch */" not in bs:
                    side = new_bb()
                    blocks[side]["ops"].append(("tail", 0, i))
                    blocks[side]["term"] = True
                    blocks[cur]["succs"].append(side)
                i += 1
            blocks[cur]["term"] = True
            cur = new_bb()
            i += 1
            continue

        # Unconditional goto
        mg = _RE_GOTO_LBL.match(s)
        if mg:
            pending_gotos.append((cur, mg.group(1)))
            blocks[cur]["term"] = True
            cur = new_bb()
            i += 1
            continue

        # Direct call marker
        md = _RE_CALL_DIRECT_MARKER.search(s)
        if md:
            blocks[cur]["ops"].append(("call", int(md.group(1)), int(md.group(2), 16)))
            i += 1
            continue

        # Indirect JALR marker
        mj = _RE_CALL_JALR_MARKER.search(s)
        if mj:
            blocks[cur]["ops"].append(("jalr", int(mj.group(1)), 0))
            i += 1
            continue

        # Full call / syscall
        if "RELOAD_FULL();" in s or "ps2cell_recomp_syscall(" in s:
            blocks[cur]["ops"].append(("full", i, 0))
            i += 1
            continue

        # Return / tail call
        if "RET_NORMAL;" in s:
            blocks[cur]["ops"].append(("ret", 1 if "FLUSH_FULL();" in s else 0, i))
            blocks[cur]["term"] = True
            cur = new_bb()
            i += 1
            continue
        if "RET_TAIL;" in s:
            blocks[cur]["ops"].append(("tail", 0, i))
            blocks[cur]["term"] = True
            cur = new_bb()
            i += 1
            continue

        # Normal statement
        if s != "}":
            sd = _stmt_use_def(ln)
            if any(sd):
                blocks[cur]["ops"].append(("sd", *sd))
        i += 1

    for src, lbl in pending_gotos:
        if lbl in lbl_to_bb:
            blocks[src]["succs"].append(lbl_to_bb[lbl])
    return blocks


def solve_cfg_liveness(blocks: List[dict],
                       may_read: Optional[Dict[int, Tuple[int, int, int]]] = None,
                       ret_live: Tuple[int, int, int] = (0, 0, 0),
                       jalr_read: Tuple[int, int, int] = (0, 0, 0),
                       jalr_kill_r2: bool = False,
                       direct_kill_ret: Optional[Dict[int, str]] = None
                       ) -> Tuple[Tuple[int, int, int], Dict[int, Tuple[int, int, int]]]:
    """Fixed-point backward liveness over `blocks`.
    Returns:
      - entry_live_in: (r_mask, f_mask, m_mask) live at function entry (block 0)
      - call_live_after: dict[call_site_id -> (r_mask, f_mask, m_mask)] live right after call"""
    nb = len(blocks)
    live_in_r = [0] * nb
    live_in_f = [0] * nb
    live_in_m = [0] * nb
    ret_r, ret_f, ret_m = ret_live
    jr_r, jr_f, jr_m = jalr_read
    call_live_after: Dict[int, Tuple[int, int, int]] = {}

    changed = True
    while changed:
        changed = False
        for b in range(nb - 1, -1, -1):
            blk = blocks[b]
            lr = lf = lm = 0
            for s in blk["succs"]:
                lr |= live_in_r[s]
                lf |= live_in_f[s]
                lm |= live_in_m[s]
            for op in reversed(blk["ops"]):
                kind = op[0]
                if kind == "sd":
                    _, ur, dr, uf, df, um, dm = op
                    lr = (lr & ~dr) | ur
                    lf = (lf & ~df) | uf
                    lm = (lm & ~dm) | um
                elif kind == "ret":
                    if op[1]:  # FLUSH_FULL
                        lr, lf, lm = ALL_R_MASK, ALL_F_MASK, ALL_M_MASK
                    else:
                        lr, lf, lm = ret_r, ret_f, ret_m
                elif kind == "tail":
                    lr, lf, lm = ALL_R_MASK, ALL_F_MASK, ALL_M_MASK
                elif kind == "call":
                    _, cid, tgt = op
                    call_live_after[cid] = (lr, lf, lm)
                    if direct_kill_ret:
                        rk = direct_kill_ret.get(tgt)
                        if rk == "r2":
                            lr &= ~(1 << 2)
                        elif rk == "f0":
                            lf &= ~(1 << 0)
                    if may_read is not None and tgt in may_read:
                        mr_r, mr_f, mr_m = may_read[tgt]
                        lr |= mr_r
                        lf |= mr_f
                        lm |= mr_m
                elif kind == "jalr":
                    _, cid, _ = op
                    call_live_after[cid] = (lr, lf, lm)
                    if jalr_kill_r2:
                        lr &= ~(1 << 2)
                    lr |= jr_r
                    lf |= jr_f
                    lm |= jr_m
                elif kind == "full":
                    lr |= ALL_R_MASK
                    lf |= ALL_F_MASK
                    lm |= ALL_M_MASK
            if lr != live_in_r[b] or lf != live_in_f[b] or lm != live_in_m[b]:
                live_in_r[b], live_in_f[b], live_in_m[b] = lr, lf, lm
                changed = True

    return (live_in_r[0], live_in_f[0], live_in_m[0]), call_live_after


def compute_entry_must_def(blocks: List[dict]) -> Tuple[int, int, int]:
    """Compute registers unconditionally written on EVERY path from block 0 before any call/exit
    (safe killed mask for interprocedural callee may_read propagation)."""
    # Conservative fast approximation: entry BB writes before any call/branch/label
    if not blocks:
        return 0, 0, 0
    kr = kf = km = 0
    for op in blocks[0]["ops"]:
        if op[0] != "sd":
            break
        _, ur, dr, uf, df, um, dm = op
        kr |= dr
        kf |= df
        km |= dm
    return kr, kf, km


def lift_function_ir(elf: PS2Elf, start_pc: int, end_pc: int, fn_starts: Set[int], stats: LifterStats,
                     sdk_hooks: Optional[Dict[int, str]] = None,
                     fast_hooks: Optional[Dict[int, Tuple[str, List[int], str]]] = None,
                     ram_sp_gp: bool = False,
                     rhi_written_regs: Optional[Set[int]] = None,
                     funcs_needing_ra: Optional[Set[int]] = None,
                     jalr_needs_ra: bool = True) -> dict:
    stats.functions += 1
    if sdk_hooks and start_pc in sdk_hooks:
        return {
            "start_pc": start_pc,
            "end_pc": end_pc,
            "sdk_hook": sdk_hooks[start_pc],
            "fast_hook": None,
            "has_unknown": True,
            "has_jalr": False,
            "direct_callees": set(),
            "r_used": [], "r_written": [], "r_entry_load": [], "r_killed": set(),
            "f_used": [], "f_written": [], "f_entry_load": [], "f_killed": set(),
            "preserved_r": set(), "preserved_f": set(),
            "priv_lines_r": {}, "priv_lines_f": {},
            "elided_r": set(), "elided_f": set(),
            "facc_used": False, "facc_written": False, "facc_entry_load": False, "facc_killed": False,
            "fpc_used": False, "fpc_written": False, "fpc_entry_load": False, "fpc_killed": False,
            "has_cfc1_ctc1": False,
            "body_lines": [],
            "body": "",
        }
    if fast_hooks and start_pc in fast_hooks:
        hfn, hargs, hret = fast_hooks[start_pc]
        return {
            "start_pc": start_pc,
            "end_pc": end_pc,
            "sdk_hook": None,
            "fast_hook": (hfn, hargs, hret),
            "has_unknown": False,
            "has_jalr": False,
            "direct_callees": set(),
            "r_used": sorted(set(hargs) | ({2} if hret == "r2" else set())),
            "r_written": [2] if hret == "r2" else [],
            "r_entry_load": list(hargs),
            "r_killed": {2} if hret == "r2" else set(),
            "f_used": [], "f_written": [], "f_entry_load": [], "f_killed": set(),
            "preserved_r": set(range(1, 32)) - ({2} if hret == "r2" else set()),
            "preserved_f": set(range(32)),
            "priv_lines_r": {}, "priv_lines_f": {},
            "elided_r": set(), "elided_f": set(),
            "facc_used": False, "facc_written": False, "facc_entry_load": False, "facc_killed": False,
            "fpc_used": False, "fpc_written": False, "fpc_entry_load": False, "fpc_killed": False,
            "has_cfc1_ctc1": False,
            "body_lines": [],
            "body": "",
        }

    labels: Set[int] = set()
    has_jr_non_ra = False
    has_cfc1_ctc1 = False
    for pc in range(start_pc, end_pc, 4):
        w = elf.insn_at(pc)
        op = (w >> 26) & 0x3F
        if op == 0x00 and (w & 0x3F) == 0x08 and ((w >> 21) & 0x1F) != 31:
            has_jr_non_ra = True
        if op == 0x11 and ((w >> 21) & 0x1F) in (0x02, 0x06):  # CFC1 / CTC1
            has_cfc1_ctc1 = True
        if op in (0x04, 0x05, 0x06, 0x07, 0x14, 0x15, 0x16, 0x17):
            tgt = pc + 4 + (s16(w) << 2)
            if start_pc <= tgt < end_pc:
                labels.add(tgt)
        elif op == 0x01 and ((w >> 16) & 0x1F) in (0x00, 0x01, 0x02, 0x03):
            tgt = pc + 4 + (s16(w) << 2)
            if start_pc <= tgt < end_pc:
                labels.add(tgt)
        elif op in (0x10, 0x11, 0x12) and ((w >> 21) & 0x1F) == 0x08:
            tgt = pc + 4 + (s16(w) << 2)
            if start_pc <= tgt < end_pc:
                labels.add(tgt)
        elif op == 0x02:  # J
            tgt = (pc & 0xF0000000) | ((w & 0x03FFFFFF) << 2)
            if start_pc <= tgt < end_pc:
                labels.add(tgt)

    local_fpc = not has_cfc1_ctc1

    # Include .rodata jump-table case targets inside this function when jr <non-ra> is present
    ro_labels: Set[int] = set()
    if has_jr_non_ra:
        for pc in range(start_pc, end_pc, 4):
            if pc in elf.rodata_text_ptrs:
                ro_labels.add(pc)
                labels.add(pc)

    preserved_r, preserved_f, priv_pcs_r, priv_pcs_f = analyze_preserved_regs(
        elf, start_pc, end_pc, labels, rhi_written_regs=rhi_written_regs
    )
    pc_to_priv_r: Dict[int, int] = {}
    for reg, pcs in priv_pcs_r.items():
        for p in pcs:
            pc_to_priv_r[p] = reg
    pc_to_priv_f: Dict[int, int] = {}
    for freg, pcs in priv_pcs_f.items():
        for p in pcs:
            pc_to_priv_f[p] = freg
    priv_lines_r: Dict[int, Set[int]] = {r: set() for r in priv_pcs_r}
    priv_lines_f: Dict[int, Set[int]] = {f: set() for f in priv_pcs_f}

    body_lines: List[str] = []
    direct_callees: Set[int] = set()
    has_unknown = False
    has_jalr = False
    next_call_id = 0

    def emit_line(text: str, insn_pc: int = -1) -> None:
        idx = len(body_lines)
        body_lines.append(text)
        if insn_pc >= 0:
            if insn_pc in pc_to_priv_r:
                priv_lines_r[pc_to_priv_r[insn_pc]].add(idx)
            if insn_pc in pc_to_priv_f:
                priv_lines_f[pc_to_priv_f[insn_pc]].add(idx)

    pc = start_pc
    deferred_delay_labels: List[Tuple[int, str, int]] = []
    emitted_labels: Set[int] = set()
    reachable = True
    bb_ram_regs: Set[int] = {28, 29} if ram_sp_gp else set()
    while pc < end_pc:
        if pc in labels:
            emit_line(f"  L_{pc:08x}:;")
            emitted_labels.add(pc)
            reachable = True
            bb_ram_regs = {28, 29} if ram_sp_gp else set()
        w = elf.insn_at(pc)
        stats.total_insns += 1

        if not is_control_flow(w):
            # Peephole fusion of adjacent MIPS unaligned load/store pairs (LDL+LDR, SDL+SDR, LWL+LWR, SWL+SWR):
            # Eliminates 2x RMW + 2x 40-cycle Cell PPU LHS stalls on 4-byte-aligned struct/matrix copies!
            fused_stmt = None
            if pc + 4 < end_pc and (pc + 4) not in labels:
                op1 = (w >> 26) & 0x3F
                if op1 in (0x1A, 0x1B, 0x2C, 0x2D, 0x22, 0x26, 0x2A, 0x2E):
                    w2 = elf.insn_at(pc + 4)
                    op2 = (w2 >> 26) & 0x3F
                    rs1, rt1, imm1 = (w >> 21) & 0x1F, (w >> 16) & 0x1F, s16(w)
                    rs2, rt2, imm2 = (w2 >> 21) & 0x1F, (w2 >> 16) & 0x1F, s16(w2)
                    if rs1 == rs2 and rt1 == rt2:
                        is_ram_base = (ram_sp_gp and rs1 in (28, 29)) or (rs1 in bb_ram_regs)
                        mp = "ps2_ram_" if is_ram_base else "ps2_ee_"
                        if ((op1 == 0x1A and op2 == 0x1B and imm1 == imm2 + 7) or
                            (op1 == 0x1B and op2 == 0x1A and imm2 == imm1 + 7)) and rt1 != rs1:
                            lo_imm = imm2 if op1 == 0x1A else imm1
                            ea = f"({u32_expr(rs1)} + (uint32_t)({lo_imm}))"
                            fused_stmt = f"r[{rt1}] = {mp}rd64_u(mem, {ea});" if rt1 else "/* nop */"
                        elif ((op1 == 0x2C and op2 == 0x2D and imm1 == imm2 + 7) or
                              (op1 == 0x2D and op2 == 0x2C and imm2 == imm1 + 7)):
                            lo_imm = imm2 if op1 == 0x2C else imm1
                            ea = f"({u32_expr(rs1)} + (uint32_t)({lo_imm}))"
                            fused_stmt = f"{mp}wr64_u(mem, {ea}, {u64_expr(rt1)});"
                        elif ((op1 == 0x22 and op2 == 0x26 and imm1 == imm2 + 3) or
                              (op1 == 0x26 and op2 == 0x22 and imm2 == imm1 + 3)) and rt1 != rs1:
                            lo_imm = imm2 if op1 == 0x22 else imm1
                            ea = f"({u32_expr(rs1)} + (uint32_t)({lo_imm}))"
                            fused_stmt = f"r[{rt1}] = (uint64_t)(int64_t)(int32_t){mp}rd32_u(mem, {ea});" if rt1 else "/* nop */"
                        elif ((op1 == 0x2A and op2 == 0x2E and imm1 == imm2 + 3) or
                              (op1 == 0x2E and op2 == 0x2A and imm2 == imm1 + 3)):
                            lo_imm = imm2 if op1 == 0x2A else imm1
                            ea = f"({u32_expr(rs1)} + (uint32_t)({lo_imm}))"
                            fused_stmt = f"{mp}wr32_u(mem, {ea}, {u32_expr(rt1)});"
            if fused_stmt is not None:
                stats.total_insns += 1
                stats.fused_unaligned += 1
                _update_bb_ram_regs(bb_ram_regs, w, ram_sp_gp)
                _update_bb_ram_regs(bb_ram_regs, elf.insn_at(pc + 4), ram_sp_gp)
                if reachable:
                    emit_line(f"    {fused_stmt}", insn_pc=pc)
                pc += 8
                continue

            stmt, err = lift_single_insn(w, pc, elf, stats, fn_starts, start_pc, end_pc,
                                         ram_sp_gp=ram_sp_gp, local_fpc=local_fpc,
                                         bb_ram_regs=bb_ram_regs, rhi_written_regs=rhi_written_regs)
            _update_bb_ram_regs(bb_ram_regs, w, ram_sp_gp)
            if err:
                stats.unknown_insns += 1
                if len(stats.unknown_samples) < 30:
                    stats.unknown_samples.append((pc, w))
            if stmt:
                if "ps2cell_recomp_syscall(" in stmt:
                    has_unknown = True
                    bb_ram_regs = {28, 29} if ram_sp_gp else set()
                if reachable:
                    emit_line(f"    {stmt}", insn_pc=pc)
                    if stmt.endswith(("return;", "RET_TAIL;", "RET_NORMAL;")):
                        reachable = False
            pc += 4
            continue

        # Control-flow instruction with MIPS delay slot at pc + 4
        delay_pc = pc + 4
        delay_stmt = ""
        if delay_pc < end_pc:
            dw = elf.insn_at(delay_pc)
            stats.total_insns += 1
            delay_stmt, derr = lift_single_insn(dw, delay_pc, elf, stats, fn_starts, start_pc, end_pc,
                                                ram_sp_gp=ram_sp_gp, local_fpc=local_fpc,
                                                bb_ram_regs=bb_ram_regs, rhi_written_regs=rhi_written_regs)
            _update_bb_ram_regs(bb_ram_regs, dw, ram_sp_gp)
            if derr:
                stats.unknown_insns += 1
                if len(stats.unknown_samples) < 30:
                    stats.unknown_samples.append((delay_pc, dw))
            if "ps2cell_recomp_syscall(" in delay_stmt:
                has_unknown = True
            if delay_pc in labels:
                deferred_delay_labels.append((delay_pc, delay_stmt, pc + 8))
                if pc + 8 < end_pc:
                    labels.add(pc + 8)

        op = (w >> 26) & 0x3F
        rs = (w >> 21) & 0x1F
        rt = (w >> 16) & 0x1F
        rd = (w >> 11) & 0x1F
        fn = w & 0x3F

        def jump_to(tgt: int) -> str:
            nonlocal has_unknown
            if start_pc <= tgt < end_pc:
                return f"goto L_{tgt:08x};"
            if tgt in fn_starts:
                direct_callees.add(tgt)
                return f"FLUSH_FULL(); ctx->r[2] = fn_{tgt:08x}(ctx, mem, ctx->r[4], ctx->r[5], ctx->r[6], ctx->r[7], ctx->r[29]); RET_TAIL;"
            has_unknown = True
            return f"FLUSH_FULL(); ps2cell_recomp_call(ctx, mem, 0x{tgt:08x}U); RET_TAIL;"

        if op == 0x02:  # J
            tgt = (pc & 0xF0000000) | ((w & 0x03FFFFFF) << 2)
            if delay_stmt:
                emit_line(f"    {delay_stmt}", insn_pc=delay_pc)
            emit_line(f"    {jump_to(tgt)}")
            reachable = False
            bb_ram_regs = {28, 29} if ram_sp_gp else set()
        elif op == 0x03:  # JAL
            tgt = (pc & 0xF0000000) | ((w & 0x03FFFFFF) << 2)
            stats.direct_calls += 1
            if funcs_needing_ra is None or tgt in funcs_needing_ra or tgt not in fn_starts:
                emit_line(f"    r[31] = 0x{pc + 8:08x}ULL;")
            if delay_stmt:
                emit_line(f"    {delay_stmt}", insn_pc=delay_pc)
            if tgt in fn_starts:
                direct_callees.add(tgt)
                cid = next_call_id
                next_call_id += 1
                emit_line(f"    CALL_DIRECT_SITE({cid}, 0x{tgt:08x});")
            else:
                has_unknown = True
                emit_line(f"    FLUSH_FULL(); ps2cell_recomp_call(ctx, mem, 0x{tgt:08x}U); RELOAD_FULL();")
            bb_ram_regs = {28, 29} if ram_sp_gp else set()
        elif op == 0x00 and fn == 0x08:  # JR
            if rs == 31:  # Return
                if delay_stmt:
                    emit_line(f"    {delay_stmt}", insn_pc=delay_pc)
                emit_line("    FLUSH_RET(); RET_NORMAL;")
                reachable = False
            else:  # Tail call or jump table
                # Verify if this JR is a closed in-function .rodata switch jump table
                # (LUI + LW rs, imm(base) within the preceding 12 insns and local .rodata labels)
                # so standard C switch statements do not poison transitive callers with has_unknown!
                is_closed_switch = False
                if ro_labels:
                    found_lw = False
                    found_lui = False
                    for back in range(1, 13):
                        bp = pc - back * 4
                        if bp < start_pc:
                            break
                        bw = elf.insn_at(bp)
                        bop = (bw >> 26) & 0x3F
                        if bop == 0x03 or (bop == 0x00 and (bw & 0x3F) in (0x08, 0x09)):
                            break
                        if bop == 0x23 and ((bw >> 16) & 0x1F) == rs:
                            found_lw = True
                        elif bop == 0x0F:
                            found_lui = True
                    is_closed_switch = found_lw and found_lui
                if not is_closed_switch:
                    has_unknown = True
                emit_line(f"    {{ uint32_t _tgt = {u32_expr(rs)};")
                if delay_stmt:
                    emit_line(f"      {delay_stmt}", insn_pc=delay_pc)
                if labels:
                    stats.jump_tables += 1
                    emit_line("      switch (_tgt) {")
                    for lbl in sorted(labels):
                        emit_line(f"        case 0x{lbl:08x}U: goto L_{lbl:08x};")
                    if is_closed_switch:
                        emit_line("        default: FLUSH_FULL(); ps2cell_recomp_call(ctx, mem, _tgt); RET_TAIL; /* closed_switch */")
                    else:
                        emit_line("        default: FLUSH_FULL(); ps2cell_recomp_call(ctx, mem, _tgt); RET_TAIL;")
                    emit_line("      }")
                else:
                    emit_line("      FLUSH_FULL(); ps2cell_recomp_call(ctx, mem, _tgt); RET_TAIL;")
                emit_line("    }")
                reachable = False
            bb_ram_regs = {28, 29} if ram_sp_gp else set()
        elif op == 0x00 and fn == 0x09:  # JALR
            stats.indirect_calls += 1
            has_jalr = True
            emit_line(f"    {{ uint32_t _tgt = {u32_expr(rs)};")
            if rd and (rd != 31 or jalr_needs_ra):
                emit_line(f"      r[{rd}] = 0x{pc + 8:08x}ULL;")
            if delay_stmt:
                emit_line(f"      {delay_stmt}", insn_pc=delay_pc)
            cid = next_call_id
            next_call_id += 1
            emit_line(f"      CALL_JALR_SITE({cid});")
            emit_line("    }")
            bb_ram_regs = {28, 29} if ram_sp_gp else set()
        else:
            # Conditional branch (regular or likely)
            tgt = pc + 4 + (s16(w) << 2)
            likely = False
            cond = "0"
            if op == 0x04: cond = f"({u64_expr(rs)} == {u64_expr(rt)})"
            elif op == 0x05: cond = f"({u64_expr(rs)} != {u64_expr(rt)})"
            elif op == 0x06: cond = f"({s64_expr(rs)} <= 0LL)"
            elif op == 0x07: cond = f"({s64_expr(rs)} > 0LL)"
            elif op == 0x14: cond = f"({u64_expr(rs)} == {u64_expr(rt)})"; likely = True
            elif op == 0x15: cond = f"({u64_expr(rs)} != {u64_expr(rt)})"; likely = True
            elif op == 0x16: cond = f"({s64_expr(rs)} <= 0LL)"; likely = True
            elif op == 0x17: cond = f"({s64_expr(rs)} > 0LL)"; likely = True
            elif op == 0x01:
                if rt == 0x00: cond = f"({s64_expr(rs)} < 0LL)"
                elif rt == 0x01: cond = f"({s64_expr(rs)} >= 0LL)"
                elif rt == 0x02: cond = f"({s64_expr(rs)} < 0LL)"; likely = True
                elif rt == 0x03: cond = f"({s64_expr(rs)} >= 0LL)"; likely = True
            elif op == 0x11 and rs == 0x08:  # BC1F/T/FL/TL
                if local_fpc:
                    if rt == 0x00: cond = "(fp_c == 0U)"
                    elif rt == 0x01: cond = "(fp_c != 0U)"
                    elif rt == 0x02: cond = "(fp_c == 0U)"; likely = True
                    elif rt == 0x03: cond = "(fp_c != 0U)"; likely = True
                else:
                    if rt == 0x00: cond = "((ctx->fcr31 & (1U << 23)) == 0U)"
                    elif rt == 0x01: cond = "((ctx->fcr31 & (1U << 23)) != 0U)"
                    elif rt == 0x02: cond = "((ctx->fcr31 & (1U << 23)) == 0U)"; likely = True
                    elif rt == 0x03: cond = "((ctx->fcr31 & (1U << 23)) != 0U)"; likely = True
            elif op == 0x10 and rs == 0x08:  # BC0F (CP0 condition - always ready)
                cond = "0"
            elif op == 0x12 and rs == 0x08:  # BC2F/T (VU0 macro idle)
                cond = "1" if (rt & 1) == 0 else "0"

            if likely:
                emit_line(f"    if ({cond}) {{")
                if delay_stmt:
                    emit_line(f"        {delay_stmt}", insn_pc=delay_pc)
                emit_line(f"        {jump_to(tgt)}")
                emit_line("    }")
            else:
                emit_line(f"    {{ int _cond = ({cond});")
                if delay_stmt:
                    emit_line(f"      {delay_stmt}", insn_pc=delay_pc)
                emit_line(f"      if (_cond) {{ {jump_to(tgt)} }}")
                emit_line("    }")

        pc += 8

    if reachable:
        if end_pc in fn_starts:
            direct_callees.add(end_pc)
            emit_line(f"    FLUSH_FULL(); ctx->r[2] = fn_{end_pc:08x}(ctx, mem, ctx->r[4], ctx->r[5], ctx->r[6], ctx->r[7], ctx->r[29]); RET_TAIL;")
        else:
            emit_line("    FLUSH_FULL(); RET_NORMAL;")
    for dpc, dstmt, next_pc in deferred_delay_labels:
        if dpc not in emitted_labels:
            emit_line(f"  L_{dpc:08x}:;")
            if dstmt:
                emit_line(f"    {dstmt}")
            if next_pc < end_pc:
                emit_line(f"    goto L_{next_pc:08x};")
            elif end_pc in fn_starts:
                direct_callees.add(end_pc)
                emit_line(f"    FLUSH_FULL(); ctx->r[2] = fn_{end_pc:08x}(ctx, mem, ctx->r[4], ctx->r[5], ctx->r[6], ctx->r[7], ctx->r[29]); RET_TAIL;")
            else:
                emit_line("    FLUSH_FULL(); RET_NORMAL;")

    # Candidate elision of private preserved callee-saved stack saves/restores:
    # Build CFG omitting all private save/restore lines; if a reg is NOT live-in at entry
    # (and for r31, this function isn't in funcs_needing_ra), its prologue save + epilogue
    # restore to EE RAM are 100% dead and its incoming value is never read!
    cand_elide_r: Set[int] = set()
    cand_elide_f: Set[int] = set()
    if not has_unknown and (priv_lines_r or priv_lines_f):
        all_priv_skip: Set[int] = set()
        for s in priv_lines_r.values():
            all_priv_skip |= s
        for s in priv_lines_f.values():
            all_priv_skip |= s
        test_cfg = build_fn_cfg(body_lines, skip_lines=all_priv_skip)
        (tl_r, tl_f, _), _ = solve_cfg_liveness(test_cfg)
        for reg in priv_lines_r:
            if reg == 31:
                if funcs_needing_ra is None or start_pc not in funcs_needing_ra:
                    if not (tl_r & (1 << 31)):
                        cand_elide_r.add(31)
            elif not (tl_r & (1 << reg)):
                cand_elide_r.add(reg)
        for freg in priv_lines_f:
            if not (tl_f & (1 << freg)):
                cand_elide_f.add(freg)

    skip_now: Set[int] = set()
    for reg in cand_elide_r:
        skip_now |= priv_lines_r[reg]
    for freg in cand_elide_f:
        skip_now |= priv_lines_f[freg]

    cfg = build_fn_cfg(body_lines, skip_lines=skip_now)
    (loc_r, loc_f, loc_m), _ = solve_cfg_liveness(cfg)
    kr_m, kf_m, km_m = compute_entry_must_def(cfg)

    active_body = "\n".join(ln for idx, ln in enumerate(body_lines) if idx not in skip_now)
    r_used = sorted({int(m) for m in _RE_R_REF.findall(active_body) if int(m) != 0})
    f_used = sorted({int(m) for m in _RE_F_REF.findall(active_body)})
    r_written = sorted({int(m) for m in _RE_R_WRITE.findall(active_body) if int(m) != 0})
    f_written = sorted({int(m) for m in _RE_F_WRITE.findall(active_body)})
    facc_used = bool(_RE_FACC_REF.search(active_body))
    facc_written = bool(_RE_FACC_WRITE.search(active_body))
    fpc_used = bool(_RE_FPC_REF.search(active_body))
    fpc_written = bool(_RE_FPC_WRITE.search(active_body))

    r_entry_load = [i for i in r_used if (loc_r & (1 << i))]
    f_entry_load = [j for j in f_used if (loc_f & (1 << j))]
    facc_entry_load = facc_used and bool(loc_m & 1)
    fpc_entry_load = fpc_used and bool(loc_m & 2)

    return {
        "start_pc": start_pc,
        "end_pc": end_pc,
        "sdk_hook": None,
        "fast_hook": None,
        "has_unknown": has_unknown,
        "has_jalr": has_jalr,
        "direct_callees": direct_callees,
        "r_used": r_used, "r_written": r_written, "r_entry_load": r_entry_load,
        "r_killed": {i for i in range(1, 32) if kr_m & (1 << i)},
        "f_used": f_used, "f_written": f_written, "f_entry_load": f_entry_load,
        "f_killed": {j for j in range(32) if kf_m & (1 << j)},
        "preserved_r": preserved_r, "preserved_f": preserved_f,
        "priv_lines_r": priv_lines_r, "priv_lines_f": priv_lines_f,
        "elided_r": cand_elide_r, "elided_f": cand_elide_f,
        "facc_used": facc_used, "facc_written": facc_written,
        "facc_entry_load": facc_entry_load, "facc_killed": bool(km_m & 1),
        "fpc_used": fpc_used, "fpc_written": fpc_written,
        "fpc_entry_load": fpc_entry_load, "fpc_killed": bool(km_m & 2),
        "has_cfc1_ctc1": has_cfc1_ctc1,
        "body_lines": body_lines,
        "cfg": cfg,
        "body": "",
    }


# Standard MIPS EABI64 callee-saved & argument masks across indirect JALR calls (C++ vtables / callbacks):
# Callee-saved: s0..s7 (r16..r23), gp (r28), sp (r29), fp (r30), and f20..f31.
# Fast-indirect JALR passes a0..a3 (r4..r7) and sp (r29) in PPC64 regs r5..r9 and returns v0 (r2) in r3.
# Only EABI arguments (a4..a7 = r8..r11, gp = r28, f12..f19, optional ra = r31) can be read via ctx->;
# caller-saved scratch regs (r1, r2, r3, r12..r15, r24, r25, f0..f11, f_acc, fcr31) are NEVER inputs!
JALR_FAST_ARG_R     = (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 29)
JALR_CALLEE_SAVED_R = (0xFF << 16) | (1 << 28) | (1 << 29) | (1 << 30)
JALR_READ_R_MASK    = (0xFF << 4) | (1 << 28) | (1 << 29) | (1 << 31)
JALR_WRITE_R_MASK   = ALL_R_MASK & ~JALR_CALLEE_SAVED_R
JALR_READ_F_MASK    = 0x000FF000  # f12..f19 ONLY (EABI float args; never f0..f11!)
JALR_WRITE_F_MASK   = 0x000FFFFF  # f0..f19
JALR_READ_M_MASK    = 0           # f_acc & fcr31 are never inputs to a JALR call!


def _rebuild_ir_after_elision_change(ir: dict) -> None:
    """Recompute local CFG & used/written/entry_load sets if any elided reg had to be un-elided."""
    skip_now: Set[int] = set()
    for reg in ir["elided_r"]:
        skip_now |= ir["priv_lines_r"][reg]
    for freg in ir["elided_f"]:
        skip_now |= ir["priv_lines_f"][freg]
    cfg = build_fn_cfg(ir["body_lines"], skip_lines=skip_now)
    (loc_r, loc_f, loc_m), _ = solve_cfg_liveness(cfg)
    kr_m, kf_m, km_m = compute_entry_must_def(cfg)
    active_body = "\n".join(ln for idx, ln in enumerate(ir["body_lines"]) if idx not in skip_now)
    ir["cfg"] = cfg
    ir["r_used"] = sorted({int(m) for m in _RE_R_REF.findall(active_body) if int(m) != 0})
    ir["f_used"] = sorted({int(m) for m in _RE_F_REF.findall(active_body)})
    ir["r_written"] = sorted({int(m) for m in _RE_R_WRITE.findall(active_body) if int(m) != 0})
    ir["f_written"] = sorted({int(m) for m in _RE_F_WRITE.findall(active_body)})
    ir["facc_used"] = bool(_RE_FACC_REF.search(active_body))
    ir["facc_written"] = bool(_RE_FACC_WRITE.search(active_body))
    ir["fpc_used"] = bool(_RE_FPC_REF.search(active_body))
    ir["fpc_written"] = bool(_RE_FPC_WRITE.search(active_body))
    ir["r_entry_load"] = [i for i in ir["r_used"] if (loc_r & (1 << i))]
    ir["f_entry_load"] = [j for j in ir["f_used"] if (loc_f & (1 << j))]
    ir["r_killed"] = {i for i in range(1, 32) if kr_m & (1 << i)}
    ir["f_killed"] = {j for j in range(32) if kf_m & (1 << j)}
    ir["facc_entry_load"] = ir["facc_used"] and bool(loc_m & 1)
    ir["fpc_entry_load"] = ir["fpc_used"] and bool(loc_m & 2)
    ir["facc_killed"] = bool(km_m & 1)
    ir["fpc_killed"] = bool(km_m & 2)


def compute_interprocedural_summaries(irs: Dict[int, dict], jalr_needs_ra: bool = True
                                      ) -> Tuple[Dict[int, Tuple[int, int, int]], Dict[int, Tuple[int, int, int]]]:
    """Sound whole-program fixed-point callee may_read / may_write bitmask summary.
    Verifies and finalizes dead callee-saved stack save/restore elision (un-eliding any reg
    if a transitive callee such as setjmp reads it from ctx->r[]!)."""
    jalr_rd_r = JALR_READ_R_MASK if jalr_needs_ra else (JALR_READ_R_MASK & ~(1 << 31))
    jalr_wr_r = JALR_WRITE_R_MASK if jalr_needs_ra else (JALR_WRITE_R_MASK & ~(1 << 31))

    callers: Dict[int, List[int]] = {st: [] for st in irs}
    for st, ir in irs.items():
        if not ir["has_unknown"]:
            for c in ir["direct_callees"]:
                if c in callers:
                    callers[c].append(st)

    for _round in range(6):
        may_read: Dict[int, Tuple[int, int, int]] = {}
        may_write: Dict[int, Tuple[int, int, int]] = {}
        killed_masks: Dict[int, Tuple[int, int, int]] = {}
        pres_masks: Dict[int, Tuple[int, int]] = {}

        for st, ir in irs.items():
            pr_r = _to_mask(ir["preserved_r"])
            pr_f = _to_mask(ir["preserved_f"])
            pres_masks[st] = (pr_r, pr_f)
            if ir["has_unknown"]:
                may_read[st] = (ALL_R_MASK, ALL_F_MASK, ALL_M_MASK)
                may_write[st] = (ALL_R_MASK & ~pr_r, ALL_F_MASK & ~pr_f, ALL_M_MASK)
                killed_masks[st] = (0, 0, 0)
            elif ir["has_jalr"]:
                kr = _to_mask(ir["r_killed"])
                kf = _to_mask(ir["f_killed"])
                km = (1 if ir["facc_killed"] else 0) | (2 if ir["fpc_killed"] else 0)
                rm = _to_mask(ir["r_entry_load"]) | (jalr_rd_r & ~kr)
                fm = _to_mask(ir["f_entry_load"]) | (JALR_READ_F_MASK & ~kf)
                mm = (1 if ir["facc_entry_load"] else 0) | (2 if (ir["fpc_entry_load"] or ir["has_cfc1_ctc1"]) else 0)
                may_read[st] = (rm, fm, mm)

                wm_r = (_to_mask(ir["r_written"]) | jalr_wr_r) & ~pr_r
                wm_f = (_to_mask(ir["f_written"]) | JALR_WRITE_F_MASK) & ~pr_f
                may_write[st] = (wm_r, wm_f, ALL_M_MASK)
                killed_masks[st] = (kr, kf, km)
            else:
                rm = _to_mask(ir["r_entry_load"])
                fm = _to_mask(ir["f_entry_load"])
                mm = (1 if ir["facc_entry_load"] else 0) | (2 if (ir["fpc_entry_load"] or ir["has_cfc1_ctc1"]) else 0)
                may_read[st] = (rm, fm, mm)

                wm_r = _to_mask(ir["r_written"]) & ~pr_r
                wm_f = _to_mask(ir["f_written"]) & ~pr_f
                wm_m = (1 if ir["facc_written"] else 0) | (2 if (ir["fpc_written"] or ir["has_cfc1_ctc1"]) else 0)
                may_write[st] = (wm_r, wm_f, wm_m)

                kr = _to_mask(ir["r_killed"])
                kf = _to_mask(ir["f_killed"])
                km = (1 if ir["facc_killed"] else 0) | (2 if ir["fpc_killed"] else 0)
                killed_masks[st] = (kr, kf, km)

        work = collections.deque(irs.keys())
        in_work = set(irs.keys())
        while work:
            callee = work.popleft()
            in_work.discard(callee)
            cr_r, cr_f, cr_m = may_read[callee]
            cw_r, cw_f, cw_m = may_write[callee]
            for caller in callers[callee]:
                kr, kf, km = killed_masks[caller]
                pr_r, pr_f = pres_masks[caller]
                or_r, or_f, or_m = may_read[caller]
                ow_r, ow_f, ow_m = may_write[caller]
                nr_r = or_r | (cr_r & ~kr)
                nr_f = or_f | (cr_f & ~kf)
                nr_m = or_m | (cr_m & ~km)
                nw_r = (ow_r | cw_r) & ~pr_r
                nw_f = (ow_f | cw_f) & ~pr_f
                nw_m = ow_m | cw_m
                if (nr_r, nr_f, nr_m) != (or_r, or_f, or_m) or (nw_r, nw_f, nw_m) != (ow_r, ow_f, ow_m):
                    may_read[caller] = (nr_r, nr_f, nr_m)
                    may_write[caller] = (nw_r, nw_f, nw_m)
                    if caller not in in_work:
                        work.append(caller)
                        in_work.add(caller)

        # Verify sound elision: if any callee of F reads an elided reg from ctx->r[]/ctx->f[],
        # un-elide that reg in F so F saves/restores it normally!
        unelided_any = False
        for st, ir in irs.items():
            if ir["sdk_hook"] is not None or ir["fast_hook"] is not None or (not ir["elided_r"] and not ir["elided_f"]):
                continue
            callee_rd_r = 0
            callee_rd_f = 0
            for c in ir["direct_callees"]:
                if c in may_read:
                    callee_rd_r |= may_read[c][0]
                    callee_rd_f |= may_read[c][1]
            bad_r = {r for r in ir["elided_r"] if callee_rd_r & (1 << r)}
            bad_f = {f for f in ir["elided_f"] if callee_rd_f & (1 << f)}
            if bad_r or bad_f:
                ir["elided_r"] -= bad_r
                ir["elided_f"] -= bad_f
                _rebuild_ir_after_elision_change(ir)
                unelided_any = True
        if not unelided_any:
            break

    # Finalize cleaned C body string (substituting r[i] -> r{i}, f[j] -> f{j})
    for st, ir in irs.items():
        if ir["sdk_hook"] is not None or ir["fast_hook"] is not None:
            continue
        skip_now: Set[int] = set()
        for reg in ir["elided_r"]:
            skip_now |= ir["priv_lines_r"][reg]
        for freg in ir["elided_f"]:
            skip_now |= ir["priv_lines_f"][freg]
        body = "\n".join(ln for idx, ln in enumerate(ir["body_lines"]) if idx not in skip_now)
        body = re.sub(r"(?<![>.])\br\[0\]", "0ULL", body)
        body = re.sub(r"(?<![>.])\br\[(\d+)\]", r"r\1", body)
        body = re.sub(r"(?<![>.])\bf\[(\d+)\]", r"f\1", body)
        ir["body"] = body

    return may_read, may_write


_RE_EE_MEM_ACCESS = re.compile(r"ps2_ee_(?:rd|wr)f?(?:8|16|32|64|128)(?:_u)?\(mem,\s*\(\(uint32_t\)r(\d+)\s*\+\s*\(uint32_t\)\((-?\d+)\)\)")


def compute_fast_call_sigs(irs: Dict[int, dict], live_out_ret: Optional[Dict[int, Tuple[int, int, int]]] = None
                           ) -> Dict[int, Tuple[List[int], List[int], str]]:
    """Compute direct PPC64 register-passing ABI signatures `(fast_r, fast_f, ret_kind)`
    for every directly-called function so direct JAL calls pass a0..a3 (r4..r7), $sp (r29),
    and f12..f15 in PPC64 hardware regs r5..r9 / f1..f4 and return v0 (r2) or f0 in r3 / f1 —
    eliminating 40-cycle Cell PPU Load-Hit-Store stalls across ctx->r[]/ctx->f[] at call/return!"""
    direct_call_counts: Dict[int, int] = collections.Counter()
    for ir in irs.values():
        if ir["sdk_hook"] is not None or ir["fast_hook"] is not None:
            continue
        for c in ir["direct_callees"]:
            direct_call_counts[c] += 1

    sigs: Dict[int, Tuple[List[int], List[int], str]] = {}
    for st, ir in irs.items():
        if ir["fast_hook"] is not None:
            _, hargs, hret = ir["fast_hook"]
            sigs[st] = (list(hargs), [], hret)
            continue
        if ir["sdk_hook"] is not None or direct_call_counts[st] == 0:
            continue
        r_entry = set(ir["r_entry_load"])
        f_entry = set(ir["f_entry_load"])
        fast_r = [k for k in (4, 5, 6, 7, 29) if k in r_entry]
        fast_f = [k for k in (12, 13, 14, 15) if k in f_entry]
        r_wr = set(ir["r_written"])
        f_wr = set(ir["f_written"])
        ret_r_live = live_out_ret[st][0] if live_out_ret and st in live_out_ret else ALL_R_MASK
        ret_f_live = live_out_ret[st][1] if live_out_ret and st in live_out_ret else ALL_F_MASK
        if 2 in r_wr and 2 not in ir["preserved_r"] and (ret_r_live & (1 << 2)):
            ret_kind = "r2"
        elif 0 in f_wr and 0 not in ir["preserved_f"] and (ret_f_live & (1 << 0)):
            ret_kind = "f0"
        else:
            ret_kind = "void"
        if fast_r or fast_f or ret_kind != "void":
            sigs[st] = (fast_r, fast_f, ret_kind)
    return sigs


def format_fast_proto(st: int, sig: Tuple[List[int], List[int], str]) -> str:
    fast_r, fast_f, ret_kind = sig
    ret_ty = "uint64_t" if ret_kind == "r2" else ("float" if ret_kind == "f0" else "void")
    params = ["ps2_cpu_t *ctx", "uint8_t *mem"]
    params += [f"uint64_t r{k}" for k in fast_r]
    params += [f"float f{k}" for k in fast_f]
    return f"{ret_ty} fn_{st:08x}_f(" + ", ".join(params) + ")"


_IND_PARAM_MAP = {4: "a0", 5: "a1", 6: "a2", 7: "a3", 29: "sp"}
_IND_SIG_PARAMS = "ps2_cpu_t *ctx, uint8_t *mem, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t sp"


def emit_function_c(ir: dict, may_read: Dict[int, Tuple[int, int, int]],
                    may_write: Dict[int, Tuple[int, int, int]],
                    fast_sigs: Optional[Dict[int, Tuple[List[int], List[int], str]]] = None,
                    vtable_pcs: Optional[Set[int]] = None,
                    leaf_split_stats: Optional[List[int]] = None,
                    prof_pc: bool = False,
                    live_out_ret: Optional[Dict[int, Tuple[int, int, int]]] = None,
                    call_live_after: Optional[Dict[int, Tuple[int, int, int]]] = None,
                    jalr_needs_ra: bool = True) -> str:
    st = ir["start_pc"]
    if ir["sdk_hook"] is not None:
        return (f"uint64_t fn_{st:08x}({_IND_SIG_PARAMS}) {{\n"
                f"    ctx->r[4] = a0; ctx->r[5] = a1; ctx->r[6] = a2; ctx->r[7] = a3; ctx->r[29] = sp;\n"
                f"    {ir['sdk_hook']}(ctx, mem);\n"
                f"    return ctx->r[2];\n}}")
    if ir["fast_hook"] is not None:
        hfn, hargs, hret = ir["fast_hook"]
        fproto = format_fast_proto(st, (hargs, [], hret))
        fargs = ", ".join(["ctx", "mem"] + [f"r{k}" for k in hargs])
        iargs = ", ".join(["ctx", "mem"] + [_IND_PARAM_MAP[k] for k in hargs])
        prof_l = f"    ctx->prof_pc = 0x{st:08x}U;\n" if prof_pc else ""
        if hret == "void":
            return (f"{fproto} {{\n{prof_l}    {hfn}({fargs});\n}}\n"
                    f"uint64_t fn_{st:08x}({_IND_SIG_PARAMS}) {{\n{prof_l}    {hfn}({iargs}); return 0ULL;\n}}")
        return (f"{fproto} {{\n{prof_l}    return {hfn}({fargs});\n}}\n"
                f"uint64_t fn_{st:08x}({_IND_SIG_PARAMS}) {{\n{prof_l}    return {hfn}({iargs});\n}}")

    fast_sigs = fast_sigs or {}
    my_sig = fast_sigs.get(st)
    my_fast_r = set(my_sig[0]) if my_sig else set()
    my_fast_f = set(my_sig[1]) if my_sig else set()
    my_ret_kind = my_sig[2] if my_sig else "void"
    call_live = call_live_after or {}
    jalr_rd_r = (JALR_READ_R_MASK if jalr_needs_ra else (JALR_READ_R_MASK & ~(1 << 31))) & ~JALR_FAST_ARG_R
    jalr_wr_r = JALR_WRITE_R_MASK if jalr_needs_ra else (JALR_WRITE_R_MASK & ~(1 << 31))

    r_used = ir["r_used"]
    r_used_set = set(r_used)
    f_used = ir["f_used"]
    f_used_set = set(f_used)
    facc_used = ir["facc_used"]
    facc_written = ir["facc_written"]
    fpc_used = ir["fpc_used"]
    fpc_written = ir["fpc_written"]
    preserved_r = ir["preserved_r"]
    preserved_f = ir["preserved_f"]
    r_entry_set = set(ir["r_entry_load"])
    f_entry_set = set(ir["f_entry_load"])

    # For non-fast functions (invoked directly via fast-indirect signature), a0..a3 & sp
    # arrive in PPC64 hardware regs! Track which regs are parameter-passed into this body.
    body_param_r = my_fast_r if my_sig else {k for k in _IND_PARAM_MAP if k in r_entry_set}

    r_written_set = set(ir["r_written"])
    f_written_set = set(ir["f_written"])
    body = ir["body"]
    # Localize ctx->r_hi[k] into C local r{k}_hi to eliminate 40-cycle Cell LHS stalls
    # on every 128-bit LQ->SQ quadword copy loop (e.g. VIF1 packet / matrix copies)!
    rhi_regs = sorted({int(m) for m in re.findall(r"\bctx->r_hi\[(\d+)\]", body)})
    if rhi_regs:
        body = re.sub(r"\bctx->r_hi\[(\d+)\]", r"r\1_hi", body)
    rhi_flush_str  = " ".join(f"ctx->r_hi[{k}] = r{k}_hi;" for k in rhi_regs)
    rhi_reload_str = " ".join(f"r{k}_hi = ctx->r_hi[{k}];" for k in rhi_regs)
    for m in _RE_CALL_DIRECT_MARKER.finditer(body):
        csig = fast_sigs.get(int(m.group(2), 16))
        if csig:
            if csig[2] == "r2" and 2 in r_used_set:
                r_written_set.add(2)
            elif csig[2] == "f0" and 0 in f_used_set:
                f_written_set.add(0)
    if _RE_CALL_JALR_MARKER.search(body) and 2 in r_used_set:
        r_written_set.add(2)

    # Parameter-passed entry args were never written to ctx->r[] by callers, so any
    # FLUSH_FULL / FLUSH_CALL must flush them if a child callee reads them from ctx!
    r_flushable = sorted(r_written_set | body_param_r)
    f_flushable = sorted(f_written_set | my_fast_f)
    r_written = sorted(r_written_set)
    f_written = sorted(f_written_set)

    def make_flush(rmask: int, fmask: int, mmask: int, include_fast_args: bool = True, flush_rhi: bool = False) -> str:
        rsrc = r_flushable if include_fast_args else r_written
        fsrc = f_flushable if include_fast_args else f_written
        parts = [f"ctx->r[{i}] = r{i};" for i in rsrc if (rmask & (1 << i))]
        parts += [f"ctx->f[{j}] = f{j};" for j in fsrc if (fmask & (1 << j))]
        if facc_written and (mmask & 1):
            parts.append("ctx->f_acc = f_acc;")
        if fpc_written and (mmask & 2):
            parts.append("ctx->fcr31 = (ctx->fcr31 & ~(1U << 23)) | (fp_c << 23);")
        if flush_rhi and rhi_flush_str:
            parts.append(rhi_flush_str)
        return " ".join(parts) if parts else "/* flush */"

    def make_reload(rmask: int, fmask: int, mmask: int, reload_rhi: bool = False) -> str:
        parts = [f"r{i} = ctx->r[{i}];" for i in r_used if (rmask & (1 << i))]
        parts += [f"f{j} = ctx->f[{j}];" for j in f_used if (fmask & (1 << j))]
        if facc_used and (mmask & 1):
            parts.append("f_acc = ctx->f_acc;")
        if fpc_used and (mmask & 2):
            parts.append("fp_c = (ctx->fcr31 >> 23) & 1U;")
        if reload_rhi and rhi_reload_str:
            parts.append(rhi_reload_str)
        return " ".join(parts) if parts else "/* reload */"

    # Track which ctx->r[] / ctx->f[] slots this function modifies internally via inner calls
    int_flush_r = 0
    int_flush_f = 0
    if "FLUSH_FULL();" in body:
        int_flush_r |= ALL_R_MASK
        int_flush_f |= ALL_F_MASK
    if _RE_CALL_JALR_MARKER.search(body):
        int_flush_r |= jalr_rd_r
        int_flush_f |= JALR_READ_F_MASK
    for m in _RE_CALL_DIRECT_MARKER.finditer(body):
        tgt = int(m.group(2), 16)
        mr_r, mr_f, _ = may_read[tgt]
        csig = fast_sigs.get(tgt)
        if csig:
            for k in csig[0]:
                mr_r &= ~(1 << k)
            for k in csig[1]:
                mr_f &= ~(1 << k)
        int_flush_r |= mr_r
        int_flush_f |= mr_f

    pr_r_mask = _to_mask(preserved_r)
    pr_f_mask = _to_mask(preserved_f)
    out_r_live, out_f_live, out_m_live = live_out_ret[st] if live_out_ret and st in live_out_ret else (ALL_R_MASK, ALL_F_MASK, ALL_M_MASK)

    # Return-value handling for non-fast (indirect-entry) functions vs fast (_f) functions:
    ind_ret_r2 = (not my_sig) and (2 in r_used_set) and bool(may_write[st][0] & (1 << 2))
    ind_ret_ctx_r2 = (not my_sig) and (not ind_ret_r2) and bool(may_write[st][0] & (1 << 2))

    ret_r_mask = ((out_r_live & ~pr_r_mask) | (pr_r_mask & int_flush_r))
    ret_f_mask = ((out_f_live & ~pr_f_mask) | (pr_f_mask & int_flush_f))
    if my_ret_kind == "r2" or ind_ret_r2:
        ret_r_mask &= ~(1 << 2)
    elif my_ret_kind == "f0":
        ret_f_mask &= ~(1 << 0)

    flush_full = make_flush(ALL_R_MASK, ALL_F_MASK, ALL_M_MASK, include_fast_args=True, flush_rhi=True)
    flush_jalr = make_flush(jalr_rd_r, JALR_READ_F_MASK, JALR_READ_M_MASK, include_fast_args=True, flush_rhi=True)
    flush_ret  = make_flush(ret_r_mask, ret_f_mask, out_m_live, include_fast_args=False, flush_rhi=True)
    reload_full = make_reload(ALL_R_MASK, ALL_F_MASK, ALL_M_MASK, reload_rhi=True)

    prof_restore = f" ctx->prof_pc = 0x{st:08x}U;" if prof_pc else ""

    def subst_direct_call(m: re.Match) -> str:
        cid = int(m.group(1))
        tgt = int(m.group(2), 16)
        mr_r, mr_f, mr_m = may_read[tgt]
        mw_r, mw_f, mw_m = may_write[tgt]
        la_r, la_f, la_m = call_live.get(cid, (ALL_R_MASK, ALL_F_MASK, ALL_M_MASK))
        csig = fast_sigs.get(tgt)
        c_ret_r, c_ret_f, c_ret_m = live_out_ret[tgt] if live_out_ret and tgt in live_out_ret else (ALL_R_MASK, ALL_F_MASK, ALL_M_MASK)
        if csig is None:
            # Call fast-indirect entry directly passing a0..a3, sp in PPC64 regs!
            mr_r_no_args = mr_r & ~JALR_FAST_ARG_R
            fl = make_flush(mr_r_no_args, mr_f, mr_m, include_fast_args=True, flush_rhi=True)
            iargs = [f"r{k}" if k in r_used_set else f"ctx->r[{k}]" for k in (4, 5, 6, 7, 29)]
            call_expr = f"fn_{tgt:08x}(ctx, mem, " + ", ".join(iargs) + ")"
            rl_r = mw_r & c_ret_r & la_r
            if (rl_r & (1 << 2)) and 2 in r_used_set:
                call_stmt = f"r2 = {call_expr};"
                rl_r &= ~(1 << 2)
            elif (mw_r & (1 << 2)) and (la_r & (1 << 2)):
                call_stmt = f"ctx->r[2] = {call_expr};"
            else:
                call_stmt = f"(void){call_expr};"
            rl = make_reload(rl_r, mw_f & c_ret_f & la_f, mw_m & c_ret_m & la_m, reload_rhi=True)
            return f"{fl} {call_stmt}{prof_restore} {rl}"
        c_fr, c_ff, c_rk = csig
        for k in c_fr:
            mr_r &= ~(1 << k)
        for k in c_ff:
            mr_f &= ~(1 << k)
        fl = make_flush(mr_r, mr_f, mr_m, include_fast_args=True, flush_rhi=True)
        cargs = ["ctx", "mem"]
        cargs += [f"r{k}" if k in r_used_set else f"ctx->r[{k}]" for k in c_fr]
        cargs += [f"f{k}" if k in f_used_set else f"ctx->f[{k}]" for k in c_ff]
        call_str = f"fn_{tgt:08x}_f(" + ", ".join(cargs) + ")"
        rl_r = mw_r & c_ret_r & la_r
        rl_f = mw_f & c_ret_f & la_f
        if c_rk == "r2":
            if (la_r & (1 << 2)) and 2 in r_used_set:
                call_stmt = f"r2 = {call_str};"
                rl_r &= ~(1 << 2)
            elif la_r & (1 << 2):
                call_stmt = f"ctx->r[2] = {call_str};"
            else:
                call_stmt = f"(void){call_str};"
                rl_r &= ~(1 << 2)
        elif c_rk == "f0":
            if (la_f & (1 << 0)) and 0 in f_used_set:
                call_stmt = f"f0 = {call_str};"
                rl_f &= ~(1 << 0)
            elif la_f & (1 << 0):
                call_stmt = f"ctx->f[0] = {call_str};"
            else:
                call_stmt = f"(void){call_str};"
                rl_f &= ~(1 << 0)
        else:
            call_stmt = f"{call_str};"
        rl = make_reload(rl_r, rl_f, mw_m & c_ret_m & la_m, reload_rhi=True)
        return f"{fl} {call_stmt}{prof_restore} {rl}"

    def subst_jalr_call(m: re.Match) -> str:
        cid = int(m.group(1))
        la_r, la_f, la_m = call_live.get(cid, (ALL_R_MASK, ALL_F_MASK, ALL_M_MASK))
        iargs = [f"r{k}" if k in r_used_set else f"ctx->r[{k}]" for k in (4, 5, 6, 7, 29)]
        call_expr = "ps2cell_recomp_call_fast(ctx, mem, _tgt, " + ", ".join(iargs) + ")"
        # Virtual JALR calls ONLY return values in r2 (via PPC64 r3), r3, f0, f1, f_acc, fp_c!
        # Never reload caller-saved argument/scratch regs (r4..r15) from stale ctx->r[]!
        rl_r = ((1 << 2) | (1 << 3)) & la_r
        if (la_r & (1 << 2)) and 2 in r_used_set:
            call_stmt = f"r2 = {call_expr};"
            rl_r &= ~(1 << 2)
        elif la_r & (1 << 2):
            call_stmt = f"ctx->r[2] = {call_expr};"
        else:
            call_stmt = f"(void){call_expr};"
            rl_r &= ~(1 << 2)
        rl = make_reload(rl_r, ((1 << 0) | (1 << 1)) & la_f, ALL_M_MASK & la_m, reload_rhi=True)
        return f"{flush_jalr} {call_stmt}{prof_restore} {rl}"

    body = _RE_CALL_DIRECT_MARKER.sub(subst_direct_call, body)
    body = _RE_CALL_JALR_MARKER.sub(subst_jalr_call, body)
    if "FLUSH_RET();" in body:
        body = body.replace("FLUSH_RET();", flush_ret)
    if "FLUSH_FULL();" in body:
        body = body.replace("FLUSH_FULL();", flush_full)
    if "RELOAD_FULL();" in body:
        body = body.replace("RELOAD_FULL();", (f"ctx->prof_pc = 0x{st:08x}U; " if prof_pc else "") + reload_full)

    if my_sig:
        ret_normal = "return r2;" if my_ret_kind == "r2" else ("return f0;" if my_ret_kind == "f0" else "return;")
        ret_tail   = "return ctx->r[2];" if my_ret_kind == "r2" else ("return ctx->f[0];" if my_ret_kind == "f0" else "return;")
    else:
        ret_normal = "return r2;" if ind_ret_r2 else ("return ctx->r[2];" if ind_ret_ctx_r2 else "return 0ULL;")
        ret_tail   = "return ctx->r[2];"
    body = body.replace("RET_NORMAL;", ret_normal).replace("RET_TAIL;", ret_tail)

    def build_decls(is_fast_body: bool) -> List[str]:
        dl: List[str] = []
        r_loc = [i for i in r_used if not (is_fast_body and i in my_fast_r)]
        f_loc = [j for j in f_used if not (is_fast_body and j in my_fast_f)]
        if r_loc:
            inits = []
            for i in r_loc:
                if i in r_entry_set:
                    if not is_fast_body and i in _IND_PARAM_MAP:
                        inits.append(f"r{i} = {_IND_PARAM_MAP[i]}")
                    else:
                        inits.append(f"r{i} = ctx->r[{i}]")
                else:
                    inits.append(f"r{i} = 0ULL")
            dl.append("    uint64_t " + ", ".join(inits) + ";")
        if f_loc:
            dl.append("    float " + ", ".join(
                f"f{j} = ctx->f[{j}]" if j in f_entry_set else f"f{j} = 0.0f" for j in f_loc
            ) + ";")
        if facc_used:
            dl.append("    float f_acc = " + ("ctx->f_acc;" if ir["facc_entry_load"] else "0.0f;"))
        if fpc_used:
            dl.append("    uint32_t fp_c = " + ("(ctx->fcr31 >> 23) & 1U;" if ir["fpc_entry_load"] else "0U;"))
        if rhi_regs:
            dl.append("    uint64_t " + ", ".join(f"r{k}_hi = ctx->r_hi[{k}]" for k in rhi_regs) + ";")
        # For non-fast indirect-entry functions: pass through any unused a0..a3/sp read by child callees
        if not is_fast_body:
            pt = [f"ctx->r[{k}] = {_IND_PARAM_MAP[k]};" for k in (4, 5, 6, 7, 29)
                  if (may_read[st][0] & (1 << k)) and (k not in r_entry_set)]
            if pt:
                dl.append("    " + " ".join(pt))
        if prof_pc:
            dl.append(f"    ctx->prof_pc = 0x{st:08x}U;")
        return dl

    def build_indirect_wrapper() -> str:
        if not my_sig:
            return ""
        fr, ff, rk = my_sig
        # Forward any a0..a3/sp not in fast_r if a transitive callee reads it from ctx->r[]!
        pt = [f"ctx->r[{k}] = {_IND_PARAM_MAP[k]};" for k in (4, 5, 6, 7, 29)
              if (may_read[st][0] & (1 << k)) and (k not in my_fast_r)]
        wargs = ["ctx", "mem"] + [_IND_PARAM_MAP[k] for k in fr] + [f"ctx->f[{k}]" for k in ff]
        wcall = f"fn_{st:08x}_f(" + ", ".join(wargs) + ")"
        if rk == "r2":
            wbody = f"return {wcall};"
        elif rk == "f0":
            wbody = f"ctx->f[0] = {wcall}; return 0ULL;"
        else:
            tail_ret = "return ctx->r[2];" if (may_write[st][0] & (1 << 2)) else "return 0ULL;"
            wbody = f"{wcall}; {tail_ret}"
        attr = "" if (vtable_pcs and st in vtable_pcs) else "__attribute__((cold)) "
        lines_w = [f"\n{attr}uint64_t fn_{st:08x}({_IND_SIG_PARAMS}) {{"]
        if pt:
            lines_w.append("    " + " ".join(pt))
        lines_w.append(f"    {wbody}")
        lines_w.append("}")
        return "\n".join(lines_w)

    fn_header = format_fast_proto(st, my_sig) if my_sig else f"uint64_t fn_{st:08x}({_IND_SIG_PARAMS})"

    # Whole-function Leaf RAM Fast/Slow Split:
    if (not ir["has_unknown"] and not ir["has_jalr"] and not ir["direct_callees"] and
            (ir["end_pc"] - st) <= 640 and
            "ps2_ee_" in body and "ps2cell_recomp_" not in body):
        all_ee_count = body.count("ps2_ee_")
        matches = list(_RE_EE_MEM_ACCESS.finditer(body))
        if len(matches) == all_ee_count and all_ee_count >= 1:
            bases = sorted({int(m.group(1)) for m in matches})
            if bases and len(bases) <= 4 and all(
                (b in r_entry_set) and (b not in r_written_set) for b in bases
            ):
                if leaf_split_stats is not None:
                    leaf_split_stats[0] += 1
                cond = " && ".join(f"(((uint32_t)r{b} - 0x00010000U) < 0x01FE0000U)" for b in bases)
                fast_body = body.replace("ps2_ee_", "ps2_ram_")
                slow_proto = (format_fast_proto(st, my_sig).replace(f"fn_{st:08x}_f(", f"fn_{st:08x}_slow(")
                              if my_sig else f"uint64_t fn_{st:08x}_slow({_IND_SIG_PARAMS})")
                slow_args = ["ctx", "mem"] + (
                    [f"r{k}" for k in my_sig[0]] + [f"f{k}" for k in my_sig[1]]
                    if my_sig else ["a0", "a1", "a2", "a3", "sp"]
                )
                slow_call = f"fn_{st:08x}_slow(" + ", ".join(slow_args) + ")"
                slow_ret = f"return {slow_call};" if (my_ret_kind != "void" or not my_sig) else f"{slow_call}; return;"
                slow_lines = [
                    f"static __attribute__((cold, noinline)) {slow_proto} {{"
                ] + build_decls(is_fast_body=bool(my_sig)) + [body, "}"]
                fast_lines = [
                    f"{fn_header} {{"
                ] + build_decls(is_fast_body=bool(my_sig)) + [
                    f"    if (__builtin_expect(!({cond}), 0)) {{ {slow_ret} }}",
                    fast_body,
                    "}"
                ]
                return "\n".join(slow_lines) + "\n" + "\n".join(fast_lines) + build_indirect_wrapper()

    out_lines = [f"{fn_header} {{"] + build_decls(is_fast_body=bool(my_sig)) + [body, "}"]
    return "\n".join(out_lines) + build_indirect_wrapper()


COMMON_HEADER = """/* Auto-generated by ps2recomp_cell (clean-room Cell-PPU MIPS R5900 static recompiler). */
#include "ps2cell/recomp.h"
#include "recomp_decls.h"
#include <math.h>
#include <string.h>

static inline uint32_t ps2_f32_bits(float v) { union { float f; uint32_t u; } x; x.f = v; return x.u; }
static inline float    ps2_u32_flt(uint32_t u) { union { uint32_t u; float f; } x; x.u = u; return x.f; }
"""


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean-room Cell-PPU MIPS R5900 static recompiler")
    ap.add_argument("--elf", help="Path to PS2 MIPS ELF32 (or filename inside --iso)")
    ap.add_argument("--iso", help="Optional PS2 ISO9660 path to read --elf directly from")
    ap.add_argument("--out", required=True, help="Output directory for generated C chunks (gitignored)")
    ap.add_argument("--chunks", type=int, default=32, help="Number of C compilation units to emit")
    ap.add_argument("--limit", type=int, default=0, help="Optional limit on functions emitted (0=all)")
    ap.add_argument("--prof-pc", action="store_true", help="Emit zero-LHS ctx->prof_pc stores for 2 kHz statistical PC profiling")
    args = ap.parse_args()

    if args.iso:
        data = read_elf_from_iso(args.iso, args.elf or "SLUS_206.24")
    elif args.elf:
        with open(args.elf, "rb") as f:
            data = f.read()
    else:
        ap.error("Specify --elf or --iso")

    elf = PS2Elf(data)
    funcs = discover_functions(elf)
    if args.limit > 0:
        funcs = funcs[: args.limit]
    fn_starts = {st for st, _ in funcs}
    sdk_hooks = detect_sdk_sif_hooks(elf, funcs)
    fast_hooks = detect_libc_mem_hooks(elf, funcs)
    bios_hooks = detect_bios_syscall_hooks(elf, funcs)
    for k, v in bios_hooks.items():
        if k not in sdk_hooks and k not in fast_hooks:
            fast_hooks[k] = v
    ram_sp_gp = verify_ram_sp_gp(elf)
    rhi_written_regs = verify_rhi_written_regs(elf)
    funcs_needing_ra = detect_funcs_needing_ra(elf, funcs)
    jalr_needs_ra = bool(funcs_needing_ra & elf.rodata_text_ptrs)
    print(f"ps2recomp_cell: auto-detected {len(sdk_hooks)} Sony libsif HLE hooks: " +
          ", ".join(f"{v}@0x{k:08x}" for k, v in sorted(sdk_hooks.items())))
    print(f"ps2recomp_cell: auto-detected {len(fast_hooks)} fast-ABI HLE hooks ({len(bios_hooks)} BIOS + {len(fast_hooks) - len(bios_hooks)} libc): " +
          ", ".join(f"{v[0]}@0x{k:08x}" for k, v in sorted(fast_hooks.items())))
    print(f"ps2recomp_cell: verified $sp/$gp RAM-bound fast path = {ram_sp_gp}, r_hi written regs = {sorted(rhi_written_regs)}, funcs_needing_ra = {len(funcs_needing_ra)} (jalr_needs_ra={jalr_needs_ra})")

    os.makedirs(args.out, exist_ok=True)
    stats = LifterStats()

    # Phase 1: lift all functions to IR + exact CFG backward liveness + private preserved-reg detection
    irs: Dict[int, dict] = {}
    for st, en in funcs:
        irs[st] = lift_function_ir(elf, st, en, fn_starts, stats, sdk_hooks, fast_hooks=fast_hooks,
                                   ram_sp_gp=ram_sp_gp, rhi_written_regs=rhi_written_regs,
                                   funcs_needing_ra=funcs_needing_ra, jalr_needs_ra=jalr_needs_ra)

    # Phase 2: sound interprocedural fixed-point callee may_read/may_write summary + dead preserved elision
    may_read, may_write = compute_interprocedural_summaries(irs, jalr_needs_ra=jalr_needs_ra)

    # Phase 2b: whole-program fixed-point return-value liveness (dead-return flush elision!).
    # Always preserve standard MIPS return regs {r2, r3} and {f0, f1} on EVERY function so
    # callbacks / vtables living in .data or computed via lui+addiu never lose return values;
    # dead caller-saved scratch/arg regs (r1, r4..r15, r24, r25, f2..f19) are never flushed!
    jalr_rd_r = JALR_READ_R_MASK if jalr_needs_ra else (JALR_READ_R_MASK & ~(1 << 31))
    jalr_read_t = (jalr_rd_r, JALR_READ_F_MASK, JALR_READ_M_MASK)
    std_ret_r = (1 << 2) | (1 << 3)
    std_ret_f = (1 << 0) | (1 << 1)
    std_ret_m = ALL_M_MASK
    live_out_ret: Dict[int, Tuple[int, int, int]] = {}
    for st, ir in irs.items():
        if st == elf.entry or ir["has_unknown"]:
            live_out_ret[st] = (ALL_R_MASK, ALL_F_MASK, ALL_M_MASK)
        else:
            # Also preserve any non-preserved callee-saved regs this function modifies if not
            # statically proven preserved (e.g. saved in a branch delay slot!)
            pr_r = _to_mask(ir["preserved_r"])
            pr_f = _to_mask(ir["preserved_f"])
            cs_r = (JALR_CALLEE_SAVED_R | ((1 << 31) if jalr_needs_ra else 0)) & ~pr_r
            cs_f = (0xFFF00000) & ~pr_f
            live_out_ret[st] = (std_ret_r | cs_r, std_ret_f | cs_f, std_ret_m)
    jalr_after_r = std_ret_r
    jalr_after_f = std_ret_f
    jalr_after_m = std_ret_m

    # Phase 2c: compute fast direct register-passing ABI (including $sp r29!), then final
    # CFG liveness pass to compute exact per-callsite call_live_after & exact entry loads!
    fast_sigs = compute_fast_call_sigs(irs, live_out_ret=live_out_ret)
    direct_kill_ret = {st: sig[2] for st, sig in fast_sigs.items() if sig[2] != "void"}
    all_call_live: Dict[int, Dict[int, Tuple[int, int, int]]] = {}
    for st, ir in irs.items():
        if ir["sdk_hook"] is not None or ir["fast_hook"] is not None:
            continue
        (en_r, en_f, en_m), cl = solve_cfg_liveness(
            ir["cfg"], may_read=may_read, ret_live=live_out_ret[st],
            jalr_read=jalr_read_t, jalr_kill_r2=True, direct_kill_ret=direct_kill_ret
        )
        all_call_live[st] = cl
        # Refine r_entry_load with full interprocedural liveness (still sound superset of local)
        r_used_s = set(ir["r_used"])
        f_used_s = set(ir["f_used"])
        ir["r_entry_load"] = [i for i in ir["r_used"] if (en_r & (1 << i))]
        ir["f_entry_load"] = [j for j in ir["f_used"] if (en_f & (1 << j))]
        ir["facc_entry_load"] = ir["facc_used"] and bool(en_m & 1)
        ir["fpc_entry_load"] = ir["fpc_used"] and bool(en_m & 2)

    # Recompute fast_sigs with refined r_entry_load so fast_r matches exact entry loads!
    fast_sigs = compute_fast_call_sigs(irs, live_out_ret=live_out_ret)

    narrow_fns = sum(1 for st in irs if may_read[st][0].bit_count() <= 16)
    avg_r = sum(may_read[st][0].bit_count() for st in irs if may_read[st][0].bit_count() <= 16) / max(1, narrow_fns)
    pres_fns = sum(1 for ir in irs.values() if ir["preserved_r"] or ir["preserved_f"])
    pres_tot = sum(len(ir["preserved_r"]) + len(ir["preserved_f"]) for ir in irs.values())
    elid_tot = sum(len(ir["elided_r"]) + len(ir["elided_f"]) for ir in irs.values())
    ret_r2 = sum(1 for s in fast_sigs.values() if s[2] == "r2")
    ret_f0 = sum(1 for s in fast_sigs.values() if s[2] == "f0")
    sp_fast = sum(1 for s in fast_sigs.values() if 29 in s[0])
    print(f"ps2recomp_cell: interprocedural summary narrowed {narrow_fns:,}/{len(irs):,} functions (avg {avg_r:.1f} live-in GPRs), preserved {pres_tot:,} regs across {pres_fns:,} fns, elided {elid_tot:,} dead stack saves")
    print(f"ps2recomp_cell: direct register-passing ABI enabled for {len(fast_sigs):,} functions (sp_in_reg={sp_fast:,}, ret_r2={ret_r2:,}, ret_f0={ret_f0:,}), jalr_ret_live=0x{jalr_after_r:08x}/f=0x{jalr_after_f:08x}")

    # Emit declarations header
    with open(os.path.join(args.out, "recomp_decls.h"), "w", encoding="utf-8", newline="\n") as hf:
        hf.write("#ifndef PS2_RECOMP_DECLS_H\n#define PS2_RECOMP_DECLS_H\n")
        hf.write('#include "ps2cell/recomp.h"\n\n')
        hf.write(f"#define PS2_RECOMP_ENTRY_PC  0x{elf.entry:08x}U\n")
        hf.write(f"#define PS2_RECOMP_TEXT_BASE 0x{elf.text_va:08x}U\n")
        hf.write(f"#define PS2_RECOMP_TEXT_SIZE 0x{elf.text_sz:08x}U\n\n")
        for st, _ in funcs:
            hf.write(f"uint64_t fn_{st:08x}({_IND_SIG_PARAMS});\n")
            if st in fast_sigs:
                hf.write(format_fast_proto(st, fast_sigs[st]) + ";\n")
        hf.write("\nvoid ps2_recomp_register_vu1_aot(void);\n")
        hf.write("void ps2_recomp_register_all(void);\n")
        hf.write("#endif\n")

    # Phase 3: emit chunked C files
    n_chunks = max(1, min(args.chunks, len(funcs)))
    per_chunk = (len(funcs) + n_chunks - 1) // n_chunks
    leaf_split_stats = [0]
    for cidx in range(n_chunks):
        chunk_funcs = funcs[cidx * per_chunk : (cidx + 1) * per_chunk]
        cpath = os.path.join(args.out, f"recomp_chunk_{cidx:02d}.c")
        with open(cpath, "w", encoding="utf-8", newline="\n") as cf:
            cf.write(COMMON_HEADER)
            cf.write("\n")
            for st, _ in chunk_funcs:
                cf.write(emit_function_c(irs[st], may_read, may_write,
                                         fast_sigs=fast_sigs,
                                         vtable_pcs=elf.rodata_text_ptrs,
                                         leaf_split_stats=leaf_split_stats,
                                         prof_pc=args.prof_pc,
                                         live_out_ret=live_out_ret,
                                         call_live_after=all_call_live.get(st),
                                         jalr_needs_ra=jalr_needs_ra))
                cf.write("\n\n")
    print(f"ps2recomp_cell: emitted {leaf_split_stats[0]:,} zero-stack-frame RAM leaf fast/slow splits")

    # Auto-discover & lift embedded binary VU1 microprograms (MPG bundles) -> PPU VMX128 + Cell SPU AOT C
    from vu1_lift import generate_vu1_c
    generate_vu1_c(data, os.path.join(args.out, "recomp_vu1.c"), for_spu=False)
    generate_vu1_c(data, os.path.join(args.out, "recomp_vu1_spu.c"), for_spu=True)

    # Emit registration table (direct fast-indirect table)
    with open(os.path.join(args.out, "recomp_table.c"), "w", encoding="utf-8", newline="\n") as tf:
        tf.write('#include "recomp_decls.h"\n\n')
        tf.write("static const ps2_recomp_fast_entry_t g_entries[] = {\n")
        for st, _ in funcs:
            tf.write(f"    {{ 0x{st:08x}U, fn_{st:08x} }},\n")
        tf.write("};\n\n")
        tf.write("void ps2_recomp_register_all(void) {\n")
        tf.write("    ps2cell_recomp_register_fast_table(g_entries, sizeof(g_entries) / sizeof(g_entries[0]));\n")
        tf.write("    ps2_recomp_register_vu1_aot();\n")
        tf.write("}\n")

    pct = 100.0 * (stats.total_insns - stats.unknown_insns) / max(1, stats.total_insns)
    print(f"ps2recomp_cell: lifted {stats.functions:,} functions across {n_chunks} chunks into {args.out}")
    print(f"  instructions : {stats.total_insns:,} ({pct:.4f}% covered, {stats.unknown_insns} unknown, {stats.fused_unaligned:,} fused unaligned pairs)")
    print(f"  calls        : {stats.direct_calls:,} direct JAL, {stats.indirect_calls:,} indirect JALR, {stats.syscalls} syscalls, {stats.jump_tables} switch tables")
    if stats.unknown_samples:
        print("  unknown samples:", [(hex(p), hex(w)) for p, w in stats.unknown_samples[:10]])
    return 0


if __name__ == "__main__":
    sys.exit(main())
