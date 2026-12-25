#!/usr/bin/env python3
"""
shar_stage.py — Incrementally stage reference/SHAR/game/{code,libs} into build/staged/
for Linux Docker cross-compilation WITHOUT modifying reference/SHAR/.

What it does:
  1. Builds a case-insensitive header index across game/code/ and all 12 FTech include roots.
  2. Copies source/header files into build/staged/ only when source mtime is newer.
  3. Normalizes backslash #includes (\\ -> /) and resolves case-mismatched #includes
     against the exact filesystem casing so ppu-g++ on Linux resolves every header cleanly.
  4. Applies any git-tracked unified diffs in patches/shar/*.patch cleanly via `patch`.
"""

from pathlib import Path
import os
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent
SRC_GAME = ROOT / "reference" / "SHAR" / "game"
STAGED_GAME = ROOT / "build" / "staged" / "game"
PATCH_DIR = ROOT / "patches" / "shar"

EXTS = {".c", ".cc", ".cpp", ".h", ".hh", ".hpp", ".inl", ".s", ".S", ".vsm", ".dsm", ".vcl"}
SKIP_DIR_NAMES = {
    "apps", "docs", "tools", "toollib", "exporters", "Maya", "maya",
    "Release", "Debug", "Tune", "obj", "bin", "lib", "perl", "sdks",
    "win32", "Win32", "xbox", "Xbox", "dx8", "gl", "ps2iop",
}

INC_RE = re.compile(r'^(\s*#\s*include\s*)([<"])([^>"]+)([>"])(.*)$')

# Ordered include roots matching PS2 build manifests
INCLUDE_ROOT_RELS = [
    "code",
    "libs/radmath",
    "libs/radcore/inc",
    "libs/radcore/src",
    "libs/radcontent/inc",
    "libs/radscript/inc",
    "libs/radsound/inc",
    "libs/radmusic/inc",
    "libs/radmovie/inc",
    "libs/pure3d",
    "libs/pure3d/pddi",
    "libs/scrooby/inc",
    "libs/poser/inc",
    "libs/choreo/inc",
    "libs/sim",
    "libs/constants",
]


def build_header_index(game_root: Path) -> dict[str, str]:
    """Map lowercase relative include path -> exact case relative include path."""
    idx: dict[str, str] = {}
    for rel_root in INCLUDE_ROOT_RELS:
        base = game_root / rel_root
        if not base.exists():
            continue
        for dirpath, dirnames, filenames in os.walk(base):
            dirnames[:] = [d for d in dirnames if d not in SKIP_DIR_NAMES]
            dp = Path(dirpath)
            for fn in filenames:
                p = dp / fn
                if p.suffix.lower() in {".h", ".hh", ".hpp", ".inl"}:
                    rel = p.relative_to(base).as_posix()
                    idx.setdefault(rel.lower(), rel)
    return idx


def normalize_includes(text: str, hdr_index: dict[str, str], file_dir: Path) -> tuple[str, int]:
    changes = 0
    out_lines = []
    # Also map sibling files in same directory for local "..." includes
    local_map = {}
    if file_dir.exists():
        for entry in file_dir.iterdir():
            if entry.is_file():
                local_map[entry.name.lower()] = entry.name

    for line in text.splitlines(keepends=True):
        m = INC_RE.match(line.rstrip("\r\n"))
        if not m:
            out_lines.append(line)
            continue
        prefix, open_q, raw_inc, close_q, tail = m.groups()
        fixed = raw_inc.replace("\\", "/")
        low = fixed.lower()

        if low in hdr_index:
            fixed = hdr_index[low]
        elif open_q == '"' and "/" not in fixed and low in local_map:
            fixed = local_map[low]

        if fixed != raw_inc:
            changes += 1
            eol = "\r\n" if line.endswith("\r\n") else ("\n" if line.endswith("\n") else "")
            out_lines.append(f"{prefix}{open_q}{fixed}{close_q}{tail}{eol}")
        else:
            out_lines.append(line)
    return "".join(out_lines), changes


def stage_tree(hdr_index: dict[str, str], subtrees: list[str]) -> tuple[int, int, int]:
    copied = 0
    skipped = 0
    fixed_incs = 0

    for sub in subtrees:
        src_base = SRC_GAME / sub
        if not src_base.exists():
            print(f"[WARN] Missing source subtree: {src_base}")
            continue
        for dirpath, dirnames, filenames in os.walk(src_base):
            dirnames[:] = [d for d in dirnames if d not in SKIP_DIR_NAMES]
            dp = Path(dirpath)
            rel_dir = dp.relative_to(SRC_GAME)
            dst_dir = STAGED_GAME / rel_dir
            for fn in filenames:
                sp = dp / fn
                if sp.suffix not in EXTS:
                    continue
                dp_file = dst_dir / fn
                if dp_file.exists() and dp_file.stat().st_mtime >= sp.stat().st_mtime:
                    skipped += 1
                    continue
                dst_dir.mkdir(parents=True, exist_ok=True)
                raw = sp.read_bytes()
                try:
                    txt = raw.decode("latin-1").replace("\r\n", "\n")
                    norm, n = normalize_includes(txt, hdr_index, dp)
                    fixed_incs += n
                    dp_file.write_bytes(norm.encode("latin-1"))
                except Exception:
                    shutil.copy2(sp, dp_file)
                copied += 1
    return copied, skipped, fixed_incs


def apply_patches() -> int:
    if not PATCH_DIR.exists():
        return 0
    patches = sorted(PATCH_DIR.glob("*.patch"))
    applied = 0
    for p in patches:
        # Check if already applied (reverse dry-run succeeds)
        rev = subprocess.run(
            ["patch", "-p1", "--binary", "--dry-run", "-R", "-N", "-i", str(p)],
            cwd=str(STAGED_GAME),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if rev.returncode == 0:
            continue
        res = subprocess.run(
            ["patch", "-p1", "--binary", "-N", "-i", str(p)],
            cwd=str(STAGED_GAME),
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            print(f"[FAIL] Patch {p.name} failed:\n{res.stdout}\n{res.stderr}", file=sys.stderr)
            sys.exit(1)
        print(f"[PATCH] Applied {p.name}")
        applied += 1
    return applied


def main() -> int:
    if not (SRC_GAME / "libs").exists():
        print("[ERROR] reference/SHAR/game/libs/ is missing!", file=sys.stderr)
        return 1

    subtrees = sys.argv[1:] if len(sys.argv) > 1 else [
        "code",
        "libs/radmath",
        "libs/radcore",
        "libs/radcontent",
        "libs/radscript",
        "libs/radsound",
        "libs/radmusic",
        "libs/radmovie",
        "libs/pure3d",
        "libs/scrooby",
        "libs/poser",
        "libs/choreo",
        "libs/sim",
        "libs/constants",
    ]

    hdr_index = build_header_index(SRC_GAME)
    copied, skipped, fixed_incs = stage_tree(hdr_index, subtrees)
    applied = apply_patches()
    print(f"=== shar_stage: indexed {len(hdr_index)} headers | staged {copied} files "
          f"(cached {skipped}) | normalized {fixed_incs} #includes | applied {applied} patches ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
