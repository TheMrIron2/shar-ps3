#!/usr/bin/env python3
"""
shar_prep_check.py — Verify Track A readiness for reference/SHAR/game/libs/
and audit case-sensitive / backslash #include hygiene before Linux Docker builds.
"""

from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parent.parent
SHAR = ROOT / "reference" / "SHAR" / "game"
CODE_DIR = SHAR / "code"
LIBS_DIR = SHAR / "libs"
ISO_PATH = ROOT / "reference" / "Simpsons, The - Hit & Run (USA).iso"

REQUIRED_FTECH_LIBS = [
    "pure3d",
    "radcore",
    "sim",
    "scrooby",
    "choreo",
    "radmath",
    "poser",
    "radcontent",
    "radscript",
    "radmusic",
    "radsound",
    "radmovie",
]

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]')


def audit_tree(root_dir: Path) -> tuple[int, int, int]:
    files = 0
    backslashes = 0
    case_mismatches = 0

    if not root_dir.exists():
        return (0, 0, 0)

    # Map lowercase relative path -> exact relative path
    exact_map: dict[str, str] = {}
    for p in root_dir.rglob("*"):
        if p.is_file():
            rel = p.relative_to(root_dir).as_posix()
            exact_map[rel.lower()] = rel

    for p in root_dir.rglob("*"):
        if p.suffix.lower() not in {".c", ".cc", ".cpp", ".h", ".hh", ".hpp", ".inl"}:
            continue
        files += 1
        try:
            text = p.read_text(encoding="latin-1")
        except OSError:
            continue
        for line in text.splitlines():
            m = INCLUDE_RE.match(line)
            if not m:
                continue
            inc = m.group(2)
            if "\\" in inc:
                backslashes += 1
            norm = inc.replace("\\", "/")
            low = norm.lower()
            if low in exact_map and exact_map[low] != norm:
                case_mismatches += 1
    return (files, backslashes, case_mismatches)


def main() -> int:
    print("=== shar-ps3 Track A Readiness Check ===")
    print(f"Retail PS2 ISO : {'FOUND' if ISO_PATH.exists() else 'MISSING'} ({ISO_PATH.name})")
    print(f"SHAR game/code : {'FOUND' if CODE_DIR.exists() else 'MISSING'}")
    print(f"SHAR game/libs : {'FOUND' if LIBS_DIR.exists() else 'MISSING'}")

    code_files, code_bs, code_case = audit_tree(CODE_DIR)
    print(f"  game/code/ audit: {code_files} C/C++ files, {code_bs} backslash includes, {code_case} case mismatches")

    if not LIBS_DIR.exists():
        print("\n[WAITING] Drop Radical FTech middleware into reference/SHAR/game/libs/ to unlock Track A compilation.")
        print("Expected subdirectories:", ", ".join(REQUIRED_FTECH_LIBS))
        return 1

    missing = []
    present = []
    for lib in REQUIRED_FTECH_LIBS:
        if (LIBS_DIR / lib).exists():
            present.append(lib)
        else:
            missing.append(lib)

    lib_files, lib_bs, lib_case = audit_tree(LIBS_DIR)
    print(f"  game/libs/ audit: {lib_files} C/C++ files, {lib_bs} backslash includes, {lib_case} case mismatches")
    print(f"  FTech libraries present ({len(present)}/{len(REQUIRED_FTECH_LIBS)}): {', '.join(present)}")
    if missing:
        print(f"  [MISSING] {', '.join(missing)}")
        return 2

    pddi_ps2 = LIBS_DIR / "pure3d" / "pddi" / "ps2"
    print(f"  pure3d/pddi/ps2: {'FOUND' if pddi_ps2.exists() else 'CHECK PATH'}")
    print("\n[READY] Track A source prerequisites satisfied!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
