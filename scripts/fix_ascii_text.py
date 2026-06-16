"""Replace non-ASCII punctuation in repo text files with keyboard-safe ASCII."""

from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SKIP_DIRS = {
    ".git",
    ".pixi",
    "install",
    "build",
    "log",
    "logs",
    "node_modules",
    "__pycache__",
    ".ros",
}
SKIP_SUFFIXES = {
    ".pyc",
    ".pgm",
    ".png",
    ".jpg",
    ".jpeg",
    ".gif",
    ".webp",
    ".gz_desc",
    ".jsonl",
    ".exe",
    ".dll",
    ".bat",
    ".dsv",
}

REPLACEMENTS = [
    (" \u2014 ", " - "),  # spaced em dash
    ("\u2014", " - "),  # em dash
    (" \u2013 ", " - "),  # spaced en dash
    ("\u2013", "-"),  # en dash
    ("\u2011", "-"),  # non-breaking hyphen
    ("\u2192", "->"),  # right arrow
    ("\u2190", "<-"),  # left arrow
    ("\u2194", "<->"),  # left-right arrow
    ("\u27a1\ufe0f", "->"),  # emoji arrow
    ("\u27a1", "->"),
    ("\U0001f3c1\ufe0f", "(EOL)"),  # checkered flag emoji
    ("\U0001f3c1", "(EOL)"),
    ("\u00d8", "O"),  # O stroke
    ("\u00f8", "o"),  # o stroke
    ("\u201c", '"'),  # left double quote
    ("\u201d", '"'),  # right double quote
    ("\u2018", "'"),  # left single quote
    ("\u2019", "'"),  # right single quote / apostrophe
    ("\u2026", "..."),  # ellipsis
    ("\u2713", "(done)"),  # checkmark
    ("\u2717", "(fail)"),  # cross mark
    ("\u00b1", "+/-"),  # plus-minus
    ("\u2264", "<="),  # less equal
    ("\u2265", ">="),  # greater equal
    ("\u00d7", "x"),  # multiplication sign
    ("\u00b0", " deg"),  # degree
    ("\ufe0f", ""),  # variation selector (emoji modifier)
    ("\u2500", "-"),  # box drawing horizontal
    ("\u2502", "|"),  # box drawing vertical
    ("\u2514", "+"),  # box drawing corner
    ("\u251c", "|"),  # box drawing branch
    ("\u00e1", "a"),  # a acute
    ("\u00fc", "u"),  # u umlaut
    ("\u00e9", "e"),  # e acute
    ("\u00ed", "i"),  # i acute
    ("\u00f3", "o"),  # o acute
    ("\u00fa", "u"),  # u acute
    ("\u00c1", "A"),
    ("\u00c9", "E"),
    ("\u00cd", "I"),
    ("\u00d3", "O"),
    ("\u00da", "U"),
    ("\u0301", ""),  # combining acute
    ("\u00a0", " "),  # non-breaking space
]


def should_process(path: Path) -> bool:
    if any(part in SKIP_DIRS for part in path.parts):
        return False
    if path.suffix.lower() in SKIP_SUFFIXES:
        return False
    if path.name == "fix_ascii_text.py":
        return False
    return True


def normalize(text: str) -> tuple[str, bool]:
    changed = False
    for old, new in REPLACEMENTS:
        if old in text:
            text = text.replace(old, new)
            changed = True
    while "  -  " in text:
        text = text.replace("  -  ", " - ")
        changed = True
    if text.startswith("\ufeff"):
        text = text.lstrip("\ufeff")
        changed = True
    remaining = {ch for ch in text if ord(ch) > 127}
    if remaining:
        raise ValueError(f"remaining non-ascii: {sorted(remaining)}")
    return text, changed


def main() -> int:
    changed_files: list[str] = []
    errors: list[str] = []

    for dirpath, dirnames, filenames in os.walk(ROOT):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS and not d.startswith(".")]
        for name in filenames:
            path = Path(dirpath) / name
            if not should_process(path):
                continue
            try:
                raw = path.read_text(encoding="utf-8")
            except (UnicodeDecodeError, OSError):
                continue
            try:
                new_text, changed = normalize(raw)
            except ValueError as exc:
                errors.append(f"{path.relative_to(ROOT)}: {exc}")
                continue
            if changed:
                path.write_text(new_text, encoding="utf-8")
                changed_files.append(str(path.relative_to(ROOT)))

    print(f"Updated {len(changed_files)} files:")
    for f in sorted(changed_files):
        print(f"  {f}")
    if errors:
        print(f"\n{len(errors)} files need manual review:")
        for e in errors:
            print(f"  {e}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
