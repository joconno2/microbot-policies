"""Copy the shared C core into the sketch folders.

The Arduino IDE only compiles files inside the sketch folder, so each sketch
carries a copy of the core files it needs. Edit the originals in core/, then
run this. tests/test_firmware.py fails if the copies drift.
"""

import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
COPIES = {
    "firmware/esp32cam": ["mb_policy.h", "mb_policy.c", "mb_link.h", "mb_proto.h"],
    "firmware/nano": ["mb_link.h"],
}


def stale():
    out = []
    for folder, names in COPIES.items():
        for name in names:
            src, dst = ROOT / "core" / name, ROOT / folder / name
            if not dst.exists() or dst.read_bytes() != src.read_bytes():
                out.append((src, dst))
    return out


if __name__ == "__main__":
    pairs = stale()
    if "--check" in sys.argv:
        for _, dst in pairs:
            print(f"out of date: {dst.relative_to(ROOT)}")
        sys.exit(1 if pairs else 0)
    for src, dst in pairs:
        shutil.copyfile(src, dst)
        print(f"updated {dst.relative_to(ROOT)}")
    if not pairs:
        print("sketch copies are up to date")
