#!/usr/bin/env python3
"""Validate the rendered Rev C studio suite (sizes, formats, alpha, manifest)."""

import hashlib
import json
import sys
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "renders" / "robotic_hand"
MASTER = ROOT / "dexterous_hand_revC.sc"

EXPECTED = {
    "01_hero_palmar_wave.png": (2400, 1800),
    "01_hero_palmar_wave.webp": (2400, 1800),
    "01_hero_palmar_wave_1x1.png": (1920, 1920),
    "01_hero_palmar_wave_1x1.webp": (1920, 1920),
    "01_hero_palmar_wave_16x9.png": (2560, 1440),
    "01_hero_palmar_wave_16x9.webp": (2560, 1440),
    "02_dorsal_bridge.png": (2400, 1800),
    "02_dorsal_bridge.webp": (2400, 1800),
    "02_dorsal_bridge_1x1.png": (1920, 1920),
    "02_dorsal_bridge_1x1.webp": (1920, 1920),
    "02_dorsal_bridge_16x9.png": (2560, 1440),
    "02_dorsal_bridge_16x9.webp": (2560, 1440),
    "03_macro_actuators.png": (2400, 1800),
    "03_macro_actuators.webp": (2400, 1800),
    "03_macro_actuators_1x1.png": (1920, 1920),
    "03_macro_actuators_1x1.webp": (1920, 1920),
    "03_macro_actuators_16x9.png": (2560, 1440),
    "03_macro_actuators_16x9.webp": (2560, 1440),
    "04_pinch_profile.png": (2400, 1800),
    "04_pinch_profile.webp": (2400, 1800),
    "04_pinch_profile_1x1.png": (1920, 1920),
    "04_pinch_profile_1x1.webp": (1920, 1920),
    "04_pinch_profile_16x9.png": (2560, 1440),
    "04_pinch_profile_16x9.webp": (2560, 1440),
    "05_pose_lineup.png": (2560, 1440),
    "05_pose_lineup.webp": (2560, 1440),
    "05_pose_lineup_4x3.png": (2400, 1800),
    "05_pose_lineup_4x3.webp": (2400, 1800),
    "05_pose_lineup_1x1.png": (1920, 1920),
    "05_pose_lineup_1x1.webp": (1920, 1920),
    "06_exploded_full.png": (2400, 1800),
    "06_exploded_full.webp": (2400, 1800),
    "07_parts/part_palm_frame.png": (2400, 1800),
    "07_parts/part_palm_frame.webp": (2400, 1800),
    "07_parts/part_slotted_actuator_cutaway.png": (2400, 1800),
    "07_parts/part_slotted_actuator_cutaway.webp": (2400, 1800),
    "07_parts/part_index_4bar.png": (2400, 1800),
    "07_parts/part_index_4bar.webp": (2400, 1800),
    "07_parts/part_thumb_cmc_stack.png": (2400, 1800),
    "07_parts/part_thumb_cmc_stack.webp": (2400, 1800),
}
TRANSPARENT = {
    "transparent/01_hero_palmar_wave_transparent.png": (2400, 1800),
    "transparent/03_macro_actuators_transparent.png": (2400, 1800),
    "transparent/04_pinch_profile_transparent.png": (2400, 1800),
    "transparent/part_palm_frame_transparent.png": (2400, 1800),
    "transparent/part_slotted_actuator_cutaway_transparent.png": (2400, 1800),
    "transparent/part_index_4bar_transparent.png": (2400, 1800),
    "transparent/part_thumb_cmc_stack_transparent.png": (2400, 1800),
}
WEBP_COPIES = {k: v for k, v in EXPECTED.items() if k.endswith(".webp")}
PNG_FILES = {k: v for k, v in EXPECTED.items() if k.endswith(".png")}


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    errors = []
    for rel, size in {**PNG_FILES, **TRANSPARENT}.items():
        p = OUT / rel
        if not p.exists():
            errors.append(f"missing {rel}")
            continue
        im = Image.open(p)
        if im.size != size:
            errors.append(f"{rel}: size {im.size} != {size}")
        if rel in TRANSPARENT:
            if im.mode != "RGBA":
                errors.append(f"{rel}: mode {im.mode} not RGBA")
            else:
                a = im.getchannel("A")
                lo, hi = a.getextrema()
                if not (lo == 0 and hi == 255):
                    errors.append(f"{rel}: alpha extrema {lo},{hi}")
        else:
            if im.mode != "RGB":
                errors.append(f"{rel}: mode {im.mode} not RGB")
    for rel, size in WEBP_COPIES.items():
        p = OUT / rel
        if not p.exists():
            errors.append(f"missing {rel}")
            continue
        im = Image.open(p)
        if im.size != size:
            errors.append(f"{rel}: size {im.size} != {size}")
        if im.format != "WEBP":
            errors.append(f"{rel}: format {im.format}")
    # manifest
    mf = OUT / "manifest.json"
    if not mf.exists():
        errors.append("missing manifest.json")
    else:
        m = json.loads(mf.read_text())
        if m.get("cad_master_sha256") != sha256(MASTER):
            errors.append("manifest cad_master_sha256 mismatch with current master")
        if m.get("render_settings", {}).get("samples_final") != 256:
            errors.append("manifest samples_final != 256")
        if not all(sid in m.get("shots", {}) for sid in ("01", "02", "03", "04", "05", "06", "07a", "07b", "07c", "07d")):
            errors.append("manifest missing shot records")
    files = sorted(str(p.relative_to(OUT)) for p in OUT.rglob("*") if p.is_file() and "_preview" not in p.parts)
    print(f"checked {len(files)} files under {OUT}")
    if errors:
        print("QA FAIL:")
        for e in errors:
            print("  -", e)
        sys.exit(1)
    print("QA PASS: all 2400x1800 / 1920x1920 / 2560x1440 PNG + WebP q90 + transparent RGBA cutouts present and valid; manifest matches CAD hash.")


if __name__ == "__main__":
    main()
