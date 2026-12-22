#!/usr/bin/env python3
"""Generate minimal 1080x1080 SF Pro lower-third overlays and master
the silent 60 fps 15.5 s seamless-loop MP4s from the 30 fps Cycles frames.

Usage:
  python3 animation/scripts/master_revC_v2.py --prepare-assets
  python3 animation/scripts/master_revC_v2.py --master
  python3 animation/scripts/master_revC_v2.py --all
"""

import argparse
import subprocess
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"
BUILD = ANIM / "build"
FRAMES_30 = BUILD / "frames_revC_v2_30fps"
OVERLAYS = BUILD / "overlays_revC_v2"
RAW_60 = BUILD / "hand_revC_v2_60fps_raw.mp4"
OUT_MASTER = ANIM / "out" / "dexterous_hand_revC_1x1_master.mp4"
OUT_README = ANIM / "out" / "dexterous_hand_revC_1x1_readme.mp4"

RES_X, RES_Y = 1080, 1080
DURATION = 15.50
FONT_SF = "/System/Library/Fonts/SFNS.ttf"

# Minimal lower-third captions in bottom-left safe zone:
# (filename, t_start, t_end, accent_rgba, title, subtitle)
CARDS = [
    ("card_01_intro.png", 0.35, 2.05, (230, 180, 90, 235),
     "DEXTEROUS ROBOTIC HAND", "REV C · 6-DOF · 520 g"),
    ("card_02_leadscrew.png", 2.45, 6.40, (230, 180, 90, 235),
     "SLOTTED LEAD-SCREW ACTUATION", "4-BAR LINKAGE · 1.0 mm/rev"),
    ("card_03_pinch.png", 6.90, 9.55, (230, 180, 90, 235),
     "4.0 mm PARALLEL PRECISION PINCH", "COAXIAL ACTUATION · ZERO INTERFERENCE"),
    ("card_04_thumbsup.png", 9.95, 11.65, (230, 180, 90, 235),
     "UNRESTRICTED KINEMATIC ROM", "RADIAL 3/4 THUMBS-UP"),
    ("card_05_explode.png", 12.05, 14.75, (230, 180, 90, 235),
     "REV C STATIC DORSAL-BRIDGE CHASSIS", "65 BODIES · AL 7075-T6 · 17-4PH · C36000"),
]


def load_font(path: str, size: int):
    try:
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


def tracked_text_width(draw: ImageDraw.ImageDraw, text: str, font, tracking: float = 0.0) -> float:
    if not text:
        return 0.0
    if tracking <= 0.0:
        return draw.textlength(text, font=font)
    return sum(draw.textlength(ch, font=font) + tracking for ch in text) - tracking


def draw_tracked_text(draw: ImageDraw.ImageDraw, xy, text: str, font, fill, tracking: float = 0.0):
    if tracking <= 0.0:
        draw.text(xy, text, font=font, fill=fill)
        return
    x0, y0 = xy
    for ch in text:
        draw.text((x0, y0), ch, font=font, fill=fill)
        x0 += draw.textlength(ch, font=font) + tracking


def build_overlays():
    OVERLAYS.mkdir(parents=True, exist_ok=True)
    f_title = load_font(FONT_SF, 24)
    f_sub = load_font(FONT_SF, 15)

    white = (242, 245, 248, 245)
    silver = (165, 176, 190, 230)
    rule = (255, 255, 255, 58)

    for fname, _, _, accent, title, sub in CARDS:
        img = Image.new("RGBA", (RES_X, RES_Y), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)

        x0 = 56
        y_title = RES_Y - 116
        w_title = tracked_text_width(d, title, f_title, tracking=1.6)
        w_sub = tracked_text_width(d, sub, f_sub, tracking=1.0)
        box_w = max(360, int(max(w_title, w_sub)) + 34)
        # Subtle dark scrim behind text for guaranteed contrast
        d.rectangle([x0 - 12, y_title - 10, x0 + box_w, y_title + 68], fill=(6, 8, 12, 115))
        # Vertical accent tick + hairline rule
        d.rectangle([x0, y_title + 3, x0 + 3, y_title + 26], fill=accent)
        draw_tracked_text(d, (x0 + 14, y_title), title, f_title, white, tracking=1.6)
        d.line([(x0 + 14, y_title + 33), (x0 + box_w - 14, y_title + 33)], fill=rule, width=1)
        draw_tracked_text(d, (x0 + 14, y_title + 40), sub, f_sub, silver, tracking=1.0)

        img.save(OVERLAYS / fname)
    print(f"Generated {len(CARDS)} SF Pro lower-third cards in {OVERLAYS}")


def run_master():
    t0 = time.time()
    n_frames = len(list(FRAMES_30.glob("*.png")))
    if n_frames < 465:
        raise RuntimeError(f"Expected 465 rendered frames in {FRAMES_30}, found {n_frames}")

    print("Step 1/3: Optical-flow interpolating 465 frames (30 fps -> 60 fps)...")
    cmd_interp = [
        "ffmpeg", "-y",
        "-framerate", "30",
        "-i", str(FRAMES_30 / "%04d.png"),
        "-vf", "minterpolate=fps=60:mi_mode=mci:mc_mode=aobmc:me_mode=bidir:vsbmc=1:scd=fdiff:scd_threshold=10",
        "-c:v", "libx264", "-preset", "medium", "-crf", "14", "-pix_fmt", "yuv420p",
        str(RAW_60),
    ]
    subprocess.run(cmd_interp, check=True)

    print("Step 2/3: Compositing lower-thirds and encoding 1080x1080 @ 60 fps master...")
    inputs = ["-i", str(RAW_60)]
    for fname, *_ in CARDS:
        inputs.extend(["-framerate", "60", "-loop", "1", "-t", str(DURATION), "-i", str(OVERLAYS / fname)])

    fc_parts = []
    cur = "[0:v]"
    fade_d = 0.30
    for idx, (_, t0_c, t1_c, *_) in enumerate(CARDS, start=1):
        ov_lbl = f"[ov{idx}]"
        out_lbl = f"[v{idx}]"
        fc_parts.append(
            f"[{idx}:v]format=rgba,"
            f"fade=t=in:st={t0_c:.2f}:d={fade_d}:alpha=1,"
            f"fade=t=out:st={t1_c - fade_d:.2f}:d={fade_d}:alpha=1{ov_lbl}"
        )
        fc_parts.append(
            f"{cur}{ov_lbl}overlay=0:0:enable='between(t,{t0_c:.2f},{t1_c:.2f})'{out_lbl}"
        )
        cur = out_lbl

    # No start/end black fade so 00:00.0 == 00:15.5 loops seamlessly
    fc_parts.append(f"{cur}format=yuv420p[vout]")
    fc = ";".join(fc_parts)

    OUT_MASTER.parent.mkdir(parents=True, exist_ok=True)
    common_v = [
        "-c:v", "libx264", "-profile:v", "high", "-preset", "slow",
        "-pix_fmt", "yuv420p", "-r", "60",
        "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709",
        "-an", "-movflags", "+faststart", "-t", f"{DURATION:.2f}",
    ]

    cmd_master = [
        "ffmpeg", "-y", *inputs,
        "-filter_complex", fc,
        "-map", "[vout]",
        *common_v, "-crf", "17",
        str(OUT_MASTER),
    ]
    subprocess.run(cmd_master, check=True)
    print(f"Mastered {OUT_MASTER} ({OUT_MASTER.stat().st_size / 1e6:.2f} MB)")

    print("Step 3/3: Encoding README MP4 (< 10 MB)...")
    for crf in (22, 24, 26):
        cmd_readme = [
            "ffmpeg", "-y", *inputs,
            "-filter_complex", fc,
            "-map", "[vout]",
            *common_v, "-crf", str(crf),
            str(OUT_README),
        ]
        subprocess.run(cmd_readme, check=True)
        size_mb = OUT_README.stat().st_size / 1e6
        print(f"  CRF {crf} -> {size_mb:.2f} MB")
        if size_mb < 10.0:
            break

    print(f"Done in {time.time() - t0:.1f}s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prepare-assets", action="store_true")
    ap.add_argument("--master", action="store_true")
    ap.add_argument("--all", action="store_true")
    args = ap.parse_args()
    if args.all or args.prepare_assets:
        build_overlays()
    if args.all or args.master:
        run_master()
    if not (args.all or args.prepare_assets or args.master):
        ap.print_help()


if __name__ == "__main__":
    main()
