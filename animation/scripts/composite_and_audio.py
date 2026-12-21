#!/usr/bin/env python3
"""Generate 2D Apple/Stark SF Pro HUD overlays, procedural cinematic audio,
and master the final 1080p @ 60 fps MP4 from the 30 fps Cycles frames.

Usage:
  python3 animation/scripts/composite_and_audio.py --prepare-assets
  python3 animation/scripts/composite_and_audio.py --master
"""

import argparse
import subprocess
import sys
import time
import wave
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.signal import butter, filtfilt

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"
BUILD = ANIM / "build"
FRAMES_30 = BUILD / "frames_30fps"
OVERLAYS = BUILD / "overlays"
RAW_60 = BUILD / "hand_60fps_raw.mp4"
AUDIO_WAV = BUILD / "soundtrack.wav"
OUT_MP4 = ANIM / "out" / "dexterous_hand_product_film.mp4"

RES_X, RES_Y = 1920, 1080
DURATION = 34.0
SR = 48000
FONT_SF = "/System/Library/Fonts/SFNS.ttf"
FONT_MONO = "/System/Library/Fonts/Menlo.ttc"

# Shot overlay windows: (filename, t_start, t_end, align, accent_rgba, title, subtitle, has_fea_bar)
CARDS = [
    ("card_shot1.png", 0.80, 4.00, "left", (230, 180, 90, 230),
     "DEXTEROUS HAND", "REV B  ·  6-DOF  ·  520 g", False),
    ("card_shot2.png", 5.00, 9.00, "left", (230, 180, 90, 230),
     "FOUR-BAR LINKAGE ARCHITECTURE", "40 × 17-4PH STEEL PINS  ·  INTERNAL LINEAR ACTUATORS", False),
    ("card_shot3.png", 10.20, 13.50, "left", (230, 180, 90, 230),
     "POWER GRASP  ·  100 N LOAD", "Ø28.56 mm ENVELOPE  ·  ZERO INTERFERENCE", False),
    ("card_shot4.png", 15.80, 19.20, "left", (230, 180, 90, 230),
     "4.00 mm PARALLEL PINCH", "0.10° PAD NORMAL ALIGNMENT", False),
    ("card_shot5.png", 20.20, 24.50, "left", (56, 217, 255, 240),
     "CRUCIBLE FEA  ·  40 N PINCH", "3.3×–4.1× YIELD FoS  ·  344 Hz FIRST MODE", True),
    ("card_shot6.png", 26.20, 30.50, "left", (230, 180, 90, 230),
     "45 MACHINED BODIES", "AL 7075-T6  ·  17-4PH STEEL  ·  SILICONE ELASTOMER", False),
    ("card_shot7.png", 31.20, 33.60, "center", (230, 180, 90, 230),
     "HUMANOID DEXTEROUS HAND", "Rev B  ·  6-DOF  ·  520 g  ·  Verified FEA", False),
]


# ------------------------------------------------------------------ 2D Overlays


def load_font(path: str, size: int):
    try:
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


def draw_tracked_text(draw: ImageDraw.ImageDraw, xy, text: str, font, fill, tracking: float = 0.0, anchor="lt"):
    if tracking <= 0.0 and anchor == "lt":
        draw.text(xy, text, font=font, fill=fill)
        return
    # Measure total width with tracking
    advs = [draw.textlength(ch, font=font) + tracking for ch in text]
    total_w = sum(advs) - (tracking if text else 0.0)
    x0, y0 = xy
    if anchor.startswith("m"):
        x0 -= total_w / 2.0
    for ch, adv in zip(text, advs):
        draw.text((x0, y0), ch, font=font, fill=fill)
        x0 += adv


def build_overlays():
    OVERLAYS.mkdir(parents=True, exist_ok=True)
    f_title = load_font(FONT_SF, 36)
    f_title_end = load_font(FONT_SF, 42)
    f_sub = load_font(FONT_SF, 20)
    f_leg = load_font(FONT_MONO if Path(FONT_MONO).exists() else FONT_SF, 15)

    for fname, _, _, align, accent, title, sub, has_fea in CARDS:
        img = Image.new("RGBA", (RES_X, RES_Y), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)

        white = (242, 245, 248, 245)
        silver = (155, 168, 184, 225)
        rule = (255, 255, 255, 58)

        if align == "center":
            cx = RES_X // 2
            y_title = RES_Y - 175
            # Subtle accent bar centered above title
            d.rectangle([cx - 28, y_title - 22, cx + 28, y_title - 19], fill=accent)
            draw_tracked_text(d, (cx, y_title), title, f_title_end, white, tracking=3.5, anchor="mt")
            draw_tracked_text(d, (cx, y_title + 56), sub, f_sub, silver, tracking=1.6, anchor="mt")
        else:
            x0 = 96
            y_title = RES_Y - 176 if not has_fea else RES_Y - 214
            # Vertical accent tick + hairline rule
            d.rectangle([x0, y_title + 4, x0 + 4, y_title + 36], fill=accent)
            draw_tracked_text(d, (x0 + 18, y_title), title, f_title, white, tracking=2.4)
            d.line([(x0 + 18, y_title + 48), (x0 + 520, y_title + 48)], fill=rule, width=1)
            draw_tracked_text(d, (x0 + 18, y_title + 58), sub, f_sub, silver, tracking=1.2)

            if has_fea:
                # Compact horizontal 0..150 MPa Stark FEA legend bar
                bx0, by0, bw, bh = x0 + 18, y_title + 98, 320, 8
                stops = [
                    (0.00, (0, 56, 107)),
                    (0.28, (0, 217, 255)),
                    (0.62, (255, 184, 13)),
                    (1.00, (255, 41, 26)),
                ]
                for px in range(bw):
                    u = px / (bw - 1)
                    for i in range(len(stops) - 1):
                        u0, c0 = stops[i]
                        u1, c1 = stops[i + 1]
                        if u0 <= u <= u1:
                            t = (u - u0) / (u1 - u0)
                            c = tuple(int(c0[k] + (c1[k] - c0[k]) * t) for k in range(3)) + (235,)
                            d.line([(bx0 + px, by0), (bx0 + px, by0 + bh)], fill=c, width=1)
                            break
                d.rectangle([bx0, by0, bx0 + bw, by0 + bh], outline=(255, 255, 255, 80), width=1)
                d.text((bx0, by0 + 14), "0 MPa", font=f_leg, fill=silver)
                d.text((bx0 + bw // 2 - 22, by0 + 14), "75 MPa", font=f_leg, fill=silver)
                d.text((bx0 + bw - 56, by0 + 14), "150 MPa", font=f_leg, fill=silver)

        out = OVERLAYS / fname
        img.save(out)
    print(f"Generated {len(CARDS)} SF Pro HUD cards in {OVERLAYS}")


# ------------------------------------------------------------------ Procedural Audio


def lowpass(sig: np.ndarray, cutoff_hz: float, sr: int = SR, order: int = 3) -> np.ndarray:
    b, a = butter(order, cutoff_hz / (0.5 * sr), btype="low")
    return filtfilt(b, a, sig)


def bandpass(sig: np.ndarray, f_lo: float, f_hi: float, sr: int = SR, order: int = 2) -> np.ndarray:
    b, a = butter(order, [f_lo / (0.5 * sr), f_hi / (0.5 * sr)], btype="band")
    return filtfilt(b, a, sig)


def add_metallic_click(buf_l, buf_r, t_s: float, amp: float = 0.25, pitch_hz: float = 2400.0, pan: float = 0.0):
    i0 = int(round(t_s * SR))
    n = int(0.065 * SR)
    if i0 < 0 or i0 + n >= len(buf_l):
        return
    tt = np.arange(n) / SR
    click = (
        np.sin(2 * np.pi * pitch_hz * tt) * np.exp(-tt / 0.008)
        + 0.6 * np.sin(2 * np.pi * (pitch_hz * 1.61) * tt) * np.exp(-tt / 0.005)
        + 0.3 * np.sin(2 * np.pi * 420.0 * tt) * np.exp(-tt / 0.014)
    )
    click *= amp
    gl = math.sqrt(0.5 * (1.0 - pan))
    gr = math.sqrt(0.5 * (1.0 + pan))
    buf_l[i0 : i0 + n] += click * gl
    buf_r[i0 : i0 + n] += click * gr


def add_servo_glide(buf_l, buf_r, t0: float, t1: float, f_start: float, f_end: float, amp: float = 0.08):
    i0, i1 = int(round(t0 * SR)), int(round(t1 * SR))
    n = i1 - i0
    if n <= 0 or i0 < 0 or i1 >= len(buf_l):
        return
    tt = np.arange(n) / SR
    u = np.linspace(0.0, 1.0, n)
    freq = f_start + (f_end - f_start) * (0.5 - 0.5 * np.cos(np.pi * u))
    phase = 2.0 * np.pi * np.cumsum(freq) / SR
    env = np.sin(np.pi * u) ** 1.2
    tone = (0.65 * np.sin(phase) + 0.35 * np.sin(2.0 * phase)) * env * amp
    buf_l[i0:i1] += tone * 0.95
    buf_r[i0:i1] += tone * 1.00


def build_audio():
    import math as _m
    globals()["math"] = _m
    n_samples = int(round(DURATION * SR))
    t = np.arange(n_samples, dtype=np.float64) / SR

    # 1. Deep Apple-style sub-bass ambient pulse (55 Hz + 82.5 Hz + gentle 110 Hz warmth)
    breath = 0.72 + 0.28 * np.sin(2 * np.pi * 0.22 * t)
    drone = (
        0.34 * np.sin(2 * np.pi * 55.0 * t)
        + 0.22 * np.sin(2 * np.pi * 82.5 * t + 0.4)
        + 0.08 * np.sin(2 * np.pi * 110.0 * t)
    ) * breath
    # Subtle stereo width via gentle phase/chorus on 82.5 Hz
    drone_l = drone + 0.05 * np.sin(2 * np.pi * 82.7 * t)
    drone_r = drone + 0.05 * np.sin(2 * np.pi * 82.3 * t)

    # Global fade-in / fade-out
    env_global = np.ones(n_samples)
    fi = int(2.0 * SR)
    fo = int(1.6 * SR)
    env_global[:fi] = np.linspace(0.0, 1.0, fi) ** 1.5
    env_global[-fo:] = np.linspace(1.0, 0.0, fo) ** 1.5
    drone_l *= env_global
    drone_r *= env_global

    # 2. Shot 2: Sequential wave micro-servo glides + soft pin clicks (4.7 .. 9.1 s)
    for k in range(5):
        tc = 4.70 + k * 0.35
        add_servo_glide(drone_l, drone_r, tc, tc + 0.65, 220 + k * 25, 340 + k * 30, amp=0.055)
        add_metallic_click(drone_l, drone_r, tc + 0.66, amp=0.08, pitch_hz=2800 + k * 140, pan=-0.3 + k * 0.15)
    for k in range(5):
        to = 7.20 + k * 0.32
        add_servo_glide(drone_l, drone_r, to, to + 0.60, 340 - k * 20, 210 - k * 15, amp=0.045)

    # 3. Shot 3: Power Grasp weighted servo & lock (9.8 .. 13.5 s)
    add_servo_glide(drone_l, drone_r, 9.8, 10.9, 140.0, 260.0, amp=0.095)
    add_metallic_click(drone_l, drone_r, 10.90, amp=0.22, pitch_hz=1850.0, pan=0.0)
    add_servo_glide(drone_l, drone_r, 12.2, 13.5, 240.0, 135.0, amp=0.070)

    # 4. Shot 4: Slow-mo Precision Pinch + crystalline 4.00 mm lock chime (15.3 .. 17.5 s)
    add_servo_glide(drone_l, drone_r, 15.3, 17.2, 310.0, 440.0, amp=0.065)
    add_metallic_click(drone_l, drone_r, 17.20, amp=0.20, pitch_hz=3520.0, pan=-0.15)

    # 5. Shot 5: Holographic FEA scan shimmer sweep (19.8 .. 24.8 s)
    i5_0, i5_1 = int(19.8 * SR), int(24.8 * SR)
    tt5 = np.arange(i5_1 - i5_0) / SR
    u5 = tt5 / (24.8 - 19.8)
    env5 = np.sin(np.pi * u5) ** 0.8
    rng = np.random.default_rng(42)
    noise5 = rng.normal(0.0, 1.0, len(tt5))
    shimmer = bandpass(noise5, 900.0, 2600.0) * 0.10 + (
        0.045 * np.sin(2 * np.pi * (440 + 220 * u5) * tt5)
        + 0.030 * np.sin(2 * np.pi * (660 + 330 * u5) * tt5)
    )
    shimmer *= env5
    drone_l[i5_0:i5_1] += shimmer * 0.95
    drone_r[i5_0:i5_1] += shimmer * 1.05

    # 6. Shot 6: Magnetic explode whoosh (25.9 .. 27.3 s) + snap-lock cascade (29.0 .. 30.3 s)
    i6_0, i6_1 = int(25.9 * SR), int(27.3 * SR)
    tt6 = np.arange(i6_1 - i6_0) / SR
    u6 = tt6 / (27.3 - 25.9)
    whoosh = lowpass(rng.normal(0.0, 1.0, len(tt6)), 650.0) * (np.sin(np.pi * u6) ** 1.1) * 0.45
    drone_l[i6_0:i6_1] += whoosh
    drone_r[i6_0:i6_1] += whoosh

    for k in range(12):
        tk = 29.05 + k * 0.095
        add_metallic_click(
            drone_l, drone_r, tk,
            amp=0.14 + 0.01 * k,
            pitch_hz=2100.0 + (k % 4) * 420.0,
            pan=-0.5 + (k / 11.0),
        )

    # Normalize to -1.5 dBFS
    stereo = np.stack([drone_l, drone_r], axis=1)
    peak = float(np.max(np.abs(stereo)))
    if peak > 0:
        stereo *= (10 ** (-1.5 / 20.0)) / peak

    pcm = np.clip(stereo * 32767.0, -32767, 32767).astype("<i2")
    BUILD.mkdir(parents=True, exist_ok=True)
    with wave.open(str(AUDIO_WAV), "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(SR)
        wf.writeframes(pcm.tobytes())
    print(f"Synthesized procedural soundtrack -> {AUDIO_WAV} ({AUDIO_WAV.stat().st_size / 1e6:.2f} MB)")


# ------------------------------------------------------------------ FFmpeg Mastering


def run_master():
    t0 = time.time()
    n_png = len(list(FRAMES_30.glob("*.png")))
    if n_png < 1020:
        sys.exit(f"Expected 1020 frames in {FRAMES_30}, found {n_png}")

    if not AUDIO_WAV.is_file() or not (OVERLAYS / "card_shot7.png").is_file():
        build_overlays()
        build_audio()

    # Step 1: 30 fps -> 60 fps optical-flow interpolation with scene-cut protection
    print("Step 1/2: Optical-flow interpolating 30 fps -> 60 fps...")
    cmd_interp = [
        "ffmpeg", "-y",
        "-framerate", "30",
        "-i", str(FRAMES_30 / "%04d.png"),
        "-vf", "minterpolate=fps=60:mi_mode=mci:mc_mode=aobmc:me_mode=bidir:vsbmc=1:scd=fdiff:scd_threshold=10",
        "-c:v", "libx264", "-preset", "medium", "-crf", "14", "-pix_fmt", "yuv420p",
        str(RAW_60),
    ]
    subprocess.run(cmd_interp, check=True)

    # Step 2: Composite 7 RGBA HUD cards + fade in/out + mux procedural audio
    print("Step 2/2: Compositing SF Pro HUD overlays + mastering MP4...")
    inputs = ["-i", str(RAW_60)]
    for fname, *_ in CARDS:
        inputs.extend(["-loop", "1", "-t", str(DURATION), "-i", str(OVERLAYS / fname)])
    inputs.extend(["-i", str(AUDIO_WAV)])

    fc_parts = []
    cur = "[0:v]"
    fade_d = 0.45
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

    # Global fade from/to black
    fc_parts.append(f"{cur}fade=t=in:st=0:d=0.50,fade=t=out:st=33.30:d=0.70[vout]")
    fc = ";".join(fc_parts)

    OUT_MP4.parent.mkdir(parents=True, exist_ok=True)
    audio_idx = len(CARDS) + 1
    cmd_master = [
        "ffmpeg", "-y",
        *inputs,
        "-filter_complex", fc,
        "-map", "[vout]",
        "-map", f"{audio_idx}:a",
        "-c:v", "libx264", "-profile:v", "high", "-preset", "slow", "-crf", "17",
        "-pix_fmt", "yuv420p", "-r", "60",
        "-c:a", "aac", "-b:a", "256k", "-ar", str(SR),
        "-movflags", "+faststart",
        "-shortest",
        str(OUT_MP4),
    ]
    subprocess.run(cmd_master, check=True)
    print(f"Mastered {OUT_MP4} ({OUT_MP4.stat().st_size / 1e6:.2f} MB) in {time.time() - t0:.1f}s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prepare-assets", action="store_true")
    ap.add_argument("--master", action="store_true")
    args = ap.parse_args()
    if args.prepare_assets:
        build_overlays()
        build_audio()
    if args.master:
        run_master()
    if not args.prepare_assets and not args.master:
        ap.print_help()


if __name__ == "__main__":
    main()
