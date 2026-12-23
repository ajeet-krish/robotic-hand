#!/usr/bin/env python3
"""Verify the final Rev D stealth_red studio render suite.

Checks file presence, exact resolutions, PNG/WebP formats, transparent alpha,
manifest consistency, prop clearances, fill ratios, macro aperture, and
highlight health. Exit 0 only when every check passes.
"""

import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "renders" / "robotic_hand_revD_stealth_red"
MASTER = ROOT / "dexterous_hand_revD.sc"
GEO_MANIFEST = OUT / "geometry" / "manifest.json"

R4 = (2400, 1800)
R1 = (1920, 1920)
R16 = (2560, 1440)

OPAQUE = {
    "01_hero_palmar_wave.png": R4,
    "01_hero_palmar_wave_1x1.png": R1,
    "02a_hero_bar_power_grip.png": R4,
    "02a_hero_bar_power_grip_1x1.png": R1,
    "02b_hero_fist_inward_wrap.png": R4,
    "02b_hero_fist_inward_wrap_1x1.png": R1,
    "03_dorsal_bridge_open.png": R4,
    "04_macro_slotted_actuators.png": R4,
    "05_macro_pinch_nut.png": R4,
    "06_macro_thumb_3dof_stack.png": R4,
    "07_four_pose_lineup.png": R16,
    "08_exploded_full_light.png": R16,
    "08_exploded_full_dark.png": R16,
    "09_parts/part_palm_frame.png": R1,
    "09_parts/part_slotted_actuator_cutaway.png": R1,
    "09_parts/part_index_4bar_revD.png": R1,
    "09_parts/part_thumb_3dof_stack.png": R1,
}
TRANSPARENT = {
    "transparent/01_hero_palmar_wave_transparent.png": R4,
    "transparent/08_exploded_full_light_transparent.png": R16,
    "transparent/08_exploded_full_dark_transparent.png": R16,
}
EXPECTED_SHOTS = {"01", "02a", "02b", "03", "04", "05", "06", "07", "08", "09"}


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    errors = []
    notes = []
    stats = {}

    # ---- files, PNG/WebP formats and resolutions
    for rel, size in {**OPAQUE, **TRANSPARENT}.items():
        p = OUT / rel
        if not p.exists():
            errors.append(f"missing {rel}")
            continue
        im = Image.open(p)
        if im.format != "PNG":
            errors.append(f"{rel}: not PNG ({im.format})")
        if im.size != size:
            errors.append(f"{rel}: size {im.size} != {size}")
        arr = np.asarray(im.convert("RGB")).astype(np.float32)
        mx = arr.max(axis=2)
        if rel in TRANSPARENT:
            # Ignore RGB values under alpha=0: denoised shadow-catcher fringes
            # can carry arbitrary colour there and are invisible in a compositor.
            visible = np.asarray(im.getchannel("A")) > 8
        else:
            visible = np.ones(mx.shape, dtype=bool)
        white_clip = ((arr.min(axis=2) >= 250) & visible).sum() / max(1, int(visible.sum())) * 100.0
        any_clip = ((mx >= 254.5) & visible).sum() / max(1, int(visible.sum())) * 100.0
        stats[rel] = {
            "mean": [round(float(v), 1) for v in arr.mean((0, 1))],
            "white_clip_pct": round(float(white_clip), 4),
            "any_channel_clip_pct": round(float(any_clip), 4),
            "max": int(mx.max()),
        }
        if white_clip > 0.0:
            errors.append(f"{rel}: white-clipped pixels {white_clip:.4f}% > 0")
        if rel in TRANSPARENT:
            if im.mode != "RGBA":
                errors.append(f"{rel}: mode {im.mode} not RGBA")
            else:
                a = np.asarray(im.getchannel("A"))
                if int(a.min()) != 0 or int(a.max()) != 255:
                    errors.append(f"{rel}: alpha extrema {int(a.min())},{int(a.max())}")
                if int((a > 0).sum()) < 1000:
                    errors.append(f"{rel}: almost empty alpha coverage")
        else:
            if im.mode != "RGB":
                errors.append(f"{rel}: mode {im.mode} not RGB")
        wrel = rel[:-4] + ".webp"
        wp = OUT / wrel
        if not wp.exists():
            errors.append(f"missing {wrel}")
        else:
            wi = Image.open(wp)
            if wi.format != "WEBP":
                errors.append(f"{wrel}: format {wi.format}")
            if wi.size != size:
                errors.append(f"{wrel}: size {wi.size} != {size}")

    # ---- manifest
    mp = OUT / "manifest.json"
    if not mp.exists():
        errors.append("missing manifest.json")
        m = {}
    else:
        m = json.loads(mp.read_text())
    if m:
        if m.get("cad_master_sha256") != sha256(MASTER):
            errors.append("manifest cad_master_sha256 mismatch with current master")
        if m.get("colorway") != "stealth_red":
            errors.append("manifest colorway != stealth_red")
        if m.get("geometry_manifest_sha256") != sha256(GEO_MANIFEST):
            errors.append("manifest geometry_manifest_sha256 mismatch")
        rs = m.get("render_settings", {})
        expected_rs = {
            "engine": "CYCLES",
            "samples_final": 256,
            "adaptive_threshold_final": 0.012,
            "denoiser": "OPENIMAGEDENOISE",
            "denoising_input_passes": "RGB_ALBEDO_NORMAL",
            "view_transform": "AgX",
            "look": "AgX - Medium High Contrast",
            "motion_blur": False,
            "lead_screws_stationary": True,
            "world_reflection_dome_strength": 0.28,
        }
        for k, v in expected_rs.items():
            if rs.get(k) != v:
                errors.append(f"render_settings.{k}={rs.get(k)!r} != {v!r}")
        kes = rs.get("key_exposure_stops")
        if not (isinstance(kes, (int, float)) and -0.8 <= kes <= -0.6):
            errors.append(f"key_exposure_stops {kes} outside -0.8..-0.6")
        if rs.get("compute_device_type") != "METAL":
            errors.append("compute_device_type != METAL")
        shots = m.get("shots", {})
        for sid in EXPECTED_SHOTS:
            if sid not in shots:
                errors.append(f"manifest missing shot {sid}")
        # shot-specific camera checks
        checks = {
            ("01", "4x3"): dict(lens=50.0, fstop=None, h=(0.74, 0.80)),
            ("02a", "4x3"): dict(lens=50.0, fstop=None, h=(0.74, 0.80)),
            ("02a", "1x1"): dict(lens=50.0, fstop=None, h=(0.74, 0.80)),
            ("02b", "4x3"): dict(lens=50.0, fstop=None, h=(0.74, 0.80)),
            ("03", "4x3"): dict(lens=50.0, fstop=None, h=(0.74, 0.80)),
            ("04", "4x3"): dict(lens=85.0, fstop=None, h=(0.74, 0.80)),
            ("05", "4x3"): dict(lens=85.0, fstop=None, h=(0.74, 0.80)),
            ("06", "4x3"): dict(lens=85.0, fstop=None, h=(0.74, 0.80)),
            ("07", "16x9"): dict(lens=40.0, fstop=None, h=(0.45, 0.60)),
            ("08", "light_16x9"): dict(lens=40.0, fstop=None, h=(0.74, 0.80)),
            ("08", "dark_16x9"): dict(lens=40.0, fstop=None, h=(0.74, 0.80)),
        }
        for (sid, key), want in checks.items():
            try:
                cam = shots[sid]["outputs"][key]["camera"]
            except Exception:
                errors.append(f"missing manifest camera {sid}/{key}")
                continue
            if abs(cam.get("lens_mm", 0) - want["lens"]) > 1e-3:
                errors.append(
                    f"{sid}/{key} lens {cam.get('lens_mm')} != {want['lens']}"
                )
            got_f = cam.get("fstop")
            if want["fstop"] is None:
                if got_f is not None:
                    errors.append(f"{sid}/{key} unexpected fstop {got_f}")
            elif got_f is None or abs(float(got_f) - want["fstop"]) > 1e-3:
                errors.append(f"{sid}/{key} fstop {got_f} != {want['fstop']}")
            fh = cam.get("fill_measured", {}).get("height")
            if fh is None or not (want["h"][0] <= fh <= want["h"][1]):
                errors.append(
                    f"{sid}/{key} measured fill height {fh} outside {want['h']}"
                )
        # parts fill ratios
        for pname in (
            "part_palm_frame",
            "part_slotted_actuator_cutaway",
            "part_index_4bar_revD",
            "part_thumb_3dof_stack",
        ):
            try:
                cam = shots["09"]["outputs"][pname]["camera"]
                fh = cam["fill_measured"]["height"]
                if not (0.74 <= fh <= 0.80):
                    errors.append(f"09/{pname} fill height {fh} outside 0.74..0.80")
            except Exception:
                errors.append(f"missing manifest camera 09/{pname}")
        # source hash of pose 2 accuracy
        src = (ROOT / "render_hand_revD_stills.py").read_text()
        if "use_motion_blur = False" not in src:
            errors.append("driver missing use_motion_blur = False")
        # props
        props = m.get("props", {})
        nut = props.get("iso4032_m4_hex_nut", {})
        if abs(nut.get("across_flats_nominal_mm", 0) - 7.0) > 1e-6:
            errors.append("M4 nut nominal across flats != 7.00 mm")
        if abs(nut.get("across_corners_nominal_mm", 0) - 8.08) > 1e-6:
            errors.append("M4 nut nominal across corners != 8.08 mm")
        if abs(nut.get("axial_thickness_mm", 0) - 3.20) > 1e-6:
            errors.append("M4 nut axial thickness != 3.20 mm")
        if abs(nut.get("central_bore_mm", 0) - 3.30) > 1e-6:
            errors.append("M4 nut central bore != 3.30 mm")
        if abs(nut.get("thread_pitch_mm", 0) - 0.70) > 1e-6:
            errors.append("M4 nut thread pitch != 0.70 mm")
        if nut.get("stand_pin") != "none":
            errors.append("M4 nut stand pin must be removed")
        ang = nut.get("pad_parallel_angle_deg")
        if not (isinstance(ang, (int, float)) and ang <= 1.0):
            errors.append(f"M4 pad parallelism {ang} > 1.0 deg")
        sep = nut.get("pad_plane_separation_mm")
        if not (isinstance(sep, (int, float)) and abs(sep - 7.0) <= 0.02):
            errors.append(f"M4 plane separation {sep} not 7.00 mm")
        clr = nut.get("per_side_clearance_mm")
        if not (isinstance(clr, (int, float)) and 0.0 <= clr <= 0.0501):
            errors.append(f"M4 per-side visual kiss clearance {clr} outside 0.00..0.05 mm")
        bore_axis = nut.get("bore_axis_world_toward_camera") or []
        clamp_n = nut.get("clamp_normal_world") or []
        if len(bore_axis) == 3 and len(clamp_n) == 3:
            dot = abs(sum(float(a) * float(b) for a, b in zip(bore_axis, clamp_n)))
            if dot > 0.02:
                errors.append(f"M4 bore axis not perpendicular to clamp axis (dot {dot:.4f})")

        def check_bar(rec, length_key, length_mm, label):
            if abs(rec.get(length_key, 0) - length_mm) > 1e-6:
                errors.append(f"bar {label} length != {length_mm} mm")
            cc = rec.get("clearance_check_" + label) or {}
            if cc.get("penetrating_bodies"):
                errors.append(f"bar {label} penetrations: {cc['penetrating_bodies']}")
            mc = cc.get("min_clearance_mm")
            if not (isinstance(mc, (int, float)) and mc >= -0.001):
                errors.append(f"bar {label} min clearance {mc}")
            if label == "solo":
                if not (isinstance(mc, (int, float)) and mc <= 0.20):
                    errors.append("bar solo has no tangent contact body")
                tc = cc.get("target_clearances_mm", {})
                for f in ("index", "middle", "ring", "pinky"):
                    key = f"{f}_pad"
                    val = tc.get(key)
                    if not (isinstance(val, (int, float)) and 0.0 <= val <= 0.20):
                        errors.append(f"bar {key} clearance {val} not in 0.00..0.20 mm")
                tv = tc.get("thumb_pad")
                if not (isinstance(tv, (int, float)) and 0.0 <= tv <= 0.20):
                    errors.append(f"bar thumb_pad clearance {tv} not in 0.00..0.20 mm")

        bar = props.get("diamond_knurled_steel_bar", {})
        if abs(bar.get("diameter_mm", 0) - 28.0) > 1e-6:
            errors.append("bar diameter != 28.0 mm")
        check_bar(bar, "length_solo_and_video_mm", 210.0, "solo")
        check_bar(bar, "length_lineup_mm", 175.0, "lineup")
        if "roughness 0.42" not in str(bar.get("end_cap_finish", "")):
            errors.append("bar end cap finish missing roughness 0.42")
        notes.append(
            "lineup 07 is width-limited by the 175 mm bar (fill height "
            f"{shots.get('07', {}).get('outputs', {}).get('16x9', {}).get('camera', {}).get('fill_measured', {}).get('height')})"
        )

    # ---- geometry manifest
    if GEO_MANIFEST.exists():
        gm = json.loads(GEO_MANIFEST.read_text())
        if gm.get("cad_master_sha256") != sha256(MASTER):
            errors.append("geometry manifest CAD hash mismatch")
        if not (0.02 <= gm.get("chord_tolerance_mm", 0) <= 0.03):
            errors.append("geometry chord tolerance outside 0.02..0.03 mm")
        if gm.get("blender_scale_to_m") != 0.001:
            errors.append("geometry scale_to_m != 0.001")
        for st in (
            "pose1",
            "pose2",
            "pose3",
            "pose4",
            "midwave",
            "index45",
            "bar_grip",
        ):
            if st not in gm.get("states", {}):
                errors.append(f"geometry missing state {st}")
            elif gm["states"][st]["body_count"] != 67:
                errors.append(f"geometry {st} body_count != 67")
        cut = gm.get("states", {}).get("cutaway", {})
        if cut.get("body_count") != 7:
            errors.append("cutaway body_count != 7")
        if "split_body" not in json.dumps(cut.get("cut_plane", {})):
            errors.append("cutaway not recorded as SolidCraft BRep split")
    else:
        errors.append("missing geometry/manifest.json")

    # ---- report
    print(f"output root: {OUT}")
    print(f"files checked: {len(OPAQUE) + len(TRANSPARENT)} PNG + WebP pairs")
    print("\nimage stats (white clip = all RGB >= 250):")
    for rel in sorted(stats):
        s = stats[rel]
        print(
            f"  {rel:56s} mean={s['mean']} max={s['max']:3d} "
            f"white_clip={s['white_clip_pct']:.4f}% any_clip={s['any_channel_clip_pct']:.4f}%"
        )
    for n in notes:
        print("note:", n)
    if errors:
        print("\nQA FAIL:")
        for e in errors:
            print("  -", e)
        sys.exit(1)
    print(
        "\nQA PASS: all files, formats, alpha, manifest settings, fill ratios, prop clearances and highlight checks passed."
    )


if __name__ == "__main__":
    main()
