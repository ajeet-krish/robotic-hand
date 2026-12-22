#!/usr/bin/env python3
"""render_robotic_hand.py - staged portfolio studio render suite for the
locked Rev C 5-Finger Dexterous Robotic Hand.

Run headless:
  blender -b --python scripts/render_robotic_hand.py -- --preview --shots 01
  blender -b --python scripts/render_robotic_hand.py -- --variants all

Options (after --):
  --preview             low-res 32 sample previews into renders/robotic_hand/_preview
  --shots 01,03,...     select shots (all by default)
  --variants base|all|transparent
  --device GPU|CPU      Cycles device (default GPU / Metal)
  --no-webp             skip WebP copies
  --preview-scale 0.30  preview resolution scale

Geometry sources (no CAD modification):
  exports/revC/hand_revC_pose1_open.glb .. pose4_thumbs_up.glb
  renders/robotic_hand/geometry/hand_revC_midwave_5_35_65_70.glb
  renders/robotic_hand/geometry/hand_revC_index45_4bar.glb
  renders/robotic_hand/geometry/hand_revC_index75_cutaway.glb
"""

import argparse
import hashlib
import json
import math
import shutil
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import studio_base as sb  # noqa: E402

OUT = ROOT / "renders" / "robotic_hand"
GEO = OUT / "geometry"
MASTER = ROOT / "dexterous_hand_revC.sc"

GLB_PATH = {
    "pose1": ROOT / "exports" / "revC" / "hand_revC_pose1_open.glb",
    "pose2": ROOT / "exports" / "revC" / "hand_revC_pose2_pinch.glb",
    "pose3": ROOT / "exports" / "revC" / "hand_revC_pose3_grasp.glb",
    "pose4": ROOT / "exports" / "revC" / "hand_revC_pose4_thumbs_up.glb",
    "midwave": GEO / "hand_revC_midwave_5_35_65_70.glb",
    "index45": GEO / "hand_revC_index45_4bar.glb",
    "index75": GEO / "hand_revC_index75_cutaway.glb",
}

RES = {
    "4x3": (2400, 1800),
    "1x1": (1920, 1920),
    "16x9": (2560, 1440),
}
ASPECT_SUFFIX = {"1x1": "_1x1", "16x9": "_16x9", "4x3": "_4x3"}

FINGERS = ("index", "middle", "ring", "pinky")
ACT_PARTS = ("housing", "collar", "screw", "nut", "slider_rod", "jam_nut", "clevis")
ACT_BODIES = [f"actuator_{k}_{p}" for k in (1, 2, 3, 4) for p in ACT_PARTS]

INDEX_4BAR_BODIES = [
    "index_proximal",
    "index_middle",
    "index_distal",
    "index_pad",
    "index_link1",
    "index_link2",
    "index_pins",
]
THUMB_BODIES = [
    "thumb_cmc_housing",
    "thumb_cmc_yoke",
    "thumb_proximal",
    "thumb_distal",
    "thumb_pad",
    "thumb_link1",
    "thumb_pins",
]
CUTAWAY_BODIES = [f"actuator_1_{p}" for p in ACT_PARTS]

MATERIAL_MAP_NOTE = {
    "al_7075_satin": "palm_frame, all finger/thumb phalanges, thumb_cmc_yoke",
    "anodized_dark_slate": "actuator housings/slotted barrels, thumb_cmc_housing",
    "anodized_cobalt": "finger link1/link2 and thumb_link1 4-bar couplers",
    "brass_c360": "actuator collars, nuts/keys, clevis yokes",
    "steel_17_4ph_polished": "lead screws, hollow pushrods, hex jam nuts, all 40 pins",
    "silicone_charcoal": "5 tactile fingertip pads",
}


# ---------------------------------------------------------------------------
# Material map
# ---------------------------------------------------------------------------


def material_key_for_body(body):
    """Colorful mechanical mapping requested for the Rev C studio suite."""
    if body == "palm_frame":
        return "al_7075_satin"
    if body.endswith("_pad"):
        return "silicone_charcoal"
    if body.endswith("_pins") or body.endswith("pins"):
        return "steel_17_4ph_polished"
    if body.endswith("_link1") or body.endswith("_link2"):
        return "anodized_cobalt"
    if body == "thumb_cmc_housing":
        return "anodized_dark_slate"
    if body.startswith("actuator_"):
        if body.endswith("_housing"):
            return "anodized_dark_slate"
        if (
            body.endswith("_collar")
            or body.endswith("_nut")
            or body.endswith("_clevis")
        ):
            return "brass_c360"
        if (
            body.endswith("_screw")
            or body.endswith("_slider_rod")
            or body.endswith("_jam_nut")
        ):
            return "steel_17_4ph_polished"
    if body == "thumb_cmc_yoke":
        return "al_7075_satin"
    # finger / thumb phalanges
    if any(tag in body for tag in ("proximal", "middle", "distal")):
        return "al_7075_satin"
    return "al_7075_satin"


# ---------------------------------------------------------------------------
# CLI + scene helpers
# ---------------------------------------------------------------------------


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    ap = argparse.ArgumentParser(description="Rev C studio render suite")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--shots", default="")
    ap.add_argument(
        "--variants", default="", choices=["", "base", "all", "transparent"]
    )
    ap.add_argument("--device", default="GPU", choices=["GPU", "CPU"])
    ap.add_argument("--no-webp", action="store_true")
    ap.add_argument("--preview-scale", type=float, default=0.30)
    return ap.parse_args(argv)


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def out_root(args):
    return OUT / "_preview" if args.preview else OUT


def scaled_res(res, args):
    if not args.preview:
        return (int(res[0]), int(res[1]))
    s = float(args.preview_scale)
    w = max(64, int(round(res[0] * s / 2.0) * 2))
    h = max(64, int(round(res[1] * s / 2.0) * 2))
    return (w, h)


def mode_for(args):
    if args.variants:
        return args.variants
    return "base" if args.preview else "all"


def make_studio_scene(
    preset,
    args,
    transparent=False,
    shadow_catcher=False,
    res=(2400, 1800),
    camera_az=None,
):
    sc = sb.new_scene()
    samples = 32 if args.preview else 256
    thr = 0.035 if args.preview else 0.012
    min_s = 8 if args.preview else 16
    sb.configure_cycles(
        sc,
        samples=samples,
        adaptive_threshold=thr,
        adaptive_min_samples=min_s,
        preview=False,
        transparent=transparent,
        res=res,
        device=args.device,
    )
    sb.setup_world(sc, preset, transparent=transparent)
    sb.build_cyclorama(
        sc,
        preset,
        transparent=transparent,
        shadow_catcher=shadow_catcher,
        camera_az_deg=camera_az,
    )
    lib = sb.build_material_library()
    cam = sb.make_camera(sc)
    return sc, cam, lib


def load_bodies(sc, lib, glb_key, only=None, split_pins=False, prefix=""):
    path = GLB_PATH[glb_key]
    if not path.exists():
        raise FileNotFoundError(
            f"{path} missing; run python3 scripts/export_revC_render_glbs.py"
        )
    return sb.load_glb_bodies(
        sc,
        path,
        lib,
        only_bodies=only,
        split_pins=split_pins,
        material_lookup=material_key_for_body,
        name_prefix=prefix,
    )


def ob_bbox_center(ob):
    mn, mx = sb.world_bbox([ob])
    return (mn + mx) * 0.5


def objects_bbox_center(objs):
    mn, mx = sb.world_bbox(objs)
    return (mn + mx) * 0.5


def frame_and_render(
    sc,
    cam,
    preset,
    frame_objs,
    framing,
    res,
    out_png,
    transparent=False,
    webp=True,
):
    info = sb.auto_frame_camera(
        sc,
        cam,
        frame_objs,
        az_deg=framing["az"],
        el_deg=framing["el"],
        lens=framing.get("lens", 50.0),
        res=res,
        fill_height=framing.get("fill_height", 0.78),
        fill_width=framing.get("fill_width", 0.88),
        ortho=framing.get("ortho", False),
        dof_fstop=framing.get("dof_fstop"),
        dof_focus_objs=framing.get("dof_focus_objs"),
        dof_focus_point=framing.get("dof_focus_point"),
        use_vertices=framing.get("use_vertices", False),
    )
    target = Vector(info["target_m"])
    if framing.get("rig_radius") is not None:
        radius = float(framing["rig_radius"])
    else:
        mn, mx = sb.world_bbox(frame_objs)
        radius = 0.5 * max((mx - mn).x, (mx - mn).y, (mx - mn).z)
    sb.setup_light_rig(
        sc,
        preset,
        cam,
        target,
        radius,
        macro=bool(framing.get("macro", False)),
    )
    files = sb.render_still(
        sc,
        out_png,
        res=res,
        webp=webp,
        webp_quality=90,
        transparent=transparent,
    )
    return info, files


def register_output(
    rec, key, out_png, res, info, files, transparent=False, preview=False
):
    root = OUT
    try:
        png_rel = str(Path(out_png).relative_to(root))
    except Exception:
        png_rel = str(out_png)
    webp_rel = None
    for f in files:
        if str(f).endswith(".webp"):
            try:
                webp_rel = str(Path(f).relative_to(root))
            except Exception:
                webp_rel = str(f)
    rec.setdefault("outputs", {})[key] = {
        "png": png_rel,
        "webp": webp_rel,
        "resolution": [int(res[0]), int(res[1])],
        "transparent": bool(transparent),
        "camera": info,
    }


def save_manifest(rec, args, shot_meta=None):
    root = out_root(args)
    root.mkdir(parents=True, exist_ok=True)
    fname = root / ("manifest_preview.json" if args.preview else "manifest.json")
    if fname.exists():
        try:
            m = json.loads(fname.read_text())
        except Exception:
            m = {}
    else:
        m = {}
    m.setdefault("project", "Rev C 5-Finger Dexterous Robotic Hand studio renders")
    m.setdefault("cad_master", "dexterous_hand_revC.sc")
    m["cad_master_sha256"] = sha256_file(MASTER)
    m.setdefault("framework", "scripts/studio_base.py")
    m.setdefault("driver", "scripts/render_robotic_hand.py")
    m.setdefault(
        "render_settings",
        {
            "engine": "CYCLES",
            "device": args.device,
            "samples_final": 256,
            "adaptive_threshold_final": 0.012,
            "denoiser": "OPENIMAGEDENOISE",
            "denoising_input_passes": "RGB_ALBEDO_NORMAL",
            "view_transform": "AgX",
            "look": "AgX - Medium High Contrast",
            "preview": bool(args.preview),
            "preview_samples": 32 if args.preview else None,
        },
    )
    m.setdefault("materials", MATERIAL_MAP_NOTE)
    m.setdefault("shots", {})
    shot_id = rec["shot"]
    m["shots"][shot_id] = rec
    if shot_meta:
        m["shots"][shot_id].update(shot_meta)
    fname.write_text(json.dumps(m, indent=1) + "\n")
    return fname


def aspect_filename(name, aspect, primary):
    if aspect == primary:
        return f"{name}.png"
    return f"{name}{ASPECT_SUFFIX[aspect]}.png"


def aspect_list_for(mode, primary, all_aspects):
    if mode == "base":
        return [primary]
    if mode == "all":
        return list(all_aspects)
    return []


# ---------------------------------------------------------------------------
# Shot 01 - Hero 3/4 palmar mid-wave
# ---------------------------------------------------------------------------


def shot_01(args):
    shot_id = "01"
    name = "01_hero_palmar_wave"
    preset = "dark_studio"
    mode = mode_for(args)
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    primary = "4x3"
    aspects = aspect_list_for(mode, primary, ["4x3", "1x1", "16x9"])
    framing = dict(
        az=-15.0,
        el=-4.0,
        lens=50.0,
        fill_height=0.78,
        fill_width=0.88,
        macro=False,
    )
    root = out_root(args)
    if aspects:
        sc, cam, lib = make_studio_scene(preset, args, res=RES[primary])
        objs = load_bodies(sc, lib, "midwave", split_pins=False)
        for aspect in aspects:
            res = scaled_res(RES[aspect], args)
            rel = aspect_filename(name, aspect, primary)
            out_png = root / rel
            info, files = frame_and_render(
                sc, cam, preset, objs, framing, res, out_png, webp=not args.no_webp
            )
            register_output(
                rec, aspect, out_png, res, info, files, preview=args.preview
            )
            print(f"[{name}] rendered {rel} {res}")
    if mode in ("all", "transparent"):
        sc, cam, lib = make_studio_scene(
            preset, args, transparent=True, shadow_catcher=True, res=RES[primary]
        )
        objs = load_bodies(sc, lib, "midwave", split_pins=False)
        res = scaled_res(RES[primary], args)
        rel = f"transparent/{name}_transparent.png"
        out_png = root / rel
        info, files = frame_and_render(
            sc,
            cam,
            preset,
            objs,
            framing,
            res,
            out_png,
            transparent=True,
            webp=(not args.no_webp) and (not args.preview),
        )
        register_output(
            rec, "transparent_4x3", out_png, res, info, files, transparent=True
        )
        print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


# ---------------------------------------------------------------------------
# Shot 02 - Dorsal 3/4 bridge view (Pose 1 Open)
# ---------------------------------------------------------------------------


def shot_02(args):
    shot_id = "02"
    name = "02_dorsal_bridge"
    preset = "dark_studio"
    mode = mode_for(args)
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    primary = "4x3"
    aspects = aspect_list_for(mode, primary, ["4x3", "1x1", "16x9"])
    framing = dict(
        az=206.0,
        el=17.0,
        lens=50.0,
        fill_height=0.78,
        fill_width=0.88,
        macro=False,
    )
    root = out_root(args)
    if aspects:
        sc, cam, lib = make_studio_scene(preset, args, res=RES[primary])
        objs = load_bodies(sc, lib, "pose1", split_pins=False)
        for aspect in aspects:
            res = scaled_res(RES[aspect], args)
            rel = aspect_filename(name, aspect, primary)
            out_png = root / rel
            info, files = frame_and_render(
                sc, cam, preset, objs, framing, res, out_png, webp=not args.no_webp
            )
            register_output(
                rec, aspect, out_png, res, info, files, preview=args.preview
            )
            print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


# ---------------------------------------------------------------------------
# Shot 03 - Macro lead-screw actuator close-up (mid-wave, 85 mm f/5.6)
# ---------------------------------------------------------------------------


def shot_03(args):
    shot_id = "03"
    name = "03_macro_actuators"
    preset = "dark_studio"
    mode = mode_for(args)
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    primary = "4x3"
    aspects = aspect_list_for(mode, primary, ["4x3", "1x1", "16x9"])
    framing = dict(
        az=-19.0,
        el=-1.0,
        lens=85.0,
        fill_height=0.78,
        fill_width=0.88,
        dof_fstop=5.6,
        macro=True,
    )
    root = out_root(args)
    if aspects:
        sc, cam, lib = make_studio_scene(preset, args, res=RES[primary])
        all_objs = load_bodies(sc, lib, "midwave", split_pins=False)
        act_objs = [o for o in all_objs if o.get("revc_body") in ACT_BODIES]
        f = dict(framing)
        f["dof_focus_objs"] = act_objs
        for aspect in aspects:
            res = scaled_res(RES[aspect], args)
            rel = aspect_filename(name, aspect, primary)
            out_png = root / rel
            info, files = frame_and_render(
                sc, cam, preset, act_objs, f, res, out_png, webp=not args.no_webp
            )
            register_output(
                rec, aspect, out_png, res, info, files, preview=args.preview
            )
            print(f"[{name}] rendered {rel} {res}")
    if mode in ("all", "transparent"):
        sc, cam, lib = make_studio_scene(
            preset, args, transparent=True, shadow_catcher=True, res=RES[primary]
        )
        all_objs = load_bodies(sc, lib, "midwave", split_pins=False)
        act_objs = [o for o in all_objs if o.get("revc_body") in ACT_BODIES]
        f = dict(framing)
        f["dof_focus_objs"] = act_objs
        res = scaled_res(RES[primary], args)
        rel = f"transparent/{name}_transparent.png"
        out_png = root / rel
        info, files = frame_and_render(
            sc,
            cam,
            preset,
            act_objs,
            f,
            res,
            out_png,
            transparent=True,
            webp=(not args.no_webp) and (not args.preview),
        )
        register_output(
            rec, "transparent_4x3", out_png, res, info, files, transparent=True
        )
        print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


# ---------------------------------------------------------------------------
# Shot 04 - Side-profile precision pinch hero (Pose 2, -X radial, 85 mm f/8)
# ---------------------------------------------------------------------------


def shot_04(args):
    shot_id = "04"
    name = "04_pinch_profile"
    preset = "dark_studio"
    mode = mode_for(args)
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    primary = "4x3"
    aspects = aspect_list_for(mode, primary, ["4x3", "1x1", "16x9"])
    framing = dict(
        az=-90.0,
        el=5.0,
        lens=85.0,
        fill_height=0.78,
        fill_width=0.88,
        dof_fstop=8.0,
        macro=False,
    )
    root = out_root(args)

    def make_framing(objs):
        f = dict(framing)
        by = {o.get("revc_body"): o for o in objs}
        if "index_pad" in by and "thumb_pad" in by:
            focus = (
                ob_bbox_center(by["index_pad"]) + ob_bbox_center(by["thumb_pad"])
            ) * 0.5
            f["dof_focus_point"] = focus
        return f

    if aspects:
        sc, cam, lib = make_studio_scene(preset, args, res=RES[primary])
        objs = load_bodies(sc, lib, "pose2", split_pins=False)
        f = make_framing(objs)
        for aspect in aspects:
            res = scaled_res(RES[aspect], args)
            rel = aspect_filename(name, aspect, primary)
            out_png = root / rel
            info, files = frame_and_render(
                sc, cam, preset, objs, f, res, out_png, webp=not args.no_webp
            )
            register_output(
                rec, aspect, out_png, res, info, files, preview=args.preview
            )
            print(f"[{name}] rendered {rel} {res}")
    if mode in ("all", "transparent"):
        sc, cam, lib = make_studio_scene(
            preset, args, transparent=True, shadow_catcher=True, res=RES[primary]
        )
        objs = load_bodies(sc, lib, "pose2", split_pins=False)
        f = make_framing(objs)
        res = scaled_res(RES[primary], args)
        rel = f"transparent/{name}_transparent.png"
        out_png = root / rel
        info, files = frame_and_render(
            sc,
            cam,
            preset,
            objs,
            f,
            res,
            out_png,
            transparent=True,
            webp=(not args.no_webp) and (not args.preview),
        )
        register_output(
            rec, "transparent_4x3", out_png, res, info, files, transparent=True
        )
        print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


# ---------------------------------------------------------------------------
# Shot 05 - 4-pose comparison lineup on one floor (base 2560x1440)
# ---------------------------------------------------------------------------


def shot_05(args):
    shot_id = "05"
    name = "05_pose_lineup"
    preset = "dark_studio"
    mode = mode_for(args)
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    primary = "16x9"
    aspects = aspect_list_for(mode, primary, ["16x9", "4x3", "1x1"])
    root = out_root(args)
    framing = dict(
        az=10.0,
        el=9.0,
        lens=40.0,
        fill_height=0.76,
        fill_width=0.90,
        macro=False,
    )
    if aspects or mode == "all":
        pass
    if aspects:
        sc, cam, lib = make_studio_scene(preset, args, res=RES[primary])
        pose_keys = ["pose1", "pose2", "pose3", "pose4"]
        pose_objs = []
        all_objs = []
        for i, pk in enumerate(pose_keys):
            objs_i = load_bodies(sc, lib, pk, split_pins=False, prefix=f"pose{i + 1}_")
            pose_objs.append(objs_i)
            all_objs += objs_i
        # spread side by side along the camera-right axis so pose 1 reads left
        dirv = sb.direction_from_angles(framing["az"], framing["el"]).normalized()
        quat = (-dirv).to_track_quat("-Z", "Y")
        right = quat @ Vector((1, 0, 0))
        gap = 0.055
        extents = []
        for objs_i in pose_objs:
            pts = []
            for ob in objs_i:
                mw = ob.matrix_world
                for c in ob.bound_box:
                    pts.append(mw @ Vector(c))
            vals = [p.dot(right) for p in pts]
            extents.append((min(vals), max(vals)))
        widths = [e[1] - e[0] for e in extents]
        total = sum(widths) + gap * (len(widths) - 1)
        edges = []
        cur = -0.5 * total
        for w in widths:
            edges.append((cur, cur + w))
            cur += w + gap
        for i, (objs_i, ext) in enumerate(zip(pose_objs, extents)):
            cur_center = 0.5 * (ext[0] + ext[1])
            des_center = 0.5 * (edges[i][0] + edges[i][1])
            shift = right * (des_center - cur_center)
            for ob in objs_i:
                ob.location = ob.location + shift
        # ground all poses on floor z = 0
        mn, mx = sb.world_bbox(all_objs)
        if abs(mn.z) > 1e-6:
            dz = -mn.z
            for ob in all_objs:
                ob.location.z += dz
        for aspect in aspects:
            res = scaled_res(RES[aspect], args)
            rel = aspect_filename(name, aspect, primary)
            out_png = root / rel
            info, files = frame_and_render(
                sc, cam, preset, all_objs, framing, res, out_png, webp=not args.no_webp
            )
            register_output(
                rec, aspect, out_png, res, info, files, preview=args.preview
            )
            print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


# ---------------------------------------------------------------------------
# Shot 06 - Staged multi-axis exploded assembly (light_editorial)
# ---------------------------------------------------------------------------


def make_simple_material(name, hex_color, roughness=0.6, metallic=0.0):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        bpy.data.materials.remove(mat)
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = sb.hex_to_linear_rgba(hex_color)
    bsdf.inputs["Roughness"].default_value = float(roughness)
    bsdf.inputs["Metallic"].default_value = float(metallic)
    nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
    return mat


def build_exploded(args):
    preset = "light_editorial"
    sc, cam, lib = make_studio_scene(
        preset, args, res=RES["4x3"], camera_az=-22.0
    )
    objs = load_bodies(sc, lib, "pose1", split_pins=True)
    body_objs = {}
    pin_objs = []
    for ob in objs:
        if ob.get("revc_kind") == "pin":
            pin_objs.append(ob)
        else:
            body_objs[ob["revc_body"]] = ob
    ctr = {n: ob_bbox_center(ob) for n, ob in body_objs.items()}
    applied = {}

    def add_off(ob, vec):
        v = Vector(vec)
        ob.location = ob.location + v
        applied[ob.name] = applied.get(ob.name, Vector((0, 0, 0))) + v

    # ---- 4 finger assemblies upward (+Z) with cobalt links fanned out and pins extracted
    fan = {
        "index": -0.078,
        "middle": -0.026,
        "ring": 0.026,
        "pinky": 0.078,
    }
    guide_segments = []
    finger_guides = []
    for f in FINGERS:
        c_prox = ctr[f"{f}_proximal"]
        c_dist = ctr[f"{f}_distal"]
        U = (c_dist - c_prox).normalized()
        x0 = c_prox.x
        fx = Vector((fan[f], 0.0, 0.0))
        add_off(body_objs[f"{f}_proximal"], fx + U * 0.042)
        add_off(body_objs[f"{f}_middle"], fx + U * 0.088)
        add_off(body_objs[f"{f}_distal"], fx + U * 0.132)
        add_off(body_objs[f"{f}_pad"], fx + U * 0.160 + Vector((0.0, 0.018, 0.0)))
        for tag in ("link1", "link2"):
            ob = body_objs[f"{f}_{tag}"]
            side = 1.0 if ctr[f"{f}_{tag}"].x >= x0 else -1.0
            add_off(
                ob,
                fx + U * 0.064 + Vector((side * 0.042, 0.036, 0.0)),
            )
        # pins: move the 8-pin group as a tidy extracted set forward of the column
        pin_side = 1.0 if f in ("ring", "pinky") else -1.0
        pin_vec = fx + U * 0.026 + Vector((pin_side * 0.008, 0.070, 0.0))
        for ob in pin_objs:
            if ob.get("revc_body") == f"{f}_pins":
                add_off(ob, pin_vec)
        # guide line through the exploded finger column
        p_top = ctr[f"{f}_pad"] + applied[body_objs[f"{f}_pad"].name] + U * 0.030
        p_bot = (
            ctr[f"{f}_proximal"] + applied[body_objs[f"{f}_proximal"].name] - U * 0.075
        )
        finger_guides.append((p_bot, p_top))

    # ---- thumb CMC stack pulled radially (-X, +Y)
    D = Vector((-0.72, 0.68, 0.12)).normalized()
    side_t = Vector((-0.68, -0.72, 0.10)).normalized()
    thumb_off = {
        "thumb_cmc_housing": D * 0.020,
        "thumb_cmc_yoke": D * 0.055,
        "thumb_proximal": D * 0.095,
        "thumb_distal": D * 0.140,
        "thumb_pad": D * 0.172 + Vector((0, 0, 0.015)),
        "thumb_link1": D * 0.102 + side_t * 0.032,
    }
    for body, vec in thumb_off.items():
        add_off(body_objs[body], vec)
    thumb_pin_vec = D * 0.088 + Vector((0.0, 0.0, 0.028))
    for ob in pin_objs:
        if ob.get("revc_body") == "thumb_pins":
            add_off(ob, thumb_pin_vec)
    p_th0 = (
        ctr["thumb_cmc_housing"]
        + applied[body_objs["thumb_cmc_housing"].name]
        - D * 0.010
    )
    p_th1 = ctr["thumb_pad"] + applied[body_objs["thumb_pad"].name] + D * 0.035
    thumb_guides = [(p_th0, p_th1)]

    # ---- 4 slotted lead-screw actuators pulled forward (+Y) and spread along their axes
    F = Vector((0.050, 0.200, 0.0))
    act_guides = []
    act_shift = {
        "housing": 0.000,
        "collar": 0.020,
        "screw": 0.063,
        "nut": 0.079,
        "slider_rod": 0.091,
        "jam_nut": 0.105,
        "clevis": 0.122,
    }
    for k in (1, 2, 3, 4):
        h = f"actuator_{k}_housing"
        cl = f"actuator_{k}_clevis"
        u = (ctr[cl] - ctr[h]).normalized()
        # per-actuator lateral fan for legibility
        fx = Vector(((k - 2.5) * 0.040, 0.0, 0.0))
        for part in ACT_PARTS:
            body = f"actuator_{k}_{part}"
            add_off(body_objs[body], F + fx + u * act_shift[part])
        p0 = ctr[h] + applied[h] - u * 0.030
        p1 = ctr[cl] + applied[cl] + u * 0.055
        act_guides.append((p0, p1))

    # ---- actuator anchor pins: extracted dorsally-outward, kept above floor
    for ob in pin_objs:
        if ob.get("revc_body") == "actuator_pins":
            add_off(ob, Vector((0.0, -0.060, 0.055)))

    # ---- keep everything above floor (palm remains the lowest anchor)
    all_objs = list(body_objs.values()) + list(pin_objs)
    mn, mx = sb.world_bbox(all_objs)
    if mn.z < 0.0:
        for ob in all_objs:
            ob.location.z += -mn.z

    # ---- guide lines (thin technical pass, light_editorial only)
    guide_mat = make_simple_material("studio_guide_line", "#737986", roughness=0.62)
    for i, (p0, p1) in enumerate(act_guides):
        sb.add_guide_line(
            sc, f"guide_actuator_{i + 1}", p0, p1, radius=0.00030, material=guide_mat
        )
    for i, (p0, p1) in enumerate(finger_guides):
        sb.add_guide_line(
            sc, f"guide_finger_{i + 1}", p0, p1, radius=0.00026, material=guide_mat
        )
    for i, (p0, p1) in enumerate(thumb_guides):
        sb.add_guide_line(
            sc, f"guide_thumb_{i + 1}", p0, p1, radius=0.00028, material=guide_mat
        )
    return sc, cam, all_objs, preset


def shot_06(args):
    shot_id = "06"
    name = "06_exploded_full"
    preset = "light_editorial"
    mode = mode_for(args)
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    root = out_root(args)
    framing = dict(
        az=-22.0,
        el=31.0,
        lens=45.0,
        fill_height=0.79,
        fill_width=0.88,
        macro=False,
    )
    if mode in ("base", "all"):
        sc, cam, all_objs, preset = build_exploded(args)
        res = scaled_res(RES["4x3"], args)
        rel = f"{name}.png"
        out_png = root / rel
        info, files = frame_and_render(
            sc, cam, preset, all_objs, framing, res, out_png, webp=not args.no_webp
        )
        register_output(rec, "4x3", out_png, res, info, files, preview=args.preview)
        print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


# ---------------------------------------------------------------------------
# Shot 07 - Individual parts and sub-assembly sheets (light_editorial)
# ---------------------------------------------------------------------------


def normalize_part(objs):
    mn, mx = sb.world_bbox(objs)
    shift = Vector((-(mn.x + mx.x) * 0.5, -(mn.y + mx.y) * 0.5, -mn.z))
    for ob in objs:
        ob.location = ob.location + shift
    return shift


def apply_boolean_cut_x(sc, objs, plane_x):
    """Cut meshes at world X = plane_x, keeping the +X side (non-destructive CAD;
    render scene only). New faces inherit each body's material slot 0."""
    x0 = float(plane_x)
    x1 = x0 + 0.3
    y0, y1 = -0.3, 0.3
    z0, z1 = -0.15, 0.35
    verts = [
        (x0, y0, z0),
        (x1, y0, z0),
        (x1, y1, z0),
        (x0, y1, z0),
        (x0, y0, z1),
        (x1, y0, z1),
        (x1, y1, z1),
        (x0, y1, z1),
    ]
    faces = [
        (0, 1, 2, 3),
        (4, 7, 6, 5),
        (0, 4, 5, 1),
        (1, 5, 6, 2),
        (2, 6, 7, 3),
        (3, 7, 4, 0),
    ]
    cutter = sb.make_mesh_object(
        sc, "studio_cut_cutter", verts, faces, material=None, smooth_angle_deg=None
    )
    cutter.hide_render = True
    bpy.context.view_layer.update()
    for ob in objs:
        mod = ob.modifiers.new("StudioCut", "BOOLEAN")
        mod.operation = "INTERSECT"
        mod.solver = "EXACT"
        mod.object = cutter
        bpy.context.view_layer.objects.active = ob
        ob.select_set(True)
        bpy.ops.object.modifier_apply(modifier=mod.name)
        ob.select_set(False)
    bpy.data.objects.remove(cutter, do_unlink=True)


def part_render(
    args,
    shot_id,
    part_name,
    glb_key,
    only_bodies,
    preset,
    framing,
    cut_x=None,
    transparent_ok=True,
):
    mode = mode_for(args)
    name = f"07_parts/{part_name}"
    rec = {"shot": shot_id, "name": name, "preset": preset, "outputs": {}}
    root = out_root(args)
    primary = "4x3"
    aspects = aspect_list_for(mode, primary, [primary])
    if aspects:
        sc, cam, lib = make_studio_scene(
            preset, args, res=RES[primary], camera_az=framing.get("az")
        )
        objs = load_bodies(sc, lib, glb_key, only=only_bodies, split_pins=False)
        if cut_x is not None:
            apply_boolean_cut_x(sc, objs, cut_x)
        normalize_part(objs)
        res = scaled_res(RES[primary], args)
        rel = f"07_parts/{part_name}.png"
        out_png = root / rel
        info, files = frame_and_render(
            sc, cam, preset, objs, framing, res, out_png, webp=not args.no_webp
        )
        register_output(rec, "4x3", out_png, res, info, files, preview=args.preview)
        print(f"[{name}] rendered {rel} {res}")
    if transparent_ok and mode in ("all", "transparent"):
        sc, cam, lib = make_studio_scene(
            preset, args, transparent=True, shadow_catcher=False, res=RES[primary]
        )
        objs = load_bodies(sc, lib, glb_key, only=only_bodies, split_pins=False)
        if cut_x is not None:
            apply_boolean_cut_x(sc, objs, cut_x)
        normalize_part(objs)
        res = scaled_res(RES[primary], args)
        rel = f"transparent/{part_name}_transparent.png"
        out_png = root / rel
        info, files = frame_and_render(
            sc,
            cam,
            preset,
            objs,
            framing,
            res,
            out_png,
            transparent=True,
            webp=(not args.no_webp) and (not args.preview),
        )
        register_output(
            rec, "transparent_4x3", out_png, res, info, files, transparent=True
        )
        print(f"[{name}] rendered {rel} {res}")
    save_manifest(rec, args)


def shot_07_parts(args):
    preset = "light_editorial"
    # 1. palm_frame isolated
    part_render(
        args,
        "07a",
        "part_palm_frame",
        "pose1",
        ["palm_frame"],
        preset,
        dict(
            az=-32.0,
            el=20.0,
            lens=85.0,
            fill_height=0.78,
            fill_width=0.88,
            dof_fstop=8.0,
            macro=False,
        ),
    )
    # 2. index actuator cutaway (exact GLB bisected at X = -29.25 mm)
    part_render(
        args,
        "07b",
        "part_slotted_actuator_cutaway",
        "index75",
        CUTAWAY_BODIES,
        preset,
        dict(
            az=-74.0,
            el=7.0,
            lens=85.0,
            fill_height=0.78,
            fill_width=0.88,
            dof_fstop=8.0,
            macro=True,
        ),
        cut_x=-0.02925,
    )
    # 3. index finger 4-bar at 45 deg
    part_render(
        args,
        "07c",
        "part_index_4bar",
        "index45",
        INDEX_4BAR_BODIES,
        preset,
        dict(
            az=-62.0,
            el=12.0,
            lens=85.0,
            fill_height=0.78,
            fill_width=0.88,
            dof_fstop=8.0,
            macro=True,
        ),
    )
    # 4. thumb CMC stack
    part_render(
        args,
        "07d",
        "part_thumb_cmc_stack",
        "pose1",
        THUMB_BODIES,
        preset,
        dict(
            az=-52.0,
            el=18.0,
            lens=85.0,
            fill_height=0.78,
            fill_width=0.88,
            dof_fstop=8.0,
            macro=True,
        ),
    )


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


SHOT_FUNCS = {
    "01": shot_01,
    "02": shot_02,
    "03": shot_03,
    "04": shot_04,
    "05": shot_05,
    "06": shot_06,
    "07": shot_07_parts,
}


def main():
    args = parse_args()
    t0 = time.time()
    sha_before = sha256_file(MASTER)
    selected = [s.strip().zfill(2) for s in args.shots.split(",") if s.strip()]
    if not selected:
        selected = list(SHOT_FUNCS.keys())
    if args.preview:
        print(f"[suite] PREVIEW mode -> {out_root(args)} scale={args.preview_scale}")
    print(f"[suite] device={args.device} shots={selected} variants={mode_for(args)}")
    for sid in selected:
        if sid not in SHOT_FUNCS:
            print(f"[suite] unknown shot id {sid}, skipping")
            continue
        ts = time.time()
        SHOT_FUNCS[sid](args)
        print(f"[suite] shot {sid} done in {time.time() - ts:.1f}s")
    sha_after = sha256_file(MASTER)
    if sha_before != sha_after:
        raise SystemExit("CAD master hash changed during render suite")
    print(f"[suite] CAD master unchanged sha256={sha_after[:16]}...")
    print(f"[suite] all selected shots done in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
