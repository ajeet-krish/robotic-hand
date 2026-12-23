#!/usr/bin/env python3
"""render_hand_revD_stills.py - headless Blender studio pipeline for the locked
Rev D Dexterous Robotic Hand in the stealth_red dark-frame colorway.

Run headless (Blender 4.2+ compatible, validated on Blender 5.2.3 LTS):
  blender -b --python render_hand_revD_stills.py -- --shots 01,02a,05,08 --verify64
  blender -b --python render_hand_revD_stills.py -- --shots 01 --preview
  blender -b --python render_hand_revD_stills.py --

Modes:
  default    256 samples, adaptive 0.012, full resolution, PNG + WebP q90
  --verify64 64 samples, full resolution, primary inspection outputs only
  --preview  24 samples, reduced resolution, PNG only

Outputs go to renders/robotic_hand_revD_stealth_red/. The locked CAD master is
never written. Render geometry comes from renders/.../geometry/revD_*.glb,
exported by scripts/export_revD_render_meshes.py through SolidCraft.
"""

import argparse
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

import bmesh
import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
ROOT = HERE
SCRIPTS = ROOT / "scripts"
sys.path.insert(0, str(SCRIPTS))
import studio_base as sb  # noqa: E402
import revD_grip_solvers as grips  # noqa: E402

OUT = ROOT / "renders" / "robotic_hand_revD_stealth_red"
GEO = OUT / "geometry"
MASTER = ROOT / "dexterous_hand_revD.sc"

GEO_FILES = {
    "pose1": GEO / "revD_pose1.glb",
    "pose2": GEO / "revD_pose2.glb",
    "pose3": GEO / "revD_pose3.glb",
    "pose4": GEO / "revD_pose4.glb",
    "midwave": GEO / "revD_midwave.glb",
    "index45": GEO / "revD_index45.glb",
    "bar_grip": GEO / "revD_bar_grip.glb",
    "cutaway": GEO / "revD_cutaway_index_actuator.glb",
}

COLORWAY = "stealth_red"
RES = {
    "4x3": (2400, 1800),
    "1x1": (1920, 1920),
    "16x9": (2560, 1440),
}

# Shared solver constants (CAD millimetres, converted to metres by the helpers).
NUT_ACROSS_FLATS_MM = grips.NUT_ACROSS_FLATS_MM
NUT_ACROSS_CORNERS_MM = grips.NUT_ACROSS_CORNERS_MM
NUT_NOMINAL_THICKNESS_MM = grips.NUT_NOMINAL_THICKNESS_MM
NUT_BORE_MAJOR_MM = grips.NUT_BORE_MAJOR_MM
NUT_PITCH_MM = grips.NUT_PITCH_MM
NUT_FIT_CLEARANCE_MM = grips.NUT_FIT_CLEARANCE_MM
NUT_CROWN_CHAMFER_ANGLE_DEG = grips.NUT_CROWN_CHAMFER_ANGLE_DEG
NUT_PROUD_Z_MM = grips.NUT_PROUD_Z_MM

BAR_DIAMETER_MM = grips.BAR_DIAMETER_MM
BAR_RADIUS_MM = grips.BAR_RADIUS_MM
BAR_LENGTH_SOLO_MM = grips.BAR_LENGTH_SOLO_MM
BAR_LENGTH_LINEUP_MM = grips.BAR_LENGTH_LINEUP_MM
BAR_GRIP_ZONE_MM = grips.BAR_GRIP_ZONE_MM
BAR_CHAMFER_MM = grips.BAR_CHAMFER_MM
BAR_KNURL_PITCH_MM = grips.BAR_KNURL_PITCH_MM
BAR_KNURL_DEPTH_MM = grips.BAR_KNURL_DEPTH_MM
BAR_AXIS_CENTER_MM = grips.BAR_AXIS_CENTER_MM
BAR_AXIS_X_MM = BAR_AXIS_CENTER_MM[0]
BAR_AXIS_Y_MM = BAR_AXIS_CENTER_MM[1]
BAR_AXIS_Z_MM = BAR_AXIS_CENTER_MM[2]
BAR_LENGTH_MM = BAR_LENGTH_SOLO_MM
PINCH_PARAMS = grips.PINCH_PARAMS
BAR_GRIP_PARAMS = grips.BAR_GRIP_PARAMS

FINGERS = ("index", "middle", "ring", "pinky")
ACTUATOR_PARTS = (
    "housing",
    "collar",
    "screw",
    "nut",
    "slider_rod",
    "jam_nut",
    "clevis",
)
ACT_BODIES = [f"actuator_{k}_{p}" for k in (1, 2, 3, 4) for p in ACTUATOR_PARTS]
CUTAWAY_BODIES = [f"actuator_1_{p}" for p in ACTUATOR_PARTS]
PIN_GROUP_BODIES = {
    "actuator_pins",
    "thumb_pins",
    "index_pins",
    "middle_pins",
    "ring_pins",
    "pinky_pins",
}
FINGER_PARTS = ("proximal", "middle", "distal", "pad", "link1", "link2")
PINCH_FRAME_BODIES = [f"index_{p}" for p in (*FINGER_PARTS, "pins")] + [
    "thumb_proximal",
    "thumb_distal",
    "thumb_pad",
    "thumb_link1",
    "thumb_pron_collar",
    "thumb_pins",
]
PINCH_MACRO_FRAME_BODIES = [
    "index_distal",
    "index_pad",
    "thumb_distal",
    "thumb_pad",
]
THUMB_STACK_FRAME_BODIES = [
    "thumb_cmc_housing",
    "thumb_cmc_yoke",
    "thumb_swivel_lug",
    "thumb_pron_collar",
    "thumb_link1",
    "thumb_proximal",
    "thumb_distal",
    "thumb_pad",
    "thumb_pins",
]
THUMB_ALL_BODIES = [
    "thumb_cmc_housing",
    "thumb_cmc_yoke",
    "thumb_swivel_lug",
    "thumb_pron_collar",
    "thumb_link1",
    "thumb_proximal",
    "thumb_distal",
    "thumb_pad",
    "thumb_pins",
]
INDEX_4BAR_BODIES = [f"index_{p}" for p in (*FINGER_PARTS, "pins")]

# 0.6 to 0.8 stops of overhead key exposure reduction, locked at -0.70 EV.
KEY_EXPOSURE_STOPS = -0.78
KEY_POWER_FACTOR = 2.0**KEY_EXPOSURE_STOPS
REFLECTION_DOME_STRENGTH = 0.28


# ---------------------------------------------------------------------------
# CLI / paths / manifest helpers
# ---------------------------------------------------------------------------


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    ap = argparse.ArgumentParser(description="Rev D stealth_red studio stills")
    ap.add_argument(
        "--preview", action="store_true", help="fast 24-sample reduced pass"
    )
    ap.add_argument(
        "--verify64", action="store_true", help="64-sample full-res inspection pass"
    )
    ap.add_argument(
        "--shots", default="", help="comma list: 01,02a,02b,03,04,05,06,07,08,09"
    )
    ap.add_argument("--device", default="GPU", choices=["GPU", "CPU"])
    ap.add_argument("--no-webp", action="store_true")
    ap.add_argument("--preview-scale", type=float, default=0.35)
    args = ap.parse_args(argv)
    if args.preview and args.verify64:
        raise SystemExit("choose either --preview or --verify64")
    args.mode = (
        "preview" if args.preview else ("verify64" if args.verify64 else "final")
    )
    return args


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def out_root(args):
    if args.mode == "preview":
        return OUT / "_preview"
    if args.mode == "verify64":
        return OUT / "_verify64"
    return OUT


def manifest_path(args):
    if args.mode == "preview":
        return out_root(args) / "manifest_preview.json"
    if args.mode == "verify64":
        return out_root(args) / "verify64_manifest.json"
    return OUT / "manifest.json"


def scaled_res(res, args):
    if args.mode != "preview":
        return (int(res[0]), int(res[1]))
    s = float(args.preview_scale)
    w = max(64, int(round(res[0] * s / 2.0) * 2))
    h = max(64, int(round(res[1] * s / 2.0) * 2))
    return (w, h)


def render_webp_enabled(args):
    return (not args.no_webp) and args.mode == "final"


def rel_to_out(path):
    try:
        return str(Path(path).relative_to(OUT))
    except Exception:
        return str(path)


# ---------------------------------------------------------------------------
# Studio presets, custom world and Cycles configuration
# ---------------------------------------------------------------------------


def configure_presets():
    """Patch the shared cyclorama/light preset table for stealth_red."""
    sb.STUDIO_PRESETS["dark_studio"].update(
        dict(
            backdrop_hex="#12141a",
            floor_hex="#12141a",
            floor_roughness=0.42,
            wall_roughness=0.56,
            floor_specular=0.10,
            world_hex="#12141a",
            world_strength=0.45,
            exposure=-0.40,
            key_kelvin=5600,
            rim_kelvin=6500,
            fill_kelvin=4200,
            catchlight_kelvin=5600,
            light_scale=1.0,
            key_energy=20.8,
            top_energy=6.2,
            rim_energy=23.5,
            fill_energy=5.3,
            catchlight_energy=7.2,
            key_size=(0.80, 0.58),
            fill_size=(0.86, 0.62),
            rim_size=(0.10, 0.64),
            top_size=(0.55, 0.47),
            catchlight_size=(0.24, 0.14),
            reflection_flags=False,
            backdrop_camera_emission=2.65,
        )
    )
    sb.STUDIO_PRESETS["light_editorial"].update(
        dict(
            backdrop_hex="#eceef2",
            floor_hex="#eceef2",
            floor_roughness=0.55,
            wall_roughness=0.58,
            floor_specular=0.06,
            world_hex="#eceef2",
            world_strength=1.0,
            exposure=0.25,
            key_kelvin=5600,
            rim_kelvin=6500,
            fill_kelvin=4200,
            catchlight_kelvin=5600,
            light_scale=1.0,
            key_energy=16.5,
            top_energy=1.3,
            rim_energy=10.0,
            fill_energy=1.5,
            catchlight_energy=3.0,
            key_size=(0.58, 0.46),
            fill_size=(0.92, 0.72),
            rim_size=(0.10, 0.64),
            top_size=(0.55, 0.46),
            catchlight_size=(0.22, 0.13),
            reflection_flags=True,
            backdrop_camera_emission=1.45,
        )
    )


def configure_cycles(scene, res, args, transparent=False):
    preview = args.mode == "preview"
    verify = args.mode == "verify64"
    samples = 24 if preview else (64 if verify else 256)
    threshold = 0.04 if preview else (0.02 if verify else 0.012)
    min_samples = 8 if preview else 16
    sb.configure_cycles(
        scene,
        samples=samples,
        adaptive_threshold=threshold,
        adaptive_min_samples=min_samples,
        preview=False,
        transparent=transparent,
        res=res,
        device=args.device,
    )
    scene.render.use_motion_blur = False
    scene.render.film_transparent = bool(transparent)
    scene.render.resolution_x = int(res[0])
    scene.render.resolution_y = int(res[1])
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA" if transparent else "RGB"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.compression = 15

    cy = scene.cycles
    cy.samples = samples
    cy.use_adaptive_sampling = True
    cy.adaptive_threshold = threshold
    cy.adaptive_min_samples = min_samples
    cy.use_denoising = True
    cy.denoiser = "OPENIMAGEDENOISE"
    cy.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    cy.max_bounces = 6
    cy.diffuse_bounces = 2
    cy.glossy_bounces = 4
    cy.transmission_bounces = 4
    cy.transparent_max_bounces = 8
    cy.blur_glossy = 1.0
    # Highlight protection: clamp extreme direct specular samples so AgX never
    # reaches flat white on satin titanium or polished steel edges.
    try:
        cy.sample_clamp_direct = 0.75
    except Exception:
        pass
    try:
        cy.sample_clamp_indirect = 0.9
    except Exception:
        pass
    cy.use_light_tree = True

    vl = scene.view_layers[0]
    vl.use_pass_normal = True
    vl.use_pass_diffuse_color = True

    vs = scene.view_settings
    vs.view_transform = "AgX"
    try:
        vs.look = "AgX - Medium High Contrast"
    except Exception:
        vs.look = "Medium High Contrast"
    vs.gamma = 1.0
    scene.display_settings.display_device = "sRGB"
    # Recorded for the two-step verification gate.
    scene["revd_motion_blur"] = False
    scene["revd_key_exposure_stops"] = KEY_EXPOSURE_STOPS
    return scene


def setup_world(scene, preset_name, transparent=False):
    """Camera rays see the clean backdrop; other rays reflect a neutral studio dome.

    The World node tree is:  Light Path.Is Camera Ray -> Mix Shader, with the
    reflection dome at strength 0.28 for metallic/anodized surfaces.
    """
    preset = sb.get_preset(preset_name)
    world = bpy.data.worlds.new(f"revd_{preset_name}_world")
    world.use_nodes = True
    scene.world = world
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    out.location = (640, 0)
    lp = nt.nodes.new("ShaderNodeLightPath")
    lp.location = (-360, 220)

    cam_bg = nt.nodes.new("ShaderNodeBackground")
    cam_bg.name = "clean_backdrop_camera"
    cam_bg.location = (0, 120)
    cam_bg.inputs["Color"].default_value = sb.hex_to_linear_rgba(preset["backdrop_hex"])
    cam_bg.inputs["Strength"].default_value = float(preset["world_strength"])

    dome_hex = "#aeb6c4" if preset_name == "dark_studio" else "#d9dde4"
    dome_bg = nt.nodes.new("ShaderNodeBackground")
    dome_bg.name = "neutral_studio_reflection_dome"
    dome_bg.location = (0, -120)
    dome_bg.inputs["Color"].default_value = sb.hex_to_linear_rgba(dome_hex)
    dome_bg.inputs["Strength"].default_value = REFLECTION_DOME_STRENGTH

    mix = nt.nodes.new("ShaderNodeMixShader")
    mix.name = "camera_vs_studio_reflection_dome"
    mix.location = (360, 20)
    nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
    nt.links.new(dome_bg.outputs[0], mix.inputs[1])
    nt.links.new(cam_bg.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs["Surface"])

    scene.view_settings.exposure = float(preset["exposure"])
    return world


def build_dark_studio_sweep(scene, camera_az_deg):
    """Large seamless curved cyclorama with a 1.8 m cove radius.

    No floor edge, corner or straight horizon can fall inside the camera view;
    the camera side stays open so glossy rays still pick up the World dome.
    """
    preset = sb.get_preset("dark_studio")
    back_start = 0.70
    cove_r = 1.80
    wall_h = 3.20
    front = 6.00
    half_w = 8.00
    xs = []
    x_steps = 32
    for i in range(x_steps + 1):
        xs.append(-half_w + 2.0 * half_w * i / x_steps)
    prof = []
    floor_steps = 20
    for i in range(floor_steps + 1):
        prof.append((front + (-back_start - front) * i / floor_steps, 0.0))
    cove_steps = 48
    for i in range(1, cove_steps + 1):
        t = 0.5 * math.pi * i / cove_steps
        prof.append((-back_start - cove_r * math.sin(t), cove_r - cove_r * math.cos(t)))
    wall_steps = 8
    for i in range(1, wall_steps + 1):
        prof.append((-back_start - cove_r, cove_r + wall_h * i / wall_steps))
    nx = len(xs)
    verts = []
    for u, z in prof:
        for x in xs:
            verts.append((x, u, z))
    faces = []
    for j in range(len(prof) - 1):
        for i in range(nx - 1):
            a = j * nx + i
            b = a + 1
            c = a + nx + 1
            d = a + nx
            faces.append((a, d, c, b))
    mesh = bpy.data.meshes.new("revd_dark_studio_sweep")
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    for poly in mesh.polygons:
        poly.use_smooth = True
    mat = sb._make_backdrop_material(
        "revd_dark_studio_sweep_mat",
        preset["floor_hex"],
        preset["floor_roughness"],
        preset["floor_specular"],
        camera_emission=float(preset["backdrop_camera_emission"]),
    )
    mesh.materials.append(mat)
    ob = bpy.data.objects.new("revd_dark_studio_sweep", mesh)
    scene.collection.objects.link(ob)
    ob.rotation_euler = (0.0, 0.0, -math.radians(float(camera_az_deg)))
    return ob


def make_stage(
    preset, args, res, transparent=False, shadow_catcher=False, camera_az=0.0
):
    configure_presets()
    sc = sb.new_scene()
    configure_cycles(sc, res, args, transparent=transparent)
    if preset == "light_editorial":
        # The light stage needs a higher highlight ceiling so the off-white
        # cyclorama can reach #eceef2 while object lights stay restrained.
        try:
            sc.cycles.sample_clamp_direct = 1.8
            sc.cycles.sample_clamp_indirect = 1.8
        except Exception:
            pass
    setup_world(sc, preset, transparent=transparent)
    if not transparent:
        if preset == "dark_studio":
            build_dark_studio_sweep(sc, float(camera_az))
        else:
            sb._build_directional_cyclorama(
                sc, preset, float(camera_az), f"revd_{preset}_sweep"
            )
    elif shadow_catcher:
        sb.build_cyclorama(sc, preset, transparent=True, shadow_catcher=True)
    # Remove any inherited animation (no moving geometry, no spinning screws).
    for ob in sc.objects:
        ob.animation_data_clear()
    lib = build_material_library()
    cam = sb.make_camera(sc, "StudioCam")
    return sc, cam, lib


# ---------------------------------------------------------------------------
# stealth_red procedural PBR material library
# ---------------------------------------------------------------------------


def _set_principled(bsdf, names, value):
    if isinstance(names, str):
        names = (names,)
    for name in names:
        if name in bsdf.inputs:
            bsdf.inputs[name].default_value = value
            return True
    return False


def _make_pbr(
    name,
    hex_color,
    metallic,
    roughness,
    bevel_mm,
    grain_scale=2400.0,
    rough_delta=0.035,
    bump_strength=0.045,
    bump_distance_m=0.000012,
    coat=0.03,
    sheen=0.0,
    specular=0.5,
    anisotropic=0.0,
    mapping_scale=None,
):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        bpy.data.materials.remove(mat)
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    out.location = (760, 0)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (380, 0)
    _set_principled(bsdf, "Base Color", sb.hex_to_linear_rgba(hex_color))
    _set_principled(bsdf, "Metallic", float(metallic))
    _set_principled(bsdf, "Roughness", float(roughness))
    _set_principled(bsdf, ("Specular IOR Level", "Specular"), float(specular))
    _set_principled(bsdf, ("Coat Weight", "Clearcoat"), float(coat))
    _set_principled(bsdf, ("Coat Roughness", "Clearcoat Roughness"), 0.08)
    _set_principled(bsdf, "Sheen Weight", float(sheen))
    _set_principled(bsdf, "Sheen Roughness", 0.42)
    _set_principled(bsdf, "Anisotropic", float(anisotropic))

    bevel = nt.nodes.new("ShaderNodeBevel")
    bevel.name = "micro_bevel"
    bevel.location = (-60, -260)
    bevel.inputs["Radius"].default_value = float(bevel_mm) * 0.001
    bevel_samples = 4
    try:
        bevel.samples = bevel_samples
    except Exception:
        pass

    tc = nt.nodes.new("ShaderNodeTexCoord")
    tc.location = (-760, 140)
    tex_out = tc.outputs["Object"]
    if mapping_scale is not None:
        mp = nt.nodes.new("ShaderNodeMapping")
        mp.location = (-580, 140)
        mp.inputs["Scale"].default_value = mapping_scale
        nt.links.new(tex_out, mp.inputs["Vector"])
        tex_out = mp.outputs["Vector"]

    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.location = (-360, 140)
    noise.noise_dimensions = "3D"
    noise.inputs["Scale"].default_value = float(grain_scale)
    noise.inputs["Detail"].default_value = 2.2
    noise.inputs["Roughness"].default_value = 0.55
    nt.links.new(tex_out, noise.inputs["Vector"])

    if rough_delta and rough_delta > 0.0:
        mr = nt.nodes.new("ShaderNodeMapRange")
        mr.location = (-80, 70)
        mr.clamp = True
        mr.inputs["From Min"].default_value = 0.25
        mr.inputs["From Max"].default_value = 0.75
        mr.inputs["To Min"].default_value = max(
            0.02, float(roughness) - float(rough_delta)
        )
        mr.inputs["To Max"].default_value = float(roughness) + float(rough_delta)
        nt.links.new(noise.outputs["Fac"], mr.inputs["Value"])
        nt.links.new(mr.outputs[0], bsdf.inputs["Roughness"])

    if bump_strength and bump_strength > 0.0:
        bump = nt.nodes.new("ShaderNodeBump")
        bump.location = (120, -240)
        bump.inputs["Strength"].default_value = float(bump_strength)
        bump.inputs["Distance"].default_value = float(bump_distance_m)
        nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
        nt.links.new(bevel.outputs["Normal"], bump.inputs["Normal"])
        nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    else:
        nt.links.new(bevel.outputs["Normal"], bsdf.inputs["Normal"])

    nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
    mat["revd_bevel_mm"] = float(bevel_mm)
    mat["revd_bevel_samples"] = bevel_samples
    return mat


def build_material_library():
    lib = {}
    # Dark gunmetal Type III anodized aluminum palm frame.
    lib["anodized_gunmetal_dark"] = _make_pbr(
        "anodized_gunmetal_dark",
        "#2b303a",
        0.80,
        0.36,
        0.20,
        grain_scale=2400.0,
        rough_delta=0.040,
        bump_strength=0.055,
        bump_distance_m=0.000016,
        coat=0.02,
    )
    # Satin titanium phalanges, couplers, thumb yoke and swivel lug.
    lib["titanium_satin"] = _make_pbr(
        "titanium_satin",
        "#8d95a0",
        0.92,
        0.25,
        0.22,
        grain_scale=2600.0,
        rough_delta=0.032,
        bump_strength=0.060,
        bump_distance_m=0.000014,
        coat=0.03,
    )
    # Matte obsidian anodized barrels and thumb CMC housing.
    lib["anodized_obsidian"] = _make_pbr(
        "anodized_obsidian",
        "#1c2026",
        0.72,
        0.38,
        0.20,
        grain_scale=2200.0,
        rough_delta=0.040,
        bump_strength=0.050,
        bump_distance_m=0.000016,
        coat=0.015,
    )
    # Deep anodized aerospace crimson hardware.
    lib["anodized_crimson"] = _make_pbr(
        "anodized_crimson",
        "#c82333",
        0.86,
        0.24,
        0.20,
        grain_scale=2300.0,
        rough_delta=0.028,
        bump_strength=0.045,
        bump_distance_m=0.000012,
        coat=0.04,
    )
    # Polished 17-4PH steel screws, pushrods, jam nuts and dowel pins.
    lib["steel_17_4ph_polished"] = _make_pbr(
        "steel_17_4ph_polished",
        "#dde2e8",
        1.0,
        0.11,
        0.15,
        grain_scale=3200.0,
        rough_delta=0.016,
        bump_strength=0.018,
        bump_distance_m=0.000006,
        coat=0.05,
    )
    # Charcoal silicone tactile pads.
    lib["silicone_charcoal"] = _make_pbr(
        "silicone_charcoal",
        "#1b1e24",
        0.0,
        0.78,
        0.25,
        grain_scale=1500.0,
        rough_delta=0.05,
        bump_strength=0.16,
        bump_distance_m=0.000060,
        coat=0.0,
        sheen=0.03,
        specular=0.24,
    )
    # Brushed steel dowel pins: rougher than mirror so flat ends catch fill.
    lib["brushed_steel_pins"] = _make_pbr(
        "brushed_steel_pins",
        "#d4dae2",
        0.95,
        0.24,
        0.15,
        grain_scale=2800.0,
        rough_delta=0.035,
        bump_strength=0.045,
        bump_distance_m=0.000014,
        coat=0.02,
    )
    # Brushed brass ISO 4032 M4 hex nut prop.
    lib["brass_m4"] = _make_pbr(
        "brass_m4",
        "#d4a64a",
        0.95,
        0.24,
        0.15,
        grain_scale=3000.0,
        rough_delta=0.030,
        bump_strength=0.035,
        bump_distance_m=0.000010,
        coat=0.03,
        anisotropic=0.35,
        mapping_scale=(0.12, 1.0, 1.0),
    )
    # Matte black-oxide knurled load bar prop.
    lib["bar_black_oxide"] = _make_pbr(
        "bar_black_oxide",
        "#22262d",
        0.82,
        0.34,
        0.20,
        grain_scale=1900.0,
        rough_delta=0.045,
        bump_strength=0.075,
        bump_distance_m=0.000020,
        coat=0.02,
        anisotropic=0.18,
    )
    # Brushed machined steel bar end caps and 45 deg chamfers (no mirror glare).
    lib["bar_endcap_steel"] = _make_pbr(
        "bar_endcap_steel",
        "#c9ced6",
        0.90,
        0.42,
        0.15,
        grain_scale=2400.0,
        rough_delta=0.045,
        bump_strength=0.050,
        bump_distance_m=0.000016,
        coat=0.0,
    )
    return lib


def material_key_for_body(body):
    """stealth_red dark-frame body-to-material map."""
    if body == "palm_frame":
        return "anodized_gunmetal_dark"
    if body.endswith("_pad"):
        return "silicone_charcoal"
    if body.endswith("pins"):
        return "brushed_steel_pins"
    if body in ("thumb_cmc_yoke", "thumb_swivel_lug"):
        return "titanium_satin"
    if body == "thumb_cmc_housing":
        return "anodized_obsidian"
    if body == "thumb_pron_collar":
        return "anodized_crimson"
    if body == "thumb_link1":
        return "titanium_satin"
    if body.startswith("actuator_"):
        if body.endswith("_housing"):
            return "anodized_obsidian"
        if body.endswith("_jam_nut"):
            return "steel_17_4ph_polished"
        if body.endswith(("_collar", "_nut", "_clevis")):
            return "anodized_crimson"
        if body.endswith(("_screw", "_slider_rod")):
            return "steel_17_4ph_polished"
    if body.endswith(("_link1", "_link2")):
        return "titanium_satin"
    if any(tag in body for tag in ("_proximal", "_middle", "_distal")):
        return "titanium_satin"
    return "titanium_satin"


# ---------------------------------------------------------------------------
# Geometry loading
# ---------------------------------------------------------------------------


def load_state(scene, lib, state, only=None, prefix="", split_pins=False):
    path = GEO_FILES[state]
    if not path.exists():
        raise FileNotFoundError(
            f"{path} missing; run python3 scripts/export_revD_render_meshes.py"
        )
    data = sb.read_glb_meshes(path)
    keep = set(only) if only is not None else None
    objs = []
    for body, md in data.items():
        if keep is not None and body not in keep:
            continue
        mat_key = material_key_for_body(body)
        mat = lib[mat_key]
        V = md["verts_mm"] * 0.001
        T = md["tris"]
        if split_pins and body in PIN_GROUP_BODIES:
            comps = sb.welded_components(V, T, tol=1e-5)
            comp_centers = []
            for c in comps:
                pts = np.unique(np.round(V[c.reshape(-1)], 7), axis=0)
                comp_centers.append(pts.mean(axis=0))
            order = sorted(
                range(len(comps)),
                key=lambda i: (
                    round(float(comp_centers[i][0]), 4),
                    round(float(comp_centers[i][1]), 4),
                    round(float(comp_centers[i][2]), 4),
                ),
            )
            for j, idx in enumerate(order):
                faces = comps[idx]
                vid = np.unique(faces.reshape(-1))
                remap = -np.ones(len(V), dtype=np.int64)
                remap[vid] = np.arange(len(vid))
                subV = V[vid]
                subT = remap[faces]
                name = f"{prefix}{body}__pin{j:02d}"
                ob = sb.make_mesh_object(scene, name, subV, subT, mat)
                ob["revd_body"] = body
                ob["revd_kind"] = "pin"
                ob["revd_pin_index"] = j
                ob["revd_material_key"] = mat_key
                ob["revd_centroid_m"] = [float(v) for v in comp_centers[idx]]
                objs.append(ob)
        else:
            name = f"{prefix}{body}"
            ob = sb.make_mesh_object(scene, name, V, T, mat)
            ob["revd_body"] = body
            ob["revd_kind"] = "body"
            ob["revd_material_key"] = mat_key
            objs.append(ob)
    return objs


def obj_center(ob):
    mn, mx = sb.world_bbox([ob])
    return (mn + mx) * 0.5


def objects_bbox_center(objs):
    mn, mx = sb.world_bbox(objs)
    return (mn + mx) * 0.5


def normalize_objects(objs):
    mn, mx = sb.world_bbox(objs)
    shift = Vector((-(mn.x + mx.x) * 0.5, -(mn.y + mx.y) * 0.5, -mn.z))
    for ob in objs:
        ob.location = ob.location + shift
    return shift


# ---------------------------------------------------------------------------
# Prop analysis and procedural prop builders
# ---------------------------------------------------------------------------


_GLB_MM_CACHE = {}


def _load_glb_mm(state):
    if state not in _GLB_MM_CACHE:
        data = sb.read_glb_meshes(GEO_FILES[state])
        _GLB_MM_CACHE[state] = {b: md["verts_mm"] for b, md in data.items()}
    return _GLB_MM_CACHE[state]


def analyze_nut_placement():
    """Solve the sideways M4 nut placement from the exported pose2 pad planes."""
    meshes = _load_glb_mm("pose2")
    return grips.solve_m4_nut_placement(
        meshes,
        camera_az_deg=grips.NUT_MACRO_AZ_DEG,
        camera_el_deg=grips.NUT_MACRO_EL_DEG,
        proud_z_mm=grips.NUT_PROUD_Z_MM,
    )


def analyze_pinch_geometry():
    """Compatibility helper: plane metrics from the exported pose2 GLB."""
    return grips.solve_pad_planes(_load_glb_mm("pose2"))


def analyze_bar_clearance(length_mm=BAR_LENGTH_SOLO_MM):
    """Vertex clearance of every body to the Ø28 mm bar cylinder."""
    return grips.solve_bar_clearances(
        _load_glb_mm("bar_grip"),
        center_mm=grips.BAR_AXIS_CENTER_MM,
        radius_mm=BAR_RADIUS_MM,
        length_mm=length_mm,
    )


def _make_prop_object(scene, name, verts, faces, material, smooth=True, sharp_angle_deg=None):
    """Create a mesh object that may contain n-gons (from_pydata, not tris)."""
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    me.validate(verbose=False)
    me.update()
    if material is not None:
        me.materials.append(material)
    for poly in me.polygons:
        poly.use_smooth = bool(smooth)
    if sharp_angle_deg is not None and hasattr(me, "set_sharp_from_angle"):
        try:
            me.set_sharp_from_angle(angle=math.radians(float(sharp_angle_deg)))
        except Exception:
            pass
    me.update()
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    return ob


def _apply_boolean_difference(obj, cutter):
    mod = obj.modifiers.new("BooleanCut", "BOOLEAN")
    mod.operation = "DIFFERENCE"
    mod.solver = "EXACT"
    mod.object = cutter
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.modifier_apply(modifier=mod.name)
    obj.select_set(False)


def _recalc_normals(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()


def _hex_ring(r, z, n=6, phase_deg=0.0):
    return [
        (r * math.cos(math.radians(phase_deg + 360.0 * k / n)), r * math.sin(math.radians(phase_deg + 360.0 * k / n)), z)
        for k in range(n)
    ]


def _build_m4_nut_body(scene, af_mesh_mm, mat):
    """Canonical ISO 4032 M4 nut: axis local Z, wrench flats normal to local Y."""
    t = NUT_NOMINAL_THICKNESS_MM * 0.001
    af = af_mesh_mm * 0.001
    r_corner = (0.5 * af) / math.cos(math.radians(30.0))
    c_axial = 0.42e-3
    radial_drop = c_axial * math.tan(math.radians(NUT_CROWN_CHAMFER_ANGLE_DEG))
    r_end = r_corner - radial_drop
    z_levels = [
        (-0.5 * t, r_end),
        (-0.5 * t + c_axial, r_corner),
        (0.5 * t - c_axial, r_corner),
        (0.5 * t, r_end),
    ]
    rings = [_hex_ring(r, z, n=6, phase_deg=0.0) for z, r in z_levels]
    verts = [v for ring in rings for v in ring]
    faces = []
    faces.append(tuple(range(5, -1, -1)))  # -Z end
    for j in range(3):
        a0 = j * 6
        a1 = (j + 1) * 6
        for k in range(6):
            k2 = (k + 1) % 6
            faces.append((a0 + k, a0 + k2, a1 + k2, a1 + k))
    faces.append(tuple(18 + k for k in range(6)))  # +Z end
    ob = _make_prop_object(scene, "prop_iso4032_m4_hex_nut", verts, faces, mat, smooth=False)
    _recalc_normals(ob)
    # Small edge break on the hex flats so crisp wrench faces do not dig into
    # the curved silicone pad crown.
    bev = ob.modifiers.new("EdgeBreak", "BEVEL")
    bev.width = 0.00020
    bev.segments = 3
    bev.limit_method = "ANGLE"
    bev.angle_limit = math.radians(30.0)
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.modifier_apply(modifier=bev.name)
    ob.select_set(False)

    # Open Ø3.30 mm central bore along local Z.
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=64,
        radius=0.5 * NUT_BORE_MAJOR_MM * 0.001,
        depth=0.010,
        location=(0.0, 0.0, 0.0),
    )
    cutter = bpy.context.active_object
    cutter.name = "prop_m4_bore_cutter"
    _apply_boolean_difference(ob, cutter)
    bpy.data.objects.remove(cutter, do_unlink=True)

    # Helical M4 x 0.7 internal thread ridges inside the Ø3.30 mm bore.
    pitch = NUT_PITCH_MM * 0.001
    margin = 0.22e-3
    usable = max(0.0, t - 2.0 * margin)
    turns = max(1.0, usable / pitch)
    steps_per_turn = 32
    nsteps = int(round(turns * steps_per_turn))
    r_wall = 0.5 * NUT_BORE_MAJOR_MM * 0.001 - 0.008e-3
    r_tip = r_wall - 0.245e-3
    prof = [
        (r_wall, -0.30e-3),
        (r_tip, -0.055e-3),
        (r_tip, 0.055e-3),
        (r_wall, 0.28e-3),
    ]
    hverts = []
    z0 = -0.5 * t + margin
    for i in range(nsteps + 1):
        th = 2.0 * math.pi * turns * i / nsteps
        zc = z0 + pitch * turns * i / nsteps
        c, sn = math.cos(th), math.sin(th)
        for rr, dz in prof:
            hverts.append((rr * c, rr * sn, zc + dz))
    hfaces = []
    npf = len(prof)
    for i in range(nsteps):
        a0 = i * npf
        a1 = (i + 1) * npf
        for j in range(npf):
            j2 = (j + 1) % npf
            hfaces.append((a0 + j, a0 + j2, a1 + j2, a1 + j))
    hfaces.append(tuple(range(npf - 1, -1, -1)))
    last = nsteps * npf
    hfaces.append(tuple(last + j for j in range(npf)))
    rib = _make_prop_object(
        scene, "prop_iso4032_m4_threads", hverts, hfaces, mat, smooth=True
    )
    _recalc_normals(rib)
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    rib.select_set(True)
    bpy.ops.object.join()
    ob.select_set(False)
    ob.name = "prop_iso4032_m4_hex_nut"
    for poly in ob.data.polygons:
        poly.use_smooth = True
    if hasattr(ob.data, "set_sharp_from_angle"):
        try:
            ob.data.set_sharp_from_angle(angle=math.radians(24.0))
        except Exception:
            pass
    ob.data.update()
    return ob


def build_m4_nut(scene, lib, placement=None):
    """Build the sideways ISO 4032 M4 brass nut and place it between the pads."""
    if placement is None:
        placement = analyze_nut_placement()
    af_mesh_mm = float(placement["across_flats_mesh_mm"])
    mat = lib["brass_m4"]
    nut = _build_m4_nut_body(scene, af_mesh_mm, mat)
    B = np.asarray(placement["basis_columns_local_x_y_z"], dtype=np.float64)
    center_m = np.asarray(placement["nut_center_mm"], dtype=np.float64) * 0.001
    M = Matrix.Identity(4)
    for r in range(3):
        for c in range(3):
            M[r][c] = float(B[r, c])
        M[r][3] = float(center_m[r])
    nut.matrix_world = M
    nut["revd_prop"] = "iso4032_m4_hex_nut"
    nut["nominal_af_mm"] = NUT_ACROSS_FLATS_MM
    nut["mesh_af_mm"] = af_mesh_mm
    nut["thickness_mm"] = NUT_NOMINAL_THICKNESS_MM
    nut["bore_mm"] = NUT_BORE_MAJOR_MM
    nut["thread_pitch_mm"] = NUT_PITCH_MM
    nut["axial_clearance_total_mm"] = float(placement["axial_clearance_total_mm"])
    return [nut]


def build_bore_backlight_card(scene, placement):
    """Tiny studio bounce card hidden behind the M4 nut, visible through its bore."""
    az = math.radians(float(placement["camera_az_deg"]))
    el = math.radians(float(placement["camera_el_deg"]))
    cam_dir = np.array(
        [
            math.sin(az) * math.cos(el),
            math.cos(az) * math.cos(el),
            math.sin(el),
        ],
        dtype=np.float64,
    )
    center = np.asarray(placement["nut_center_mm"], dtype=np.float64) * 0.001
    pos = center - cam_dir * 0.025
    radius = 0.0021
    nseg = 48
    # Build a unit disk in local XY, then orient local +Z toward the camera.
    ez = cam_dir / np.linalg.norm(cam_dir)
    ex = np.cross(np.array([0.0, 0.0, 1.0]), ez)
    ex = ex / np.linalg.norm(ex)
    ey = np.cross(ez, ex)
    verts = []
    for i in range(nseg):
        a = 2.0 * math.pi * i / nseg
        v = ex * (radius * math.cos(a)) + ey * (radius * math.sin(a))
        verts.append((float(pos[0] + v[0]), float(pos[1] + v[1]), float(pos[2] + v[2])))
    faces = [tuple(range(nseg))]
    mat = bpy.data.materials.get("revd_bore_backlight_card_mat")
    if mat is None:
        mat = bpy.data.materials.new("revd_bore_backlight_card_mat")
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = (0.72, 0.68, 0.60, 1.0)
        em.inputs["Strength"].default_value = 1.6
        nt.links.new(em.outputs[0], out.inputs["Surface"])
    ob = _make_prop_object(scene, "studio_bore_backlight_card", verts, faces, mat, smooth=False)
    ob.visible_shadow = False
    ob.visible_diffuse = False
    ob.visible_glossy = False
    return ob


def _bar_radius_m(x_mm, theta):
    radius_mm = BAR_RADIUS_MM
    half_grip = 0.5 * BAR_GRIP_ZONE_MM
    ax = abs(x_mm)
    if ax >= half_grip:
        return radius_mm * 0.001
    taper = min(1.0, (half_grip - ax) / 1.5)
    taper = taper * taper * (3.0 - 2.0 * taper)
    arc = theta * radius_mm
    k = 2.0 * math.pi / BAR_KNURL_PITCH_MM
    a = k * (arc + x_mm)
    b = k * (arc - x_mm)
    h = 0.5 + 0.25 * math.cos(a) + 0.25 * math.cos(b)
    h = 1.0 - (1.0 - h) * taper
    r = radius_mm - BAR_KNURL_DEPTH_MM * (1.0 - h)
    return r * 0.001


def _build_knurled_bar_body(scene, mat, length_mm, nseg=256):
    half_body = 0.5 * length_mm - BAR_CHAMFER_MM
    half_grip = 0.5 * BAR_GRIP_ZONE_MM
    xs = []
    for i in range(9):
        xs.append(-half_body + (half_body - half_grip) * i / 8.0)
    step = 0.35
    n_grip = int(round((2.0 * half_grip) / step))
    for i in range(1, n_grip):
        xs.append(-half_grip + (2.0 * half_grip) * i / n_grip)
    for i in range(9):
        xs.append(half_grip + (half_body - half_grip) * i / 8.0)
    verts = []
    for x_mm in xs:
        for s_ in range(nseg):
            theta = 2.0 * math.pi * s_ / nseg
            r = _bar_radius_m(x_mm, theta)
            verts.append((x_mm * 0.001, r * math.cos(theta), r * math.sin(theta)))
    faces = []
    for i in range(len(xs) - 1):
        a0 = i * nseg
        a1 = (i + 1) * nseg
        for s_ in range(nseg):
            s2 = (s_ + 1) % nseg
            faces.append((a0 + s_, a1 + s_, a1 + s2, a0 + s2))
    faces.append(tuple(range(nseg - 1, -1, -1)))
    last = (len(xs) - 1) * nseg
    faces.append(tuple(last + s_ for s_ in range(nseg)))
    ob = _make_prop_object(scene, "prop_knurled_bar_body", verts, faces, mat, smooth=True)
    _recalc_normals(ob)
    for p in ob.data.polygons:
        p.use_smooth = True
    ob["revd_prop"] = "diamond_knurled_load_bar_body"
    return ob


def _build_bar_chamfer(scene, mat, sign, length_mm, nseg=128):
    r_end = BAR_RADIUS_MM * 0.001
    half_body = (0.5 * length_mm - BAR_CHAMFER_MM) * 0.001
    half_total = 0.5 * length_mm * 0.001
    r_inner = (BAR_RADIUS_MM - BAR_CHAMFER_MM) * 0.001
    x0 = sign * half_body
    x1 = sign * half_total
    verts = []
    for s_ in range(nseg):
        a = 2.0 * math.pi * s_ / nseg
        c, sn = math.cos(a), math.sin(a)
        verts.append((x0, r_end * c, r_end * sn))
        verts.append((x1, r_inner * c, r_inner * sn))
    faces = []
    for s_ in range(nseg):
        s2 = (s_ + 1) % nseg
        faces.append((2 * s_, 2 * s2, 2 * s2 + 1, 2 * s_ + 1))
    if sign > 0:
        faces.append(tuple(2 * s_ + 1 for s_ in range(nseg - 1, -1, -1)))
        faces.append(tuple(2 * s_ for s_ in range(nseg)))
    else:
        faces.append(tuple(2 * s_ + 1 for s_ in range(nseg)))
        faces.append(tuple(2 * s_ for s_ in range(nseg - 1, -1, -1)))
    name = "prop_knurled_bar_chamfer_pos" if sign > 0 else "prop_knurled_bar_chamfer_neg"
    ob = _make_prop_object(scene, name, verts, faces, mat, smooth=True)
    _recalc_normals(ob)
    for p in ob.data.polygons:
        p.use_smooth = True
    ob["revd_prop"] = "diamond_knurled_load_bar_endcap"
    return ob


def build_knurled_bar(scene, lib, length_mm=BAR_LENGTH_SOLO_MM, center_m=None, x_shift_mm=0.0):
    """Build the Ø28.0 mm diamond-knurled steel bar (210 solo, 175 lineup)."""
    if center_m is None:
        center_m = Vector(
            (
                (BAR_AXIS_X_MM + x_shift_mm) * 0.001,
                BAR_AXIS_Y_MM * 0.001,
                BAR_AXIS_Z_MM * 0.001,
            )
        )
    body = _build_knurled_bar_body(scene, lib["bar_black_oxide"], length_mm)
    cap_pos = _build_bar_chamfer(scene, lib["bar_endcap_steel"], +1, length_mm)
    cap_neg = _build_bar_chamfer(scene, lib["bar_endcap_steel"], -1, length_mm)
    for ob in (body, cap_pos, cap_neg):
        ob.location = Vector(center_m) + ob.location
    return [body, cap_pos, cap_neg]


# ---------------------------------------------------------------------------
# Auto-framing and rendering helpers
# ---------------------------------------------------------------------------


def measure_projected_fill(scene, cam, objs, res):
    bpy.context.view_layer.update()
    pts = []
    for ob in objs:
        if ob is None or ob.type != "MESH":
            continue
        mw = ob.matrix_world
        for c in ob.bound_box:
            pts.append(world_to_camera_view(scene, cam, mw @ Vector(c)))
    if not pts:
        return {"width": 0.0, "height": 0.0}
    xs = [p.x for p in pts]
    ys = [p.y for p in pts]
    return {
        "width": round(max(xs) - min(xs), 4),
        "height": round(max(ys) - min(ys), 4),
        "x_min": round(min(xs), 4),
        "x_max": round(max(xs), 4),
        "y_min": round(min(ys), 4),
        "y_max": round(max(ys), 4),
        "resolution": [int(res[0]), int(res[1])],
    }


def render_asset(
    scene,
    cam,
    preset,
    frame_objs,
    framing,
    res,
    out_png,
    transparent,
    args,
    macro=False,
):
    info = sb.auto_frame_camera(
        scene,
        cam,
        frame_objs,
        az_deg=framing["az"],
        el_deg=framing["el"],
        lens=framing.get("lens", 50.0),
        res=res,
        fill_height=framing.get("fill_height", 0.78),
        fill_width=framing.get("fill_width", 0.88),
        dof_fstop=framing.get("dof_fstop"),
        dof_focus_objs=framing.get("dof_focus_objs"),
        dof_focus_point=framing.get("dof_focus_point"),
        roll_deg=framing.get("roll", 0.0),
    )
    target = Vector(info["target_m"])
    radius = framing.get("rig_radius")
    if radius is None:
        mn, mx = sb.world_bbox(frame_objs)
        radius = 0.5 * max((mx - mn).x, (mx - mn).y, (mx - mn).z)
    sb.setup_light_rig(
        scene,
        preset,
        cam,
        target,
        float(radius),
        macro=bool(macro),
    )
    light_factor = float(framing.get("light_factor", 1.0))
    weights = framing.get("light_weights", {})
    if abs(light_factor - 1.0) > 1e-6 or weights:
        for ob in scene.objects:
            if ob.type != "LIGHT" or not ob.name.startswith("studio_"):
                continue
            w = 1.0
            if "catchlight" in ob.name:
                w = float(weights.get("catchlight", 1.0))
            elif "rim" in ob.name:
                w = float(weights.get("rim", 1.0))
            elif "fill" in ob.name:
                w = float(weights.get("fill", 1.0))
            elif "top" in ob.name:
                w = float(weights.get("top", 1.0))
            elif "key" in ob.name:
                w = float(weights.get("key", 1.0))
            ob.data.energy *= light_factor * w
    if os.environ.get("REVD_DEBUG_LIGHTS"):
        print("[lights]", preset, light_factor, weights, [(ob.name, round(ob.data.energy, 3)) for ob in scene.objects if ob.type == "LIGHT"])
    info["fill_measured"] = measure_projected_fill(scene, cam, frame_objs, res)
    info["light_factor"] = light_factor
    info["motion_blur"] = False
    info["lead_screws_stationary"] = True
    files = sb.render_still(
        scene,
        out_png,
        res=res,
        webp=render_webp_enabled(args),
        webp_quality=90,
        transparent=transparent,
    )
    return info, files


def register_output(rec, key, out_png, res, info, files, transparent, args):
    webp_rel = None
    for f in files:
        if str(f).endswith(".webp"):
            webp_rel = rel_to_out(f)
    rec.setdefault("outputs", {})[key] = {
        "png": rel_to_out(out_png),
        "webp": webp_rel,
        "resolution": [int(res[0]), int(res[1])],
        "transparent": bool(transparent),
        "samples": 24
        if args.mode == "preview"
        else (64 if args.mode == "verify64" else 256),
        "camera": info,
    }


def _mode_outputs(args, all_outputs):
    """In verify64 mode render the gate stills (02a is its 1x1 variant)."""
    if args.mode != "verify64":
        return all_outputs
    for o in all_outputs:
        if o.get("key") == "1x1":
            return [o]
    return all_outputs[:1]


def render_simple_shot(
    args,
    rec,
    preset,
    state,
    framing,
    outputs,
    load_only=None,
    frame_body_filter=None,
    prop_builder=None,
    normalize=False,
    macro=False,
):
    root = out_root(args)
    load_only_set = set(load_only) if load_only is not None else None
    for o in _mode_outputs(args, outputs):
        res = scaled_res(o["res"], args)
        sc, cam, lib = make_stage(
            preset,
            args,
            res,
            transparent=o["transparent"],
            shadow_catcher=o.get("shadow_catcher", False),
            camera_az=framing["az"],
        )
        objs = load_state(sc, lib, state, only=load_only_set)
        extra = prop_builder(sc, lib) if prop_builder is not None else []
        all_objs = objs + extra
        if normalize:
            normalize_objects(all_objs)
        if frame_body_filter is not None:
            keep = set(frame_body_filter)
            frame_objs = [ob for ob in objs if ob.get("revd_body") in keep] + extra
        else:
            frame_objs = all_objs
        f = dict(framing)
        f.update(o.get("framing", {}))
        out_png = root / o["rel"]
        info, files = render_asset(
            sc,
            cam,
            preset,
            frame_objs,
            f,
            res,
            out_png,
            o["transparent"],
            args,
            macro=macro,
        )
        register_output(
            rec, o["key"], out_png, res, info, files, o["transparent"], args
        )
        print(
            f"[{rec['shot']}] {o['rel']} {res[0]}x{res[1]} "
            f"fill={info['fill_measured']['width']:.3f}x{info['fill_measured']['height']:.3f}"
        )


# ---------------------------------------------------------------------------
# Individual shots
# ---------------------------------------------------------------------------


def shot_01(args, rec):
    framing = dict(az=-18.0, el=-6.0, lens=50.0, fill_height=0.78, fill_width=0.88, light_factor=0.80)
    outs = [
        dict(
            key="4x3", res=RES["4x3"], rel="01_hero_palmar_wave.png", transparent=False
        ),
        dict(
            key="1x1",
            res=RES["1x1"],
            rel="01_hero_palmar_wave_1x1.png",
            transparent=False,
        ),
        dict(
            key="transparent_4x3",
            res=RES["4x3"],
            rel="transparent/01_hero_palmar_wave_transparent.png",
            transparent=True,
            shadow_catcher=True,
            framing=dict(light_factor=0.70),
        ),
    ]
    render_simple_shot(args, rec, "dark_studio", "midwave", framing, outs, macro=True)


def shot_02a(args, rec):
    framing = dict(
        az=-49.0,
        el=8.0,
        lens=50.0,
        fill_height=0.78,
        fill_width=0.90,
        light_factor=0.86,
    )
    outs = [
        dict(
            key="4x3",
            res=RES["4x3"],
            rel="02a_hero_bar_power_grip.png",
            transparent=False,
        ),
        dict(
            key="1x1",
            res=RES["1x1"],
            rel="02a_hero_bar_power_grip_1x1.png",
            transparent=False,
        ),
    ]
    render_simple_shot(
        args,
        rec,
        "dark_studio",
        "bar_grip",
        framing,
        outs,
        prop_builder=lambda sc, lib: build_knurled_bar(sc, lib, length_mm=BAR_LENGTH_SOLO_MM),
        macro=True,
    )


def shot_02b(args, rec):
    framing = dict(az=-32.0, el=8.0, lens=50.0, fill_height=0.78, fill_width=0.88, light_factor=0.70, light_weights={"fill": 1.25})
    outs = [
        dict(
            key="4x3",
            res=RES["4x3"],
            rel="02b_hero_fist_inward_wrap.png",
            transparent=False,
        ),
        dict(
            key="1x1",
            res=RES["1x1"],
            rel="02b_hero_fist_inward_wrap_1x1.png",
            transparent=False,
        ),
    ]
    render_simple_shot(args, rec, "dark_studio", "pose3", framing, outs, macro=True)


def shot_03(args, rec):
    framing = dict(az=205.0, el=15.0, lens=50.0, fill_height=0.78, fill_width=0.88, light_factor=0.80)
    outs = [
        dict(
            key="4x3",
            res=RES["4x3"],
            rel="03_dorsal_bridge_open.png",
            transparent=False,
        )
    ]
    render_simple_shot(args, rec, "dark_studio", "pose1", framing, outs, macro=True)


def _picker_actuators(objs):
    return [o for o in objs if o.get("revd_body") in ACT_BODIES]


def shot_04(args, rec):
    framing = dict(
        az=-10.0,
        el=-2.0,
        lens=85.0,
        fill_height=0.78,
        fill_width=0.88,
        light_factor=0.60,
    )
    outs = [
        dict(
            key="4x3",
            res=RES["4x3"],
            rel="04_macro_slotted_actuators.png",
            transparent=False,
        )
    ]
    render_simple_shot(
        args,
        rec,
        "dark_studio",
        "midwave",
        framing,
        outs,
        frame_body_filter=ACT_BODIES,
        macro=True,
    )


def shot_05(args, rec):
    placement = analyze_nut_placement()
    framing = dict(
        az=grips.NUT_MACRO_AZ_DEG,
        el=grips.NUT_MACRO_EL_DEG,
        lens=85.0,
        fill_height=0.78,
        fill_width=0.88,
        light_factor=0.040,
        light_weights={"rim": 1.05, "fill": 3.5, "catchlight": 1.8, "top": 0.8},
    )
    outs = [
        dict(
            key="4x3",
            res=RES["4x3"],
            rel="05_macro_pinch_nut.png",
            transparent=False,
        )
    ]
    render_simple_shot(
        args,
        rec,
        "dark_studio",
        "pose2",
        framing,
        outs,
        frame_body_filter=PINCH_MACRO_FRAME_BODIES,
        prop_builder=lambda sc, lib: build_m4_nut(sc, lib, placement=placement)
        + [build_bore_backlight_card(sc, placement)],
        macro=True,
    )


def shot_06(args, rec):
    framing = dict(
        az=-55.0,
        el=8.0,
        lens=85.0,
        fill_height=0.78,
        fill_width=0.88,
        light_factor=0.66,
    )
    outs = [
        dict(
            key="4x3",
            res=RES["4x3"],
            rel="06_macro_thumb_3dof_stack.png",
            transparent=False,
        )
    ]
    render_simple_shot(
        args,
        rec,
        "dark_studio",
        "pose1",
        framing,
        outs,
        frame_body_filter=THUMB_STACK_FRAME_BODIES,
        macro=True,
    )


def _projected_extent(objs, right):
    bpy.context.view_layer.update()
    vals = []
    for ob in objs:
        mw = ob.matrix_world
        for c in ob.bound_box:
            vals.append((mw @ Vector(c)).dot(right))
    return min(vals), max(vals)


def shot_07(args, rec):
    framing = dict(
        az=8.0,
        el=10.0,
        lens=40.0,
        fill_height=0.78,
        fill_width=0.96,
        light_factor=0.86,
    )
    outs = [
        dict(
            key="16x9",
            res=RES["16x9"],
            rel="07_four_pose_lineup.png",
            transparent=False,
        )
    ]
    root = out_root(args)
    for o in _mode_outputs(args, outs):
        res = scaled_res(o["res"], args)
        sc, cam, lib = make_stage(
            "dark_studio", args, res, transparent=False, camera_az=framing["az"]
        )
        specifications = [
            ("pose1", None),
            ("pose2", "nut"),
            ("bar_grip", "bar"),
            ("pose4", None),
        ]
        nut_placement = analyze_nut_placement()
        groups = []
        all_objs = []
        for i, (state, prop) in enumerate(specifications):
            objs_i = load_state(sc, lib, state, prefix=f"lineup_{i + 1}_")
            extras = []
            if prop == "nut":
                extras = build_m4_nut(sc, lib, placement=nut_placement)
                # Turn Pose 2 about the vertical axis toward the camera so the
                # sideways M4 bore faces the lineup lens.
                pivot = Vector((-0.005, 0.0, 0.0))
                Mrot = (
                    Matrix.Translation(pivot)
                    @ Matrix.Rotation(math.radians(-60.0), 4, "Z")
                    @ Matrix.Translation(-pivot)
                )
                for ob in objs_i + extras:
                    ob.matrix_world = Mrot @ ob.matrix_world
                bpy.context.view_layer.update()
            elif prop == "bar":
                extras = build_knurled_bar(sc, lib, length_mm=BAR_LENGTH_LINEUP_MM)
            group = objs_i + extras
            groups.append(group)
            all_objs += group
        dirv = sb.direction_from_angles(framing["az"], framing["el"]).normalized()
        quat = (-dirv).to_track_quat("-Z", "Y")
        right = quat @ Vector((1.0, 0.0, 0.0))
        extents = [_projected_extent(g, right) for g in groups]
        widths = [e[1] - e[0] for e in extents]
        gap = 0.020
        total = sum(widths) + gap * (len(widths) - 1)
        cur = -0.5 * total
        for i, (group, ext, w) in enumerate(zip(groups, extents, widths)):
            desired_center = cur + 0.5 * w
            cur += w + gap
            cur_center = 0.5 * (ext[0] + ext[1])
            shift = right * (desired_center - cur_center)
            for ob in group:
                ob.location = ob.location + shift
        mn, mx = sb.world_bbox(all_objs)
        dz = -mn.z
        for ob in all_objs:
            ob.location.z += dz
        out_png = root / o["rel"]
        info, files = render_asset(
            sc,
            cam,
            "dark_studio",
            all_objs,
            framing,
            res,
            out_png,
            False,
            args,
            macro=True,
        )
        register_output(rec, o["key"], out_png, res, info, files, False, args)
        print(
            f"[{rec['shot']}] {o['rel']} {res[0]}x{res[1]} "
            f"fill={info['fill_measured']['width']:.3f}x{info['fill_measured']['height']:.3f}"
        )


def build_exploded_scene(sc, lib):
    """Assemble the staged exploded pose1 scene; returns all objects."""
    objs = load_state(sc, lib, "pose1", split_pins=True)
    body_objs = {}
    pin_objs = []
    for ob in objs:
        if ob.get("revd_kind") == "pin":
            pin_objs.append(ob)
        else:
            body_objs[ob["revd_body"]] = ob
    ctr = {name: obj_center(ob) for name, ob in body_objs.items()}
    body_shift = {}

    def move_body(body, vec):
        v = Vector(vec)
        body_objs[body].location = body_objs[body].location + v
        body_shift[body] = body_shift.get(body, Vector((0, 0, 0))) + v

    # ---- 4 finger assemblies stepped upward (+Z) with fanned phalanges,
    # detached coupler bars, lifted pads and extracted pins.
    finger_fan = {"index": -0.155, "middle": -0.052, "ring": 0.052, "pinky": 0.155}
    for f in FINGERS:
        c_prox = ctr[f"{f}_proximal"]
        c_dist = ctr[f"{f}_distal"]
        U = c_dist - c_prox
        U = U.normalized() if U.length > 1e-6 else Vector((0, 0, 1))
        fx = Vector((finger_fan[f], 0.0, 0.0))
        move_body(f"{f}_proximal", fx + U * 0.010)
        move_body(f"{f}_middle", fx + U * 0.026)
        move_body(f"{f}_distal", fx + U * 0.044)
        move_body(f"{f}_pad", fx + U * 0.064 + Vector((0.0, 0.010, 0.0)))
        for tag in ("link1", "link2"):
            side = 1.0 if ctr[f"{f}_{tag}"].x >= c_prox.x else -1.0
            move_body(
                f"{f}_{tag}",
                fx + U * 0.020 + Vector((side * 0.032, 0.016, 0.0)),
            )

    # ---- 3-DOF thumb stack pulled radially (-X, +Y), compact.
    D = Vector((-0.70, 0.70, 0.14)).normalized()
    side_t = Vector((-0.60, -0.74, 0.30)).normalized()
    thumb_offsets = {
        "thumb_cmc_housing": D * 0.010,
        "thumb_swivel_lug": D * 0.028,
        "thumb_cmc_yoke": D * 0.044,
        "thumb_pron_collar": D * 0.060,
        "thumb_link1": D * 0.076 + side_t * 0.026,
        "thumb_proximal": D * 0.084,
        "thumb_distal": D * 0.108,
        "thumb_pad": D * 0.126 + Vector((0.0, 0.010, 0.0)),
    }
    for body, vec in thumb_offsets.items():
        move_body(body, vec)

    # ---- 4 slotted actuators pulled forward (+Y), aligned with their palm
    # bays (no far-left/right fan), staggered slightly in Z. Physical order
    # bottom to top: housing, screw, nut/key, gland collar, pushrod, jam nut,
    # clevis.
    F = Vector((0.0, 0.110, -0.005))
    act_axis = {}
    z_stagger = {1: -0.018, 2: -0.006, 3: 0.006, 4: 0.018}
    stage = {
        "housing": 0.000,
        "screw": 0.036,
        "nut": 0.046,
        "collar": 0.054,
        "slider_rod": 0.064,
        "jam_nut": 0.075,
        "clevis": 0.083,
    }
    for k in (1, 2, 3, 4):
        h = f"actuator_{k}_housing"
        cl = f"actuator_{k}_clevis"
        u = (ctr[cl] - ctr[h]).normalized()
        act_axis[k] = u
        fx = Vector((0.0, 0.0, z_stagger[k]))
        for part in ACTUATOR_PARTS:
            body = f"actuator_{k}_{part}"
            move_body(body, F + fx + u * stage[part])

    # ---- pins: split into individual dowels and pulled out from their joint.
    for ob in pin_objs:
        group = ob["revd_body"]
        c = Vector(ob["revd_centroid_m"])
        if group == "actuator_pins":
            k = min(
                (1, 2, 3, 4),
                key=lambda kk: abs(ctr[f"actuator_{kk}_housing"].x - c.x),
            )
            fx = Vector((0.0, 0.0, z_stagger[k]))
            side = -1.0 if c.x < 0.0 else 1.0
            shift = (
                F + fx + act_axis[k] * (-0.010) + Vector((side * 0.024, -0.016, 0.0))
            )
        elif group == "thumb_pins":
            candidates = list(thumb_offsets.keys())
            nearest = min(candidates, key=lambda b: (ctr[b] - c).length)
            shift = body_shift[nearest] + D * 0.010 + Vector((0.0, 0.008, 0.008))
        else:
            f = group.replace("_pins", "")
            candidates = [f"{f}_{p}" for p in (*FINGER_PARTS,)]
            nearest = min(candidates, key=lambda b: (ctr[b] - c).length)
            side = -1.0 if c.x < 0.0 else 1.0
            shift = body_shift[nearest] + Vector((side * 0.032, 0.018, 0.0))
        ob.location = ob.location + shift

    all_objs = list(body_objs.values()) + pin_objs
    mn, mx = sb.world_bbox(all_objs)
    dz = -mn.z
    for ob in all_objs:
        ob.location.z += dz
    return all_objs


def shot_08(args, rec):
    framing = dict(az=-24.0, el=20.0, lens=40.0, fill_height=0.78, fill_width=0.92)
    variants = [
        dict(
            key="light_16x9",
            preset="light_editorial",
            rel="08_exploded_full_light.png",
            transparent=False,
            shadow_catcher=False,
        ),
        dict(
            key="light_transparent_16x9",
            preset="light_editorial",
            rel="transparent/08_exploded_full_light_transparent.png",
            transparent=True,
            shadow_catcher=False,
        ),
        dict(
            key="dark_16x9",
            preset="dark_studio",
            rel="08_exploded_full_dark.png",
            transparent=False,
            shadow_catcher=False,
        ),
        dict(
            key="dark_transparent_16x9",
            preset="dark_studio",
            rel="transparent/08_exploded_full_dark_transparent.png",
            transparent=True,
            shadow_catcher=False,
        ),
    ]
    # Fast inspection pass checks the light exploded view only.
    if args.mode == "verify64":
        variants = variants[:1]
    root = out_root(args)
    for v in variants:
        res = scaled_res(RES["16x9"], args)
        sc, cam, lib = make_stage(
            v["preset"],
            args,
            res,
            transparent=v["transparent"],
            shadow_catcher=v["shadow_catcher"],
            camera_az=framing["az"],
        )
        all_objs = build_exploded_scene(sc, lib)
        out_png = root / v["rel"]
        f = dict(framing)
        f["light_factor"] = 0.72 if v["preset"] == "light_editorial" else 1.75
        info, files = render_asset(
            sc,
            cam,
            v["preset"],
            all_objs,
            f,
            res,
            out_png,
            v["transparent"],
            args,
            macro=False,
        )
        register_output(
            rec, v["key"], out_png, res, info, files, v["transparent"], args
        )
        print(
            f"[{rec['shot']}] {v['rel']} {res[0]}x{res[1]} "
            f"fill={info['fill_measured']['width']:.3f}x{info['fill_measured']['height']:.3f}"
        )


def shot_09(args, rec):
    parts = [
        (
            "part_palm_frame",
            "pose1",
            ["palm_frame"],
            None,
            dict(
                az=-145.0,
                el=20.0,
                lens=85.0,
                fill_height=0.78,
                fill_width=0.88,
                dof_fstop=14.0,
            ),
        ),
        (
            "part_slotted_actuator_cutaway",
            "cutaway",
            CUTAWAY_BODIES,
            None,
            dict(
                az=-52.0,
                el=8.0,
                lens=85.0,
                fill_height=0.78,
                fill_width=0.90,
                dof_fstop=12.0,
                light_factor=0.78,
            ),
        ),
        (
            "part_index_4bar_revD",
            "index45",
            INDEX_4BAR_BODIES,
            None,
            dict(
                az=-68.0,
                el=12.0,
                lens=85.0,
                fill_height=0.79,
                fill_width=0.92,
                dof_fstop=12.0,
                roll=-38.0,
                light_factor=0.78,
            ),
        ),
        (
            "part_thumb_3dof_stack",
            "pose1",
            THUMB_ALL_BODIES,
            None,
            dict(
                az=-55.0,
                el=10.0,
                lens=85.0,
                fill_height=0.78,
                fill_width=0.88,
                dof_fstop=12.0,
                light_factor=0.42,
            ),
        ),
    ]
    root = out_root(args)
    for part_name, state, only, prop, framing in parts:
        out_rel = f"09_parts/{part_name}.png"
        out_png = root / out_rel
        res = scaled_res(RES["1x1"], args)
        sc, cam, lib = make_stage(
            "light_editorial",
            args,
            res,
            transparent=False,
            camera_az=framing["az"],
        )
        objs = load_state(sc, lib, state, only=set(only))
        normalize_objects(objs)
        info, files = render_asset(
            sc,
            cam,
            "light_editorial",
            objs,
            framing,
            res,
            out_png,
            False,
            args,
            macro=True,
        )
        register_output(rec, part_name, out_png, res, info, files, False, args)
        print(
            f"[{rec['shot']}] {out_rel} {res[0]}x{res[1]} "
            f"fill={info['fill_measured']['width']:.3f}x{info['fill_measured']['height']:.3f}"
        )


SHOT_FUNCS = {
    "01": shot_01,
    "02a": shot_02a,
    "02b": shot_02b,
    "03": shot_03,
    "04": shot_04,
    "05": shot_05,
    "06": shot_06,
    "07": shot_07,
    "08": shot_08,
    "09": shot_09,
}
SHOT_META = {
    "01": ("01", "01_hero_palmar_wave", "dark_studio"),
    "02a": ("02a", "02a_hero_bar_power_grip", "dark_studio"),
    "02b": ("02b", "02b_hero_fist_inward_wrap", "dark_studio"),
    "03": ("03", "03_dorsal_bridge_open", "dark_studio"),
    "04": ("04", "04_macro_slotted_actuators", "dark_studio"),
    "05": ("05", "05_macro_pinch_nut", "dark_studio"),
    "06": ("06", "06_macro_thumb_3dof_stack", "dark_studio"),
    "07": ("07", "07_four_pose_lineup", "dark_studio"),
    "08": ("08", "08_exploded_full_light_dark", "light_editorial + dark_studio"),
    "09": ("09", "09_parts", "light_editorial"),
}


# ---------------------------------------------------------------------------
# Manifest and main
# ---------------------------------------------------------------------------


def load_manifest(args):
    path = manifest_path(args)
    if path.exists():
        try:
            return json.loads(path.read_text())
        except Exception:
            pass
    return {}


def save_manifest(args, manifest, rec, shot_meta):
    path = manifest_path(args)
    path.parent.mkdir(parents=True, exist_ok=True)
    manifest["project"] = (
        "Rev D Dexterous Robotic Hand - stealth_red dark-frame studio stills"
    )
    manifest["colorway"] = COLORWAY
    manifest["cad_master"] = str(MASTER.relative_to(ROOT))
    manifest["cad_master_sha256"] = sha256_file(MASTER)
    manifest["geometry_manifest"] = rel_to_out(GEO / "manifest.json")
    try:
        manifest["geometry_manifest_sha256"] = sha256_file(GEO / "manifest.json")
    except Exception:
        pass
    manifest["driver"] = "render_hand_revD_stills.py"
    manifest["framework"] = (
        "scripts/studio_base.py (geometry/camera helpers, patched presets)"
    )
    manifest["render_settings"] = {
        "mode": args.mode,
        "blender_version": bpy.app.version_string,
        "engine": "CYCLES",
        "device": args.device,
        "compute_device_type": "METAL",
        "samples_final": 256,
        "adaptive_threshold_final": 0.012,
        "adaptive_min_samples_final": 16,
        "samples_verify64": 64,
        "samples_preview": 24,
        "denoiser": "OPENIMAGEDENOISE",
        "denoising_input_passes": "RGB_ALBEDO_NORMAL",
        "view_transform": "AgX",
        "look": "AgX - Medium High Contrast",
        "motion_blur": False,
        "lead_screws_stationary": True,
        "key_exposure_stops": KEY_EXPOSURE_STOPS,
        "key_power_factor": round(KEY_POWER_FACTOR, 6),
        "world_reflection_dome": "Light Path.Is Camera Ray -> Mix Shader",
        "world_reflection_dome_strength": REFLECTION_DOME_STRENGTH,
        "sample_clamp_direct": 0.75,
        "sample_clamp_indirect": 0.9,
        "lead_screw_spin_rotation_deg": 0.0,
        "lead_screw_animation_data": "none",
        "overhead_key_exposure_trim_note": "key and top softboxes scaled by 2^-0.78 (-0.78 EV)",
        "macro_dof_enabled": False,
        "macro_dof_note": "04, 05, 06 use camera.data.dof.use_dof = False for edge-to-edge macro sharpness",
        "seamless_backdrop_note": "dark_studio uses a 1.8 m cove radius seamless sweep; no horizon line or floor corners",
        "backdrops": {
            "dark_studio": "#12141a cyclorama, floor roughness 0.42",
            "light_editorial": "#eceef2 warm industrial cyclorama",
        },
        "webp_quality": 90,
    }
    manifest["materials"] = {
        "palm_frame": "anodized_gunmetal_dark #2b303a, metallic 0.80, roughness 0.36",
        "phalanges_links_yoke_swivel": "titanium_satin #8d95a0, metallic 0.92, roughness 0.25",
        "actuator_barrels_motor_cans_thumb_cmc_housing": "anodized_obsidian #1c2026, metallic 0.72, roughness 0.38",
        "traveling_keys_collars_clevis_pron_collar": "anodized_crimson #c82333, metallic 0.86, roughness 0.24",
        "lead_screws_pushrods_hex_jam_nuts": "steel_17_4ph_polished #dde2e8, metallic 1.0, roughness 0.11",
        "dowel_pins": "brushed_steel_pins #d4dae2, metallic 0.95, roughness 0.24, bevel 0.15 mm",
        "tactile_pads": "silicone_charcoal #1b1e24, metallic 0.0, roughness 0.78",
        "prop_m4_hex_nut": "brass_m4 #d4a64a, metallic 0.95, roughness 0.24",
        "prop_d28_knurled_bar": "bar_black_oxide #22262d, metallic 0.82, roughness 0.34; brushed steel end caps #c9ced6, metallic 0.90, roughness 0.42",
        "micro_bevel_mm": "0.15 to 0.25 ShaderNodeBevel on all machined metal bodies",
    }
    pinch = analyze_nut_placement()
    bar = analyze_bar_clearance(BAR_LENGTH_SOLO_MM)
    bar_lineup = analyze_bar_clearance(BAR_LENGTH_LINEUP_MM)
    manifest["props"] = {
        "iso4032_m4_hex_nut": {
            "standard": "ISO 4032 M4, 30 deg chamfered hex crowns",
            "across_flats_nominal_mm": NUT_ACROSS_FLATS_MM,
            "across_flats_mesh_mm": round(float(pinch["across_flats_mesh_mm"]), 5),
            "across_corners_nominal_mm": NUT_ACROSS_CORNERS_MM,
            "across_corners_mesh_mm": round(float(pinch["across_corners_mesh_mm"]), 5),
            "axial_thickness_mm": NUT_NOMINAL_THICKNESS_MM,
            "central_bore_mm": NUT_BORE_MAJOR_MM,
            "thread_pitch_mm": NUT_PITCH_MM,
            "thread_ridges": f"helical internal M4 x {NUT_PITCH_MM} ridges inside the open Ø{NUT_BORE_MAJOR_MM} bore",
            "pad_parallel_angle_deg": round(float(pinch["parallel_angle_deg"]), 5),
            "pad_plane_separation_mm": round(float(pinch["plane_separation_mm"]), 5),
            "pad_min_y_gap_mm": round(float(pinch["min_y_gap_mm"]), 5),
            "axial_clearance_total_mm": round(float(pinch["axial_clearance_total_mm"]), 5),
            "per_side_clearance_mm": round(float(pinch["per_side_clearance_mm"]), 5),
            "placement_center_mm": [round(float(v), 4) for v in pinch["nut_center_mm"]],
            "clamp_normal_world": [round(float(v), 6) for v in pinch["clamp_normal"]],
            "bore_axis_world_toward_camera": [round(float(v), 6) for v in pinch["bore_axis_toward_camera"]],
            "camera_az_deg": pinch["camera_az_deg"],
            "camera_el_deg": pinch["camera_el_deg"],
            "proud_z_shift_mm": pinch["proud_z_shift_mm"],
            "stand_pin": "none",
            "origin": "pose2 index_pad and thumb_pad fitted plane centers; bore perpendicular to clamp axis",
        },
        "diamond_knurled_steel_bar": {
            "diameter_mm": BAR_DIAMETER_MM,
            "length_solo_and_video_mm": BAR_LENGTH_SOLO_MM,
            "length_lineup_mm": BAR_LENGTH_LINEUP_MM,
            "grip_zone_mm": BAR_GRIP_ZONE_MM,
            "knurl": f"geometric diamond knurl pitch {BAR_KNURL_PITCH_MM} mm depth {BAR_KNURL_DEPTH_MM} mm + material bump",
            "end_chamfer_mm": "1.5 x 1.5 at 45 deg",
            "end_cap_finish": "brushed machined steel #c9ced6, metallic 0.90, roughness 0.42",
            "axis_center_mm": list(BAR_AXIS_CENTER_MM),
            "axis": "X",
            "grip_pose": {
                "mcp_deg": {
                    "index": 63.94,
                    "middle": 66.782,
                    "ring": 64.421,
                    "pinky": 51.281,
                },
                "thumb_deg": {
                    "opp": 32.73565,
                    "swing": 10.85468,
                    "pron": -144.99994,
                    "ip": -8.66095,
                },
            },
            "clearance_check_solo": bar,
            "clearance_check_lineup": bar_lineup,
        },
    }
    manifest.setdefault("shots", {})
    sid = rec["shot"]
    entry = dict(rec)
    entry["name"] = shot_meta[1]
    entry["preset"] = shot_meta[2]
    manifest["shots"][sid] = entry
    path.write_text(json.dumps(manifest, indent=1) + "\n")
    return path


def main():
    args = parse_args()
    configure_presets()
    t0 = time.time()
    if not MASTER.exists():
        raise SystemExit(f"missing CAD master: {MASTER}")
    sha_before = sha256_file(MASTER)
    selected = [s.strip().lower() for s in args.shots.split(",") if s.strip()]
    if not selected:
        selected = list(SHOT_FUNCS.keys())
    root = out_root(args)
    root.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(args)
    mode_name = {
        "preview": "PREVIEW 24s",
        "verify64": "VERIFY64",
        "final": "FINAL 256s",
    }[args.mode]
    print(f"[suite] mode={mode_name} device={args.device} shots={selected} -> {root}")
    if args.mode == "verify64":
        manifest = {}
    elif args.mode == "final":
        # Final manifest is rebuilt on a full run; partial runs update existing entries.
        if not args.shots:
            manifest = {}
    for sid in selected:
        if sid not in SHOT_FUNCS:
            print(f"[suite] unknown shot id {sid}, skipping")
            continue
        ts = time.time()
        rec = {"shot": sid, "outputs": {}}
        SHOT_FUNCS[sid](args, rec)
        save_manifest(args, manifest, rec, SHOT_META[sid])
        print(f"[suite] shot {sid} done in {time.time() - ts:.1f}s")
    sha_after = sha256_file(MASTER)
    if sha_before != sha_after:
        raise SystemExit("CAD master hash changed during render suite")
    print(f"[suite] CAD master unchanged sha256={sha_after[:16]}...")
    print(f"[suite] done in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
