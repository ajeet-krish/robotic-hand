#!/usr/bin/env python3
"""Build the prop-free 16.0-second 60 fps (7 cuts + exploded finale) Rev D stealth_red dexterity reel.

Features:
  - Locked Rev D geometry (dexterous_hand_revD.sc NOT modified; loads hand_revD_open.glb)
  - Prop-free (no hex nut, stand pin, or knurled bar)
  - Locked stealth_red dark-frame palette:
      * thumb_cmc_housing -> anodized_obsidian (#1c2026, metallic 0.72, roughness 0.38)
      * dowel pins        -> brushed 17-4PH (#d4dae2, metallic 0.95, roughness 0.24)
      * tactile pads      -> matte charcoal elastomer linear (0.015, 0.017, 0.022), roughness 0.82
  - 2x seamless dark matte cyclorama (#12141a, roughness 0.75, spec IOR 0.10)
  - Palmar key softened 20% (9.8 -> 7.84 W) and a further 0.3 stop exposure trim (-1.00 -> -1.30)
    so satin titanium highlights stay crisp without clipping white
  - 60 fps, 0-based frames 0..960; loop uses 0..959, frame 960 == frame 0 (1.5 s longer finale)
  - Existing cuts 00:00.0 to 00:10.7 keep exact wall-clock timing and framing
  - Loop seam: frame 0 == frame 960 in exact Pose 1 Open, camera, and lighting
  - Finale: 10.7 to 11.5 crane out and +45 mm root levitation; 11.3 to 12.8 staggered 3-wave
    exploded view; 12.8 to 13.8 hold with 12 deg orbit; 13.8 to 15.1 reverse-order reassembly
    and root lowering; 15.1 to 16.0 settle to exact frame 0 Pose 1 Open camera and lighting
  - Exploded view: compact 1:1 square finger fan, 40 pins along true cylinder-fit axes, thumb
    stack radial separation, actuator stacks pulled palmar then telescoped in assembly order
  - Rim/back-fill lights boost +20% smoothly with explode_t and fade back on reassembly
  - Motion blur OFF, DoF OFF on every cut, non-spinning coaxial lead screws (spin_screw=False)
  - Snappy servo curve f(t) = 1 - (1 - t)^3.5

Usage:
  blender -b --python animation/scripts/render_hand_revD_video.py -- --check-stills
  blender -b --python animation/scripts/render_hand_revD_video.py -- --animatic
  blender -b --python animation/scripts/render_hand_revD_video.py -- --master
"""

import argparse
import json
import math
import struct
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"
GEO = ANIM / "assets" / "geo"
BUILD = ANIM / "build"
RENDERS = ROOT / "renders"

sys.path.insert(0, str(ANIM / "scripts"))
sys.path.insert(0, str(ROOT / "scripts"))
import kinematics_revD as kin
import revD_grip_solvers as grips

FPS = 60
DURATION = 16.0
N_FRAMES = 961  # frame 0 (t=0.00) .. frame 960 (t=16.00); loop uses 0..959
SENSOR = 36.0

# Finale beat sheet (seconds, 60 fps frames = seconds * 60)
LEGACY_END = 10.7  # cut 7 ripple holds Pose 1 Open; existing cuts unchanged before this
CRANE_END = 11.5
T_EXPLODE_START = 11.3
T_EXPLODE_END = 12.8
T_HOLD_END = 13.8
T_REASSEMBLY_END = 15.1
ROOT_LIFT_MM = 45.0
WAVE_EXP_STARTS = (11.30, 11.45, 11.55)  # waves 1, 2, 3
WAVE_EXP_DUR = 1.25
WAVE_REV_STARTS = (14.00, 13.90, 13.80)  # reverse order: wave 3 first, wave 1 last
WAVE_REV_DUR = 1.10

# Exact verified Rev D 8-DOF poses
POSE1_OPEN = np.array([5.0, 5.0, 5.0, 5.0, -30.0, 5.0, -60.0, 5.0])
POSE3_FIST = np.array([85.0, 85.0, 85.0, 85.0, 38.0, 26.0, -165.0, 20.0])
POSE_POINT = np.array([5.0, 85.0, 85.0, 85.0, 32.0, 20.0, -150.0, 14.0])
POSE_OK_PRE = np.array([30.0, 15.0, 28.0, 42.0, -12.0, 2.0, -18.0, 4.0])
# Clean OK kiss: index curl 60.379 -> 57.879 (-2.5 deg), thumb swing 3.5 -> -0.5 (-4.0 deg),
# thumb IP 19.5 -> 17.5 (-2.0 deg). SolidCraft clearance index_pad to thumb_pad 0.8865 mm,
# next closest pair 2.0179 mm, zero interpenetration.
POSE_OK_PINCH = np.array([57.87926488, 15.0, 28.0, 42.0, 15.061, -0.5, 0.0, 17.5])
POSE_BAR_GRIP = np.array(grips.BAR_GRIP_ARRAY, dtype=np.float64)
BAR_CENTER_MM = np.array(grips.BAR_AXIS_CENTER_MM, dtype=np.float64)
PINCH_CENTER_MM = np.array([-29.237025, 44.80446, 79.990564], dtype=np.float64)
POSE_PEACE = np.array([5.0, 5.0, 85.0, 85.0, 34.0, 20.0, -150.0, 14.0])
POSE4_THUMBS_UP = np.array([85.0, 85.0, 85.0, 85.0, -34.0, -4.0, -90.0, 2.0])

PIN_BODIES = kin.PIN_BODIES
ACTUATOR_PARTS = (
    "housing",
    "collar",
    "screw",
    "nut",
    "slider_rod",
    "jam_nut",
    "clevis",
)


def hex_to_linear(hex_str: str):
    h = hex_str.lstrip("#")
    rgb = [int(h[i : i + 2], 16) / 255.0 for i in (0, 2, 4)]
    return tuple(
        c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb
    )


def servo_ease(u: float) -> float:
    """Fast-in, damped-settle servo response: 1 - (1 - u)^3.5."""
    u = max(0.0, min(1.0, float(u)))
    return 1.0 - (1.0 - u) ** 3.5


def smoothstep(u: float) -> float:
    """Smooth symmetric 0..1 easing for continuous camera orbits."""
    u = max(0.0, min(1.0, float(u)))
    return u * u * (3.0 - 2.0 * u)


def ease_in_out_cubic(u: float) -> float:
    """Crisp ease-in-out for reverse snap reassembly."""
    u = max(0.0, min(1.0, float(u)))
    if u < 0.5:
        return 4.0 * u * u * u
    return 1.0 - ((-2.0 * u + 2.0) ** 3) / 2.0


def ease_out_settle(u: float, tension: float = 0.65) -> float:
    """Cubic ease-out with a subtle 1.5% overshoot and soft settle at u=1."""
    u = max(0.0, min(1.0, float(u)))
    x = u - 1.0
    return 1.0 + (1.0 + tension) * x * x * x + tension * x * x


def lerp(a, b, u: float):
    return a + (b - a) * u


def quat_from_mat3(R: np.ndarray) -> Quaternion:
    m = Matrix(
        (
            (R[0, 0], R[0, 1], R[0, 2]),
            (R[1, 0], R[1, 1], R[1, 2]),
            (R[2, 0], R[2, 1], R[2, 2]),
        )
    )
    return m.to_quaternion()


def orbit_camera(az_deg: float, el_deg: float, dist_mm: float, center_mm: np.ndarray):
    az, el = math.radians(az_deg), math.radians(el_deg)
    d = np.array(
        [math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el)]
    )
    pos = Vector((center_mm + d * dist_mm) * 0.001)
    tgt = Vector(center_mm * 0.001)
    q = (tgt - pos).to_track_quat("-Z", "Y")
    return pos, q, tgt


# ------------------------------------------------------------------ Scene Setup


def setup_scene(res: int = 720, samples: int = 48):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.render.resolution_x = res
    sc.render.resolution_y = res
    sc.render.resolution_percentage = 100
    sc.render.fps = FPS
    sc.render.fps_base = 1.0
    sc.frame_start = 0
    sc.frame_end = N_FRAMES - 1
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.image_settings.color_depth = "8"
    sc.render.image_settings.compression = 15

    # Locked sharpness
    sc.render.use_motion_blur = False

    sc.cycles.device = "CPU"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        gpu_found = False
        for d in prefs.devices:
            if d.type != "CPU":
                d.use = True
                gpu_found = True
            else:
                d.use = False
        if gpu_found:
            sc.cycles.device = "GPU"
            print("Cycles device: METAL GPU")
    except Exception as exc:
        print("Cycles Metal fallback to CPU:", exc)

    sc.cycles.samples = samples
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.adaptive_threshold = 0.02 if samples <= 48 else 0.015
    sc.cycles.use_denoising = True
    if hasattr(sc.cycles, "denoiser"):
        try:
            sc.cycles.denoiser = "OPENIMAGEDENOISE"
        except Exception:
            pass
    if hasattr(sc.cycles, "denoising_input_passes"):
        try:
            sc.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
        except Exception:
            pass
    sc.view_layers[0].use_pass_normal = True
    sc.view_layers[0].use_pass_diffuse_color = True
    sc.cycles.max_bounces = 6
    sc.cycles.diffuse_bounces = 2
    sc.cycles.glossy_bounces = 4
    sc.cycles.transmission_bounces = 4
    sc.cycles.transparent_max_bounces = 8

    try:
        sc.view_settings.view_transform = "AgX"
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    # Additional 0.3 stop trim (-1.00 -> -1.30) plus the 20% key softening removes all
    # extended titanium phalanx white clipping in Cut 7 while keeping metallic gradients.
    sc.view_settings.exposure = -1.30
    sc.view_settings.gamma = 1.0
    return sc


# ------------------------------------------------------------------ Locked stealth_red Materials


def make_pbr_material(
    name: str,
    hex_color: str,
    metallic: float,
    roughness: float,
    coat: float = 0.0,
    bump: float = 0.0,
    bump_scale: float = 1200.0,
    bevel_r: float = 0.00018,
    linear_color=None,
    spec_ior: float = 0.5,
):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs[0], out.inputs[0])

    def setin(keys, val):
        for k in keys if isinstance(keys, (list, tuple)) else [keys]:
            if k in bsdf.inputs:
                bsdf.inputs[k].default_value = val
                return

    base_rgb = linear_color if linear_color is not None else hex_to_linear(hex_color)
    setin("Base Color", (*base_rgb, 1.0))
    setin("Metallic", metallic)
    setin("Roughness", roughness)
    setin(("Coat Weight", "Clearcoat"), coat)
    if coat > 0:
        setin(("Coat Roughness", "Clearcoat Roughness"), 0.12)
    setin("Specular IOR Level", spec_ior)

    normal_out = None
    if bevel_r > 0:
        bev = nt.nodes.new("ShaderNodeBevel")
        bev.samples = 3
        bev.inputs["Radius"].default_value = bevel_r
        normal_out = bev.outputs["Normal"]

    if bump > 0:
        tc = nt.nodes.new("ShaderNodeTexCoord")
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = bump_scale
        noise.inputs["Detail"].default_value = 3.0
        noise.inputs["Roughness"].default_value = 0.55
        bmp = nt.nodes.new("ShaderNodeBump")
        bmp.inputs["Strength"].default_value = bump
        bmp.inputs["Distance"].default_value = 0.00004
        nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])
        nt.links.new(noise.outputs["Fac"], bmp.inputs["Height"])
        if normal_out is not None:
            nt.links.new(normal_out, bmp.inputs["Normal"])
        normal_out = bmp.outputs["Normal"]

    if normal_out is not None:
        nt.links.new(normal_out, bsdf.inputs["Normal"])
    return mat


def build_stealth_red_materials():
    return {
        "palm": make_pbr_material(
            "SR_Palm_Gunmetal",
            "#2b303a",
            0.80,
            0.36,
            coat=0.08,
            bump=0.02,
            bevel_r=0.00022,
        ),
        "titanium": make_pbr_material(
            "SR_Satin_Titanium",
            "#8d95a0",
            0.92,
            0.25,
            coat=0.06,
            bump=0.018,
            bevel_r=0.00020,
        ),
        "obsidian": make_pbr_material(
            "SR_Obsidian_Anod",
            "#1c2026",
            0.72,
            0.38,
            coat=0.10,
            bump=0.024,
            bevel_r=0.00018,
        ),
        "crimson": make_pbr_material(
            "SR_Crimson_Anod",
            "#c82333",
            0.86,
            0.24,
            coat=0.22,
            bump=0.016,
            bevel_r=0.00016,
        ),
        "steel": make_pbr_material(
            "SR_Steel_17_4PH",
            "#dde2e8",
            1.00,
            0.11,
            coat=0.10,
            bump=0.010,
            bevel_r=0.00015,
        ),
        # Shared brushed dowel pin steel (mirrors the stills: #d4dae2, 0.95, 0.24)
        "pin_steel": make_pbr_material(
            "SR_Pin_Brushed_17_4PH",
            "#d4dae2",
            0.95,
            0.24,
            coat=0.02,
            bump=0.014,
            bevel_r=0.00015,
        ),
        "pad": make_pbr_material(
            "SR_Silicone_Pad",
            "#22252b",
            0.00,
            0.82,
            bump=0.045,
            bump_scale=650.0,
            bevel_r=0.00015,
            linear_color=(0.015, 0.017, 0.022),
            spec_ior=0.25,
        ),
    }


def assign_stealth_red(body: str, mats: dict):
    if body == "palm_frame":
        return mats["palm"]
    if body == "thumb_cmc_housing" or (
        body.startswith("actuator_") and body.endswith("_housing")
    ):
        return mats["obsidian"]
    if body.startswith("actuator_") and body.endswith("_jam_nut"):
        return mats["steel"]
    if body == "thumb_pron_collar" or (
        body.startswith("actuator_")
        and (
            body.endswith("_nut")
            or body.endswith("_collar")
            or body.endswith("_clevis")
        )
    ):
        return mats["crimson"]
    if body.endswith("_pad"):
        return mats["pad"]
    if body.endswith("_pins"):
        return mats["pin_steel"]
    if body.startswith("actuator_") and (
        body.endswith("_screw") or body.endswith("_slider_rod")
    ):
        return mats["steel"]
    return mats["titanium"]


# ------------------------------------------------------------------ Geometry (Prop-Free)


def welded_components(verts, faces, tol=1e-4):
    q = np.round(verts / tol).astype(np.int64)
    uniq, inv = np.unique(q, axis=0, return_inverse=True)
    n = len(uniq)
    par = np.arange(n)
    wf = inv[faces]

    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x

    for a, b, c in wf:
        ra, rb, rc = find(a), find(b), find(c)
        par[rb] = ra
        par[rc] = ra
    roots = np.array([find(i) for i in range(n)])
    group = roots[wf[:, 0]]
    return [faces[group == g] for g in sorted(set(group.tolist()))]


def cylinder_fit(verts, comp_faces):
    tris = verts[comp_faces]
    pts = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0)
    c = pts.mean(0)
    _, _, Vt = np.linalg.svd(pts - c, full_matrices=False)
    axis = Vt[0]
    if axis[int(np.argmax(np.abs(axis)))] < 0:
        axis = -axis
    return {"centroid": c, "axis": axis, "faces": comp_faces}


def read_glb(path):
    data = Path(path).read_bytes()
    magic, version, length = struct.unpack("<4sII", data[:12])
    assert magic == b"glTF" and version == 2
    off = 12
    gltf, binary = None, None
    while off < length:
        clen, ctype = struct.unpack("<I4s", data[off : off + 8])
        chunk = data[off + 8 : off + 8 + clen]
        if ctype == b"JSON":
            gltf = json.loads(chunk.decode("utf-8"))
        elif ctype == b"BIN\x00":
            binary = chunk
        off += 8 + clen

    def accessor(idx):
        acc = gltf["accessors"][idx]
        bv = gltf["bufferViews"][acc["bufferView"]]
        start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        comp = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[
            acc["componentType"]
        ]
        ncomp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
        return np.frombuffer(
            binary, dtype=comp, count=acc["count"] * ncomp, offset=start
        ).reshape(-1, ncomp)

    out = {}
    for node in gltf["nodes"]:
        if "mesh" not in node:
            continue
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        V = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        T = accessor(prim["indices"]).astype(np.int64).reshape(-1, 3)
        out[node["name"]] = (V, T)
    return out


def solve_kin_grip_solvers():
    """Mirror the shared sideways-nut and bar-enclosure solvers on kin meshes.

    Returns placement/clearance dictionaries identical in rules to the stills
    pipeline. The current 11.5 s reel is prop-free, so these values are logged
    and kept ready for any prop cut. POSE_OK_PINCH is tuned for a 0.887 mm
    index_pad to thumb_pad clean kiss with zero mesh overlap.
    """
    glb = read_glb(GEO / "hand_revD_open.glb")

    def moved_meshes(pose, bodies):
        body_M, _ = kin.solve_pose(pose, None, spin_screw=False)
        out = {}
        for b in bodies:
            V = glb[b][0]
            M = body_M[b]
            out[b] = V @ M[:3, :3].T + M[:3, 3]
        return out

    pinch_meshes = moved_meshes(POSE_OK_PINCH, ("index_pad", "thumb_pad"))
    nut_placement = grips.solve_m4_nut_placement(
        pinch_meshes,
        camera_az_deg=grips.NUT_MACRO_AZ_DEG,
        camera_el_deg=grips.NUT_MACRO_EL_DEG,
        proud_z_mm=grips.NUT_PROUD_Z_MM,
    )
    bar_bodies = [b for b in glb if not b.endswith("_pins") and b != "thumb_pins"]
    bar_meshes = moved_meshes(POSE_BAR_GRIP, bar_bodies)
    bar_clearance = grips.solve_bar_clearances(
        bar_meshes,
        center_mm=grips.BAR_AXIS_CENTER_MM,
        radius_mm=grips.BAR_RADIUS_MM,
        length_mm=grips.BAR_LENGTH_SOLO_MM,
    )
    return {"nut_placement": nut_placement, "bar_clearance": bar_clearance}


def add_mesh_object(name: str, verts_m: np.ndarray, tris: np.ndarray, mat):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts_m.tolist(), [], tris.tolist())
    me.validate(verbose=False)
    me.update()
    me.materials.append(mat)
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()
    if hasattr(me, "set_sharp_from_angle"):
        try:
            me.set_sharp_from_angle(angle=math.radians(34.0))
        except Exception:
            pass
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def build_geometry(mats: dict):
    glb = read_glb(GEO / "hand_revD_open.glb")
    objects = {}
    pin_base_centroids = {}
    pin_base_axes = {}
    body_centers = {}

    for body, (V, T) in glb.items():
        mat = assign_stealth_red(body, mats)
        if body in PIN_BODIES:
            comps = [cylinder_fit(V, c) for c in welded_components(V, T)]
            comps.sort(
                key=lambda c: (
                    round(c["centroid"][0], 2),
                    round(c["centroid"][1], 2),
                    round(c["centroid"][2], 2),
                )
            )
            pin_base_centroids[body] = [c["centroid"] for c in comps]
            pin_base_axes[body] = [c["axis"].copy() for c in comps]
            for j, c in enumerate(comps):
                comp_faces = c["faces"]
                vid = np.unique(comp_faces.reshape(-1))
                remap = -np.ones(len(V), dtype=np.int64)
                remap[vid] = np.arange(len(vid))
                subV = V[vid] * 0.001
                subT = remap[comp_faces]
                name = f"{body}__pin{j}"
                ob = add_mesh_object(name, subV, subT, mat)
                objects[name] = {"ob": ob, "body": body, "kind": "pin", "pin_idx": j}
        else:
            body_centers[body] = V.mean(axis=0).copy()
            ob = add_mesh_object(body, V * 0.001, T, mat)
            objects[body] = {"ob": ob, "body": body, "kind": "body"}
            if body in (
                "thumb_cmc_housing",
                "palm_frame",
                "thumb_pron_collar",
                "index_pad",
            ):
                print(f"  MAT CHECK: {body:20s} -> {mat.name}")

    print(f"Built {len(objects)} hand mesh objects (61 rigid bodies + 40 pins)")
    return objects, pin_base_centroids, pin_base_axes, body_centers


# ------------------------------------------------------------------ Exploded Finale Choreography


def _norm3(v):
    v = np.asarray(v, dtype=np.float64)
    return v / max(1e-12, float(np.linalg.norm(v)))


def eval_root_lift_mm(t: float) -> float:
    """Whole-hand root levitation +45 mm off the deck during the explosion."""
    if t < LEGACY_END:
        return 0.0
    if t <= CRANE_END:
        return ROOT_LIFT_MM * smoothstep((t - LEGACY_END) / (CRANE_END - LEGACY_END))
    if t <= T_HOLD_END:
        return ROOT_LIFT_MM
    if t <= T_REASSEMBLY_END:
        return ROOT_LIFT_MM * (
            1.0 - smoothstep((t - T_HOLD_END) / (T_REASSEMBLY_END - T_HOLD_END))
        )
    return 0.0


def eval_explode_level(t: float) -> float:
    """Master explode_t used for the rim/back-fill lighting boost."""
    if t <= T_EXPLODE_START:
        return 0.0
    if t <= T_EXPLODE_END:
        return smoothstep((t - T_EXPLODE_START) / (T_EXPLODE_END - T_EXPLODE_START))
    if t <= T_HOLD_END:
        return 1.0
    if t <= T_REASSEMBLY_END:
        return 1.0 - smoothstep((t - T_HOLD_END) / (T_REASSEMBLY_END - T_HOLD_END))
    return 0.0


def wave_factor(t: float, wave_idx: int) -> float:
    """Per-wave offset scalar: 0 -> 1 (ease-out-settle), hold, then 1 -> 0 reverse."""
    if t <= T_EXPLODE_START:
        return 0.0
    if t <= T_EXPLODE_END:
        p = (t - WAVE_EXP_STARTS[wave_idx]) / WAVE_EXP_DUR
        if p <= 0.0:
            return 0.0
        return ease_out_settle(p)
    if t <= T_HOLD_END:
        return 1.0
    if t <= T_REASSEMBLY_END:
        p = (t - WAVE_REV_STARTS[wave_idx]) / WAVE_REV_DUR
        if p <= 0.0:
            return 1.0
        return 1.0 - ease_in_out_cubic(p)
    return 0.0


def actuator_factors(t: float):
    """Wave 3 actuator stack: forward palmar pull completes before vertical telescope."""
    if t <= T_EXPLODE_START:
        return 0.0, 0.0
    if t <= T_EXPLODE_END:
        p = (t - WAVE_EXP_STARTS[2]) / WAVE_EXP_DUR
        if p <= 0.0:
            return 0.0, 0.0
        p = max(0.0, min(1.0, p))
        fwd = ease_out_settle(p)
        stage = ease_out_settle(max(0.0, min(1.0, (p - 0.22) / 0.78)))
        return fwd, stage
    if t <= T_HOLD_END:
        return 1.0, 1.0
    if t <= T_REASSEMBLY_END:
        p = (t - WAVE_REV_STARTS[2]) / WAVE_REV_DUR
        if p <= 0.0:
            return 1.0, 1.0
        r = 1.0 - ease_in_out_cubic(p)
        fwd = r
        stage = smoothstep(max(0.0, min(1.0, (r - 0.15) / 0.85)))
        return fwd, stage
    return 0.0, 0.0


def explosion_delta_mm(entry, t: float) -> np.ndarray:
    if not entry:
        return np.zeros(3, dtype=np.float64)
    if entry["kind"] == "actuator":
        fwd_f, stage_f = actuator_factors(t)
        return entry["fwd"] * fwd_f + entry["stage"] * stage_f
    vec = np.zeros(3, dtype=np.float64)
    for wave_idx, delta in entry["terms"]:
        vec = vec + delta * wave_factor(t, wave_idx)
    return vec


def build_explosion_plan(objects, body_centers, pin_base_centroids, pin_base_axes):
    """Per-object additive explode deltas in CAD millimetres.

    World position = Pose 1 Open position + root_lift + sum(ease(wave_t) * delta_vec).
    Returns to exact 0.000 mm zero-drift parity at the end of reassembly.
    """
    plan = {}
    fingers = ("index", "middle", "ring", "pinky")
    # 35 to 45% narrower than the widescreen still fan (+/-155 / +/-52 mm).
    fan_mm = {"index": -93.0, "middle": -31.2, "ring": 31.2, "pinky": 93.0}
    phalanx_z_mm = {"proximal": 14.0, "middle": 36.0, "distal": 62.0, "pad": 86.0}
    finger_delta = {}
    finger_wave = {}
    for f in fingers:
        fx = np.array([fan_mm[f], 0.0, 0.0])
        for part in ("proximal", "middle", "distal"):
            d = fx + np.array([0.0, 0.0, phalanx_z_mm[part]])
            finger_delta[f"{f}_{part}"] = d
            finger_wave[f"{f}_{part}"] = 1
            plan[f"{f}_{part}"] = {"kind": "simple", "terms": [(1, d)]}
        d_pad = fx + np.array([0.0, 0.0, phalanx_z_mm["pad"]])
        finger_delta[f"{f}_pad"] = d_pad
        finger_wave[f"{f}_pad"] = 0
        plan[f"{f}_pad"] = {"kind": "simple", "terms": [(0, d_pad)]}
        c_prox = body_centers[f"{f}_proximal"]
        for tag in ("link1", "link2"):
            c = body_centers[f"{f}_{tag}"]
            side = 1.0 if c[0] >= c_prox[0] else -1.0
            d = fx + np.array([side * 22.0, 18.0, 20.0])
            finger_delta[f"{f}_{tag}"] = d
            finger_wave[f"{f}_{tag}"] = 0
            plan[f"{f}_{tag}"] = {"kind": "simple", "terms": [(0, d)]}

    # 3-DOF thumb stack separates radially/palmarly away from the palm frame.
    thumb_dir = _norm3([-0.70, 0.70, 0.14])
    thumb_side = _norm3([-0.60, -0.74, 0.30])
    thumb_stage_mm = {
        "thumb_cmc_housing": 10.0,
        "thumb_swivel_lug": 26.0,
        "thumb_cmc_yoke": 40.0,
        "thumb_pron_collar": 55.0,
        "thumb_link1": 70.0,
        "thumb_proximal": 78.0,
        "thumb_distal": 100.0,
        "thumb_pad": 112.0,
    }
    thumb_delta = {}
    for body, s in thumb_stage_mm.items():
        d = thumb_dir * s
        if body == "thumb_link1":
            d = d + thumb_side * 22.0
        thumb_delta[body] = d
        if body == "thumb_pad":
            # 5th silicone pad lifts +Z in Wave 1 and rides the thumb stack in Wave 2.
            plan[body] = {
                "kind": "simple",
                "terms": [(0, np.array([0.0, 0.0, 24.0])), (1, d)],
            }
        else:
            plan[body] = {"kind": "simple", "terms": [(1, d)]}

    # Four actuator drive stacks: pull palmar (+Y), then telescope in physical order.
    act_fwd_base = np.array([0.0, 105.0, 0.0])
    act_z_stagger = {1: -18.0, 2: -6.0, 3: 6.0, 4: 18.0}
    act_stage_mm = {
        "housing": 0.0,
        "screw": 36.0,
        "nut": 46.0,
        "collar": 54.0,
        "slider_rod": 64.0,
        "jam_nut": 75.0,
        "clevis": 83.0,
    }
    act_host_delta = {}
    for k in (1, 2, 3, 4):
        h = body_centers[f"actuator_{k}_housing"]
        cl = body_centers[f"actuator_{k}_clevis"]
        u = _norm3(cl - h)
        fwd = act_fwd_base + np.array([0.0, 0.0, act_z_stagger[k]])
        act_host_delta[k] = fwd
        for part in ACTUATOR_PARTS:
            plan[f"actuator_{k}_{part}"] = {
                "kind": "actuator",
                "wave": 2,
                "fwd": fwd,
                "stage": u * act_stage_mm[part],
            }

    # All 40 dowel pins slide cleanly out along their true cylinder-fit axes.
    for name, o in objects.items():
        if o["kind"] != "pin":
            continue
        body = o["body"]
        j = o["pin_idx"]
        c = pin_base_centroids[body][j]
        axis = pin_base_axes[body][j]
        if body == "thumb_pins":
            sign = 1.0 if float(np.dot(axis, thumb_dir)) >= 0.0 else -1.0
            extract = axis * (sign * 22.0)
            nearest = min(
                thumb_delta.keys(),
                key=lambda bb: float(np.linalg.norm(body_centers[bb] - c)),
            )
            plan[name] = {
                "kind": "simple",
                "terms": [(0, extract), (1, thumb_delta[nearest])],
            }
        elif body == "actuator_pins":
            sign = 1.0 if c[0] >= 0.0 else -1.0
            extract = axis * (sign * 24.0)
            k = min(
                (1, 2, 3, 4),
                key=lambda kk: abs(body_centers[f"actuator_{kk}_housing"][0] - c[0]),
            )
            plan[name] = {
                "kind": "simple",
                "terms": [(0, extract), (2, act_host_delta[k])],
            }
        else:
            f = body.replace("_pins", "")
            sign = 1.0 if c[0] >= 0.0 else -1.0
            extract = axis * (sign * 24.0)
            cands = [
                f"{f}_{p}"
                for p in ("proximal", "middle", "distal", "pad", "link1", "link2")
            ]
            nearest = min(
                cands, key=lambda bb: float(np.linalg.norm(body_centers[bb] - c))
            )
            plan[name] = {
                "kind": "simple",
                "terms": [
                    (0, extract),
                    (finger_wave[nearest], finger_delta[nearest]),
                ],
            }
    return plan


# ------------------------------------------------------------------ Seamless Dark Matte Cyclorama & Lights


def build_cyclorama_and_lights(sc):
    # 2x scaled seamless cyclorama: wall radius 3.2 m sits far outside every camera frustum.
    n_seg = 96
    r_flat = 1.40
    r_wall = 3.20
    z_floor = -0.0003
    cove_r = r_wall - r_flat
    z_top = 4.80

    profile = [(0.0, z_floor), (r_flat, z_floor)]
    for s in range(1, 20):
        ang = (math.pi * 0.5) * (s / 19.0)
        profile.append(
            (r_flat + cove_r * math.sin(ang), z_floor + cove_r * (1.0 - math.cos(ang)))
        )
    profile.append((r_wall, z_top))

    verts = [(0.0, 0.0, z_floor)]
    ring_indices = []
    for r, z in profile[1:]:
        ring = []
        for i in range(n_seg):
            th = 2.0 * math.pi * i / n_seg
            ring.append(len(verts))
            verts.append((r * math.cos(th), r * math.sin(th), z))
        ring_indices.append(ring)

    faces = [
        (0, ring_indices[0][i], ring_indices[0][(i + 1) % n_seg]) for i in range(n_seg)
    ]
    for k in range(len(ring_indices) - 1):
        a, b = ring_indices[k], ring_indices[k + 1]
        for i in range(n_seg):
            ni = (i + 1) % n_seg
            faces.append((a[i], b[i], b[ni], a[ni]))

    me = bpy.data.meshes.new("DarkMatteCyclorama_mesh")
    me.from_pydata(verts, [], faces)
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()
    ob = bpy.data.objects.new("StudioCyclorama", me)
    sc.collection.objects.link(ob)

    mat = bpy.data.materials.new("Studio_Cyclorama_MatteDark")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (*hex_to_linear("#12141a"), 1.0)
    bsdf.inputs["Roughness"].default_value = 0.75
    bsdf.inputs["Metallic"].default_value = 0.0
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.10
    nt.links.new(bsdf.outputs[0], out.inputs[0])
    ob.data.materials.append(mat)

    world = bpy.data.worlds.new("StealthRedMatteStudio")
    world.use_nodes = True
    sc.world = world
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    mix = nt.nodes.new("ShaderNodeMixShader")
    lp = nt.nodes.new("ShaderNodeLightPath")
    bg_cam = nt.nodes.new("ShaderNodeBackground")
    bg_light = nt.nodes.new("ShaderNodeBackground")
    bg_cam.inputs["Color"].default_value = (*hex_to_linear("#12141a"), 1.0)
    bg_cam.inputs["Strength"].default_value = 1.0
    bg_light.inputs["Color"].default_value = (0.30, 0.33, 0.38, 1.0)
    bg_light.inputs["Strength"].default_value = 0.28
    nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
    nt.links.new(bg_light.outputs[0], mix.inputs[1])
    nt.links.new(bg_cam.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs[0])

    def add_area(name, loc, tgt, energy, color, sx, sy):
        ld = bpy.data.lights.new(name, "AREA")
        ld.shape = "RECTANGLE"
        ld.size = sx
        ld.size_y = sy
        ld.energy = energy
        ld.color = color
        lo = bpy.data.objects.new(name, ld)
        sc.collection.objects.link(lo)
        lo.location = loc
        lo.rotation_euler = (
            (Vector(tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        )
        return lo

    tgt = (-0.005, 0.015, 0.090)
    # Key softened 20% (9.8 -> 7.84 W) so extended satin titanium phalanges keep crisp
    # metallic gradients in Cut 7 without clipping white. Constant for an exact loop seam.
    add_area("Key", (-0.42, 0.42, 0.72), tgt, 7.84, (1.0, 0.97, 0.93), 0.92, 0.72)
    add_area("Fill", (0.58, 0.46, 0.32), tgt, 6.0, (0.84, 0.90, 1.0), 0.82, 0.60)
    add_area(
        "RimL_6500K", (-0.46, -0.46, 0.40), tgt, 28.0, (0.85, 0.93, 1.0), 0.12, 0.72
    )
    add_area(
        "RimR_6500K", (0.48, -0.42, 0.36), tgt, 24.0, (0.87, 0.94, 1.0), 0.12, 0.66
    )
    add_area(
        "SlotCatchlight",
        (0.16, 0.46, 0.12),
        (-0.005, 0.005, 0.060),
        12.0,
        (1.0, 0.95, 0.88),
        0.28,
        0.22,
    )
    add_area("TopSoft", (0.0, 0.08, 0.98), tgt, 6.0, (0.94, 0.97, 1.0), 0.68, 0.56)


# ------------------------------------------------------------------ 7-Cut 11.5s Humanoid Dexterity Choreography


def eval_pose_at_time(t: float) -> np.ndarray:
    # Cut 1 (0.00 - 1.30 s): exact Pose 1 Open at t=0.00, brisk snap to the 85 deg fist by 0.45 s
    if t < 1.30:
        if t < 0.02:
            return POSE1_OPEN.copy()
        u = servo_ease((t - 0.02) / 0.43)
        ut = servo_ease(max(0.0, (t - 0.06) / 0.39))
        p = lerp(POSE1_OPEN, POSE3_FIST, u)
        p[4:] = lerp(POSE1_OPEN[4:], POSE3_FIST[4:], ut)
        return p

    # Cut 2 (1.30 - 3.20 s): Rapid Counting 1 -> 2 -> 3 -> 4 (from closed 85 deg fist)
    if t < 3.20:
        p = POSE3_FIST.copy()
        # Index (1.40), Middle (1.72), Ring (2.04), Pinky (2.36), Thumb abducts (2.68)
        starts = [(0, 1.40), (1, 1.72), (2, 2.04), (3, 2.36)]
        for idx, t0 in starts:
            if t > t0:
                p[idx] = lerp(
                    POSE3_FIST[idx], POSE1_OPEN[idx], servo_ease((t - t0) / 0.30)
                )
        if t > 2.68:
            p[4:] = lerp(POSE3_FIST[4:], POSE1_OPEN[4:], servo_ease((t - 2.68) / 0.32))
        return p

    # Cut 3 (3.20 - 4.80 s): Index Point (Dorsal 4-bar linkages)
    if t < 4.80:
        return lerp(POSE1_OPEN, POSE_POINT, servo_ease((t - 3.20) / 0.42))

    # Cut 4 (4.80 - 6.50 s): Mutual Precision "OK" Pinch (prop-free)
    if t < 6.50:
        if t < 5.05:
            return lerp(POSE_POINT, POSE_OK_PRE, servo_ease((t - 4.80) / 0.25))
        if t < 5.85:
            # Close BOTH Index AND Thumb simultaneously
            return lerp(POSE_OK_PRE, POSE_OK_PINCH, servo_ease((t - 5.05) / 0.45))
        return POSE_OK_PINCH.copy()

    # Cut 5 (6.50 - 7.90 s): Peace / Victory Sign
    if t < 7.90:
        return lerp(POSE_OK_PINCH, POSE_PEACE, servo_ease((t - 6.50) / 0.38))

    # Cut 6 (7.90 - 9.70 s): Thumbs-Up ("Good Job", clear radial side-3/4 silhouette)
    if t < 9.70:
        return lerp(POSE_PEACE, POSE4_THUMBS_UP, servo_ease((t - 7.90) / 0.40))

    # Cut 7 (9.70 - 11.50 s): High-Speed Bi-Directional Ripple & Seamless Loop Reset
    p = POSE4_THUMBS_UP.copy()
    # Fast 0.55 s ripple unrolling Index -> Middle -> Ring -> Pinky while thumb abducts back to Pose 1 Open
    for idx, t0 in [(0, 9.75), (1, 9.88), (2, 10.01), (3, 10.14)]:
        if t > t0:
            p[idx] = lerp(
                POSE4_THUMBS_UP[idx], POSE1_OPEN[idx], servo_ease((t - t0) / 0.38)
            )
    if t > 9.95:
        p[4:] = lerp(POSE4_THUMBS_UP[4:], POSE1_OPEN[4:], servo_ease((t - 9.95) / 0.45))
    if t >= LEGACY_END:
        return POSE1_OPEN.copy()
    return p


def eval_legacy_camera_at_time(t: float):
    """Exact previous 11.5 s camera timeline, preserved unchanged through t < 10.7 s."""
    C_HERO = np.array([-4.0, 18.0, 92.0])
    C_MACRO = np.array([-4.0, 12.0, 72.0])
    C_DORSAL = np.array([0.0, 12.0, 94.0])
    # Full OK hand silhouette (index/thumb aperture + stepped middle/ring/pinky) with top headroom.
    C_OK = np.array([-5.0, 17.5, 95.0])
    C_PEACE = np.array([-4.0, 18.0, 102.0])
    # Palmar front-3/4 framing for the upright Pose 4 thumb against open dark background.
    C_THUMB = np.array([-20.0, 10.1, 56.0])

    # Cut 1 (0.00 - 1.30 s): Palmar 3/4 hero (50 mm, 22 -> 12 deg push-in)
    if t < 1.30:
        u = servo_ease(t / 1.30)
        return (
            lerp(-22.0, -12.0, u),
            lerp(11.0, 12.5, u),
            lerp(355.0, 325.0, u),
            C_HERO,
            50.0,
        )

    # Cut 2 (1.30 - 3.20 s): Macro pulled back ~12% (85 mm, clean headroom & lower palm margin)
    if t < 3.20:
        u = servo_ease((t - 1.30) / 1.90)
        return (
            lerp(-14.0, 4.0, u),
            lerp(10.0, 12.0, u),
            lerp(368.0, 354.0, u),
            C_MACRO,
            85.0,
        )

    # Cut 3 (3.20 - 4.80 s): Dorsal-radial 3/4 (50 mm, smooth 12 deg continuous orbit)
    if t < 4.80:
        u = smoothstep((t - 3.20) / 1.60)
        return (
            lerp(-140.0, -128.0, u),
            lerp(18.0, 22.0, u),
            lerp(345.0, 330.0, u),
            C_DORSAL,
            50.0,
        )

    # Cut 4 (4.80 - 6.50 s): Mutual "OK" pinch, 55 mm medium-close full-hand frame,
    # 20 deg palmar-of-radial midpoint with a smooth 10 deg orbit.
    if t < 6.50:
        u = smoothstep((t - 4.80) / 1.70)
        return (
            lerp(-75.0, -65.0, u),
            lerp(10.5, 11.5, u),
            lerp(405.0, 395.0, u),
            C_OK,
            55.0,
        )

    # Cut 5 (6.50 - 7.90 s): Peace / Victory (50 mm, smooth 10 deg orbit, clean top headroom)
    if t < 7.90:
        u = smoothstep((t - 6.50) / 1.40)
        return (
            lerp(20.0, 10.0, u),
            lerp(10.0, 12.0, u),
            lerp(365.0, 350.0, u),
            C_PEACE,
            50.0,
        )

    # Cut 6 (7.90 - 9.70 s): Thumbs-Up palmar front-3/4 (10 to 15 deg azimuth, 50 mm,
    # smooth 10 deg orbit) so the upright thumb clears the curled fist against dark background.
    if t < 9.70:
        u = smoothstep((t - 7.90) / 1.80)
        return (
            lerp(-8.0, -18.0, u),
            lerp(10.0, 12.0, u),
            lerp(305.0, 295.0, u),
            C_THUMB,
            50.0,
        )

    # Cut 7 (9.70 - 11.50 s): Palmar 3/4 returning smoothly to exact 00:00.0 transform
    u = servo_ease(min(1.0, (t - 9.70) / 1.45))
    return (
        lerp(-18.0, -22.0, u),
        lerp(12.0, 11.0, u),
        lerp(295.0, 355.0, u),
        lerp(C_THUMB, C_HERO, u),
        50.0,
    )


def eval_camera_at_time(t: float):
    """10.7 s onward: crane out, 12 deg exploded orbit, crane in, exact frame 0 hero seam."""
    if t < LEGACY_END:
        return eval_legacy_camera_at_time(t)

    C_HERO = np.array([-4.0, 18.0, 92.0])
    C_EXP = np.array([-25.9, 41.6, 181.8])
    az0, el0, dist0, tgt0, _lens0 = eval_legacy_camera_at_time(LEGACY_END)

    # Beat 1 (10.7 - 11.5 s): crane back and up to the exploded-view framing, 50 mm.
    if t < CRANE_END:
        u = smoothstep((t - LEGACY_END) / (CRANE_END - LEGACY_END))
        return (
            lerp(float(az0), -30.0, u),
            lerp(float(el0), 27.5, u),
            lerp(float(dist0), 530.0, u),
            lerp(np.asarray(tgt0), C_EXP, u),
            50.0,
        )

    # Beat 2 (11.5 - 12.8 s): hold the wide elevated framing while the waves explode.
    if t < T_EXPLODE_END:
        return -30.0, 27.5, 530.0, C_EXP, 50.0

    # Beat 3 (12.8 - 13.8 s): continuous 12 deg orbit across the exploded assembly.
    if t < T_HOLD_END:
        u = smoothstep((t - T_EXPLODE_END) / (T_HOLD_END - T_EXPLODE_END))
        return lerp(-30.0, -18.0, u), 27.5, 530.0, C_EXP, 50.0

    # Beat 4 + 5 (13.8 - 16.0 s): crane back in to the exact frame 0 hero transform.
    if t >= DURATION:
        return -22.0, 11.0, 355.0, C_HERO, 50.0
    u = smoothstep((t - T_HOLD_END) / (DURATION - T_HOLD_END))
    return (
        lerp(-18.0, -22.0, u),
        lerp(27.5, 11.0, u),
        lerp(530.0, 355.0, u),
        lerp(C_EXP, C_HERO, u),
        50.0,
    )


def bake_animation(sc, objects, pin_base_centroids, explosion_plan):
    cam_data = bpy.data.cameras.new("Camera")
    cam_data.sensor_width = SENSOR
    # Locked: DoF OFF on every cut for razor-sharp mechanical detail
    cam_data.dof.use_dof = False
    cam = bpy.data.objects.new("Camera", cam_data)
    sc.collection.objects.link(cam)
    sc.camera = cam

    # Rim/back-fill boost tied to explode_t (exact nominal at loop seam).
    light_names = ("Fill", "RimL_6500K", "RimR_6500K")
    lights = {n: bpy.data.objects.get(n) for n in light_names}
    light_base = {
        n: float(ob.data.energy) for n, ob in lights.items() if ob is not None
    }

    prev_cam_q = None
    prev_obj_q = {}

    for f in range(0, N_FRAMES):
        t = f / FPS
        az, el, dist, ctr, lens = eval_camera_at_time(t)
        pos, q_cam, _ = orbit_camera(az, el, dist, ctr)
        if prev_cam_q is not None and q_cam.dot(prev_cam_q) < 0:
            q_cam.negate()
        prev_cam_q = q_cam.copy()
        cam.location = pos
        cam.rotation_mode = "QUATERNION"
        cam.rotation_quaternion = q_cam
        cam.keyframe_insert("location", frame=f)
        cam.keyframe_insert("rotation_quaternion", frame=f)
        cam_data.lens = float(lens)
        cam_data.keyframe_insert("lens", frame=f)

        explode_level = eval_explode_level(t)
        for n, ob in lights.items():
            if ob is None:
                continue
            ob.data.energy = light_base[n] * (1.0 + 0.20 * explode_level)
            ob.data.keyframe_insert("energy", frame=f)

        root_lift = eval_root_lift_mm(t)
        pose = eval_pose_at_time(t)
        body_M, pin_M = kin.solve_pose(pose, pin_base_centroids, spin_screw=False)
        for name, o in objects.items():
            M = (
                pin_M[o["body"]][o["pin_idx"]]
                if o["kind"] == "pin"
                else body_M[o["body"]]
            )
            delta = explosion_delta_mm(explosion_plan.get(name), t)
            loc = (
                Vector(M[:3, 3] * 0.001)
                + Vector(delta * 0.001)
                + Vector((0.0, 0.0, root_lift * 0.001))
            )
            q = quat_from_mat3(M[:3, :3])
            if name in prev_obj_q and q.dot(prev_obj_q[name]) < 0:
                q.negate()
            prev_obj_q[name] = q.copy()
            ob = o["ob"]
            ob.location = loc
            ob.rotation_mode = "QUATERNION"
            ob.rotation_quaternion = q
            ob.keyframe_insert("location", frame=f)
            ob.keyframe_insert("rotation_quaternion", frame=f)


def main():
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--check-stills",
        action="store_true",
        help="Render 5 key 1080x1080 48spp diagnostic stills",
    )
    ap.add_argument(
        "--animatic",
        action="store_true",
        help="Build blend for 720x720 48spp 960-frame animatic",
    )
    ap.add_argument(
        "--master",
        action="store_true",
        help="Build blend for 1080x1080 128spp 60 fps 16 s master",
    )
    args = ap.parse_args(argv)

    res = 1080 if (args.master or args.check_stills) else 720
    samples = 128 if args.master else 48
    sc = setup_scene(res=res, samples=samples)
    mats = build_stealth_red_materials()
    build_cyclorama_and_lights(sc)
    solved = solve_kin_grip_solvers()
    global PINCH_CENTER_MM
    PINCH_CENTER_MM = np.array(
        solved["nut_placement"]["nut_center_mm"], dtype=np.float64
    )
    np_place = solved["nut_placement"]
    print(
        "OK pinch solver: pad parallelism %.3f deg, plane gap %.4f mm, min Y gap %.4f mm"
        % (
            np_place["parallel_angle_deg"],
            np_place["plane_separation_mm"],
            np_place["min_y_gap_mm"],
        )
    )
    bc = solved["bar_clearance"]
    print(
        "Bar enclosure solver: min clearance %.4f mm (%s), tangent contacts %s"
        % (
            bc["min_clearance_mm"],
            bc["min_body"],
            [t["body"] for t in bc["tangent_bodies"]],
        )
    )
    objects, pin_base_centroids, pin_base_axes, body_centers = build_geometry(mats)
    explosion_plan = build_explosion_plan(
        objects, body_centers, pin_base_centroids, pin_base_axes
    )
    bake_animation(sc, objects, pin_base_centroids, explosion_plan)

    BUILD.mkdir(parents=True, exist_ok=True)
    blend_out = BUILD / "hand_film_revD_16s_stealth_red.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_out))
    print(f"Saved {blend_out}")

    if args.check_stills:
        check_dir = RENDERS / "revD_final_check"
        check_dir.mkdir(parents=True, exist_ok=True)
        stills = [
            (
                0,
                check_dir / "check_00.00s_loop_start.png",
            ),  # exact Pose 1 Open + loop seam
            (
                720,
                check_dir / "check_12.00s_mid_explosion.png",
            ),  # mid-explosion staggered waves, zero floor clip
            (
                798,
                check_dir / "check_13.30s_peak_explosion.png",
            ),  # peak explosion, compact 1:1 framing
            (
                870,
                check_dir / "check_14.50s_mid_reassembly.png",
            ),  # actuators seating before pins/pads
            (
                960,
                check_dir / "check_16.00s_loop_end.png",
            ),  # exact match with 00:00.0
        ]
        for frame_no, out_path in stills:
            t0 = time.time()
            sc.frame_set(frame_no)
            sc.render.filepath = str(out_path)
            bpy.ops.render.render(write_still=True)
            print(
                f"Rendered frame {frame_no} -> {out_path} in {time.time() - t0:.1f}s",
                flush=True,
            )


if __name__ == "__main__":
    main()
