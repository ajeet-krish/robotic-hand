#!/usr/bin/env python3
"""Build the 15.5-second (1080x1080 1:1 @ 30 fps seamless loop) Rev C Lead-Screw Cycles scene.

Features:
  - Upgraded Rev C exposed slotted lead-screw micro-actuators (65 bodies, 40 pins)
  - Strict coaxial aim + synchronized 1.0 mm/rev lead-screw spin
  - ROM hard caps: Index/Middle/Ring <= 75 deg, Pinky <= 70 deg (65 deg at full close)
  - Motion blur shutter 0.20 + 128 adaptive Cycles samples + OIDN RGB_ALBEDO_NORMAL
  - Tighter ~75% exploded assembly framing + seamless 00:00.0 == 00:15.5 loop closure

Run:
  blender -b --python animation/scripts/build_film_revC_v2.py
"""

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

sys.path.insert(0, str(ANIM / "scripts"))
import kinematics as kin

FPS = 30
DURATION = 15.5
N_FRAMES = 466  # frame 1 (t=0.00) .. frame 466 (t=15.50)
RES_X, RES_Y = 1080, 1080
SENSOR = 36.0

POSE1_OPEN = np.array([5.0, 5.0, 5.0, 5.0, 80.0, 5.0])
POSE2_PINCH = np.array([72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485])
POSE3_GRASP_65 = np.array([65.0, 65.0, 65.0, 65.0, 45.0, -10.0])
POSE3_WAVE_CLOSE = np.array([70.0, 70.0, 70.0, 65.0, 45.0, -10.0])
POSE4_THUMBS_UP = np.array([70.0, 70.0, 70.0, 65.0, 80.0, 5.0])

FINGERS = ("index", "middle", "ring", "pinky")
PIN_BODIES = kin.PIN_BODIES


# ------------------------------------------------------------------ Math helpers


def ease_io(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return 4.0 * x * x * x if x < 0.5 else 1.0 - ((-2.0 * x + 2.0) ** 3) / 2.0


def ease_snap(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return 1.0 - (1.0 - x) ** 4


def lerp(a, b, u: float):
    return a + (b - a) * u


def quat_from_mat3(R: np.ndarray) -> Quaternion:
    m = Matrix((
        (R[0, 0], R[0, 1], R[0, 2], 0.0),
        (R[1, 0], R[1, 1], R[1, 2], 0.0),
        (R[2, 0], R[2, 1], R[2, 2], 0.0),
        (0.0, 0.0, 0.0, 1.0),
    ))
    return m.to_quaternion()


def look_vec(az_deg: float, el_deg: float) -> np.ndarray:
    a, e = math.radians(az_deg), math.radians(el_deg)
    return np.array([math.sin(a) * math.cos(e), math.cos(a) * math.cos(e), math.sin(e)])


# ------------------------------------------------------------------ Scene & Cycles


def setup_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.frame_start = 1
    sc.frame_end = N_FRAMES
    sc.render.resolution_x = RES_X
    sc.render.resolution_y = RES_Y
    sc.render.resolution_percentage = 100
    sc.render.engine = "CYCLES"
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.image_settings.color_depth = "8"
    sc.render.image_settings.compression = 15

    # Crisp motion blur (72-deg shutter angle) to prevent smearing
    sc.render.use_motion_blur = True
    sc.render.motion_blur_shutter = 0.20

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

    sc.cycles.samples = 128
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.adaptive_threshold = 0.015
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
    sc.view_settings.exposure = 0.0
    sc.view_settings.gamma = 1.0
    return sc


# ------------------------------------------------------------------ BOM-Distinct PBR Materials


def make_metal_material(
    name: str,
    base: tuple,
    metallic: float,
    roughness: float,
    coat: float = 0.0,
    sheen: float = 0.0,
    bump: float = 0.0,
    bump_scale: float = 1000.0,
    bevel_r: float = 0.00022,
):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    out.location = (500, 0)
    bsdf.location = (180, 0)
    nt.links.new(bsdf.outputs[0], out.inputs[0])

    def setin(keys, val):
        for k in (keys if isinstance(keys, (list, tuple)) else [keys]):
            if k in bsdf.inputs:
                bsdf.inputs[k].default_value = val
                return

    setin("Base Color", (*base, 1.0))
    setin("Metallic", metallic)
    setin("Roughness", roughness)
    setin(("Coat Weight", "Clearcoat"), coat)
    if coat > 0:
        setin(("Coat Roughness", "Clearcoat Roughness"), 0.10)
    if sheen > 0:
        setin(("Sheen Weight", "Sheen"), sheen)
        setin("Sheen Roughness", 0.45)
    setin("Specular IOR Level", 0.5)

    normal_out = None
    if bevel_r > 0:
        bev = nt.nodes.new("ShaderNodeBevel")
        bev.samples = 2
        bev.inputs["Radius"].default_value = bevel_r
        bev.location = (-60, -180)
        normal_out = bev.outputs["Normal"]

    if bump > 0:
        tc = nt.nodes.new("ShaderNodeTexCoord")
        tc.location = (-680, -180)
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.location = (-480, -180)
        noise.inputs["Scale"].default_value = bump_scale
        noise.inputs["Detail"].default_value = 3.0
        noise.inputs["Roughness"].default_value = 0.55
        bmp = nt.nodes.new("ShaderNodeBump")
        bmp.location = (-260, -180)
        bmp.inputs["Strength"].default_value = bump
        bmp.inputs["Distance"].default_value = 0.00005
        nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])
        nt.links.new(noise.outputs["Fac"], bmp.inputs["Height"])
        if normal_out is not None:
            nt.links.new(normal_out, bmp.inputs["Normal"])
        normal_out = bmp.outputs["Normal"]

    if normal_out is not None:
        nt.links.new(normal_out, bsdf.inputs["Normal"])
    return mat


def build_materials():
    al_satin = make_metal_material(
        "Al_7075_Satin",
        base=(0.24, 0.26, 0.295),
        metallic=0.95,
        roughness=0.30,
        coat=0.06,
        bump=0.025,
        bump_scale=1200.0,
        bevel_r=0.00030,
    )
    anod_dark = make_metal_material(
        "Anodized_7075_DarkGray",
        base=(0.040, 0.046, 0.056),
        metallic=0.85,
        roughness=0.38,
        coat=0.10,
        bump=0.030,
        bump_scale=1000.0,
        bevel_r=0.00022,
    )
    steel_silver = make_metal_material(
        "Steel_17_4PH_Polished",
        base=(0.58, 0.62, 0.68),
        metallic=1.0,
        roughness=0.19,
        coat=0.08,
        bump=0.015,
        bump_scale=1400.0,
        bevel_r=0.00016,
    )
    jam_nut_gunmetal = make_metal_material(
        "Steel_JamNut_Gunmetal",
        base=(0.13, 0.15, 0.18),
        metallic=1.0,
        roughness=0.24,
        coat=0.08,
        bump=0.018,
        bump_scale=1400.0,
        bevel_r=0.00016,
    )
    brass_gold = make_metal_material(
        "C36000_Brass_Gold",
        base=(0.80, 0.60, 0.24),
        metallic=1.0,
        roughness=0.21,
        coat=0.12,
        bump=0.018,
        bump_scale=1400.0,
        bevel_r=0.00018,
    )
    elastomer = make_metal_material(
        "Silicone_Elastomer",
        base=(0.022, 0.025, 0.030),
        metallic=0.0,
        roughness=0.66,
        sheen=0.25,
        bump=0.045,
        bump_scale=600.0,
        bevel_r=0.00015,
    )
    return {
        "Al 7075-T6 Satin": al_satin,
        "Anodized 7075 Dark Gray": anod_dark,
        "17-4PH Steel": steel_silver,
        "C36000 Brass": brass_gold,
        "Silicone Elastomer": elastomer,
        "_jam_nut": jam_nut_gunmetal,
    }


# ------------------------------------------------------------------ Geometry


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
    proj = (pts - c) @ axis
    radial = (pts - c) - proj[:, None] * axis
    return {
        "centroid": c,
        "axis": axis,
        "length": float(proj.max() - proj.min()),
        "radius": float(np.sqrt(np.mean((radial**2).sum(1)))),
        "faces": comp_faces,
    }


def read_glb_with_mats(path):
    data = Path(path).read_bytes()
    magic, version, length = struct.unpack("<4sII", data[:12])
    assert magic == b"glTF" and version == 2
    off = 12
    gltf, binary = None, None
    while off < length:
        clen, ctype = struct.unpack("<I4s", data[off : off + 8])
        chunk = data[off + 8 : off + 8 + clen]
        if ctype == b"JSON":
            gltf = json.loads(chunk)
        elif ctype == b"BIN\x00":
            binary = chunk
        off += 8 + clen + ((4 - clen % 4) % 4 if clen % 4 else 0)

    comps = {5120: ("i1", 1), 5121: ("u1", 1), 5122: ("<i2", 2), 5123: ("<u2", 2), 5125: ("<u4", 4), 5126: ("<f4", 4)}
    ncomp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}

    def accessor(idx):
        acc = gltf["accessors"][idx]
        bv = gltf["bufferViews"][acc["bufferView"]]
        dtype, _ = comps[acc["componentType"]]
        n = ncomp[acc["type"]]
        start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        arr = np.frombuffer(binary, dtype=dtype, count=acc["count"] * n, offset=start)
        return arr.reshape(acc["count"], n) if n > 1 else arr

    mats = [m.get("name", f"mat{i}") for i, m in enumerate(gltf.get("materials", []))]
    out = {}
    for node in gltf["nodes"]:
        if "mesh" not in node:
            continue
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        V = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        T = accessor(prim["indices"]).astype(np.int64).reshape(-1, 3)
        mat = mats[prim["material"]] if "material" in prim else mats[0]
        out[node["name"]] = (V, T, mat)
    return out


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


def build_geometry():
    glb = read_glb_with_mats(GEO / "hand_revC_leadscrew_open.glb")
    mats = build_materials()
    objects = {}
    info = {}
    pin_base_centroids = {}

    for body, (V, T, matname) in glb.items():
        if body.endswith("_jam_nut"):
            mat = mats["_jam_nut"]
        else:
            mat = mats.get(matname, mats["Al 7075-T6 Satin"])
        if body in PIN_BODIES:
            comps_raw = welded_components(V, T)
            comps = [cylinder_fit(V, c) for c in comps_raw]
            comps.sort(key=lambda c: (round(c["centroid"][0], 2), round(c["centroid"][1], 2), round(c["centroid"][2], 2)))
            pin_base_centroids[body] = [c["centroid"] for c in comps]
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
                info[name] = {"ctr": subV.mean(0) * 1000.0, "min": subV.min(0) * 1000.0, "max": subV.max(0) * 1000.0}
        else:
            ob = add_mesh_object(body, V * 0.001, T, mat)
            objects[body] = {"ob": ob, "body": body, "kind": "body"}
            info[body] = {"ctr": V.mean(0), "min": V.min(0), "max": V.max(0)}

    print(f"Built {len(objects)} Blender mesh objects (59 rigid bodies + 40 pins)")
    return objects, info, pin_base_centroids


# ------------------------------------------------------------------ World & Studio Lights


def build_world_and_lights(sc):
    world = bpy.data.worlds.new("AppleProStudioLeadScrew")
    world.use_nodes = True
    sc.world = world
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    mix = nt.nodes.new("ShaderNodeMixShader")
    lp = nt.nodes.new("ShaderNodeLightPath")
    bg_cam = nt.nodes.new("ShaderNodeBackground")
    bg_light = nt.nodes.new("ShaderNodeBackground")

    bg_cam.inputs["Color"].default_value = (0.004, 0.005, 0.008, 1.0)
    bg_cam.inputs["Strength"].default_value = 1.0
    bg_light.inputs["Color"].default_value = (0.028, 0.034, 0.046, 1.0)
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
        ob = bpy.data.objects.new(name, ld)
        sc.collection.objects.link(ob)
        ob.location = loc
        ob.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        return ob

    tgt = (-0.005, 0.015, 0.095)
    add_area("Key", (-0.48, 0.58, 0.56), tgt, 42.0, (1.0, 0.97, 0.94), 0.68, 0.48)
    add_area("Fill", (0.58, 0.48, 0.28), tgt, 12.0, (0.80, 0.88, 1.0), 0.72, 0.52)
    add_area("RimL", (-0.44, -0.46, 0.36), tgt, 56.0, (0.76, 0.88, 1.0), 0.08, 0.72)
    add_area("RimR", (0.46, -0.42, 0.32), tgt, 48.0, (0.80, 0.90, 1.0), 0.08, 0.66)
    # Angled specular catchlight aimed into the front palmar barrel slots to sparkle lead screws & brass keys
    add_area("SlotCatchlight", (0.18, 0.44, 0.11), (-0.005, 0.005, 0.060), 26.0, (1.0, 0.93, 0.82), 0.26, 0.20)
    add_area("Top", (0.0, 0.06, 0.86), tgt, 20.0, (0.92, 0.95, 1.0), 0.46, 0.36)


# ------------------------------------------------------------------ Explode Plan (Tightly Framed)


def build_explode_plan(info):
    ctr = {n: info[n]["ctr"] for n in info}
    off, delay = {}, {}

    def put(name, vec, d):
        off[name] = np.array(vec, dtype=np.float64)
        delay[name] = float(d)

    put("palm_frame", (0, 0, 0), 0.0)
    fan_x = {"index": -8.0, "middle": -2.5, "ring": 2.5, "pinky": 8.0}
    pin_dir = {"index": -1.0, "middle": -1.0, "ring": 1.0, "pinky": 1.0}
    for f in FINGERS:
        u = ctr[f"{f}_distal"] - ctr[f"{f}_proximal"]
        u /= np.linalg.norm(u)
        pal = ctr[f"{f}_pad"] - ctr[f"{f}_distal"]
        pal /= np.linalg.norm(pal)
        fx = np.array([fan_x[f], 0.0, 0.0])
        put(f"{f}_link1", u * 26 + np.array([-16.0, 13.0, 0.0]) + fx, 0.04)
        put(f"{f}_link2", u * 26 + np.array([16.0, 13.0, 0.0]) + fx, 0.06)
        put(f"{f}_pad", u * 66 + pal * 10 + fx, 0.0)
        put(f"{f}_proximal", u * 16 + fx, 0.12)
        put(f"{f}_middle", u * 35 + fx, 0.08)
        put(f"{f}_distal", u * 54 + fx, 0.04)
        for name in info:
            if name.startswith(f + "_pins__"):
                put(name, u * 36 + np.array([pin_dir[f] * 44.0, 6.0, 0.0]) + fx, 0.07)

    palm_c = ctr["palm_frame"]
    rt = ctr["thumb_distal"] - palm_c
    rt /= np.linalg.norm(rt)
    tt = ctr["thumb_distal"] - ctr["thumb_cmc_yoke"]
    tt /= np.linalg.norm(tt)
    side = np.cross(rt, tt)
    side /= np.linalg.norm(side)
    tpad = ctr["thumb_pad"] - ctr["thumb_distal"]
    tpad /= np.linalg.norm(tpad)

    put("thumb_cmc_housing", rt * 12, 0.06)
    put("thumb_cmc_yoke", rt * 28, 0.10)
    put("thumb_proximal", rt * 46, 0.14)
    put("thumb_distal", rt * 66, 0.18)
    put("thumb_pad", rt * 82 + tpad * 10, 0.18)
    put("thumb_link1", rt * 36 + side * 18, 0.08)
    for name in info:
        if name.startswith("thumb_pins__"):
            put(name, rt * 54 + side * 22, 0.15)

    # Upgraded 7-body slotted lead-screw actuator explosion (axial + palmar fan)
    for i in range(1, 5):
        h = f"actuator_{i}_housing"
        dx = ctr[h][0]
        put(h, (0.28 * dx, 42.0, -34.0), 0.18)
        put(f"actuator_{i}_collar", (0.28 * dx, 42.0, -16.0), 0.15)
        put(f"actuator_{i}_screw", (0.28 * dx, 24.0, -24.0), 0.14)
        put(f"actuator_{i}_nut", (0.28 * dx, 58.0, -6.0), 0.11)
        put(f"actuator_{i}_slider_rod", (0.28 * dx, 42.0, 8.0), 0.09)
        put(f"actuator_{i}_jam_nut", (0.28 * dx, 42.0, 18.0), 0.06)
        put(f"actuator_{i}_clevis", (0.28 * dx, 42.0, 26.0), 0.04)

    for name in info:
        if name.startswith("actuator_pins__"):
            put(name, (0.0, -12.0, -44.0), 0.22)

    return off, delay


# ------------------------------------------------------------------ 15.5s Seamless-Loop Choreography


def eval_pose_at_time(t: float) -> np.ndarray:
    """Strict ROM caps: Index/Middle/Ring <= 75 deg, Pinky <= 70 deg; thumb closes last & opens first."""
    # 0.00 - 0.20 s: Instant Pose 1 Open hook
    if t < 0.20:
        return POSE1_OPEN.copy()

    # 0.20 - 2.20 s: Simultaneous Power Grasp (thumb phased close-last, open-first)
    if t < 2.20:
        p = POSE1_OPEN.copy()
        # Fingers: 0.20 -> 0.85 close, hold -> 1.40, open 1.40 -> 2.05
        if t < 0.85:
            uf = ease_io((t - 0.20) / 0.65)
        elif t < 1.40:
            uf = 1.0
        elif t < 2.05:
            uf = 1.0 - ease_io((t - 1.40) / 0.65)
        else:
            uf = 0.0
        # Thumb: 0.35 -> 0.95 close (last), hold -> 1.30, open 1.30 -> 1.90 (first)
        if t < 0.35:
            ut = 0.0
        elif t < 0.95:
            ut = ease_io((t - 0.35) / 0.60)
        elif t < 1.30:
            ut = 1.0
        elif t < 1.90:
            ut = 1.0 - ease_io((t - 1.30) / 0.60)
        else:
            ut = 0.0
        p[:4] = lerp(POSE1_OPEN[:4], POSE3_GRASP_65[:4], uf)
        p[4:] = lerp(POSE1_OPEN[4:], POSE3_GRASP_65[4:], ut)
        return p

    # 2.20 - 6.60 s: Hero Macro Exposed Lead-Screw Wave Cascade
    if t < 6.60:
        p = POSE1_OPEN.copy()
        # Wave Close (2.35 -> 4.15): pinky -> ring -> middle -> index -> thumb (~0.15s offset)
        # Hold (4.15 -> 4.60)
        # Reverse Wave Open (4.60 -> 6.40): thumb -> index -> middle -> ring -> pinky (1.80s smooth unroll)
        close_order = [3, 2, 1, 0, 4]
        for rank, idx in enumerate(close_order):
            tc0 = 2.35 + rank * 0.22
            tc1 = tc0 + 0.92
            to0 = 4.60 + (4 - rank) * 0.22
            to1 = to0 + 0.92
            if t < tc0:
                u = 0.0
            elif t < tc1:
                u = ease_io((t - tc0) / (tc1 - tc0))
            elif t < to0:
                u = 1.0
            elif t < to1:
                u = 1.0 - ease_io((t - to0) / (to1 - to0))
            else:
                u = 0.0
            if idx < 4:
                p[idx] = lerp(POSE1_OPEN[idx], POSE3_WAVE_CLOSE[idx], u)
            else:
                p[4:] = lerp(POSE1_OPEN[4:], POSE3_WAVE_CLOSE[4:], u)
        return p

    # 6.60 - 9.80 s: 90-deg Side Profile Precision Pinch
    if t < 9.80:
        ready = np.array([5.0, 12.0, 20.0, 28.0, 65.0, 5.0])
        if t < 7.35:
            return lerp(POSE1_OPEN, ready, ease_io((t - 6.60) / 0.75))
        elif t < 8.15:
            return lerp(ready, POSE2_PINCH, ease_io((t - 7.35) / 0.80))
        elif t < 8.95:
            return POSE2_PINCH.copy()
        return lerp(POSE2_PINCH, POSE1_OPEN, ease_io((t - 8.95) / 0.85))

    # 9.80 - 11.80 s: Angled 3/4 Thumbs-Up (thumb upright [80, 5], fingers [70, 70, 70, 65])
    if t < 11.80:
        if t < 10.50:
            u = ease_io((t - 9.80) / 0.70)
        elif t < 11.20:
            u = 1.0
        else:
            u = 1.0 - ease_io((t - 11.20) / 0.60)
        return lerp(POSE1_OPEN, POSE4_THUMBS_UP, u)

    # 11.80 - 15.50 s: Exploded Assembly & Reassembly -> Loop-Closure Hold
    return POSE1_OPEN.copy()


def eval_explode_factor(t: float, delay_s: float) -> float:
    e0, e_dur = 11.90, 0.96
    r0, r_dur = 13.60, 1.15
    if t < e0 + delay_s:
        return 0.0
    if t < r0:
        return ease_io((t - (e0 + delay_s)) / e_dur)
    rd = 0.22 - min(0.22, delay_s)
    if t < r0 + rd:
        return 1.0
    return max(0.0, 1.0 - ease_snap((t - (r0 + rd)) / r_dur))


def eval_camera_at_time(t: float):
    """Smooth continuous camera arcs returning seamlessly to frame 0 at t=15.00..15.50 s."""
    C_HAND = np.array([-4.0, 15.0, 95.0])
    C_MACRO_LS = np.array([-4.0, 8.0, 76.0])
    C_PINCH = np.array([-32.0, 48.0, 94.0])
    C_EXPLODE = np.array([-4.0, 16.0, 96.0])

    # 0.00 - 2.20 s: Palmar 3/4 establishing + Power Grasp
    if t < 2.20:
        u = ease_io(t / 2.20)
        return lerp(-24.0, -18.0, u), lerp(11.0, 12.0, u), lerp(580.0, 560.0, u), C_HAND, 85.0, 5.6

    # 2.20 - 6.60 s: Dolly-in to Hero Macro Exposed Lead-Screw Wave
    if t < 6.60:
        if t < 2.75:
            u = ease_io((t - 2.20) / 0.55)
            return lerp(-18.0, -22.0, u), lerp(12.0, 12.0, u), lerp(560.0, 345.0, u), lerp(C_HAND, C_MACRO_LS, u), lerp(85.0, 95.0, u), lerp(5.6, 7.1, u)
        u = ease_io((t - 2.75) / 3.85)
        return lerp(-22.0, -8.0, u), lerp(12.0, 10.0, u), lerp(345.0, 355.0, u), C_MACRO_LS, 95.0, 7.1

    # 6.60 - 9.80 s: Orbit to 90-deg radial (-X) Precision Pinch Macro
    if t < 9.80:
        if t < 7.35:
            u = ease_io((t - 6.60) / 0.75)
            return lerp(-8.0, -88.0, u), lerp(10.0, 8.0, u), lerp(355.0, 335.0, u), lerp(C_MACRO_LS, C_PINCH, u), 95.0, lerp(7.1, 5.0, u)
        if t < 8.95:
            u = ease_io((t - 7.35) / 1.60)
            return lerp(-88.0, -84.0, u), lerp(8.0, 9.0, u), lerp(335.0, 325.0, u), C_PINCH, 95.0, 5.0
        u = ease_io((t - 8.95) / 0.85)
        return lerp(-84.0, -52.0, u), lerp(9.0, 12.0, u), lerp(325.0, 540.0, u), lerp(C_PINCH, C_HAND, u), lerp(95.0, 85.0, u), lerp(5.0, 5.6, u)

    # 9.80 - 11.80 s: Angled Radial 3/4 Thumbs-Up
    if t < 11.80:
        u = ease_io((t - 9.80) / 2.00)
        return lerp(-52.0, -34.0, u), lerp(12.0, 13.0, u), lerp(540.0, 560.0, u), C_HAND, 85.0, 6.3

    # 11.80 - 15.00 s: Tightly Framed Exploded Assembly (~75-80% height) & return to exact frame 0
    if t < 15.00:
        if t < 12.35:
            u = ease_io((t - 11.80) / 0.55)
            return lerp(-34.0, -28.0, u), lerp(13.0, 14.0, u), lerp(560.0, 580.0, u), lerp(C_HAND, C_EXPLODE, u), lerp(85.0, 55.0, u), lerp(6.3, 8.0, u)
        if t < 13.60:
            u = ease_io((t - 12.35) / 1.25)
            return lerp(-28.0, -14.0, u), lerp(14.0, 15.0, u), lerp(580.0, 630.0, u), C_EXPLODE, 55.0, 8.0
        u = ease_io((t - 13.60) / 1.40)
        return lerp(-14.0, -24.0, u), lerp(15.0, 11.0, u), lerp(630.0, 580.0, u), lerp(C_EXPLODE, C_HAND, u), lerp(55.0, 85.0, u), lerp(8.0, 5.6, u)

    # 15.00 - 15.50 s: Exact Loop-Closure Hold matching t = 0.00 s
    return -24.0, 11.0, 580.0, C_HAND, 85.0, 5.6


def bake_animation(sc, objects, info, off, delay, pin_base_centroids):
    cam_data = bpy.data.cameras.new("FilmCam")
    cam_data.sensor_width = SENSOR
    cam_data.sensor_fit = "AUTO"
    cam_data.clip_start = 0.02
    cam_data.clip_end = 30.0
    cam_data.dof.use_dof = True
    cam = bpy.data.objects.new("FilmCam", cam_data)
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.rotation_mode = "QUATERNION"

    bpy.context.preferences.edit.keyframe_new_interpolation_type = "LINEAR"
    for o in objects.values():
        o["ob"].rotation_mode = "QUATERNION"

    t0 = time.time()
    prev_cam_q = None
    prev_obj_q = {}

    for f in range(1, N_FRAMES + 1):
        t = (f - 1) / FPS
        az, el, r_mm, tgt_mm, lens, fstop = eval_camera_at_time(t)
        d = look_vec(az, el)
        pos = Vector((tgt_mm + r_mm * d) * 0.001)
        tgt = Vector(tgt_mm * 0.001)
        cq = (tgt - pos).to_track_quat("-Z", "Y")
        if prev_cam_q is not None and cq.dot(prev_cam_q) < 0:
            cq.negate()
        prev_cam_q = cq.copy()
        cam.location = pos
        cam.rotation_quaternion = cq
        cam.keyframe_insert("location", frame=f)
        cam.keyframe_insert("rotation_quaternion", frame=f)
        cam_data.lens = float(lens)
        cam_data.dof.focus_distance = float((tgt - pos).length)
        cam_data.dof.aperture_fstop = float(fstop)
        cam_data.keyframe_insert("lens", frame=f)
        cam_data.keyframe_insert("dof.focus_distance", frame=f)
        cam_data.keyframe_insert("dof.aperture_fstop", frame=f)

        pose = eval_pose_at_time(t)
        body_M, pin_M = kin.solve_pose(pose, pin_base_centroids, leadscrew=True)

        for name, o in objects.items():
            if o["kind"] == "pin":
                M = pin_M[o["body"]][o["pin_idx"]]
            else:
                M = body_M[o["body"]]
            ef = eval_explode_factor(t, delay[name])
            loc = Vector((M[:3, 3] + off[name] * ef) * 0.001)
            q = quat_from_mat3(M[:3, :3])
            if name in prev_obj_q and q.dot(prev_obj_q[name]) < 0:
                q.negate()
            prev_obj_q[name] = q.copy()
            ob = o["ob"]
            ob.location = loc
            ob.rotation_quaternion = q
            ob.keyframe_insert("location", frame=f)
            ob.keyframe_insert("rotation_quaternion", frame=f)

        if f % 150 == 0 or f == N_FRAMES:
            print(f"  baked frame {f}/{N_FRAMES} ({time.time() - t0:.1f}s)", flush=True)


def main():
    t0 = time.time()
    sc = setup_scene()
    build_world_and_lights(sc)
    objects, info, pin_base_centroids = build_geometry()
    off, delay = build_explode_plan(info)
    bake_animation(sc, objects, info, off, delay, pin_base_centroids)

    BUILD.mkdir(parents=True, exist_ok=True)
    out = BUILD / "hand_film_revC_v2.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(out))
    print(f"Saved {out} ({out.stat().st_size / 1e6:.1f} MB) in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
