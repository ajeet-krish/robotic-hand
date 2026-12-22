#!/usr/bin/env python3
"""Build the 24-second (1080x1080 1:1 @ 30 fps) Rev C Apple Pro Studio x Stark Tech Cycles scene.

No audio, no FEA overlay, no text overlays — pure Rev C CAD mechanical showcase
featuring unrestricted 75-deg curl, exposed TiN gold clevis forks, and shortened pinky barrel.

Run:
  blender -b --python animation/scripts/build_film_revC.py

Inputs:
  animation/assets/geo/hand_revC_open.glb
  animation/scripts/kinematics.py

Output:
  animation/build/hand_film_revC.blend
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
DURATION = 24.0
N_FRAMES = int(round(DURATION * FPS))  # 720
RES_X, RES_Y = 1080, 1080
SENSOR = 36.0

POSE1_OPEN = np.array([5.0, 5.0, 5.0, 5.0, 80.0, 5.0])
POSE2_READY = np.array([5.0, 12.0, 20.0, 28.0, 65.0, 5.0])
POSE2_PINCH = np.array([72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485])
POSE3_GRASP_70 = np.array([70.0, 70.0, 70.0, 70.0, 45.0, -10.0])
POSE3_WAVE_75 = np.array([75.0, 75.0, 75.0, 75.0, 45.0, -10.0])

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

    sc.cycles.samples = 32
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.adaptive_threshold = 0.03
    sc.cycles.use_denoising = True
    if hasattr(sc.cycles, "denoiser"):
        try:
            sc.cycles.denoiser = "OPENIMAGEDENOISE"
        except Exception:
            pass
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


# ------------------------------------------------------------------ Materials (Darker Gunmetal Titanium & TiN Gold)


def make_metal_material(
    name: str,
    base: tuple,
    metallic: float,
    roughness: float,
    coat: float = 0.0,
    sheen: float = 0.0,
    bump: float = 0.0,
    bump_scale: float = 1000.0,
    bevel_r: float = 0.00025,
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
    ti_gunmetal = make_metal_material(
        "Titanium_DarkGunmetal",
        base=(0.145, 0.160, 0.185),
        metallic=0.96,
        roughness=0.28,
        coat=0.08,
        bump=0.025,
        bump_scale=1200.0,
        bevel_r=0.00032,
    )
    obsidian_anod = make_metal_material(
        "Obsidian_Anodized",
        base=(0.035, 0.040, 0.050),
        metallic=0.86,
        roughness=0.36,
        coat=0.12,
        bump=0.030,
        bump_scale=1000.0,
        bevel_r=0.00024,
    )
    tin_gold = make_metal_material(
        "TiN_Gold",
        base=(0.78, 0.58, 0.23),
        metallic=1.0,
        roughness=0.20,
        coat=0.12,
        bump=0.018,
        bump_scale=1400.0,
        bevel_r=0.00018,
    )
    elastomer = make_metal_material(
        "Obsidian_Elastomer",
        base=(0.022, 0.025, 0.030),
        metallic=0.0,
        roughness=0.65,
        sheen=0.25,
        bump=0.045,
        bump_scale=600.0,
        bevel_r=0.00015,
    )
    return {
        "Al 7075-T6 Satin": ti_gunmetal,
        "Anodized 7075 Dark Gray": obsidian_anod,
        "17-4PH Steel": tin_gold,
        "Silicone Elastomer": elastomer,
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
    glb = read_glb_with_mats(GEO / "hand_revC_open.glb")
    mats = build_materials()
    objects = {}
    info = {}
    pin_base_centroids = {}

    for body, (V, T, matname) in glb.items():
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

    print(f"Built {len(objects)} Rev C Blender mesh objects (39 bodies + 40 pins)")
    return objects, info, pin_base_centroids


# ------------------------------------------------------------------ World & Studio Lights


def build_world_and_lights(sc):
    world = bpy.data.worlds.new("AppleProStudioRevC")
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
    add_area("Key", (-0.48, 0.58, 0.56), tgt, 44.0, (1.0, 0.97, 0.94), 0.68, 0.48)
    add_area("Fill", (0.58, 0.48, 0.28), tgt, 11.0, (0.80, 0.88, 1.0), 0.72, 0.52)
    add_area("RimL", (-0.44, -0.46, 0.36), tgt, 56.0, (0.76, 0.88, 1.0), 0.08, 0.72)
    add_area("RimR", (0.46, -0.42, 0.32), tgt, 48.0, (0.80, 0.90, 1.0), 0.08, 0.66)
    # Warm gold accent aimed at the exposed Rev C palmar knuckle deck & forks
    add_area("GoldAccent", (0.30, 0.46, 0.14), (-0.005, 0.012, 0.092), 24.0, (1.0, 0.86, 0.66), 0.36, 0.28)
    add_area("Top", (0.0, 0.06, 0.86), tgt, 20.0, (0.92, 0.95, 1.0), 0.46, 0.36)


# ------------------------------------------------------------------ Explode Plan


def build_explode_plan(info):
    ctr = {n: info[n]["ctr"] for n in info}
    off, delay = {}, {}

    def put(name, vec, d):
        off[name] = np.array(vec, dtype=np.float64)
        delay[name] = float(d)

    put("palm_frame", (0, 0, 0), 0.0)
    fan_x = {"index": -10.0, "middle": -3.5, "ring": 3.5, "pinky": 10.0}
    pin_dir = {"index": -1.0, "middle": -1.0, "ring": 1.0, "pinky": 1.0}
    for f in FINGERS:
        u = ctr[f"{f}_distal"] - ctr[f"{f}_proximal"]
        u /= np.linalg.norm(u)
        pal = ctr[f"{f}_pad"] - ctr[f"{f}_distal"]
        pal /= np.linalg.norm(pal)
        fx = np.array([fan_x[f], 0.0, 0.0])
        put(f"{f}_link1", u * 32 + np.array([-20.0, 16.0, 0.0]) + fx, 0.04)
        put(f"{f}_link2", u * 32 + np.array([20.0, 16.0, 0.0]) + fx, 0.06)
        put(f"{f}_pad", u * 84 + pal * 12 + fx, 0.0)
        put(f"{f}_proximal", u * 20 + fx, 0.12)
        put(f"{f}_middle", u * 44 + fx, 0.08)
        put(f"{f}_distal", u * 68 + fx, 0.04)
        for name in info:
            if name.startswith(f + "_pins__"):
                put(name, u * 45 + np.array([pin_dir[f] * 54.0, 8.0, 0.0]) + fx, 0.07)

    palm_c = ctr["palm_frame"]
    rt = ctr["thumb_distal"] - palm_c
    rt /= np.linalg.norm(rt)
    tt = ctr["thumb_distal"] - ctr["thumb_cmc_yoke"]
    tt /= np.linalg.norm(tt)
    side = np.cross(rt, tt)
    side /= np.linalg.norm(side)
    tpad = ctr["thumb_pad"] - ctr["thumb_distal"]
    tpad /= np.linalg.norm(tpad)

    put("thumb_cmc_housing", rt * 14, 0.06)
    put("thumb_cmc_yoke", rt * 34, 0.10)
    put("thumb_proximal", rt * 56, 0.14)
    put("thumb_distal", rt * 82, 0.18)
    put("thumb_pad", rt * 102 + tpad * 12, 0.18)
    put("thumb_link1", rt * 44 + side * 22, 0.08)
    for name in info:
        if name.startswith("thumb_pins__"):
            put(name, rt * 66 + side * 26, 0.15)

    for i in range(1, 5):
        b = f"actuator_{i}_barrel"
        r = f"actuator_{i}_rod"
        dx = ctr[b][0]
        put(b, (0.35 * dx, 54.0, -38.0), 0.18)
        put(r, (0.35 * dx, 54.0, 14.0), 0.10)
    for name in info:
        if name.startswith("actuator_pins__"):
            put(name, (0.0, -14.0, -54.0), 0.24)

    return off, delay


# ------------------------------------------------------------------ 5-Shot Rev C Choreography (24 s, 1:1)


def eval_pose_at_time(t: float) -> np.ndarray:
    # Shot 1 (0.0 - 3.5 s): Pose 1 Open
    if t < 3.5:
        return POSE1_OPEN.copy()

    # Shot 2 (3.5 - 9.0 s): Unrestricted 75-deg sequential wave close & reverse wave open
    if t < 9.0:
        p = POSE1_OPEN.copy()
        close_order = [3, 2, 1, 0, 4]  # pinky -> ring -> middle -> index -> thumb
        for rank, idx in enumerate(close_order):
            tc0 = 3.70 + rank * 0.30
            tc1 = tc0 + 0.65
            to0 = 6.30 + (4 - rank) * 0.30
            to1 = to0 + 0.65
            if t < tc1:
                u = ease_io((t - tc0) / (tc1 - tc0))
            elif t < to0:
                u = 1.0
            else:
                u = 1.0 - ease_io((t - to0) / (to1 - to0))
            if idx < 4:
                p[idx] = lerp(POSE1_OPEN[idx], POSE3_WAVE_75[idx], u)
            else:
                p[4] = lerp(POSE1_OPEN[4], POSE3_WAVE_75[4], u)
                p[5] = lerp(POSE1_OPEN[5], POSE3_WAVE_75[5], u)
        return p

    # Shot 3 (9.0 - 13.0 s): Simultaneous 70-deg Power Grasp (9.3->10.3 close, hold 1s, open 11.3->12.6)
    if t < 13.0:
        if t < 10.3:
            u = ease_io((t - 9.3) / 1.0)
        elif t < 11.3:
            u = 1.0
        else:
            u = 1.0 - ease_io((t - 11.3) / 1.3)
        return lerp(POSE1_OPEN, POSE3_GRASP_70, u)

    # Shot 4 (13.0 - 17.5 s): Ready stance (13.0->14.0) -> Slow-mo 4.00 mm Pinch (14.0->15.6) -> Hold (15.6->17.5)
    if t < 17.5:
        if t < 14.0:
            return lerp(POSE1_OPEN, POSE2_READY, ease_io((t - 13.0) / 1.0))
        elif t < 15.6:
            return lerp(POSE2_READY, POSE2_PINCH, ease_io((t - 14.0) / 1.6))
        return POSE2_PINCH.copy()

    # Shot 5 (17.5 - 24.0 s): Return to Pose 1 Open (17.5->18.2), then explode/reassemble/hero hold
    if t < 18.2:
        return lerp(POSE2_PINCH, POSE1_OPEN, ease_io((t - 17.5) / 0.7))
    return POSE1_OPEN.copy()


def eval_explode_factor(t: float, delay_s: float) -> float:
    e0, e_dur = 18.20, 1.25
    r0, r_dur = 20.90, 1.10
    if t < e0 + delay_s:
        return 0.0
    if t < r0:
        return ease_io((t - (e0 + delay_s)) / e_dur)
    rd = 0.24 - delay_s
    if t < r0 + rd:
        return 1.0
    return max(0.0, 1.0 - ease_snap((t - (r0 + rd)) / r_dur))


def eval_camera_at_time(t: float):
    """Calibrated for 1080x1080 (1:1 square) framing."""
    C_HAND = np.array([-4.0, 15.0, 95.0])
    C_MACRO = np.array([-8.0, 12.0, 88.0])
    C_PINCH = np.array([-32.0, 48.0, 94.0])
    C_EXPLODE = np.array([-4.0, 18.0, 98.0])

    # Shot 1 (0.0 - 3.5 s): Dark silhouette reveal
    if t < 3.5:
        u = ease_io(t / 3.5)
        return lerp(-28.0, -12.0, u), lerp(12.0, 10.0, u), lerp(560.0, 620.0, u), C_HAND, 85.0, 5.6

    # Shot 2 (3.5 - 9.0 s): Macro exposed knuckle deck & 75-deg wave
    if t < 9.0:
        u = ease_io((t - 3.5) / 5.5)
        return lerp(-34.0, -16.0, u), lerp(15.0, 12.0, u), lerp(360.0, 375.0, u), C_MACRO, 95.0, 7.1

    # Shot 3 (9.0 - 13.0 s): 70-deg Power Grasp hero orbit (tighter 1:1 fill)
    if t < 13.0:
        u = ease_io((t - 9.0) / 4.0)
        return lerp(18.0, -24.0, u), lerp(14.0, 11.0, u), 530.0, C_HAND, 85.0, 6.3

    # Shot 4 (13.0 - 17.5 s): Radial side profile (-X) macro 4.00 mm pinch
    if t < 17.5:
        if t < 14.2:
            u = ease_io((t - 13.0) / 1.2)
            return lerp(-38.0, -88.0, u), lerp(11.0, 8.0, u), lerp(540.0, 340.0, u), lerp(C_HAND, C_PINCH, u), lerp(85.0, 95.0, u), lerp(5.6, 4.5, u)
        u = ease_io((t - 14.2) / 3.3)
        return lerp(-88.0, -84.0, u), lerp(8.0, 9.0, u), lerp(340.0, 325.0, u), C_PINCH, 95.0, 4.5

    # Shot 5 (17.5 - 24.0 s): Stark magnetic explode -> snap-reassemble -> hero hold
    u = ease_io((t - 17.5) / 6.5)
    if t < 21.0:
        r_val = lerp(620.0, 780.0, ease_io((t - 17.5) / 3.5))
    else:
        r_val = lerp(780.0, 590.0, ease_io((t - 21.0) / 3.0))
    return lerp(-26.0, 14.0, u), lerp(15.0, 11.0, u), r_val, C_EXPLODE, 52.0, 8.0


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
        body_M, pin_M = kin.solve_pose(pose, pin_base_centroids)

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

        if f % 180 == 0 or f == N_FRAMES:
            print(f"  baked frame {f}/{N_FRAMES} ({time.time() - t0:.1f}s)", flush=True)


def main():
    t0 = time.time()
    sc = setup_scene()
    build_world_and_lights(sc)
    objects, info, pin_base_centroids = build_geometry()
    off, delay = build_explode_plan(info)
    bake_animation(sc, objects, info, off, delay, pin_base_centroids)

    BUILD.mkdir(parents=True, exist_ok=True)
    out = BUILD / "hand_film_revC.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(out))
    print(f"Saved {out} ({out.stat().st_size / 1e6:.1f} MB) in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
