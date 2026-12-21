#!/usr/bin/env python3
"""Build the 34-second (1080p @ 60 fps) Apple Pro Studio x Stark Tech Cycles scene.

Run:
  blender -b --python animation/scripts/build_film.py

Inputs:
  animation/assets/geo/hand_open.glb
  animation/assets/geo/fea_pinch40_surface.npz
  animation/scripts/kinematics.py

Output:
  animation/build/hand_film.blend
"""

import math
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
DURATION = 34.0
N_FRAMES = int(round(DURATION * FPS))  # 1020
RES_X, RES_Y = 1920, 1080
SENSOR = 36.0

POSE1_OPEN = np.array([5.0, 5.0, 5.0, 5.0, 80.0, 5.0])
POSE2_PINCH = np.array([72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485])
POSE2_READY = np.array([5.0, 12.0, 20.0, 28.0, 65.0, 5.0])
POSE3_GRASP = np.array([60.0, 60.0, 60.0, 60.0, 45.0, -10.0])

FINGERS = ("index", "middle", "ring", "pinky")
PIN_BODIES = kin.PIN_BODIES


# ------------------------------------------------------------------ Math helpers


def ease_io(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return 4.0 * x * x * x if x < 0.5 else 1.0 - ((-2.0 * x + 2.0) ** 3) / 2.0


def ease_snap(x: float) -> float:
    """Crisp magnetic snap-in curve (fast acceleration, decisive settle)."""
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

    # Enable Metal GPU if available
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


# ------------------------------------------------------------------ Materials (Titanium & TiN Gold)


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

    # Normal chain: subtle micro-bead-blast bump -> Bevel node for crisp CNC edge catchlights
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
    # Mapped from GLB material names -> Titanium & TiN Gold palette
    return {
        "Al 7075-T6 Satin": make_metal_material(
            "Titanium_BeadBlasted",
            base=(0.24, 0.26, 0.295),
            metallic=0.96,
            roughness=0.29,
            coat=0.08,
            bump=0.025,
            bump_scale=1200.0,
            bevel_r=0.00032,
        ),
        "Anodized 7075 Dark Gray": make_metal_material(
            "Obsidian_Anodized",
            base=(0.045, 0.050, 0.062),
            metallic=0.86,
            roughness=0.36,
            coat=0.12,
            bump=0.030,
            bump_scale=1000.0,
            bevel_r=0.00024,
        ),
        "17-4PH Steel": make_metal_material(
            "TiN_Gold",
            base=(0.76, 0.56, 0.23),
            metallic=1.0,
            roughness=0.21,
            coat=0.10,
            bump=0.018,
            bump_scale=1400.0,
            bevel_r=0.00018,
        ),
        "Silicone Elastomer": make_metal_material(
            "Obsidian_Elastomer",
            base=(0.025, 0.028, 0.034),
            metallic=0.0,
            roughness=0.64,
            sheen=0.25,
            bump=0.045,
            bump_scale=600.0,
            bevel_r=0.00015,
        ),
    }


# ------------------------------------------------------------------ Geometry & FEA Mesh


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
    """Return {body_name: (verts_mm, tris, mat_name)}."""
    import json, struct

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
    glb = read_glb_with_mats(GEO / "hand_open.glb")
    mats = build_materials()
    objects = {}
    info = {}
    pin_base_centroids = {}

    for body, (V, T, matname) in glb.items():
        mat = mats[matname]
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

    print(f"Built {len(objects)} Blender mesh objects (39 bodies + 40 pins)")
    return objects, info, pin_base_centroids


def build_fea_hologram(sc):
    npz = np.load(GEO / "fea_pinch40_surface.npz")
    verts = npz["verts"].astype(np.float64)
    tris = npz["tris"].astype(np.int64)
    vm_mpa = npz["vm_mpa"].astype(np.float32)

    me = bpy.data.meshes.new("FEA_Hologram_Mesh")
    me.from_pydata(verts.tolist(), [], tris.tolist())
    me.validate(verbose=False)
    me.update()
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))

    attr = me.attributes.new(name="vm_mpa", type="FLOAT", domain="POINT")
    attr.data.foreach_set("value", vm_mpa.tolist())

    # Holographic Stark-tech shader
    mat = bpy.data.materials.new("FEA_Hologram_Mat")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    mix_alpha = nt.nodes.new("ShaderNodeMixShader")
    transp = nt.nodes.new("ShaderNodeBsdfTransparent")
    emis = nt.nodes.new("ShaderNodeEmission")
    out.location = (700, 0)
    mix_alpha.location = (480, 0)
    transp.location = (220, 120)
    emis.location = (220, -80)
    nt.links.new(mix_alpha.outputs[0], out.inputs[0])
    nt.links.new(transp.outputs[0], mix_alpha.inputs[1])
    nt.links.new(emis.outputs[0], mix_alpha.inputs[2])

    # Attribute vm_mpa -> normalized [0, 90 MPa] -> Stark color ramp
    attr_node = nt.nodes.new("ShaderNodeAttribute")
    attr_node.attribute_name = "vm_mpa"
    attr_node.location = (-520, 100)

    map_r = nt.nodes.new("ShaderNodeMapRange")
    map_r.inputs["From Min"].default_value = 0.0
    map_r.inputs["From Max"].default_value = 42.0
    map_r.clamp = True
    map_r.location = (-320, 100)
    nt.links.new(attr_node.outputs["Fac"], map_r.inputs["Value"])

    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.location = (-100, 100)
    cr = ramp.color_ramp
    cr.elements[0].position = 0.0
    cr.elements[0].color = (0.00, 0.22, 0.42, 1.0)  # deep cyan
    cr.elements[1].position = 1.0
    cr.elements[1].color = (1.00, 0.16, 0.10, 1.0)  # crimson peak
    e1 = cr.elements.new(0.28)
    e1.color = (0.00, 0.85, 1.00, 1.0)  # electric cyan
    e2 = cr.elements.new(0.62)
    e2.color = (1.00, 0.72, 0.05, 1.0)  # TiN gold
    nt.links.new(map_r.outputs["Result"], ramp.inputs["Fac"])

    # ScanZ animated wipe mask (World Z)
    geom = nt.nodes.new("ShaderNodeNewGeometry")
    geom.location = (-720, -220)
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    sep.location = (-520, -220)
    nt.links.new(geom.outputs["Position"], sep.inputs["Vector"])

    scan_z = nt.nodes.new("ShaderNodeValue")
    scan_z.name = "ScanZ"
    scan_z.outputs[0].default_value = 0.22
    scan_z.location = (-520, -380)

    holo_fade = nt.nodes.new("ShaderNodeValue")
    holo_fade.name = "HoloFade"
    holo_fade.outputs[0].default_value = 1.0
    holo_fade.location = (-100, -420)

    # Mask: visible where Position.Z <= ScanZ (soft 12mm edge)
    sub = nt.nodes.new("ShaderNodeMath")
    sub.operation = "SUBTRACT"
    sub.location = (-320, -260)
    nt.links.new(scan_z.outputs[0], sub.inputs[0])
    nt.links.new(sep.outputs["Z"], sub.inputs[1])

    wipe = nt.nodes.new("ShaderNodeMapRange")
    wipe.inputs["From Min"].default_value = 0.0
    wipe.inputs["From Max"].default_value = 0.015
    wipe.clamp = True
    wipe.location = (-140, -260)
    nt.links.new(sub.outputs["Value"], wipe.inputs["Value"])

    # Fresnel edge boost + stress-driven opacity
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.35
    lw.location = (-320, -60)

    op_add = nt.nodes.new("ShaderNodeMath")
    op_add.operation = "MAXIMUM"
    op_add.location = (-100, -80)
    nt.links.new(lw.outputs["Facing"], op_add.inputs[0])
    nt.links.new(map_r.outputs["Result"], op_add.inputs[1])

    op_scale = nt.nodes.new("ShaderNodeMath")
    op_scale.operation = "MULTIPLY"
    op_scale.inputs[1].default_value = 0.90
    op_scale.location = (80, -140)
    nt.links.new(op_add.outputs[0], op_scale.inputs[0])

    op_wipe = nt.nodes.new("ShaderNodeMath")
    op_wipe.operation = "MULTIPLY"
    op_wipe.location = (220, -240)
    nt.links.new(op_scale.outputs[0], op_wipe.inputs[0])
    nt.links.new(wipe.outputs["Result"], op_wipe.inputs[1])

    op_final = nt.nodes.new("ShaderNodeMath")
    op_final.operation = "MULTIPLY"
    op_final.location = (340, -240)
    nt.links.new(op_wipe.outputs[0], op_final.inputs[0])
    nt.links.new(holo_fade.outputs[0], op_final.inputs[1])

    emis.inputs["Strength"].default_value = 4.2
    nt.links.new(ramp.outputs["Color"], emis.inputs["Color"])
    nt.links.new(op_final.outputs[0], mix_alpha.inputs["Fac"])

    me.materials.append(mat)
    ob = bpy.data.objects.new("FEA_Hologram", me)
    sc.collection.objects.link(ob)
    # Displace outward along vertex normals by 0.35 mm to eliminate z-fighting
    disp = ob.modifiers.new(name="NormalOffset", type="DISPLACE")
    disp.mid_level = 0.0
    disp.strength = 0.00035

    # Keyframe visibility & scan wipe for Shot 5 (19.5 .. 25.0 s) scaled to FPS
    def f_at(t_s: float) -> int:
        return max(1, min(N_FRAMES, int(round(t_s * FPS)) + 1))

    f5_0 = f_at(19.5)
    f5_1 = f_at(25.0)
    ob.hide_render = True
    ob.hide_viewport = True
    ob.keyframe_insert("hide_render", frame=1)
    ob.keyframe_insert("hide_render", frame=max(1, f5_0 - 1))
    ob.hide_render = False
    ob.hide_viewport = False
    ob.keyframe_insert("hide_render", frame=f5_0)
    ob.keyframe_insert("hide_render", frame=f5_1)
    ob.hide_render = True
    ob.hide_viewport = True
    ob.keyframe_insert("hide_render", frame=min(N_FRAMES, f5_1 + 1))

    for t_s, zval in [(19.5, -0.01), (20.0, -0.01), (22.33, 0.21), (25.0, 0.21)]:
        scan_z.outputs[0].default_value = zval
        scan_z.outputs[0].keyframe_insert("default_value", frame=f_at(t_s))

    for t_s, fv in [(19.5, 0.0), (20.08, 1.0), (23.83, 1.0), (24.92, 0.0)]:
        holo_fade.outputs[0].default_value = fv
        holo_fade.outputs[0].keyframe_insert("default_value", frame=f_at(t_s))

    return ob


# ------------------------------------------------------------------ World & Studio Lights


def build_world_and_lights(sc):
    world = bpy.data.worlds.new("AppleProStudio")
    world.use_nodes = True
    sc.world = world
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    mix = nt.nodes.new("ShaderNodeMixShader")
    lp = nt.nodes.new("ShaderNodeLightPath")
    bg_cam = nt.nodes.new("ShaderNodeBackground")
    bg_light = nt.nodes.new("ShaderNodeBackground")

    # Camera sees deep obsidian; lights get low ambient so Titanium stays rich dark gunmetal
    bg_cam.inputs["Color"].default_value = (0.004, 0.005, 0.008, 1.0)
    bg_cam.inputs["Strength"].default_value = 1.0
    bg_light.inputs["Color"].default_value = (0.030, 0.036, 0.048, 1.0)
    bg_light.inputs["Strength"].default_value = 0.30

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
    add_area("Fill", (0.58, 0.48, 0.28), tgt, 10.0, (0.80, 0.88, 1.0), 0.72, 0.52)
    add_area("RimL", (-0.44, -0.46, 0.36), tgt, 52.0, (0.76, 0.88, 1.0), 0.08, 0.72)
    add_area("RimR", (0.46, -0.42, 0.32), tgt, 44.0, (0.80, 0.90, 1.0), 0.08, 0.66)
    add_area("GoldAccent", (0.34, 0.42, 0.09), tgt, 18.0, (1.0, 0.86, 0.66), 0.36, 0.26)
    add_area("Top", (0.0, 0.06, 0.86), tgt, 18.0, (0.92, 0.95, 1.0), 0.46, 0.36)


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
                put(name, u * 45 + np.array([pin_dir[f] * 56.0, 8.0, 0.0]) + fx, 0.07)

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
    put("thumb_proximal", rt * 58, 0.14)
    put("thumb_distal", rt * 86, 0.18)
    put("thumb_pad", rt * 108 + tpad * 12, 0.18)
    put("thumb_link1", rt * 44 + side * 22, 0.08)
    for name in info:
        if name.startswith("thumb_pins__"):
            put(name, rt * 68 + side * 26, 0.15)

    for i in range(1, 5):
        b = f"actuator_{i}_barrel"
        r = f"actuator_{i}_rod"
        dx = ctr[b][0]
        put(b, (0.35 * dx, 58.0, -40.0), 0.18)
        put(r, (0.35 * dx, 58.0, 12.0), 0.10)
    for name in info:
        if name.startswith("actuator_pins__"):
            put(name, (0.0, -14.0, -56.0), 0.24)

    return off, delay


# ------------------------------------------------------------------ 7-Shot Choreography & Camera


def eval_pose_at_time(t: float) -> np.ndarray:
    """Return 6-DOF pose vector [index, middle, ring, pinky, thumb_opp, thumb_curl] at time t (s)."""
    # Shot 1 (0.0 - 4.5 s): Pose 1 Open
    if t < 4.5:
        return POSE1_OPEN.copy()

    # Shot 2 (4.5 - 9.5 s): Sequential Wave Close (pinky->ring->middle->index->thumb) & Reverse Wave Open
    if t < 9.5:
        p = POSE1_OPEN.copy()
        # Close cascade: starts at 4.70, 0.35s offset, 0.70s per digit -> full grasp by 6.80, hold until 7.20
        # Open cascade: starts at 7.20 (thumb->index->middle->ring->pinky), 0.32s offset, 0.65s per digit -> open by 9.13
        close_order = [3, 2, 1, 0, 4]  # pinky, ring, middle, index, thumb
        for rank, idx in enumerate(close_order):
            tc0 = 4.70 + rank * 0.35
            tc1 = tc0 + 0.70
            to0 = 7.20 + (4 - rank) * 0.32
            to1 = to0 + 0.65
            if t < tc1:
                u = ease_io((t - tc0) / (tc1 - tc0))
            elif t < to0:
                u = 1.0
            else:
                u = 1.0 - ease_io((t - to0) / (to1 - to0))
            if idx < 4:
                p[idx] = lerp(POSE1_OPEN[idx], POSE3_GRASP[idx], u)
            else:
                p[4] = lerp(POSE1_OPEN[4], POSE3_GRASP[4], u)
                p[5] = lerp(POSE1_OPEN[5], POSE3_GRASP[5], u)
        return p

    # Shot 3 (9.5 - 14.0 s): Simultaneous Power Grasp (9.8 -> 10.9 close, hold to 12.2, open by 13.5)
    if t < 14.0:
        if t < 10.9:
            u = ease_io((t - 9.8) / 1.1)
        elif t < 12.2:
            u = 1.0
        else:
            u = 1.0 - ease_io((t - 12.2) / 1.3)
        return lerp(POSE1_OPEN, POSE3_GRASP, u)

    # Shot 4 (14.0 - 19.5 s): Ready stance (14.0->15.3) -> Slow-mo Precision Pinch (15.3->17.2) -> Hold (17.2->19.5)
    if t < 19.5:
        if t < 15.3:
            return lerp(POSE1_OPEN, POSE2_READY, ease_io((t - 14.0) / 1.3))
        elif t < 17.2:
            return lerp(POSE2_READY, POSE2_PINCH, ease_io((t - 15.3) / 1.9))
        return POSE2_PINCH.copy()

    # Shot 5 (19.5 - 25.0 s): Held Pose 2 Pinch for FEA Hologram Scan
    if t < 25.0:
        return POSE2_PINCH.copy()

    # Shot 6 (25.0 - 31.0 s): Return to Pose 1 Open (25.0->25.9), then explode/reassemble in Pose 1
    if t < 25.9:
        return lerp(POSE2_PINCH, POSE1_OPEN, ease_io((t - 25.0) / 0.9))
    return POSE1_OPEN.copy()


def eval_explode_factor(t: float, delay_s: float) -> float:
    """Explode happens in Shot 6 (25.9 -> 30.7 s)."""
    e0, e_dur = 25.90, 1.35
    r0, r_dur = 28.95, 1.15
    if t < e0 + delay_s:
        return 0.0
    if t < r0:
        return ease_io((t - (e0 + delay_s)) / e_dur)
    rd = 0.24 - delay_s
    if t < r0 + rd:
        return 1.0
    return max(0.0, 1.0 - ease_snap((t - (r0 + rd)) / r_dur))


def eval_camera_at_time(t: float):
    """Return (az_deg, el_deg, r_mm, target_mm, lens_mm, fstop) with smooth per-shot arcs."""
    C_HAND = np.array([-5.0, 15.0, 95.0])
    C_MACRO = np.array([-14.0, 14.0, 96.0])
    C_PINCH = np.array([-32.0, 48.0, 94.0])
    C_EXPLODE = np.array([-5.0, 18.0, 102.0])

    # Shot 1 (0.0 - 4.5): Dark silhouette reveal (full hand framed cleanly)
    if t < 4.5:
        u = ease_io(t / 4.5)
        return lerp(-30.0, -16.0, u), lerp(12.0, 10.0, u), lerp(780.0, 880.0, u), C_HAND, 85.0, 5.6

    # Shot 2 (4.5 - 9.5): Macro 4-bar linkage & actuator window (unobstructed 3/4 oblique)
    if t < 9.5:
        u = ease_io((t - 4.5) / 5.0)
        return lerp(-38.0, -20.0, u), lerp(14.0, 12.0, u), lerp(450.0, 470.0, u), C_MACRO, 95.0, 8.0

    # Shot 3 (9.5 - 14.0): Power grasp hero orbit
    if t < 14.0:
        u = ease_io((t - 9.5) / 4.5)
        return lerp(18.0, -24.0, u), lerp(14.0, 11.0, u), 840.0, C_HAND, 85.0, 6.3

    # Shot 4 (14.0 - 19.5): Radial side profile (-X) macro precision pinch
    if t < 19.5:
        if t < 15.4:
            u = ease_io((t - 14.0) / 1.4)
            return lerp(-35.0, -88.0, u), lerp(11.0, 8.0, u), lerp(680.0, 430.0, u), lerp(C_HAND, C_PINCH, u), lerp(85.0, 95.0, u), lerp(5.6, 4.5, u)
        u = ease_io((t - 15.4) / 4.1)
        return lerp(-88.0, -84.0, u), lerp(8.0, 9.0, u), lerp(430.0, 415.0, u), C_PINCH, 95.0, 4.5

    # Shot 5 (19.5 - 25.0): FEA Hologram scan 3/4 orbit
    if t < 25.0:
        u = ease_io((t - 19.5) / 5.5)
        return lerp(-68.0, -28.0, u), lerp(14.0, 17.0, u), lerp(800.0, 820.0, u), C_HAND, 80.0, 5.6

    # Shot 6 (25.0 - 31.0): Stark magnetic explode & snap-reassemble
    if t < 31.0:
        u = ease_io((t - 25.0) / 6.0)
        return lerp(-28.0, 22.0, u), lerp(16.0, 18.0, u), lerp(740.0, 940.0, min(1.0, u * 1.5)) if u < 0.7 else lerp(940.0, 760.0, (u - 0.7) / 0.3), C_EXPLODE, 50.0, 8.0

    # Shot 7 (31.0 - 34.0): Finale hero push-in
    u = ease_io((t - 31.0) / 3.0)
    return lerp(14.0, 0.0, u), lerp(11.0, 8.5, u), lerp(760.0, 690.0, u), C_HAND, 85.0, 5.6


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
        # Camera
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

        # Hand kinematics + explode offset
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

        if f % 340 == 0 or f == N_FRAMES:
            print(f"  baked frame {f}/{N_FRAMES} ({time.time() - t0:.1f}s)", flush=True)


def main():
    t0 = time.time()
    sc = setup_scene()
    build_world_and_lights(sc)
    objects, info, pin_base_centroids = build_geometry()
    build_fea_hologram(sc)
    off, delay = build_explode_plan(info)
    bake_animation(sc, objects, info, off, delay, pin_base_centroids)

    BUILD.mkdir(parents=True, exist_ok=True)
    out = BUILD / "hand_film.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(out))
    print(f"Saved {out} ({out.stat().st_size / 1e6:.1f} MB) in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
