#!/usr/bin/env python3
"""Build the Blender reveal scene from the exported geometry and solved transforms.

Run:  blender -b --python animation/scripts/build_scene.py

Inputs (all local files, no network):
  animation/assets/geo/hand_open.glb      base open-pose geometry (raw mm)
  animation/assets/geo/transforms.json    solved rigid transforms per schedule key (mm)
  animation/assets/geo/schedule.json      key times + timeline
  animation/assets/env/studio_*.png       lighting + backdrop environments

Output:
  animation/build/hand_reveal.blend
"""

import json
import math
import struct
import sys
import time
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"
GEO = ANIM / "assets" / "geo"
ENV = ANIM / "assets" / "env"
BUILD = ANIM / "build"

FPS = 30
DURATION = 24.0
N_FRAMES = int(round(DURATION * FPS))
RES_X, RES_Y = 1920, 1080
SENSOR = 36.0
FONT_PATH = "/System/Library/Fonts/SFNS.ttf"

PIN_BODIES = (
    "index_pins",
    "middle_pins",
    "ring_pins",
    "pinky_pins",
    "actuator_pins",
    "thumb_pins",
)
FINGERS = ("index", "middle", "ring", "pinky")

# ---------------------------------------------------------------------------- GLB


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
            gltf = json.loads(chunk)
        elif ctype == b"BIN\x00":
            binary = chunk
        off += 8 + clen + ((4 - clen % 4) % 4 if clen % 4 else 0)
    comps = {
        5120: ("i1", 1),
        5121: ("u1", 1),
        5122: ("<i2", 2),
        5123: ("<u2", 2),
        5125: ("<u4", 4),
        5126: ("<f4", 4),
    }
    ncomp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}

    def accessor(idx):
        acc = gltf["accessors"][idx]
        bv = gltf["bufferViews"][acc["bufferView"]]
        dtype, size = comps[acc["componentType"]]
        n = ncomp[acc["type"]]
        start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        arr = np.frombuffer(binary, dtype=dtype, count=acc["count"] * n, offset=start)
        return arr.reshape(acc["count"], n) if n > 1 else arr

    mats = [m.get("name", f"mat{i}") for i, m in enumerate(gltf.get("materials", []))]
    bodies = {}
    for node in gltf["nodes"]:
        if "mesh" not in node:
            continue
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        verts = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        tris = accessor(prim["indices"]).astype(np.int64).reshape(-1, 3)
        mat = mats[prim["material"]] if "material" in prim else mats[0]
        bodies[node["name"]] = {"verts": verts, "tris": tris, "material": mat}
    return bodies


def welded_components(verts, faces, tol=1e-4):
    q = np.round(verts / tol).astype(np.int64)
    _, inv = np.unique(q, axis=0, return_inverse=True)
    wf = inv[faces]
    n = int(wf.max()) + 1
    par = np.arange(n)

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
    out = []
    for g in sorted(set(group.tolist())):
        out.append(faces[group == g])
    return out


# ---------------------------------------------------------------------------- helpers


def pchip_eval(x, y, xi):
    """Monotone cubic Hermite interpolation (Fritsch-Carlson), numpy only.

    x: (n,) increasing; y: (n,) or (n, d); xi: (m,) -> values at xi, shape (m,) or (m, d).
    Clamps xi to [x[0], x[-1]].
    """
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    one_d = y.ndim == 1
    if one_d:
        y = y[:, None]
    xi = np.clip(np.asarray(xi, dtype=np.float64), x[0], x[-1])
    n = len(x)
    h = np.diff(x)[:, None]
    delta = np.diff(y, axis=0) / h
    d = np.zeros_like(y)
    for k in range(1, n - 1):
        h0, h1 = h[k - 1], h[k]
        d0, d1 = delta[k - 1], delta[k]
        w1 = 2.0 * h0 + h1
        w2 = h0 + 2.0 * h1
        same = (d0 * d1) > 0.0
        denom = np.where(
            same, w1 / np.where(d0 == 0, 1.0, d0) + w2 / np.where(d1 == 0, 1.0, d1), 1.0
        )
        d[k] = np.where(same, (w1 + w2) / denom, 0.0)

    def edge(h0, h1, d0, d1):
        dd = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1)
        res = np.where(np.sign(dd) != np.sign(d0), 0.0, dd)
        alt = np.where(
            (np.sign(d0) != np.sign(d1)) & (np.abs(dd) > 3.0 * np.abs(d0)),
            3.0 * d0,
            res,
        )
        return alt

    if n > 2:
        d[0] = edge(h[0], h[1], delta[0], delta[1])
        d[-1] = edge(h[-1], h[-2], delta[-1], delta[-2])
    else:
        d[0] = delta[0]
        d[-1] = delta[-1]

    idx = np.clip(np.searchsorted(x, xi, side="right") - 1, 0, n - 2)
    hh = (x[idx + 1] - x[idx])[:, None]
    s = ((xi - x[idx]) / (x[idx + 1] - x[idx]))[:, None]
    h00 = 2 * s**3 - 3 * s**2 + 1
    h10 = s**3 - 2 * s**2 + s
    h01 = -2 * s**3 + 3 * s**2
    h11 = s**3 - s**2
    out = h00 * y[idx] + h10 * hh * d[idx] + h01 * y[idx + 1] + h11 * hh * d[idx + 1]
    return out[:, 0] if one_d else out


def ease_io_cubic(x):
    x = np.clip(x, 0.0, 1.0)
    return np.where(x < 0.5, 4.0 * x * x * x, 1.0 - np.power(-2.0 * x + 2.0, 3.0) / 2.0)


def quat_from_matrix(R):
    """R 3x3 numpy -> Blender Quaternion (mathutils)."""
    m = Matrix(
        (
            (R[0][0], R[0][1], R[0][2], 0.0),
            (R[1][0], R[1][1], R[1][2], 0.0),
            (R[2][0], R[2][1], R[2][2], 0.0),
            (0.0, 0.0, 0.0, 1.0),
        )
    )
    return m.to_quaternion()


def rotvec_to_quat(rv):
    q = Quaternion((1.0, 0.0, 0.0, 0.0))
    a = float(np.linalg.norm(rv))
    if a > 1e-12:
        q = Quaternion(Vector(rv / a), a)
    return q


def interp_mats(times, mats, t_eval):
    """Monotone-cubic interpolation of a list of 4x4 transforms at times.

    Returns array (len(t_eval), 4, 4) in metres (input translations are mm).
    """
    quats = []
    trans = []
    prev = None
    for M in mats:
        q = quat_from_matrix(M[:3, :3])
        qv = np.array([q.w, q.x, q.y, q.z], dtype=np.float64)
        if prev is not None and np.dot(prev, qv) < 0:
            qv = -qv
        prev = qv
        quats.append(qv)
        trans.append(np.array(M[:3, 3], dtype=np.float64) / 1000.0)
    quats = np.array(quats)
    trans = np.array(trans)
    tq = pchip_eval(times, quats, t_eval)
    tt = pchip_eval(times, trans, t_eval)
    out = np.zeros((len(t_eval), 4, 4))
    for i in range(len(t_eval)):
        q = tq[i]
        q = q / np.linalg.norm(q)
        qq = Quaternion((q[0], q[1], q[2], q[3]))
        R = np.array(qq.to_matrix())
        out[i, :3, :3] = R
        out[i, :3, 3] = tt[i]
        out[i, 3, 3] = 1.0
    return out


# ---------------------------------------------------------------------------- scene setup


def setup_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.frame_start = 1
    sc.frame_end = N_FRAMES
    sc.render.resolution_x = RES_X
    sc.render.resolution_y = RES_Y
    sc.render.resolution_percentage = 100
    sc.render.engine = "BLENDER_EEVEE"
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.image_settings.color_depth = "8"
    sc.render.image_settings.compression = 30
    sc.render.use_motion_blur = False
    ee = sc.eevee
    ee.taa_render_samples = 64
    if hasattr(ee, "use_raytracing"):
        ee.use_raytracing = True
    if hasattr(ee, "use_shadows"):
        ee.use_shadows = True
    if hasattr(ee, "use_fast_gi"):
        ee.use_fast_gi = True
    try:
        sc.view_settings.view_transform = "AgX"
        sc.view_settings.look = "AgX - Medium High Contrast"
    except Exception as exc:  # pragma: no cover
        print("colour management fallback:", exc)
    sc.view_settings.exposure = 0.0
    sc.view_settings.gamma = 1.0
    print(
        "color management:", sc.view_settings.view_transform, "|", sc.view_settings.look
    )
    return sc


def make_material(
    name, base, metallic, roughness, coat=0.0, sheen=0.0, bump=0.0, bump_scale=900.0
):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    out.location = (400, 0)
    bsdf.location = (100, 0)
    nt.links.new(bsdf.outputs[0], out.inputs[0])

    def setin(keys, val):
        if isinstance(keys, str):
            keys = [keys]
        for k in keys:
            if k in bsdf.inputs:
                bsdf.inputs[k].default_value = val
                return True
        return False

    setin(["Base Color"], (*base, 1.0))
    setin(["Metallic"], metallic)
    setin(["Roughness"], roughness)
    setin(["Coat Weight", "Clearcoat"], coat)
    if coat > 0:
        setin(["Coat Roughness", "Clearcoat Roughness"], 0.08)
    if sheen > 0:
        setin(["Sheen Weight", "Sheen"], sheen)
        setin(["Sheen Roughness"], 0.4)
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.5
    if bump > 0:
        tc = nt.nodes.new("ShaderNodeTexCoord")
        tc.location = (-620, -180)
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.location = (-400, -180)
        noise.inputs["Scale"].default_value = bump_scale
        noise.inputs["Detail"].default_value = 3.0
        noise.inputs["Roughness"].default_value = 0.55
        bmp = nt.nodes.new("ShaderNodeBump")
        bmp.location = (-160, -180)
        bmp.inputs["Strength"].default_value = bump
        bmp.inputs["Distance"].default_value = 0.00008
        nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])
        nt.links.new(noise.outputs["Fac"], bmp.inputs["Height"])
        nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def build_materials():
    mats = {}
    mats["Al 7075-T6 Satin"] = make_material(
        "Al 7075-T6 Satin",
        (0.60, 0.635, 0.685),
        1.0,
        0.30,
        coat=0.10,
        bump=0.045,
        bump_scale=820.0,
    )
    mats["Anodized 7075 Dark Gray"] = make_material(
        "Anodized 7075 Dark Gray",
        (0.070, 0.082, 0.100),
        0.9,
        0.36,
        coat=0.16,
        bump=0.05,
        bump_scale=900.0,
    )
    mats["17-4PH Steel"] = make_material(
        "17-4PH Steel",
        (0.34, 0.39, 0.46),
        1.0,
        0.19,
        coat=0.06,
        bump=0.025,
        bump_scale=1000.0,
    )
    mats["Silicone Elastomer"] = make_material(
        "Silicone Elastomer",
        (0.040, 0.048, 0.062),
        0.0,
        0.56,
        sheen=0.30,
        bump=0.08,
        bump_scale=520.0,
    )
    return mats


def add_mesh_object(name, verts_m, tris, mat):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts_m.tolist(), [], tris.tolist())
    me.validate(verbose=False)
    me.update()
    me.materials.append(mat)
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def smooth_by_angle(objs, angle_deg=34.0):
    """Try the 4.1+ API then the operator fallback."""
    done = False
    for ob in objs:
        me = ob.data
        if hasattr(me, "set_sharp_from_angle"):
            try:
                me.set_sharp_from_angle(angle=math.radians(angle_deg))
                done = True
            except Exception:
                pass
    if not done:
        for ob in bpy.context.scene.objects:
            ob.select_set(False)
        for ob in objs:
            ob.select_set(True)
        bpy.context.view_layer.objects.active = objs[0]
        try:
            bpy.ops.object.shade_smooth_by_angle(angle=math.radians(angle_deg))
            done = True
        except Exception as exc:
            print("shade_smooth_by_angle failed:", exc)
    print("smooth shading applied:", done)


# ---------------------------------------------------------------------------- geometry + objects


def build_geometry(transforms):
    geo = read_glb(GEO / "hand_open.glb")
    mats = build_materials()
    objects = {}
    info = {}  # object name -> centroid mm, bbox min/max mm, parent body
    all_objs = []

    pin_meta = transforms.get("pins", {})
    for body, d in geo.items():
        V, T, matname = d["verts"], d["tris"], d["material"]
        mat = mats[matname]
        if body in PIN_BODIES:
            comps = welded_components(V, T)
            targets = pin_meta[body]
            used = set()
            for comp in comps:
                vid = np.unique(comp.reshape(-1))
                pts = V[vid]
                ctr = pts.mean(0)
                # match nearest tracked pin base centroid
                best_j, best_d = None, 1e9
                for j, pin in enumerate(targets):
                    if j in used:
                        continue
                    dd = float(np.linalg.norm(ctr - np.array(pin["base_centroid_mm"])))
                    if dd < best_d:
                        best_d, best_j = dd, j
                used.add(best_j)
                remap = -np.ones(len(V), dtype=np.int64)
                remap[vid] = np.arange(len(vid))
                subV = V[vid] * 0.001
                subT = remap[comp]
                name = f"{body}__pin{best_j}"
                ob = add_mesh_object(name, subV, subT, mat)
                objects[name] = {
                    "ob": ob,
                    "mats": targets[best_j]["transforms"],
                    "body": body,
                    "kind": "pin",
                }
                c = subV.mean(0)
                pts_mm = subV[:: max(1, len(subV) // 60)] * 1000.0
                info[name] = {
                    "ctr": c * 1000.0,
                    "min": subV.min(0) * 1000.0,
                    "max": subV.max(0) * 1000.0,
                    "body": body,
                    "pts": pts_mm,
                }
                all_objs.append(ob)
        else:
            ob = add_mesh_object(body, V * 0.001, T, mat)
            objects[body] = {
                "ob": ob,
                "mats": transforms["bodies"][body]["transforms"],
                "body": body,
                "kind": "body",
            }
            pts_mm = V[:: max(1, len(V) // 80)]
            info[body] = {
                "ctr": V.mean(0),
                "min": V.min(0),
                "max": V.max(0),
                "body": body,
                "pts": pts_mm,
            }
            all_objs.append(ob)

    smooth_by_angle(all_objs, 34.0)
    print(f"objects: {len(objects)} (45 bodies, pins split into components)")
    return geo, objects, info, all_objs


# ---------------------------------------------------------------------------- explode plan


def explode_plan(info, objects):
    """Return {object_name: (offset_mm[3], delay_s)} with category delays <= 0.35 s."""
    ctr = {n: info[n]["ctr"] for n in info}
    off = {}
    delay = {}

    def put(name, vec, d):
        off[name] = np.array(vec, dtype=np.float64)
        delay[name] = float(d)

    put("palm_frame", (0, 0, 0), 0.0)
    fan_x = {"index": -8.0, "middle": -3.0, "ring": 3.0, "pinky": 8.0}
    pin_dir = {"index": -1.0, "middle": -1.0, "ring": 1.0, "pinky": 1.0}
    for f in FINGERS:
        prox = ctr[f"{f}_proximal"]
        dist = ctr[f"{f}_distal"]
        pad = ctr[f"{f}_pad"]
        u = dist - prox
        u = u / np.linalg.norm(u)
        pal = pad - dist
        pal = pal / np.linalg.norm(pal)
        fx = np.array([fan_x[f], 0.0, 0.0])
        put(f"{f}_link1", u * 30 + np.array([-19.0, 15.0, 0.0]) + fx, 0.0)
        put(f"{f}_link2", u * 30 + np.array([19.0, 15.0, 0.0]) + fx, 0.02)
        put(f"{f}_pad", u * 100 + pal * 12 + fx, 0.0)
        put(f"{f}_proximal", u * 24 + fx, 0.09)
        put(f"{f}_middle", u * 50 + fx, 0.06)
        put(f"{f}_distal", u * 80 + fx, 0.03)
        for name in info:
            if name.startswith(f + "_pins__"):
                put(name, u * 44 + np.array([pin_dir[f] * 58.0, 8.0, 0.0]) + fx, 0.05)
        put(f"{f}_pins", u * 44 + np.array([pin_dir[f] * 58.0, 8.0, 0.0]) + fx, 0.05)

    # thumb: radial fan out of the palmar-radial CMC stack
    palm_c = ctr["palm_frame"]
    tdist = ctr["thumb_distal"]
    rt = tdist - palm_c
    rt = rt / np.linalg.norm(rt)
    tt = ctr["thumb_distal"] - ctr["thumb_cmc_yoke"]
    tt = tt / np.linalg.norm(tt)
    side = np.cross(rt, tt)
    side = side / np.linalg.norm(side)
    tpad = ctr["thumb_pad"] - ctr["thumb_distal"]
    tpad = tpad / np.linalg.norm(tpad)
    put("thumb_cmc_housing", rt * 12, 0.05)
    put("thumb_cmc_yoke", rt * 32, 0.08)
    put("thumb_proximal", rt * 56, 0.11)
    put("thumb_distal", rt * 84, 0.14)
    put("thumb_pad", rt * 104 + tpad * 10, 0.14)
    put("thumb_link1", rt * 42 + side * 20, 0.06)
    for name in info:
        if name.startswith("thumb_pins__"):
            put(name, rt * 66 + side * 24, 0.12)
    put("thumb_pins", rt * 66 + side * 24, 0.12)

    # actuators: slide out of the lower rail toward palmar and down
    for i in range(1, 5):
        b = f"actuator_{i}_barrel"
        r = f"actuator_{i}_rod"
        dx = ctr[b][0]
        put(b, (0.35 * dx, 58.0, -42.0), 0.16)
        put(r, (0.35 * dx, 58.0, 10.0), 0.10)
    put("actuator_pins", (0.0, -14.0, -92.0), 0.24)
    for name in info:
        if name.startswith("actuator_pins__"):
            put(name, (0.0, -14.0, -92.0), 0.24)

    missing = [n for n in info if n not in off]
    if missing:
        print("WARNING bodies without explode vector:", missing)
        for n in missing:
            put(n, (0, 0, 0), 0.05)
    return off, delay


# ---------------------------------------------------------------------------- world & lights


def build_world(sc):
    world = bpy.data.worlds.new("StudioWorld")
    world.use_nodes = True
    sc.world = world
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    mix = nt.nodes.new("ShaderNodeMixShader")
    lp = nt.nodes.new("ShaderNodeLightPath")
    env_cam = nt.nodes.new("ShaderNodeTexEnvironment")
    env_light = nt.nodes.new("ShaderNodeTexEnvironment")
    bg_cam = nt.nodes.new("ShaderNodeBackground")
    bg_light = nt.nodes.new("ShaderNodeBackground")
    im_cam = bpy.data.images.load(str(ENV / "studio_backdrop.png"))
    im_light = bpy.data.images.load(str(ENV / "studio_lights.png"))
    im_cam.colorspace_settings.name = "sRGB"
    im_light.colorspace_settings.name = "Non-Color"
    env_cam.image = im_cam
    env_light.image = im_light
    bg_cam.inputs["Strength"].default_value = 1.0
    bg_light.inputs["Strength"].default_value = 1.0
    nt.links.new(env_cam.outputs[0], bg_cam.inputs[0])
    nt.links.new(env_light.outputs[0], bg_light.inputs[0])
    nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
    nt.links.new(bg_light.outputs[0], mix.inputs[1])
    nt.links.new(bg_cam.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs[0])


def add_area_light(name, loc, target, energy, color, size, size_y=None):
    ld = bpy.data.lights.new(name, "AREA")
    ld.shape = "RECTANGLE" if size_y else "SQUARE"
    ld.size = size
    if size_y:
        ld.size_y = size_y
    ld.energy = energy
    ld.color = color
    ob = bpy.data.objects.new(name, ld)
    bpy.context.scene.collection.objects.link(ob)
    ob.location = loc
    d = Vector(target) - Vector(loc)
    ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    return ob


def build_lights():
    tgt = (-0.005, 0.01, 0.095)
    add_area_light(
        "Key", (-0.58, 0.62, 0.58), tgt, 190.0, (1.0, 0.97, 0.93), 0.75, 0.55
    )
    add_area_light("Fill", (0.62, 0.55, 0.28), tgt, 42.0, (0.84, 0.90, 1.0), 0.65, 0.5)
    add_area_light(
        "RimL", (-0.50, -0.52, 0.42), tgt, 120.0, (0.80, 0.88, 1.0), 0.10, 0.80
    )
    add_area_light(
        "RimR", (0.52, -0.46, 0.34), tgt, 90.0, (0.82, 0.90, 1.0), 0.09, 0.70
    )
    add_area_light("Top", (0.02, 0.06, 0.92), tgt, 80.0, (0.92, 0.95, 1.0), 0.55, 0.40)


# ---------------------------------------------------------------------------- camera


AZ_EL_R_KEYS = [
    # t,   az,  el,  r_mm(0=auto), target_mode,  lens, fstop
    (0.0, -36.0, 10.0, 980.0, "C0", 85.0, 8.0),
    (2.4, -26.0, 9.0, 915.0, "C0", 85.0, 11.0),
    (4.0, -14.0, 10.0, 840.0, "C0z", 85.0, 11.0),
    (5.3, -8.0, 10.0, 800.0, "C0z", 85.0, 11.0),
    (6.4, 2.0, 12.0, 850.0, "C0", 85.0, 11.0),
    (7.5, 12.0, 14.0, 930.0, "C0", 80.0, 14.0),
    (9.7, 30.0, 21.0, 0.0, "Ce", 55.0, 22.0),
    (12.4, 42.0, 19.0, 0.0, "Ce", 55.0, 22.0),
    (14.9, 52.0, 18.0, 0.0, "Ce", 55.0, 22.0),
    (16.8, 34.0, 14.0, 900.0, "C0", 70.0, 14.0),
    (18.8, 14.0, 11.0, 900.0, "C0", 85.0, 11.0),
    (20.6, -2.0, 10.0, 880.0, "C0", 85.0, 8.0),
    (24.0, -12.0, 9.0, 850.0, "C0", 85.0, 8.0),
]


def look_vectors(az, el):
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.sin(a) * math.cos(e), math.cos(a) * math.cos(e), math.sin(e)])
    return d


def project_ndc(P, pos, target, lens):
    """P (N,3) mm, pos/target (3,) mm -> ndc x,y arrays."""
    forward = target - pos
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, np.array([0.0, 0.0, 1.0]))
    right = right / np.linalg.norm(right)
    up = np.cross(right, forward)
    tan_h = (SENSOR / 2.0) / lens
    tan_v = tan_h * (RES_Y / RES_X)
    d = P - pos
    depth = d @ forward
    return (d @ right) / (depth * tan_h), (d @ up) / (depth * tan_v)


def fit_radius(az, el, lens, target, pts_mm, limit=0.86):
    d = look_vectors(az, el)

    def score(r):
        pos = target + r * d
        x, y = project_ndc(pts_mm, pos, target, lens)
        return float(max(np.abs(x).max(), np.abs(y).max()))

    lo, hi = 300.0, 5000.0
    if score(hi) > limit:
        return hi
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        if score(mid) > limit:
            lo = mid
        else:
            hi = mid
    return hi


def build_camera_plan(sc, info, off):
    # assembled center from base geometry bbox
    mins = np.min([info[n]["min"] for n in info], axis=0)
    maxs = np.max([info[n]["max"] for n in info], axis=0)
    C0 = 0.5 * (mins + maxs)
    C0z = C0 + np.array([0.0, 0.0, 10.0])
    # exploded bbox using box corners (cheap conservative)
    emin = np.array([1e9, 1e9, 1e9])
    emax = -emin
    exploded_pts = []
    for n in info:
        pts = info[n]["pts"] + off[n]
        emin = np.minimum(emin, pts.min(0))
        emax = np.maximum(emax, pts.max(0))
        exploded_pts.append(pts)
    exploded_pts = np.vstack(exploded_pts)
    Ce = 0.5 * (emin + emax)
    print("assembled bbox", np.round(mins, 1), np.round(maxs, 1), "C0", np.round(C0, 1))
    print("exploded bbox ", np.round(emin, 1), np.round(emax, 1), "Ce", np.round(Ce, 1))

    cams = []  # (t, az, el, r, target, lens, fstop)
    for t, az, el, r, tmode, lens, fstop in AZ_EL_R_KEYS:
        tgt = {"C0": C0, "C0z": C0z, "Ce": Ce}[tmode]
        if r <= 0.0:
            r = fit_radius(az, el, lens, tgt, exploded_pts, limit=0.86) * 1.02
        cams.append((t, az, el, r, tgt, lens, fstop))
    for c in cams:
        print(
            f"cam t={c[0]:5.1f} az={c[1]:6.1f} el={c[2]:5.1f} r={c[3]:7.1f} target={np.round(c[4], 1)} lens={c[5]} f/{c[6]}"
        )
    return cams


def build_camera(sc, cams):
    cam_data = bpy.data.cameras.new("RevealCam")
    cam_data.sensor_width = SENSOR
    cam_data.sensor_fit = "AUTO"
    cam_data.clip_start = 0.02
    cam_data.clip_end = 30.0
    cam_data.dof.use_dof = True
    cam = bpy.data.objects.new("RevealCam", cam_data)
    sc.collection.objects.link(cam)
    sc.camera = cam

    times = np.array([c[0] for c in cams])
    az = np.array([c[1] for c in cams])
    el = np.array([c[2] for c in cams])
    rr = np.array([c[3] for c in cams])
    lens = np.array([c[5] for c in cams])
    fstop = np.array([c[6] for c in cams])
    tg = np.array([c[4] for c in cams])

    t_frames = np.array([(f - 1) / FPS for f in range(1, N_FRAMES + 1)])
    f_az = pchip_eval(times, az, t_frames)
    f_el = pchip_eval(times, el, t_frames)
    f_r = pchip_eval(times, rr, t_frames)
    f_lens = pchip_eval(times, lens, t_frames)
    f_fstop = pchip_eval(times, fstop, t_frames)
    f_tg = pchip_eval(times, tg, t_frames)

    plan = []
    for i in range(N_FRAMES):
        d = look_vectors(f_az[i], f_el[i])
        pos_mm = f_tg[i] + f_r[i] * d
        pos = Vector(pos_mm * 0.001)
        tgt = Vector(f_tg[i] * 0.001)
        quat = (tgt - pos).to_track_quat("-Z", "Y")
        focus = (tgt - pos).length
        plan.append(
            {
                "pos": pos,
                "quat": quat,
                "lens": float(f_lens[i]),
                "fstop": float(f_fstop[i]),
                "focus": float(focus),
            }
        )
    return cam, plan


def keyframe_camera(cam, plan):
    cam.rotation_mode = "QUATERNION"
    for i, p in enumerate(plan):
        f = i + 1
        cam.location = p["pos"]
        cam.rotation_quaternion = p["quat"]
        cam.keyframe_insert("location", frame=f)
        cam.keyframe_insert("rotation_quaternion", frame=f)
        cd = cam.data
        cd.lens = p["lens"]
        cd.dof.focus_distance = p["focus"]
        cd.dof.aperture_fstop = p["fstop"]
        cd.keyframe_insert("lens", frame=f)
        cd.keyframe_insert("dof.focus_distance", frame=f)
        cd.keyframe_insert("dof.aperture_fstop", frame=f)


# ---------------------------------------------------------------------------- labels


LABELS = [
    # text, anchor body (or pin group), local point mode, px offset from anchor, delay
    {"text": "FOUR-BAR FINGER LINKAGE", "anchor": "middle_link1", "off": (150.0, 96.0)},
    {
        "text": "TACTILE PAD \u00b7 SILICONE ELASTOMER",
        "anchor": "index_pad",
        "off": (-150.0, 92.0),
    },
    {"text": "TWO-AXIS THUMB CMC", "anchor": "thumb_cmc_yoke", "off": (-170.0, -64.0)},
    {
        "text": "LINEAR ACTUATOR RAIL",
        "anchor": "actuator_2_barrel",
        "off": (-180.0, -108.0),
    },
    {"text": "17-4PH STEEL PINS", "anchor": "index_pins__pin0", "off": (-160.0, 108.0)},
    {"text": "ISO WRIST FLANGE", "anchor": "palm_frame@flange", "off": (165.0, -70.0)},
]


def make_label_material():
    mat = bpy.data.materials.new("LabelInk")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    mix = nt.nodes.new("ShaderNodeMixShader")
    transp = nt.nodes.new("ShaderNodeBsdfTransparent")
    emis = nt.nodes.new("ShaderNodeEmission")
    val = nt.nodes.new("ShaderNodeValue")
    val.name = "Fade"
    val.label = "Fade"
    emis.inputs["Color"].default_value = (0.88, 0.92, 1.0, 1.0)
    emis.inputs["Strength"].default_value = 2.4
    val.outputs[0].default_value = 0.0
    nt.links.new(val.outputs[0], mix.inputs[0])
    nt.links.new(transp.outputs[0], mix.inputs[1])
    nt.links.new(emis.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs[0])
    if hasattr(mat, "surface_render_method"):
        mat.surface_render_method = "BLENDED"
    if hasattr(mat, "use_transparency_overlap"):
        mat.use_transparency_overlap = True
    return mat, val


def build_labels(sc, cam, plan, info, off, timeline):
    mat, val = make_label_material()
    font = bpy.data.fonts.load(FONT_PATH)
    tan_h = (
        SENSOR / 2.0
    ) / 85.0  # geometry factor is depth-based, lens cancels via plan lens

    labels = []
    for spec in LABELS:
        anchor = spec["anchor"]
        if anchor == "palm_frame@flange":
            base = np.array([-5.0, 31.5, 6.0])
            A0 = base + off["palm_frame"]
        else:
            body = info[anchor]["body"]
            A0 = info[anchor]["ctr"] + off[anchor]
        cu = bpy.data.curves.new("LBL_" + spec["text"][:12], "FONT")
        cu.body = spec["text"]
        cu.font = font
        cu.size = 0.01
        cu.align_x = "LEFT" if spec["off"][0] >= 0 else "RIGHT"
        cu.align_y = "CENTER"
        cu.space_character = 1.18
        cu.space_word = 1.1
        cu.extrude = 0.0
        cu.materials.append(mat)
        ob = bpy.data.objects.new("LBL_" + spec["text"][:12], cu)
        sc.collection.objects.link(ob)
        # leader curve
        lc = bpy.data.curves.new("LEAD_" + spec["text"][:12], "CURVE")
        lc.dimensions = "3D"
        lc.bevel_depth = 0.00032
        lc.bevel_resolution = 0
        lc.materials.append(mat)
        sp = lc.splines.new("POLY")
        sp.points.add(1)
        lc_ob = bpy.data.objects.new("LEAD_" + spec["text"][:12], lc)
        sc.collection.objects.link(lc_ob)
        # anchor dot
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=12, v_segments=8, radius=1.0)
        dm = bpy.data.meshes.new("DOT_" + spec["text"][:12])
        bm.to_mesh(dm)
        bm.free()
        dm.materials.append(mat)
        dot = bpy.data.objects.new("DOT_" + spec["text"][:12], dm)
        sc.collection.objects.link(dot)
        dot.rotation_mode = "QUATERNION"
        labels.append(
            {
                "spec": spec,
                "text": ob,
                "leader": lc_ob,
                "lc": lc,
                "dot": dot,
                "A_mm": A0,
                "off": spec["off"],
            }
        )

    f_in0 = int(round(timeline["labels_in"][0] * FPS)) + 1
    f_in1 = int(round(timeline["labels_in"][1] * FPS)) + 1
    f_out0 = int(round(timeline["labels_out"][0] * FPS)) + 1
    f_out1 = int(round(timeline["labels_out"][1] * FPS)) + 1

    # fade keys on the shared Value node
    for f, v in ((max(1, f_in0 - 1), 0.0), (f_in1, 1.0), (f_out0, 1.0), (f_out1, 0.0)):
        val.outputs[0].default_value = v
        val.outputs[0].keyframe_insert("default_value", frame=f)

    text_px = 23.0
    for f in range(max(1, f_in0 - 1), min(N_FRAMES, f_out1) + 1):
        p = plan[f - 1]
        R = p["quat"].to_matrix()
        right = Vector((R[0][0], R[1][0], R[2][0]))
        up = Vector((R[0][1], R[1][1], R[2][1]))
        forward = Vector((-R[0][2], -R[1][2], -R[2][2]))
        pos = p["pos"]
        lens = p["lens"]
        for lb in labels:
            A = Vector(lb["A_mm"] * 0.001)
            d_A = (A - pos).dot(forward)
            if d_A <= 0.05:
                continue
            # pixel size of the world at anchor depth
            width_at = 2.0 * d_A * (SENSOR / 2.0) / lens
            wpp = width_at / RES_X
            offx, offy = lb["off"]
            L = A + right * (offx * wpp) + up * (offy * wpp)
            gap = 9.0 * wpp
            if offx >= 0:
                tpos = L + right * gap
                S = L - right * (2.0 * wpp)
            else:
                tpos = L - right * gap
                S = L + right * (2.0 * wpp)
            ob = lb["text"]
            ob.location = tpos
            ob.rotation_mode = "QUATERNION"
            ob.rotation_quaternion = p["quat"]
            cu = ob.data
            cu.size = text_px * wpp * 1.28
            ob.keyframe_insert("location", frame=f)
            ob.keyframe_insert("rotation_quaternion", frame=f)
            cu.keyframe_insert("size", frame=f)
            # leader
            sp = lb["lc"].splines[0]
            sp.points[0].co = (S.x, S.y, S.z, 1.0)
            sp.points[1].co = (A.x, A.y, A.z, 1.0)
            lb["lc"].keyframe_insert("splines[0].points[0].co", frame=f)
            lb["lc"].keyframe_insert("splines[0].points[1].co", frame=f)
            # dot (radius ~2.6 px)
            rad = 2.6 * wpp
            lb["dot"].location = A
            lb["dot"].rotation_quaternion = p["quat"]
            lb["dot"].scale = (rad, rad, rad)
            lb["dot"].keyframe_insert("location", frame=f)
            lb["dot"].keyframe_insert("rotation_quaternion", frame=f)
            lb["dot"].keyframe_insert("scale", frame=f)
    return labels


# ---------------------------------------------------------------------------- animation bake


def bake_objects(objects, info, off, delay, timeline, schedule):
    keys = schedule["keys"]
    times = np.array([k["time_s"] for k in keys])
    t_frames = np.array([(f - 1) / FPS for f in range(1, N_FRAMES + 1)])
    t_frames_c = np.clip(t_frames, times[0], times[-1])

    # explode factor per frame (in/out), computed from timeline
    e_start = timeline["explode_start"]
    e_dur = timeline["explode_duration_s"]
    r_start = timeline["reassemble_start"]
    r_dur = timeline["reassemble_duration_s"]
    r_stag = timeline["reassemble_stagger_s"]

    # precompute pose matrices per object
    pose = {}
    for name, o in objects.items():
        mats = [np.array(m, dtype=np.float64).reshape(4, 4) for m in o["mats"]]
        pose[name] = interp_mats(times, mats, t_frames_c)

    # 0.5 s extra for static hold after reassembly
    frames = np.arange(1, N_FRAMES + 1)
    bpy.context.preferences.edit.keyframe_new_interpolation_type = "LINEAR"
    t0 = time.time()
    n_keys = 0
    for name, o in objects.items():
        ob = o["ob"]
        ob.rotation_mode = "QUATERNION"
        d = delay[name]
        vec = off[name] / 1000.0
        # explode factor per frame
        up = ease_io_cubic((t_frames - (e_start + d)) / e_dur)
        rd = r_stag - d * (r_stag / 0.35)  # reversed stagger, max 0.35
        down = 1.0 - ease_io_cubic((t_frames - (r_start + rd)) / r_dur)
        factor = np.minimum(up, np.where(t_frames >= r_start + rd, down, 1.0))
        # when not yet exploded factor is up only
        factor = np.where(t_frames < e_start + d, 0.0, factor)
        factor = np.where(t_frames > r_start + rd + r_dur, 0.0, factor)

        prev_q = None
        last_ins = None
        for i in range(N_FRAMES):
            M = pose[name][i].copy()
            M[:3, 3] = M[:3, 3] + vec * factor[i]
            loc = Vector(M[:3, 3])
            q = quat_from_matrix(M[:3, :3])
            if prev_q is not None and q.dot(prev_q) < 0:
                q.negate()
            prev_q = q.copy()
            ob.location = loc
            ob.rotation_quaternion = q
            # skip keyframe if very close to previous inserted value
            if last_ins is not None:
                if (loc - last_ins[0]).length < 1e-7 and abs(
                    q.dot(last_ins[1])
                ) > 0.9999999:
                    # only skip interior static frames, always keep boundary keys
                    continue
            last_ins = (loc.copy(), q.copy())
            f = i + 1
            ob.keyframe_insert("location", frame=f)
            ob.keyframe_insert("rotation_quaternion", frame=f)
            n_keys += 2
    print(
        f"baked {len(objects)} objects, {n_keys} keyframes in {time.time() - t0:.1f}s"
    )


# ---------------------------------------------------------------------------- main


def main():
    t0 = time.time()
    schedule = json.loads((GEO / "schedule.json").read_text())
    transforms = json.loads((GEO / "transforms.json").read_text())
    timeline = schedule["timeline"]

    sc = setup_scene()
    build_world(sc)
    build_lights()

    geo, objects, info, all_objs = build_geometry(transforms)
    off, delay = explode_plan(info, objects)

    cams = build_camera_plan(sc, info, off)
    cam, plan = build_camera(sc, cams)
    keyframe_camera(cam, plan)

    build_labels(sc, cam, plan, info, off, timeline)
    bake_objects(objects, info, off, delay, timeline, schedule)

    BUILD.mkdir(parents=True, exist_ok=True)
    out = BUILD / "hand_reveal.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(out))
    print(
        "saved", out, f"({out.stat().st_size / 1e6:.1f} MB) in {time.time() - t0:.1f}s"
    )


if __name__ == "__main__":
    main()
