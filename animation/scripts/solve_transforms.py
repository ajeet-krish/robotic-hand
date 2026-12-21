#!/usr/bin/env python3
"""Solve per-body rigid transforms for every geometry state exported from SolidCraft.

Inputs
  animation/assets/geo/schedule.json      timeline keys with six pose parameters
  animation/build/export_manifest.json    unique geometry states and key -> state map
  animation/build/keys/geo_*.glb          one GLB per unique pose state (raw mm)

Model facts that shape this solver
  * Coordinates in the GLBs are raw millimetres; bodies are rigid solids.
  * Re-tessellation differs between states, so vertex counts never match.
  * Finger pads are glued to their distal phalanx; they inherit its transform.
  * Each *_pins body holds several separate cylindrical pins that follow
    different joints. Those are split into connected components (welded by
    position), matched by cylinder signature, and moved by aligning cylinder
    axis and centroid state to state.
  * Everything else is registered with trimmed point-to-point ICP on uniform
    surface samples, with candidate starts (identity, PCA frames, X-axis sweep
    for finger bodies) chosen by residual surface distance.

Output
  animation/assets/geo/transforms.json
    4x4 row-major matrices mapping open-pose base geometry to each schedule key.

Run
  python3 animation/scripts/solve_transforms.py
"""

import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"
SCHEDULE = ANIM / "assets" / "geo" / "schedule.json"
MANIFEST = ANIM / "build" / "export_manifest.json"
KEY_DIR = ANIM / "build" / "keys"
OUT = ANIM / "assets" / "geo" / "transforms.json"

N_SRC = 2000
N_DST = 6000
TRIM_Q = 0.90
MAX_ITERS = 60
SURFACE_LIMIT_MM = 0.35
PALM = "palm_frame"
FINGERS = ("index", "middle", "ring", "pinky")
PIN_BODIES = (
    "index_pins",
    "middle_pins",
    "ring_pins",
    "pinky_pins",
    "actuator_pins",
    "thumb_pins",
)
# Pushrods are regenerated per pose in the CAD (telescoping), so no rigid fit is exact.
APPROX_BODIES = ("actuator_1_rod", "actuator_2_rod", "actuator_3_rod", "actuator_4_rod")


# ---------------------------------------------------------------- GLB reading


def read_glb(path):
    """Return {body_name: (vertices Nx3 float64 mm, triangles Mx3 int64)}."""
    data = Path(path).read_bytes()
    magic, version, length = struct.unpack("<4sII", data[:12])
    assert magic == b"glTF" and version == 2, "not a GLB v2"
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
    assert gltf is not None and binary is not None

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
        stride = bv.get("byteStride")
        if stride and stride != size * n:
            raw = np.frombuffer(
                binary, dtype=np.uint8, count=stride * acc["count"], offset=start
            )
            raw = raw.reshape(acc["count"], stride)[:, : size * n].copy().view(dtype)
            arr = raw.reshape(acc["count"], n)
        else:
            arr = np.frombuffer(
                binary, dtype=dtype, count=acc["count"] * n, offset=start
            )
            arr = arr.reshape(acc["count"], n) if n > 1 else arr
        return arr

    bodies = {}
    for node in gltf["nodes"]:
        if "mesh" not in node:
            continue
        for tr in ("matrix", "translation", "rotation", "scale"):
            if tr in node:
                raise RuntimeError(
                    f"node {node.get('name')} has a {tr}; expected baked geometry"
                )
        mesh = gltf["meshes"][node["mesh"]]
        assert len(mesh["primitives"]) == 1
        prim = mesh["primitives"][0]
        verts = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        idx = accessor(prim["indices"]).astype(np.int64).reshape(-1, 3)
        bodies[node["name"]] = (verts, idx)
    return bodies


# ---------------------------------------------------------------- geometry helpers


def surface_area(tri):
    return float(
        0.5
        * np.linalg.norm(
            np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1
        ).sum()
    )


def sample_surface(verts, tris, n, seed):
    rng = np.random.default_rng(seed)
    tri = verts[tris]
    areas = 0.5 * np.linalg.norm(
        np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1
    )
    prob = areas / areas.sum()
    pick = rng.choice(len(tris), size=n, p=prob)
    u = rng.random(n)
    v = rng.random(n)
    flip = u + v > 1.0
    u[flip] = 1.0 - u[flip]
    v[flip] = 1.0 - v[flip]
    t = tri[pick]
    return t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0])


def closest_on_tri(P, A, B, C):
    """Vectorised closest point on triangle (Ericson), shapes (...,3)."""
    ab, ac, ap = B - A, C - A, P - A
    d1 = (ab * ap).sum(-1)
    d2 = (ac * ap).sum(-1)
    bp = P - B
    d3 = (ab * bp).sum(-1)
    d4 = (ac * bp).sum(-1)
    cp = P - C
    d5 = (ab * cp).sum(-1)
    d6 = (ac * cp).sum(-1)
    va = d3 * d6 - d5 * d4
    vb = d5 * d2 - d1 * d6
    vc = d1 * d4 - d3 * d2
    den = va + vb + vc
    den_s = np.where(np.abs(den) < 1e-20, 1.0, den)
    out = A + ab * (vb / den_s)[..., None] + ac * (vc / den_s)[..., None]
    # edge BC
    m = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
    d = (d4 - d3) + (d5 - d6)
    w = (d4 - d3) / np.where(np.abs(d) < 1e-20, 1.0, d)
    out = np.where(m[..., None], B + (C - B) * w[..., None], out)
    # edge AC
    m = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
    d = d2 - d6
    w = d2 / np.where(np.abs(d) < 1e-20, 1.0, d)
    out = np.where(m[..., None], A + ac * w[..., None], out)
    # edge AB
    m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
    d = d1 - d3
    w = d1 / np.where(np.abs(d) < 1e-20, 1.0, d)
    out = np.where(m[..., None], A + ab * w[..., None], out)
    # vertices take priority
    out = np.where(((d6 >= 0) & (d5 <= d6))[..., None], C, out)
    out = np.where(((d3 >= 0) & (d4 <= d3))[..., None], B, out)
    out = np.where(((d1 <= 0) & (d2 <= 0))[..., None], A, out)
    return out


class SurfaceIndex:
    """Target surface for exact point-to-triangle distance queries.

    Triangles are indexed through a dense uniform sample cloud: the nearest
    sample points name the candidate triangles, then the exact point-triangle
    distance is evaluated on those candidates. This stays reliable for meshes
    mixing large flat faces with many tiny facets, where centroid kNN fails.
    """

    N_PROBE = 24000
    K_PROBE = 16

    def __init__(self, verts, faces):
        self.tri = verts[faces]  # M,3,3
        rng = np.random.default_rng(991)
        tri = self.tri
        areas = 0.5 * np.linalg.norm(
            np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1
        )
        pick = rng.choice(len(tri), size=self.N_PROBE, p=areas / areas.sum())
        u = rng.random(self.N_PROBE)
        v = rng.random(self.N_PROBE)
        flip = u + v > 1.0
        u[flip] = 1.0 - u[flip]
        v[flip] = 1.0 - v[flip]
        t = tri[pick]
        pts = (
            t[:, 0]
            + u[:, None] * (t[:, 1] - t[:, 0])
            + v[:, None] * (t[:, 2] - t[:, 0])
        )
        self.probe_tris = pick
        self.tree = cKDTree(pts)
        self.k = self.K_PROBE

    def distances(self, P):
        _, sidx = self.tree.query(P, k=self.k, workers=-1)
        if sidx.ndim == 1:
            sidx = sidx[:, None]
        tidx = self.probe_tris[sidx]
        A = self.tri[tidx, 0]
        B = self.tri[tidx, 1]
        C = self.tri[tidx, 2]
        Pk = np.repeat(P[:, None, :], tidx.shape[1], axis=1)
        closest = closest_on_tri(Pk, A, B, C)
        d = np.linalg.norm(closest - Pk, axis=-1)
        return d.min(axis=1)


def rms_surface(points, sx: SurfaceIndex):
    d = sx.distances(points)
    return float(np.sqrt(np.mean(d**2)))


# ---------------------------------------------------------------- rigid fitting


def project_so3(R):
    U, _, Vt = np.linalg.svd(R)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def kabsch(P, Q):
    cp, cq = P.mean(0), Q.mean(0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cq - R @ cp


def icp(src, dst, tree, R, t, iters=MAX_ITERS, trim=TRIM_Q):
    for _ in range(iters):
        P = src @ R.T + t
        dist, idx = tree.query(P, workers=-1)
        mask = dist <= np.quantile(dist, trim)
        R_step, t_step = kabsch(P[mask], dst[idx[mask]])
        R = project_so3(R_step @ R)
        t = R_step @ t + t_step
        if np.linalg.norm(t_step) < 1e-9 and np.linalg.norm(R_step - np.eye(3)) < 1e-9:
            break
    P = src @ R.T + t
    dist, _ = tree.query(P, workers=-1)
    return R, t, float(np.sqrt(np.mean(dist**2)))


def pca_frame(pts):
    c = pts.mean(0)
    _, _, Vt = np.linalg.svd(pts - c, full_matrices=False)
    if np.linalg.det(Vt) < 0:
        Vt[2] *= -1
    return c, Vt


def rot_x(deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def candidate_starts(kind, src, dst):
    """Yield (R0, t0) guesses."""
    cs, cd = src.mean(0), dst.mean(0)
    yield np.eye(3), cd - cs
    _, Vs = pca_frame(src)
    _, Vd = pca_frame(dst)
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        R0 = Vs.T @ np.diag([sx, sy, sx * sy]) @ Vd
        yield R0, cd - R0 @ cs
    if kind == "finger":
        # every finger joint axis is parallel to X in the model frame
        for deg in range(-88, 89, 8):
            R0 = rot_x(deg)
            yield R0, cd - R0 @ cs


def fit_rigid(src, dst, dst_tree, sx: SurfaceIndex, kind, eval_pts):
    """Return R, t, surface_rms for one body between two states."""
    c_src, c_dst = src.mean(0), dst.mean(0)
    # 1. static check
    d0, _ = dst_tree.query(src, workers=-1)
    floor = sx_floor = None
    # candidate starts scored coarse, then refined
    src_c = src[::5]
    dst_c = dst[::3]
    tree_c = cKDTree(dst_c)
    scored = []
    for R0, t0 in candidate_starts(kind, src, dst):
        R, t, score = icp(src_c, dst_c, tree_c, R0, t0, iters=14)
        scored.append((score, R, t))
    scored.sort(key=lambda x: x[0])
    # refine the best few with distinct rotations
    best = None
    tried = []
    for score, R0, t0 in scored:
        if len(tried) >= 4:
            break
        if any(np.linalg.norm(R0 - R1) < 0.15 for R1 in tried):
            continue
        tried.append(R0)
        R, t, nn = icp(src, dst, dst_tree, R0, t0, iters=MAX_ITERS)
        res = rms_surface(eval_pts @ R.T + t, sx)
        if best is None or res < best[0]:
            best = (res, R, t)
    return best[1], best[2], best[0]


# ---------------------------------------------------------------- pins components


def welded_components(verts, faces, tol=1e-4):
    """Connected components after welding coincident vertices. Returns list of faces arrays."""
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
    comps = []
    for g in sorted(set(group.tolist())):
        comps.append(faces[group == g])
    return comps


def cylinder_fit(verts, comp_faces):
    tris = verts[comp_faces]
    pts = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0)
    c = pts.mean(0)
    _, _, Vt = np.linalg.svd(pts - c, full_matrices=False)
    axis = Vt[0]
    k = int(np.argmax(np.abs(axis)))
    if axis[k] < 0:
        axis = -axis
    proj = (pts - c) @ axis
    radial = (pts - c) - proj[:, None] * axis
    radius = float(np.sqrt(np.mean((radial**2).sum(1))))
    length = float(proj.max() - proj.min())
    return {
        "centroid": c,
        "axis": axis,
        "length": length,
        "radius": radius,
        "faces": comp_faces,
        "sample": pts,
    }


def axis_rotation(a, b):
    v = np.cross(a, b)
    s = np.linalg.norm(v)
    c = float(np.dot(a, b))
    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        # 180 deg: pick any perpendicular axis
        p = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(a, [0.0, 1.0, 0.0])
        p /= np.linalg.norm(p)
        return 2.0 * np.outer(p, p) - np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * ((1.0 - c) / (s * s))


def match_pins(comps_a, comps_b):
    """Assign components between consecutive states by cylinder signature and proximity."""
    n = len(comps_a)
    assert n == len(comps_b), f"pin component count changed {n} -> {len(comps_b)}"
    cost = np.zeros((n, n))
    for i, a in enumerate(comps_a):
        for j, b in enumerate(comps_b):
            cost[i, j] = (
                abs(a["length"] - b["length"]) * 40.0
                + abs(a["radius"] - b["radius"]) * 40.0
                + np.linalg.norm(a["centroid"] - b["centroid"]) * 0.05
            )
    rows, cols = linear_sum_assignment(cost)
    return list(zip(rows, cols))


# ---------------------------------------------------------------- main


def main():
    t_start = time.time()
    sched = json.loads(SCHEDULE.read_text())
    manifest = json.loads(MANIFEST.read_text())
    states = manifest["states"]
    mapping = manifest["schedule_to_state"]
    n_states = len(states)

    geo = []
    for st in states:
        f = KEY_DIR / st["file"]
        if not f.is_file():
            sys.exit(f"missing state GLB: {f}")
        geo.append(read_glb(f))

    names = list(geo[0].keys())
    assert len(names) == 45, f"expected 45 bodies in base, got {len(names)}"
    for k, g in enumerate(geo):
        extra = [n for n in g if n not in names]
        if extra:
            print(
                f"note: state {k} ({states[k]['name']}) extra fragments ignored: {extra}"
            )

    rng = np.random.default_rng(20261220)
    seeds = {n: int(rng.integers(1, 2**31 - 1)) for n in names}

    samples, dense, surfaces, areas = [], [], [], []
    for k in range(n_states):
        samples.append({n: sample_surface(*geo[k][n], N_SRC, seeds[n]) for n in names})
        dense.append(
            {n: sample_surface(*geo[k][n], N_DST, seeds[n] + 7919) for n in names}
        )
        surfaces.append({n: SurfaceIndex(*geo[k][n]) for n in names})
        areas.append({n: surface_area(geo[k][n][0][geo[k][n][1]]) for n in names})

    # Body classes
    pad_to_distal = {}
    for n in names:
        if n.endswith("_pad"):
            pad_to_distal[n] = n[:-4] + "_distal"
    rigid_bodies = [n for n in names if n not in pad_to_distal and n not in PIN_BODIES]

    def kind_of(n):
        return "finger" if n.split("_")[0] in FINGERS else "other"

    # A_state[body][k]: base -> state k (mm)
    A_state = {n: [np.eye(4)] for n in rigid_bodies}
    pin_chains = {}  # body -> list over pins of {"base_centroid", "frames":[4x4 per state]}
    pin_comps_prev = {}

    for name in PIN_BODIES:
        comps = [
            cylinder_fit(*geo[0][name][:1], c) for c in welded_components(*geo[0][name])
        ]
        comps = [
            cylinder_fit(geo[0][name][0], c) for c in welded_components(*geo[0][name])
        ]
        comps.sort(
            key=lambda c: (
                round(c["centroid"][0], 2),
                round(c["centroid"][1], 2),
                round(c["centroid"][2], 2),
            )
        )
        pin_chains[name] = [
            {"base_centroid": c["centroid"].tolist(), "frames": [np.eye(4)]}
            for c in comps
        ]
        pin_comps_prev[name] = comps

    trans_frames = []
    sys.stdout.write("solving transitions")
    for k in range(n_states - 1):
        worst = {"rms": 0.0, "body": ""}
        over = []
        max_rot = 0.0
        # --- rigid bodies
        for name in rigid_bodies:
            src = samples[k][name]
            dst = dense[k + 1][name]
            tree = cKDTree(dst)
            sx = surfaces[k + 1][name]
            eval_pts = src[::6]
            if name == PALM:
                R, t, res = np.eye(3), np.zeros(3), rms_surface(eval_pts, sx)
            else:
                R, t, res = fit_rigid(src, dst, tree, sx, kind_of(name), eval_pts)
            if res > worst["rms"]:
                worst = {"rms": res, "body": name}
            if res > SURFACE_LIMIT_MM and name not in APPROX_BODIES:
                over.append(f"{name}={res:.3f}")
            max_rot = max(
                max_rot,
                float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))),
            )
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = t
            A_state[name].append(T @ A_state[name][-1])
        # --- pads inherit distal
        for pad, distal in pad_to_distal.items():
            A_state[pad] = [M.copy() for M in A_state[distal]]
            sx = surfaces[k + 1][pad]
            eval_pts = samples[0][pad][::6]
            M = A_state[pad][-1]
            res = rms_surface(eval_pts @ M[:3, :3].T + M[:3, 3], sx)
            if res > worst["rms"]:
                worst = {"rms": res, "body": pad}
            if res > SURFACE_LIMIT_MM:
                over.append(f"{pad}={res:.3f}(inherited)")
        # --- pins per component
        for name in PIN_BODIES:
            V0, F0 = geo[k][name]
            V1, F1 = geo[k + 1][name]
            comps_a = [cylinder_fit(V0, c) for c in welded_components(V0, F0)]
            comps_b = [cylinder_fit(V1, c) for c in welded_components(V1, F1)]
            # match previous tracked pins to current state's components
            prev = pin_comps_prev[name]
            # find assignment prev -> comps_a
            pairs_prev = match_pins(prev, comps_a)
            # prev[i] corresponds to pin track i
            comps_for_track = [None] * len(prev)
            for i, j in pairs_prev:
                comps_for_track[i] = comps_a[j]
            # assignment current track -> comps_b
            pairs = match_pins(comps_for_track, comps_b)
            new_prev = [None] * len(prev)
            sx = surfaces[k + 1][name]
            for i, j in pairs:
                a = comps_for_track[i]
                b = comps_b[j]
                R = axis_rotation(a["axis"], b["axis"])
                t = b["centroid"] - R @ a["centroid"]
                T = np.eye(4)
                T[:3, :3] = R
                T[:3, 3] = t
                pin_chains[name][i]["frames"].append(
                    T @ pin_chains[name][i]["frames"][-1]
                )
                # residual: transformed sample points of the pin against target surface
                pts = a["sample"][::3] @ R.T + t
                res = rms_surface(pts, sx)
                if res > worst["rms"]:
                    worst = {"rms": res, "body": f"{name}[{i}]"}
                if res > SURFACE_LIMIT_MM:
                    over.append(f"{name}[{i}]={res:.3f}")
                new_prev[j] = b
            pin_comps_prev[name] = new_prev
        trans_frames.append(
            {
                "from": states[k]["name"],
                "to": states[k + 1]["name"],
                "worst_surface_rms_mm": round(worst["rms"], 4),
                "worst_body": worst["body"],
                "max_rotation_deg": round(max_rot, 2),
                "over_limit": len(over),
                "over_bodies": over[:8],
            }
        )
        flag = "  <-- " + ",".join(over[:4]) if over else ""
        print(
            f"\n{k:02d}->{k + 1:02d} {states[k]['name']:>16} -> {states[k + 1]['name']:<16} "
            f"worst {worst['rms']:.4f} mm ({worst['body']:<18}) max rot {max_rot:5.1f} deg{flag}",
            flush=True,
        )
    print(f" ({time.time() - t_start:.0f}s)")

    # orthonormalise accumulated rotations
    for name in A_state:
        for M in A_state[name][1:]:
            M[:3, :3] = project_so3(M[:3, :3])
    for name in PIN_BODIES:
        for pin in pin_chains[name]:
            for M in pin["frames"][1:]:
                M[:3, :3] = project_so3(M[:3, :3])

    bodies = {}
    for name in A_state:
        transforms = [
            A_state[name][mapping[i]].flatten().round(12).tolist()
            for i in range(len(sched["keys"]))
        ]
        bodies[name] = {
            "type": "distal_inherit"
            if name in pad_to_distal
            else ("fixed" if name == PALM else "rigid"),
            "transforms": transforms,
        }
    pins_out = {}
    for name in PIN_BODIES:
        pins_out[name] = []
        for pin in pin_chains[name]:
            transforms = [
                pin["frames"][mapping[i]].flatten().round(12).tolist()
                for i in range(len(sched["keys"]))
            ]
            pins_out[name].append(
                {
                    "base_centroid_mm": [round(x, 4) for x in pin["base_centroid"]],
                    "transforms": transforms,
                }
            )

    worst_all = max(trans_frames, key=lambda x: x["worst_surface_rms_mm"])
    palm = A_state[PALM]
    summary = {
        "residual_metric": "RMS distance (mm) from transformed base surface samples to the target state surface (point to triangle)",
        "max_surface_rms_mm": worst_all["worst_surface_rms_mm"],
        "worst_transition": f"{worst_all['from']} -> {worst_all['to']} ({worst_all['worst_body']})",
        "surface_rms_limit_mm": SURFACE_LIMIT_MM,
        "transitions_over_limit": sum(1 for t in trans_frames if t["over_limit"]),
        "palm_max_translation_mm": max(float(np.linalg.norm(M[:3, 3])) for M in palm),
        "palm_max_rotation_deg": max(
            float(np.degrees(np.arccos(np.clip((np.trace(M[:3, :3]) - 1) / 2, -1, 1))))
            for M in palm
        ),
        "pin_components": {n: len(pin_chains[n]) for n in PIN_BODIES},
        "approx_bodies": list(APPROX_BODIES),
        "approx_bodies_note": "actuator pushrods are pose-shaped in the CAD; they move with fitted rigid transforms and may deviate a few mm from the exact SolidCraft shape while fingers flex",
        "solver_seconds": round(time.time() - t_start, 1),
    }

    out = {
        "units": "transforms map open-pose base geometry (raw GLB millimetres) to key pose coordinates",
        "convention": "4x4 row-major, p_pose = M @ [p_base, 1]",
        "pose_source": sched["pose_source"],
        "keys": [
            {
                "index": i,
                "name": k["name"],
                "time_s": k["time_s"],
                "params": k["params"],
                "state": mapping[i],
            }
            for i, k in enumerate(sched["keys"])
        ],
        "body_names": [n for n in names if n not in PIN_BODIES],
        "bodies": bodies,
        "pins": pins_out,
        "transitions": trans_frames,
        "summary": summary,
    }
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print(f"wrote {OUT} ({OUT.stat().st_size} bytes)")
    print(
        f"max transition surface RMS: {summary['max_surface_rms_mm']:.4f} mm at {summary['worst_transition']}"
    )
    print(
        f"transitions over {SURFACE_LIMIT_MM} mm: {summary['transitions_over_limit']}"
    )
    print(
        f"palm drift: {summary['palm_max_translation_mm']:.6f} mm, {summary['palm_max_rotation_deg']:.6f} deg"
    )
    if summary["transitions_over_limit"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
