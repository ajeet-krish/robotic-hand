#!/usr/bin/env python3
"""Exact analytical 8-DOF forward kinematics for the Rev D Humanoid Dexterous Hand.

Maps Pose 1 Open base geometry (animation/assets/geo/hand_revD_open.glb, raw mm)
to any arbitrary 8-DOF parameter vector:
  (index_curl_deg, middle_curl_deg, ring_curl_deg, pinky_curl_deg,
   thumb_q_opp_deg, thumb_q_swing_deg, thumb_q_pron_deg, thumb_q_ip_deg)

Base Pose 1 Open: (5.0, 5.0, 5.0, 5.0, -30.0, 5.0, -60.0, 5.0)
"""

import argparse
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"

BASE_PARAMS = (5.0, 5.0, 5.0, 5.0, -30.0, 5.0, -60.0, 5.0)
FINGERS = ("index", "middle", "ring", "pinky")
PIN_BODIES = (
    "index_pins",
    "middle_pins",
    "ring_pins",
    "pinky_pins",
    "actuator_pins",
    "thumb_pins",
)

# ------------------------------------------------------------------ Rev D Finger constants (scripts/revD_kin_build.py + revD_actuator_build.py)

FINGER_CFG = {
    "index": dict(
        idx=1, x=-29.25, mz=92.0, scale=0.94,
        em=(-2.457305, -6.751390), L1=39.601837,
        rear=(-27.0, -5.0, 24.0),
    ),
    "middle": dict(
        idx=2, x=-9.75, mz=96.0, scale=1.00,
        em=(-2.459820, -6.758300), L1=42.149889,
        rear=(-12.0, 5.0, 26.0),
    ),
    "ring": dict(
        idx=3, x=9.75, mz=93.0, scale=0.95,
        em=(-2.457746, -6.752601), L1=40.025697,
        rear=(12.0, -5.0, 26.0),
    ),
    "pinky": dict(
        idx=4, x=29.25, mz=86.0, scale=0.78,
        em=(-2.448746, -6.727875), L1=32.876755,
        rear=(27.0, 5.0, 24.0),
    ),
}

LP0, LM0, LD0 = 44.0, 28.0, 24.0
PALM_ANCHOR_Y, PALM_ANCHOR_Z = 7.0, -4.0
L2B_Y, L2B_Z = 3.920845, -1.91331836
ED_Y, ED_Z = -3.079, -4.927
L2LEN = 26.04791016
HORN_Y, HORN_Z = 11.0, 8.0
FORK_Y, FORK_Z = 8.0, 12.0

# Rev D 4-DOF Thumb constants (scripts/revD_v2_thumb_build.py + revD_v2_prep.py)
THUMB_P0 = np.array([-44.0, 14.0, 27.029711272137785], dtype=np.float64)
THUMB_P1 = np.array([-44.0, 39.75, 27.029711272137785], dtype=np.float64)
THUMB_LP = 40.5
THUMB_EAR_Y0 = 6.25
THUMB_EAR_Z0 = 8.0
THUMB_LINK_X = -9.5
THUMB_LINK_A_Z = 17.5


# ------------------------------------------------------------------ SE(3) helpers


def rot_x(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def rot_y(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def act_canonical_rot(u: np.ndarray) -> np.ndarray:
    """ax = -asin(uy), ay = atan2(ux, uz), R = R_y(ay) @ R_x(ax)."""
    ux, uy, uz = float(u[0]), float(u[1]), float(u[2])
    ax = -math.degrees(math.asin(max(-1.0, min(1.0, uy))))
    ay = math.degrees(math.atan2(ux, uz))
    return rot_y(ay) @ rot_x(ax)


def rot_axis_angle(axis: np.ndarray, deg: float) -> np.ndarray:
    u = np.asarray(axis, dtype=np.float64)
    u = u / np.linalg.norm(u)
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    ux, uy, uz = u
    K = np.array([[0.0, -uz, uy], [uz, 0.0, -ux], [-uy, ux, 0.0]], dtype=np.float64)
    return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def make_rt(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    M = np.eye(4, dtype=np.float64)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def translate_rt(t) -> np.ndarray:
    return make_rt(np.eye(3, dtype=np.float64), np.asarray(t, dtype=np.float64))


def rigid_between_frames(p0: np.ndarray, R0: np.ndarray, p1: np.ndarray, R1: np.ndarray) -> np.ndarray:
    R = R1 @ R0.T
    t = p1 - R @ p0
    return make_rt(R, t)


def rot_about_point(axis: np.ndarray, origin: np.ndarray, deg: float) -> np.ndarray:
    R = rot_axis_angle(axis, deg)
    t = origin - R @ origin
    return make_rt(R, t)


# ------------------------------------------------------------------ Finger solver


def finger_state(name: str, curl_deg: float) -> dict:
    c = FINGER_CFG[name]
    s = c["scale"]
    x = c["x"]
    mz = c["mz"]
    Lp, Lm, Ld = LP0 * s, LM0 * s, LD0 * s
    emy, emz = c["em"]
    L1 = c["L1"]

    cr = math.radians(curl_deg)
    Py = Lp * math.sin(cr)
    Pz = Lp * math.cos(cr)
    PIP_y, PIP_z = Py, mz + Pz

    dy = PALM_ANCHOR_Y - Py
    dz = PALM_ANCHOR_Z - Pz
    D = math.hypot(dy, dz)
    r1 = math.hypot(emy, emz)
    chi1 = math.degrees(math.acos(np.clip((D * D + r1 * r1 - L1 * L1) / (2.0 * D * r1), -1.0, 1.0)))
    phie1 = math.degrees(math.atan2(emy, emz))
    thetad1 = math.degrees(math.atan2(dy, dz))
    gamma = thetad1 + chi1 - phie1
    beta = gamma - curl_deg

    By, Bz = L2B_Y * s, L2B_Z * s
    edy, edz = ED_Y * s, ED_Z * s
    l2 = L2LEN * s
    br = math.radians(beta)
    D2y = By - Lm * math.sin(br)
    D2z = Bz - Lm * math.cos(br)
    D2 = math.hypot(D2y, D2z)
    r2 = math.hypot(edy, edz)
    chi2 = math.degrees(math.acos(np.clip((D2 * D2 + r2 * r2 - l2 * l2) / (2.0 * D2 * r2), -1.0, 1.0)))
    phie2 = math.degrees(math.atan2(edy, edz))
    thetad2 = math.degrees(math.atan2(D2y, D2z))
    delta_p = thetad2 + chi2 - phie2
    delta = curl_deg + delta_p

    gr = math.radians(gamma)
    dr = math.radians(delta)
    DIP_y = PIP_y + Lm * math.sin(gr)
    DIP_z = PIP_z + Lm * math.cos(gr)

    L1_A = np.array([x, PALM_ANCHOR_Y, mz + PALM_ANCHOR_Z])
    L1_E = np.array([x, PIP_y + emy * math.cos(gr) + emz * math.sin(gr),
                     PIP_z - emy * math.sin(gr) + emz * math.cos(gr)])
    L1_psi = math.degrees(math.atan2(L1_E[1] - L1_A[1], L1_E[2] - L1_A[2]))

    L2_B = np.array([x, PIP_y + By * math.cos(cr) + Bz * math.sin(cr),
                     PIP_z - By * math.sin(cr) + Bz * math.cos(cr)])
    L2_E = np.array([x, DIP_y + edy * math.cos(dr) + edz * math.sin(dr),
                     DIP_z - edy * math.sin(dr) + edz * math.cos(dr)])
    L2_psi = math.degrees(math.atan2(L2_E[1] - L2_B[1], L2_E[2] - L2_B[2]))

    horn = np.array([x, HORN_Y * math.cos(cr) + HORN_Z * math.sin(cr),
                     mz - HORN_Y * math.sin(cr) + HORN_Z * math.cos(cr)])
    fork = np.array([x, FORK_Y * math.cos(cr) + FORK_Z * math.sin(cr),
                     mz - FORK_Y * math.sin(cr) + FORK_Z * math.cos(cr)])

    rear_pin = np.array(c["rear"], dtype=np.float64)
    act_vec = fork - rear_pin
    act_len = float(np.linalg.norm(act_vec))
    act_u = act_vec / act_len

    return dict(
        x=x,
        mcp=np.array([x, 0.0, mz]),
        pip=np.array([x, PIP_y, PIP_z]),
        dip=np.array([x, DIP_y, DIP_z]),
        curl=curl_deg,
        gamma=gamma,
        delta=delta,
        L1_A=L1_A,
        L1_E=L1_E,
        L1_psi=L1_psi,
        L2_B=L2_B,
        L2_E=L2_E,
        L2_psi=L2_psi,
        horn=horn,
        fork=fork,
        rear_pin=rear_pin,
        act_u=act_u,
        act_len=act_len,
    )


def thumb_frames(q_opp: float, q_swing: float, q_pron: float, q_ip: float) -> dict:
    W_yoke = rot_about_point(np.array([0.0, 1.0, 0.0]), THUMB_P0, q_opp)
    W_lug = W_yoke @ translate_rt(THUMB_P1) @ make_rt(rot_x(-q_swing), np.zeros(3))
    W_prox = W_lug @ make_rt(rot_z(q_pron), np.zeros(3))
    W_dist = W_prox @ translate_rt([0.0, 0.0, THUMB_LP]) @ make_rt(rot_x(-q_ip), np.zeros(3))

    ip_r = math.radians(q_ip)
    Ey = THUMB_EAR_Y0 * math.cos(ip_r) + THUMB_EAR_Z0 * math.sin(ip_r)
    Ez = THUMB_LP - THUMB_EAR_Y0 * math.sin(ip_r) + THUMB_EAR_Z0 * math.cos(ip_r)
    psi = math.degrees(math.atan2(Ey, Ez - THUMB_LINK_A_Z))
    W_link = W_prox @ translate_rt([THUMB_LINK_X, 0.0, THUMB_LINK_A_Z]) @ make_rt(rot_x(-psi), np.zeros(3))
    W_pin_e = W_prox @ translate_rt([0.0, Ey, Ez])

    return {
        "yoke": W_yoke,
        "lug": W_lug,
        "prox": W_prox,
        "dist": W_dist,
        "link": W_link,
        "pin_e": W_pin_e,
        "cmc_pt": (W_yoke @ np.append(THUMB_P1, 1.0))[:3],
        "ip_pt": (W_prox @ np.array([0.0, 0.0, THUMB_LP, 1.0]))[:3],
        "a_pt": (W_prox @ np.array([-8.45, 0.0, THUMB_LINK_A_Z, 1.0]))[:3],
        "e_pt": (W_prox @ np.array([-8.75, Ey, Ez, 1.0]))[:3],
    }


_BASE_FINGERS = {f: finger_state(f, BASE_PARAMS[i]) for i, f in enumerate(FINGERS)}
_BASE_THUMB = thumb_frames(*BASE_PARAMS[4:8])


def solve_pose(params, pin_base_centroids=None, spin_screw: bool = False):
    """Return (body_transforms, pin_transforms) mapping base Pose 1 Open -> params."""
    body_M = {}
    body_M["palm_frame"] = np.eye(4, dtype=np.float64)

    for i, f in enumerate(FINGERS):
        c = FINGER_CFG[f]
        b = _BASE_FINGERS[f]
        t = finger_state(f, float(params[i]))

        body_M[f"{f}_proximal"] = rigid_between_frames(b["mcp"], rot_x(-b["curl"]), t["mcp"], rot_x(-t["curl"]))
        body_M[f"{f}_middle"] = rigid_between_frames(b["pip"], rot_x(-b["gamma"]), t["pip"], rot_x(-t["gamma"]))
        M_dist = rigid_between_frames(b["dip"], rot_x(-b["delta"]), t["dip"], rot_x(-t["delta"]))
        body_M[f"{f}_distal"] = M_dist
        body_M[f"{f}_pad"] = M_dist.copy()

        body_M[f"{f}_link1"] = rigid_between_frames(b["L1_A"], rot_x(-b["L1_psi"]), t["L1_A"], rot_x(-t["L1_psi"]))
        body_M[f"{f}_link2"] = rigid_between_frames(b["L2_B"], rot_x(-b["L2_psi"]), t["L2_B"], rot_x(-t["L2_psi"]))

        idx = c["idx"]
        p_rear = np.array(c["rear"], dtype=np.float64)
        v0 = b["horn"] - p_rear
        v1 = t["horn"] - p_rear
        L0 = float(np.linalg.norm(v0))
        L1 = float(np.linalg.norm(v1))
        u0 = v0 / L0
        u1 = v1 / L1
        dL = L1 - L0
        R0 = act_canonical_rot(u0)
        R1 = act_canonical_rot(u1)
        R_rel = R1 @ R0.T
        M_stator = make_rt(R_rel, p_rear - R_rel @ p_rear)
        if spin_screw:
            theta_screw = 360.0 * dL / 1.0
            R_screw = R1 @ rot_z(theta_screw) @ R0.T
            M_screw = make_rt(R_screw, p_rear - R_screw @ p_rear)
        else:
            M_screw = M_stator.copy()
        M_trans = make_rt(R_rel, (p_rear + u1 * dL) - R_rel @ p_rear)
        body_M[f"actuator_{idx}_housing"] = M_stator
        body_M[f"actuator_{idx}_collar"] = M_stator.copy()
        body_M[f"actuator_{idx}_screw"] = M_screw
        body_M[f"actuator_{idx}_nut"] = M_trans
        body_M[f"actuator_{idx}_slider_rod"] = M_trans.copy()
        body_M[f"actuator_{idx}_jam_nut"] = M_trans.copy()
        body_M[f"actuator_{idx}_clevis"] = M_trans.copy()

    # ---- Rev D 4-DOF Thumb
    tf = thumb_frames(float(params[4]), float(params[5]), float(params[6]), float(params[7]))
    tb = _BASE_THUMB

    body_M["thumb_cmc_housing"] = np.eye(4, dtype=np.float64)
    body_M["thumb_cmc_yoke"] = tf["yoke"] @ np.linalg.inv(tb["yoke"])
    body_M["thumb_swivel_lug"] = tf["lug"] @ np.linalg.inv(tb["lug"])
    M_prox = tf["prox"] @ np.linalg.inv(tb["prox"])
    body_M["thumb_pron_collar"] = M_prox.copy()
    body_M["thumb_proximal"] = M_prox.copy()
    M_dist = tf["dist"] @ np.linalg.inv(tb["dist"])
    body_M["thumb_distal"] = M_dist
    body_M["thumb_pad"] = M_dist.copy()
    body_M["thumb_link1"] = tf["link"] @ np.linalg.inv(tb["link"])

    # ---- Pins
    pin_M = {}
    if pin_base_centroids is not None:
        pin_M["actuator_pins"] = [np.eye(4, dtype=np.float64) for _ in pin_base_centroids["actuator_pins"]]

        for f in FINGERS:
            b = _BASE_FINGERS[f]
            t = finger_state(f, float(params[FINGERS.index(f)]))
            joints = [
                ("mcp", b["mcp"], t["mcp"]),
                ("pip", b["pip"], t["pip"]),
                ("dip", b["dip"], t["dip"]),
                ("L1_A", b["L1_A"], t["L1_A"]),
                ("L1_E", b["L1_E"], t["L1_E"]),
                ("L2_B", b["L2_B"], t["L2_B"]),
                ("L2_E", b["L2_E"], t["L2_E"]),
                ("horn", b["horn"], t["horn"]),
            ]
            plist = []
            for ctr in pin_base_centroids[f"{f}_pins"]:
                best = min(joints, key=lambda j: math.hypot(ctr[1] - j[1][1], ctr[2] - j[1][2]))
                plist.append(make_rt(np.eye(3), best[2] - best[1]))
            pin_M[f"{f}_pins"] = plist

        M_pin_e = tf["pin_e"] @ np.linalg.inv(tb["pin_e"])
        thumb_targets = [
            (tb["cmc_pt"], body_M["thumb_cmc_yoke"]),
            (tb["ip_pt"], M_prox),
            (tb["a_pt"], M_prox),
            (tb["e_pt"], M_pin_e),
        ]
        tlist = []
        for ctr in pin_base_centroids["thumb_pins"]:
            best_M = min(thumb_targets, key=lambda jt: float(np.linalg.norm(ctr - jt[0])))[1]
            tlist.append(best_M.copy())
        pin_M["thumb_pins"] = tlist

    return body_M, pin_M


# ------------------------------------------------------------------ Verification against SolidCraft GLBs


def read_glb(path: Path) -> dict:
    data = path.read_bytes()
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
        comp = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[acc["componentType"]]
        ncomp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
        return np.frombuffer(binary, dtype=comp, count=acc["count"] * ncomp, offset=start).reshape(-1, ncomp)

    out = {}
    for node in gltf["nodes"]:
        if "mesh" not in node:
            continue
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        V = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        F = accessor(prim["indices"]).astype(np.int64).reshape(-1, 3)
        out[node["name"]] = (V, F)
    return out


def welded_components(verts: np.ndarray, faces: np.ndarray, tol: float = 1e-4):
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


def sample_surface(V: np.ndarray, F: np.ndarray, n: int = 800, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    v0, v1, v2 = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    areas = 0.5 * np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
    probs = areas / areas.sum()
    idx = rng.choice(len(F), size=n, p=probs)
    r1 = np.sqrt(rng.random(n))[:, None]
    r2 = rng.random(n)[:, None]
    return (1 - r1) * v0[idx] + r1 * (1 - r2) * v1[idx] + (r1 * r2) * v2[idx]


def _point_tri_dist2(p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray) -> np.ndarray:
    """Exact squared distance from p (N,3) to triangles (a,b,c) (N,3) each."""
    ab = b - a
    ac = c - a
    ap = p - a
    d1 = np.einsum("ij,ij->i", ab, ap)
    d2 = np.einsum("ij,ij->i", ac, ap)
    d3 = np.einsum("ij,ij->i", ab, p - b)
    d4 = np.einsum("ij,ij->i", ac, p - b)
    d5 = np.einsum("ij,ij->i", ab, p - c)
    d6 = np.einsum("ij,ij->i", ac, p - c)

    # Barycentric / Voronoi region projection
    n = np.cross(ab, ac)
    n2 = np.einsum("ij,ij->i", n, n) + 1e-30
    # Compute projection onto triangle plane and clamp if outside, or simpler:
    # Use standard Ericson ClosestPtPointTriangle vectorized
    vc = d1 * d4 - d3 * d2
    vb = d5 * d2 - d1 * d6
    va = d3 * d6 - d5 * d4

    denom_bc = (d4 - d3) + (d5 - d6)
    u_bc = np.clip((d4 - d3) / np.where(np.abs(denom_bc) > 1e-30, denom_bc, 1.0), 0.0, 1.0)
    v_ab = np.clip(d1 / np.where(np.abs(d1 - d3) > 1e-30, d1 - d3, 1.0), 0.0, 1.0)
    w_ac = np.clip(d2 / np.where(np.abs(d2 - d6) > 1e-30, d2 - d6, 1.0), 0.0, 1.0)

    denom = va + vb + vc
    denom_safe = np.where(np.abs(denom) > 1e-30, denom, 1.0)
    v_in = vb / denom_safe
    w_in = vc / denom_safe
    closest = a + ab * v_in[:, None] + ac * w_in[:, None]

    # Region overrides (reverse order so vertices win)
    m_ab = (vc <= 0.0) & (d1 >= 0.0) & (d3 <= 0.0)
    closest = np.where(m_ab[:, None], a + ab * v_ab[:, None], closest)
    m_ac = (vb <= 0.0) & (d2 >= 0.0) & (d6 <= 0.0)
    closest = np.where(m_ac[:, None], a + ac * w_ac[:, None], closest)
    m_bc = (va <= 0.0) & ((d4 - d3) >= 0.0) & ((d5 - d6) >= 0.0)
    closest = np.where(m_bc[:, None], b + (c - b) * u_bc[:, None], closest)
    m_a = (d1 <= 0.0) & (d2 <= 0.0)
    closest = np.where(m_a[:, None], a, closest)
    m_b = (d3 >= 0.0) & (d4 <= d3)
    closest = np.where(m_b[:, None], b, closest)
    m_c = (d6 >= 0.0) & (d5 <= d6)
    closest = np.where(m_c[:, None], c, closest)

    diff = p - closest
    return np.einsum("ij,ij->i", diff, diff)


class SurfaceIndex:
    def __init__(self, V: np.ndarray, F: np.ndarray):
        from scipy.spatial import cKDTree
        self.V = V
        self.F = F
        v0, v1, v2 = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        areas = 0.5 * np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
        # Include top-40 largest triangles globally so long bars/plates are never missed
        self.large_tris = np.argsort(areas)[-min(40, len(F)):]
        tri_pts = np.vstack([(v0 + v1 + v2) / 3.0, v0, v1, v2])
        self.tri_idx = np.tile(np.arange(len(F)), 4)
        self.tree = cKDTree(tri_pts)

    def dist2(self, q: np.ndarray) -> np.ndarray:
        best = np.full(len(q), np.inf, dtype=np.float64)
        if len(self.F) <= 500:
            for ti in range(len(self.F)):
                f = self.F[ti]
                a = np.broadcast_to(self.V[f[0]], q.shape)
                b = np.broadcast_to(self.V[f[1]], q.shape)
                c = np.broadcast_to(self.V[f[2]], q.shape)
                best = np.minimum(best, _point_tri_dist2(q, a, b, c))
            return best
        for ti in self.large_tris:
            f = self.F[ti]
            a = np.broadcast_to(self.V[f[0]], q.shape)
            b = np.broadcast_to(self.V[f[1]], q.shape)
            c = np.broadcast_to(self.V[f[2]], q.shape)
            best = np.minimum(best, _point_tri_dist2(q, a, b, c))
        k = min(24, len(self.tri_idx))
        _, nn = self.tree.query(q, k=k)
        if k == 1:
            nn = nn[:, None]
        for j in range(k):
            f = self.F[self.tri_idx[nn[:, j]]]
            d2 = _point_tri_dist2(q, self.V[f[:, 0]], self.V[f[:, 1]], self.V[f[:, 2]])
            best = np.minimum(best, d2)
        return best


def verify_against_glbs():
    base_glb = read_glb(ANIM / "assets" / "geo" / "hand_revD_open.glb")
    pin_base_centroids = {}
    pin_base_samples = {}
    for p in PIN_BODIES:
        V, F = base_glb[p]
        comps = welded_components(V, F)
        info = []
        for c in comps:
            vid = np.unique(c.reshape(-1))
            ctr = V[vid].mean(0)
            info.append((ctr, c))
        info.sort(key=lambda x: (round(x[0][0], 2), round(x[0][1], 2), round(x[0][2], 2)))
        pin_base_centroids[p] = [x[0] for x in info]
        pin_base_samples[p] = [sample_surface(V, x[1], 400, seed=7 + i) for i, x in enumerate(info)]

    tests = [
        ("RevD Pose 2 Pinch", ANIM / "build" / "revD_keys" / "revD_pinch.glb",
         (60.37926488, 20.0, 30.0, 40.0, 15.061, -1.3584, 0.0, 1.3584)),
        ("RevD Pose 3 Fist", ANIM / "build" / "revD_keys" / "revD_fist.glb",
         (85.0, 85.0, 85.0, 85.0, 38.0, 26.0, -165.0, 20.0)),
        ("RevD Pose 4 Thumbs-Up", ANIM / "build" / "revD_keys" / "revD_thumbs_up.glb",
         (85.0, 85.0, 85.0, 85.0, -30.0, 0.0, -90.0, 3.0)),
    ]

    all_ok = True
    for label, path, params in tests:
        print(f"\n=== Verifying {label} ({path.name}) ===")
        tgt_glb = read_glb(path)
        body_M, pin_M = solve_pose(params, pin_base_centroids, spin_screw=False)

        worst_body = ("", 0.0)
        over = []
        for name, (V0, F0) in base_glb.items():
            if name in PIN_BODIES:
                continue
            pts = sample_surface(V0, F0, 1200, seed=42)
            M = body_M[name]
            pts_t = pts @ M[:3, :3].T + M[:3, 3]
            sx = SurfaceIndex(*tgt_glb[name])
            rms = float(np.sqrt(sx.dist2(pts_t).mean()))
            if rms > worst_body[1]:
                worst_body = (name, rms)
            if rms > 0.30:
                over.append((name, rms))

        worst_pin = ("", 0.0)
        for p in PIN_BODIES:
            sx = SurfaceIndex(*tgt_glb[p])
            for idx, (pts, M) in enumerate(zip(pin_base_samples[p], pin_M[p])):
                pts_t = pts @ M[:3, :3].T + M[:3, 3]
                rms = float(np.sqrt(sx.dist2(pts_t).mean()))
                if rms > worst_pin[1]:
                    worst_pin = (f"{p}[{idx}]", rms)
                if rms > 0.25:
                    over.append((f"{p}[{idx}]", rms))

        print(f"  Worst rigid body : {worst_body[0]:22s} RMS = {worst_body[1]:.4f} mm")
        print(f"  Worst pin        : {worst_pin[0]:22s} RMS = {worst_pin[1]:.4f} mm")
        if over:
            all_ok = False
            print("  OVER LIMIT:")
            for n, r in over:
                print(f"    {n:24s} {r:.4f} mm")
        else:
            print("  PASS: all rigid bodies < 0.30 mm and pins < 0.25 mm RMS!")

    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--verify", action="store_true")
    args = ap.parse_args()
    if args.verify:
        verify_against_glbs()
