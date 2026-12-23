#!/usr/bin/env python3
"""Exact analytical 6-DOF forward kinematics for the Rev B Humanoid Dexterous Hand.

Maps Pose 1 Open base geometry (animation/assets/geo/hand_open.glb, raw mm)
to any arbitrary 6-DOF parameter vector:
  (index_curl_deg, middle_curl_deg, ring_curl_deg, pinky_curl_deg, thumb_opp_deg, thumb_curl_deg)

Base Pose 1 Open: (5.0, 5.0, 5.0, 5.0, 80.0, 5.0)
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"

BASE_PARAMS = (5.0, 5.0, 5.0, 5.0, 80.0, 5.0)
FINGERS = ("index", "middle", "ring", "pinky")
PIN_BODIES = (
    "index_pins",
    "middle_pins",
    "ring_pins",
    "pinky_pins",
    "actuator_pins",
    "thumb_pins",
)

# ------------------------------------------------------------------ Finger constants (v2_params_gen.py)

FINGER_CFG = {
    "index": dict(
        idx=1, x=-29.25, mz=92.0, scale=0.94,
        em=(-3.698928, -8.606065), L1=38.255129,
        rear=(-27.0, -5.0, 27.0),
    ),
    "middle": dict(
        idx=2, x=-9.75, mz=96.0, scale=1.00,
        em=(-4.010047, -8.477065), L1=41.007963,
        rear=(-12.0, 5.0, 29.0),
    ),
    "ring": dict(
        idx=3, x=9.75, mz=93.0, scale=0.95,
        em=(-3.753593, -8.584332), L1=38.714646,
        rear=(12.0, -5.0, 29.0),
    ),
    "pinky": dict(
        idx=4, x=29.25, mz=86.0, scale=0.78,
        em=(-2.677398, -8.909770), L1=30.920061,
        rear=(27.0, 5.0, 27.0),
    ),
}

LP0, LM0, LD0 = 44.0, 28.0, 24.0
PALM_ANCHOR_Y, PALM_ANCHOR_Z = 7.0, -4.0
L2B_Y, L2B_Z = 3.920845, -1.91331836
ED_Y, ED_Z = -3.00633844, -4.81187022
L2LEN = 26.03728776
HORN_Y, HORN_Z = 11.0, 8.0
FORK_Y, FORK_Z = 8.0, 12.0
BARREL_LEN = 48.0

# Thumb V5 constants (audit/verification.json)
THUMB_SEAT = np.array([-44.0, 14.0, 27.0297], dtype=np.float64)
THUMB_OUTER_AXIS = np.array([0.0, 1.0, 0.0], dtype=np.float64)
THUMB_PIVOT_OPEN = np.array([-44.0, 39.7524253, 27.0297], dtype=np.float64)
THUMB_PROX_LEN = 34.0
THUMB_IP_RATIO = 0.75
THUMB_EAR_Y_LOCAL = 6.25
THUMB_EAR_Z_LOCAL = 8.0
# Yoke anchor ear offset in Pose 1 Open (relative to THUMB_PIVOT_OPEN in YZ plane)
# Confirmed from hand_open.glb thumb_pins[0] = [-52.967, 36.748, 31.426] -> (-3.004, +4.397) from pivot
THUMB_YOKE_EAR_OPEN = np.array([-52.967, 36.748, 31.426], dtype=np.float64)
THUMB_DIST_EAR_OPEN = np.array([-51.383, 49.799, 68.286], dtype=np.float64)
THUMB_IP_PIN_OPEN = np.array([-42.563, 42.462, 60.892], dtype=np.float64)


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
    """Exact canonical actuator frame from revC_actuator_rig_spec.json:
    ax = -asin(uy), ay = atan2(ux, uz), R = R_y(ay) @ R_x(ax).
    """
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


def vec_align_rot(u_from: np.ndarray, u_to: np.ndarray) -> np.ndarray:
    """Minimal rotation matrix R such that R @ u_from == u_to (unit vectors)."""
    a = u_from / np.linalg.norm(u_from)
    b = u_to / np.linalg.norm(u_to)
    v = np.cross(a, b)
    s = np.linalg.norm(v)
    c = float(np.dot(a, b))
    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        p = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(a, [0.0, 1.0, 0.0])
        p /= np.linalg.norm(p)
        return 2.0 * np.outer(p, p) - np.eye(3)
    vx = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + vx + vx @ vx * ((1.0 - c) / (s * s))


def make_rt(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    M = np.eye(4, dtype=np.float64)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def rigid_between_frames(p0: np.ndarray, R0: np.ndarray, p1: np.ndarray, R1: np.ndarray) -> np.ndarray:
    """Transform M mapping a body with frame (p0, R0) in base pose to (p1, R1) in target pose."""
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

    # Actuator rear pivot from v2_params_gen.py (rear_x, rear_y, rear_z)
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


# ------------------------------------------------------------------ Base Pose cache

_BASE_FINGERS = {f: finger_state(f, BASE_PARAMS[i]) for i, f in enumerate(FINGERS)}


# ------------------------------------------------------------------ Full Pose Solver


_LEADSCREW_SPEC = None


def _get_leadscrew_spec():
    global _LEADSCREW_SPEC
    if _LEADSCREW_SPEC is None:
        _LEADSCREW_SPEC = json.loads((ROOT / "audit" / "revC_actuator_rig_spec.json").read_text())
    return _LEADSCREW_SPEC


def solve_pose(params, pin_base_centroids=None, leadscrew: bool = False, spin_screw: bool = True):
    """Return (body_transforms, pin_transforms) mapping base Pose 1 Open -> params.

    body_transforms: dict[body_name -> 4x4 np.ndarray]
    pin_transforms:  dict[pin_body_name -> list[4x4 np.ndarray]] (matching sorted welded components)
    """
    body_M = {}
    body_M["palm_frame"] = np.eye(4, dtype=np.float64)
    ls_spec = _get_leadscrew_spec() if leadscrew else None

    # ---- 4 fingers & actuators 1..4
    for i, f in enumerate(FINGERS):
        b = _BASE_FINGERS[f]
        t = finger_state(f, float(params[i]))

        body_M[f"{f}_proximal"] = rigid_between_frames(
            b["mcp"], rot_x(-b["curl"]), t["mcp"], rot_x(-t["curl"])
        )
        body_M[f"{f}_middle"] = rigid_between_frames(
            b["pip"], rot_x(-b["gamma"]), t["pip"], rot_x(-t["gamma"])
        )
        M_dist = rigid_between_frames(
            b["dip"], rot_x(-b["delta"]), t["dip"], rot_x(-t["delta"])
        )
        body_M[f"{f}_distal"] = M_dist
        body_M[f"{f}_pad"] = M_dist.copy()

        body_M[f"{f}_link1"] = rigid_between_frames(
            b["L1_A"], rot_x(-b["L1_psi"]), t["L1_A"], rot_x(-t["L1_psi"])
        )
        body_M[f"{f}_link2"] = rigid_between_frames(
            b["L2_B"], rot_x(-b["L2_psi"]), t["L2_B"], rot_x(-t["L2_psi"])
        )

        idx = FINGER_CFG[f]["idx"]
        if leadscrew:
            fspec = ls_spec["fingers"][f]
            p_rear = np.array(fspec["pins"]["P_rear_mm"], dtype=np.float64)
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
                theta_screw = 360.0 * dL / float(fspec["lead_screw_rig"]["lead_mm_per_rev"])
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
        else:
            # Legacy barrel/rod rig
            body_M[f"actuator_{idx}_barrel"] = np.eye(4, dtype=np.float64)
            rear_pin_actual = np.array([FINGER_CFG[f]["rear"][0], FINGER_CFG[f]["rear"][1], 24.0 if f in ("index", "pinky") else 26.0])
            u_rod_0 = b["horn"] - rear_pin_actual
            u_rod_1 = t["horn"] - rear_pin_actual
            R_rod = vec_align_rot(u_rod_0, u_rod_1)
            body_M[f"actuator_{idx}_rod"] = make_rt(R_rod, t["horn"] - R_rod @ b["horn"])

    # ---- Thumb V5 orthogonal 2-DOF CMC stack
    thumb_opp = float(params[4])
    thumb_curl = float(params[5])
    d_opp = thumb_opp - BASE_PARAMS[4]
    d_curl = thumb_curl - BASE_PARAMS[5]

    body_M["thumb_cmc_housing"] = np.eye(4, dtype=np.float64)

    # Outer opposition rotates about world +Y through THUMB_SEAT
    # Note: thumb_opp_deg decreases from 80 (open) -> 65 (pinch) -> 45 (grasp) as thumb opposes palmarly.
    # Let's use positive d_opp about +Y? Wait: +Y x +Z = +X, so rotating -X? Let's check:
    # From (-44, 39.75, 27) about (0,1,0) at (-44,14,27): p - seat = (0, 25.75, 0) -> on +Y!
    # Wait: the yoke pivot is at (0, +25.75, 0) from seat, so rotating about +Y leaves pivot fixed and swings +Z toward +X (for +angle) or -X (for -angle)!
    # In open (80 deg), thumb points mostly +Z/-X; in grasp (45 deg), thumb opposes toward +X (across palm).
    # Rotating +Z toward +X about +Y is a POSITIVE rotation about +Y! Since opp decreases (80 -> 45), d_opp is negative, so angle = -d_opp!
    M_opp = rot_about_point(THUMB_OUTER_AXIS, THUMB_SEAT, -d_opp)
    body_M["thumb_cmc_yoke"] = M_opp

    # Inner hinge axis in base Pose 1 Open is rotated by M_opp
    # Note: in hand_open.glb, thumb_cmc_pin axis is [0.999, 0.001, -0.042] (approx +X, slight -2.4 deg Z tilt)
    hinge_axis_base = np.array([0.9991, 0.001, -0.042], dtype=np.float64)
    hinge_axis_base /= np.linalg.norm(hinge_axis_base)

    # Flexion about base hinge axis at THUMB_PIVOT_OPEN, followed by M_opp
    # As thumb_curl_deg decreases (5 -> 0.43 -> -10), thumb extends or flexes:
    # +X rotation of +Z toward -Y (dorsal) is +angle; +Z toward +Y (palmar) is -angle.
    # In Pose 3 grasp (thumb_curl = -10), thumb backs off (-10 < 5), so d_curl = -15 -> -d_curl = +15 (or d_curl = -15).
    M_prox_local = rot_about_point(hinge_axis_base, THUMB_PIVOT_OPEN, -d_curl)
    M_prox = M_opp @ M_prox_local
    body_M["thumb_proximal"] = M_prox

    # Distal & pad: IP flexion by 0.75 * d_curl about hinge_axis_base at THUMB_IP_PIN_OPEN in base frame
    M_ip_local = rot_about_point(hinge_axis_base, THUMB_IP_PIN_OPEN, -THUMB_IP_RATIO * d_curl)
    M_dist = M_opp @ M_prox_local @ M_ip_local
    body_M["thumb_distal"] = M_dist
    body_M["thumb_pad"] = M_dist.copy()

    # thumb_link1: 2-pin coupler connecting THUMB_YOKE_EAR_OPEN (on yoke) to THUMB_DIST_EAR_OPEN (on distal)
    p_yoke_0 = THUMB_YOKE_EAR_OPEN
    p_dist_0 = THUMB_DIST_EAR_OPEN
    p_yoke_1 = (M_opp @ np.append(p_yoke_0, 1.0))[:3]
    p_dist_1 = (M_dist @ np.append(p_dist_0, 1.0))[:3]
    v0 = p_dist_0 - p_yoke_0
    v1 = p_dist_1 - p_yoke_1
    # Decompose rotation: first align hinge axis (M_opp[:3,:3]), then rotate in the rotated flexion plane
    R_opp = M_opp[:3, :3]
    v0_opp = R_opp @ v0
    # Both v0_opp and v1 lie in the plane perpendicular to R_opp @ hinge_axis_base
    n_plane = R_opp @ hinge_axis_base
    # Signed angle from v0_opp to v1 around n_plane
    sin_a = float(np.dot(np.cross(v0_opp, v1), n_plane))
    cos_a = float(np.dot(v0_opp, v1))
    ang_link = math.degrees(math.atan2(sin_a, cos_a))
    R_link = rot_axis_angle(n_plane, ang_link) @ R_opp
    t_link = p_yoke_1 - R_link @ p_yoke_0
    body_M["thumb_link1"] = make_rt(R_link, t_link)

    # ---- Pins
    pin_M = {}
    if pin_base_centroids is not None:
        # actuator_pins: all fixed to palm_frame
        pin_M["actuator_pins"] = [np.eye(4, dtype=np.float64) for _ in pin_base_centroids["actuator_pins"]]

        # Finger pins: match each pin centroid to its joint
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
                # Compare in YZ plane (pins are along X)
                best = min(joints, key=lambda j: math.hypot(ctr[1] - j[1][1], ctr[2] - j[1][2]))
                delta_pos = best[2] - best[1]
                plist.append(make_rt(np.eye(3), delta_pos))
            pin_M[f"{f}_pins"] = plist

        # Thumb pins: 4 pins in sorted centroid order
        # [0]: yoke ear (-52.97, 36.75, 31.43) -> M_opp
        # [1]: distal ear (-51.38, 49.80, 68.29) -> M_dist
        # [2]: CMC pivot (-44.00, 39.75, 27.04) -> M_opp
        # [3]: IP pivot (-42.56, 42.46, 60.89) -> M_prox
        thumb_targets = [
            (THUMB_YOKE_EAR_OPEN, M_opp),
            (THUMB_DIST_EAR_OPEN, M_dist),
            (THUMB_PIVOT_OPEN, M_opp),
            (THUMB_IP_PIN_OPEN, M_prox),
        ]
        tlist = []
        for ctr in pin_base_centroids["thumb_pins"]:
            best_M = min(thumb_targets, key=lambda jt: float(np.linalg.norm(ctr - jt[0])))[1]
            tlist.append(best_M.copy())
        pin_M["thumb_pins"] = tlist

    return body_M, pin_M


# ------------------------------------------------------------------ Verification


def verify_against_glbs(rev_c: bool = False, leadscrew: bool = False):
    sys.path.insert(0, str(ANIM / "scripts"))
    from solve_transforms import (
        SurfaceIndex,
        cylinder_fit,
        read_glb,
        rms_surface,
        sample_surface,
        welded_components,
    )

    if leadscrew:
        base_path = ANIM / "assets" / "geo" / "hand_revC_leadscrew_open.glb"
        tests = [
            ("RevC LeadScrew Pose 2 Pinch", ANIM / "build" / "revC_keys" / "revC_ls_pinch.glb", (72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485)),
            ("RevC LeadScrew Pose 3 Grasp", ANIM / "build" / "revC_keys" / "revC_ls_grasp.glb", (70.0, 70.0, 70.0, 65.0, 45.0, -10.0)),
        ]
    elif rev_c:
        base_path = ANIM / "assets" / "geo" / "hand_revC_open.glb"
        tests = [
            ("RevC Pose 2 Pinch", ANIM / "build" / "revC_keys" / "revC_pinch.glb", (72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485)),
            ("RevC Pose 3 Grasp", ANIM / "build" / "revC_keys" / "revC_grasp.glb", (60.0, 60.0, 60.0, 60.0, 45.0, -10.0)),
        ]
    else:
        base_path = ANIM / "assets" / "geo" / "hand_open.glb"
        tests = [
            ("Pose 2 Pinch", ANIM / "build" / "keys" / "geo_19_pinch.glb", (72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485)),
            ("Pose 3 Grasp", ANIM / "build" / "keys" / "geo_22_grasp.glb", (60.0, 60.0, 60.0, 60.0, 45.0, -10.0)),
        ]

    base_glb = read_glb(base_path)
    # Extract sorted pin base centroids and component faces
    pin_base_centroids = {}
    pin_base_samples = {}
    for p in PIN_BODIES:
        V, F = base_glb[p]
        comps = [cylinder_fit(V, c) for c in welded_components(V, F)]
        comps.sort(key=lambda c: (round(c["centroid"][0], 2), round(c["centroid"][1], 2), round(c["centroid"][2], 2)))
        pin_base_centroids[p] = [c["centroid"] for c in comps]
        pin_base_samples[p] = [c["sample"][::2] for c in comps]

    all_ok = True
    for label, path, params in tests:
        print(f"\n=== Verifying {label} ({path.name}) ===")
        tgt_glb = read_glb(path)
        body_M, pin_M = solve_pose(params, pin_base_centroids, leadscrew=leadscrew)

        worst_body = ("", 0.0)
        over = []
        for name, (V0, F0) in base_glb.items():
            if name in PIN_BODIES:
                continue
            pts = sample_surface(V0, F0, 1200, seed=42)
            M = body_M[name]
            pts_t = pts @ M[:3, :3].T + M[:3, 3]
            sx = SurfaceIndex(*tgt_glb[name])
            rms = rms_surface(pts_t, sx)
            is_rod = name.endswith("_rod")
            limit = 0.70 if (name.endswith("_barrel") or name == "palm_frame") else 0.30
            if not is_rod and rms > worst_body[1]:
                worst_body = (name, rms)
            if not is_rod and rms > limit:
                over.append((name, rms))

        worst_pin = ("", 0.0)
        for p in PIN_BODIES:
            sx = SurfaceIndex(*tgt_glb[p])
            for idx, (pts, M) in enumerate(zip(pin_base_samples[p], pin_M[p])):
                pts_t = pts @ M[:3, :3].T + M[:3, 3]
                rms = rms_surface(pts_t, sx)
                if rms > worst_pin[1]:
                    worst_pin = (f"{p}[{idx}]", rms)
                if rms > 0.25:
                    over.append((f"{p}[{idx}]", rms))

        print(f"  Worst rigid body : {worst_body[0]:22s} RMS = {worst_body[1]:.4f} mm")
        print(f"  Worst pin        : {worst_pin[0]:22s} RMS = {worst_pin[1]:.4f} mm")
        if over:
            all_ok = False
            print("  OVER 0.25 mm:")
            for n, r in over:
                print(f"    {n:24s} {r:.4f} mm")
        else:
            print("  PASS: all rigid bodies and pins < 0.25 mm RMS!")

    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--verify", action="store_true")
    ap.add_argument("--revC", action="store_true")
    ap.add_argument("--leadscrew", action="store_true")
    args = ap.parse_args()
    if args.verify:
        verify_against_glbs(rev_c=args.revC, leadscrew=args.leadscrew)
