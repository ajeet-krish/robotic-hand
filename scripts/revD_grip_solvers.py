#!/usr/bin/env python3
"""Shared Rev D grip pose and prop-placement solvers for stills and video.

The pose parameter sets below were solved against the locked SolidCraft Rev D
master without changing any CAD geometry. Both render_hand_revD_stills.py and
animation/scripts/render_hand_revD_video.py import this module, so the bar
enclosure and sideways M4 nut placement are computed with the same rules.

All geometry inputs are dictionaries body_name -> (N, 3) float array in CAD
millimetres, Z up, palmar +Y.
"""

import math
import numpy as np

# ------------------------------------------------------------------ Solved poses

# Sideways M4 nut pinch: pad planes parallel (0.54 deg), plane separation
# 6.9998 mm, Middle/Ring/Pinky cascade [15, 28, 42] deg.
PINCH_PARAMS = {
    "index_curl_deg": "61.5400 deg",
    "middle_curl_deg": "15 deg",
    "ring_curl_deg": "28 deg",
    "pinky_curl_deg": "42 deg",
    "thumb_q_opp_deg": "13.46199 deg",
    "thumb_q_swing_deg": "-9.28 deg",
    "thumb_q_pron_deg": "17.2718 deg",
    "thumb_q_ip_deg": "10.45 deg",
}
PINCH_ARRAY = (
    61.5400,
    15.0,
    28.0,
    42.0,
    13.46199,
    -9.28,
    17.2718,
    10.45,
)

# Ø28.0 mm bar enclosure: MCP 63.94 / 66.782 / 64.421 / 51.281 deg,
# pronated thumb 32.736 / 10.855 / -145.000 / -8.661 deg.
BAR_GRIP_PARAMS = {
    "index_curl_deg": "63.94 deg",
    "middle_curl_deg": "66.782 deg",
    "ring_curl_deg": "64.421 deg",
    "pinky_curl_deg": "51.281 deg",
    "thumb_q_opp_deg": "32.73565 deg",
    "thumb_q_swing_deg": "10.85468 deg",
    "thumb_q_pron_deg": "-144.99994 deg",
    "thumb_q_ip_deg": "-8.66095 deg",
}
BAR_GRIP_ARRAY = (
    63.94,
    66.782,
    64.421,
    51.281,
    32.73565,
    10.85468,
    -144.99994,
    -8.66095,
)

# ------------------------------------------------------------------ Bar constants

BAR_DIAMETER_MM = 28.0
BAR_RADIUS_MM = 14.0
BAR_LENGTH_SOLO_MM = 210.0
BAR_LENGTH_LINEUP_MM = 175.0
BAR_GRIP_ZONE_MM = 120.0
BAR_CHAMFER_MM = 1.5
BAR_KNURL_PITCH_MM = 3.0
BAR_KNURL_DEPTH_MM = 0.55
BAR_AXIS_CENTER_MM = (-5.0, 32.858, 85.309)
BAR_AXIS_CENTER = np.array(BAR_AXIS_CENTER_MM, dtype=np.float64)
BAR_TARGET_PREFIXES = ("proximal", "middle", "pad")

# ------------------------------------------------------------------ M4 nut constants

NUT_ACROSS_FLATS_MM = 7.0
NUT_ACROSS_CORNERS_MM = 8.08
NUT_NOMINAL_THICKNESS_MM = 3.20
NUT_BORE_MAJOR_MM = 3.30
NUT_PITCH_MM = 0.70
NUT_CROWN_CHAMFER_ANGLE_DEG = 30.0
NUT_FIT_CLEARANCE_MM = 0.10  # total; 0.05 mm per side kiss clearance
NUT_PROUD_Z_MM = 1.5

# Macro camera used for the sideways nut bore alignment (stills 05).
NUT_MACRO_AZ_DEG = -72.0
NUT_MACRO_EL_DEG = 4.0


# ------------------------------------------------------------------ Geometry solvers


def plane_from_extreme(verts_mm, axis=1, side="min", band=0.08):
    """Fit the extreme flat face of a pad mesh and orient its normal.

    side='min' returns a normal pointing toward decreasing axis (index pad).
    side='max' returns a normal pointing toward increasing axis (thumb pad).
    """
    V = np.asarray(verts_mm, dtype=np.float64)
    a = V[:, axis]
    ext = float(a.min() if side == "min" else a.max())
    Q = V[np.abs(a - ext) < float(band)]
    c = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
    n = np.ravel(vt[-1]).astype(np.float64)
    sgn = 1.0 if n[axis] > 0.0 else -1.0
    n = n * sgn * (-1.0 if side == "min" else 1.0)
    n = n / np.linalg.norm(n)
    return {"extreme": ext, "center": c, "normal": n, "count": int(len(Q))}


def solve_pad_planes(meshes_mm, index_body="index_pad", thumb_body="thumb_pad"):
    """Measure the opposing pad planes (parallelism, separation, centers)."""
    I = plane_from_extreme(meshes_mm[index_body], axis=1, side="min")
    T = plane_from_extreme(meshes_mm[thumb_body], axis=1, side="max")
    ci, ct = I["center"], T["center"]
    ni, nt = I["normal"], T["normal"]
    dot = float(np.clip(np.dot(ni, nt), -1.0, 1.0))
    angle = math.degrees(math.acos(np.clip(-dot, -1.0, 1.0)))
    n_avg = nt - ni
    n_avg = n_avg / np.linalg.norm(n_avg)
    plane_sep = float(np.dot(ci - ct, n_avg))
    center = ci - 0.5 * plane_sep * n_avg
    tangent_i = np.cross(n_avg, np.array([0.0, 0.0, 1.0]))
    tangent_i = tangent_i / max(1e-12, np.linalg.norm(tangent_i))
    return {
        "index_face_center_mm": ci,
        "thumb_face_center_mm": ct,
        "index_normal": ni,
        "thumb_normal": nt,
        "clamp_normal": n_avg,
        "parallel_angle_deg": angle,
        "plane_separation_mm": plane_sep,
        "min_y_gap_mm": float(I["extreme"] - T["extreme"]),
        "center_mm": center,
        "index_face_count": I["count"],
        "thumb_face_count": T["count"],
        "index_face_z_range_mm": [
            float(meshes_mm[index_body][:, 2].min()),
            float(meshes_mm[index_body][:, 2].max()),
        ],
    }


def solve_m4_nut_placement(
    meshes_mm,
    camera_az_deg=NUT_MACRO_AZ_DEG,
    camera_el_deg=NUT_MACRO_EL_DEG,
    proud_z_mm=NUT_PROUD_Z_MM,
):
    """Place the M4 nut across the pad planes, bore axis toward the camera.

    Returns placement in CAD millimetres plus orthonormal columns mapping the
    canonical nut local frame (local Z = bore axis, local Y = clamping flat
    normal, local X = across corners) into world coordinates.
    """
    planes = solve_pad_planes(meshes_mm)
    n_avg = planes["clamp_normal"]
    sep = planes["plane_separation_mm"]
    af_mesh = min(NUT_ACROSS_FLATS_MM, sep - NUT_FIT_CLEARANCE_MM)
    az = math.radians(camera_az_deg)
    el = math.radians(camera_el_deg)
    cam_dir = np.array(
        [
            math.sin(az) * math.cos(el),
            math.cos(az) * math.cos(el),
            math.sin(el),
        ],
        dtype=np.float64,
    )
    bore_axis = cam_dir - float(np.dot(cam_dir, n_avg)) * n_avg
    bore_axis = bore_axis / np.linalg.norm(bore_axis)
    ey = n_avg - float(np.dot(n_avg, bore_axis)) * bore_axis
    ey = ey / np.linalg.norm(ey)
    ex = np.cross(ey, bore_axis)
    ex = ex / np.linalg.norm(ex)
    ey = np.cross(bore_axis, ex)
    basis = np.column_stack([ex, ey, bore_axis])
    center = planes["center_mm"] + np.array([0.0, 0.0, float(proud_z_mm)])
    return {
        **planes,
        "across_flats_nominal_mm": NUT_ACROSS_FLATS_MM,
        "across_flats_mesh_mm": float(af_mesh),
        "across_corners_nominal_mm": NUT_ACROSS_CORNERS_MM,
        "across_corners_mesh_mm": float(af_mesh / math.cos(math.radians(30.0))),
        "axial_clearance_total_mm": float(max(0.0, sep - af_mesh)),
        "per_side_clearance_mm": float(max(0.0, sep - af_mesh) * 0.5),
        "nut_center_mm": center,
        "bore_axis_toward_camera": bore_axis,
        "camera_az_deg": float(camera_az_deg),
        "camera_el_deg": float(camera_el_deg),
        "basis_columns_local_x_y_z": basis,
        "proud_z_shift_mm": float(proud_z_mm),
    }


def solve_bar_clearances(
    meshes_mm,
    center_mm=BAR_AXIS_CENTER_MM,
    radius_mm=BAR_RADIUS_MM,
    length_mm=BAR_LENGTH_SOLO_MM,
):
    """Vertex clearance of every body to the bar cylinder (axis along X)."""
    c = np.asarray(center_mm, dtype=np.float64)
    half_len = 0.5 * float(length_mm)
    rows = []
    for body, verts in meshes_mm.items():
        V = np.asarray(verts, dtype=np.float64)
        mask = np.abs(V[:, 0] - c[0]) <= half_len + 0.5
        if not np.any(mask):
            continue
        P = V[mask]
        r = np.sqrt((P[:, 1] - c[1]) ** 2 + (P[:, 2] - c[2]) ** 2)
        rows.append((float(r.min() - radius_mm), body))
    rows.sort()
    by_body = {body: clr for clr, body in rows}
    targets = {}
    for body, clr in by_body.items():
        for f in ("index", "middle", "ring", "pinky"):
            if body in (f"{f}_proximal", f"{f}_middle", f"{f}_pad"):
                targets[body] = clr
        if body == "thumb_pad":
            targets[body] = clr
    return {
        "center_mm": [float(v) for v in c],
        "radius_mm": float(radius_mm),
        "length_mm": float(length_mm),
        "min_clearance_mm": float(rows[0][0]) if rows else 0.0,
        "min_body": rows[0][1] if rows else "",
        "penetrating_bodies": [b for clr, b in rows if clr < -0.001],
        "tangent_bodies": [
            {"body": b, "clearance_mm": round(clr, 4)}
            for clr, b in rows
            if -0.001 <= clr <= 0.20
        ],
        "target_clearances_mm": {
            k: round(float(v), 4) for k, v in sorted(targets.items())
        },
        "closest_bodies": [
            {"body": b, "clearance_mm": round(clr, 4)} for clr, b in rows[:12]
        ],
    }
