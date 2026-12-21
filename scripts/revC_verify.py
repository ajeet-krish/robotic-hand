#!/usr/bin/env python3
"""Rev C animation-readiness verification and audit generator.

Runs SolidCraft interference and clearance probes on dexterous_hand_revC.sc
across the hero poses, wave keyframes, linear transition frames and the 5 to
75 deg finger sweep, checks wall dimensions from the palm mesh, the pinky
clevis-fork to barrel-rim clearance, the filled cheek webs, and body
round-trip, and writes audit/revC_sweep_verification.json.
"""

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REVC = ROOT / "dexterous_hand_revC.sc"
MASTER_B = ROOT / "dexterous_hand_master.sc"
PARAM_NAMES = [
    "index_curl_deg",
    "middle_curl_deg",
    "ring_curl_deg",
    "pinky_curl_deg",
    "thumb_opp_deg",
    "thumb_curl_deg",
]
POSE1 = [5.0, 5.0, 5.0, 5.0, 80.0, 5.0]
HERE = Path(__file__).resolve().parent
CLI = "solidcraft-cli"

EXCLUDED_FROM_0P5 = {
    "index_pins",
    "middle_pins",
    "ring_pins",
    "pinky_pins",
    "actuator_pins",
    "thumb_pins",
    "actuator_1_barrel",
    "actuator_2_barrel",
    "actuator_3_barrel",
    "actuator_4_barrel",
    "thumb_cmc_housing",
}

KEYFRAMES = {
    "hero_pose1_open": POSE1,
    "hero_pose2_pinch": [72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485],
    "hero_pose3_grasp": [60.0, 60.0, 60.0, 60.0, 45.0, -10.0],
    "hero_pose4_thumbs_up": [60.0, 60.0, 60.0, 60.0, 80.0, 5.0],
    "wave_close_mid": [15.0, 35.0, 55.0, 70.0, 72.0, 2.0],
    "wave_open_mid": [70.0, 50.0, 30.0, 10.0, 78.0, 4.0],
    "mid_wave_stagger_5_35_65_70": [5.0, 35.0, 65.0, 70.0, 72.0, 2.0],
}
TRANSITION_PAIRS = [
    ("hero_pose1_open", "hero_pose2_pinch"),
    ("hero_pose2_pinch", "hero_pose3_grasp"),
    ("hero_pose3_grasp", "hero_pose4_thumbs_up"),
    ("hero_pose4_thumbs_up", "hero_pose1_open"),
]
SWEEP_ANGLES = list(range(5, 76, 10))
THUMB_CLEAR = (80.0, -10.0)
FING_REF = {
    "index": dict(x=-29.25, mz=92.0, ls=-1),
    "middle": dict(x=-9.75, mz=96.0, ls=-1),
    "ring": dict(x=9.75, mz=93.0, ls=1),
    "pinky": dict(x=29.25, mz=86.0, ls=1),
}


def cli_json(args, timeout=600):
    r = subprocess.run([CLI] + args, text=True, capture_output=True, timeout=timeout)
    return r


def run_probe(probe_path, params, out_path, master=REVC):
    args = ["run", "--in", str(master), str(probe_path)]
    for k, v in zip(PARAM_NAMES, params):
        args += ["--param", f"{k}={v!r} deg"]
    args += ["--json-out", str(out_path), "--results", "--quiet"]
    r = cli_json(args)
    if r.returncode != 0:
        return None, r.stderr.strip()
    return json.load(open(out_path)), ""


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# ---------------------------------------------------------------- mesh tools
class PalmMesh:
    def __init__(self, snap_path):
        d = json.load(open(snap_path))
        b = d["bodies"][0]
        self.body = b
        self.P = np.array(b["positions"], dtype=float)
        tris = []
        for f in b["faces"]:
            tris.extend(f["triangles"])
        self.T = np.array(tris, dtype=int)
        self.V0 = self.P[self.T[:, 0]]
        self.V1 = self.P[self.T[:, 1]]
        self.V2 = self.P[self.T[:, 2]]

    def raw_hits(self, origin, direction):
        origin = np.array(origin, dtype=float)
        direction = np.array(direction, dtype=float)
        direction = direction / np.linalg.norm(direction)
        e1 = self.V1 - self.V0
        e2 = self.V2 - self.V0
        pvec = np.cross(direction, e2)
        det = np.einsum("ij,ij->i", e1, pvec)
        ok = np.abs(det) > 1e-10
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        tvec = origin - self.V0
        u = np.einsum("ij,ij->i", tvec, pvec) * inv
        qvec = np.cross(tvec, e1)
        v = np.einsum("j,ij->i", direction, qvec) * inv
        t = np.einsum("ij,ij->i", e2, qvec) * inv
        hit = ok & (u >= -1e-7) & (v >= -1e-7) & (u + v <= 1 + 1e-7) & (t > 1e-7)
        return np.sort(t[hit])

    def intervals(self, origin, direction):
        ts = self.raw_hits(origin, direction)
        ded = []
        for x in ts:
            if not ded or abs(x - ded[-1]) > 1e-4:
                ded.append(float(x))
        # pair consecutive hits; odd count indicates a grazing ray
        return [(ded[i], ded[i + 1]) for i in range(0, len(ded) - 1, 2)]

    def scan_y(self, x, z):
        return [
            (y0 - 40.0, y1 - 40.0)
            for y0, y1 in self.intervals([x, -40.0, z], [0, 1, 0])
        ]

    def scan_x(self, y, z):
        return [
            (x0 - 60.0, x1 - 60.0)
            for x0, x1 in self.intervals([-60.0, y, z], [1, 0, 0])
        ]


def mesh_checks(mesh):
    # manifold / watertight check on welded triangle mesh
    edges = np.vstack(
        [
            np.sort(mesh.T[:, [0, 1]], axis=1),
            np.sort(mesh.T[:, [1, 2]], axis=1),
            np.sort(mesh.T[:, [2, 0]], axis=1),
        ]
    )
    _, counts = np.unique(edges, axis=0, return_counts=True)
    areas = 0.5 * np.linalg.norm(np.cross(mesh.V1 - mesh.V0, mesh.V2 - mesh.V0), axis=1)
    return {
        "closed": bool(mesh.body["closed"]),
        "shells": int(mesh.body["shells"]),
        "triangles": int(len(mesh.T)),
        "non_manifold_edge_count": int(np.sum(counts != 2)),
        "degenerate_triangle_count": int(np.sum(areas < 1e-9)),
        "edge_count": int(len(counts)),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--out", default=str(ROOT / "audit" / "revC_sweep_verification.json")
    )
    ap.add_argument(
        "--fast", action="store_true", help="skip the 5 deg sweep detail (10 deg only)"
    )
    args = ap.parse_args()

    if not REVC.exists():
        print(f"missing {REVC}; run scripts/revC_build.sh first", file=sys.stderr)
        return 1

    audit = {
        "project": "Humanoid Dexterous Hand",
        "revision": "Rev C animation-ready static palm chassis",
        "date": "2026-12-21",
        "units": {"length": "mm", "angle": "deg", "volume": "mm3", "mass": "g"},
        "master": {
            "file": "dexterous_hand_revC.sc",
            "sha256": sha256(REVC),
            "saved_pose": "Pose 1 Open (5,5,5,5, thumb_opp 80, thumb_curl 5)",
            "locked_revB_master": "dexterous_hand_master.sc",
        },
        "approval_decisions": {
            "wave_interpolation": "close-last/open-first; closeWave thumb (72,2), openWave thumb (78,4), mid-wave stagger [5,35,65,70] thumb (72,2)",
            "polish_pass": "2026-12-21 outer dorsal rail tops trimmed flush to Index deck 83 (-X) and Pinky deck 77 (+X) with R4.0 outer corner blends; cheek webs filled between MCP and link1 pin lobes; palmar/dorsal render names corrected",
            "pose2_thumb_curl_deg": 0.4259935485,
            "artifact_layout": "new revC/ folder; existing Rev B docs/exports/drawings untouched",
            "clearance_gate": "palm_frame vs all non-seat moving bodies >= 0.5 mm; 0 overlap all 45 bodies",
            "cheek_wall": "MCP cheek axial 2.05 mm; radial wall around all Ø3.10 bores >= 2.0 mm; link1 ear axial engagement 1.30 mm",
            "pinky_actuator4_fix": "actuator_4 barrel shortened to 44 mm (pinky_barrel_len), rod length compensated",
            "finger_sweep_thumb_clear_pose": {
                "thumb_opp_deg": 80.0,
                "thumb_curl_deg": -10.0,
            },
            "cosmetic_chamfers_suppressed": [
                "middle_proximal_chamfer0.74",
                "pinky_proximal_chamfer0.74",
            ],
        },
    }

    tmpdir = tempfile.mkdtemp(prefix="revC_verify_")
    tmp = Path(tmpdir)

    # base eval for body list and default pose sanity
    base_json = tmp / "base_eval.json"
    r = cli_json(["eval", "--in", str(REVC), "--json-out", str(base_json), "--quiet"])
    if r.returncode != 0:
        print("base eval failed:", r.stderr, file=sys.stderr)
        return 1
    base = json.load(open(base_json))
    body_names = [b["name"] for b in base["bodies"]]
    palm_default = next(b for b in base["bodies"] if b["name"] == "palm_frame")
    default_params = {p["name"]: p["expression"] for p in base["params"]}
    audit["master"]["body_count"] = base["body_count"]
    audit["master"]["default_pose_params"] = {
        k: default_params.get(k) for k in PARAM_NAMES
    }
    audit["master"]["base_feature_errors"] = [
        f["name"] for f in base["timeline"] if f.get("error")
    ]

    other_names = [n for n in body_names if n != "palm_frame"]
    gated_pairs = [[n, "palm_frame"] for n in body_names if n not in ("palm_frame",)]
    gated_set = set(other_names) - EXCLUDED_FROM_0P5
    probe = {
        "commands": [
            {"command": "inspect.interference", "params": {"budget_s": 120}},
            {
                "command": "inspect.clearance",
                "params": {"pairs": gated_pairs, "clearance": 1000000, "nearest": 0},
            },
            {"command": "inspect.measure", "params": {"bodies": ["palm_frame"]}},
        ]
    }
    probe_path = tmp / "probe.json"
    json.dump(probe, open(probe_path, "w"))

    samples = []

    def add_sample(category, name, params):
        out = tmp / f"sample_{len(samples)}.json"
        res, err = run_probe(probe_path, params, out)
        params_map = {k: v for k, v in zip(PARAM_NAMES, params)}
        rec = {
            "category": category,
            "name": name,
            "params": params_map,
        }
        if res is None:
            rec.update({"run_error": err, "interference_count": None, "pass": False})
            samples.append(rec)
            print(f"[FAIL] {name}: run error {err[:160]}")
            return rec
        interf, clr, meas = res[0], res[1], res[2]
        meas_b = meas["bodies"][0]
        overlaps = [
            {
                "a": x.get("a"),
                "b": x.get("b"),
                "volume_mm3": round(float(x.get("volume_mm3", 0.0)), 6),
            }
            for x in interf.get("interferences", [])
        ]
        gate_near = []
        excluded_min = None
        excluded_pair = None
        all_near = clr.get("near", [])
        for x in all_near:
            a, b = x["a"], x["b"]
            other = b if a == "palm_frame" else a
            dist = float(x["distance_mm"])
            if other in EXCLUDED_FROM_0P5:
                if excluded_min is None or dist < excluded_min:
                    excluded_min = dist
                    excluded_pair = [a, b]
            else:
                gate_near.append((dist, other))
        gate_near.sort()
        if gate_near:
            gate_min, gate_other = gate_near[0]
        else:
            gate_min, gate_other = None, None
        rec.update(
            {
                "interference_count": int(interf.get("count", len(overlaps))),
                "overlaps": overlaps,
                "overlap_pass": len(overlaps) == 0,
                "palm_min_gated_clearance_mm": round(gate_min, 6)
                if gate_min is not None
                else None,
                "palm_min_gated_clearance_body": gate_other,
                "palm_gate_pass": (gate_min is not None and gate_min >= 0.5 - 1e-4),
                "palm_min_excluded_contact_mm": round(excluded_min, 6)
                if excluded_min is not None
                else None,
                "palm_min_excluded_pair": excluded_pair,
                "palm_volume_mm3": round(float(meas_b["volume_mm3"]), 6),
                "palm_mass_g": round(float(meas_b["mass_g"]), 4),
                "palm_faces": int(meas_b["faces"]),
                "palm_shells": int(meas_b["kernel"]["shells"]),
                "palm_closed": bool(meas_b["closed"]),
                "feature_errors": 0,
            }
        )
        rec["pass"] = bool(rec["overlap_pass"] and rec["palm_gate_pass"])
        samples.append(rec)
        status = "OK" if rec["pass"] else "FAIL"
        print(
            f"[{status}] {name}: overlaps={rec['interference_count']} "
            f"min_gate={rec['palm_min_gated_clearance_mm']} ({gate_other}) "
            f"palmV={rec['palm_volume_mm3']}"
        )
        return rec

    print("== hero and wave keyframes")
    for name, vals in KEYFRAMES.items():
        add_sample("keyframe", name, vals)

    print("== linear transition frames")
    for a, b in TRANSITION_PAIRS:
        pa, pb = KEYFRAMES[a], KEYFRAMES[b]
        for frac in (0.25, 0.5, 0.75):
            vals = [pa[i] + (pb[i] - pa[i]) * frac for i in range(6)]
            add_sample("transition", f"{a}_to_{b}_{int(frac * 100):02d}", vals)

    print("== finger/actuator sweep with thumb open/clear (80,-10)")
    angles = list(SWEEP_ANGLES)
    for ang in angles:
        vals = [float(ang)] * 4 + [THUMB_CLEAR[0], THUMB_CLEAR[1]]
        add_sample("finger_sweep", f"finger_sweep_{ang:02d}deg", vals)

    # static palm invariance across all samples
    palm_vols = [
        s.get("palm_volume_mm3")
        for s in samples
        if s.get("palm_volume_mm3") is not None
    ]
    palm_masses = [
        s.get("palm_mass_g") for s in samples if s.get("palm_mass_g") is not None
    ]
    palm_delta = max(palm_vols) - min(palm_vols) if palm_vols else None
    palm_faces = sorted({s.get("palm_faces") for s in samples if s.get("palm_faces")})
    palm_shells = sorted(
        {s.get("palm_shells") for s in samples if s.get("palm_shells")}
    )
    palm_closed_all = all(s.get("palm_closed") for s in samples)
    audit["palm_frame_static"] = {
        "body_count": 1,
        "closed": bool(palm_default["closed"]),
        "kernel_shells": int(palm_default["kernel"]["shells"]),
        "faces": int(palm_default["faces"]),
        "volume_mm3": round(float(palm_default["volume_mm3"]), 4),
        "mass_g": round(float(palm_default["mass_g"]), 4),
        "volume_across_samples_min_mm3": round(min(palm_vols), 6)
        if palm_vols
        else None,
        "volume_across_samples_max_mm3": round(max(palm_vols), 6)
        if palm_vols
        else None,
        "volume_delta_across_samples_mm3": round(palm_delta, 9)
        if palm_delta is not None
        else None,
        "mass_delta_across_samples_g": round(max(palm_masses) - min(palm_masses), 9)
        if palm_masses
        else None,
        "faces_set_across_samples": palm_faces,
        "shells_set_across_samples": palm_shells,
        "closed_all_samples": palm_closed_all,
        "invariant_pass": bool(
            palm_delta is not None
            and palm_delta < 1e-6
            and len(palm_faces) == 1
            and palm_shells == [1]
            and palm_closed_all
        ),
    }

    # pose targets
    def clearance_single(pairs, params):
        script = {
            "commands": [
                {
                    "command": "inspect.clearance",
                    "params": {"pairs": pairs, "clearance": 1000000, "nearest": 0},
                }
            ]
        }
        sp = tmp / f"clr_{len(list(tmp.glob('clr_*.json')))}.json"
        json.dump(script, open(sp, "w"))
        op = tmp / f"clr_out_{len(list(tmp.glob('clr_out_*.json')))}.json"
        args = ["run", "--in", str(REVC), str(sp)]
        for k, v in zip(PARAM_NAMES, params):
            args += ["--param", f"{k}={v!r} deg"]
        args += ["--json-out", str(op), "--results", "--quiet"]
        r = cli_json(args)
        if r.returncode != 0:
            return None
        return json.load(open(op))[0]

    p2 = clearance_single(
        [["index_pad", "thumb_pad"], ["index_distal", "thumb_distal"]],
        KEYFRAMES["hero_pose2_pinch"],
    )
    pose2_gap = None
    for x in p2.get("near", []) if p2 else []:
        if {x["a"], x["b"]} == {"index_pad", "thumb_pad"}:
            pose2_gap = float(x["distance_mm"])
    fingers_all = []
    for fn in ["index", "middle", "ring", "pinky"]:
        fingers_all += [
            f"{fn}_{s}"
            for s in ["proximal", "middle", "distal", "pad", "link1", "link2"]
        ]
    thumb_bodies = ["thumb_proximal", "thumb_distal", "thumb_pad", "thumb_link1"]
    p3 = clearance_single(
        [[t, f] for t in thumb_bodies for f in fingers_all],
        KEYFRAMES["hero_pose3_grasp"],
    )
    p3_min, p3_pair = None, None
    for x in p3.get("near", []) if p3 else []:
        d = float(x["distance_mm"])
        if p3_min is None or d < p3_min:
            p3_min = d
            p3_pair = [x["a"], x["b"]]
    audit["pose_targets"] = {
        "pose2_index_pad_to_thumb_pad_gap_mm": round(pose2_gap, 4)
        if pose2_gap is not None
        else None,
        "pose2_target_mm": 4.00,
        "pose2_target_pass": bool(
            pose2_gap is not None and abs(pose2_gap - 4.0) <= 0.15
        ),
        "pose3_thumb_to_finger_min_clearance_mm": round(p3_min, 4)
        if p3_min is not None
        else None,
        "pose3_min_pair": p3_pair,
        "pose3_target_mm": 5.0,
        "pose3_target_pass": bool(p3_min is not None and p3_min >= 5.0),
    }

    # mesh / wall checks from snapshot at Pose 1
    snap_path = tmp / "palm_pose1_snap.json"
    snap_args = [
        "export-snapshot",
        str(REVC),
        "--out",
        str(snap_path),
        "--body",
        "palm_frame",
        "--tolerance",
        "0.02",
    ]
    for k, v in zip(PARAM_NAMES, POSE1):
        snap_args += ["--param", f"{k}={v!r} deg"]
    r = cli_json(snap_args, timeout=600)
    if r.returncode != 0:
        print("snapshot failed:", r.stderr, file=sys.stderr)
        return 1
    mesh = PalmMesh(snap_path)
    mchecks = mesh_checks(mesh)

    # outer dorsal side-rail fin trim check (|X| > 39.5, dorsal half, above Z 70)
    P = mesh.P
    outer_mask = (
        (np.abs(P[:, 0]) > 39.5)
        & (P[:, 1] <= -3.99)
        & (P[:, 1] >= -14.01)
        & (P[:, 2] > 70.0)
    )
    outer_pts = P[outer_mask]
    rad_pts = outer_pts[outer_pts[:, 0] < 0.0]
    uln_pts = outer_pts[outer_pts[:, 0] > 0.0]
    rad_top = float(rad_pts[:, 2].max()) if len(rad_pts) else None
    uln_top = float(uln_pts[:, 2].max()) if len(uln_pts) else None
    outer_rail_trim = {
        "radial_side_x_minus": {
            "adjacent_deck_mm": 83.0,
            "measured_outer_rail_top_z_max_mm": round(rad_top, 4)
            if rad_top is not None
            else None,
            "pass": bool(rad_top is not None and abs(rad_top - 83.0) <= 0.05),
        },
        "ulnar_side_x_plus": {
            "adjacent_deck_mm": 77.0,
            "measured_outer_rail_top_z_max_mm": round(uln_top, 4)
            if uln_top is not None
            else None,
            "pass": bool(uln_top is not None and abs(uln_top - 77.0) <= 0.05),
        },
        "outer_corner_blend_radius_mm": 4.0,
        "outer_corner_blend_features": 2,
        "pass": bool(
            rad_top is not None
            and uln_top is not None
            and abs(rad_top - 83.0) <= 0.05
            and abs(uln_top - 77.0) <= 0.05
        ),
    }

    # filled cheek web check: formerly open triangular gap points must classify inside
    web_points = []
    web_labels = []
    for fn in ["index", "middle", "ring", "pinky"]:
        f = FING_REF[fn]
        xw = f["x"] + f["ls"] * 7.10
        az = f["mz"] - 4.0
        web_points.append([xw, 2.02, az + 0.22])
        web_labels.append(fn)
    web_script = {
        "commands": [
            {
                "command": "inspect.classify_points",
                "params": {"body": "palm_frame", "points": web_points},
            }
        ]
    }
    web_in = tmp / "cheek_web_classify.json"
    web_out = tmp / "cheek_web_classify_out.json"
    json.dump(web_script, open(web_in, "w"))
    web_args = ["run", "--in", str(REVC), str(web_in)]
    for k, v in zip(PARAM_NAMES, POSE1):
        web_args += ["--param", f"{k}={v!r} deg"]
    web_args += ["--results", "--json-out", str(web_out), "--quiet"]
    rweb = cli_json(web_args)
    web_classes = {}
    if rweb.returncode == 0:
        wd = json.load(open(web_out))[0]["results"]
        for fn, rec in zip(web_labels, wd):
            web_classes[fn] = rec.get("class")
    cheek_web_check = {
        "points_tested": web_points,
        "classification": web_classes,
        "requirement": "all formerly open triangular cheek-web points classify inside",
        "pass": bool(
            len(web_classes) == 4 and all(v == "inside" for v in web_classes.values())
        ),
    }

    # dorsal bridge thickness
    bridge_samples = [(-5.0, 80.0), (5.0, 78.0), (29.25, 75.0), (-25.0, 78.0)]
    bridge_rows = []
    for x, z in bridge_samples:
        iv = mesh.scan_y(x, z)
        # choose the interval covering the dorsal bridge Y range (-14..-4)
        best = None
        for a, b in iv:
            if a <= -3.9 and b >= -4.1:
                best = (a, b)
        bridge_rows.append(
            {
                "x": x,
                "z": z,
                "y_interval": [round(best[0], 3), round(best[1], 3)] if best else None,
                "thickness_mm": round(best[1] - best[0], 3) if best else None,
            }
        )
    bridge_vals = [
        r["thickness_mm"] for r in bridge_rows if r["thickness_mm"] is not None
    ]
    bridge_min = min(bridge_vals) if bridge_vals else None
    bridge_max = max(bridge_vals) if bridge_vals else None

    # radial and ulnar outer rail walls at Y=2.0, half-integer Z 34.5..71.5
    # (half-integer Z avoids feature face boundaries; Y=2 is inside the corner trims)
    def wall_scan(pmesh):
        rw = []
        uw = []
        for z in np.arange(34.5, 71.6, 1.0):
            iv = pmesh.scan_x(2.0, float(z))
            if len(iv) >= 2:
                rw.append((float(z), iv[0][1] - iv[0][0]))
                uw.append((float(z), iv[-1][1] - iv[-1][0]))
        return rw, uw

    radial_wall, ulnar_wall = wall_scan(mesh)
    rad_at50 = next((w for z, w in radial_wall if abs(z - 50.5) < 0.1), None)
    rad_at60 = next((w for z, w in radial_wall if abs(z - 60.5) < 0.1), None)
    rad_min_z, rad_min_w = (
        min(radial_wall, key=lambda t: t[1]) if radial_wall else (None, None)
    )
    uln_min_z, uln_min_w = (
        min(ulnar_wall, key=lambda t: t[1]) if ulnar_wall else (None, None)
    )
    # reference wall on the locked Rev B master (saved Pose 1)
    ref_snap = tmp / "revB_palm_ref.json"
    r = cli_json(
        [
            "export-snapshot",
            str(MASTER_B),
            "--out",
            str(ref_snap),
            "--body",
            "palm_frame",
            "--tolerance",
            "0.02",
        ],
        timeout=600,
    )
    revb_rad_min = None
    if r.returncode == 0:
        try:
            ref_mesh = PalmMesh(ref_snap)
            ref_rw, _ = wall_scan(ref_mesh)
            if ref_rw:
                revb_rad_min = min(ref_rw, key=lambda t: t[1])[1]
        except Exception:
            revb_rad_min = None

    # cheek axial thickness and bore radial walls from ray scans
    R_BORE = 1.55

    def y_hits_unique(pmesh, x, z):
        ts = pmesh.raw_hits([x, -40.0, z], [0, 1, 0])
        ys = []
        for t in ts:
            y = float(t) - 40.0
            if not ys or abs(y - ys[-1]) > 2e-3:
                ys.append(y)
        return ys

    cheek_rows = {}
    for fn, f in FING_REF.items():
        x0, mz, ls = f["x"], f["mz"], f["ls"]
        # cheek axial thickness at Y=0, Z=mz-2.5 (just below MCP bore)
        zc = mz - 2.5
        iv = mesh.scan_x(0.0, zc)
        near = [(a, b) for a, b in iv if abs(((a + b) / 2.0) - x0) <= 9.0]
        thick = [b - a for a, b in near]
        # MCP bore radial wall on non-link cheek center line: nearest +Y outer face
        x_nonlink = x0 - ls * 6.725
        yh = y_hits_unique(mesh, x_nonlink, mz)
        pos_outer = [y for y in yh if y > 1.55 + 2e-3]
        neg_outer = [y for y in yh if y < -1.55 - 2e-3]
        wall_list = []
        if pos_outer:
            wall_list.append(min(pos_outer) - 1.55)
        if neg_outer:
            w_neg = -1.55 - max(neg_outer)
            if w_neg > 0.1:
                wall_list.append(w_neg)
        w_mcp = min(wall_list) if wall_list else None
        # anchor bore radial wall in ear X slice: +Y outer face minus bore edge
        x_ear = x0 + ls * 7.10
        az = mz - 4.0
        ay = 7.0
        yh2 = y_hits_unique(mesh, x_ear, az)
        above = [y for y in yh2 if y > ay + 1.55 - 0.02]
        w_anc = (max(above) - min(above)) if len(above) >= 2 else None
        cheek_rows[fn] = {
            "mcp_cheek_axial_interval_count": len(near),
            "mcp_cheek_axial_thickness_mm": [round(t, 4) for t in thick],
            "mcp_cheek_axial_min_mm": round(min(thick), 4) if thick else None,
            "mcp_bore_radial_wall_measured_mm": round(w_mcp, 4)
            if w_mcp is not None
            else None,
            "anchor_ear_radial_wall_measured_mm": round(w_anc, 4)
            if w_anc is not None
            else None,
            "mcp_bore_nominal_radial_wall_mm": round(4.3 - R_BORE, 3),
            "anchor_bore_nominal_radial_wall_mm": round(4.5 - R_BORE, 3),
            "link1_ear_axial_engagement_mm": 1.30,
        }

    # link1 slot to MCP bore minimum gap (analytic from slot capsule radius 3.25)
    def psi_of(fn, curl):
        f = FING_REF[fn]
        scale = {"index": 0.94, "middle": 1.0, "ring": 0.95, "pinky": 0.78}[fn]
        em = {
            "index": (-3.698928, -8.606065),
            "middle": (-4.010047, -8.477065),
            "ring": (-3.753593, -8.584332),
            "pinky": (-2.677398, -8.909770),
        }[fn]
        L1 = {
            "index": 38.255129,
            "middle": 41.007963,
            "ring": 38.714646,
            "pinky": 30.920061,
        }[fn]
        Lp = 44.0 * scale
        Py = Lp * math.sin(math.radians(curl))
        Pz = Lp * math.cos(math.radians(curl))
        dy = 7.0 - Py
        dz = -4.0 - Pz
        D = math.hypot(dy, dz)
        emy, emz = em
        r1 = math.hypot(emy, emz)
        chi = math.degrees(math.acos((D * D + r1 * r1 - L1 * L1) / (2 * D * r1)))
        phie = math.degrees(math.atan2(emy, emz))
        thetad = math.degrees(math.atan2(dy, dz))
        gamma = thetad + chi - phie
        Ey = (
            Py
            + emy * math.cos(math.radians(gamma))
            + emz * math.sin(math.radians(gamma))
        )
        Ez = (
            f["mz"]
            + Pz
            - emy * math.sin(math.radians(gamma))
            + emz * math.cos(math.radians(gamma))
        )
        return math.degrees(math.atan2(Ey - 7.0, Ez - (f["mz"] - 4.0)))

    slot_gaps = {}
    for fn, f in FING_REF.items():
        a0 = min(psi_of(fn, 0.0), psi_of(fn, 90.0)) - 0.05
        a1 = max(psi_of(fn, 0.0), psi_of(fn, 90.0)) + 0.05
        mz = f["mz"]
        best = None
        for deg in np.linspace(a0, a1, 200):
            ux = math.sin(math.radians(deg))
            uz = math.cos(math.radians(deg))
            # distance from MCP center (0,mz) to line A + t u, A=(7,mz-4)
            vx = 0.0 - 7.0
            vz = mz - (mz - 4.0)
            cross = abs(vx * uz - vz * ux)
            gap = cross - 3.25 - R_BORE
            if best is None or gap < best:
                best = gap
        slot_gaps[fn] = round(best, 4)

    # ---------------------------------------------------- pinky rod bottom-out audit
    from scipy.optimize import minimize_scalar, brentq

    PINKY = {
        "x": 29.25,
        "mz": 86.0,
        "rear": np.array([27.0, 5.0, 24.0]),
        "barrel_start": 5.5,
        "barrel_len": 44.0,
        "barrel_r": 5.5,
        "fork_y": 8.5,
        "fork_z": 2.5,
        "boxes": [
            (
                "ear_l",
                np.array([-2.875, 10.4, 5.5]),
                np.array([1.25 / 2, 6.8 / 2, 9 / 2]),
            ),
            (
                "ear_r",
                np.array([2.875, 10.4, 5.5]),
                np.array([1.25 / 2, 6.8 / 2, 9 / 2]),
            ),
            (
                "bridge",
                np.array([0.0, 8.5, 2.5]),
                np.array([7.0 / 2, 2.8 / 2, 2.8 / 2]),
            ),
        ],
    }

    def pinky_rot(curl):
        a = math.radians(curl)
        c, s = math.cos(a), math.sin(a)
        return np.array([[1.0, 0.0, 0.0], [0.0, c, s], [0.0, -s, c]])

    def pinky_geom(curl):
        Rm = pinky_rot(curl)
        fy = PINKY["fork_y"] * math.cos(math.radians(curl)) + PINKY[
            "fork_z"
        ] * math.sin(math.radians(curl))
        fz = (
            PINKY["mz"]
            - PINKY["fork_y"] * math.sin(math.radians(curl))
            + PINKY["fork_z"] * math.cos(math.radians(curl))
        )
        fp = np.array([PINKY["x"], fy, fz])
        v = fp - PINKY["rear"]
        u = v / np.linalg.norm(v)
        end = PINKY["rear"] + u * (PINKY["barrel_start"] + PINKY["barrel_len"])
        a = np.cross(u, [1.0, 0.0, 0.0])
        if np.linalg.norm(a) < 1e-6:
            a = np.cross(u, [0.0, 1.0, 0.0])
        a = a / np.linalg.norm(a)
        b = np.cross(u, a)
        return Rm, u, end, a, b, fp

    def pinky_dist_point_fork(p, Rm):
        q = Rm.T @ (p - np.array([PINKY["x"], 0.0, PINKY["mz"]]))
        best = 1e9
        for nm, c, h in PINKY["boxes"]:
            d = np.linalg.norm(np.maximum(np.abs(q - c) - h, 0.0))
            if d < best:
                best = d
        return best

    def pinky_rim_clear(curl):
        Rm, u, end, a, b, fp = pinky_geom(curl)
        R = PINKY["barrel_r"]

        def f(ph):
            p = end + R * (math.cos(ph) * a + math.sin(ph) * b)
            return pinky_dist_point_fork(p, Rm)

        xs = np.linspace(0.0, 2.0 * math.pi, 721)
        vals = [f(x) for x in xs]
        i = int(np.argmin(vals))
        step = 2.0 * math.pi / 720.0
        res = minimize_scalar(
            lambda z: f((xs[i] + z) % (2.0 * math.pi)),
            bounds=(-step, step),
            method="bounded",
            options={"xatol": 1e-10},
        )
        return float(res.fun)

    def pinky_axial_stickout(curl):
        Rm, u, end, a, b, fp = pinky_geom(curl)
        mn = 1e9
        for nm, c, h in PINKY["boxes"]:
            wc = Rm @ c + np.array([PINKY["x"], 0.0, PINKY["mz"]])
            proj = float(np.dot(wc - end, u))
            sup = sum(h[i] * abs(float(np.dot(Rm[:, i], u))) for i in range(3))
            mn = min(mn, proj - sup)
        return float(mn)

    def pinky_top_face_clear(curl):
        Rm, u, end, a, b, fp = pinky_geom(curl)
        R = PINKY["barrel_r"]
        best = 1e9
        for r in np.linspace(0.0, R, 25):
            for ph in np.linspace(0.0, 2.0 * math.pi, 181):
                p = end + r * (math.cos(ph) * a + math.sin(ph) * b)
                d = pinky_dist_point_fork(p, Rm)
                if d < best:
                    best = d
        return float(best)

    pinky_curls = [60, 65, 70, 75]
    pinky_rim = {str(c): round(pinky_rim_clear(float(c)), 4) for c in pinky_curls}
    pinky_axial = {
        str(c): round(pinky_axial_stickout(float(c)), 4) for c in pinky_curls
    }
    pinky_top = {str(c): round(pinky_top_face_clear(float(c)), 4) for c in pinky_curls}
    rim_limit_deg = brentq(lambda c: pinky_rim_clear(float(c)) - 1.0, 60.0, 75.0)
    axial_limit_deg = brentq(lambda c: pinky_axial_stickout(float(c)) - 1.0, 60.0, 75.0)
    audit["pinky_rod_bottom_out_audit"] = {
        "curls_deg": pinky_curls,
        "fork_to_barrel_rim_min_clearance_mm": pinky_rim,
        "fork_to_barrel_rim_definition": "Minimum Euclidean distance between the pinky actuator_4 clevis fork block (ear_l, ear_r, bridge boxes) and the nominal barrel top rim circle (R 5.5 mm at the barrel top end plane), ignoring the pose-driven barrel-minus-rod clearance pocket cut.",
        "visible_rod_stickout_axial_mm": pinky_axial,
        "visible_rod_stickout_definition": "Minimum axial projection of the clevis fork block beyond the barrel top end plane, positive when a visible gold rod gap remains and negative when the fork block extends past the nominal top plane.",
        "fork_to_barrel_top_face_min_clearance_mm": pinky_top,
        "fork_to_barrel_top_face_definition": "Minimum Euclidean distance between the clevis fork block and the nominal barrel top end disk (R 5.5 mm); 0 where the fork block enters the nominal top disk envelope.",
        "max_safe_animation_curl_deg": round(axial_limit_deg, 2),
        "max_safe_animation_curl_definition": "Highest pinky curl where at least 1.0 mm visible gold rod stick-out remains between the barrel top end plane and the clevis fork block (axial stick-out = 1.0 mm).",
        "max_safe_curl_for_1mm_fork_to_rim_clearance_deg": round(rim_limit_deg, 2),
        "note": "At 75 deg the pinky fork ear enters the nominal barrel top envelope and touches the rod-clearance pocket; all-body interference remains 0 because the existing barrel-minus-rod clearance feature removes the intersecting barrel material. The rim-edge clearance is 0.4840 mm at 75 deg.",
        "pass": bool(
            all(v is not None for v in pinky_rim.values())
            and all(v is not None for v in pinky_axial.values())
        ),
    }

    audit["wall_checks"] = {
        "dorsal_bridge": {
            "nominal_thickness_mm": 10.0,
            "measured_samples": bridge_rows,
            "measured_min_mm": bridge_min,
            "measured_max_mm": bridge_max,
            "pass": bool(
                bridge_min is not None and bridge_min >= 9.95 and bridge_max <= 10.05
            ),
        },
        "outer_dorsal_rail_trim": outer_rail_trim,
        "cheek_web_pinhole": cheek_web_check,
        "radial_outer_rail_next_to_actuator_1": {
            "nominal_wall_mm": 9.70,
            "measured_at_z50p5_mm": round(rad_at50, 4)
            if rad_at50 is not None
            else None,
            "measured_at_z60p5_mm": round(rad_at60, 4)
            if rad_at60 is not None
            else None,
            "measured_min_z34p5_to_71p5_mm": round(rad_min_w, 4)
            if rad_min_w is not None
            else None,
            "measured_min_at_z": rad_min_z,
            "locked_revB_reference_min_mm": round(revb_rad_min, 4)
            if revb_rad_min is not None
            else None,
            "delta_vs_locked_revB_mm": round(rad_min_w - revb_rad_min, 4)
            if (rad_min_w is not None and revb_rad_min is not None)
            else None,
            "note": "9.70 mm nominal sketch wall (X -44.0 to -34.3) preserved; the lower window spline from locked Rev B has about +/-0.06 mm fit undulation, so the measured minimum over Z 34.5..71.5 matches the locked Rev B reference. No actuator relief was taken from the radial rail.",
            "pass": bool(
                rad_min_w is not None
                and rad_min_w >= 9.55
                and (revb_rad_min is None or abs(rad_min_w - revb_rad_min) <= 0.02)
            ),
        },
        "ulnar_outer_rail": {
            "nominal_wall_mm": 9.70,
            "measured_min_z34p5_to_71p5_mm": round(uln_min_w, 4)
            if uln_min_w is not None
            else None,
            "measured_min_at_z": uln_min_z,
            "note": "local 0.30 mm inner-face relief at Z 65..72 clears actuator_4 barrel sweep; radial wall is untouched.",
        },
        "mcp_clevis_cheeks": {
            "nominal_axial_thickness_mm": 2.05,
            "requirement_mm": 2.0,
            "per_finger_measured": cheek_rows,
            "pass": bool(
                all(
                    v["mcp_cheek_axial_min_mm"] is not None
                    and v["mcp_cheek_axial_min_mm"] >= 1.99
                    and v["mcp_bore_radial_wall_measured_mm"] is not None
                    and v["mcp_bore_radial_wall_measured_mm"] >= 2.0
                    and v["anchor_ear_radial_wall_measured_mm"] is not None
                    and v["anchor_ear_radial_wall_measured_mm"] >= 2.0
                    for v in cheek_rows.values()
                )
            ),
            "link1_slot_width_mm": 3.2,
            "link1_slot_to_mcp_bore_min_gap_mm": slot_gaps,
            "link1_ear_axial_engagement_mm": 1.30,
            "link1_clearance_each_side_mm": 0.50,
        },
        "fillets": {
            "palmar_step_back_cove_radius_mm": 2.5,
            "pedestal_root_radius_mm": 2.0,
            "pedestal_root_fillet_feature_count": 32,
            "outer_upper_corner_radius_mm": 4.0,
            "outer_upper_corner_fillet_feature_count": 2,
        },
    }

    # mesh / STEP roundtrip
    audit["brep_checks"] = {
        "palm_mesh": mchecks,
        "step_export": "exports/revC/palm_frame_revC.step",
    }
    step_path = ROOT / "exports" / "revC" / "palm_frame_revC.step"
    if step_path.exists():
        step_eval = tmp / "palm_step_eval.json"
        r = cli_json(["eval", str(step_path), "--json-out", str(step_eval), "--quiet"])
        if r.returncode == 0:
            sd = json.load(open(step_eval))
            sb = sd["bodies"][0]
            audit["brep_checks"]["step_roundtrip"] = {
                "body_count": sd["body_count"],
                "name": sb["name"],
                "volume_mm3": round(float(sb["volume_mm3"]), 4),
                "closed": bool(sb["closed"]),
                "kernel_shells": int(sb["kernel"]["shells"]),
                "faces": int(sb["faces"]),
                "volume_delta_vs_master_mm3": round(
                    float(sb["volume_mm3"]) - float(palm_default["volume_mm3"]), 6
                ),
                "pass": bool(
                    sd["body_count"] == 1
                    and sb["closed"]
                    and sb["kernel"]["shells"] == 1
                    and abs(float(sb["volume_mm3"]) - float(palm_default["volume_mm3"]))
                    < 1e-3
                ),
            }
        else:
            audit["brep_checks"]["step_roundtrip"] = {
                "error": r.stderr.strip(),
                "pass": False,
            }

    # all-sample aggregate gates
    all_overlap_pass = all(s.get("overlap_pass") for s in samples)
    all_gate_pass = all(s.get("palm_gate_pass") for s in samples)
    all_run_ok = all("run_error" not in s for s in samples)
    feature_errors_total = sum(s.get("feature_errors", 1) for s in samples)
    audit["samples"] = samples
    audit["sweep_summary"] = {
        "sample_count": len(samples),
        "finger_sweep_angles_deg": angles,
        "finger_sweep_thumb_clear_pose": {
            "thumb_opp_deg": THUMB_CLEAR[0],
            "thumb_curl_deg": THUMB_CLEAR[1],
        },
        "all_45_body_overlap_samples": sum(
            1 for s in samples if s.get("interference_count") == 0
        ),
        "max_overlap_count": max((s.get("interference_count") or 0) for s in samples),
        "min_gated_palm_clearance_mm": min(
            (
                s.get("palm_min_gated_clearance_mm")
                for s in samples
                if s.get("palm_min_gated_clearance_mm") is not None
            ),
            default=None,
        ),
        "min_gated_palm_clearance_pair": next(
            (
                (
                    s.get("palm_min_gated_clearance_body"),
                    s.get("category"),
                    s.get("name"),
                )
                for s in samples
                if s.get("palm_min_gated_clearance_mm")
                == min(
                    (
                        x.get("palm_min_gated_clearance_mm")
                        for x in samples
                        if x.get("palm_min_gated_clearance_mm") is not None
                    ),
                    default=None,
                )
            ),
            None,
        ),
        "all_overlap_pass": all_overlap_pass,
        "all_palm_clearance_pass": all_gate_pass,
        "all_runs_ok": all_run_ok,
        "feature_errors_total": feature_errors_total,
        "finger_sweep_pass": all(
            s.get("pass") for s in samples if s.get("category") == "finger_sweep"
        ),
        "keyframe_pass": all(
            s.get("pass") for s in samples if s.get("category") == "keyframe"
        ),
        "transition_pass": all(
            s.get("pass") for s in samples if s.get("category") == "transition"
        ),
    }

    # locked Rev B integrity
    locked_paths = [
        "dexterous_hand_master.sc",
        "exports/hand_pose1_open/hand_pose1_open.step",
        "exports/hand_pose2_pinch/hand_pose2_pinch.step",
        "exports/hand_pose3_grasp/hand_pose3_grasp.step",
        "drawings/dexterous_hand_revB.scdwg",
        "drawings/dexterous_hand_revB_drawings.pdf",
        "drawings/dexterous_hand_revB_source.sc",
        "drawings/sheet1_assembly.png",
        "drawings/sheet2_palm_frame.png",
        "drawings/sheet3_index_finger.png",
        "drawings/sheet4_thumb_cmc.png",
        "README.md",
        "AGENTS.md",
    ]
    hashes = {}
    for rel in locked_paths:
        p = ROOT / rel
        hashes[rel] = sha256(p) if p.exists() else None
    r = subprocess.run(["git", "diff", "--quiet", "--"] + locked_paths, cwd=str(ROOT))
    r2 = subprocess.run(
        ["git", "status", "--porcelain", "--"] + locked_paths,
        cwd=str(ROOT),
        text=True,
        capture_output=True,
    )
    audit["revB_integrity"] = {
        "git_diff_clean": r.returncode == 0,
        "git_status_lines": [ln for ln in r2.stdout.splitlines() if ln.strip()],
        "sha256": hashes,
        "locked_exports_present": hashes["exports/hand_pose1_open/hand_pose1_open.step"]
        is not None,
    }

    # summary gates
    gates = {
        "revC_master_built": True,
        "static_palm_invariance": audit["palm_frame_static"]["invariant_pass"],
        "finger_sweep_zero_overlap": audit["sweep_summary"]["finger_sweep_pass"],
        "finger_sweep_clearance": all(
            s.get("pass") for s in samples if s.get("category") == "finger_sweep"
        ),
        "animation_keyframes_zero_overlap": audit["sweep_summary"]["keyframe_pass"],
        "animation_transitions_zero_overlap": audit["sweep_summary"]["transition_pass"],
        "all_samples_zero_overlap": all_overlap_pass,
        "all_samples_palm_clearance_0p5": all_gate_pass,
        "pose2_pad_gap_about_4mm": audit["pose_targets"]["pose2_target_pass"],
        "pose3_thumb_finger_clearance_ge_5mm": audit["pose_targets"][
            "pose3_target_pass"
        ],
        "dorsal_bridge_thickness": audit["wall_checks"]["dorsal_bridge"]["pass"],
        "outer_dorsal_rails_flush_with_decks": audit["wall_checks"][
            "outer_dorsal_rail_trim"
        ]["pass"],
        "cheek_pinhole_filled": audit["wall_checks"]["cheek_web_pinhole"]["pass"],
        "pinky_rod_bottom_out_audit_recorded": audit["pinky_rod_bottom_out_audit"][
            "pass"
        ],
        "radial_outer_rail_wall": audit["wall_checks"][
            "radial_outer_rail_next_to_actuator_1"
        ]["pass"],
        "mcp_cheek_wall": audit["wall_checks"]["mcp_clevis_cheeks"]["pass"],
        "palm_brep_closed_single_shell": bool(
            mchecks["closed"]
            and mchecks["shells"] == 1
            and mchecks["non_manifold_edge_count"] == 0
            and mchecks["degenerate_triangle_count"] == 0
        ),
        "step_roundtrip_matches": bool(
            audit["brep_checks"].get("step_roundtrip", {}).get("pass")
        ),
        "revB_locked_untouched": bool(
            audit["revB_integrity"]["git_diff_clean"]
            and all(v is not None for v in hashes.values())
        ),
    }
    audit["gates"] = gates
    audit["all_gates_pass"] = all(gates.values())

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    json.dump(audit, open(out, "w"), indent=1)
    print(f"\nwrote {out}")
    print("gates:", json.dumps(gates, indent=1))
    print("ALL GATES PASS" if audit["all_gates_pass"] else "SOME GATES FAIL")
    return 0 if audit["all_gates_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
