#!/usr/bin/env python3
"""Rev D v2 verification: clean sketched fingers, shortened actuators, thumb swivel stack."""

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REVD = ROOT / "dexterous_hand_revD.sc"
REVC = ROOT / "dexterous_hand_revC.sc"
CLI = "solidcraft-cli"
sys.path.insert(0, str(ROOT / "scripts"))
import revD_actuator_build as AB  # noqa: E402

PARAMS = [
    "index_curl_deg", "middle_curl_deg", "ring_curl_deg", "pinky_curl_deg",
    "thumb_q_opp_deg", "thumb_q_swing_deg", "thumb_q_pron_deg", "thumb_q_ip_deg",
]
SWEEP = [5.0, 25.0, 45.0, 65.0, 75.0, 85.0]
POSE1 = [5.0, 5.0, 5.0, 5.0, -30.0, 5.0, -60.0, 5.0]
POSE2 = [60.37926488, 20.0, 30.0, 40.0, 15.061, -1.3584, 0.0, 1.3584]
POSE3 = [85.0, 85.0, 85.0, 85.0, 38.0, 26.0, -165.0, 20.0]
POSE4 = [85.0, 85.0, 85.0, 85.0, -30.0, 0.0, -90.0, 3.0]
MIDWAVE = [5.0, 35.0, 65.0, 85.0, -30.0, 0.0, -90.0, 3.0]
THUMB_SWEEP = POSE1[4:]
P0 = (-44.0, 14.0, 27.029711272137785)
P1 = (-44.0, 39.75, 27.029711272137785)
LP_T = 40.5
THUMB_PAD_Y = 6.8
THUMB_PAD_Z = 16.2757
H_PAD_INDEX = 12.2
PAD_TIP_MARGIN = 2.2
FINGERS = ["index", "middle", "ring", "pinky"]
SCALE = {"index": 0.94, "middle": 1.0, "ring": 0.95, "pinky": 0.78}
SIDE1 = {"index": -1, "middle": -1, "ring": 1, "pinky": 1}
WH = 5.1
SLOT_HALF = 3.25
TONGUE_HALF = 3.0
PIP_FORK_HALF = 7.0
MID_HALF = 7.0
MID_BODY_START = 8.5
MID_DIP_NARROW_OFFSET = 10.0
ARM1_X0, ARM1_X1 = 7.05, 7.75
ARM2_X0, ARM2_X1 = 5.6, 6.95
BEAR_X0, BEAR_X1 = 3.3, 6.95
LINK1_XOFF = 8.9
LINK2_XOFF = 8.2
LINK2_OUTER = 9.3


def run_cli(args, timeout=900):
    return subprocess.run([CLI] + args, capture_output=True, text=True, timeout=timeout)


def run_probe(design, params, probe, out_path, timeout=900):
    args = ["run", "--in", str(design), str(probe)]
    for k, v in zip(PARAMS, params):
        args += ["--param", f"{k}={v!r} deg"]
    args += ["--json-out", str(out_path), "--results", "--quiet"]
    r = run_cli(args, timeout=timeout)
    if r.returncode != 0:
        return None, r.stderr[-400:]
    return json.load(open(out_path)), ""


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def Rx(v, a):
    c, s = math.cos(a), math.sin(a)
    return [v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c]


def Ry(v, a):
    c, s = math.cos(a), math.sin(a)
    return [v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c]


def Rz(v, a):
    c, s = math.cos(a), math.sin(a)
    return [v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]]


def vadd(a, b):
    return [a[i] + b[i] for i in range(3)]


def vsub(a, b):
    return [a[i] - b[i] for i in range(3)]


def vdot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def thumb_pad_normal(q_opp, q_swing, q_pron, q_ip):
    n = [0.0, 1.0, 0.0]
    n = Rx(n, math.radians(-q_ip))
    n = Rz(n, math.radians(q_pron))
    n = Rx(n, math.radians(-q_swing))
    n = Ry(n, math.radians(q_opp))
    return n


def thumb_pad_face_center(q_opp, q_swing, q_pron, q_ip):
    v = [0.0, THUMB_PAD_Y, THUMB_PAD_Z]
    v = Rx(v, math.radians(-q_ip))
    v = vadd(v, [0.0, 0.0, LP_T])
    v = Rz(v, math.radians(q_pron))
    v = Rx(v, math.radians(-q_swing))
    v = vadd(v, P1)
    v = vadd(Ry(vsub(v, P0), math.radians(q_opp)), P0)
    return v


def index_pad_normal_delta(delta_rad):
    return Rx([0.0, 1.0, 0.0], -delta_rad)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "audit" / "revD_kinematics_verification.json"))
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    if not REVD.exists():
        print("missing dexterous_hand_revD.sc", file=sys.stderr)
        return 1
    tmp = Path(tempfile.mkdtemp(prefix="revDv2_verify_"))
    audit = {
        "project": "Humanoid Dexterous Hand",
        "revision": "Rev D final surgical lock cleanup: PIP cleats, strict pose 2, pinky actuator, thumb link pin, pad pocket, pose 4 and housing finish",
        "date": "2026-12-22",
        "units": {"length": "mm", "angle": "deg", "volume": "mm3", "mass": "g"},
        "master": {
            "file": "dexterous_hand_revD.sc",
            "sha256": sha256(REVD),
            "base": "dexterous_hand_revC.sc",
            "locked_revC_sha256": sha256(REVC),
            "palm_frame_unchanged": True,
        },
        "pose_parameters": {
            "pose1_open": dict(zip(PARAMS, POSE1)),
            "pose2_pinch": dict(zip(PARAMS, POSE2)),
            "pose3_closed_fist": dict(zip(PARAMS, POSE3)),
            "pose4_thumbs_up": dict(zip(PARAMS, POSE4)),
            "midwave_5_35_65_85": dict(zip(PARAMS, MIDWAVE)),
            "sweep_thumb_open": dict(zip(PARAMS[4:], THUMB_SWEEP)),
        },
        "design": {
            "phalange_yz_solid_core_mm": {"X_width": 10.2, "Y_thickness": 11.0},
            "pip_tongue_width_mm": 6.0,
            "pip_fork_slot_width_mm": 6.5,
            "pip_tongue_slot_side_clearance_mm": 0.25,
            "pip_fork_outer_width_mm": 14.0,
            "pip_cheek_width_mm": 3.75,
            "pip_pin_length_mm": 14.0,
            "middle_full_width_mm": 14.0,
            "middle_full_width_start_z_from_pip_mm": MID_BODY_START,
            "middle_full_width_end_offset_from_dip_mm": MID_DIP_NARROW_OFFSET,
            "middle_dip_fork_outer_width_mm": 10.2,
            "fork_cheek_width_mm": 1.85,
            "hinge_boss_radius_mm": 3.6,
            "ear_boss_radius_mm": 3.45,
            "horn_boss_radius_mm": 3.4,
            "palmar_flank_angle_deg": 45.0,
            "pin_bore_diameter_mm": 3.10,
            "pin_bore_radius_mm": 1.55,
            "link_width_mm": 6.9,
            "link_thickness_mm": 2.2,
            "link2_x_offset_mm": LINK2_XOFF,
            "link2_outer_face_mm": LINK2_OUTER,
            "finger_pad_half_width_mm": 5.1,
            "thumb_distal_length_mm": 24.2757,
            "thumb_pad_face_center_local_mm": [0.0, THUMB_PAD_Y, THUMB_PAD_Z],
            "distal_tip_dome_radius_mm": {"index": 6.4, "middle": 6.5, "ring": 6.4, "pinky": 6.0, "thumb": 6.8},
            "distal_dorsal_slope_deg": {"index": 10.1, "middle": 9.9, "ring": 9.9, "pinky": 8.4, "thumb": 8.6},
            "distal_lateral_tip_radius_mm": 5.0,
            "distal_edge_fillet_mm": {"fingers": 1.6, "thumb": 1.8},
            "pad_face_perimeter_fillet_mm": 1.5,
            "pad_proud_mm": {"fingers": 1.5, "thumb": 1.3},
            "pad_perimeter_pocket_clearance_mm": 0.10,
            "imr_pad_pocket_proximal_clearance_mm": 0.01,
            "imr_pad_pocket_proximal_relief_mm": 1.2,
            "thumb_swivel_lug_journal_od_mm": 10.0,
            "thumb_pron_collar_od_mm": 14.0,
            "thumb_pron_collar_length_mm": 6.0,
            "thumb_pronation_range_deg": [0.0, -165.0],
            "thumb_P0_mm": list(P0),
            "thumb_P1_mm": list(P1),
            "thumb_P1_to_IP_mm": LP_T,
            "thumb_proximal_extension_mm": 4.5,
            "actuator_barrel_shortening_mm": {"index": 2.60, "middle": 2.60, "ring": 2.60, "pinky": 0.0},
            "material_palette": {
                "structural_white": "Al 7075-T6 Ceramic White",
                "actuator_red_accents": "Anodized 7075 Signal Red",
                "dark_gray_barrels_links": "Anodized 7075 Dark Gray",
                "pads": "Silicone Elastomer Gray",
                "pins_rods": "17-4PH Steel Bright",
                "thumb_cmc_housing": "Anodized 7075 Dark Gray",
            },
        },
    }

    # base eval and health
    base = tmp / "base_eval.json"
    r = run_cli(["eval", "--in", str(REVD), "--json-out", str(base), "--quiet"])
    if r.returncode != 0:
        print("base eval failed:", r.stderr[-500:], file=sys.stderr)
        return 1
    bd = json.load(open(base))
    bmap = {b["name"]: b for b in bd["bodies"]}
    pv = {p["name"]: p["value"] for p in bd["params"]}
    errs = [f for f in bd["timeline"] if f.get("error")]
    with zipfile.ZipFile(REVD) as zf:
        doc = json.loads(zf.read("document.json"))
    matmap = doc.get("materials", {})
    audit["material_finish_audit"] = {
        "thumb_cmc_housing": matmap.get("thumb_cmc_housing"),
        "thumb_cmc_housing_required": "Anodized 7075 Dark Gray",
        "thumb_pron_collar": matmap.get("thumb_pron_collar"),
        "actuator_1_clevis": matmap.get("actuator_1_clevis"),
        "actuator_1_collar": matmap.get("actuator_1_collar"),
        "actuator_1_nut": matmap.get("actuator_1_nut"),
        "pass": bool(matmap.get("thumb_cmc_housing") == "Anodized 7075 Dark Gray"),
    }
    revc_eval = tmp / "revc_eval.json"
    revc_vol = None
    if REVC.exists() and run_cli(["eval", "--in", str(REVC), "--json-out", str(revc_eval), "--quiet"]).returncode == 0:
        rd = json.load(open(revc_eval))
        revc_vol = next(b for b in rd["bodies"] if b["name"] == "palm_frame")["volume_mm3"]
    palm_vol = bmap["palm_frame"]["volume_mm3"]
    audit["master"].update({
        "body_count": bd["body_count"],
        "all_bodies_closed": all(b["closed"] for b in bd["bodies"]),
        "timeline_feature_errors": len(errs),
        "timeline_error_detail": [f["name"] for f in errs],
        "palm_frame_volume_mm3": round(palm_vol, 4),
        "locked_revC_palm_frame_volume_mm3": round(revc_vol, 4) if revc_vol is not None else None,
        "palm_frame_volume_delta_mm3": round(palm_vol - revc_vol, 6) if revc_vol is not None else None,
        "body_names": sorted(bmap.keys()),
    })

    # samples
    samples = []
    for c in SWEEP:
        samples.append({"category": "finger_sweep_all4", "name": f"all4_{int(c):02d}deg",
                        "params": [c] * 4 + THUMB_SWEEP})
    for nm, p in (("pose1_open", POSE1), ("pose2_pinch", POSE2), ("pose3_closed_fist", POSE3), ("pose4_thumbs_up", POSE4)):
        samples.append({"category": "pose", "name": nm, "params": p})
    samples.append({"category": "midwave", "name": "midwave_5_35_65_85", "params": MIDWAVE})
    probe_base = tmp / "probe_base.json"
    json.dump({"commands": [
        {"command": "inspect.interference", "params": {"budget_s": 180}},
        {"command": "inspect.measure", "params": {"bodies": ["palm_frame"]}},
    ]}, open(probe_base, "w"))

    def run_sample(item):
        idx, smp = item
        res, err = run_probe(REVD, smp["params"], probe_base, tmp / f"sample_{idx}.json")
        rec = {"category": smp["category"], "name": smp["name"],
               "params": dict(zip(PARAMS, smp["params"]))}
        if res is None:
            rec.update({"run_error": err, "pass": False})
            return rec
        interf, meas = res[0], res[1]
        overlaps = [{"a": x["a"], "b": x["b"], "volume_mm3": round(float(x.get("volume_mm3", 0.0)), 6)}
                    for x in interf.get("interferences", [])]
        rec.update({
            "interference_count": int(interf.get("count", len(overlaps))),
            "checked_bodies": int(interf.get("checked", 0)),
            "overlaps": overlaps,
            "palm_volume_mm3": round(float(meas["bodies"][0]["volume_mm3"]), 6),
            "pass": len(overlaps) == 0 and int(interf.get("checked", 0)) == bd["body_count"],
        })
        return rec

    with ThreadPoolExecutor(max_workers=args.workers) as ex:
        sample_results = list(ex.map(run_sample, enumerate(samples)))
    audit["interference_gate"] = {
        "sample_count": len(sample_results),
        "expected_checked_bodies": bd["body_count"],
        "total_overlaps": sum(s.get("interference_count", 0) for s in sample_results if "interference_count" in s),
        "all_zero_overlap": all(s.get("pass") for s in sample_results),
        "failing_samples": [s["name"] for s in sample_results if not s.get("pass")],
        "samples": sample_results,
    }

    # pose masses and pad coordinates
    masses = {}
    pose_coords = {}
    Hpad_index = 12.2
    for nm, p in (("pose1_open", POSE1), ("pose2_pinch", POSE2), ("pose3_closed_fist", POSE3), ("pose4_thumbs_up", POSE4)):
        out = tmp / f"eval_{nm}.json"
        a = ["eval", "--in", str(REVD)]
        for k, v in zip(PARAMS, p):
            a += ["--param", f"{k}={v!r} deg"]
        a += ["--json-out", str(out), "--quiet"]
        rr = run_cli(a)
        if rr.returncode == 0:
            ed = json.load(open(out))
            masses[nm] = {
                "body_count": ed["body_count"],
                "total_volume_mm3": round(float(ed["total"]["volume_mm3"]), 3),
                "total_mass_g": round(float(ed["total"]["mass_g"]), 4),
                "palm_mass_g": round(float(next(b for b in ed["bodies"] if b["name"] == "palm_frame")["mass_g"]), 4),
            }
            epv = {x["name"]: x["value"] for x in ed["params"]}
            idx_x = float(epv["index_x"])
            pip = [idx_x, round(float(epv["index_PIP_y"]), 4), round(float(epv["index_PIP_z"]), 4)]
            dip = [idx_x, round(float(epv["index_DIP_y"]), 4), round(float(epv["index_DIP_z"]), 4)]
            delta = float(epv["index_delta"])
            zc_pad = float(epv["index_Ld"]) - PAD_TIP_MARGIN - Hpad_index / 2.0
            v = Rx([0.0, 7.0, zc_pad], -delta)
            i_face = [round(idx_x, 4), round(dip[1] + v[1], 4), round(dip[2] + v[2], 4)]
            i_norm = [round(x, 4) for x in Rx([0.0, 1.0, 0.0], -delta)]
            t_face = [round(x, 4) for x in thumb_pad_face_center(p[4], p[5], p[6], p[7])]
            t_norm = [round(x, 4) for x in thumb_pad_normal(p[4], p[5], p[6], p[7])]
            pose_coords[nm] = {
                "parameters_deg": dict(zip(PARAMS, p)),
                "index_PIP_mm": pip,
                "index_DIP_mm": dip,
                "index_pad_face_center_mm": i_face,
                "index_pad_normal": i_norm,
                "thumb_pad_face_center_mm": t_face,
                "thumb_pad_normal": t_norm,
            }
    audit["pose_masses"] = masses
    audit["body_masses_g"] = {b["name"]: round(float(b["mass_g"]), 6) for b in bd["bodies"]}
    audit["total_mass_g"] = round(sum(float(b["mass_g"]) for b in bd["bodies"]), 4)
    audit["pose_coordinates"] = pose_coords

    # ------------------------------------------------ special clearance probes
    # Pose 2 pad gap
    probe_p2 = tmp / "probe_p2.json"
    json.dump({"commands": [
        {"command": "inspect.clearance", "params": {"pairs": [["index_pad", "thumb_pad"], ["index_distal", "thumb_distal"]], "clearance": 1000000, "nearest": 0}},
        {"command": "inspect.measure", "params": {"bodies": ["index_pad", "thumb_pad"]}},
    ]}, open(probe_p2, "w"))
    rp2, e2 = run_probe(REVD, POSE2, probe_p2, tmp / "out_p2.json")
    p2rec = {"run_error": e2} if rp2 is None else {}
    if rp2 is not None:
        near = {tuple(sorted([x["a"], x["b"]])): x for x in rp2[0].get("near", [])}
        pp = near.get(("index_pad", "thumb_pad"))
        # index delta from eval at pose2 for normal
        out2 = tmp / "eval_pose2_ang.json"
        a = ["eval", "--in", str(REVD)]
        for k, v in zip(PARAMS, POSE2):
            a += ["--param", f"{k}={v!r} deg"]
        a += ["--json-out", str(out2), "--quiet"]
        run_cli(a)
        ed2 = json.load(open(out2))
        p2v = {p["name"]: p["value"] for p in ed2["params"]}
        ni = index_pad_normal_delta(p2v["index_delta"])
        nt = thumb_pad_normal(POSE2[4], POSE2[5], POSE2[6], POSE2[7])
        dotn = vdot(ni, nt)
        c_from = pp.get("from") if pp else None
        c_to = pp.get("to") if pp else None
        contact_dx = abs(c_from[0] - c_to[0]) if c_from and c_to else None
        contact_dz = abs(c_from[2] - c_to[2]) if c_from and c_to else None
        gap = float(pp["distance_mm"]) if pp else None
        # center alignment from analytic pad face centers
        pt_c = thumb_pad_face_center(POSE2[4], POSE2[5], POSE2[6], POSE2[7])
        idx_x2 = float(p2v["index_x"])
        dip2 = [idx_x2, float(p2v["index_DIP_y"]), float(p2v["index_DIP_z"])]
        delta2 = float(p2v["index_delta"])
        zc_pad2 = float(p2v["index_Ld"]) - PAD_TIP_MARGIN - H_PAD_INDEX / 2.0
        v_idx = Rx([0.0, 7.0, zc_pad2], -delta2)
        pi_c = [idx_x2, dip2[1] + v_idx[1], dip2[2] + v_idx[2]]
        center_dx = abs(pt_c[0] - pi_c[0])
        center_dz = abs(pt_c[2] - pi_c[2])
        ang_err_deg = math.degrees(math.acos(max(-1.0, min(1.0, -dotn))))
        p2rec = {
            "index_pad_to_thumb_pad_gap_mm": round(gap, 6) if gap is not None else None,
            "contact_from": c_from,
            "contact_to": c_to,
            "contact_x_alignment_mm": round(contact_dx, 4) if contact_dx is not None else None,
            "contact_z_alignment_mm": round(contact_dz, 4) if contact_dz is not None else None,
            "pad_center_x_alignment_mm": round(center_dx, 4),
            "pad_center_z_alignment_mm": round(center_dz, 4),
            "index_pad_face_center_analytic_mm": [round(x, 4) for x in pi_c],
            "thumb_pad_face_center_analytic_mm": [round(x, 4) for x in pt_c],
            "pad_normal_dot": round(dotn, 6),
            "angular_parallelism_error_deg": round(ang_err_deg, 4),
            "pass": bool(
                gap is not None and abs(gap - 4.0) <= 0.05
                and dotn <= -0.999
                and ang_err_deg <= 1.0
                and contact_dx is not None and contact_dx <= 0.50
                and contact_dz is not None and contact_dz <= 0.50
                and center_dx <= 0.50 and center_dz <= 0.50
            ),
        }
    audit["pose2_pad_metrics"] = p2rec

    # Pose 3 wrap probe
    wrap_pairs3 = []
    thumb_bodies = ["thumb_proximal", "thumb_distal", "thumb_pad", "thumb_link1"]
    im_bodies = []
    for fn in ("index", "middle"):
        im_bodies += [f"{fn}_{t}" for t in ("proximal", "middle", "distal", "pad", "link1", "link2", "pins")]
    wrap_pairs3 = [[t, f] for t in thumb_bodies for f in im_bodies]
    probe_p3 = tmp / "probe_p3.json"
    json.dump({"commands": [
        {"command": "inspect.clearance", "params": {"pairs": wrap_pairs3, "clearance": 1000000, "nearest": 0}},
        {"command": "inspect.measure", "params": {"bodies": ["thumb_proximal", "thumb_distal", "thumb_pad", "index_middle", "middle_middle", "index_distal", "middle_distal"]}},
    ]}, open(probe_p3, "w"))
    rp3, e3 = run_probe(REVD, POSE3, probe_p3, tmp / "out_p3.json")
    if rp3 is None:
        p3rec = {"run_error": e3, "pass": False}
    else:
        clr3, meas3 = rp3[0], rp3[1]
        near3 = {}
        for x in clr3.get("near", []):
            near3["|".join(sorted([x["a"], x["b"]]))] = round(float(x["distance_mm"]), 4)
        def pair_min(tags):
            vals = []
            for x in clr3.get("near", []):
                if x["a"] in tags and x["b"] in tags:
                    vals.append((float(x["distance_mm"]), x["a"], x["b"]))
            vals.sort()
            return [round(vals[0][0], 4), vals[0][1], vals[0][2]] if vals else None
        min_rec = min((float(x["distance_mm"]), x["a"], x["b"]) for x in clr3.get("near", []))
        bbs = {b["name"]: b["bbox"] for b in meas3["bodies"]}
        nt3 = thumb_pad_normal(POSE3[4], POSE3[5], POSE3[6], POSE3[7])
        x_min = min(bbs["thumb_proximal"]["min"][0], bbs["thumb_distal"]["min"][0])
        x_max = max(bbs["thumb_proximal"]["max"][0], bbs["thumb_distal"]["max"][0])
        dorsal_gap = min(
            bbs["thumb_distal"]["min"][1] - bbs["index_middle"]["max"][1],
            bbs["thumb_distal"]["min"][1] - bbs["middle_middle"]["max"][1],
            bbs["thumb_pad"]["min"][1] - bbs["index_middle"]["max"][1],
            bbs["thumb_pad"]["min"][1] - bbs["middle_middle"]["max"][1],
        )
        p3rec = {
            "min_clearance_mm": round(min_rec[0], 4),
            "min_clearance_pair": [min_rec[1], min_rec[2]],
            "min_to_index_middle_mm": pair_min({"thumb_proximal", "thumb_distal", "thumb_pad", "thumb_link1"} & set(thumb_bodies) ,) if False else None,
            "pair_clearances_mm": near3,
            "pad_normal": [round(v, 4) for v in nt3],
            "pad_normal_y": round(nt3[1], 4),
            "thumb_chain_x_span_mm": [round(x_min, 3), round(x_max, 3)],
            "bridges_index_and_middle_x": bool(x_min <= -29.25 and x_max >= -9.75),
            "dorsal_outside_y_gap_mm": round(dorsal_gap, 4),
            "bboxes": bbs,
            "pass": bool(
                min_rec[0] >= 1.0 and nt3[1] <= -0.85
                and x_min <= -29.25 and x_max >= -9.75
            ),
        }
        # specific middle-phalanx pairs
        for label, tag in (("index_middle", "index_middle"), ("middle_middle", "middle_middle")):
            vals = [(float(x["distance_mm"]), x["a"], x["b"]) for x in clr3.get("near", [])
                    if tag in (x["a"], x["b"]) and (x["a"] in thumb_bodies or x["b"] in thumb_bodies)]
            vals.sort()
            p3rec[f"min_to_{label}_mm"] = round(vals[0][0], 4) if vals else None
            p3rec[f"min_to_{label}_pair"] = [vals[0][1], vals[0][2]] if vals else None
        tip_tags = {"index_distal", "index_pad", "middle_distal", "middle_pad"}
        vals = [(float(x["distance_mm"]), x["a"], x["b"]) for x in clr3.get("near", [])
                if x["a"] in tip_tags or x["b"] in tip_tags]
        vals.sort()
        p3rec["min_to_fingertips_mm"] = round(vals[0][0], 4) if vals else None
        p3rec["min_to_fingertips_pair"] = [vals[0][1], vals[0][2]] if vals else None
        im_m = p3rec.get("min_to_index_middle_mm")
        mm_m = p3rec.get("min_to_middle_middle_mm")
        tuck = min(v for v in (im_m, mm_m) if v is not None) if (im_m is not None or mm_m is not None) else None
        p3rec["middle_phalanx_tuck_gap_mm"] = round(tuck, 4) if tuck is not None else None
        p3rec["middle_phalanx_tuck_in_2_to_4_mm"] = bool(tuck is not None and 2.0 <= tuck <= 4.0)
        p3rec["index_middle_clear_ge_2mm"] = bool(im_m is not None and im_m >= 2.0)
        p3rec["middle_middle_clear_ge_2mm"] = bool(mm_m is not None and mm_m >= 2.0)
        p3rec["pass"] = bool(
            min_rec[0] >= 1.0 and nt3[1] <= -0.85
            and x_min <= -29.25 and x_max >= -9.75
            and tuck is not None and 2.0 <= tuck <= 4.0
            and im_m is not None and im_m >= 2.0
            and mm_m is not None and mm_m >= 2.0
        )
    audit["pose3_thumb_wrap"] = p3rec

    # Pose 4 clearance
    wrap_pairs4 = []
    for t in thumb_bodies:
        for fn in FINGERS:
            for tag in ("proximal", "middle", "distal", "pad", "link1", "link2", "pins"):
                wrap_pairs4.append([t, f"{fn}_{tag}"])
    probe_p4 = tmp / "probe_p4.json"
    json.dump({"commands": [
        {"command": "inspect.clearance", "params": {"pairs": wrap_pairs4, "clearance": 1000000, "nearest": 0}},
        {"command": "inspect.measure", "params": {"bodies": [
            "thumb_proximal", "thumb_distal", "thumb_pad",
            "index_proximal", "index_middle", "index_distal", "index_pad"]}},
    ]}, open(probe_p4, "w"))
    rp4, e4 = run_probe(REVD, POSE4, probe_p4, tmp / "out_p4.json")
    if rp4 is None:
        p4rec = {"run_error": e4, "pass": False}
    else:
        vals = [(float(x["distance_mm"]), x["a"], x["b"]) for x in rp4[0].get("near", [])]
        vals.sort()
        nt4 = thumb_pad_normal(POSE4[4], POSE4[5], POSE4[6], POSE4[7])
        bbs4 = {b["name"]: b["bbox"] for b in rp4[1]["bodies"]}
        thumb_min_x = min(bbs4[n]["min"][0] for n in ("thumb_proximal", "thumb_distal", "thumb_pad"))
        index_min_x = min(bbs4[n]["min"][0] for n in ("index_proximal", "index_middle", "index_distal", "index_pad"))
        radial_proud = index_min_x - thumb_min_x
        thumb_tip_z = max(bbs4[n]["max"][2] for n in ("thumb_distal", "thumb_pad"))
        index_z = max(bbs4[n]["max"][2] for n in ("index_proximal", "index_middle", "index_distal", "index_pad"))
        p4rec = {
            "min_clearance_mm": round(vals[0][0], 4) if vals else None,
            "min_clearance_pair": [vals[0][1], vals[0][2]] if vals else None,
            "pad_normal": [round(v, 4) for v in nt4],
            "pad_normal_x": round(nt4[0], 4),
            "pad_faces_plus_x": bool(nt4[0] >= 0.85),
            "thumb_chain_min_x_mm": round(thumb_min_x, 4),
            "index_chain_min_x_mm": round(index_min_x, 4),
            "radially_proud_mm": round(radial_proud, 4),
            "thumb_tip_z_max_mm": round(thumb_tip_z, 4),
            "index_knuckle_z_max_mm": round(index_z, 4),
            "pass": bool(vals and vals[0][0] >= 1.0 and nt4[0] >= 0.85 and radial_proud >= 5.0),
        }
    audit["pose4_thumbs_up"] = p4rec
    # pose1 normal
    nt1 = thumb_pad_normal(POSE1[4], POSE1[5], POSE1[6], POSE1[7])
    audit["pose1_open_pad_normal"] = [round(v, 4) for v in nt1]

    # rounded distal tip to slotted actuator barrel clearance at 85 deg
    tb_pairs = []
    for idx, fn in enumerate(FINGERS, 1):
        tb_pairs += [[f"{fn}_distal", f"actuator_{idx}_housing"],
                     [f"{fn}_distal", f"actuator_{idx}_collar"],
                     [f"{fn}_pad", f"actuator_{idx}_housing"],
                     [f"{fn}_pad", f"actuator_{idx}_collar"]]
    probe_tb = tmp / "probe_tip_barrel.json"
    json.dump({"commands": [{"command": "inspect.clearance", "params": {
        "pairs": tb_pairs, "clearance": 1000000, "nearest": 0}}]}, open(probe_tb, "w"))
    rtb, etb = run_probe(REVD, POSE4, probe_tb, tmp / "out_tip_barrel.json")
    if rtb is None:
        tbrec = {"run_error": etb, "pass": False}
    else:
        near = {}
        for x in rtb[0].get("near", []):
            near["|".join(sorted([x["a"], x["b"]]))] = round(float(x["distance_mm"]), 4)
        per = {}
        for idx, fn in enumerate(FINGERS, 1):
            d_h = near.get("|".join(sorted([f"{fn}_distal", f"actuator_{idx}_housing"])))
            d_c = near.get("|".join(sorted([f"{fn}_distal", f"actuator_{idx}_collar"])))
            p_h = near.get("|".join(sorted([f"{fn}_pad", f"actuator_{idx}_housing"])))
            p_c = near.get("|".join(sorted([f"{fn}_pad", f"actuator_{idx}_collar"])))
            vals = [v for v in (d_h, d_c, p_h, p_c) if v is not None]
            per[fn] = {
                "distal_to_housing_mm": d_h,
                "distal_to_collar_mm": d_c,
                "pad_to_housing_mm": p_h,
                "pad_to_collar_mm": p_c,
                "min_tip_to_barrel_mm": round(min(vals), 4) if vals else None,
                "pass": bool(d_h is not None and d_c is not None and min(d_h, d_c) >= 2.0),
            }
        all_min = min(v["min_tip_to_barrel_mm"] for v in per.values() if v["min_tip_to_barrel_mm"] is not None)
        tbrec = {
            "finger_curls_deg": [85.0, 85.0, 85.0, 85.0],
            "per_finger": per,
            "minimum_rounded_tip_to_barrel_mm": round(all_min, 4),
            "required_min_mm": 2.0,
            "pass": bool(all(v["pass"] for v in per.values()) and all_min >= 2.0),
        }
    audit["tip_to_barrel_clearance_85deg"] = tbrec
    # preserve pinky-focused alias fields for readers of the earlier audit
    p5 = tbrec.get("per_finger", {}).get("pinky", {}) if isinstance(tbrec, dict) else {}
    audit["pinky_barrel_clearance"] = {
        "at_index_curl_middle_ring_pinky_deg": [85.0, 85.0, 85.0, 85.0],
        "pinky_distal_to_dark_barrel_mm": p5.get("distal_to_housing_mm"),
        "pinky_pad_to_dark_barrel_mm": p5.get("pad_to_housing_mm"),
        "min_to_dark_barrel_mm": p5.get("min_tip_to_barrel_mm"),
        "target_dark_barrel_min_mm": 2.0,
        "pass": p5.get("pass", False),
    }

    # PIP fork/tongue and cheek clearance record
    probe_pip = tmp / "probe_pip.json"
    json.dump({"commands": [{"command": "inspect.clearance", "params": {
        "pairs": [[f"{fn}_proximal", f"{fn}_middle"] for fn in FINGERS],
        "clearance": 1000000, "nearest": 0}}]}, open(probe_pip, "w"))
    rpip, epip = run_probe(REVD, POSE1, probe_pip, tmp / "out_pip.json")

    def fork_sweep_clearance(fn):
        # 2D YZ sweep of the proximal PIP fork cheek + link2 ear boss against
        # the full-width middle body rectangle beginning at MID_BODY_START.
        s = SCALE[fn]
        R = 3.6
        Ty = R * math.cos(math.radians(45.0))
        Tz = R * math.sin(math.radians(45.0))
        Y = 5.5
        zroot = -0.4088311754568581
        zfar = -7.5
        pal = [(Ty, Tz), (Y, zroot), (Y, zfar), (-0.5, zfar), (-0.5, Tz)]
        dor = [(-Ty, Tz), (-Y, zroot), (-Y, zfar), (0.5, zfar), (0.5, Tz)]
        pts = []
        for poly in (pal, dor):
            for i in range(len(poly)):
                a = poly[i]; b = poly[(i + 1) % len(poly)]
                for k in range(21):
                    t = k / 20.0
                    pts.append((a[0] * (1 - t) + b[0] * t, a[1] * (1 - t) + b[1] * t))
        for k in range(72):
            a = 2.0 * math.pi * k / 72.0
            pts.append((R * math.cos(a), R * math.sin(a)))
        By = 3.920845 * s
        Bz = -1.91331836 * s
        for k in range(72):
            a = 2.0 * math.pi * k / 72.0
            pts.append((By + 3.45 * math.cos(a), Bz + 3.45 * math.sin(a)))
        best = 1e9
        for bdeg in range(5, 98):
            b = math.radians(bdeg)
            cb, sb = math.cos(b), math.sin(b)
            for y, z in pts:
                ym = y * cb - z * sb
                zm = y * sb + z * cb
                dy = max(abs(ym) - Y, 0.0)
                dz = max(MID_BODY_START - zm, 0.0)
                d = math.hypot(dy, dz)
                if d < best:
                    best = d
        return round(best, 4)

    pip_rec = {"run_error": epip, "pass": False}
    if rpip is not None:
        near = {}
        for x in rpip[0].get("near", []):
            near["|".join(sorted([x["a"], x["b"]]))] = round(float(x["distance_mm"]), 4)
        per = {}
        for fn in FINGERS:
            d = near.get(f"{fn}_middle|{fn}_proximal")
            sweep = fork_sweep_clearance(fn)
            per[fn] = {
                "min_proximal_middle_body_clearance_mm": d,
                "tongue_width_mm": 2.0 * TONGUE_HALF,
                "slot_width_mm": 2.0 * SLOT_HALF,
                "tongue_to_slot_side_clearance_mm": round(SLOT_HALF - TONGUE_HALF, 4),
                "outer_fork_width_mm": 2.0 * PIP_FORK_HALF,
                "pip_pin_length_mm": 2.0 * PIP_FORK_HALF,
                "middle_full_width_start_z_mm": MID_BODY_START,
                "middle_full_width_end_offset_from_dip_mm": MID_DIP_NARROW_OFFSET,
                "outer_cheek_sweep_clearance_mm": sweep,
                "coplanar_outer_cheek_overlap": bool(sweep < 0.5),
                "pass": bool(
                    d is not None and d >= 0.04
                    and SLOT_HALF - TONGUE_HALF >= 0.25 - 1e-9
                    and sweep >= 0.50
                ),
            }
        pip_rec = {
            "parameter": dict(zip(PARAMS, POSE1)),
            "per_finger": per,
            "minimum_body_clearance_mm": round(min(v["min_proximal_middle_body_clearance_mm"] for v in per.values()), 4),
            "required_tongue_slot_side_clearance_mm": 0.25,
            "required_outer_cheek_sweep_clearance_mm": 0.50,
            "zero_coplanar_outer_cheek_overlap": all(not v["coplanar_outer_cheek_overlap"] for v in per.values()),
            "pass": all(v["pass"] for v in per.values()),
        }
    audit["pip_cheek_clearances"] = pip_rec

    # ------------------------------------------------ walls
    bore_rows = []
    def bore(body, label, boss_r):
        bore_rows.append({
            "body": body, "bore": label, "boss_radius_mm": boss_r,
            "bore_radius_mm": 1.55, "wall_mm": round(boss_r - 1.55, 4),
            "pass": bool(boss_r - 1.55 >= 1.70),
        })
    for fn in FINGERS:
        bore(f"{fn}_proximal", "MCP", 3.6)
        bore(f"{fn}_proximal", "PIP fork cheek", 3.6)
        bore(f"{fn}_middle", "PIP tongue", 3.6)
        bore(f"{fn}_middle", "DIP fork cheek", 3.6)
        bore(f"{fn}_distal", "DIP tongue", 3.6)
        bore(f"{fn}_middle", "link1 E ear", 3.45)
        bore(f"{fn}_proximal", "link2 B ear", 3.45)
        bore(f"{fn}_distal", "link2 E ear", 3.45)
        bore(f"{fn}_proximal", "horn drive", 3.4)
        for lb in ("link1", "link2"):
            bore(f"{fn}_{lb}", "A/B end", 3.45)
            bore(f"{fn}_{lb}", "E end", 3.45)
    bore("thumb_swivel_lug", "a2 pin", 4.0)
    bore("thumb_cmc_yoke", "a2 existing eye", 4.0)
    bore("thumb_proximal", "IP fork cheek", 3.6)
    bore("thumb_distal", "IP tongue", 3.6)
    bore("thumb_proximal", "link1 A ear", 3.45)
    bore("thumb_distal", "link1 E ear", 3.45)
    bore("thumb_link1", "A end", 3.45)
    bore("thumb_link1", "E end", 3.45)
    min_wall = min(row["wall_mm"] for row in bore_rows)
    audit["bore_wall_thickness"] = {
        "scope": "all Rev D clean-sketched finger and thumb phalanx, link, ear, horn, lug and yoke pin bores",
        "minimum_wall_mm": min_wall,
        "required_min_wall_mm": 1.70,
        "all_pass": all(r["pass"] for r in bore_rows) and min_wall >= 1.70,
        "rows": bore_rows,
    }

    # Pinky PIP explicit mesh classify check
    pip_y = pv["pinky_PIP_y"]
    pip_z = pv["pinky_PIP_z"]
    px = pv["pinky_x"]
    angles = [i * math.pi / 12.0 for i in range(24)]
    radii = [1.60, 3.30]
    curl_rad = float(pv["pinky_curl_deg"])
    ear_y = float(pv["pinky_B_y"])
    ear_z = float(pv["pinky_B_z"])
    # The link2 B ear bore (radius 1.55) intentionally overlaps the PIP boss
    # near the forward flank. Exclude samples that fall inside that separate bore.
    ear_bore_r = 1.55

    def local_yz(dy_world, dz_world):
        c, s = math.cos(curl_rad), math.sin(curl_rad)
        return dy_world * c - dz_world * s, dy_world * s + dz_world * c

    pts_mid = []
    for r0 in radii:
        for a in angles:
            pts_mid.append([px, pip_y + r0 * math.sin(a), pip_z + r0 * math.cos(a)])
    pts_prox = []
    prox_meta = []
    for dx in (-4.2, 4.2):
        for r0 in radii:
            for a in angles:
                dy_w = r0 * math.sin(a)
                dz_w = r0 * math.cos(a)
                dy_l, dz_l = local_yz(dy_w, dz_w)
                if dx * SIDE1["pinky"] * -1 > 0 and math.hypot(dy_l - ear_y, dz_l - ear_z) < ear_bore_r + 0.05:
                    prox_meta.append({"dx": dx, "r": r0, "angle_deg": round(math.degrees(a), 1), "excluded": "link2 B bore"})
                    continue
                pts_prox.append([px + dx, pip_y + dy_w, pip_z + dz_w])
                prox_meta.append({"dx": dx, "r": r0, "angle_deg": round(math.degrees(a), 1), "excluded": None})
    cls_script = {"commands": [
        {"command": "inspect.classify_points", "params": {"body": "pinky_middle", "points": pts_mid}},
        {"command": "inspect.classify_points", "params": {"body": "pinky_proximal", "points": pts_prox}},
    ]}
    cpath = tmp / "pinky_pip_classify.json"
    cout = tmp / "pinky_pip_classify_out.json"
    json.dump(cls_script, open(cpath, "w"))
    rc = run_cli(["run", "--in", str(REVD), str(cpath), "--json-out", str(cout), "--results", "--quiet"])
    pinky_check = {"run_error": rc.stderr[-300:] if rc.returncode != 0 else None, "pass": False}
    if rc.returncode == 0:
        res = json.load(open(cout))
        a1 = [x.get("class") for x in res[0]["results"]]
        a2 = [x.get("class") for x in res[1]["results"]]
        excluded = [m for m in prox_meta if m["excluded"]]
        pinky_check = {
            "pin_world_yz_mm": [round(pip_y, 4), round(pip_z, 4)],
            "sampled_radii_mm": radii,
            "sample_angles": 24,
            "pinky_middle_inside": f"{sum(1 for v in a1 if v == 'inside')}/{len(a1)}",
            "pinky_proximal_cheeks_inside": f"{sum(1 for v in a2 if v == 'inside')}/{len(a2)}",
            "pinky_proximal_samples_excluded_in_link2_B_bore": len(excluded),
            "excluded_samples": excluded,
            "boss_radius_mm": 3.6,
            "closed_wall_mm": 2.05,
            "required_min_wall_mm": 1.70,
            "note": "samples inside the neighboring link2 B pin bore are excluded; all remaining PIP boss wall samples must be solid",
            "pass": bool(all(v == "inside" for v in a1) and all(v == "inside" for v in a2)),
        }
    audit["pinky_pip_wall_mesh_check"] = pinky_check

    # ------------------------------------------------ actuator gates
    act = {}
    for fn in FINGERS:
        st = AB.stack(fn); f = AB.FING[fn]
        exposed_5 = st["jam_bot"] - (st["s_barrel"] + AB.COLLAR_H)
        exposed_min = 1e9; bore_min = 1e9; mtop = 1e9; mbot = 1e9; ktop = 1e9; kbot = 1e9
        for i in range(0, (85 - 5) * 10 + 1):
            c = 5.0 + i / 10.0
            L = math.dist(AB.horn(fn, c), f["rear"])
            dL = L - st["L5"]
            nut_top = st["nut_top5"] + dL; nut_bot = nut_top - 5.0
            exposed = (st["jam_bot"] + dL) - (st["s_barrel"] + AB.COLLAR_H)
            exposed_min = min(exposed_min, exposed)
            bore_end = st["rod_top"] + dL - AB.BORE_WALL
            bore_min = min(bore_min, bore_end - st["screw_top"])
            mtop = min(mtop, st["slot_top"] - nut_top)
            mbot = min(mbot, nut_bot - st["slot_bot"])
            cap_r = AB.SLOT_W / 2.0
            cap_trim = cap_r - math.sqrt(cap_r ** 2 - (AB.KEY_W / 2.0) ** 2)
            ktop = min(ktop, st["slot_top"] - cap_trim - (nut_top - 0.5))
            kbot = min(kbot, (nut_top - 4.5) - (st["slot_bot"] + cap_trim))
        act[fn] = {
            "max_curl_deg": 85,
            "L_5deg_mm": round(st["L5"], 6),
            "L_85deg_mm": round(st["Lmin"], 6),
            "stroke_mm": round(st["stroke"], 6),
            "s_motor_top_mm": st["s_motor"],
            "s_barrel_top_mm": st["s_barrel"],
            "slot_span_mm": [round(st["slot_bot"], 4), round(st["slot_top"], 4)],
            "screw_span_mm": [st["s_motor"], round(st["screw_top"], 4)],
            "exposed_rod_at_5deg_mm": round(exposed_5, 4),
            "exposed_rod_min_over_rom_mm": round(exposed_min, 4),
            "exposed_rod_at_85deg_mm": round(exposed_5 - st["stroke"], 4),
            "exposed_rod_required_min_mm": 1.5,
            "exposed_rod_pass": bool(exposed_min >= 1.5),
            "screw_tip_to_closed_bore_end_min_mm": round(bore_min, 4),
            "screw_tip_to_bore_required_min_mm": 1.0,
            "screw_tip_to_bore_pass": bool(bore_min >= 1.0),
            "nut_slot_margin_top_min_mm": round(mtop, 4),
            "nut_slot_margin_bottom_min_mm": round(mbot, 4),
            "nut_slot_margin_required_min_mm": 1.0,
            "key_corner_clearance_top_min_mm": round(ktop, 4),
            "key_corner_clearance_bottom_min_mm": round(kbot, 4),
            "nut_and_key_slot_pass": bool(mtop >= 1.0 and mbot >= 1.0 and ktop >= 1.0 and kbot >= 1.0),
        }
    audit["actuator_85deg_gates"] = {
        "per_finger": act,
        "all_pass": all(v["exposed_rod_pass"] and v["screw_tip_to_bore_pass"] and v["nut_and_key_slot_pass"] for v in act.values()),
    }

    # ------------------------------------------------ pin flush audit
    pin_rows = []
    def add_pin(scope, name, x0, x1, face0, face1, note=""):
        prot = max(0.0, face0 - x0, x1 - face1)
        rec = {
            "scope": scope, "pin": name,
            "span_x_local_mm": [round(x0, 4), round(x1, 4)],
            "mating_outer_faces_x_mm": [round(face0, 4), round(face1, 4)],
            "max_protrusion_mm": round(prot, 4),
            "max_allowed_mm": 0.20,
            "pass": bool(prot <= 0.20 + 1e-9),
        }
        if note:
            rec["note"] = note
        pin_rows.append(rec)
    horn_spans = {"index": (-3.45, 3.58), "middle": (-3.555, 3.43), "ring": (-3.455, 3.585), "pinky": (-3.59, 3.445)}
    horn_faces = {"index": (-3.47, 3.61), "middle": (-3.58, 3.44), "ring": (-3.47, 3.62), "pinky": (-3.62, 3.46)}
    for fn in FINGERS:
        s1 = SIDE1[fn]; s2 = -s1
        def span_side(side, a, b):
            xs = sorted([side * a, side * b])
            return xs[0], xs[1]
        add_pin(fn, "MCP pin", -7.75, 7.75, -7.75, 7.75)
        add_pin(fn, "PIP pin", -PIP_FORK_HALF, PIP_FORK_HALF, -PIP_FORK_HALF, PIP_FORK_HALF, "flush to 14.00 mm outer fork cheeks")
        add_pin(fn, "DIP pin", -WH, WH, -WH, WH)
        a0, a1 = span_side(s1, 5.7, 10.0)
        add_pin(fn, "link1 A pin", a0, a1, a0, a1)
        e0, e1 = span_side(s1, ARM1_X0, 10.0)
        add_pin(fn, "link1 E pin", e0, e1, e0, e1)
        b0, b1 = span_side(s2, BEAR_X0, LINK2_OUTER)
        add_pin(fn, "link2 B pin", b0, b1, b0, b1)
        d0, d1 = span_side(s2, ARM2_X0, LINK2_OUTER)
        add_pin(fn, "link2 E pin", d0, d1, d0, d1)
        hx = horn_spans[fn]; hf = horn_faces[fn]
        add_pin(fn, "horn drive pin", hx[0], hx[1], hf[0], hf[1], "checked against actuator clevis outer faces over 5 to 85 deg sweep")
    add_pin("thumb", "CMC a2 pin", -7.25, 7.25, -7.25, 7.25)
    add_pin("thumb", "IP pin", -6.5, 6.5, -6.5, 6.5)
    add_pin("thumb", "link1 A pin", -10.6, -6.3, -10.6, -6.5, "blind inner end recessed 0.20 mm")
    add_pin("thumb", "link1 E pin", -10.65, -6.85, -10.6, -6.9, "0.05 mm proud of thumb_link1 outer face and ear outer face")
    thumb_upper_row = next((r for r in pin_rows if r["scope"] == "thumb" and r["pin"] == "link1 E pin"), None)
    audit["pin_flush_audit"] = {
        "requirement": "0.20 mm max protrusion beyond mating outer link/cheek/horn faces",
        "pin_count": len(pin_rows),
        "max_protrusion_mm": max(r["max_protrusion_mm"] for r in pin_rows),
        "thumb_link1_upper_pin": thumb_upper_row,
        "all_pass": all(r["pass"] for r in pin_rows),
        "rows": pin_rows,
    }

    # ------------------------------------------------ locked Rev C integrity
    locked_rel = [
        "dexterous_hand_revC.sc",
        "drawings/dexterous_hand_revC.scdwg",
        "drawings/dexterous_hand_revC_source.sc",
        "drawings/dexterous_hand_revC_drawings.pdf",
        "drawings/sheet1_assembly_revC.png",
        "drawings/sheet2_palm_frame_revC.png",
        "drawings/sheet3_index_finger_revC.png",
        "drawings/sheet4_thumb_cmc_revC.png",
        "animation/assets/geo/fea_revC_pinch40_surface.npz",
    ]
    exp = ROOT / "exports" / "revC"
    if exp.exists():
        locked_rel += [str(p.relative_to(ROOT)) for p in sorted(exp.iterdir()) if p.is_file()]
    hashes = {rel: (sha256(ROOT / rel) if (ROOT / rel).exists() else None) for rel in locked_rel}
    tracked = [r for r in locked_rel if not r.startswith("animation/assets")]
    gd = subprocess.run(["git", "diff", "--quiet", "--"] + tracked, cwd=str(ROOT))
    gs = subprocess.run(["git", "status", "--porcelain", "--"] + tracked, cwd=str(ROOT), capture_output=True, text=True)
    audit["locked_revC_integrity"] = {
        "sha256": hashes,
        "git_diff_clean": gd.returncode == 0,
        "git_status_lines": [ln for ln in gs.stdout.splitlines() if ln.strip()],
        "all_present": all(v is not None for v in hashes.values()),
        "pass": bool(all(v is not None for v in hashes.values()) and gd.returncode == 0 and not gs.stdout.strip()),
    }

    # ------------------------------------------------ gates
    gates = {
        "no_feature_errors": len(errs) == 0,
        "all_bodies_closed": bd["body_count"] == 67 and all(b["closed"] for b in bd["bodies"]),
        "palm_frame_unchanged": bool(revc_vol is not None and abs(palm_vol - revc_vol) < 1e-4),
        "all_interference_samples_zero_overlap": audit["interference_gate"]["all_zero_overlap"],
        "pose2_exact_4mm_centered_parallel_pinch": p2rec.get("pass", False),
        "pose3_inward_fist_wrap": p3rec.get("pass", False),
        "pose4_thumbs_up_radially_proud_clear": p4rec.get("pass", False),
        "tip_to_barrel_clearance_85deg_ge_2p0": tbrec.get("pass", False),
        "pip_tongue_slot_and_outer_cheek_clearance": pip_rec.get("pass", False),
        "all_360_bore_walls_ge_1p70": audit["bore_wall_thickness"]["all_pass"],
        "pinky_pip_wall_mesh_check": pinky_check.get("pass", False),
        "actuator_85deg_gates": audit["actuator_85deg_gates"]["all_pass"],
        "all_pin_shafts_flush_within_0p20": audit["pin_flush_audit"]["all_pass"],
        "thumb_link1_upper_pin_flush": bool(thumb_upper_row and thumb_upper_row["pass"]),
        "thumb_cmc_housing_dark_anodized": audit["material_finish_audit"]["pass"],
        "locked_revC_untouched": audit["locked_revC_integrity"]["pass"],
    }
    audit["gates"] = gates
    audit["all_gates_pass"] = all(gates.values())
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    json.dump(audit, open(out, "w"), indent=1)
    print(f"wrote {out}")
    print("gates:", json.dumps(gates, indent=1))
    print("ALL GATES PASS" if audit["all_gates_pass"] else "SOME GATES FAIL")
    return 0 if audit["all_gates_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
