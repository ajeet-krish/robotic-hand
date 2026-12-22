#!/usr/bin/env python3
"""Rev D kinematics, interference, relief, actuator and locked-file verification.

Runs the full 65-body interference gate on dexterous_hand_revD.sc and writes
audit/revD_kinematics_verification.json.
"""

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REVD = ROOT / "dexterous_hand_revD.sc"
REVC = ROOT / "dexterous_hand_revC.sc"
CLI = "solidcraft-cli"
sys.path.insert(0, str(ROOT / "scripts"))
import revD_actuator_build as AB  # noqa: E402

FINGERS = ["index", "middle", "ring", "pinky"]
PARAM_NAMES = [
    "index_curl_deg", "middle_curl_deg", "ring_curl_deg", "pinky_curl_deg",
    "thumb_opp_deg", "thumb_curl_deg",
]
SWEEP = [5.0, 20.0, 40.0, 60.0, 75.0, 80.0, 85.0]
THUMB_CLEAR = (64.0, 10.0)
POSE1 = [5.0, 5.0, 5.0, 5.0, 80.0, 5.0]
POSE2 = [59.8743, 20.0, 30.0, 40.0, 86.669, -0.627]
POSE3 = [85.0, 85.0, 85.0, 85.0, 100.0, 20.0]
POSE4 = [85.0, 85.0, 85.0, 85.0, 64.0, 10.0]
MIDWAVE = [5.0, 35.0, 65.0, 85.0, 64.0, 10.0]
SCALE = {"index": 0.94, "middle": 1.0, "ring": 0.95, "pinky": 0.78}
MCP_Z = {"index": 92.0, "middle": 96.0, "ring": 93.0, "pinky": 86.0}
PAD_LEN = {
    "index": 12.2, "middle": 12.2 / 0.94, "ring": 12.2 * 0.95 / 0.94,
    "pinky": 12.2 * 0.78 / 0.94,
}
EXT_PIP100 = {"index": 87.09, "middle": 87.16, "ring": 87.10, "pinky": 86.87}
EXT_DIP75 = {"index": 96.27, "middle": 96.74, "ring": 96.35, "pinky": 94.84}
LINK1 = {
    "index": ((-2.457305, -6.75139), 39.601837),
    "middle": ((-2.45982, -6.7583), 42.149889),
    "ring": ((-2.457746, -6.752601), 40.025697),
    "pinky": ((-2.448746, -6.727875), 32.876755),
}


def run_cli(args, timeout=900):
    return subprocess.run([CLI] + args, capture_output=True, text=True, timeout=timeout)


def run_probe(design, params, probe, out_path, timeout=900):
    args = ["run", "--in", str(design), str(probe)]
    for k, v in zip(PARAM_NAMES, params):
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


def R_x(v, a):
    c, s = math.cos(a), math.sin(a)
    return [v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c]


def R_y(v, a):
    c, s = math.cos(a), math.sin(a)
    return [v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def kinematics(fn, curl, gamma, delta):
    s = SCALE[fn]
    lp, lm, ld = 44.0 * s, 28.0 * s, 24.0 * s
    c, g, d = map(math.radians, (curl, gamma, delta))
    p_y = lp * math.sin(c)
    p_z = MCP_Z[fn] + lp * math.cos(c)
    d_y = p_y + lm * math.sin(g)
    d_z = p_z + lm * math.cos(g)
    return p_y, p_z, d_y, d_z


def pad_normal_alignment():
    # Analytic index pad versus thumb pad normal alignment at Pose 2.
    fn = "index"
    s = SCALE[fn]
    em, l1 = LINK1[fn]
    l2 = AB.stack(fn)["L5"] * 0.0 + 26.04791016 * s
    # solve index kinematics from link geometry
    # use stored pose 2 angles from analytical solver
    ci, o, ct = POSE2[0], POSE2[4], POSE2[5]
    lp, lm = 44.0 * s, 28.0 * s
    cr = math.radians(ci)
    dy = 7.0 - lp * math.sin(cr)
    dz = -4.0 - lp * math.cos(cr)
    d = math.hypot(dy, dz)
    r1 = math.hypot(*em)
    chi = math.acos((d * d + r1 * r1 - l1 * l1) / (2 * d * r1))
    gamma = math.atan2(dy, dz) + chi - math.atan2(em[0], em[1])
    beta = gamma - cr
    ed = (-3.079 * s, -4.927 * s)
    lm_len = 28.0 * s
    d2y = 3.920845 * s - lm_len * math.sin(beta)
    d2z = -1.91331836 * s - lm_len * math.cos(beta)
    d2 = math.hypot(d2y, d2z)
    r2 = math.hypot(*ed)
    chi2 = math.acos((d2 * d2 + r2 * r2 - l2 * l2) / (2 * d2 * r2))
    delta = cr + math.atan2(d2y, d2z) + chi2 - math.atan2(ed[0], ed[1])
    ni = [0.0, math.cos(delta), -math.sin(delta)]
    hinge = 1.5782314678386054
    oppoff = 1.438669984068318
    qz = 25.752425323211
    opp_ang = oppoff - math.radians(80) + 1.75 * (math.radians(o) - math.radians(80))
    ang_f = hinge - math.radians(1.75 * ct)
    nt = R_x([0.0, 1.0, 0.0], ang_f)
    nt = R_x(nt, math.radians(-90.0))
    nt = R_y(nt, opp_ang)
    c = max(-1.0, min(1.0, -dot(ni, nt)))
    return math.degrees(math.acos(c))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "audit" / "revD_kinematics_verification.json"))
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    if not REVD.exists():
        print("missing dexterous_hand_revD.sc; run scripts/revD_build.sh", file=sys.stderr)
        return 1

    tmp = Path(tempfile.mkdtemp(prefix="revD_verify_"))
    audit = {
        "project": "Humanoid Dexterous Hand",
        "revision": "Rev D humanoid fist kinematics and joint geometry",
        "date": "2026-12-22",
        "units": {"length": "mm", "angle": "deg", "volume": "mm3", "mass": "g"},
        "master": {
            "file": "dexterous_hand_revD.sc",
            "sha256": sha256(REVD),
            "base": "copy of dexterous_hand_revC.sc",
            "locked_revC_sha256": sha256(REVC),
        },
        "pose_parameters": {
            "pose1_open": dict(zip(PARAM_NAMES, POSE1)),
            "pose2_pinch": dict(zip(PARAM_NAMES, POSE2)),
            "pose3_humanoid_fist": dict(zip(PARAM_NAMES, POSE3)),
            "pose4_thumbs_up": dict(zip(PARAM_NAMES, POSE4)),
            "midwave_stagger_5_35_65_85": dict(zip(PARAM_NAMES, MIDWAVE)),
            "sweep_thumb_clear": {"thumb_opp_deg": THUMB_CLEAR[0], "thumb_curl_deg": THUMB_CLEAR[1]},
        },
        "design_parameters": {
            "knuckle_radius_mm": {fn: round(6.0 * SCALE[fn], 3) for fn in FINGERS},
            "thumb_ip_knuckle_radius_mm": 6.0,
            "thumb_distal_tongue_radius_mm": 5.5,
            "condyle_pin_diameter_mm": 3.10,
            "pip_relief_angle_deg": 47.0,
            "pip_relief_setback_mm": {fn: round(6.2 * (0.78 if fn == "pinky" else 1.0), 3) for fn in FINGERS},
            "dip_relief_angle_deg": 50.0,
            "dip_relief_from_palmar_face_deg": 40.0,
            "dip_relief_setback_mm": 5.0,
            "pip_dip_clevis_slot_width_mm": 7.0,
            "clevis_slot_side_clearance_mm": 0.5,
            "tactile_pad_length_mm": {fn: round(PAD_LEN[fn], 3) for fn in FINGERS},
            "tactile_pad_protrusion_mm": 1.50,
            "tactile_pad_pocket_perimeter_clearance_mm": 0.10,
            "tactile_pad_proximal_bevel_radius_mm": 1.50,
        },
    }

    # ------------------------------------------------------------ eval health and angle table
    health_eval = tmp / "health.json"
    r = run_cli(["eval", "--in", str(REVD), "--json-out", str(health_eval), "--quiet"])
    if r.returncode != 0:
        print("base eval failed:", r.stderr[-500:], file=sys.stderr)
        return 1
    hd = json.load(open(health_eval))
    body_names = [b["name"] for b in hd["bodies"]]
    palm_ev = next(b for b in hd["bodies"] if b["name"] == "palm_frame")
    errs = [f for f in hd["timeline"] if f.get("error")]
    revc_eval = tmp / "revc_health.json"
    revc_vol = None
    if REVC.exists():
        rrc = run_cli(["eval", "--in", str(REVC), "--json-out", str(revc_eval), "--quiet"])
        if rrc.returncode == 0:
            rd = json.load(open(revc_eval))
            revc_vol = next(b for b in rd["bodies"] if b["name"] == "palm_frame")["volume_mm3"]
    audit["master"].update({
        "body_count": hd["body_count"],
        "timeline_feature_count": len(hd["timeline"]),
        "timeline_feature_errors": len(errs),
        "timeline_error_detail": [f["name"] for f in errs],
        "all_bodies_closed": all(b["closed"] for b in hd["bodies"]),
        "palm_frame_volume_mm3": round(palm_ev["volume_mm3"], 4),
        "locked_revC_palm_frame_volume_mm3": round(revc_vol, 4) if revc_vol is not None else None,
        "palm_frame_volume_delta_mm3": round(palm_ev["volume_mm3"] - revc_vol, 6) if revc_vol is not None else None,
        "palm_frame_faces": palm_ev["faces"],
        "finger_self_clearance_cuts_suppressed": [
            f"{fn}_{tag}" for fn in FINGERS
            for tag in ("prox_mid_clear", "dist_mid_clear", "pad_mid_clearance")
        ],
    })

    angle_table = {}
    for curl in SWEEP:
        params = [curl] * 4 + list(THUMB_CLEAR)
        out = tmp / f"angle_{int(curl)}.json"
        a = ["eval", "--in", str(REVD)]
        for k, v in zip(PARAM_NAMES, params):
            a += ["--param", f"{k}={v!r} deg"]
        a += ["--json-out", str(out), "--quiet"]
        rr = run_cli(a)
        if rr.returncode != 0:
            print("eval failed at", curl, rr.stderr[-300:], file=sys.stderr)
            return 1
        ed = json.load(open(out))
        pv = {p["name"]: p["value"] for p in ed["params"]}
        row = {"curl_input_deg": curl, "fingers": {}}
        for fn in FINGERS:
            mcp = math.degrees(pv[f"{fn}_curl_deg"])
            pip = math.degrees(pv[f"{fn}_beta"])
            dip = math.degrees(pv[f"{fn}_delta"] - pv[f"{fn}_gamma"])
            l_pin = pv[f"{fn}_drv_L"]
            l5 = pv[f"{fn}_drv_L5"]
            row["fingers"][fn] = {
                "MCP_deg": round(mcp, 4),
                "PIP_deg": round(pip, 4),
                "DIP_deg": round(dip, 4),
                "MCP_PIP_DIP_deg": [round(mcp, 4), round(pip, 4), round(dip, 4)],
                "actuator_pin_to_pin_L_mm": round(l_pin, 4),
                "actuator_stroke_from_open_mm": round(l5 - l_pin, 4),
                "actuator_slide_dL_mm": round(pv[f"{fn}_drv_dL"], 4),
            }
        angle_table[f"{int(curl)}_deg"] = row
    audit["joint_angle_and_stroke_table"] = angle_table

    # ------------------------------------------------------------ sample construction
    local_pairs = []
    for fn in FINGERS:
        local_pairs += [
            [f"{fn}_proximal", f"{fn}_middle"],
            [f"{fn}_middle", f"{fn}_distal"],
            [f"{fn}_middle", f"{fn}_pad"],
        ]
    local_pairs += [["thumb_proximal", "thumb_distal"], ["index_pad", "thumb_pad"]]

    base_probe = tmp / "base_probe.json"
    json.dump({"commands": [
        {"command": "inspect.interference", "params": {"budget_s": 180}},
        {"command": "inspect.clearance", "params": {"pairs": local_pairs, "clearance": 1000000, "nearest": 0}},
    ]}, open(base_probe, "w"))

    samples = []

    def add_sample(category, name, params):
        samples.append({"category": category, "name": name, "params": [float(x) for x in params]})

    for c in SWEEP:
        add_sample("simultaneous_sweep", f"all_fingers_{int(c):02d}deg", [c] * 4 + list(THUMB_CLEAR))
    for fn_i, fn in enumerate(FINGERS):
        for c in SWEEP:
            p = [5.0] * 4 + list(THUMB_CLEAR)
            p[fn_i] = c
            add_sample("individual_sweep", f"{fn}_{int(c):02d}deg", p)
    add_sample("midwave_stagger", "midwave_5_35_65_85", MIDWAVE)
    add_sample("pose", "pose1_open", POSE1)
    add_sample("pose", "pose2_precision_pinch", POSE2)
    add_sample("pose", "pose3_humanoid_closed_fist", POSE3)
    add_sample("pose", "pose4_thumbs_up", POSE4)
    add_sample("thumb_opposition_range", "fist_thumb_opp_95_curl20", [85.0] * 4 + [95.0, 20.0])
    add_sample("thumb_opposition_range", "fist_thumb_opp_100_curl20", [85.0] * 4 + [100.0, 20.0])
    add_sample("thumb_opposition_range", "fist_thumb_opp_105_curl20", [85.0] * 4 + [105.0, 20.0])

    def run_sample(idx_sample):
        idx, smp = idx_sample
        out = tmp / f"sample_{idx}.json"
        res, err = run_probe(REVD, smp["params"], base_probe, out)
        rec = {"category": smp["category"], "name": smp["name"],
               "params": dict(zip(PARAM_NAMES, smp["params"]))}
        if res is None:
            rec.update({"run_error": err, "pass": False})
            return rec
        interf, clr = res[0], res[1]
        overlaps = [{"a": x["a"], "b": x["b"], "volume_mm3": round(float(x.get("volume_mm3", 0.0)), 6)}
                    for x in interf.get("interferences", [])]
        near = {}
        contact = {}
        for x in clr.get("near", []):
            key = "|".join(sorted([x["a"], x["b"]]))
            near[key] = round(float(x["distance_mm"]), 5)
            if {x["a"], x["b"]} & {"index_pad", "thumb_pad"} or {x["a"], x["b"]} == {"index_pad", "thumb_pad"}:
                contact[key] = {"from": x.get("from"), "to": x.get("to")}
        rec.update({
            "interference_count": int(interf.get("count", len(overlaps))),
            "checked_bodies": int(interf.get("checked", 0)),
            "overlaps": overlaps,
            "pair_clearances_mm": near,
            "pinch_contact": contact,
            "pass": len(overlaps) == 0,
        })
        return rec

    with ThreadPoolExecutor(max_workers=args.workers) as ex:
        sample_results = list(ex.map(run_sample, enumerate(samples)))
    audit["interference_gate"] = {
        "sample_count": len(sample_results),
        "all_zero_overlap": all(s.get("pass") for s in sample_results),
        "total_overlaps": sum(s.get("interference_count", 0) for s in sample_results if "interference_count" in s),
        "failing_samples": [s["name"] for s in sample_results if not s.get("pass")],
        "samples": sample_results,
    }

    # derived sweep clearance minima
    sweep_min = {
        "PIP_proximal_middle_min_mm": {},
        "DIP_middle_distal_min_mm": {},
        "DIP_middle_pad_min_mm": {},
        "index_thumb_pad_gap_mm": None,
    }
    for fn in FINGERS:
        keys = {
            "PIP_proximal_middle_min_mm": "|".join(sorted([f"{fn}_proximal", f"{fn}_middle"])),
            "DIP_middle_distal_min_mm": "|".join(sorted([f"{fn}_middle", f"{fn}_distal"])),
            "DIP_middle_pad_min_mm": "|".join(sorted([f"{fn}_middle", f"{fn}_pad"])),
        }
        vals = {k: [] for k in keys}
        for s in sample_results:
            if s.get("category") in ("simultaneous_sweep", "individual_sweep") and s.get("pair_clearances_mm"):
                for k, pk in keys.items():
                    if pk in s["pair_clearances_mm"]:
                        vals[k].append(s["pair_clearances_mm"][pk])
        for k in keys:
            sweep_min[k][fn] = round(min(vals[k]), 5) if vals[k] else None
    pose2_s = next(s for s in sample_results if s["name"] == "pose2_precision_pinch")
    pose2_gap = pose2_s.get("pair_clearances_mm", {}).get("index_pad|thumb_pad")
    sweep_min["index_thumb_pad_gap_mm"] = pose2_gap
    audit["sweep_clearance_minima"] = sweep_min

    # ------------------------------------------------------------ pad geometry checks
    pad_checks = {}
    for fn in FINGERS:
        s = SCALE[fn]
        ld = 24.0 * s
        hp = PAD_LEN[fn]
        z_start = ld - 3.1 - hp
        pad_checks[fn] = {
            "pad_length_mm": round(hp, 4),
            "pad_proximal_edge_axial_clear_of_DIP_pin_mm": round(z_start, 4),
            "required_min_clear_mm": 4.5,
            "pocket_perimeter_clearance_mm": 0.10,
            "proud_protrusion_mm": 1.50,
            "proximal_bevel_radius_mm": 1.50,
            "pass": z_start >= 4.5,
        }
    audit["tactile_pad_geometry"] = pad_checks

    # ------------------------------------------------------------ extended relief probes
    relief_probe_pip = tmp / "relief_probe_pip.json"
    relief_probe_dip = tmp / "relief_probe_dip.json"
    json.dump({"commands": [{"command": "inspect.clearance", "params": {
        "pairs": [[f"{fn}_proximal", f"{fn}_middle"] for fn in FINGERS], "clearance": 1000000, "nearest": 0}}]}, open(relief_probe_pip, "w"))
    dip_pairs = []
    for fn in FINGERS:
        dip_pairs += [[f"{fn}_middle", f"{fn}_distal"], [f"{fn}_middle", f"{fn}_pad"]]
    json.dump({"commands": [{"command": "inspect.clearance", "params": {
        "pairs": dip_pairs, "clearance": 1000000, "nearest": 0}}]}, open(relief_probe_dip, "w"))

    def relief_run(job):
        fn, kind, curl = job
        params = [5.0] * 4 + list(THUMB_CLEAR)
        params[FINGERS.index(fn)] = curl
        probe = relief_probe_pip if kind == "PIP100" else relief_probe_dip
        out = tmp / f"relief_{fn}_{kind}.json"
        res, err = run_probe(REVD, params, probe, out)
        if res is None:
            return fn, kind, {"run_error": err, "pass": False}
        clr = res[0]
        near = {}
        for x in clr.get("near", []):
            near["|".join(sorted([x["a"], x["b"]]))] = round(float(x["distance_mm"]), 5)
        overlaps = clr.get("overlaps", [])
        return fn, kind, {"curl_deg": curl, "pair_clearances_mm": near,
                          "overlaps": overlaps, "pass": len(overlaps) == 0}

    jobs = [(fn, "PIP100", EXT_PIP100[fn]) for fn in FINGERS] + [(fn, "DIP75", EXT_DIP75[fn]) for fn in FINGERS]
    with ThreadPoolExecutor(max_workers=args.workers) as ex:
        relief_res = list(ex.map(relief_run, jobs))
    relief = {fn: {} for fn in FINGERS}
    for fn, kind, rec in relief_res:
        relief[fn][kind] = rec
    # apply pass thresholds
    for fn in FINGERS:
        pip_rec = relief[fn]["PIP100"]
        pip_key = "|".join(sorted([f"{fn}_proximal", f"{fn}_middle"]))
        pip_d = pip_rec.get("pair_clearances_mm", {}).get(pip_key)
        pip_rec["air_gap_mm"] = round(pip_d, 6) if pip_d is not None else None
        pip_rec["required_min_air_gap_mm"] = 0.5
        pip_rec["pass"] = bool(pip_rec.get("pass") and pip_d is not None and pip_d >= 0.5 - 1e-6)
        dip_rec = relief[fn]["DIP75"]
        dkey = "|".join(sorted([f"{fn}_middle", f"{fn}_distal"]))
        pkey = "|".join(sorted([f"{fn}_middle", f"{fn}_pad"]))
        dd = dip_rec.get("pair_clearances_mm", {}).get(dkey)
        dp = dip_rec.get("pair_clearances_mm", {}).get(pkey)
        dip_rec["middle_distal_clearance_mm"] = dd
        dip_rec["middle_pad_clearance_mm"] = dp
        dip_rec["pass"] = bool(dip_rec.get("pass") and dd is not None and dd >= 0.0)
    audit["extended_joint_relief"] = {
        "note": "Local mating-pair clearance only, isolating the PIP 100 deg and DIP 75 deg relief claims beyond the 85 deg pose sweep.",
        "per_finger": relief,
        "all_pass": all(relief[fn][k]["pass"] for fn in FINGERS for k in ("PIP100", "DIP75")),
    }

    # ------------------------------------------------------------ actuator stack gates
    act = {}
    for fn in FINGERS:
        s = AB.stack(fn)
        f = AB.FING[fn]
        exposed_5 = s["rod_top"] - AB.YOKE_BASE_BELOW_HORN + 0  # placeholder overwritten below
        jam_bot_5 = s["jam_bot"]
        exposed_5 = jam_bot_5 - (s["s_barrel"] + AB.COLLAR_H)
        exposed_min = 1e9
        bore_clr_min = 1e9
        margin_top = 1e9
        margin_bot = 1e9
        key_top = 1e9
        key_bot = 1e9
        for i in range(0, int((85 - 5) * 10) + 1):
            c = 5.0 + i / 10.0
            L = math.dist(AB.horn(fn, c), f["rear"])
            dL = L - s["L5"]
            nut_top = s["nut_top5"] + dL
            nut_bot = nut_top - 5.0
            exposed = (s["jam_bot"] + dL) - (s["s_barrel"] + AB.COLLAR_H)
            exposed_min = min(exposed_min, exposed)
            bore_end = s["rod_top"] + dL - AB.BORE_WALL
            bore_clr_min = min(bore_clr_min, bore_end - s["screw_top"])
            margin_top = min(margin_top, s["slot_top"] - nut_top)
            margin_bot = min(margin_bot, nut_bot - s["slot_bot"])
            cap_r = AB.SLOT_W / 2.0
            cap_trim = cap_r - math.sqrt(cap_r ** 2 - (AB.KEY_W / 2.0) ** 2)
            key_top = min(key_top, s["slot_top"] - cap_trim - (nut_top - 0.5))
            key_bot = min(key_bot, (nut_top - 4.5) - (s["slot_bot"] + cap_trim))
        L85 = s["Lmin"]
        act[fn] = {
            "max_curl_deg": 85,
            "L_5deg_mm": round(s["L5"], 6),
            "L_85deg_mm": round(L85, 6),
            "stroke_mm": round(s["stroke"], 6),
            "s_motor_top_mm": s["s_motor"],
            "s_barrel_top_mm": s["s_barrel"],
            "slot_span_mm": [round(s["slot_bot"], 4), round(s["slot_top"], 4)],
            "slot_length_mm": round(s["slot_len"], 4),
            "screw_span_mm": [s["s_motor"], round(s["screw_top"], 4)],
            "pushrod_top_mm": round(s["rod_top"], 4),
            "bore_wall_mm": AB.BORE_WALL,
            "exposed_rod_at_5deg_mm": round(exposed_5, 4),
            "exposed_rod_min_over_rom_mm": round(exposed_min, 4),
            "exposed_rod_at_85deg_mm": round(exposed_5 - s["stroke"], 4),
            "exposed_rod_required_min_mm": 1.5,
            "exposed_rod_pass": exposed_min >= 1.5,
            "screw_tip_to_closed_bore_end_min_over_rom_mm": round(bore_clr_min, 4),
            "screw_tip_to_bore_required_min_mm": 1.0,
            "screw_tip_to_bore_pass": bore_clr_min >= 1.0,
            "nut_slot_margin_top_min_mm": round(margin_top, 4),
            "nut_slot_margin_bottom_min_mm": round(margin_bot, 4),
            "nut_slot_margin_required_min_mm": 1.0,
            "nut_and_key_slot_pass": bool(margin_top >= 1.0 and margin_bot >= 1.0 and key_top >= 1.0 and key_bot >= 1.0),
            "key_corner_clearance_top_min_mm": round(key_top, 4),
            "key_corner_clearance_bottom_min_mm": round(key_bot, 4),
        }
    audit["actuator_85deg_stroke_gates"] = {
        "per_finger": act,
        "all_pass": all(v["exposed_rod_pass"] and v["screw_tip_to_bore_pass"] and v["nut_and_key_slot_pass"] for v in act.values()),
    }

    # ------------------------------------------------------------ special clearance probes
    wrap_pairs = []
    thumb_bodies = ["thumb_proximal", "thumb_distal", "thumb_pad", "thumb_link1"]
    finger_bodies = []
    for fn in FINGERS:
        finger_bodies += [f"{fn}_{tag}" for tag in ("proximal", "middle", "distal", "pad", "link1", "link2", "pins")]
    wrap_pairs = [[t, f] for t in thumb_bodies for f in finger_bodies]
    wrap_probe = tmp / "wrap_probe.json"
    json.dump({"commands": [
        {"command": "inspect.clearance", "params": {"pairs": wrap_pairs, "clearance": 1000000, "nearest": 0}},
        {"command": "inspect.measure", "params": {"bodies": [
            "thumb_pad", "thumb_distal", "index_middle", "middle_middle", "index_distal", "middle_distal"
        ]}},
    ]}, open(wrap_probe, "w"))

    def special_probe(pose_name, params):
        out = tmp / f"special_{pose_name}.json"
        res, err = run_probe(REVD, params, wrap_probe, out)
        if res is None:
            return {"run_error": err}
        clr, meas = res[0], res[1]
        by_pair = {}
        for x in clr.get("near", []):
            by_pair["|".join(sorted([x["a"], x["b"]]))] = round(float(x["distance_mm"]), 4)
        min_rec = None
        for x in clr.get("near", []):
            d = float(x["distance_mm"])
            if min_rec is None or d < min_rec[0]:
                min_rec = (d, x["a"], x["b"])
        bbox = {b["name"]: b["bbox"] for b in meas.get("bodies", [])}

        def pair_min(tags):
            vals = []
            for k, v in by_pair.items():
                a, b = k.split("|")
                if (a in tags or b in tags):
                    vals.append((v, a, b))
            return sorted(vals)[0] if vals else None

        return {
            "min_clearance_mm": round(min_rec[0], 4) if min_rec else None,
            "min_clearance_pair": [min_rec[1], min_rec[2]] if min_rec else None,
            "min_to_index_middle_mm": pair_min({"index_middle"}),
            "min_to_middle_middle_mm": pair_min({"middle_middle"}),
            "min_to_fingertips_mm": pair_min({"index_distal", "index_pad", "middle_distal", "middle_pad"}),
            "min_to_index_bodies_mm": pair_min({f"index_{t}" for t in ("proximal", "middle", "distal", "pad", "link1", "link2", "pins")}),
            "min_to_middle_bodies_mm": pair_min({f"middle_{t}" for t in ("proximal", "middle", "distal", "pad", "link1", "link2", "pins")}),
            "bbox": bbox,
            "pair_clearances_mm": by_pair,
        }

    wrap3 = special_probe("pose3", POSE3)
    wrap4 = special_probe("pose4", POSE4)
    pinch_sp = special_probe("pose2", POSE2)
    audit["special_clearances"] = {
        "pose2_precision_pinch": {
            "index_pad_to_thumb_pad_gap_mm": pose2_gap,
            "index_pad_to_thumb_pad_target_mm": 4.0,
            "pad_normal_alignment_deg": round(pad_normal_alignment(), 3),
            "gap_pass": bool(pose2_gap is not None and abs(pose2_gap - 4.0) <= 0.05),
            "contact": pose2_s.get("pinch_contact"),
        },
        "pose3_humanoid_fist_thumb_wrap": {
            **wrap3,
            "overall_clearance_required_min_mm": 1.0,
            "clearance_pass": bool(wrap3.get("min_clearance_mm") is not None and wrap3["min_clearance_mm"] >= 1.0),
            "thumb_pad_outside_y_min_mm": wrap3.get("bbox", {}).get("thumb_pad", {}).get("min", [None, None, None])[1],
            "index_middle_y_max_mm": wrap3.get("bbox", {}).get("index_middle", {}).get("max", [None, None, None])[1],
            "middle_middle_y_max_mm": wrap3.get("bbox", {}).get("middle_middle", {}).get("max", [None, None, None])[1],
            "thumb_dorsal_outside_pass": bool(
                wrap3.get("bbox", {}).get("thumb_pad", {}).get("min", [0, 0, 0])[1]
                > wrap3.get("bbox", {}).get("index_middle", {}).get("max", [0, 0, 0])[1]
                and wrap3.get("bbox", {}).get("thumb_pad", {}).get("min", [0, 0, 0])[1]
                > wrap3.get("bbox", {}).get("middle_middle", {}).get("max", [0, 0, 0])[1]
            ),
        },
        "pose4_thumbs_up_clear": {
            **wrap4,
            "min_clearance_required_mm": 1.0,
            "clearance_pass": bool(wrap4.get("min_clearance_mm") is not None and wrap4["min_clearance_mm"] >= 1.0),
        },
    }

    # ------------------------------------------------------------ locked Rev C integrity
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
    hashes = {}
    for rel in locked_rel:
        p = ROOT / rel
        hashes[rel] = sha256(p) if p.exists() else None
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

    # ------------------------------------------------------------ gates
    gates = {
        "no_feature_errors": len(errs) == 0,
        "all_bodies_closed": audit["master"]["all_bodies_closed"],
        "body_count_65": hd["body_count"] == 65,
        "palm_frame_static_unchanged": bool(revc_vol is not None and abs(palm_ev["volume_mm3"] - revc_vol) < 1e-4 and palm_ev["faces"] == 230),
        "all_interference_samples_zero_overlap": audit["interference_gate"]["all_zero_overlap"],
        "all_samples_checked_65_bodies": all(s.get("checked_bodies") == 65 for s in sample_results),
        "pose2_pad_gap_4mm": audit["special_clearances"]["pose2_precision_pinch"]["gap_pass"],
        "pose3_thumb_wrap_clear_ge_1mm": audit["special_clearances"]["pose3_humanoid_fist_thumb_wrap"]["clearance_pass"],
        "pose3_thumb_dorsal_outside": audit["special_clearances"]["pose3_humanoid_fist_thumb_wrap"]["thumb_dorsal_outside_pass"],
        "pose4_thumb_clear_ge_1mm": audit["special_clearances"]["pose4_thumbs_up_clear"]["clearance_pass"],
        "tactile_pad_geometry": all(v["pass"] for v in pad_checks.values()),
        "extended_pip100_dip75_relief": audit["extended_joint_relief"]["all_pass"],
        "actuator_85deg_gates": audit["actuator_85deg_stroke_gates"]["all_pass"],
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
