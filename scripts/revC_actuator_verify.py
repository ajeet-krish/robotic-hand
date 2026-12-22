#!/usr/bin/env python3
"""Verification and audit generator for the Rev C exposed slotted lead-screw
micro-actuators in dexterous_hand_revC.sc.

Produces:
  audit/revC_actuator_rig_spec.json      animation rig metadata + kinematics
  audit/revC_sweep_verification.json     sweep, clearance, watertight and mass audit

Checks:
  - zero timeline errors and closed watertight BRep for every body
  - palm_frame volume invariant across every sample
  - every locked non-actuator body identical to the Rev C palm-only stage
  - 0 pairwise overlaps over the required sweep, keyframe and mid-wave poses
  - max-curl exposed steel rod >= 1.5 mm on all four fingers
  - nut fully inside the milled slot over the full 5 deg to max-curl stroke
  - lead screw telescopes inside the hollow pushrod with radial clearance
  - updated component and total masses at Pose 1 and Pose 2
"""

import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import revC_actuator_build as AB  # noqa: E402

ROOT = HERE.parent
REVC = ROOT / "dexterous_hand_revC.sc"
MASTER_B = ROOT / "dexterous_hand_master.sc"
PALM_CMDS = ROOT / "revC" / "revC_palm_commands.json"
CLI = "solidcraft-cli"

PARAM_NAMES = [
    "index_curl_deg",
    "middle_curl_deg",
    "ring_curl_deg",
    "pinky_curl_deg",
    "thumb_opp_deg",
    "thumb_curl_deg",
]

FINGER_ORDER = ["index", "middle", "ring", "pinky"]
THUMB_CLEAR = (80.0, -10.0)


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_cli(args, timeout=900):
    return subprocess.run([CLI] + args, capture_output=True, text=True, timeout=timeout)


def eval_design(path, params=None, out_path=None):
    args = ["eval", "--in", str(path), "--quiet"]
    if params:
        for k, v in zip(PARAM_NAMES, params):
            args += ["--param", f"{k}={v!r} deg"]
    if out_path is None:
        fd, out_path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
    args += ["--json-out", str(out_path)]
    r = run_cli(args)
    if r.returncode != 0:
        raise RuntimeError(f"eval failed: {r.stderr[-1000:]}")
    return json.load(open(out_path))


def eval_params(path, params=None):
    fd, out_path = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    args = ["eval", "--in", str(path), "--quiet"]
    if params:
        for k, v in zip(PARAM_NAMES, params):
            args += ["--param", f"{k}={v!r} deg"]
    args += ["--json-out", out_path]
    r = run_cli(args)
    if r.returncode != 0:
        raise RuntimeError(f"eval failed: {r.stderr[-1000:]}")
    return json.load(open(out_path))


# ---------------------------------------------------------------- poses
def build_poses():
    poses = []
    for deg in (5, 20, 40, 60, 70, 75):
        poses.append(
            {
                "category": "angle_sweep",
                "name": f"sweep_{deg:02d}deg",
                "params": [
                    float(min(deg, 75 if f != "pinky" else 70))
                    for f in FINGER_ORDER
                ]
                + list(THUMB_CLEAR),
            }
        )
    poses += [
        {
            "category": "pose",
            "name": "pose1_open",
            "params": [5.0, 5.0, 5.0, 5.0, 80.0, 5.0],
        },
        {
            "category": "pose",
            "name": "pose2_pinch",
            "params": [72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485],
        },
        {
            "category": "pose",
            "name": "pose3_grasp",
            "params": [60.0, 60.0, 60.0, 60.0, 45.0, -10.0],
        },
        {
            "category": "pose",
            "name": "pose4_thumbs_up",
            "params": [60.0, 60.0, 60.0, 60.0, 80.0, 5.0],
        },
        {
            "category": "midwave",
            "name": "mid_wave_5_35_65_70",
            "params": [5.0, 35.0, 65.0, 70.0, 72.0, 2.0],
        },
    ]
    for deg in (10, 15, 25, 30, 35, 45, 50, 55, 65):
        poses.append(
            {
                "category": "full_rom_sweep",
                "name": f"sweep_{deg:02d}deg",
                "params": [
                    float(min(deg, 75 if f != "pinky" else 70))
                    for f in FINGER_ORDER
                ]
                + list(THUMB_CLEAR),
            }
        )
    return poses


def critical_pairs():
    pairs = []
    for fn in FINGER_ORDER:
        k = AB.FING[fn]["k"]
        B = lambda tag: f"actuator_{k}_{tag}"
        for a, b in (
            ("collar", "jam_nut"),
            ("collar", "slider_rod"),
            ("screw", "nut"),
            ("screw", "slider_rod"),
            ("housing", "nut"),
            ("housing", "slider_rod"),
            ("jam_nut", "clevis"),
            ("slider_rod", "jam_nut"),
        ):
            pairs.append([B(a), B(b)])
        pairs.append([f"{fn}_proximal", B("clevis")])
        pairs.append([f"{fn}_link1", B("clevis")])
        for part in (
            "housing",
            "collar",
            "screw",
            "nut",
            "slider_rod",
            "jam_nut",
            "clevis",
        ):
            pairs.append(["palm_frame", B(part)])
    return pairs


def probe_pose(design, pose, pairs, tmpdir):
    probe = {
        "commands": [
            {"command": "inspect.interference", "params": {"budget_s": 120}},
            {
                "command": "inspect.clearance",
                "params": {
                    "pairs": pairs,
                    "clearance": 1000000,
                    "nearest": 0,
                },
            },
            {"command": "inspect.measure", "params": {"bodies": ["palm_frame"]}},
        ]
    }
    p = Path(tmpdir) / f"probe_{pose['name']}.json"
    o = Path(tmpdir) / f"out_{pose['name']}.json"
    p.write_text(json.dumps(probe))
    args = ["run", "--in", str(design), str(p)]
    for k, v in zip(PARAM_NAMES, pose["params"]):
        args += ["--param", f"{k}={v!r} deg"]
    args += ["--json-out", str(o), "--results", "--quiet"]
    r = run_cli(args)
    if r.returncode != 0:
        return None, r.stderr[-800:]
    return json.load(open(o)), ""


def main():
    audit = {}
    print("[verify] evaluating master")
    ev = eval_design(REVC)
    params_txt = {p["name"]: p for p in ev["params"]}
    bodies = {b["name"]: b for b in ev["bodies"]}
    timeline = ev["timeline"]
    feature_errors = [t for t in timeline if t.get("error")]
    body_count = ev["body_count"]

    actuator_bodies = sorted(
        n for n in bodies if n.startswith("actuator_") and n not in ("actuator_pins",)
    )
    new_bodies = sorted(
        n
        for n in bodies
        if any(
            n.startswith(f"actuator_{k}_") for k in (1, 2, 3, 4)
        )
    )
    locked_bodies = sorted(set(bodies) - set(new_bodies))

    # ---------------------------------------------------------- stack data
    stack_rows = {}
    for fn in FINGER_ORDER:
        s = AB.stack(fn)
        q = AB.DESIGN[fn]
        L5, Lmin = s["L5"], s["Lmin"]
        slot_len = s["slot_len"]
        stack_rows[fn] = {
            "actuator_index": s["k"],
            "max_curl_deg": AB.FING[fn]["cmax"],
            "L_5deg_mm": round(L5, 6),
            "L_max_curl_mm": round(Lmin, 6),
            "stroke_mm": round(s["stroke"], 6),
            "s_motor_top_mm": round(s["s_motor"], 6),
            "s_barrel_top_mm": round(s["s_barrel"], 6),
            "gland_collar_span_mm": [round(s["s_barrel"], 6), round(s["s_barrel"] + AB.COLLAR_H, 6)],
            "slot_span_mm": [round(s["slot_bot"], 6), round(s["slot_top"], 6)],
            "slot_length_mm": round(slot_len, 6),
            "slot_margin_top_at_5deg_mm": round(q["m_top"], 6),
            "slot_margin_bottom_at_max_curl_mm": round(q["m_bot"], 6),
            "nut_span_at_5deg_mm": [round(s["nut_bot5"], 6), round(s["nut_top5"], 6)],
            "nut_span_at_max_curl_mm": [
                round(s["nut_top5"] - s["stroke"] - 5.0, 6),
                round(s["nut_top5"] - s["stroke"], 6),
            ],
            "nut_length_mm": 5.0,
            "pushrod_span_mm": [round(s["nut_top5"], 6), round(s["rod_top"], 6)],
            "pushrod_length_mm": round(s["P_len"], 6),
            "jam_nut_span_mm": [round(s["jam_bot"], 6), round(s["jam_bot"] + AB.JAM_T, 6)],
            "clevis_yoke_base_s_mm": round(L5 - AB.YOKE_BASE_BELOW_HORN, 6),
            "screw_span_mm": [round(s["s_motor"], 6), round(s["screw_top"], 6)],
            "screw_top_below_yoke_at_max_curl_mm": round(
                (Lmin - AB.YOKE_BASE_BELOW_HORN) - s["screw_top"], 6
            ),
            "exposed_rod_above_collar_at_max_curl_mm": round(s["exposed_min"], 6),
            "hub_clearance_barrel_id_to_nut_od_mm": round(
                (AB.BARREL_ID - AB.NUT_OD) / 2.0, 6
            ),
            "hole_clearance_nut_bore_to_screw_od_mm": round(
                (AB.NUT_ID - AB.SCREW_OD) / 2.0, 6
            ),
            "rod_bore_radial_clearance_to_screw_mm": round(
                (AB.ROD_ID - AB.SCREW_OD) / 2.0, 6
            ),
            "collar_bore_radial_clearance_to_rod_mm": round(
                (AB.COLLAR_BORE - AB.ROD_OD) / 2.0, 6
            ),
            "key_width_mm": AB.KEY_W,
            "slot_width_mm": AB.SLOT_W,
            "key_to_slot_side_clearance_mm": round((AB.SLOT_W - AB.KEY_W) / 2.0, 6),
            "key_proud_of_barrel_od_mm": 0.2,
        }

    # analytic full-stroke checks
    for fn in FINGER_ORDER:
        s = AB.stack(fn)
        cmax = AB.FING[fn]["cmax"]
        margin_top_min = 1e9
        margin_bot_min = 1e9
        key_top_clear_min = 1e9
        key_bot_clear_min = 1e9
        exposed_min = 1e9
        for i in range(0, int((cmax - 5.0) * 10) + 1):
            c = 5.0 + i / 10.0
            L = math.dist(AB.horn(fn, c), AB.FING[fn]["rear"])
            dL = L - s["L5"]
            nut_top = s["nut_top5"] + dL
            nut_bot = nut_top - 5.0
            margin_top_min = min(margin_top_min, s["slot_top"] - nut_top)
            margin_bot_min = min(margin_bot_min, nut_bot - s["slot_bot"])
            # key: 4.0 long centred, 2.9 wide vs capsule caps radius 1.6
            key_top = nut_top - 0.5
            key_bot = nut_top - 4.5
            cap_r = AB.SLOT_W / 2.0
            cap_trim = cap_r - math.sqrt(cap_r**2 - (AB.KEY_W / 2.0) ** 2)
            key_top_clear_min = min(key_top_clear_min, s["slot_top"] - cap_trim - key_top)
            key_bot_clear_min = min(key_bot_clear_min, key_bot - (s["slot_bot"] + cap_trim))
            exposed = (L - 8.0) - (s["s_barrel"] + AB.COLLAR_H)
            exposed_min = min(exposed_min, exposed)
        stack_rows[fn]["stroke_check"] = {
            "slot_margin_top_min_over_rom_mm": round(margin_top_min, 6),
            "slot_margin_bottom_min_over_rom_mm": round(margin_bot_min, 6),
            "key_corner_clearance_top_min_over_rom_mm": round(key_top_clear_min, 6),
            "key_corner_clearance_bottom_min_over_rom_mm": round(key_bot_clear_min, 6),
            "exposed_rod_above_collar_min_over_rom_mm": round(exposed_min, 6),
            "nut_fully_inside_slot_all_rom": bool(
                margin_top_min >= 1.0 and margin_bot_min >= 1.0
            ),
            "exposed_rod_gate_1p5mm": bool(exposed_min >= 1.5),
        }

    # ---------------------------------------------------------- locked baseline
    print("[verify] building palm-only baseline for locked-body comparison")
    with tempfile.TemporaryDirectory() as td:
        stage = Path(td) / "palm_stage.sc"
        r = run_cli(
            [
                "run",
                "--in",
                str(MASTER_B),
                str(PALM_CMDS),
                "--save",
                str(stage),
                "--quiet",
            ]
        )
        if r.returncode != 0:
            raise RuntimeError(f"palm baseline failed: {r.stderr[-800:]}")
        base = eval_design(stage)
    base_bodies = {b["name"]: b for b in base["bodies"]}
    locked_compare = {}
    locked_ok = True
    for n in locked_bodies:
        b = bodies[n]
        bb = base_bodies.get(n)
        if bb is None:
            locked_compare[n] = {"present_in_baseline": False, "pass": False}
            locked_ok = False
            continue
        dv = float(b["volume_mm3"]) - float(bb["volume_mm3"])
        same_faces = int(b["faces"]) == int(bb["faces"])
        same_mass = abs(float(b["mass_g"]) - float(bb["mass_g"])) < 1e-6
        ok = abs(dv) < 1e-6 and same_faces and same_mass and b["closed"] and bb["closed"]
        locked_ok = locked_ok and ok
        locked_compare[n] = {
            "volume_mm3": round(float(b["volume_mm3"]), 6),
            "volume_delta_vs_palm_baseline_mm3": round(dv, 9),
            "faces": int(b["faces"]),
            "faces_match": same_faces,
            "mass_g": round(float(b["mass_g"]), 6),
            "closed": bool(b["closed"]),
            "pass": bool(ok),
        }

    # ---------------------------------------------------------- BRep checks
    new_brep_ok = all(
        bodies[n]["closed"] and int(bodies[n]["kernel"]["shells"]) == 1
        for n in new_bodies
    )
    all_closed = all(b["closed"] for b in ev["bodies"])
    multi_shell = {
        n: int(b["kernel"]["shells"])
        for n, b in bodies.items()
        if int(b["kernel"]["shells"]) != 1
    }
    brep = {
        "body_count": body_count,
        "all_bodies_closed": bool(all_closed),
        "single_shell_body_count": sum(
            1 for b in ev["bodies"] if int(b["kernel"]["shells"]) == 1
        ),
        "multi_shell_body_groups": multi_shell,
        "multi_shell_note": (
            "The six multi-shell bodies are the unchanged locked pin groups "
            "(index/middle/ring/pinky pins, actuator_pins, thumb_pins), each "
            "a closed BRep of separate dowel pins as in the original Rev C master."
        ),
        "new_actuator_bodies_all_closed_single_shell": bool(new_brep_ok),
        "new_actuator_body_faces": {
            n: int(bodies[n]["faces"]) for n in new_bodies
        },
        "timeline_feature_errors": len(feature_errors),
        "timeline_error_detail": feature_errors,
        "timeline_feature_count": len(timeline),
    }

    # ---------------------------------------------------------- sweep
    pairs = critical_pairs()
    poses = build_poses()
    samples = []
    palm_vols = []
    palm_faces = set()
    palm_shells = set()
    all_overlap = True
    all_runs = True
    min_by_pair = {}
    per_finger_max = {fn: {} for fn in FINGER_ORDER}

    with tempfile.TemporaryDirectory() as td:
        for pose in poses:
            res, err = probe_pose(REVC, pose, pairs, td)
            rec = {
                "category": pose["category"],
                "name": pose["name"],
                "params": {
                    k: round(float(v), 7) for k, v in zip(PARAM_NAMES, pose["params"])
                },
            }
            if res is None:
                rec.update({"run_error": err, "overlap_pass": False})
                samples.append(rec)
                all_overlap = False
                all_runs = False
                print(f"[FAIL] {pose['name']}: {err[:160]}")
                continue
            interf, clr, meas = res[0], res[1], res[2]
            overlaps = [
                {
                    "a": x["a"],
                    "b": x["b"],
                    "volume_mm3": round(float(x.get("volume_mm3", 0.0)), 6),
                }
                for x in interf.get("interferences", [])
            ]
            meas_b = meas["bodies"][0]
            pv = round(float(meas_b["volume_mm3"]), 6)
            palm_vols.append(pv)
            palm_faces.add(int(meas_b["faces"]))
            palm_shells.add(int(meas_b["kernel"]["shells"]))
            dist = {(row["a"], row["b"]): float(row["distance_mm"]) for row in clr.get("near", [])}
            crit = {}
            for fn in FINGER_ORDER:
                k = AB.FING[fn]["k"]
                B = lambda tag: f"actuator_{k}_{tag}"
                keymap = {
                    "exposed_rod_collar_to_jam_nut": (B("collar"), B("jam_nut")),
                    "collar_to_pushrod": (B("collar"), B("slider_rod")),
                    "nut_to_screw": (B("screw"), B("nut")),
                    "pushrod_to_screw": (B("screw"), B("slider_rod")),
                    "nut_to_housing": (B("housing"), B("nut")),
                    "jam_nut_to_clevis": (B("jam_nut"), B("clevis")),
                    "rod_to_jam_nut": (B("slider_rod"), B("jam_nut")),
                    "clevis_to_proximal": (f"{fn}_proximal", B("clevis")),
                    "clevis_to_link1": (f"{fn}_link1", B("clevis")),
                    "palm_to_housing": ("palm_frame", B("housing")),
                }
                fdict = {}
                for label, (a, b) in keymap.items():
                    v = dist.get((a, b))
                    if v is None:
                        v = dist.get((b, a))
                    if v is not None:
                        fdict[label] = round(v, 5)
                # minimum palm clearance over all seven actuator bodies
                palm_vals = []
                for part in (
                    "housing",
                    "collar",
                    "screw",
                    "nut",
                    "slider_rod",
                    "jam_nut",
                    "clevis",
                ):
                    v = dist.get(("palm_frame", B(part)))
                    if v is not None:
                        palm_vals.append(v)
                if palm_vals:
                    fdict["palm_to_actuator_min"] = round(min(palm_vals), 5)
                crit[fn] = fdict
                for label, v in fdict.items():
                    pk = (fn, label)
                    min_by_pair[pk] = min(min_by_pair.get(pk, 1e9), v)
                # max-curl capture
                curl = pose["params"][FINGER_ORDER.index(fn)]
                if abs(curl - AB.FING[fn]["cmax"]) < 1e-6:
                    for label in (
                        "exposed_rod_collar_to_jam_nut",
                        "pushrod_to_screw",
                        "nut_to_screw",
                        "nut_to_housing",
                        "collar_to_pushrod",
                    ):
                        if label in fdict:
                            cur = per_finger_max[fn].get(label)
                            if cur is None or fdict[label] < cur["distance_mm"]:
                                per_finger_max[fn][label] = {
                                    "distance_mm": fdict[label],
                                    "pose": pose["name"],
                                    "params": rec["params"],
                                }
            rec.update(
                {
                    "interference_count": int(interf.get("count", len(overlaps))),
                    "overlaps": overlaps,
                    "overlap_pass": len(overlaps) == 0,
                    "palm_volume_mm3": pv,
                    "palm_faces": int(meas_b["faces"]),
                    "palm_shells": int(meas_b["kernel"]["shells"]),
                    "palm_closed": bool(meas_b["closed"]),
                    "clearances_mm": crit,
                }
            )
            if not rec["overlap_pass"]:
                all_overlap = False
            samples.append(rec)
            print(
                f"[{'OK' if rec['overlap_pass'] else 'FAIL'}] {pose['name']}: "
                f"overlaps={rec['interference_count']} palmV={pv:.4f}"
            )

    palm_delta = (max(palm_vols) - min(palm_vols)) if palm_vols else None

    # gate checks
    exposed_rows = {}
    for fn in FINGER_ORDER:
        row = per_finger_max[fn]
        ex = row.get("exposed_rod_collar_to_jam_nut")
        exposed_rows[fn] = ex
    exposed_gate = all(
        exposed_rows[fn] is not None and exposed_rows[fn]["distance_mm"] >= 1.5
        for fn in FINGER_ORDER
    )
    stacked_ok = all(
        stack_rows[fn]["stroke_check"]["nut_fully_inside_slot_all_rom"]
        and stack_rows[fn]["stroke_check"]["exposed_rod_gate_1p5mm"]
        for fn in FINGER_ORDER
    )
    telescoping_gate = all(
        per_finger_max[fn].get("pushrod_to_screw", {}).get("distance_mm", 0.0) >= 0.09
        for fn in FINGER_ORDER
    )
    slot_wall_gate = all(
        min_by_pair.get((fn, "nut_to_housing"), 0.0) >= 0.14 for fn in FINGER_ORDER
    )
    palm_housing_gate = all(
        min_by_pair.get((fn, "palm_to_housing"), 0.0) >= 0.1 for fn in FINGER_ORDER
    )
    clevis_clear_gate = all(
        min(
            min_by_pair.get((fn, "clevis_to_proximal"), 0.0),
            min_by_pair.get((fn, "clevis_to_link1"), 0.0),
        )
        >= 0.15
        for fn in FINGER_ORDER
    )

    sweep_summary = {
        "sample_count": len(samples),
        "categories": sorted({s["category"] for s in samples}),
        "all_runs_ok": all_runs,
        "all_samples_zero_overlap": bool(all_overlap),
        "max_overlap_count": max(
            (s.get("interference_count") or 0) for s in samples
        ),
        "palm_volume_delta_across_samples_mm3": round(palm_delta, 9)
        if palm_delta is not None
        else None,
        "palm_faces_set": sorted(palm_faces),
        "palm_shells_set": sorted(palm_shells),
        "palm_invariant": bool(
            palm_delta is not None
            and palm_delta < 1e-6
            and palm_faces == {230}
            and palm_shells == {1}
        ),
        "max_curl_exposed_rod_mm": {
            fn: (exposed_rows[fn]["distance_mm"] if exposed_rows[fn] else None)
            for fn in FINGER_ORDER
        },
        "max_curl_exposed_rod_pose": {
            fn: (exposed_rows[fn]["pose"] if exposed_rows[fn] else None)
            for fn in FINGER_ORDER
        },
        "max_curl_telescope_clearance_mm": {
            fn: per_finger_max[fn].get("pushrod_to_screw")
            for fn in FINGER_ORDER
        },
        "minimum_clearances_over_all_samples_mm": {
            f"{fn}:{label}": round(v, 5)
            for (fn, label), v in sorted(min_by_pair.items())
            if label
            in (
                "exposed_rod_collar_to_jam_nut",
                "collar_to_pushrod",
                "nut_to_screw",
                "pushrod_to_screw",
                "nut_to_housing",
                "jam_nut_to_clevis",
                "rod_to_jam_nut",
                "clevis_to_proximal",
                "clevis_to_link1",
                "palm_to_housing",
                "palm_to_actuator_min",
            )
        },
    }

    # ---------------------------------------------------------- mass audit
    print("[verify] mass audit Pose 1 / Pose 2")
    p1 = [5.0, 5.0, 5.0, 5.0, 80.0, 5.0]
    p2 = [72.0, 20.0, 30.0, 40.0, 65.0, 0.4259935485]
    ev1 = eval_design(REVC, p1)
    ev2 = eval_design(REVC, p2)

    def mass_block(evd):
        rows = {}
        for b in evd["bodies"]:
            rows[b["name"]] = {
                "material": b["material"],
                "density_g_cm3": round(float(b["density_g_cm3"]), 4),
                "volume_mm3": round(float(b["volume_mm3"]), 4),
                "mass_g": round(float(b["mass_g"]), 5),
            }
        return {
            "body_count": evd["body_count"],
            "total_volume_mm3": round(float(evd["total"]["volume_mm3"]), 4),
            "total_mass_g": round(float(evd["total"]["mass_g"]), 5),
            "components": rows,
        }

    m1 = mass_block(ev1)
    m2 = mass_block(ev2)
    act_groups = {}
    for fn in FINGER_ORDER:
        k = AB.FING[fn]["k"]
        stat = [f"actuator_{k}_housing", f"actuator_{k}_collar", f"actuator_{k}_screw"]
        slide = [
            f"actuator_{k}_nut",
            f"actuator_{k}_slider_rod",
            f"actuator_{k}_jam_nut",
            f"actuator_{k}_clevis",
        ]
        act_groups[fn] = {
            "actuator_index": k,
            "stator_bodies": stat,
            "translator_bodies": slide,
            "stator_mass_g": round(sum(m1["components"][n]["mass_g"] for n in stat), 5),
            "translator_mass_g": round(
                sum(m1["components"][n]["mass_g"] for n in slide), 5
            ),
            "assembly_mass_g": round(
                sum(m1["components"][n]["mass_g"] for n in stat + slide), 5
            ),
        }
    old_mass = {  # locked Rev C 45-body total from audit/revC_sweep_verification.json
        "note": (
            "Original Rev C master (plain barrel + rod actuators) total mass was "
            "496.53401 g at Pose 1; the redesigned master mass is logged below. "
            "Pose 1 and Pose 2 totals differ slightly because the locked finger "
            "bodies keep their pre-existing pose-dependent link/pin clearance cuts "
            "(for example index_prox_link1_clear and index_prox_pins_clear), not "
            "because of the new actuator bodies."
        ),
    }
    mass_audit = {
        "pose1_open": m1,
        "pose2_pinch": m2,
        "pose_mass_delta_g": round(m2["total_mass_g"] - m1["total_mass_g"], 9),
        "actuator_groups": act_groups,
        "baseline_note": old_mass["note"],
    }

    # ---------------------------------------------------------- rig spec
    def uvec(fn, curl):
        f = AB.FING[fn]
        h = AB.horn(fn, curl)
        L = math.dist(h, f["rear"])
        return [round((a - b) / L, 8) for a, b in zip(h, f["rear"])], L

    rig = {
        "schema": "revC_actuator_rig_spec/v1",
        "project": "Humanoid Dexterous Hand",
        "revision": "Rev C exposed slotted lead-screw micro-actuators",
        "master_file": "dexterous_hand_revC.sc",
        "master_sha256": sha256(REVC),
        "units": {"length": "mm", "angle": "deg", "mass": "g"},
        "lead_screw": {
            "type": "stationary internal threaded lead screw",
            "lead_mm_per_rev": AB.SCREW_PITCH,
            "pitch_mm": AB.SCREW_PITCH,
            "thread_form": "annular trapezoidal grooves revolved about the actuator axis",
            "groove_depth_radial_mm": AB.SCREW_GROOVE_DEPTH_R,
            "major_diameter_mm": AB.SCREW_OD,
            "root_diameter_mm": round(AB.SCREW_OD - 2.0 * AB.SCREW_GROOVE_DEPTH_R, 4),
            "screw_rotation_formula_deg": (
                "theta_screw_deg = 360 * (L(curl) - L(5 deg)) / 1.0"
            ),
            "screw_rotation_sign": (
                "negative during curl closure: dL = L(curl) - L(5 deg) < 0; "
                "spin the screw body about its local +Z (u_act) axis by theta_screw_deg"
            ),
        },
        "canonical_frame": {
            "origin": "P_rear, the fixed lower palm anchor pin centre",
            "z_axis": "u_act(curl) = (P_horn - P_rear) / ||P_horn - P_rear||",
            "y_axis": "palmar perpendicular w = normalize(Y_world - (Y_world.u_act) u_act)",
            "x_axis": "w x u_act (right handed, near world +X)",
            "canonical_reference": "built at curl = 5 deg; z is the s coordinate along u_act",
        },
        "rig_transform": {
            "stator": (
                "world = R_y(ay) * R_x(ax) * p_canonical + P_rear ; "
                "ax = -asin(uy), ay = atan2(ux, uz)"
            ),
            "translator": (
                "world = R_y(ay) * R_x(ax) * p_canonical + P_rear + u_act * dL ; "
                "dL = L(curl) - L(5 deg)"
            ),
            "slider_linear_axis": "u_act (pin-to-pin axis)",
            "all_coaxial": True,
        },
        "diagnostic_parameters": {
            "per_finger": [
                f"{fn}_drv_dx",
                f"{fn}_drv_dy",
                f"{fn}_drv_dz",
                f"{fn}_drv_L",
                f"{fn}_drv_ux",
                f"{fn}_drv_uy",
                f"{fn}_drv_uz",
                f"{fn}_drv_L5",
                f"{fn}_drv_dL",
                f"{fn}_drv_ax",
                f"{fn}_drv_ay",
            ]
            for fn in FINGER_ORDER
        },
        "fingers": {},
        "rig_moving_bodies": [],
        "rig_stator_bodies": [],
    }
    for fn in FINGER_ORDER:
        f = AB.FING[fn]
        k = f["k"]
        s = stack_rows[fn]
        u5, L5 = uvec(fn, 5.0)
        umax, Lmax = uvec(fn, f["cmax"])
        names = {
            "stator": {
                "housing": f"actuator_{k}_housing",
                "collar": f"actuator_{k}_collar",
                "screw": f"actuator_{k}_screw",
            },
            "translator": {
                "nut": f"actuator_{k}_nut",
                "slider_rod": f"actuator_{k}_slider_rod",
                "jam_nut": f"actuator_{k}_jam_nut",
                "clevis": f"actuator_{k}_clevis",
            },
        }
        materials = {
            names["stator"]["housing"]: "Anodized 7075 Dark Gray",
            names["stator"]["collar"]: "C36000 Brass",
            names["stator"]["screw"]: "17-4PH Steel",
            names["translator"]["nut"]: "C36000 Brass",
            names["translator"]["slider_rod"]: "17-4PH Steel",
            names["translator"]["jam_nut"]: "17-4PH Steel",
            names["translator"]["clevis"]: "C36000 Brass",
        }
        rig["rig_stator_bodies"] += list(names["stator"].values())
        rig["rig_moving_bodies"] += list(names["translator"].values())
        rig["fingers"][fn] = {
            "actuator_index": k,
            "body_names": names,
            "materials": materials,
            "pins": {
                "P_rear_mm": list(f["rear"]),
                "P_horn_at_5deg_mm": [round(x, 5) for x in AB.horn(fn, 5.0)],
                "P_horn_at_max_curl_mm": [
                    round(x, 5) for x in AB.horn(fn, f["cmax"])
                ],
                "pivot_pin_body": "actuator_pins",
                "horn_pin_body": f"{fn}_pins",
            },
            "kinematics": {
                "max_curl_deg": f["cmax"],
                "L_5deg_mm": round(L5, 6),
                "L_max_curl_mm": round(Lmax, 6),
                "linear_stroke_mm": round(L5 - Lmax, 6),
                "u_act_at_5deg": u5,
                "u_act_at_max_curl": umax,
                "L_expression": (
                    f"L({fn}) = distance(P_rear, P_horn({fn}_curl_deg))"
                ),
                "dL_expression": "dL = L(curl) - L(5 deg)",
            },
            "lead_screw_rig": {
                "lead_mm_per_rev": AB.SCREW_PITCH,
                "rotation_formula_deg": "theta_screw_deg = 360 * (L(curl) - L(5 deg)) / 1.0",
                "rotation_deg_at_max_curl": round(
                    -360.0 * (L5 - Lmax) / AB.SCREW_PITCH, 6
                ),
                "revolutions_at_max_curl": round((L5 - Lmax) / AB.SCREW_PITCH, 6),
                "slider_travel_mm_at_max_curl": round(-(L5 - Lmax), 6),
                "note": (
                    "The screw body is part of the stator group; in Blender spin "
                    "actuator_{k}_screw about its local Z axis (u_act through P_rear) "
                    "by theta_screw_deg. The nut translates by dL = L(curl) - L(5 deg)."
                ).replace("{k}", str(k)),
            },
            "stations_s_mm": s,
        }

    rig["checks"] = {
        "exposed_rod_gate_1p5mm": exposed_gate,
        "nut_fully_inside_slot_all_rom": stacked_ok,
        "telescoping_screw_in_pushrod_gate": telescoping_gate,
        "slot_wall_clearance_gate": slot_wall_gate,
        "palm_housing_clearance_gate": palm_housing_gate,
        "clevis_to_finger_clearance_gate": clevis_clear_gate,
        "sweep_zero_overlap": bool(all_overlap),
        "palm_invariant": bool(
            palm_delta is not None and palm_delta < 1e-6 and palm_faces == {230}
        ),
        "locked_bodies_unchanged": bool(locked_ok),
        "timeline_errors_zero": len(feature_errors) == 0,
        "new_actuator_bodies_closed_single_shell": bool(new_brep_ok),
    }

    gates = {
        "watertight_topology_pass": bool(
            all_closed
            and new_brep_ok
            and len(feature_errors) == 0
        ),
        "palm_frame_invariance_pass": bool(
            palm_delta is not None and palm_delta < 1e-6
        ),
        "zero_overlap_full_rom_pass": bool(all_overlap),
        "exposed_rod_1p5mm_pass": bool(exposed_gate),
        "nut_in_slot_all_rom_pass": bool(stacked_ok),
        "telescoping_clearance_pass": bool(telescoping_gate),
        "slot_wall_clearance_pass": bool(slot_wall_gate),
        "palm_housing_clearance_pass": bool(palm_housing_gate),
        "clevis_finger_clearance_pass": bool(clevis_clear_gate),
        "locked_interfaces_unchanged_pass": bool(locked_ok),
        "pass": bool(
            all_closed
            and new_brep_ok
            and len(feature_errors) == 0
            and palm_delta is not None
            and palm_delta < 1e-6
            and all_overlap
            and exposed_gate
            and stacked_ok
            and telescoping_gate
            and slot_wall_gate
            and palm_housing_gate
            and clevis_clear_gate
            and locked_ok
        ),
    }

    audit = {
        "project": "Humanoid Dexterous Hand",
        "revision": "Rev C exposed slotted lead-screw micro-actuator redesign",
        "date": "2026-12-21",
        "units": {
            "length": "mm",
            "angle": "deg",
            "volume": "mm3",
            "mass": "g",
        },
        "master": {
            "file": "dexterous_hand_revC.sc",
            "sha256": sha256(REVC),
            "saved_pose": "Pose 1 Open (5,5,5,5, thumb_opp 80, thumb_curl 5)",
            "body_count": body_count,
            "default_pose_params": {
                "index_curl_deg": "5 deg",
                "middle_curl_deg": "5 deg",
                "ring_curl_deg": "5 deg",
                "pinky_curl_deg": "5 deg",
                "thumb_opp_deg": "80 deg",
                "thumb_curl_deg": "5 deg",
            },
            "base_feature_errors": feature_errors,
        },
        "actuator_redesign": {
            "architecture": (
                "stationary aiming sub-group (housing + slotted barrel, brass gland "
                "collar, steel lead screw) pivoting on the lower palm anchor pin, "
                "plus a translating sub-group (brass traveling nut + palmar key, "
                "hollow steel pushrod, steel hex jam nut, brass clevis yoke) "
                "sliding coaxially along u_act with the moving horn pin"
            ),
            "new_body_count": len(new_bodies),
            "new_bodies": new_bodies,
            "lead_screw_pitch_mm": AB.SCREW_PITCH,
            "lead_screw_od_mm": AB.SCREW_OD,
            "groove_depth_mm": AB.SCREW_GROOVE_DEPTH_R,
            "groove_count_per_screw": {
                fn: int(
                    math.floor(
                        AB.stack(fn)["screw_top"]
                        - AB.stack(fn)["s_motor"]
                        - 2.0
                    )
                    + 1
                )
                for fn in FINGER_ORDER
            },
            "stack_by_finger": stack_rows,
            "rig_spec_file": "audit/revC_actuator_rig_spec.json",
        },
        "brep_checks": brep,
        "locked_interfaces_compare": {
            "locked_body_count": len(locked_bodies),
            "all_unchanged_vs_revC_palm_baseline": bool(locked_ok),
            "locked_body_names": locked_bodies,
            "detail": locked_compare,
        },
        "palm_frame_static": {
            "volume_mm3": round(
                float(bodies["palm_frame"]["volume_mm3"]), 6
            ),
            "mass_g": round(float(bodies["palm_frame"]["mass_g"]), 4),
            "faces": int(bodies["palm_frame"]["faces"]),
            "shells": int(bodies["palm_frame"]["kernel"]["shells"]),
            "closed": bool(bodies["palm_frame"]["closed"]),
            "volume_across_samples_min_mm3": round(min(palm_vols), 6),
            "volume_across_samples_max_mm3": round(max(palm_vols), 6),
            "volume_delta_across_samples_mm3": round(palm_delta, 9)
            if palm_delta is not None
            else None,
            "faces_set_across_samples": sorted(palm_faces),
            "shells_set_across_samples": sorted(palm_shells),
            "invariant_pass": bool(
                palm_delta is not None and palm_delta < 1e-6
            ),
        },
        "max_curl_checks": {
            "exposed_rod_above_collar_mm": {
                fn: (exposed_rows[fn]["distance_mm"] if exposed_rows[fn] else None)
                for fn in FINGER_ORDER
            },
            "exposed_rod_pose": {
                fn: (exposed_rows[fn]["pose"] if exposed_rows[fn] else None)
                for fn in FINGER_ORDER
            },
            "exposed_rod_gate_mm": 1.5,
            "telescope_screw_to_pushrod_mm": {
                fn: per_finger_max[fn].get("pushrod_to_screw")
                for fn in FINGER_ORDER
            },
            "telescope_nut_to_screw_mm": {
                fn: per_finger_max[fn].get("nut_to_screw")
                for fn in FINGER_ORDER
            },
            "nut_to_slot_wall_mm": {
                fn: per_finger_max[fn].get("nut_to_housing")
                for fn in FINGER_ORDER
            },
            "pass": bool(exposed_gate and telescoping_gate),
        },
        "samples": samples,
        "sweep_summary": sweep_summary,
        "mass_audit": mass_audit,
        "gates": gates,
        "all_gates_pass": bool(gates["pass"]),
    }

    rig["all_checks_pass"] = bool(
        all(rig["checks"].values())
    )
    out_rig = ROOT / "audit" / "revC_actuator_rig_spec.json"
    out_audit = ROOT / "audit" / "revC_sweep_verification.json"
    out_rig.write_text(json.dumps(rig, indent=1) + "\n")
    out_audit.write_text(json.dumps(audit, indent=1) + "\n")
    print(f"wrote {out_rig}")
    print(f"wrote {out_audit}")
    print("gates:", json.dumps(gates, indent=1))
    print("rig checks:", json.dumps(rig["checks"], indent=1))
    if not (audit["all_gates_pass"] and rig["all_checks_pass"]):
        sys.exit(1)


if __name__ == "__main__":
    main()
