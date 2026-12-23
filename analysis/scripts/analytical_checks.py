#!/usr/bin/env python3
"""Independent analytical cross-checks for the Rev D CrucibleFEA study.

Sections:
  1. Ideal-pin 9x9 planar 4-bar FBD for Bracket Precision Pinch (40 N),
     Overhead Bar Hang (350 N / 600 N), Conveyor Backwards Snag (50 N), and
     Closed-Fist Rack Bump (100 N), with explicit tension/compression signs.
  2. Euler buckling, Ø3.00 pin double shear, and Ø3.10 H7 bore bearing parity
     between tied-FEA reactions and conservative ideal-pin FBD forces.
  3. Global cantilever and Ø10 pronation journal bending checks.
  4. Uniform per-finger actuator demand basis (N/finger).
"""

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"

FINGERS = ["index", "middle", "ring", "pinky"]
FINGER_ACT = {"index": 1, "middle": 2, "ring": 3, "pinky": 4}
BAR_WEIGHTS = {"index": 0.30, "middle": 0.35, "ring": 0.25, "pinky": 0.10}


def J(name):
    with open(RES / name) as f:
        return json.load(f)


def find_joint(case_json, pair):
    pair = set(pair)
    best = None
    for j in case_json["pin_joint_reactions"]:
        cs = {c["component"] for c in j["contacts"]}
        if cs == pair:
            return j
        if pair.issubset(cs):
            if best is None or len(cs) < len(
                {c["component"] for c in best["contacts"]}
            ):
                best = j
    return best


def contact_force_on(j, component):
    for c in j["contacts"]:
        if c["component"] == component:
            return np.array(c["force_N"], float)
    return None


def pin_yz(case_json, pair, label):
    j = find_joint(case_json, pair)
    if j is None:
        raise RuntimeError(f"Pin {pair} not found in {label}")
    return np.array(j["center_mm"][1:], float)


def solve_finger_4bar_fbd(case_json, geom_json, finger, loads, label):
    """Solve 9x9 planar YZ rigid-body equilibrium for one finger 4-bar.

    loads: list of (body_name, force_3d, point_3d_mm). Positive unknowns:
    T1, T2 (link1/link2) and Fact (actuator) are COMPRESSION; negative is
    TENSION. This matches the physical member convention verified against the
    prompt signs (snag/pinch actuator tension; rack bump actuator compression).
    """
    k = FINGER_ACT[finger]
    MCP = pin_yz(case_json, ["palm_frame", f"{finger}_proximal"], label)
    PIP = pin_yz(case_json, [f"{finger}_proximal", f"{finger}_middle"], label)
    DIP = pin_yz(case_json, [f"{finger}_middle", f"{finger}_distal"], label)
    p_link1_ground = pin_yz(case_json, ["palm_frame", f"{finger}_link1"], label)
    p_link1_mid = pin_yz(case_json, [f"{finger}_link1", f"{finger}_middle"], label)
    p_link2_prox = pin_yz(case_json, [f"{finger}_proximal", f"{finger}_link2"], label)
    p_link2_dist = pin_yz(case_json, [f"{finger}_link2", f"{finger}_distal"], label)
    p_horn = pin_yz(case_json, [f"{finger}_proximal", f"actuator_{k}_clevis"], label)
    act_pin = next(
        s for s in geom_json["solids"] if s["component"] == f"actuator_pins_{k}"
    )
    p_anchor = np.array(act_pin["center"][1:], float)

    u1 = (p_link1_mid - p_link1_ground) / np.linalg.norm(p_link1_mid - p_link1_ground)
    u2 = (p_link2_dist - p_link2_prox) / np.linalg.norm(p_link2_dist - p_link2_prox)
    uact = (p_horn - p_anchor) / np.linalg.norm(p_horn - p_anchor)

    # Unknowns: MCPy, MCPz, PIPy, PIPz, DIPy, DIPz, T1, T2, Fact
    A = np.zeros((9, 9))
    b = np.zeros(9)

    def mrel(pt, ref):
        return pt - ref

    # 1. Proximal equilibrium
    A[0, 0] = 1
    A[0, 2] = 1
    A[0, 8] = uact[0]
    A[0, 7] = -u2[0]
    A[1, 1] = 1
    A[1, 3] = 1
    A[1, 8] = uact[1]
    A[1, 7] = -u2[1]
    r = mrel(PIP, MCP)
    A[2, 2] += -r[1]
    A[2, 3] += r[0]
    r = mrel(p_horn, MCP)
    A[2, 8] += r[0] * uact[1] - r[1] * uact[0]
    r = mrel(p_link2_prox, MCP)
    A[2, 7] += -(r[0] * u2[1] - r[1] * u2[0])

    # 2. Middle equilibrium
    A[3, 2] = -1
    A[3, 4] = -1
    A[3, 6] = u1[0]
    A[4, 3] = -1
    A[4, 5] = -1
    A[4, 6] = u1[1]
    r = mrel(DIP, PIP)
    A[5, 4] = r[1]
    A[5, 5] = -r[0]
    r = mrel(p_link1_mid, PIP)
    A[5, 6] += r[0] * u1[1] - r[1] * u1[0]

    # 3. Distal equilibrium
    A[6, 4] = 1
    A[6, 7] = u2[0]
    A[7, 5] = 1
    A[7, 7] = u2[1]
    r = mrel(p_link2_dist, DIP)
    A[8, 7] = r[0] * u2[1] - r[1] * u2[0]

    load_points = []
    for body, F3, pt3 in loads:
        F = np.array(F3, float)
        Fyz = F[1:]
        P = np.array(pt3, float)[1:]
        load_points.append(
            {"body": body, "force_N": F.tolist(), "point_mm": list(map(float, pt3))}
        )
        if body == f"{finger}_proximal":
            b[0] -= Fyz[0]
            b[1] -= Fyz[1]
            rp = mrel(P, MCP)
            b[2] -= rp[0] * Fyz[1] - rp[1] * Fyz[0]
        elif body == f"{finger}_middle":
            b[3] -= Fyz[0]
            b[4] -= Fyz[1]
            rp = mrel(P, PIP)
            b[5] -= rp[0] * Fyz[1] - rp[1] * Fyz[0]
        elif body == f"{finger}_distal":
            b[6] -= Fyz[0]
            b[7] -= Fyz[1]
            rp = mrel(P, DIP)
            b[8] -= rp[0] * Fyz[1] - rp[1] * Fyz[0]
        else:
            raise RuntimeError(f"unsupported load body {body}")

    sol = np.linalg.solve(A, b)
    R_mcp = sol[0:2]
    R_pip = sol[2:4]
    R_dip = sol[4:6]
    T1, T2, F_act = sol[6:]
    resid = float(np.max(np.abs(A @ sol - b)))

    def mode(v):
        if v > 1e-6:
            return "compression"
        if v < -1e-6:
            return "tension"
        return "zero"

    fea = {}
    joint_specs = {
        "MCP": ["palm_frame", f"{finger}_proximal"],
        "PIP": [f"{finger}_proximal", f"{finger}_middle"],
        "DIP": [f"{finger}_middle", f"{finger}_distal"],
        "Actuator_Horn": [f"{finger}_proximal", f"actuator_{k}_clevis"],
    }
    for key, pair in joint_specs.items():
        j = find_joint(case_json, pair)
        if j is not None:
            fea[key] = {
                "pin": j["pin"],
                "center_mm": [round(float(x), 2) for x in j["center_mm"]],
                "magnitude_N": float(j["peak_reaction_N"]),
                "contacts": [
                    {
                        "component": c["component"],
                        "force_N": c["force_N"],
                        "magnitude_N": c["magnitude_N"],
                        "contact_axial_span_mm": c.get("contact_axial_span_mm", 0.0),
                    }
                    for c in j["contacts"]
                ],
            }

    return {
        "label": label,
        "finger": finger,
        "geometry_mm": {
            "MCP_yz": MCP.tolist(),
            "PIP_yz": PIP.tolist(),
            "DIP_yz": DIP.tolist(),
            "link1_ground_yz": p_link1_ground.tolist(),
            "link1_middle_yz": p_link1_mid.tolist(),
            "link2_proximal_yz": p_link2_prox.tolist(),
            "link2_distal_yz": p_link2_dist.tolist(),
            "actuator_horn_yz": p_horn.tolist(),
            "actuator_anchor_yz": p_anchor.tolist(),
            "link1_length_mm": float(np.linalg.norm(p_link1_mid - p_link1_ground)),
            "link2_length_mm": float(np.linalg.norm(p_link2_dist - p_link2_prox)),
        },
        "loads": load_points,
        "analytical": {
            "MCP_reaction_N": float(np.linalg.norm(R_mcp)),
            "PIP_reaction_N": float(np.linalg.norm(R_pip)),
            "DIP_reaction_N": float(np.linalg.norm(R_dip)),
            "actuator_force_N": abs(float(F_act)),
            "actuator_signed_N": float(F_act),
            "actuator_mode": mode(F_act),
            "link1_force_N": abs(float(T1)),
            "link1_signed_N": float(T1),
            "link1_mode": mode(T1),
            "link2_force_N": abs(float(T2)),
            "link2_signed_N": float(T2),
            "link2_mode": mode(T2),
            "linear_residual": resid,
        },
        "fea": fea,
        "comparison": {
            "MCP_pct_diff": 100.0
            * (float(np.linalg.norm(R_mcp)) - fea["MCP"]["magnitude_N"])
            / max(fea["MCP"]["magnitude_N"], 1e-12)
            if "MCP" in fea
            else None,
            "PIP_pct_diff": 100.0
            * (float(np.linalg.norm(R_pip)) - fea["PIP"]["magnitude_N"])
            / max(fea["PIP"]["magnitude_N"], 1e-12)
            if "PIP" in fea
            else None,
            "DIP_pct_diff": 100.0
            * (float(np.linalg.norm(R_dip)) - fea["DIP"]["magnitude_N"])
            / max(fea["DIP"]["magnitude_N"], 1e-12)
            if "DIP" in fea
            else None,
            "Actuator_pct_diff": 100.0
            * (abs(float(F_act)) - fea["Actuator_Horn"]["magnitude_N"])
            / max(fea["Actuator_Horn"]["magnitude_N"], 1e-12)
            if "Actuator_Horn" in fea
            else None,
        },
    }


def link_axial_forces(case_json):
    """Estimate link axial force (positive = compression) from tied-FEA pin reactions."""
    pins = case_json["pin_joint_reactions"]
    links = sorted(
        {
            c["component"]
            for j in pins
            for c in j["contacts"]
            if "_link" in c["component"]
        }
    )
    out = {}
    for link in links:
        attached = [
            j for j in pins if any(c["component"] == link for c in j["contacts"])
        ]
        if len(attached) < 2:
            continue
        p0 = np.array(attached[0]["center_mm"], float)
        p1 = np.array(attached[1]["center_mm"], float)
        axis = p1 - p0
        L = float(np.linalg.norm(axis))
        comps = []
        for j in attached[:2]:
            f = contact_force_on(j, link)
            if f is None:
                continue
            ctr = np.array(j["center_mm"], float)
            direction = (p1 - p0) if np.linalg.norm(ctr - p0) < 1e-6 else (p0 - p1)
            direction = direction / np.linalg.norm(direction)
            fc = float(np.dot(f, direction))
            comps.append(
                {
                    "pin": j["pin"],
                    "signed_compression_N": fc,
                    "force_on_link_N": f.tolist(),
                }
            )
        if len(comps) < 2:
            continue
        avg_comp = 0.5 * (
            comps[0]["signed_compression_N"] + comps[1]["signed_compression_N"]
        )
        out[link] = {
            "length_mm": L,
            "ends": comps,
            "signed_compression_N": avg_comp,
            "compression_N": max(0.0, avg_comp),
            "abs_axial_N": abs(avg_comp),
        }
    return out


def actuator_horn_reactions(case_json):
    """Per-finger tied-FEA horn-pin reaction magnitude and sign mode.

    FEA sign calibration: horn contact force on actuator clevis dotted with the
    actuator axis is positive for compression and negative for tension.
    """
    out = {}
    for finger in FINGERS:
        k = FINGER_ACT[finger]
        j = find_joint(case_json, [f"{finger}_proximal", f"actuator_{k}_clevis"])
        if j is None:
            continue
        f = contact_force_on(j, f"actuator_{k}_clevis")
        # actuator axis from housing to clevis
        h = next(
            c for c in case_json["component_stress"] if c == f"actuator_{k}_housing"
        )
        # use pin centers: anchor pin to horn pin if available in geometry later
        out[finger] = {
            "pin": j["pin"],
            "magnitude_N": float(j["peak_reaction_N"]),
            "force_on_clevis_N": f.tolist(),
        }
    return out


def joint_shear_bearing(case_json, fbd_res, finger):
    d_pin = 3.0
    A_pin = math.pi * (d_pin / 2.0) ** 2
    specs = {
        "MCP": ["palm_frame", f"{finger}_proximal"],
        "PIP": [f"{finger}_proximal", f"{finger}_middle"],
        "DIP": [f"{finger}_middle", f"{finger}_distal"],
        "Actuator_Horn": [
            f"{finger}_proximal",
            f"actuator_{FINGER_ACT[finger]}_clevis",
        ],
    }
    fbd_map = {
        "MCP": "MCP_reaction_N",
        "PIP": "PIP_reaction_N",
        "DIP": "DIP_reaction_N",
        "Actuator_Horn": "actuator_force_N",
    }
    out = {}
    for label, pair in specs.items():
        j = find_joint(case_json, pair)
        if j is None:
            continue
        F_fea = float(j["peak_reaction_N"])
        al_contacts = [c for c in j["contacts"] if "_pins_" not in c["component"]]
        spans = [
            c["contact_axial_span_mm"]
            for c in al_contacts
            if c.get("contact_axial_span_mm", 0) > 0
        ]
        t_eff = min(spans) if spans else 0.0
        entry = {
            "pin": j["pin"],
            "fea_reaction_N": F_fea,
            "fea_double_shear_tau_MPa": F_fea / (2.0 * A_pin),
            "contact_span_mm": t_eff,
            "fea_bore_bearing_MPa": F_fea / (d_pin * t_eff) if t_eff > 0 else None,
        }
        if fbd_res is not None:
            F_fbd = float(fbd_res["analytical"][fbd_map[label]])
            entry["fbd_reaction_N"] = F_fbd
            entry["fbd_double_shear_tau_MPa"] = F_fbd / (2.0 * A_pin)
            entry["fbd_bore_bearing_MPa"] = (
                F_fbd / (d_pin * t_eff) if t_eff > 0 else None
            )
        out[label] = entry
    return out


def main():
    geom = {
        p: J(f"geometry_{p}.json")
        for p in ("pose1_open", "pose2_pinch", "pose3_fist", "pose4_thumbs_up")
    }
    pads = J("pad_info.json")

    # Result files (peak/representative variants).
    pinch40 = J("bracket_precision_pinch_40N_medium.json")
    pinch20 = J("bracket_precision_pinch_20N_medium.json")
    bar350 = J("overhead_bar_hang_350N_weighted_medium.json")
    bar350u = J("overhead_bar_hang_350N_uniform_medium.json")
    catch600 = J("dynamic_bar_catch_600N_weighted_medium.json")
    catch600u = J("dynamic_bar_catch_600N_uniform_medium.json")
    wall = J("flat_palm_wall_brace_250N_medium.json")
    crate = J("sideways_crate_push_150N_medium.json")
    twist4 = J("valve_wrench_twist_4Nm_medium.json")
    twist5 = J("valve_wrench_twist_5Nm_medium.json")
    clamp = J("power_tool_pipe_clamp_120N_medium.json")
    thumb = J("thumb_clip_press_overload_60N_medium.json")
    snag50 = J("conveyor_backwards_snag_50N_medium.json")
    snag25 = J("conveyor_backwards_snag_25N_medium.json")
    rack = J("closed_fist_rack_bump_100N_medium.json")
    pinky_pos = J("pinky_ulnar_bin_catch_40N_posX_medium.json")
    pinky_neg = J("pinky_ulnar_bin_catch_40N_negX_medium.json")

    # ---------------- 1. Ideal-pin 9x9 FBD ----------------
    fbd = {}

    # Pinch 40 N / 20 N (index distal, pose 2)
    p2 = pads["pose2_pinch"]
    n_idx2 = np.array(p2["index_pad"]["normal"], float)
    for name, case, Fn in (("pinch_40N", pinch40, 40.0), ("pinch_20N", pinch20, 20.0)):
        F = -Fn * n_idx2
        fbd[name] = solve_finger_4bar_fbd(
            case,
            geom["pose2_pinch"],
            "index",
            [("index_distal", F, p2["index_pad"]["inner_center_mm"])],
            f"Bracket Precision Pinch ({Fn:.0f} N)",
        )

    # Bar hang 350 N / 600 N weighted and uniform (pose 3, per finger)
    p3 = pads["pose3_fist"]
    bar_fbd = {}
    for label, case, total, weights in (
        ("bar_hang_350N_weighted", bar350, 350.0, BAR_WEIGHTS),
        ("bar_hang_350N_uniform", bar350u, 350.0, {f: 0.25 for f in FINGERS}),
        ("bar_catch_600N_weighted", catch600, 600.0, BAR_WEIGHTS),
        ("bar_catch_600N_uniform", catch600u, 600.0, {f: 0.25 for f in FINGERS}),
    ):
        per_finger = {}
        for finger in FINGERS:
            F = np.array([0.0, 0.0, -total * weights[finger]])
            mid_pt = next(
                s["center"]
                for s in geom["pose3_fist"]["solids"]
                if s["component"] == f"{finger}_middle"
            )
            dist_pt = p3[f"{finger}_pad"]["inner_center_mm"]
            loads = [
                (f"{finger}_middle", 0.5 * F, mid_pt),
                (f"{finger}_distal", 0.5 * F, dist_pt),
            ]
            per_finger[finger] = solve_finger_4bar_fbd(
                case, geom["pose3_fist"], finger, loads, f"{label} {finger}"
            )
        bar_fbd[label] = per_finger
    fbd["bar_hang"] = bar_fbd

    # Snag 50 N / 25 N (index distal, pose 1)
    p1 = pads["pose1_open"]
    for name, case, Fn in (("snag_50N", snag50, 50.0), ("snag_25N", snag25, 25.0)):
        fbd[name] = solve_finger_4bar_fbd(
            case,
            geom["pose1_open"],
            "index",
            [
                (
                    "index_distal",
                    np.array([0.0, -Fn, 0.0]),
                    p1["index_pad"]["inner_center_mm"],
                )
            ],
            f"Conveyor Backwards Snag ({Fn:.0f} N)",
        )

    # Rack bump 100 N (25 N per finger, pose 3)
    dir_rack = np.array([0.0, 0.6, -0.8])
    dir_rack = dir_rack / np.linalg.norm(dir_rack)
    rack_fbd = {}
    for finger in FINGERS:
        mid = next(
            s
            for s in geom["pose3_fist"]["solids"]
            if s["component"] == f"{finger}_middle"
        )
        pt = [mid["center"][0], mid["bbox_max"][1] - 1.0, mid["center"][2]]
        rack_fbd[finger] = solve_finger_4bar_fbd(
            rack,
            geom["pose3_fist"],
            finger,
            [(f"{finger}_middle", 25.0 * dir_rack, pt)],
            f"Closed-Fist Rack Bump (100 N, {finger})",
        )
    fbd["rack_bump_100N"] = rack_fbd

    # Wall brace 250 N per-finger proximal base (25 N -Y each)
    wall_fbd = {}
    for finger in FINGERS:
        prox = next(
            s
            for s in geom["pose1_open"]["solids"]
            if s["component"] == f"{finger}_proximal"
        )
        wall_fbd[finger] = solve_finger_4bar_fbd(
            wall,
            geom["pose1_open"],
            finger,
            [(f"{finger}_proximal", np.array([0.0, -25.0, 0.0]), prox["center"])],
            f"Flat-Palm Wall Brace (250 N, {finger})",
        )
    fbd["wall_brace_250N"] = wall_fbd

    # ---------------- 2. Buckling, shear, bearing parity ----------------
    E_al = 71.7e9
    E_steel = 197.0e9
    link_w = 6.9e-3
    link_t = 2.2e-3
    I_link = link_w * link_t**3 / 12.0
    A_link = link_w * link_t
    rod_od = 4.7e-3
    rod_id = 3.4e-3
    I_rod = math.pi / 64.0 * (rod_od**4 - rod_id**4)
    A_rod = math.pi / 4.0 * (rod_od**2 - rod_id**2)
    # slider rod length from pose3 geometry bbox projected on actuator axis
    g3 = geom["pose3_fist"]["solids"]
    hsg = next(s for s in g3 if s["component"] == "actuator_1_housing")
    clv = next(s for s in g3 if s["component"] == "actuator_1_clevis")
    ax = np.array(clv["center"]) - np.array(hsg["center"])
    ax /= np.linalg.norm(ax)
    rod = next(s for s in g3 if s["component"] == "actuator_1_slider_rod")
    corners = []
    for xi in (rod["bbox_min"][0], rod["bbox_max"][0]):
        for yi in (rod["bbox_min"][1], rod["bbox_max"][1]):
            for zi in (rod["bbox_min"][2], rod["bbox_max"][2]):
                corners.append([xi, yi, zi])
    proj = [float(np.dot(c, ax)) for c in corners]
    L_rod_m = (max(proj) - min(proj)) * 1e-3
    Pcr_rod = math.pi**2 * E_steel * I_rod / L_rod_m**2
    Pcr_link_by_len = {}

    def Pcr_link(L_mm):
        L = L_mm * 1e-3
        return math.pi**2 * E_al * I_link / L**2

    static_cases = {
        "Overhead Bar Hang (350 N)": bar350,
        "Dynamic Bar Catch (600 N)": catch600,
        "Flat-Palm Wall Brace (250 N)": wall,
        "Sideways Crate Push (150 N)": crate,
        "Valve Wrench Twist (4.0 N*m)": twist4,
        "Valve Wrench Twist (5.0 N*m)": twist5,
        "Power-Tool Pipe Clamp (120 N)": clamp,
        "Bracket Precision Pinch (40 N)": pinch40,
        "Bracket Precision Pinch (20 N)": pinch20,
        "Thumb Clip-Press Overload (60 N)": thumb,
        "Conveyor Backwards Snag (50 N)": snag50,
        "Conveyor Backwards Snag (25 N)": snag25,
        "Closed-Fist Rack Bump (100 N)": rack,
        "Pinky Ulnar Bin Catch (40 N, +X)": pinky_pos,
        "Pinky Ulnar Bin Catch (40 N, -X)": pinky_neg,
    }
    buckling_rows = []
    for cname, cj in static_cases.items():
        links = link_axial_forces(cj)
        for lname, ld in links.items():
            Pcr = Pcr_link(ld["length_mm"])
            comp = ld["compression_N"]
            row = {
                "scenario": cname,
                "link": lname,
                "length_mm": round(ld["length_mm"], 3),
                "tied_fea_compression_N": round(ld["signed_compression_N"], 2),
                "P_cr_N": round(Pcr, 1),
                "tied_fea_buckling_fos": round(Pcr / comp, 2) if comp > 1e-6 else None,
            }
            buckling_rows.append(row)
    # ideal-pin FBD buckling for link1/link2
    fbd_buckling = []
    fbd_cases = [
        ("Bracket Precision Pinch (40 N)", fbd["pinch_40N"]),
        ("Conveyor Backwards Snag (50 N)", fbd["snag_50N"]),
    ]
    for cname, r in fbd_cases:
        for lname in ("link1", "link2"):
            L = r["geometry_mm"][f"{lname}_length_mm"]
            Pcr = Pcr_link(L)
            signed = r["analytical"][f"{lname}_signed_N"]
            comp = max(0.0, signed)
            fbd_buckling.append(
                {
                    "scenario": cname,
                    "link": f"index_{lname}",
                    "length_mm": round(L, 3),
                    "ideal_pin_signed_compression_N": round(signed, 2),
                    "ideal_pin_mode": r["analytical"][f"{lname}_mode"],
                    "P_cr_N": round(Pcr, 1),
                    "ideal_pin_buckling_fos": round(Pcr / comp, 2)
                    if comp > 1e-6
                    else None,
                }
            )
    for cname, per in (
        ("Overhead Bar Hang (350 N)", bar_fbd["bar_hang_350N_weighted"]),
        ("Dynamic Bar Catch (600 N)", bar_fbd["bar_catch_600N_weighted"]),
        ("Closed-Fist Rack Bump (100 N)", rack_fbd),
    ):
        for finger, r in per.items():
            for lname in ("link1", "link2"):
                L = r["geometry_mm"][f"{lname}_length_mm"]
                Pcr = Pcr_link(L)
                signed = r["analytical"][f"{lname}_signed_N"]
                comp = max(0.0, signed)
                fbd_buckling.append(
                    {
                        "scenario": f"{cname} ({finger})",
                        "link": f"{finger}_{lname}",
                        "length_mm": round(L, 3),
                        "ideal_pin_signed_compression_N": round(signed, 2),
                        "ideal_pin_mode": r["analytical"][f"{lname}_mode"],
                        "P_cr_N": round(Pcr, 1),
                        "ideal_pin_buckling_fos": round(Pcr / comp, 2)
                        if comp > 1e-6
                        else None,
                    }
                )
    # pushrod buckling tied-FEA vs ideal-pin
    pushrod_rows = []
    pushrod_section = {
        "OD_mm": rod_od * 1000.0,
        "ID_mm": rod_id * 1000.0,
        "length_mm": round(L_rod_m * 1000.0, 3),
        "I_m4": I_rod,
        "A_m2": A_rod,
        "E_Pa": E_steel,
        "P_cr_N": round(Pcr_rod, 1),
    }
    # tied-FEA pushrod force from horn reaction per finger
    for cname, cj in (
        ("Dynamic Bar Catch (600 N)", catch600),
        ("Conveyor Backwards Snag (50 N)", snag50),
        ("Closed-Fist Rack Bump (100 N)", rack),
    ):
        horns = actuator_horn_reactions(cj)
        vals = [v["magnitude_N"] for v in horns.values()]
        Fmax = max(vals) if vals else 0.0
        pushrod_rows.append(
            {
                "scenario": cname,
                "source": "tied-FEA horn reaction (governing finger)",
                "force_N": round(Fmax, 2),
                "P_cr_N": round(Pcr_rod, 1),
                "buckling_fos": round(Pcr_rod / Fmax, 2) if Fmax > 1e-6 else None,
            }
        )
    # ideal-pin pushrod forces from FBD
    for cname, per in (
        ("Dynamic Bar Catch (600 N)", bar_fbd["bar_catch_600N_weighted"]),
        ("Closed-Fist Rack Bump (100 N)", rack_fbd),
    ):
        worst = None
        for finger, r in per.items():
            signed = r["analytical"]["actuator_signed_N"]
            comp = max(0.0, signed)
            if comp > 0 and (worst is None or comp > worst[1]):
                worst = (finger, comp)
        if worst is None:
            pushrod_rows.append(
                {
                    "scenario": cname,
                    "source": "ideal-pin 9x9 FBD",
                    "force_N": 0.0,
                    "mode": "tension/zero",
                    "P_cr_N": round(Pcr_rod, 1),
                    "buckling_fos": None,
                }
            )
        else:
            pushrod_rows.append(
                {
                    "scenario": cname,
                    "source": f"ideal-pin 9x9 FBD ({worst[0]} finger)",
                    "force_N": round(worst[1], 2),
                    "mode": "compression",
                    "P_cr_N": round(Pcr_rod, 1),
                    "buckling_fos": round(Pcr_rod / worst[1], 2),
                }
            )
    pushrod_rows.append(
        {
            "scenario": "Conveyor Backwards Snag (50 N)",
            "source": "ideal-pin 9x9 FBD (index)",
            "force_N": round(fbd["snag_50N"]["analytical"]["actuator_force_N"], 2),
            "mode": fbd["snag_50N"]["analytical"]["actuator_mode"],
            "P_cr_N": round(Pcr_rod, 1),
            "buckling_fos": None
            if fbd["snag_50N"]["analytical"]["actuator_mode"] == "tension"
            else round(Pcr_rod / fbd["snag_50N"]["analytical"]["actuator_force_N"], 2),
        }
    )
    pushrod_rows.append(
        {
            "scenario": "Slotted Actuator Drive Submodel compression (250 N)",
            "source": "submodel applied load",
            "force_N": 250.0,
            "mode": "compression",
            "P_cr_N": round(Pcr_rod, 1),
            "buckling_fos": round(Pcr_rod / 250.0, 2),
        }
    )

    # Pin shear and bearing parity tables
    shear_bearing = {}
    shear_cases = [
        ("Bracket Precision Pinch (40 N)", pinch40, fbd["pinch_40N"], "index"),
        (
            "Overhead Bar Hang (350 N)",
            bar350,
            bar_fbd["bar_hang_350N_weighted"]["middle"],
            "middle",
        ),
        (
            "Dynamic Bar Catch (600 N)",
            catch600,
            bar_fbd["bar_catch_600N_weighted"]["middle"],
            "middle",
        ),
        ("Conveyor Backwards Snag (50 N)", snag50, fbd["snag_50N"], "index"),
        ("Closed-Fist Rack Bump (100 N)", rack, rack_fbd["index"], "index"),
    ]
    for cname, cj, r, finger in shear_cases:
        shear_bearing[cname] = {
            "finger": finger,
            "joints": joint_shear_bearing(cj, r, finger),
        }

    # ---------------- 3. Cantilever & journal checks ----------------
    d_flange = 63.0e-3
    I_flange = math.pi * d_flange**4 / 64.0
    c_flange = d_flange / 2.0
    # wall brace moment from FEA equilibrium applied moment
    M_wall = float(np.linalg.norm(wall["equilibrium"]["applied_moment_Nm"]))
    sigma_wall_nom = M_wall * c_flange / I_flange / 1e6
    M_crate = float(np.linalg.norm(crate["equilibrium"]["applied_moment_Nm"]))
    sigma_crate_nom = M_crate * c_flange / I_flange / 1e6
    # thumb press journal moment: lever arm from thumb dome to swivel lug center
    g4 = geom["pose4_thumbs_up"]["solids"]
    th_dist = next(s for s in g4 if s["component"] == "thumb_distal")
    th_prox = next(s for s in g4 if s["component"] == "thumb_proximal")
    th_lug = next(s for s in g4 if s["component"] == "thumb_swivel_lug")
    th_axis = np.array(th_dist["center"]) - np.array(th_prox["center"])
    th_axis /= np.linalg.norm(th_axis)
    th_tip = np.array(th_dist["center"]) + th_axis * 12.0
    F_thumb = np.array([0.0, -1.0, -1.0]) / math.sqrt(2.0) * 60.0
    r_arm = th_tip - np.array(th_lug["center"])
    M_journal = (
        float(np.linalg.norm(np.cross(r_arm, F_thumb))) * 1e-3
    )  # N*mm -> N*m (mm * N /1000)
    d_journal = 10.0e-3
    I_journal = math.pi * d_journal**4 / 64.0
    sigma_journal_nom = M_journal * (d_journal / 2.0) / I_journal / 1e6
    cantilever = {
        "wall_brace_250N": {
            "applied_moment_Nm": M_wall,
            "section": "solid circle OD 63 mm wrist flange (upper-bound nominal section)",
            "I_m4": I_flange,
            "analytical_nominal_bending_MPa": sigma_wall_nom,
            "fea_palm_wrist_10_to_25mm_peak_MPa": wall["palm_regions"][
                "wrist_junction_10_to_25mm_peak_vm_MPa"
            ],
            "fea_lower_palm_rail_peak_MPa": wall["palm_regions"][
                "lower_palm_rail_peak_vm_MPa"
            ],
            "fea_to_nominal_ratio": wall["palm_regions"][
                "wrist_junction_10_to_25mm_peak_vm_MPa"
            ]
            / max(sigma_wall_nom, 1e-9),
        },
        "crate_push_150N": {
            "applied_moment_Nm": M_crate,
            "section": "solid circle OD 63 mm wrist flange (upper-bound nominal section)",
            "I_m4": I_flange,
            "analytical_nominal_bending_MPa": sigma_crate_nom,
            "fea_palm_wrist_10_to_25mm_peak_MPa": crate["palm_regions"][
                "wrist_junction_10_to_25mm_peak_vm_MPa"
            ],
            "fea_lower_palm_rail_peak_MPa": crate["palm_regions"][
                "lower_palm_rail_peak_vm_MPa"
            ],
            "fea_to_nominal_ratio": crate["palm_regions"][
                "wrist_junction_10_to_25mm_peak_vm_MPa"
            ]
            / max(sigma_crate_nom, 1e-9),
        },
        "thumb_press_60N": {
            "lever_arm_mm": float(np.linalg.norm(r_arm)),
            "journal_moment_Nm": M_journal,
            "journal_diameter_mm": 10.0,
            "analytical_nominal_journal_bending_MPa": sigma_journal_nom,
            "fea_thumb_swivel_lug_peak_MPa": thumb["component_stress"][
                "thumb_swivel_lug"
            ]["peak_elem_vm_MPa"],
            "fea_thumb_pron_collar_peak_MPa": thumb["component_stress"][
                "thumb_pron_collar"
            ]["peak_elem_vm_MPa"],
            "fea_to_nominal_ratio": thumb["component_stress"]["thumb_swivel_lug"][
                "peak_elem_vm_MPa"
            ]
            / max(sigma_journal_nom, 1e-9),
        },
    }

    # ---------------- 4. Uniform per-finger actuator basis ----------------
    def per_finger_from_fbd(per):
        return {
            f: {
                "force_N": round(per[f]["analytical"]["actuator_force_N"], 2),
                "signed_compression_N": round(
                    per[f]["analytical"]["actuator_signed_N"], 2
                ),
                "mode": per[f]["analytical"]["actuator_mode"],
                "source": "ideal-pin 9x9 FBD",
            }
            for f in per
        }

    def per_finger_from_fea(cj):
        out = {}
        # actuator axis per finger from geometry pose3/pose1? Use housing->clevis centers from geometry
        for finger in FINGERS:
            k = FINGER_ACT[finger]
            j = find_joint(cj, [f"{finger}_proximal", f"actuator_{k}_clevis"])
            if j is None:
                continue
            fvec = contact_force_on(j, f"actuator_{k}_clevis")
            # sign calibration from pose-specific geometry axis
            pose_key = cj.get("pose", "pose3_fist")
            gg = geom.get(pose_key) or geom["pose3_fist"]
            h = next(
                (s for s in gg["solids"] if s["component"] == f"actuator_{k}_housing"),
                None,
            )
            c = next(
                (s for s in gg["solids"] if s["component"] == f"actuator_{k}_clevis"),
                None,
            )
            if h is not None and c is not None:
                axis = np.array(c["center"]) - np.array(h["center"])
                axis /= np.linalg.norm(axis)
                dot = float(np.dot(fvec, axis))
            else:
                dot = 1.0
            mode = "compression" if dot >= 0 else "tension"
            out[finger] = {
                "force_N": round(float(j["peak_reaction_N"]), 2),
                "signed_compression_N": round(dot, 2),
                "mode": mode,
                "source": "tied-FEA horn reaction",
            }
        return out

    per_finger_basis = {
        "Overhead Bar Hang (350 N)": per_finger_from_fbd(
            bar_fbd["bar_hang_350N_weighted"]
        ),
        "Dynamic Bar Catch (600 N)": per_finger_from_fbd(
            bar_fbd["bar_catch_600N_weighted"]
        ),
        "Flat-Palm Wall Brace (250 N)": per_finger_from_fbd(wall_fbd),
        "Sideways Crate Push (150 N)": per_finger_from_fea(crate),
        "Valve Wrench Twist (4.0 N*m)": per_finger_from_fea(twist4),
        "Power-Tool Pipe Clamp (120 N)": per_finger_from_fea(clamp),
        "Bracket Precision Pinch (40 N)": {
            "index": {
                "force_N": round(fbd["pinch_40N"]["analytical"]["actuator_force_N"], 2),
                "signed_compression_N": round(
                    fbd["pinch_40N"]["analytical"]["actuator_signed_N"], 2
                ),
                "mode": fbd["pinch_40N"]["analytical"]["actuator_mode"],
                "source": "ideal-pin 9x9 FBD",
            }
        },
        "Thumb Clip-Press Overload (60 N)": (lambda: (lambda tl: {
            "thumb": {
                "force_N": round(abs(tl.get("signed_compression_N", 0.0)), 2),
                "signed_compression_N": round(tl.get("signed_compression_N", 0.0), 2),
                "mode": "compression" if tl.get("signed_compression_N", 0.0) > 1e-6 else ("tension" if tl.get("signed_compression_N", 0.0) < -1e-6 else "zero"),
                "source": "tied-FEA thumb_link1 axial force",
            }
        })(link_axial_forces(thumb).get("thumb_link1", {})))(),
        "Conveyor Backwards Snag (50 N)": {
            "index": {
                "force_N": round(fbd["snag_50N"]["analytical"]["actuator_force_N"], 2),
                "signed_compression_N": round(
                    fbd["snag_50N"]["analytical"]["actuator_signed_N"], 2
                ),
                "mode": fbd["snag_50N"]["analytical"]["actuator_mode"],
                "source": "ideal-pin 9x9 FBD",
            }
        },
        "Closed-Fist Rack Bump (100 N)": per_finger_from_fbd(rack_fbd),
        "Pinky Ulnar Bin Catch (40 N)": per_finger_from_fea(
            pinky_pos
            if pinky_pos["global_peak_elem_vm_MPa"]
            >= pinky_neg["global_peak_elem_vm_MPa"]
            else pinky_neg
        ),
    }

    # ---------------- Assemble output ----------------
    out = {
        "units": "N, mm, MPa, N*m, Hz",
        "sign_convention": (
            "Ideal-pin 9x9 FBD: positive link1/link2/actuator signed force = "
            "COMPRESSION; negative = TENSION. Tied-FEA horn sign: positive dot with "
            "housing-to-clevis axis = compression, negative = tension."
        ),
        "ideal_pin_fbd": {
            "pinch_40N": fbd["pinch_40N"],
            "pinch_20N": fbd["pinch_20N"],
            "bar_hang_350N_weighted": bar_fbd["bar_hang_350N_weighted"],
            "bar_hang_350N_uniform": bar_fbd["bar_hang_350N_uniform"],
            "bar_catch_600N_weighted": bar_fbd["bar_catch_600N_weighted"],
            "bar_catch_600N_uniform": bar_fbd["bar_catch_600N_uniform"],
            "snag_50N": fbd["snag_50N"],
            "snag_25N": fbd["snag_25N"],
            "rack_bump_100N": rack_fbd,
            "wall_brace_250N": wall_fbd,
        },
        "sign_verification": {
            "pinch_actuator": fbd["pinch_40N"]["analytical"]["actuator_mode"],
            "pinch_link1": fbd["pinch_40N"]["analytical"]["link1_mode"],
            "pinch_link2": fbd["pinch_40N"]["analytical"]["link2_mode"],
            "snag_actuator": fbd["snag_50N"]["analytical"]["actuator_mode"],
            "snag_link1": fbd["snag_50N"]["analytical"]["link1_mode"],
            "snag_link2": fbd["snag_50N"]["analytical"]["link2_mode"],
            "rack_bump_actuator": rack_fbd["index"]["analytical"]["actuator_mode"],
            "rack_bump_link1": rack_fbd["index"]["analytical"]["link1_mode"],
        },
        "buckling": {
            "link_section_mm": {"width": 6.9, "thickness": 2.2},
            "link_I_min_m4": I_link,
            "link_A_m2": A_link,
            "link_E_Pa": E_al,
            "note": "pinned-pinned Euler P_cr = pi^2 E I_min / L^2 using weak-axis I_min",
            "tied_fea_rows": buckling_rows,
            "ideal_pin_rows": fbd_buckling,
            "pushrod_section": pushrod_section,
            "pushrod_rows": pushrod_rows,
        },
        "pin_shear_bearing": {
            "pin_diameter_mm": 3.0,
            "bore_diameter_mm": 3.10,
            "cases": shear_bearing,
        },
        "cantilever_checks": cantilever,
        "per_finger_actuator_demand": per_finger_basis,
        "tied_fea_horn_reactions": {
            "Overhead Bar Hang (350 N)": actuator_horn_reactions(bar350),
            "Dynamic Bar Catch (600 N)": actuator_horn_reactions(catch600),
            "Flat-Palm Wall Brace (250 N)": actuator_horn_reactions(wall),
            "Sideways Crate Push (150 N)": actuator_horn_reactions(crate),
            "Valve Wrench Twist (4.0 N*m)": actuator_horn_reactions(twist4),
            "Power-Tool Pipe Clamp (120 N)": actuator_horn_reactions(clamp),
            "Bracket Precision Pinch (40 N)": actuator_horn_reactions(pinch40),
            "Conveyor Backwards Snag (50 N)": actuator_horn_reactions(snag50),
            "Closed-Fist Rack Bump (100 N)": actuator_horn_reactions(rack),
            "Pinky Ulnar Bin Catch (40 N)": actuator_horn_reactions(pinky_pos),
        },
    }
    with open(RES / "analytical_checks.json", "w") as f:
        json.dump(out, f, indent=2)
    print("Wrote analytical_checks.json")
    print("Sign verification:", out["sign_verification"])
    print("Cantilever wall:", cantilever["wall_brace_250N"])
    print("Cantilever crate:", cantilever["crate_push_150N"])
    print("Cantilever thumb:", cantilever["thumb_press_60N"])
    print("Pushrod section:", pushrod_section)


if __name__ == "__main__":
    main()
