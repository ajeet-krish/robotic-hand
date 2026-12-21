#!/usr/bin/env python3
"""Analytical hand-calculation cross-checks for the Rev C humanoid hand FEA study.

Produces analysis/results/analytical_checks.json:
  - 2D rigid-body static FBD of the index 4-bar linkage for:
      * Case A (40 N pinch, Pose 2)
      * Case E2 (40 N backwards snag, Pose 1)
      * Case F (150 N hook-grip bag carry, 37.5 N on index_middle, Pose 3)
      * Case H1 (40 N axial poke, Pose 1)
  - Euler critical buckling of all 5.5 x 2.2 mm Al 7075-T6 coupler bars across
    every static load case (Cases A through H2)
  - Lateral cantilever beam check for Case C (50 N)
  - Pin double-shear and aluminum bore bearing hand checks across Cases A, E2, and F
"""

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"


def load(name):
    with open(RES / name) as f:
        return json.load(f)


def find_joint_by_contacts(d, pair):
    pair = set(pair)
    best = None
    for j in d["pin_joint_reactions"]:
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
            return c["force_N"]
    for c in j["contacts"]:
        if c["component"] != component:
            return [-x for x in c["force_N"]]
    return [0.0, 0.0, 0.0]


def solve_index_4bar_fbd(case_json, geom_json, load_body, F3, load_pt_3d, label):
    """Solve 9x9 planar YZ rigid-body static equilibrium of the index 4-bar linkage."""
    geom = {s["component"]: s for s in geom_json["solids"]}

    def pin_yz(comp_a, comp_b):
        j = find_joint_by_contacts(case_json, [comp_a, comp_b])
        if j is None:
            raise RuntimeError(f"Pin connecting {comp_a} and {comp_b} not found in {label}")
        return np.array(j["center_mm"][1:], float)

    MCP = pin_yz("palm_frame", "index_proximal")
    PIP = pin_yz("index_proximal", "index_middle")
    DIP = pin_yz("index_middle", "index_distal")
    p_link1_ground = pin_yz("palm_frame", "index_link1")
    p_link1_mid = pin_yz("index_link1", "index_middle")
    p_link2_prox = pin_yz("index_proximal", "index_link2")
    p_link2_dist = pin_yz("index_link2", "index_distal")
    p_horn = pin_yz("index_proximal", "actuator_1_rod")
    act_pins = [
        s for s in geom_json["solids"] if s["component"].startswith("actuator_pins")
    ]
    act_anchor = min(act_pins, key=lambda s: abs(s["center"][0] + 27.0))
    p_anchor = np.array(act_anchor["center"][1:], float)

    Fpad = np.array(F3[1:], float)
    load_yz = np.array(load_pt_3d[1:], float)

    u1 = (p_link1_mid - p_link1_ground) / np.linalg.norm(p_link1_mid - p_link1_ground)
    u2 = (p_link2_dist - p_link2_prox) / np.linalg.norm(p_link2_dist - p_link2_prox)
    uact = (p_horn - p_anchor) / np.linalg.norm(p_horn - p_anchor)

    # Unknowns: MCPy, MCPz, PIPy, PIPz, DIPy, DIPz, T1, T2, Fact
    # Positive T1, T2 = tension in link1, link2; Positive Fact = compression in actuator rod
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
    if load_body == "index_middle":
        b[3] -= Fpad[0]
        b[4] -= Fpad[1]
        rm = mrel(load_yz, PIP)
        b[5] -= rm[0] * Fpad[1] - rm[1] * Fpad[0]

    # 3. Distal equilibrium
    A[6, 4] = 1
    A[6, 7] = u2[0]
    A[7, 5] = 1
    A[7, 7] = u2[1]
    r = mrel(p_link2_dist, DIP)
    A[8, 7] = r[0] * u2[1] - r[1] * u2[0]
    if load_body == "index_distal":
        b[6] -= Fpad[0]
        b[7] -= Fpad[1]
        rd = mrel(load_yz, DIP)
        b[8] -= rd[0] * Fpad[1] - rd[1] * Fpad[0]

    sol = np.linalg.solve(A, b)
    R_mcp = sol[0:2]
    R_pip = sol[2:4]
    R_dip = sol[4:6]
    T1, T2, F_act = sol[6:]
    resid = float(np.max(np.abs(A @ sol - b)))

    fea = {}
    joint_specs = {
        "MCP": ["palm_frame", "index_proximal"],
        "PIP": ["index_proximal", "index_middle"],
        "DIP": ["index_middle", "index_distal"],
        "Actuator_Anchor": ["index_proximal", "actuator_1_rod"],
    }
    for key, pair in joint_specs.items():
        j = find_joint_by_contacts(case_json, pair)
        mag = j["peak_reaction_N"]
        fvec = j["contacts"][0]["force_N"]
        fea[key] = {
            "pin": j["pin"],
            "center_mm": [round(float(x), 2) for x in j["center_mm"]],
            "magnitude_N": mag,
            "force_N": fvec,
        }

    rp = load_yz - MCP
    mom_pad = rp[0] * Fpad[1] - rp[1] * Fpad[0]
    rh = p_horn - MCP
    arm_act = rh[0] * uact[1] - rh[1] * uact[0]
    fact_lever = abs(mom_pad / arm_act)

    return {
        "label": label,
        "load_body": load_body,
        "geometry_mm": {
            "MCP_yz": [round(float(x), 2) for x in MCP],
            "PIP_yz": [round(float(x), 2) for x in PIP],
            "DIP_yz": [round(float(x), 2) for x in DIP],
            "link1_ground_yz": [round(float(x), 2) for x in p_link1_ground],
            "link1_middle_yz": [round(float(x), 2) for x in p_link1_mid],
            "link2_proximal_yz": [round(float(x), 2) for x in p_link2_prox],
            "link2_distal_yz": [round(float(x), 2) for x in p_link2_dist],
            "actuator_horn_yz": [round(float(x), 2) for x in p_horn],
            "actuator_anchor_yz": [round(float(x), 2) for x in p_anchor],
            "load_point_yz": [round(float(x), 2) for x in load_yz],
        },
        "applied_force_N": {"3d": [float(x) for x in F3], "yz": Fpad.tolist()},
        "analytical": {
            "MCP_reaction_N": float(np.linalg.norm(R_mcp)),
            "PIP_reaction_N": float(np.linalg.norm(R_pip)),
            "DIP_reaction_N": float(np.linalg.norm(R_dip)),
            "actuator_pushrod_N": abs(float(F_act)),
            "actuator_signed_N": float(F_act),
            "actuator_mode": "compression" if F_act >= 0.0 else "tension",
            "link1_force_N": abs(float(T1)),
            "link1_signed_N": float(T1),
            "link1_mode": "compression" if T1 > 1e-6 else ("tension" if T1 < -1e-6 else "zero"),
            "link2_force_N": abs(float(T2)),
            "link2_signed_N": float(T2),
            "link2_mode": "compression" if T2 > 1e-6 else ("tension" if T2 < -1e-6 else "zero"),
            "linear_residual": resid,
            "whole_finger_lever_actuator_N": float(fact_lever),
        },
        "fea": fea,
        "comparison": {
            "MCP_pct_diff": 100.0
            * (float(np.linalg.norm(R_mcp)) - fea["MCP"]["magnitude_N"])
            / max(fea["MCP"]["magnitude_N"], 1e-12),
            "PIP_pct_diff": 100.0
            * (float(np.linalg.norm(R_pip)) - fea["PIP"]["magnitude_N"])
            / max(fea["PIP"]["magnitude_N"], 1e-12),
            "DIP_pct_diff": 100.0
            * (float(np.linalg.norm(R_dip)) - fea["DIP"]["magnitude_N"])
            / max(fea["DIP"]["magnitude_N"], 1e-12),
            "Actuator_pct_diff": 100.0
            * (abs(float(F_act)) - fea["Actuator_Anchor"]["magnitude_N"])
            / max(fea["Actuator_Anchor"]["magnitude_N"], 1e-12),
        },
    }


def link_axial_forces(case_json):
    """Estimate axial force (positive = compression) in every link bar from pin reactions."""
    pins = case_json["pin_joint_reactions"]
    links = sorted(
        {c["component"] for j in pins for c in j["contacts"] if "_link" in c["component"]}
    )
    out = {}
    for link in links:
        attached = [j for j in pins if any(c["component"] == link for c in j["contacts"])]
        if len(attached) < 2:
            continue
        p0 = np.array(attached[0]["center_mm"], float)
        p1 = np.array(attached[1]["center_mm"], float)
        axis = p1 - p0
        L = float(np.linalg.norm(axis))
        comps = []
        for j in attached[:2]:
            f = np.array(contact_force_on(j, link), float)
            ctr = np.array(j["center_mm"], float)
            direction = (p1 - p0) if np.linalg.norm(ctr - p0) < 1e-6 else (p0 - p1)
            direction = direction / np.linalg.norm(direction)
            fc = float(np.dot(f, direction))
            comps.append({"pin": j["pin"], "compression_N": fc, "force_on_link_N": f.tolist()})
        avg_comp = 0.5 * (comps[0]["compression_N"] + comps[1]["compression_N"])
        out[link] = {
            "length_mm": L,
            "ends": comps,
            "signed_compression_N": avg_comp,
            "compression_N": max(0.0, avg_comp),
            "abs_axial_N": abs(avg_comp),
        }
    return out


def joint_shear_bearing_checks(case_json, specs, fbd_dict=None):
    d_pin = 3.0
    A_pin = math.pi * (d_pin / 2.0) ** 2
    fbd_map = {
        "DIP": "DIP_reaction_N",
        "PIP": "PIP_reaction_N",
        "MCP": "MCP_reaction_N",
        "Actuator_Anchor": "actuator_pushrod_N",
    }
    out = {}
    for label, pair in specs.items():
        j = find_joint_by_contacts(case_json, pair)
        if j is None:
            continue
        F = j["peak_reaction_N"]
        al_contacts = [c for c in j["contacts"] if not c["component"].endswith("_rod")]
        spans = [c["contact_axial_span_mm"] for c in al_contacts if c["contact_axial_span_mm"] > 0]
        t_eff = min(spans) if spans else 0.0
        sigma_b = F / (d_pin * t_eff) if t_eff > 0 else None
        pin_comp = j["pin"]
        fea_pin_vm = case_json["component_stress"].get(pin_comp, {}).get("peak_elem_vm_MPa")
        entry = {
            "pin": pin_comp,
            "reaction_N": F,
            "double_shear_tau_MPa": F / (2.0 * A_pin),
            "single_shear_tau_MPa": F / A_pin,
            "aluminum_contact_span_mm": t_eff,
            "bore_bearing_MPa": sigma_b,
            "fea_pin_peak_vm_MPa": fea_pin_vm,
        }
        if fbd_dict is not None and label in fbd_map:
            Fa = fbd_dict[fbd_map[label]]
            entry["fbd_reaction_N"] = Fa
            entry["fbd_double_shear_tau_MPa"] = Fa / (2.0 * A_pin)
            entry["fbd_bore_bearing_MPa"] = Fa / (d_pin * t_eff) if t_eff > 0 else None
        out[label] = entry
    return out


def main():
    pad_json = load("pad_info.json")
    geom1 = load("geometry_pose1_open.json")
    geom2 = load("geometry_pose2_pinch.json")
    geom3 = load("geometry_pose3_grasp.json")

    caseA20 = load("caseA_pinch20_medium.json")
    caseA40 = load("caseA_pinch40_medium.json")
    caseB = load("caseB_grasp_medium.json")
    caseC30 = load("caseC_lateral30_medium.json")
    caseC50 = load("caseC_lateral50_medium.json")
    caseE1 = load("caseE1_tray50_medium.json")
    caseE1_palm = load("caseE1_tray50_palm20_medium.json")
    caseE2_25 = load("caseE2_snag25_medium.json")
    caseE2_40 = load("caseE2_snag40_medium.json")
    caseF_100 = load("caseF_bag100_medium.json")
    caseF_150 = load("caseF_bag150_medium.json")
    caseF_w = load("caseF_bag150_weighted_medium.json")
    caseG_20 = load("caseG_twist20_medium.json")
    caseG_35 = load("caseG_twist35_medium.json")
    caseH1 = load("caseH1_poke40_medium.json")
    caseH2 = load("caseH2_key30_medium.json")

    # 1. 9x9 FBD cross-checks (Cases A 40N, E2 40N, F 150N, H1 40N)
    pad2 = pad_json["pose2_pinch"]["index_pad"]
    n2 = np.array(pad2["normal"], float)
    tdir2 = np.array([0.0, 0.0, 1.0])
    tdir2 = tdir2 - n2 * np.dot(tdir2, n2)
    tdir2 /= np.linalg.norm(tdir2)
    F_A40 = -40.0 * n2 + 12.0 * tdir2
    fbd_A = solve_index_4bar_fbd(caseA40, geom2, "index_distal", F_A40, pad2["pad_center_mm"], "Case A: 40 N Pinch (Pose 2)")

    pad1 = pad_json["pose1_open"]["index_pad"]
    fbd_E2 = solve_index_4bar_fbd(caseE2_40, geom1, "index_distal", np.array([0.0, -40.0, 0.0]), pad1["pad_center_mm"], "Case E2: 40 N Backwards Snag (Pose 1)")

    g3_mid = next(s["center"] for s in geom3["solids"] if s["component"] == "index_middle")
    fbd_F = solve_index_4bar_fbd(caseF_150, geom3, "index_middle", np.array([0.0, 0.0, 37.5]), g3_mid, "Case F: 150 N Bag Hook (37.5 N/finger, Pose 3)")

    g1_dist = next(s["center"] for s in geom1["solids"] if s["component"] == "index_distal")
    tip_pt = np.array([g1_dist[0], g1_dist[1], g1_dist[2] + 10.0])
    fbd_H1 = solve_index_4bar_fbd(caseH1, geom1, "index_distal", np.array([0.0, 0.0, -40.0]), tip_pt, "Case H1: 40 N Axial Poke (Pose 1)")

    # 2. Euler critical buckling across ALL static cases
    E_al = 71.7e9
    b_bar = 5.5e-3
    t_bar = 2.2e-3
    I_min = b_bar * t_bar**3 / 12.0
    A_bar = b_bar * t_bar
    all_static = [
        ("Case_A_20N", caseA20), ("Case_A_40N", caseA40),
        ("Case_B_grasp", caseB),
        ("Case_C_30N", caseC30), ("Case_C_50N", caseC50),
        ("Case_E1_tray50", caseE1), ("Case_E1_tray50_palm20", caseE1_palm),
        ("Case_E2_snag25", caseE2_25), ("Case_E2_snag40", caseE2_40),
        ("Case_F_bag100", caseF_100), ("Case_F_bag150", caseF_150), ("Case_F_bag150_weighted", caseF_w),
        ("Case_G_twist20", caseG_20), ("Case_G_twist35", caseG_35),
        ("Case_H1_poke40", caseH1), ("Case_H2_key30", caseH2),
    ]
    per_case_gov = {}
    all_candidates = []
    for cname, cj in all_static:
        links = link_axial_forces(cj)
        case_cands = []
        for lname, ld in links.items():
            L = ld["length_mm"] * 1e-3
            P_cr = math.pi**2 * E_al * I_min / L**2
            P_comp = ld["compression_N"]
            row = {
                "case": cname,
                "link": lname,
                "length_mm": ld["length_mm"],
                "signed_compression_N": ld["signed_compression_N"],
                "compression_N": P_comp,
                "P_cr_N": P_cr,
                "buckling_fos": P_cr / P_comp if P_comp > 1e-6 else 9999.0,
                "Euler_stress_cr_MPa": P_cr / A_bar / 1e6,
            }
            case_cands.append(row)
            all_candidates.append(row)
        gov_c = min(case_cands, key=lambda x: x["buckling_fos"])
        per_case_gov[cname] = gov_c
    gov_global = min(all_candidates, key=lambda x: x["buckling_fos"])
    e2_links = link_axial_forces(caseE2_40)
    L_e2_link1_mm = e2_links["index_link1"]["length_mm"]
    L_e2_link1 = L_e2_link1_mm * 1e-3
    P_cr_e2 = math.pi**2 * E_al * I_min / L_e2_link1**2
    P_fbd_e2 = fbd_E2["analytical"]["link1_force_N"]
    ideal_pin_gov = {
        "case": "Case_E2_snag40_ideal_pin_FBD",
        "link": "index_link1",
        "length_mm": L_e2_link1_mm,
        "compression_N": P_fbd_e2,
        "P_cr_N": P_cr_e2,
        "buckling_fos": P_cr_e2 / P_fbd_e2,
        "Euler_stress_cr_MPa": P_cr_e2 / A_bar / 1e6,
    }
    buckling = {
        "section_mm": {"width": 5.5, "thickness": 2.2},
        "note": "rectangular 5.5 mm x 2.2 mm Al 7075-T6 link bar, pinned-pinned Euler P_cr = pi^2 E I_min / L^2",
        "E_Pa": E_al,
        "I_min_m4": I_min,
        "A_m2": A_bar,
        "per_case_governing": per_case_gov,
        "governing": gov_global,
        "ideal_pin_governing": ideal_pin_gov,
    }

    # 3. Lateral cantilever beam check (Case C 50 N)
    L_finger = 0.0901
    b_root = 9.5e-3
    h_root = 13.0e-3
    I_root = h_root * b_root**3 / 12.0
    c_root = b_root / 2.0
    F_lat = 50.0
    M_root = F_lat * L_finger
    sigma_nom = M_root * c_root / I_root
    delta_nom = F_lat * L_finger**3 / (3.0 * E_al * I_root)
    fea_tip = caseC50["deflections"]["index_fingertip"]["lateral_deflection_mm"]
    fea_prox_peak = caseC50["component_stress"]["index_proximal"]["peak_elem_vm_MPa"]
    cantilever = {
        "load_N": F_lat,
        "L_finger_mm": L_finger * 1000.0,
        "section_mm": {"b_x": b_root * 1000.0, "h_y": h_root * 1000.0},
        "I_root_m4": I_root,
        "c_root_m": c_root,
        "M_root_Nm": M_root,
        "sigma_nom_MPa": sigma_nom / 1e6,
        "delta_nom_mm": delta_nom * 1000.0,
        "fea_tip_deflection_mm": fea_tip,
        "fea_index_proximal_peak_vm_MPa": fea_prox_peak,
        "deflection_ratio_fea_over_beam": fea_tip / (delta_nom * 1000.0),
        "stress_ratio_fea_peak_over_nominal": fea_prox_peak / (sigma_nom / 1e6),
    }

    # 4. Pin shear and bore bearing checks across Cases A (40N), E2 (40N), F (150N)
    index_specs = {
        "DIP": ["index_middle", "index_distal"],
        "PIP": ["index_proximal", "index_middle"],
        "MCP": ["palm_frame", "index_proximal"],
        "Actuator_Anchor": ["index_proximal", "actuator_1_rod"],
    }
    thumb_specs = {
        "Thumb_IP": ["thumb_distal", "thumb_proximal"],
        "Thumb_CMC_Flexion": ["thumb_cmc_yoke", "thumb_proximal"],
    }
    d_pin = 3.0
    A_pin = math.pi * (d_pin / 2.0) ** 2
    pin_bearing = {
        "pin_d_mm": d_pin,
        "pin_area_mm2": A_pin,
        "caseA_40N": joint_shear_bearing_checks(caseA40, {**index_specs, **thumb_specs}, fbd_A["analytical"]),
        "caseE2_40N": joint_shear_bearing_checks(caseE2_40, index_specs, fbd_E2["analytical"]),
        "caseF_150N": joint_shear_bearing_checks(caseF_150, index_specs, fbd_F["analytical"]),
    }

    out = {
        "index_4bar_fbd_40N": fbd_A,
        "index_4bar_fbd_E2_40N": fbd_E2,
        "index_4bar_fbd_F_150N": fbd_F,
        "index_4bar_fbd_H1_40N": fbd_H1,
        "euler_buckling": buckling,
        "lateral_cantilever_50N": cantilever,
        "pin_and_bearing_checks": pin_bearing,
    }
    with open(RES / "analytical_checks.json", "w") as f:
        json.dump(out, f, indent=2)
    print("Wrote analytical_checks.json")
    print("FBD Case A 40N:", {k: fbd_A["analytical"][k] for k in ("actuator_pushrod_N", "actuator_mode", "MCP_reaction_N", "PIP_reaction_N", "DIP_reaction_N")})
    print("FBD Case E2 40N:", {k: fbd_E2["analytical"][k] for k in ("actuator_pushrod_N", "actuator_mode", "MCP_reaction_N", "PIP_reaction_N", "DIP_reaction_N")})
    print("FBD Case F 150N:", {k: fbd_F["analytical"][k] for k in ("actuator_pushrod_N", "actuator_mode", "MCP_reaction_N", "PIP_reaction_N", "DIP_reaction_N")})
    print("FBD Case H1 40N:", {k: fbd_H1["analytical"][k] for k in ("actuator_pushrod_N", "actuator_mode", "MCP_reaction_N", "PIP_reaction_N", "DIP_reaction_N")})
    print("Global min Euler buckling:", gov_global)


if __name__ == "__main__":
    main()
