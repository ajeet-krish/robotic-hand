#!/usr/bin/env python3
"""Analytical hand-calculation cross-checks for the humanoid hand FEA study.

Produces analysis/results/analytical_checks.json:
  - 2D rigid-body static FBD of the index 4-bar linkage at 40 N pinch
  - Euler critical buckling of the highest-compression 4-bar coupler bar
  - Lateral cantilever beam check for the extended index finger (50 N)
  - Pin shear and aluminum bore bearing hand checks beside FEA reactions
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
    # If component not present, use opposite of the other contact
    for c in j["contacts"]:
        if c["component"] != component:
            return [-x for x in c["force_N"]]
    return [0.0, 0.0, 0.0]


def fbd_index_4bar(case_json, pad_json, geom_json):
    """Planar YZ rigid-body static FBD of the index multi-loop 4-bar linkage."""
    geom = {s["component"]: s for s in geom_json["solids"]}

    def c3(name):
        return np.array(geom[name]["center"], float)

    # Exact CAD joint centers in pose 2 (mm)
    MCP = c3("index_pins_5")[1:]  # palm - proximal
    PIP = c3("index_pins_7")[1:]  # proximal - middle
    DIP = c3("index_pins_2")[1:]  # middle - distal
    p_link1_ground = c3("index_pins_3")[1:]  # palm - link1 (pin3)
    p_link1_mid = c3("index_pins_8")[1:]  # link1 - middle (pin8)
    p_link2_prox = c3("index_pins_6")[1:]  # proximal - link2 (pin6)
    p_link2_dist = c3("index_pins_4")[1:]  # link2 - distal (pin4)
    p_horn = c3("index_pins_1")[1:]  # proximal - actuator rod (pin1)
    # actuator rear anchor from actuator_pins contact geometry (nearest palm pin)
    act_pins = [
        s for s in geom_json["solids"] if s["component"].startswith("actuator_pins")
    ]
    # choose actuator pin closest to index x=-29.25
    act_anchor = min(act_pins, key=lambda s: abs(s["center"][0] + 27.0))
    p_anchor = np.array(act_anchor["center"][1:], float)

    pad = pad_json["pose2_pinch"]["index_pad"]
    padc = np.array(pad["pad_center_mm"][1:], float)
    n = np.array(pad["normal"], float)
    tdir = np.array([0.0, 0.0, 1.0])
    tdir = tdir - n * np.dot(tdir, n)
    tdir /= np.linalg.norm(tdir)
    F3 = -40.0 * n + 12.0 * tdir
    Fpad = F3[1:]

    u1 = (p_link1_mid - p_link1_ground) / np.linalg.norm(p_link1_mid - p_link1_ground)
    u2 = (p_link2_dist - p_link2_prox) / np.linalg.norm(p_link2_dist - p_link2_prox)
    uact = (p_horn - p_anchor) / np.linalg.norm(p_horn - p_anchor)

    # Unknowns: MCPy,MCPz, PIPy,PIPz, DIPy,DIPz, T1, T2, Fact
    A = np.zeros((9, 9))
    b = np.zeros(9)

    def mrel(pt, ref):
        r = pt - ref
        return r

    # Proximal equilibrium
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
    # Middle equilibrium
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
    # Distal equilibrium
    A[6, 4] = 1
    A[6, 7] = u2[0]
    b[6] = -Fpad[0]
    A[7, 5] = 1
    A[7, 7] = u2[1]
    b[7] = -Fpad[1]
    r = mrel(p_link2_dist, DIP)
    A[8, 7] = r[0] * u2[1] - r[1] * u2[0]
    r = mrel(padc, DIP)
    b[8] = -(r[0] * Fpad[1] - r[1] * Fpad[0])

    sol = np.linalg.solve(A, b)
    R_mcp = sol[0:2]
    R_pip = sol[2:4]
    R_dip = sol[4:6]
    T1, T2, F_act = sol[6:]
    resid = float(np.max(np.abs(A @ sol - b)))

    # FEA reactions for the same joints (force between bodies)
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
            "center_mm": j["center_mm"],
            "magnitude_N": mag,
            "force_N": fvec,
        }

    # Whole-finger lever estimate: moment about MCP of pad load balanced by actuator
    rp = padc - MCP
    mom_pad = rp[0] * Fpad[1] - rp[1] * Fpad[0]
    rh = p_horn - MCP
    arm_act = rh[0] * uact[1] - rh[1] * uact[0]
    fact_lever = abs(mom_pad / arm_act)

    return {
        "method": "Planar (YZ) 3-body + 2 two-force link rigid-body static FBD, "
        "exact pose 2 CAD pin centers, 40 N normal + 12 N shear per pad, "
        "actuator line along pose 2 anchor-to-horn CAD centers.",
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
            "pad_center_yz": padc.tolist(),
        },
        "applied_pad_force_N": {"3d": F3.tolist(), "yz": Fpad.tolist()},
        "active_force_units": {
            "link1_dir": u1.tolist(),
            "link2_dir": u2.tolist(),
            "actuator_dir": uact.tolist(),
        },
        "analytical": {
            "MCP_reaction_N": float(np.linalg.norm(R_mcp)),
            "PIP_reaction_N": float(np.linalg.norm(R_pip)),
            "DIP_reaction_N": float(np.linalg.norm(R_dip)),
            "actuator_pushrod_N": abs(float(F_act)),
            "link1_force_N": abs(float(T1)),
            "link2_force_N": abs(float(T2)),
            "MCP_reaction_yz_N": R_mcp.tolist(),
            "PIP_reaction_yz_N": R_pip.tolist(),
            "DIP_reaction_yz_N": R_dip.tolist(),
            "linear_residual": resid,
            "whole_finger_lever_actuator_N": float(fact_lever),
        },
        "fea": fea,
        "comparison": {
            "MCP_pct_diff": 100.0
            * (float(np.linalg.norm(R_mcp)) - fea["MCP"]["magnitude_N"])
            / fea["MCP"]["magnitude_N"],
            "PIP_pct_diff": 100.0
            * (float(np.linalg.norm(R_pip)) - fea["PIP"]["magnitude_N"])
            / fea["PIP"]["magnitude_N"],
            "DIP_pct_diff": 100.0
            * (float(np.linalg.norm(R_dip)) - fea["DIP"]["magnitude_N"])
            / fea["DIP"]["magnitude_N"],
            "Actuator_pct_diff": 100.0
            * (abs(float(F_act)) - fea["Actuator_Anchor"]["magnitude_N"])
            / fea["Actuator_Anchor"]["magnitude_N"],
        },
    }


def link_axial_forces(case_json):
    """Estimate axial force in every link bar from pin-contact force vectors."""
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
        axis /= L
        comps = []
        for j in attached[:2]:
            f = np.array(contact_force_on(j, link), float)
            ctr = np.array(j["center_mm"], float)
            direction = (p1 - p0) if np.linalg.norm(ctr - p0) < 1e-6 else (p0 - p1)
            direction = direction / np.linalg.norm(direction)
            # positive compression: force on bar at this pin points toward the other pin
            fc = float(np.dot(f, direction))
            comps.append(
                {"pin": j["pin"], "compression_N": fc, "force_on_link_N": f.tolist()}
            )
        out[link] = {
            "length_mm": L,
            "ends": comps,
            "compression_abs_N": abs(
                0.5 * (comps[0]["compression_N"] + comps[1]["compression_N"])
            ),
        }
    return out


def main():
    caseA20 = load("caseA_pinch20_medium.json")
    caseA40 = load("caseA_pinch40_medium.json")
    caseB = load("caseB_grasp_medium.json")
    caseC30 = load("caseC_lateral30_medium.json")
    caseC50 = load("caseC_lateral50_medium.json")
    pad_json = load("pad_info.json")
    geom2 = load("geometry_pose2_pinch.json")

    fbd = fbd_index_4bar(caseA40, pad_json, geom2)

    # Euler buckling across Cases A and B
    E_al = 71.7e9
    b_bar = 5.5e-3
    t_bar = 2.2e-3
    I_min = b_bar * t_bar**3 / 12.0
    A_bar = b_bar * t_bar
    linkA = link_axial_forces(caseA40)
    linkB = link_axial_forces(caseB)
    candidates = []
    for case_name, links in (("Case_A_40N", linkA), ("Case_B_grasp", linkB)):
        for name, d in links.items():
            L = d["length_mm"] * 1e-3
            P_cr = math.pi**2 * E_al * I_min / L**2
            P = d["compression_abs_N"]
            candidates.append(
                {
                    "case": case_name,
                    "link": name,
                    "length_mm": d["length_mm"],
                    "compression_N": P,
                    "P_cr_N": P_cr,
                    "buckling_fos": P_cr / P if P > 1e-9 else float("inf"),
                    "Euler_stress_cr_MPa": P_cr / A_bar / 1e6,
                }
            )
    # Highest compression (also include tension magnitude if all near zero)
    exc = max(candidates, key=lambda x: x["compression_N"])
    # If signs inconsistent / near zero, use largest absolute end axial force
    all_abs = []
    for case_name, links in (("Case_A_40N", linkA), ("Case_B_grasp", linkB)):
        for name, d in links.items():
            for e in d["ends"]:
                all_abs.append((abs(e["compression_N"]), case_name, name, d, e))
    if exc["compression_N"] < 1.0:
        val, case_name, name, d, e = max(all_abs)
        L = d["length_mm"] * 1e-3
        P_cr = math.pi**2 * E_al * I_min / L**2
        exc = {
            "case": case_name,
            "link": name,
            "length_mm": d["length_mm"],
            "compression_N": val,
            "P_cr_N": P_cr,
            "buckling_fos": P_cr / val if val > 1e-9 else float("inf"),
            "Euler_stress_cr_MPa": P_cr / A_bar / 1e6,
            "note": "used maximum absolute pin axial force magnitude",
        }
    buckling = {
        "section_mm": {"width": 5.1 / 0.5 * 0 - 5.5, "thickness": 2.2},
        "note": "rectangular 5.5 mm x 2.2 mm link bar, pinned-pinned Euler, I_min = b t^3 / 12",
        "E_Pa": E_al,
        "I_min_m4": I_min,
        "A_m2": A_bar,
        "candidates": candidates,
        "governing": exc,
    }
    # Fix section dict cleanly
    buckling["section_mm"] = {"width": 5.6, "thickness": 2.2}
    buckling["section_mm"] = {"width": 5.5, "thickness": 2.2}

    # Lateral cantilever check (Case C 50 N)
    L_finger = 0.0901  # m, CAD pose 1 MCP center to extended index fingertip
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

    # Pin shear and bore bearing hand checks from Case A 40 N FEA joint reactions
    d_pin = 3.0  # mm
    A_pin = math.pi * (d_pin / 2.0) ** 2
    chains = {}
    index_specs = {
        "DIP": ["index_middle", "index_distal"],
        "PIP": ["index_proximal", "index_middle"],
        "MCP": ["palm_frame", "index_proximal"],
        "Actuator_Anchor": ["index_proximal", "actuator_1_rod"],
    }
    for label, pair in index_specs.items():
        j = find_joint_by_contacts(caseA40, pair)
        if j is None:
            continue
        F = j["peak_reaction_N"]
        # aluminum side contact span (choose minimum aluminum span for conservative bearing)
        al_contacts = [c for c in j["contacts"] if not c["component"].endswith("_rod")]
        spans = [
            c["contact_axial_span_mm"]
            for c in al_contacts
            if c["contact_axial_span_mm"] > 0
        ]
        t_eff = min(spans) if spans else 0.0
        sigma_b = F / (d_pin * t_eff) if t_eff > 0 else None
        # FEA pin solid peak stress
        pin_comp = j["pin"]
        fea_pin_vm = (
            caseA40["component_stress"].get(pin_comp, {}).get("peak_elem_vm_MPa")
        )
        chains[label] = {
            "pin": pin_comp,
            "reaction_N": F,
            "double_shear_tau_MPa": F / (2.0 * A_pin),
            "single_shear_tau_MPa": F / A_pin,
            "aluminum_contact_span_mm": t_eff,
            "bore_bearing_MPa": sigma_b,
            "fea_pin_peak_vm_MPa": fea_pin_vm,
        }
    thumb_specs = {
        "IP": ["thumb_distal", "thumb_proximal"],
        "CMC_Flexion": ["thumb_cmc_yoke", "thumb_proximal"],
    }
    for label, pair in thumb_specs.items():
        j = find_joint_by_contacts(caseA40, pair)
        if j is None:
            continue
        F = j["peak_reaction_N"]
        al_contacts = [c for c in j["contacts"] if "thumb" in c["component"]]
        spans = [
            c["contact_axial_span_mm"]
            for c in al_contacts
            if c["contact_axial_span_mm"] > 0
        ]
        t_eff = min(spans) if spans else 0.0
        sigma_b = F / (d_pin * t_eff) if t_eff > 0 else None
        pin_comp = j["pin"]
        fea_pin_vm = (
            caseA40["component_stress"].get(pin_comp, {}).get("peak_elem_vm_MPa")
        )
        chains["Thumb_" + label] = {
            "pin": pin_comp,
            "reaction_N": F,
            "double_shear_tau_MPa": F / (2.0 * A_pin),
            "single_shear_tau_MPa": F / A_pin,
            "aluminum_contact_span_mm": t_eff,
            "bore_bearing_MPa": sigma_b,
            "fea_pin_peak_vm_MPa": fea_pin_vm,
        }
    # Locked coupling reactions (CMC mount, actuator locks)
    locks = caseA40.get("locked_coupling_reactions", [])
    cca_mount = None
    for l in locks:
        if (
            l["slave_component"] == "thumb_cmc_housing"
            and l["master_component"] == "palm_frame"
        ):
            cca_mount = l
    download = {
        "pin_d_mm": d_pin,
        "pin_area_mm2": A_pin,
        "assumption": "nominal double shear F/(2A); bore bearing F/(d*t) with CAD mesh contact axial span t",
        "chain_checks": chains,
        "cmc_mount_locked_coupling": cca_mount,
    }

    out = {
        "index_4bar_fbd_40N": fbd,
        "euler_buckling": buckling,
        "lateral_cantilever_50N": cantilever,
        "pin_and_bearing_checks": download,
        "case_summaries_used": {
            "caseA40": "caseA_pinch40_medium.json",
            "caseB": "caseB_grasp_medium.json",
            "caseC50": "caseC_lateral50_medium.json",
        },
    }
    with open(RES / "analytical_checks.json", "w") as f:
        json.dump(out, f, indent=2)
    print(
        json.dumps(
            {
                "FBD": fbd["analytical"],
                "FBD_pct_diff": fbd["comparison"],
                "buckling_governing": exc,
                "cantilever": cantilever,
                "checks": chains,
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
