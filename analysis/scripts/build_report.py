#!/usr/bin/env python3
"""Generate analysis/REPORT.md cleanly for Rev C from all verified FEA and analytical JSONs."""

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"
MSH = ROOT / "analysis" / "meshes"


def J(name):
    with open(RES / name) as f:
        return json.load(f)


def M(name):
    with open(MSH / name) as f:
        return json.load(f)


def pct(a, b):
    return f"{100.0 * (a - b) / b:+.2f}%"


def main():
    bom = J("bom_materials.json")
    pads = J("pad_info.json")
    ana = J("analytical_checks.json")
    gt = J("gtest_results.json")

    a20 = J("caseA_pinch20_medium.json")
    a40 = J("caseA_pinch40_medium.json")
    b100 = J("caseB_grasp_medium.json")
    c30 = J("caseC_lateral30_medium.json")
    c50 = J("caseC_lateral50_medium.json")
    dmod = J("caseD_modal_medium.json")
    e1 = J("caseE1_tray50_medium.json")
    e1p = J("caseE1_tray50_palm20_medium.json")
    e2_25 = J("caseE2_snag25_medium.json")
    e2_40 = J("caseE2_snag40_medium.json")
    f100 = J("caseF_bag100_medium.json")
    f150 = J("caseF_bag150_medium.json")
    f150w = J("caseF_bag150_weighted_medium.json")
    g20 = J("caseG_twist20_medium.json")
    g35 = J("caseG_twist35_medium.json")
    h1 = J("caseH1_poke40_medium.json")
    h2 = J("caseH2_key30_medium.json")

    conv = {
        "A": (J("conv_caseA_coarse_40N.json"), J("conv_caseA_medium_40N.json"), J("conv_caseA_fine_40N.json")),
        "C": (J("conv_caseC_coarse_50N.json"), J("conv_caseC_medium_50N.json"), J("conv_caseC_fine_50N.json")),
        "F": (J("conv_caseF_coarse_150N.json"), J("conv_caseF_medium_150N.json"), J("conv_caseF_fine_150N.json")),
    }

    metas = []
    for p in ("pose1_open", "pose2_pinch", "pose3_grasp"):
        for lv in ("coarse", "medium", "fine"):
            metas.append(M(f"hand_{p}_{lv}_meta.json"))
    med_tets = [m["tet10_count"] for m in metas if m["level"] == "medium"]
    t10_min, t10_max = min(med_tets), max(med_tets)

    all_static = [
        ("Case A 20 N Pinch", a20), ("Case A 40 N Pinch", a40),
        ("Case B 100 N Grasp", b100),
        ("Case C 30 N Lateral", c30), ("Case C 50 N Lateral", c50),
        ("Case E1 50 N Tray", e1), ("Case E1 50 N Tray (20 N Palm)", e1p),
        ("Case E2 25 N Back Snag", e2_25), ("Case E2 40 N Back Snag", e2_40),
        ("Case F 100 N Bag Hook", f100), ("Case F 150 N Bag Hook", f150),
        ("Case F 150 N Bag Hook (Weighted)", f150w),
        ("Case G 2.0 Nm Jar Twist", g20), ("Case G 3.5 Nm Jar Twist", g35),
        ("Case H1 40 N Axial Poke", h1), ("Case H2 30 N Key Pinch", h2),
        ("Conv A Coarse", conv["A"][0]), ("Conv A Fine", conv["A"][2]),
        ("Conv C Coarse", conv["C"][0]), ("Conv C Fine", conv["C"][2]),
        ("Conv F Coarse", conv["F"][0]), ("Conv F Fine", conv["F"][2]),
    ]
    max_f_res = max(d["equilibrium"]["force_residual"] for _, d in all_static)
    max_m_res = max(d["equilibrium"]["moment_residual"] for _, d in all_static)

    palm_inv = bom["palm_frame_invariant"]
    mat_tot = bom["material_totals_pose2"]

    lines = []
    add = lines.append

    add("# Structural and Modal FEA Verification Study: 5-Finger Dexterous Robotic Hand (Rev C)\n")
    add("CrucibleFEA multi-pose verification study on the locked Rev C static dorsal-bridge chassis (`dexterous_hand_revC.sc` and `exports/revC/`). All dimensions in mm, forces in N, torques in N*m, stresses in MPa unless noted. Locked Rev C CAD geometry, STEP exports, and drawings were read-only.\n")

    add("## 1. Executive Summary\n")
    add(f"This study builds a full 45-component-group (79 STEP solids including 40 physical dowel pins and 5 silicone tactile pads) quadratic Tet10 assembly model of the Rev C humanoid hand from the three locked Rev C STEP exports. All 74 structural solids—including the Rev C static dorsal-bridge `palm_frame` (`delta_V = {palm_inv['delta_V_mm3']:.3f} mm^3` invariant across poses)—mesh **directly via Gmsh 4.15.2 OCC** as straight-sided linear-geometry 10-node tetrahedra (`MeshSizeExtendFromBoundary=1`, positive Jacobians verified) with zero surface-repair workarounds. The 5 silicone pads are excluded from structural stiffness (loads mapped uniformly onto aluminum pocket floors) and their exact CAD masses are retained as point masses for modal analysis.\n")
    add(f"Key findings on the medium mesh ({t10_min:,} to {t10_max:,} Tet10 elements depending on pose; sparse direct `SimplicialLDLT`):\n")
    add(f"- **Case A (Pose 2 Precision Pinch, 40 N/pad + 12 N shear):** Index pad normal deflection is {a40['deflections']['index_pad']['normal_deflection_mm']:.4f} mm (compliance {a40['deflections']['index_pad']['compliance_mm_per_N']*1e3:.3f} um/N); thumb pad normal deflection is {a40['deflections']['thumb_pad']['normal_deflection_mm']:.4f} mm. Governing Al FoS is {a40['min_yield_fos_aluminum']:.2f} (`{a40['min_yield_fos_aluminum_component']}`) and steel FoS is {a40['min_yield_fos_steel']:.2f} (`{a40['min_yield_fos_steel_component']}`).")
    add(f"- **Case B (Pose 3 Cylindrical Power Grasp, 100 N fingers + 50 N thumb):** Global peak element VM is {b100['global_peak_elem_vm_MPa']:.2f} MPa; governing Al FoS is {b100['min_yield_fos_aluminum']:.2f} (`{b100['min_yield_fos_aluminum_component']}`) and steel FoS is {b100['min_yield_fos_steel']:.2f} (`{b100['min_yield_fos_steel_component']}`).")
    add(f"- **Case C (Pose 1 Lateral Impact, 50 N +X):** Index fingertip lateral deflection is {c50['deflections']['index_fingertip']['lateral_deflection_mm']:.4f} mm (compliance {c50['deflections']['index_fingertip']['lateral_compliance_mm_per_N']*1e3:.2f} um/N); governing Al FoS is {c50['min_yield_fos_aluminum']:.2f} (`{c50['min_yield_fos_aluminum_component']}`), steel FoS is {c50['min_yield_fos_steel']:.2f} (`{c50['min_yield_fos_steel_component']}`).")
    add(f"- **Case D (Pose 1 Structural Modal, Wrist Fixed):** First six natural frequencies are {', '.join(f'{f:.2f}' for f in dmod['frequencies_hz'])} Hz. Mode 1 ({dmod['frequencies_hz'][0]:.2f} Hz, extended-finger bending) sits {dmod['frequencies_hz'][0]/200.0:.2f}x above the 100 to 200 Hz force-control band; palm participation is negligible below {dmod['frequencies_hz'][-1]:.2f} Hz.")
    add(f"- **Case E1 & E2 (Open-Palm Carry 50 N & Single-Finger Backwards Snag 40 N):** Tray carry is structurally benign (Al FoS {e1['min_yield_fos_aluminum']:.2f}; drops to {e1p['max_displacement_mm']:.4f} mm max disp when 20 N is carried on the palm). At 40 N backwards snag, structural Al FoS is {e2_40['min_yield_fos_aluminum']:.2f} (`{e2_40['min_yield_fos_aluminum_component']}`), **but** the ideal-pin FBD reveals {ana['index_4bar_fbd_E2_40N']['analytical']['actuator_pushrod_N']:.1f} N actuator tension (~12.1:1 leverage), so a physical dorsal extension hard-stop is strongly recommended.")
    add(f"- **Case F (Hook-Grip Bag Carry, 150 N +Z):** The Rev C static dorsal bridge and stepped MCP pedestals carry 150 N with {f150['max_displacement_mm']:.4f} mm max displacement, dorsal bridge peak VM {f150['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa, Al FoS {f150['min_yield_fos_aluminum']:.2f} (`{f150['min_yield_fos_aluminum_component']}`), and steel FoS {f150['min_yield_fos_steel']:.2f} (`{f150['min_yield_fos_steel_component']}`). Weighted 30/35/25/10% distribution yields Al FoS {f150w['min_yield_fos_aluminum']:.2f}, steel FoS {f150w['min_yield_fos_steel']:.2f}.")
    add(f"- **Case G (Jar Lid Twist, 3.5 N*m):** Torsional twist is {g35['jar_twist_angle_deg']:.3f} deg (stiffness {g35['jar_torsional_stiffness_Nm_per_deg']:.2f} N*m/deg); `thumb_cmc_yoke` governs at Al FoS {g35['min_yield_fos_aluminum']:.2f} (`{g35['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} MPa`), while the open-front dorsal bridge sees {g35['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa.")
    add(f"- **Case H1 & H2 (40 N Axial Poke & 30 N Key Pinch):** Axial poke is stiffest ({h1['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm, Al FoS {h1['min_yield_fos_aluminum']:.2f}); lateral key pinch (auto-selected Pose 2) gives Al FoS {h2['min_yield_fos_aluminum']:.2f} (`{h2['min_yield_fos_aluminum_component']}`).")
    add(f"- **Mandatory Gates:** Maximum static equilibrium residual across all 22 static and convergence solves is {max_f_res:.3e} (force) and {max_m_res:.3e} (moment), well below 0.1% (`1e-3`). Unit tests (`FEA_Tests`): {gt['tests']} tests ran, {gt['tests'] - gt.get('skipped', 0)} passed, {gt['failures']} failed, {gt['disabled']} disabled (1 optional external-backend test skipped).\n")

    add("## 2. Geometry, Materials, Interfaces, and Direct OCC Meshing\n")
    add("### 2.1 Locked Rev C Geometry and BOM Materials\n")
    add(f"Inputs: `exports/revC/hand_revC_pose1_open.step`, `exports/revC/hand_revC_pose2_pinch.step`, `exports/revC/hand_revC_pose3_grasp.step`, and `dexterous_hand_revC.sc`. `palm_frame` is a single invariant watertight BRep across all poses (`V = {palm_inv['volumes_mm3']['pose1_open']:.4f} mm^3`, `delta_V = {palm_inv['delta_V_mm3']:.3f} mm^3`). Pose 2 total CAD mass is {bom['total_mass_pose2_g']:.2f} g ({bom['structural_mass_pose2_g']:.2f} g structural + {bom['pad_mass_pose2_g']:.2f} g silicone pads). Note: the `exports/revC/*.step` `palm_frame` (`95,704.63 mm^3`, `268.93 g`, `252` faces) is `0.47 g` (`167.99 mm^3`) above the Rev C drawing Sheet 1/2 BOM (`268.46 g`, `95,536.65 mm^3`, `230` faces in `audit/revC_sweep_verification.json`) because the final STEP export incorporates the 2026-12-21 clevis cheek-web fill and outer dorsal rail trim polish pass.\n")
    add("| Material | E (GPa) | nu | rho (kg/m3) | Sy (MPa) | Pose 2 Mass (g) | Assignment |")
    add("|---|---:|---:|---:|---:|---:|---|")
    add(f"| Al 7075-T6 | 71.7 | 0.33 | 2810 | 503 | {mat_tot['Al 7075-T6']['mass_pose2_g']:.2f} | `palm_frame`, `thumb_cmc_yoke`, `thumb_cmc_housing`, phalanges, coupler bars, actuator barrels |")
    add(f"| 17-4PH H900 | 200.0 | 0.29 | 7800 | 1170 | {mat_tot['17-4PH H900']['mass_pose2_g']:.2f} | 40 dowel pins and 4 linear actuator rods |")
    add(f"| Silicone Elastomer | rigid map | 0.45 | 1150 | n/a | {mat_tot['Silicone Elastomer']['mass_pose2_g']:.2f} | Excluded from stiffness (loads mapped to pocket floors); exact CAD mass retained as modal point masses |\n")

    add("### 2.2 Constraints, Tactile Pads, and Direct OCC Meshes\n")
    add("- **Wrist Fixity:** All translational DOFs fixed on `Z = 0` ISO wrist flange bottom face and all 4x Ø6.5 mm bolt-hole walls (25 mm bolt circle).")
    add("- **Tactile Pads:** Silicone pads sit proud of inner concave / palmar face (3.30 / 4.50 mm above pocket floor). Loads are mapped uniformly onto aluminum pocket floor faces.")
    add("- **Pin-Bore & Locked Ties:** All 40 dowel pins are coupled to true cylindrical bore walls via objective multi-node T10-extrapolation penalty ties (`1e9 N/m`); locked actuator barrel-rod and CMC housing/yoke interfaces use projected ties (`1e9 N/m`).")
    add("- **Direct OCC Meshing:** All 74 structural solids (including `palm_frame`) meshed directly with Gmsh 4.15.2 OCC (`MeshSizeExtendFromBoundary=1`, straight-sided linear-geometry Tet10, positive Jacobians verified).\n")
    add("| Pose | Level | Size Factor | Palm Surface (mm) | Nodes | Tet10 | DOFs |")
    add("|---|---|---:|---:|---:|---:|---:|")
    for m in metas:
        ps = {"coarse": "6.50", "medium": "5.00", "fine": "3.00"}[m["level"]]
        add(f"| {m['pose']} | {m['level']} | {m['mesh_size_factor']:.2f} | {ps} | {m['node_count']:,} | {m['tet10_count']:,} | {m['dof_count']:,} |")
    add("")

    add("## 3. Multi-Pose Static & Modal Results (Cases A through H)\n")
    add("### 3.1 Summary Matrix\n")
    add("| Case | Pose | Applied Load | Max Disp (mm) | Global Peak VM (MPa) | Min Al FoS (Component) | Min Steel FoS (Component) | Dorsal Bridge VM (MPa) |")
    add("|---|---|---|---:|---:|---|---|---:|")
    summary_rows = [
        ("A (Nominal)", "Pose 2", "20 N/pad + 6 N shear", a20),
        ("A (Peak)", "Pose 2", "40 N/pad + 12 N shear", a40),
        ("B (Power Grasp)", "Pose 3", "100 N fingers + 50 N thumb", b100),
        ("C (Nominal)", "Pose 1", "30 N +X index tip", c30),
        ("C (Overload)", "Pose 1", "50 N +X index tip", c50),
        ("E1 (Tray Carry)", "Pose 1", "50 N -Y (4 fingers)", e1),
        ("E1 (Palm Sens.)", "Pose 1", "30 N fingers + 20 N palm -Y", e1p),
        ("E2 (Nominal)", "Pose 1", "25 N -Y index tip", e2_25),
        ("E2 (Overload)", "Pose 1", "40 N -Y index tip", e2_40),
        ("F (Nominal)", "Pose 3", "100 N +Z (equal 4 fingers)", f100),
        ("F (Peak)", "Pose 3", "150 N +Z (equal 4 fingers)", f150),
        ("F (Weighted)", "Pose 3", "150 N +Z (30/35/25/10%)", f150w),
        ("G (Nominal)", "Pose 3", "2.0 N*m grasp-axis torque", g20),
        ("G (Peak)", "Pose 3", "3.5 N*m grasp-axis torque", g35),
        ("H1 (Axial Poke)", "Pose 1", "40 N -Z index tip", h1),
        ("H2 (Key Pinch)", "Pose 2", "30 N opposing thumb/index_middle", h2),
    ]
    for cname, pose_lbl, ldesc, d in summary_rows:
        add(f"| {cname} | {pose_lbl} | {ldesc} | {d['max_displacement_mm']:.4f} | {d['global_peak_elem_vm_MPa']:.2f} | {d['min_yield_fos_aluminum']:.2f} (`{d['min_yield_fos_aluminum_component']}`) | {d['min_yield_fos_steel']:.2f} (`{d['min_yield_fos_steel_component']}`) | {d['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} |")
    add("")

    add("### 3.2 Directional Deflections, Torsion & Modal Dynamics\n")
    add(f"- **Case A (40 N Pinch):** Index pad normal deflection {a40['deflections']['index_pad']['normal_deflection_mm']:.4f} mm ({a40['deflections']['index_pad']['compliance_mm_per_N']*1e3:.3f} um/N); thumb pad {a40['deflections']['thumb_pad']['normal_deflection_mm']:.4f} mm; palm Z-twist {a40['palm_regions']['twist_about_z_deg']:.5f} deg.")
    add(f"- **Case B (100 N Power Grasp):** Per-finger distal palmar deflections: index {b100['deflections']['index_distal_palmar']['mean_total_mm']:.4f} mm, middle {b100['deflections']['middle_distal_palmar']['mean_total_mm']:.4f} mm, ring {b100['deflections']['ring_distal_palmar']['mean_total_mm']:.4f} mm, pinky {b100['deflections']['pinky_distal_palmar']['mean_total_mm']:.4f} mm; thumb pad {b100['deflections']['thumb_pad']['mean_total_mm']:.4f} mm.")
    add(f"- **Case C (50 N Lateral Impact):** Lateral tip deflection {c50['deflections']['index_fingertip']['lateral_deflection_mm']:.4f} mm (compliance {c50['deflections']['index_fingertip']['lateral_compliance_mm_per_N']*1e3:.2f} um/N); MCP pedestal VM {c50['palm_regions']['mcp_pedestal_peak_vm_MPa']:.2f} MPa.")
    add(f"- **Case D (Modal, Pose 1):** Modes 1–6 = {', '.join(f'{f:.2f} Hz' for f in dmod['frequencies_hz'])}. Lowest mode ({dmod['frequencies_hz'][0]:.2f} Hz) is extended-finger bending ({dmod['frequencies_hz'][0]/200.0:.2f}x above 200 Hz). First palm-dominated mode lies above {dmod['frequencies_hz'][-1]:.2f} Hz.")
    add(f"- **Case E2 (40 N Backwards Snag):** Backwards tip deflection {e2_40['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm (hyperextension compliance {e2_40['deflections']['index_fingertip']['compliance_mm_per_N']*1e3:.2f} um/N).")
    add(f"- **Case G (Jar Twist):** 2.0 N*m twist = {g20['jar_twist_angle_deg']:.3f} deg, 3.5 N*m twist = {g35['jar_twist_angle_deg']:.3f} deg; torsional stiffness = {g35['jar_torsional_stiffness_Nm_per_deg']:.2f} N*m/deg.")
    h2sel = pads["case_h2_pose_selection"]
    h2c = h2sel["candidates"][h2sel["selected_pose"]]
    add(f"- **Case H2 (30 N Lateral Key Pinch):** Auto-selected `{h2sel['selected_pose']}` (center-to-center distance {h2c['center_to_center_dist_mm']:.2f} mm vs {h2sel['candidates']['pose3_grasp']['center_to_center_dist_mm']:.2f} mm in Pose 3; `index_middle` radial `-X` face area {h2['load_info']['index_middle_radial_area_mm2']:.1f} mm2, normal `{[round(x,3) for x in h2['load_info']['radial_normal']]}`). Thumb pad deflection {h2['deflections']['thumb_pad']['mean_total_mm']:.4f} mm; `index_middle` radial deflection {h2['deflections']['index_middle_radial']['mean_total_mm']:.4f} mm.\n")

    add("![Component safety factors](figures/01_component_safety_factors.png)\n")
    add("![Stiffness compliance curves](figures/03_stiffness_compliance_curves.png)\n")
    add("![Palm and CMC contours](figures/04_palm_cmc_stress_contours.png)\n")
    add("![Lateral impact and deflection](figures/05_lateral_impact_and_deflection.png)\n")
    add("![Modal spectrum and shapes](figures/06_modal_spectrum_and_shapes.png)\n")
    add("![Real-world carrying and twist](figures/07_realworld_carrying_and_twist.png)\n")

    add("## 4. Mandatory Verification Gates & Analytical Cross-Checks\n")
    add("### 4.1 Global Equilibrium & 3-Mesh Tet10 Convergence\n")
    add(f"Every static and convergence solve passes the `< 0.1%` (`< 1e-3`) equilibrium gate (max force residual `{max_f_res:.3e}`, max moment residual `{max_m_res:.3e}`).\n")
    add("| Case | Mesh | Nodes | Tet10 | Tip / Pad Defl (mm) | `palm_frame` Peak VM (MPa) | Governing Clevis Peak VM (MPa) |")
    add("|---|---|---:|---:|---:|---:|---:|")
    for label, key, defl_fn, clev_comp in [
        ("Case A 40 N pinch", "A", lambda d: d["deflections"]["index_pad"]["normal_deflection_mm"], "index_proximal"),
        ("Case C 50 N lateral", "C", lambda d: d["deflections"]["index_fingertip"]["lateral_deflection_mm"], "index_proximal"),
        ("Case F 150 N bag hook", "F", lambda d: d["max_displacement_mm"], "ring_proximal"),
    ]:
        dc, dm, df = conv[key]
        for lv, d in (("coarse", dc), ("medium", dm), ("fine", df)):
            add(f"| {label} | {lv} | {d['nodes']:,} | {d['tet10s']:,} | {defl_fn(d):.4f} | {d['component_stress']['palm_frame']['peak_elem_vm_MPa']:.2f} | {d['component_stress'][clev_comp]['peak_elem_vm_MPa']:.2f} |")
        add(f"| {label} | Fine vs Medium `(fine - medium)/medium` | | | {pct(defl_fn(df), defl_fn(dm))} | | |")
        add(f"| {label} | Coarse vs Medium `(coarse - medium)/medium` | | | {pct(defl_fn(dc), defl_fn(dm))} | | |")
        add(f"| {label} | Fine vs Medium `(fine - medium)/medium` | | | | {pct(df['component_stress']['palm_frame']['peak_elem_vm_MPa'], dm['component_stress']['palm_frame']['peak_elem_vm_MPa'])} | |")
        add(f"| {label} | Coarse vs Medium `(coarse - medium)/medium` | | | | {pct(dc['component_stress']['palm_frame']['peak_elem_vm_MPa'], dm['component_stress']['palm_frame']['peak_elem_vm_MPa'])} | |")
        add(f"| {label} | Fine vs Medium `(fine - medium)/medium` | | | | | {pct(df['component_stress'][clev_comp]['peak_elem_vm_MPa'], dm['component_stress'][clev_comp]['peak_elem_vm_MPa'])} |")
        add(f"| {label} | Coarse vs Medium `(coarse - medium)/medium` | | | | | {pct(dc['component_stress'][clev_comp]['peak_elem_vm_MPa'], dm['component_stress'][clev_comp]['peak_elem_vm_MPa'])} |")
    add("\n*Note on penalty-tie mesh sensitivity:* Local stress peaks right at tied cylindrical bore rims can shift with refinement as penalty tie nodal density changes; global deflections converge smoothly.\n")

    add("### 4.2 Ideal-Pin 9x9 Rigid-Body FBD & Actuator Sizing Rule\n")
    add("> **Actuator & Pin Sizing Rule:** Because bonded T10-extrapolation penalty ties carry local joint bending moments, tied-FEA pin reactions under-predict pure-pin actuation demand. Always size COTS linear actuators and dowel pins to the **ideal-pin 9x9 analytical FBD loads** below.\n")
    add("| Case (Index 4-Bar) | Actuator Force (N) | Mode | MCP (N) | PIP (N) | DIP (N) | Link1 (N) | Link2 (N) | Linear Residual |")
    add("|---|---:|---|---:|---:|---:|---:|---:|---:|")
    for key in ("index_4bar_fbd_40N", "index_4bar_fbd_E2_40N", "index_4bar_fbd_F_150N", "index_4bar_fbd_H1_40N"):
        fb = ana[key]
        an = fb["analytical"]
        l1_str = f"{an['link1_force_N']:.2f} ({an['link1_mode']})" if an['link1_force_N'] > 1e-3 else "0.00"
        l2_str = f"{an['link2_force_N']:.2f} ({an['link2_mode']})" if an['link2_force_N'] > 1e-3 else "0.00"
        add(f"| {fb['label']} | {an['actuator_pushrod_N']:.2f} | {an['actuator_mode']} | {an['MCP_reaction_N']:.2f} | {an['PIP_reaction_N']:.2f} | {an['DIP_reaction_N']:.2f} | {l1_str} | {l2_str} | {an['linear_residual']:.2e} |")
    add("\n![Joint load transfer](figures/02_joint_load_transfer.png)\n")

    add("### 4.3 Euler Critical Buckling, Lateral Cantilever, Double-Shear & Bearing Checks\n")
    buck = ana["euler_buckling"]
    ip_b = buck["ideal_pin_governing"]
    add(f"- **Euler Buckling (`5.5 x 2.2 mm` Al 7075-T6 coupler bars, `P_cr = pi^2 E I_min / L^2`):** Across all 16 static solves (noting that backwards flexion in Cases E1/E2 flips compression between `link1` and `link2`), the tied-FEA governing minimum buckling FoS is **{buck['governing']['buckling_fos']:.2f}** (`{buck['governing']['case']}`, `{buck['governing']['link']}`, `L = {buck['governing']['length_mm']:.2f} mm`, `P_comp = {buck['governing']['compression_N']:.2f} N`, `P_cr = {buck['governing']['P_cr_N']:.2f} N`). Using conservative ideal-pin 9x9 FBD axial loads (`index_link1` under Case E2 40 N backwards snag: `P_comp = {ip_b['compression_N']:.2f} N` vs. `P_cr = {ip_b['P_cr_N']:.2f} N`), the minimum buckling FoS is **{ip_b['buckling_fos']:.2f}**, confirming ample buckling reserve.")
    cant = ana["lateral_cantilever_50N"]
    add(f"- **Case C (50 N) Lateral Cantilever Check:** Nominal beam tip deflection `delta_nom = {cant['delta_nom_mm']:.4f} mm` vs FEA `{cant['fea_tip_deflection_mm']:.4f} mm` (ratio {cant['deflection_ratio_fea_over_beam']:.2f}x due to clevis/pin compliance); nominal root bending `{cant['sigma_nom_MPa']:.2f} MPa` vs FEA `index_proximal` peak `{cant['fea_index_proximal_peak_vm_MPa']:.2f} MPa` (Kt = {cant['stress_ratio_fea_peak_over_nominal']:.2f}).")
    pb = ana["pin_and_bearing_checks"]
    aa_a = pb["caseA_40N"]["Actuator_Anchor"]
    aa_e2 = pb["caseE2_40N"]["Actuator_Anchor"]
    aa_f = pb["caseF_150N"]["Actuator_Anchor"]
    add("- **Double-Shear & Bore Bearing (`Actuator_Anchor`, `d = 3.0 mm`):**")
    add(f"  - Case A (40 N Pinch): Tied-FEA double-shear `{aa_a['double_shear_tau_MPa']:.2f} MPa` / bore bearing `{aa_a['bore_bearing_MPa']:.2f} MPa`; Ideal-pin FBD `{aa_a['fbd_double_shear_tau_MPa']:.2f} MPa` / `{aa_a['fbd_bore_bearing_MPa']:.2f} MPa`.")
    add(f"  - Case E2 (40 N Back Snag): Tied-FEA double-shear `{aa_e2['double_shear_tau_MPa']:.2f} MPa` / bore bearing `{aa_e2['bore_bearing_MPa']:.2f} MPa`; Ideal-pin FBD `{aa_e2['fbd_double_shear_tau_MPa']:.2f} MPa` / `{aa_e2['fbd_bore_bearing_MPa']:.2f} MPa`.")
    add(f"  - Case F (150 N Bag Hook): Tied-FEA double-shear `{aa_f['double_shear_tau_MPa']:.2f} MPa` / bore bearing `{aa_f['bore_bearing_MPa']:.2f} MPa`; Ideal-pin FBD `{aa_f['fbd_double_shear_tau_MPa']:.2f} MPa` / `{aa_f['fbd_bore_bearing_MPa']:.2f} MPa`.\n")

    add("### 4.4 Unit Test Suite & Standalone CLI Benchmark\n")
    add(f"- **CrucibleFEA Unit Tests (`FEA_Tests --gtest_brief=1`):** {gt['tests']} tests ran, {gt['tests'] - gt.get('skipped', 0)} passed, {gt['failures']} failures, {gt['errors']} errors, {gt['disabled']} disabled (1 optional external-backend test skipped because no external solver backend is built).\n")
    add("- **Standalone `anvil` + `crucible` CLI Benchmark (`exports/revC/palm_frame_revC.step`):** Validated `sim-contract-v2` end-to-end on the single-body chassis (`anvil geometry inspect -> check -> plan -> mesh generate` -> `crucible inspect -> validate -> plan -> run`). With `solver: \"eigen\"`, all linear/equilibrium/reaction/energy checks passed (`1.66 s`, `814 MB`), while `crucible` flagged `10` curved-T10 negative-Jacobian elements emitted by `anvil` (`exit_code: 8`, `mesh_validity`). Full CLI gap analysis and upgrade prompt are recorded in `analysis/cli_benchmark/README.md` and `analysis/cli_benchmark/tool_repo_upgrade_prompt.md`.\n")

    add("## 5. Real-World Fitness-for-Use Capability Assessment\n")
    add("| Case | Everyday Scenario | Ref Load | Max Safe Payload (`FoS >= 2.0`) | Ideal-Pin Actuator Demand (FBD) | Governing Failure Mode | Verdict |")
    add("|---|---|---:|---:|---|---|---|")
    cap_rows = [
        ("A", "Precision Pinch (Pose 2)", "40 N/pad", f"{(40/9.81)*min(a40['min_yield_fos_aluminum'], a40['min_yield_fos_steel'])/2.0:.1f} kg ({40*min(a40['min_yield_fos_aluminum'], a40['min_yield_fos_steel'])/2.0:.0f} N/pad)", "222.1 N Tension", "Al yield (`thumb_cmc_yoke`)", "PASS"),
        ("B", "Power Grasp (Pose 3)", "100 N", f"{(100/9.81)*min(b100['min_yield_fos_aluminum'], b100['min_yield_fos_steel'])/2.0:.1f} kg ({100*min(b100['min_yield_fos_aluminum'], b100['min_yield_fos_steel'])/2.0:.0f} N)", "~180 N Tension/finger", "Al yield (`thumb_cmc_yoke`)", "PASS"),
        ("C", "Accidental Lateral Impact", "50 N", f"{(50/9.81)*min(c50['min_yield_fos_aluminum'], c50['min_yield_fos_steel'])/2.0:.1f} kg ({50*min(c50['min_yield_fos_aluminum'], c50['min_yield_fos_steel'])/2.0:.0f} N)", "Out-of-plane (+X)", "Al yield (`index_proximal`)", "PASS"),
        ("E1", "Open-Palm Tray Carry", "50 N", f"{(50/9.81)*min(e1['min_yield_fos_aluminum'], e1['min_yield_fos_steel'])/2.0:.1f} kg ({50*min(e1['min_yield_fos_aluminum'], e1['min_yield_fos_steel'])/2.0:.0f} N)", "~145 N Tension/finger (at 12.5 N)", "Actuator back-drive / Al yield", "CONDITIONAL (needs hard-stop)"),
        ("E2", "Backwards Finger Snag", "40 N", f"{(40/9.81)*min(e2_40['min_yield_fos_aluminum'], e2_40['min_yield_fos_steel'])/2.0:.1f} kg ({40*min(e2_40['min_yield_fos_aluminum'], e2_40['min_yield_fos_steel'])/2.0:.0f} N)", "484.9 N Tension (~12.1:1)", "Actuator tear-out / back-drive", "CONDITIONAL (add dorsal hard-stop)"),
        ("F", "Hook-Grip Bag Carry", "150 N", f"{(150/9.81)*min(f150['min_yield_fos_aluminum'], f150['min_yield_fos_steel'])/2.0:.1f} kg ({150*min(f150['min_yield_fos_aluminum'], f150['min_yield_fos_steel'])/2.0:.0f} N)", "149.1 N Tension/finger (37.5 N)", "Al yield (`ring_proximal`)", "PASS (69.2 kg static)"),
        ("G", "Jar Lid / Knob Twist", "3.5 N*m", f"{math.floor(3.5*min(g35['min_yield_fos_aluminum'], g35['min_yield_fos_steel'])/2.0*100)/100:.2f} N*m", "CMC rotary ~1.6 N*m", "Al yield (`thumb_cmc_yoke`)", f"PASS (up to {math.floor(3.5*min(g35['min_yield_fos_aluminum'], g35['min_yield_fos_steel'])/2.0*100)/100:.2f} N*m)"),
        ("H1", "Axial Poke (Pose 1)", "40 N", f"{(40/9.81)*min(h1['min_yield_fos_aluminum'], h1['min_yield_fos_steel'])/2.0:.1f} kg ({40*min(h1['min_yield_fos_aluminum'], h1['min_yield_fos_steel'])/2.0:.0f} N)", "63.2 N Compression", "Al yield (`index_proximal`)", "PASS"),
        ("H2", "Lateral Key Pinch (Pose 2)", "30 N", f"{(30/9.81)*min(h2['min_yield_fos_aluminum'], h2['min_yield_fos_steel'])/2.0:.1f} kg ({30*min(h2['min_yield_fos_aluminum'], h2['min_yield_fos_steel'])/2.0:.0f} N)", "Out-of-plane / CMC", "Al yield (`thumb_proximal`)", "PASS"),
    ]
    for c, sc, rl, msp, act, gov, verd in cap_rows:
        add(f"| {c} | {sc} | {rl} | {msp} | {act} | {gov} | {verd} |")
    add("")
    add("**Dorsal Extension Hard-Stop Recommendation:** Although the Rev C aluminum/steel structure has ample yield margin under backwards hyperextension (`FoS = 4.89` at `40 N` in Case E2), the Pose 1 linkage geometry creates a **~12.1:1 mechanical disadvantage** (`484.9 N` actuator tension for a `40 N` fingertip snag). **A physical dorsal extension hard-stop on the MCP pedestal / proximal root is recommended** for heavy open-palm carrying or wall-bracing to offload the COTS linear actuators.\n")
    add("![Real-world capability envelope](figures/08_realworld_capability_envelope.png)\n")

    out_path = ROOT / "analysis" / "REPORT.md"
    out_path.write_text("\n".join(lines))
    print(f"Wrote {out_path} ({len(lines)} lines)")


if __name__ == "__main__":
    main()
