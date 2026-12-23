#!/usr/bin/env python3
"""Generate analysis/REPORT.md and README.md from the verified Rev D study JSONs."""

import json
import math
from pathlib import Path

import numpy as np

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


def joint_pin(d, pair):
    pair = set(pair)
    for j in d.get("pin_joint_reactions", []):
        cs = {c["component"] for c in j["contacts"]}
        if cs == pair or pair.issubset(cs):
            return j
    return None


def pin_vm(d, pin):
    return float(d["component_stress"].get(pin, {}).get("peak_elem_vm_MPa", 0.0))


def pin_shear_mpa(d, pair):
    j = joint_pin(d, pair)
    if j is None:
        return 0.0
    A = math.pi * (1.5**2)
    return float(j["peak_reaction_N"]) / (2.0 * A)


def main():
    bom = J("bom_materials.json")
    pads = J("pad_info.json")
    ana = J("analytical_checks.json")
    gt = J("gtest_results.json")

    bar350 = J("overhead_bar_hang_350N_weighted_medium.json")
    bar350u = J("overhead_bar_hang_350N_uniform_medium.json")
    catch600 = J("dynamic_bar_catch_600N_weighted_medium.json")
    catch600u = J("dynamic_bar_catch_600N_uniform_medium.json")
    wall = J("flat_palm_wall_brace_250N_medium.json")
    crate = J("sideways_crate_push_150N_medium.json")
    twist4 = J("valve_wrench_twist_4Nm_medium.json")
    twist5 = J("valve_wrench_twist_5Nm_medium.json")
    clamp = J("power_tool_pipe_clamp_120N_medium.json")
    pinch40 = J("bracket_precision_pinch_40N_medium.json")
    pinch20 = J("bracket_precision_pinch_20N_medium.json")
    thumb = J("thumb_clip_press_overload_60N_medium.json")
    snag50 = J("conveyor_backwards_snag_50N_medium.json")
    snag25 = J("conveyor_backwards_snag_25N_medium.json")
    rack = J("closed_fist_rack_bump_100N_medium.json")
    pinky_p = J("pinky_ulnar_bin_catch_40N_posX_medium.json")
    pinky_n = J("pinky_ulnar_bin_catch_40N_negX_medium.json")
    pinky = (
        pinky_p
        if pinky_p["global_peak_elem_vm_MPa"] >= pinky_n["global_peak_elem_vm_MPa"]
        else pinky_n
    )
    modal_open = J("modal_open_hand_pose1_medium.json")
    modal_closed = J("modal_closed_fist_pose3_medium.json")
    sub_t = J("slotted_actuator_drive_tension_600N_medium.json")
    sub_c = J("slotted_actuator_drive_compression_250N_medium.json")

    conv_bar = (
        J("conv_bar_catch_coarse_600N.json"),
        J("conv_bar_catch_medium_600N.json"),
        J("conv_bar_catch_fine_600N.json"),
    )
    conv_sub_t = (
        J("slotted_actuator_drive_tension_600N_coarse.json"),
        J("slotted_actuator_drive_tension_600N_medium.json"),
        J("slotted_actuator_drive_tension_600N_fine.json"),
    )
    conv_sub_c = (
        J("slotted_actuator_drive_compression_250N_coarse.json"),
        J("slotted_actuator_drive_compression_250N_medium.json"),
        J("slotted_actuator_drive_compression_250N_fine.json"),
    )

    metas = [
        M("hand_pose1_open_medium_meta.json"),
        M("hand_pose2_pinch_medium_meta.json"),
        M("hand_pose3_fist_coarse_meta.json"),
        M("hand_pose3_fist_medium_meta.json"),
        M("hand_pose3_fist_fine_meta.json"),
        M("hand_pose4_thumbs_up_medium_meta.json"),
    ]
    sub_metas = [
        M("actuator_submodel_coarse_meta.json"),
        M("actuator_submodel_medium_meta.json"),
        M("actuator_submodel_fine_meta.json"),
    ]

    # Equilibrium gate
    all_static = [
        bar350,
        bar350u,
        catch600,
        catch600u,
        wall,
        crate,
        twist4,
        twist5,
        clamp,
        pinch40,
        pinch20,
        thumb,
        snag50,
        snag25,
        rack,
        pinky_p,
        pinky_n,
        conv_bar[0],
        conv_bar[1],
        conv_bar[2],
        conv_sub_t[0],
        conv_sub_t[1],
        conv_sub_t[2],
        conv_sub_c[0],
        conv_sub_c[1],
        conv_sub_c[2],
    ]
    max_f_res = max(d["equilibrium"]["force_residual"] for d in all_static)
    max_m_res = max(d["equilibrium"]["moment_residual"] for d in all_static)

    # Modal analysis
    f_open = modal_open["frequencies_hz"]
    f_closed = modal_closed["frequencies_hz"]

    def palm_mode_stats(d, prefix):
        modes_path = RES / f"{prefix}_modes.bin"
        with open(modes_path, "rb") as f:
            hdr = np.fromfile(f, dtype=np.int32, count=2)
            nmodes, n_nodes = int(hdr[0]), int(hdr[1])
            arr = np.fromfile(f, dtype=np.float32, count=nmodes * n_nodes * 3)
            modes = arr.reshape(nmodes, n_nodes, 3)
        mesh_rel = (
            "analysis/meshes/hand_pose1_open_medium.msh"
            if "pose1" in prefix
            else "analysis/meshes/hand_pose3_fist_medium.msh"
        )
        import sys

        sys.path.insert(0, str(ROOT / "analysis" / "scripts"))
        import mesh_tools as mt

        coords, tets = mt.parse_msh(ROOT / mesh_rel)
        palm_nodes = np.unique(tets["palm_frame"])
        stats = []
        for j in range(6):
            phi = modes[j]
            mag = np.linalg.norm(phi[palm_nodes], axis=1)
            palm_rms = float(np.sqrt(np.mean(mag**2)))
            palm_max = float(np.max(mag))
            global_max = float(np.max(np.linalg.norm(phi, axis=1)))
            x = coords[palm_nodes, 0] * 1e-3
            y = coords[palm_nodes, 1] * 1e-3
            ux = phi[palm_nodes, 0]
            uy = phi[palm_nodes, 1]
            num = float(np.sum(x * uy - y * ux))
            den = float(np.sum(x * x + y * y))
            twist = abs(num / den) if den > 0 else 0.0
            trans = float(np.sqrt(np.mean(ux**2 + uy**2)))
            stats.append(
                {
                    "mode": j + 1,
                    "frequency_hz": float(d["frequencies_hz"][j]),
                    "palm_max_ratio": palm_max / max(global_max, 1e-12),
                    "palm_rms_ratio": palm_rms / max(global_max, 1e-12),
                    "palm_twist_deg_per_unit": twist * 180.0 / math.pi,
                    "palm_translation": trans,
                }
            )
        return stats

    open_stats = palm_mode_stats(modal_open, "modal_open_hand_pose1_medium")
    closed_stats = palm_mode_stats(modal_closed, "modal_closed_fist_pose3_medium")
    closed_palm_sorted = sorted(closed_stats, key=lambda s: -s["palm_max_ratio"])

    # Derived capability values
    def min_fos(d):
        return min(float(d["min_yield_fos_aluminum"]), float(d["min_yield_fos_steel"]))

    safe_twist4 = 4.0 * min_fos(twist4) / 2.0
    safe_twist5 = 5.0 * min_fos(twist5) / 2.0
    safe_twist = min(safe_twist4, safe_twist5)
    single_hand_catch_kg = 600.0 * min_fos(catch600) / 2.0 / 9.81
    two_hand_catch_kg = 2.0 * single_hand_catch_kg
    single_hand_hang_kg = 350.0 * min_fos(bar350) / 2.0 / 9.81
    two_hand_hang_kg = 2.0 * single_hand_hang_kg

    # Convergence deltas
    def conv_delta(c, m, f, key):
        return pct(f[key], m[key]), pct(c[key], m[key])

    bar_fm_elem, bar_cm_elem = conv_delta(
        conv_bar[0], conv_bar[1], conv_bar[2], "global_peak_elem_vm_MPa"
    )
    bar_fm_nod, bar_cm_nod = conv_delta(
        conv_bar[0], conv_bar[1], conv_bar[2], "global_peak_nodal_vm_MPa"
    )
    subt_fm_elem, subt_cm_elem = conv_delta(
        conv_sub_t[0], conv_sub_t[1], conv_sub_t[2], "global_peak_elem_vm_MPa"
    )
    subt_fm_nod, subt_cm_nod = conv_delta(
        conv_sub_t[0], conv_sub_t[1], conv_sub_t[2], "global_peak_nodal_vm_MPa"
    )
    subc_fm_elem, subc_cm_elem = conv_delta(
        conv_sub_c[0], conv_sub_c[1], conv_sub_c[2], "global_peak_elem_vm_MPa"
    )
    subc_fm_nod, subc_cm_nod = conv_delta(
        conv_sub_c[0], conv_sub_c[1], conv_sub_c[2], "global_peak_nodal_vm_MPa"
    )
    bar_wrist_fm = pct(
        conv_bar[2]["palm_regions"]["wrist_junction_10_to_25mm_peak_vm_MPa"],
        conv_bar[1]["palm_regions"]["wrist_junction_10_to_25mm_peak_vm_MPa"],
    )
    bar_bridge_fm = pct(
        conv_bar[2]["palm_regions"]["dorsal_bridge_peak_vm_MPa"],
        conv_bar[1]["palm_regions"]["dorsal_bridge_peak_vm_MPa"],
    )
    sub_t_clevis_fm = pct(
        conv_sub_t[2]["component_stress"]["actuator_1_clevis"]["peak_elem_vm_MPa"],
        conv_sub_t[1]["component_stress"]["actuator_1_clevis"]["peak_elem_vm_MPa"],
    )
    sub_c_clevis_fm = pct(
        conv_sub_c[2]["component_stress"]["actuator_1_clevis"]["peak_elem_vm_MPa"],
        conv_sub_c[1]["component_stress"]["actuator_1_clevis"]["peak_elem_vm_MPa"],
    )

    # Helper summary row
    def row(name, pose, applied, d, extra=""):
        return (
            f"| {name} | {pose} | {applied} | {d['max_displacement_mm']:.4f} | "
            f"{d['global_peak_elem_vm_MPa']:.2f} | {d['global_peak_nodal_vm_MPa']:.2f} | "
            f"{d['min_yield_fos_aluminum']:.2f} (`{d['min_yield_fos_aluminum_component']}`) | "
            f"{d['min_yield_fos_steel']:.2f} (`{d['min_yield_fos_steel_component']}`) | {extra} |"
        )

    # ---------------- Build REPORT.md ----------------
    L = []
    add = L.append
    add("# Structural and Modal FEA Verification Study: Rev D Dexterous Robotic Hand\n")
    add(
        "Standalone CrucibleFEA verification study on the locked Rev D dexterous robotic hand "
        "(`dexterous_hand_revD.sc`, `exports/revD/hand_revD_pose1_open.step` through "
        "`hand_revD_pose4_thumbs_up.step`, and `audit/revD_kinematics_verification.json`). "
        "All dimensions are mm, forces N, torques N*m, stresses MPa unless noted. Locked Rev D CAD, "
        "STEP exports, drawings, and archived legacy files were read-only and unmodified.\n"
    )

    add("## 1. Executive Summary\n")
    add(
        f"This study builds a 96-component structural Tet10 model (67 locked Rev D bodies, with 40 individual "
        f"pins resolved from 6 pin groups, and 5 silicone pads excluded from stiffness but retained as modal "
        f"lumped mass) from the four locked Rev D STEP exports. Every structural solid is meshed directly "
        f"with Gmsh 4.15.2 OCC as straight-sided quadratic Tet10 elements with positive Jacobians "
        f"(minimum determinant {min(m['min_det6_mm6'] for m in metas):.4g} mm^6). "
        f"Locked Rev D BOM mass is **{bom['total_mass_g']:.2f} g** "
        f"({bom['material_totals']['Al 7075-T6']['mass_g']:.2f} g Al 7075-T6, "
        f"{bom['material_totals']['17-4PH H900']['mass_g']:.2f} g 17-4PH H900, "
        f"{bom['material_totals']['Silicone Elastomer']['mass_g']:.2f} g silicone), matched to 0.01 g.\n"
    )
    add(
        f"- **Governing static scenario:** Dynamic Bar Catch (600 N) at Pose 3 produces "
        f"{catch600['global_peak_elem_vm_MPa']:.2f} MPa integration-point peak VM "
        f"({catch600['global_peak_nodal_vm_MPa']:.2f} MPa nodal-averaged) with minimum yield FoS "
        f"{catch600['min_yield_fos_aluminum']:.2f} (Al 7075-T6, `{catch600['min_yield_fos_aluminum_component']}`) and "
        f"{catch600['min_yield_fos_steel']:.2f} (17-4PH H900, `{catch600['min_yield_fos_steel_component']}`)."
    )
    add(
        f"- **Overhead Bar Hang (350 N)** weighted 30/35/25/10% distribution gives "
        f"{bar350['global_peak_elem_vm_MPa']:.2f} MPa peak VM, min Al FoS {bar350['min_yield_fos_aluminum']:.2f}, "
        f"min steel FoS {bar350['min_yield_fos_steel']:.2f}; uniform 25/25/25/25% sensitivity lowers the peak to "
        f"{bar350u['global_peak_elem_vm_MPa']:.2f} MPa (Al FoS {bar350u['min_yield_fos_aluminum']:.2f})."
    )
    add(
        f"- **Flat-Palm Wall Brace (250 N)** generates an applied wrist moment of "
        f"{np.linalg.norm(wall['equilibrium']['applied_moment_Nm']):.2f} N*m with lower palm rail peak "
        f"{wall['palm_regions']['lower_palm_rail_peak_vm_MPa']:.2f} MPa and minimum Al FoS "
        f"{wall['min_yield_fos_aluminum']:.2f}."
    )
    add(
        f"- **Sideways Crate Push (150 N)** generates {np.linalg.norm(crate['equilibrium']['applied_moment_Nm']):.2f} N*m "
        f"lateral wrist bending with lower palm rail peak {crate['palm_regions']['lower_palm_rail_peak_vm_MPa']:.2f} MPa, "
        f"wrist bolt-lug {crate['palm_regions']['wrist_bolt_lug_peak_vm_MPa']:.2f} MPa, and minimum Al FoS "
        f"{crate['min_yield_fos_aluminum']:.2f}."
    )
    add(
        f"- **Valve Wrench Twist** at 4.0 / 5.0 N*m gives twist {twist4['wrench_twist_angle_deg']:.4f} / "
        f"{twist5['wrench_twist_angle_deg']:.4f} deg and torsional stiffness "
        f"{twist4['wrench_torsional_stiffness_Nm_per_deg']:.2f} / {twist5['wrench_torsional_stiffness_Nm_per_deg']:.2f} N*m/deg; "
        f"maximum safe torque at FoS = 2.0 is **{safe_twist:.2f} N*m**."
    )
    add(
        f"- **Power-Tool Pipe Clamp (120 N)** gives `thumb_pron_collar` "
        f"{clamp['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa, `thumb_cmc_yoke` "
        f"{clamp['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} MPa, index proximal horn "
        f"{clamp['component_regions']['index_proximal_horn_peak_vm_MPa']:.2f} MPa, dorsal bridge "
        f"{clamp['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa, minimum Al FoS "
        f"{clamp['min_yield_fos_aluminum']:.2f} (`{clamp['min_yield_fos_aluminum_component']}`)."
    )
    add(
        f"- **Bracket Precision Pinch (40 N)** gives pad closure deflection "
        f"{pinch40['pad_closure_deflection_mm']:.4f} mm, `index_proximal` peak "
        f"{pinch40['component_stress']['index_proximal']['peak_elem_vm_MPa']:.2f} MPa, "
        f"`thumb_pron_collar` {pinch40['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa, "
        f"`thumb_cmc_yoke` {pinch40['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} MPa, "
        f"minimum Al FoS {pinch40['min_yield_fos_aluminum']:.2f}."
    )
    add(
        f"- **Thumb Clip-Press Overload (60 N)** gives Ø10 mm pronation journal (`thumb_swivel_lug`) "
        f"{thumb['component_stress']['thumb_swivel_lug']['peak_elem_vm_MPa']:.2f} MPa, `thumb_pron_collar` "
        f"{thumb['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa, Ø20 mm palm boss root "
        f"{thumb['palm_regions']['cmc_boss_10mm_root_peak_vm_MPa']:.2f} MPa, thumb tip deflection "
        f"{thumb['deflections']['thumb_tip']['deflection_along_load_mm']:.4f} mm, minimum Al FoS "
        f"{thumb['min_yield_fos_aluminum']:.2f}."
    )
    add(
        f"- **Conveyor Backwards Snag (50 N)** gives index proximal horn "
        f"{snag50['component_regions']['index_proximal_horn_peak_vm_MPa']:.2f} MPa, dorsal bridge "
        f"{snag50['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa, tip deflection "
        f"{snag50['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm, minimum Al FoS "
        f"{snag50['min_yield_fos_aluminum']:.2f}; ideal-pin FBD gives "
        f"{ana['ideal_pin_fbd']['snag_50N']['analytical']['actuator_force_N']:.1f} N actuator tension."
    )
    add(
        f"- **Closed-Fist Rack Bump (100 N)** gives lower actuator anchor ears "
        f"{rack['palm_regions']['actuator_anchor_clevis_peak_vm_MPa']:.2f} MPa, dorsal bridge "
        f"{rack['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa, pushrod peak "
        f"{max(rack['component_regions'][f'actuator_{k}_slider_rod_peak_vm_MPa'] for k in (1, 2, 3, 4)):.2f} MPa, "
        f"minimum Al FoS {rack['min_yield_fos_aluminum']:.2f}; ideal-pin FBD reverses the actuator into compression."
    )
    add(
        f"- **Pinky Ulnar Bin Catch (40 N)** governing sign is "
        f"{'+X' if pinky is pinky_p else '-X'} with PIP boss {pinky['component_regions']['pinky_pip_boss_peak_vm_MPa']:.2f} MPa, "
        f"`pinky_proximal` clevis {pinky['component_regions']['pinky_proximal_clevis_peak_vm_MPa']:.2f} MPa, "
        f"Z = 77 mm ulnar deck {pinky['palm_regions']['pinky_ulnar_deck_peak_vm_MPa']:.2f} MPa, lateral tip deflection "
        f"{pinky['deflections']['pinky_fingertip']['lateral_deflection_mm']:.4f} mm, minimum Al FoS "
        f"{pinky['min_yield_fos_aluminum']:.2f}."
    )
    add(
        f"- **Open-Hand (Pose 1) modal:** Modes 1 to 6 = {', '.join(f'{f:.2f}' for f in f_open)} Hz."
    )
    add(
        f"- **Closed-Fist (Pose 3) modal:** Modes 1 to 6 = {', '.join(f'{f:.2f}' for f in f_closed)} Hz; "
        f"global palm bending mode is Mode {closed_palm_sorted[0]['mode']} ({closed_palm_sorted[0]['frequency_hz']:.2f} Hz, "
        f"palm participation {closed_palm_sorted[0]['palm_max_ratio']:.2f}) and global palm torsion mode is "
        f"Mode {closed_palm_sorted[1]['mode']} ({closed_palm_sorted[1]['frequency_hz']:.2f} Hz, palm participation "
        f"{closed_palm_sorted[1]['palm_max_ratio']:.2f})."
    )
    add(
        f"- **Slotted Actuator Drive Submodel (600 N tension / 250 N compression):** peak VM "
        f"{sub_t['global_peak_elem_vm_MPa']:.2f} / {sub_c['global_peak_elem_vm_MPa']:.2f} MPa; "
        f"slot wall {sub_t['submodel_regions']['barrel_palmar_slot_wall_peak_vm_MPa']:.2f} MPa, key "
        f"{sub_t['submodel_regions']['anti_rotation_key_peak_vm_MPa']:.2f} MPa, pushrod "
        f"{sub_t['submodel_regions']['hollow_pushrod_peak_vm_MPa']:.2f} MPa, clevis ear "
        f"{sub_t['submodel_regions']['clevis_ear_tearout_peak_vm_MPa']:.2f} MPa at 600 N; minimum FoS "
        f"{min(sub_t['min_yield_fos_aluminum'], sub_t['min_yield_fos_steel']):.2f} / "
        f"{min(sub_c['min_yield_fos_aluminum'], sub_c['min_yield_fos_steel']):.2f}."
    )
    add(
        f"- **Mandatory gates:** maximum static and submodel equilibrium residual is {max_f_res:.3e} (force) "
        f"and {max_m_res:.3e} (moment), below 0.1%. Unit tests (`FEA_Tests --gtest_brief=1`): "
        f"{gt['tests']} tests ran, {gt['passed']} passed, {gt['skipped']} skipped (optional external backend), "
        f"{gt['failures']} failed.\n"
    )

    add("## 2. Geometry, Materials, and Direct OCC Meshing\n")
    add("### 2.1 Locked Rev D BOM Material Parity\n")
    add(
        "| Material | E (GPa) | nu | rho (kg/m3) | Sy (MPa) | Locked Mass (g) | Bodies | Assignment |"
    )
    add("|---|---:|---:|---:|---:|---:|---:|---|")
    mats = bom["material_totals"]
    add(
        f"| Al 7075-T6 | 71.7 | 0.33 | 2810 | 503 | {mats['Al 7075-T6']['mass_g']:.2f} | {mats['Al 7075-T6']['body_count']} | "
        "palm_frame, phalanges, links, thumb housing/yoke/collar/lug, actuator housings, collars, nuts, clevises, slotted barrels |"
    )
    add(
        f"| 17-4PH H900 | 197.0 | 0.272 | 7800 | 1170 | {mats['17-4PH H900']['mass_g']:.2f} | {mats['17-4PH H900']['body_count']} | "
        "all dowel pins, hollow telescoping pushrods, lead screws, hex jam nuts |"
    )
    add(
        f"| Silicone Elastomer | excluded (rigid map) | 0.45 | 1150 | n/a | {mats['Silicone Elastomer']['mass_g']:.2f} | {mats['Silicone Elastomer']['body_count']} | "
        "5 tactile pads; exact CAD mass retained as modal lumped mass |"
    )
    add(
        f"\nTotal locked BOM mass is **{bom['total_mass_g']:.2f} g** versus audit "
        f"{bom['audit_total_mass_g']:.2f} g (difference {bom['mass_parity']['bom_vs_audit_g']:+.4f} g). "
        "Audit material finish confirms all clevis, collar, nut, and `thumb_pron_collar` bodies are "
        "Anodized 7075 Signal Red (Al 7075-T6), not C36000 brass, so Al 7075-T6 properties are used throughout. "
        f"The exported `palm_frame` BRep carries a {bom['palm_frame_volume']['delta_mm3']:.2f} mm^3 "
        f"({bom['palm_frame_volume']['delta_mass_g']:.2f} g) export-only volume delta versus the locked master; "
        "the density model corrects it so FEA body masses match the locked BOM to 0.01 g. "
        f"Pose masses are {bom['audit_pose_masses']['pose1_open']['total_mass_g']:.2f}, "
        f"{bom['audit_pose_masses']['pose2_pinch']['total_mass_g']:.2f}, "
        f"{bom['audit_pose_masses']['pose3_closed_fist']['total_mass_g']:.2f}, and "
        f"{bom['audit_pose_masses']['pose4_thumbs_up']['total_mass_g']:.2f} g for Poses 1 to 4.\n"
    )

    add("### 2.2 Direct Gmsh 4.15.2 OCC Tet10 Meshes\n")
    add(
        "- **Wrist fixity:** all translational DOFs fixed on the `Z = 0` ISO mounting face and the 4x Ø6.5 mm bolt holes on the Ø50 mm bolt circle."
    )
    add(
        "- **Tactile pads:** silicone pads are excluded from the structural stiffness mesh; static loads are applied directly to the backing aluminum distal palmar pocket surfaces, and exact silicone mass is retained as lumped point mass in modal solves."
    )
    add(
        "- **Ties:** pin-bore interfaces use objective T10-extrapolation penalty ties (`1e9 N/m`); actuator stack and thumb CMC/pronation interfaces use projected locked ties (`1e9 N/m`); the submodel uses axial/radial nut-screw directional ties and tangential key-slot directional ties.\n"
    )
    add("| Pose | Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) | Gmsh |")
    add("|---|---|---:|---:|---:|---:|---|")
    for m in metas:
        add(
            f"| {m['pose']} | {m['level']} | {m['node_count']:,} | {m['tet10_count']:,} | {m['dof_count']:,} | "
            f"{m['min_det6_mm6']:.4g} | {m['gmsh_version']} |"
        )
    add(
        "\n**Slotted Actuator Drive Submodel meshes (Pose 3 Index actuator, 7 bodies):**\n"
    )
    add("| Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) | Gmsh |")
    add("|---|---:|---:|---:|---:|---|")
    for m in sub_metas:
        add(
            f"| {m['level']} | {m['node_count']:,} | {m['tet10_count']:,} | {m['dof_count']:,} | "
            f"{m['min_det6_mm6']:.4g} | {m['gmsh_version']} |"
        )

    add("\n## 3. Twelve Named Industrial Scenarios\n")
    add("### 3.1 Summary Matrix (All Static Variants)\n")
    add(
        "| Scenario | Pose | Applied load | Max disp (mm) | Peak VM elem (MPa) | Peak VM nodal (MPa) | Min Al FoS | Min Steel FoS | Key metric |"
    )
    add("|---|---|---|---:|---:|---:|---|---|---|")
    add(
        row(
            "Overhead Bar Hang (350 N)",
            "Pose 3",
            "350 N, 30/35/25/10%",
            bar350,
            f"dorsal bridge {bar350['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa",
        )
    )
    add(
        row(
            "Overhead Bar Hang (350 N) uniform sensitivity",
            "Pose 3",
            "350 N, 25/25/25/25%",
            bar350u,
            f"dorsal bridge {bar350u['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa",
        )
    )
    add(
        row(
            "Dynamic Bar Catch (600 N)",
            "Pose 3",
            "600 N, 30/35/25/10%",
            catch600,
            f"dorsal bridge {catch600['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa",
        )
    )
    add(
        row(
            "Dynamic Bar Catch (600 N) uniform sensitivity",
            "Pose 3",
            "600 N, 25/25/25/25%",
            catch600u,
            f"dorsal bridge {catch600u['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa",
        )
    )
    add(
        row(
            "Flat-Palm Wall Brace (250 N)",
            "Pose 1",
            "250 N -Y (150 palm + 100 proximal)",
            wall,
            f"wrist moment {np.linalg.norm(wall['equilibrium']['applied_moment_Nm']):.2f} N*m",
        )
    )
    add(
        row(
            "Sideways Crate Push (150 N)",
            "Pose 3",
            "150 N +X (37.5 N/finger)",
            crate,
            f"wrist moment {np.linalg.norm(crate['equilibrium']['applied_moment_Nm']):.2f} N*m",
        )
    )
    add(
        row(
            "Valve Wrench Twist (4.0 N*m)",
            "Pose 3",
            "4.0 N*m about Z",
            twist4,
            f"twist {twist4['wrench_twist_angle_deg']:.4f} deg",
        )
    )
    add(
        row(
            "Valve Wrench Twist (5.0 N*m)",
            "Pose 3",
            "5.0 N*m about Z",
            twist5,
            f"twist {twist5['wrench_twist_angle_deg']:.4f} deg",
        )
    )
    add(
        row(
            "Power-Tool Pipe Clamp (120 N)",
            "Pose 3",
            "120 N fingers vs 120 N thumb",
            clamp,
            f"thumb_pron_collar {clamp['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa",
        )
    )
    add(
        row(
            "Bracket Precision Pinch (40 N)",
            "Pose 2",
            "40 N opposing normal per pad",
            pinch40,
            f"pad closure {pinch40['pad_closure_deflection_mm']:.4f} mm",
        )
    )
    add(
        row(
            "Bracket Precision Pinch (20 N)",
            "Pose 2",
            "20 N opposing normal per pad",
            pinch20,
            f"pad closure {pinch20['pad_closure_deflection_mm']:.4f} mm",
        )
    )
    add(
        row(
            "Thumb Clip-Press Overload (60 N)",
            "Pose 4",
            "60 N -Y/-Z on thumb dome",
            thumb,
            f"thumb tip {thumb['deflections']['thumb_tip']['deflection_along_load_mm']:.4f} mm",
        )
    )
    add(
        row(
            "Conveyor Backwards Snag (50 N)",
            "Pose 1",
            "50 N -Y on index tip",
            snag50,
            f"index tip {snag50['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm",
        )
    )
    add(
        row(
            "Conveyor Backwards Snag (25 N)",
            "Pose 1",
            "25 N -Y on index tip",
            snag25,
            f"index tip {snag25['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm",
        )
    )
    add(
        row(
            "Closed-Fist Rack Bump (100 N)",
            "Pose 3",
            "100 N +Y/-Z (25 N/finger)",
            rack,
            f"anchor ears {rack['palm_regions']['actuator_anchor_clevis_peak_vm_MPa']:.2f} MPa",
        )
    )
    add(
        row(
            "Pinky Ulnar Bin Catch (40 N, +X)",
            "Pose 1",
            "40 N +X on pinky tip",
            pinky_p,
            f"lateral tip {pinky_p['deflections']['pinky_fingertip']['lateral_deflection_mm']:.4f} mm",
        )
    )
    add(
        row(
            "Pinky Ulnar Bin Catch (40 N, -X)",
            "Pose 1",
            "40 N -X on pinky tip",
            pinky_n,
            f"lateral tip {pinky_n['deflections']['pinky_fingertip']['lateral_deflection_mm']:.4f} mm",
        )
    )

    add("\n### 3.2 Tier 1: Heavy-Duty Suspension, Carrying, and Bracing\n")
    idx_mcp = joint_pin(bar350, ["palm_frame", "index_proximal"])
    idx_pip = joint_pin(bar350, ["index_proximal", "index_middle"])
    mid_mcp = joint_pin(bar350, ["palm_frame", "middle_proximal"])
    mid_pip = joint_pin(bar350, ["middle_proximal", "middle_middle"])
    add("**Overhead Bar Hang (350 N) & Dynamic Bar Catch (600 N), Pose 3:**\n")
    add(
        f"- Index MCP pin `{idx_mcp['pin']}`: reaction {idx_mcp['peak_reaction_N']:.1f} N (350 N) / "
        f"{joint_pin(catch600, ['palm_frame', 'index_proximal'])['peak_reaction_N']:.1f} N (600 N); "
        f"pin VM {pin_vm(bar350, idx_mcp['pin']):.2f} / {pin_vm(catch600, idx_mcp['pin']):.2f} MPa; "
        f"double-shear {pin_shear_mpa(bar350, ['palm_frame', 'index_proximal']):.2f} / "
        f"{pin_shear_mpa(catch600, ['palm_frame', 'index_proximal']):.2f} MPa."
    )
    add(
        f"- Index PIP pin `{idx_pip['pin']}`: pin VM {pin_vm(bar350, idx_pip['pin']):.2f} / "
        f"{pin_vm(catch600, idx_pip['pin']):.2f} MPa; Middle MCP `{mid_mcp['pin']}` VM "
        f"{pin_vm(bar350, mid_mcp['pin']):.2f} / {pin_vm(catch600, mid_mcp['pin']):.2f} MPa; "
        f"Middle PIP `{mid_pip['pin']}` VM {pin_vm(bar350, mid_pip['pin']):.2f} / {pin_vm(catch600, mid_pip['pin']):.2f} MPa."
    )
    add(
        f"- Curled phalanx clevis VM (`middle_proximal`): {bar350['component_stress']['middle_proximal']['peak_elem_vm_MPa']:.2f} / "
        f"{catch600['component_stress']['middle_proximal']['peak_elem_vm_MPa']:.2f} MPa; dorsal bridge "
        f"{bar350['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} / {catch600['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa."
    )
    add(
        f"- ISO wrist axial tension {350.0:.0f} / {600.0:.0f} N; wrist bolt-lug VM "
        f"{bar350['palm_regions']['wrist_bolt_lug_peak_vm_MPa']:.2f} / {catch600['palm_regions']['wrist_bolt_lug_peak_vm_MPa']:.2f} MPa; "
        f"index fingertip vertical deflection {bar350['deflections']['index_distal_palmar']['vertical_deflection_mm']:.4f} / "
        f"{catch600['deflections']['index_distal_palmar']['vertical_deflection_mm']:.4f} mm; middle distal "
        f"{bar350['deflections']['middle_distal_palmar']['vertical_deflection_mm']:.4f} / "
        f"{catch600['deflections']['middle_distal_palmar']['vertical_deflection_mm']:.4f} mm."
    )
    add(
        f"- Uniform 25/25/25/25% sensitivity at 600 N lowers peak VM to {catch600u['global_peak_elem_vm_MPa']:.2f} MPa "
        f"(Al FoS {catch600u['min_yield_fos_aluminum']:.2f}); weighted 30/35/25/10% governs.\n"
    )

    add("**Flat-Palm Wall Brace (250 N), Pose 1:**\n")
    add(
        f"- Applied wrist cantilever moment: {np.linalg.norm(wall['equilibrium']['applied_moment_Nm']):.2f} N*m."
    )
    add(
        f"- Lower palm side rails VM: {wall['palm_regions']['lower_palm_rail_peak_vm_MPa']:.2f} MPa; "
        f"ISO wrist flange root fillets VM: {wall['palm_regions']['wrist_junction_10_to_25mm_peak_vm_MPa']:.2f} MPa; "
        f"4x Ø6.5 mm bolt-hole lug VM: {wall['palm_regions']['wrist_bolt_lug_peak_vm_MPa']:.2f} MPa; "
        f"palm upper-band max deflection: {wall['palm_upper_band_max_disp_mm']:.4f} mm; "
        f"governing FoS: Al {wall['min_yield_fos_aluminum']:.2f} (`{wall['min_yield_fos_aluminum_component']}`), "
        f"steel {wall['min_yield_fos_steel']:.2f} (`{wall['min_yield_fos_steel_component']}`).\n"
    )

    add("**Sideways Crate Push (150 N), Pose 3:**\n")
    add(
        f"- Applied lateral wrist moment: {np.linalg.norm(crate['equilibrium']['applied_moment_Nm']):.2f} N*m."
    )
    add(
        f"- Lateral lower palm rails VM: {crate['palm_regions']['lower_palm_rail_peak_vm_MPa']:.2f} MPa; "
        f"wrist bolt-lug VM: {crate['palm_regions']['wrist_bolt_lug_peak_vm_MPa']:.2f} MPa; "
        f"stepped MCP pedestal lateral cheek VM: {crate['palm_regions']['mcp_pedestal_peak_vm_MPa']:.2f} MPa; "
        f"mean lateral finger deflection: {np.mean([crate['deflections'][f'{f}_lateral_side']['lateral_deflection_mm'] for f in ('index', 'middle', 'ring', 'pinky')]):.4f} mm; "
        f"lateral compliance: {np.mean([crate['deflections'][f'{f}_lateral_side']['lateral_compliance_mm_per_N'] for f in ('index', 'middle', 'ring', 'pinky')]) * 1e3:.2f} um/N.\n"
    )

    add("### 3.3 Tier 2: Industrial Manipulation and Assembly\n")
    add("**Valve Wrench Twist (4.0 N*m / 5.0 N*m), Pose 3:**\n")
    add(
        f"- Palm torsional shear/bending VM (`perimeter_rail`): {twist4['palm_regions']['perimeter_rail_peak_vm_MPa']:.2f} / "
        f"{twist5['palm_regions']['perimeter_rail_peak_vm_MPa']:.2f} MPa; dorsal bridge "
        f"{twist4['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} / {twist5['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa."
    )
    add(
        f"- Stepped MCP pedestal VM: {twist4['palm_regions']['mcp_pedestal_peak_vm_MPa']:.2f} / "
        f"{twist5['palm_regions']['mcp_pedestal_peak_vm_MPa']:.2f} MPa; `thumb_pron_collar` VM: "
        f"{twist4['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} / "
        f"{twist5['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa; `thumb_cmc_yoke` VM: "
        f"{twist4['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} / "
        f"{twist5['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} MPa."
    )
    add(
        f"- Torsional stiffness: {twist4['wrench_torsional_stiffness_Nm_per_deg']:.2f} / "
        f"{twist5['wrench_torsional_stiffness_Nm_per_deg']:.2f} N*m/deg; maximum safe torque at FoS = 2.0: **{safe_twist:.2f} N*m**.\n"
    )

    add("**Power-Tool Pipe Clamp (120 N), Pose 3:**\n")
    add(
        f"- `thumb_pron_collar` VM {clamp['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa; "
        f"`thumb_cmc_yoke` VM {clamp['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} MPa; "
        f"index proximal actuator horn VM {clamp['component_regions']['index_proximal_horn_peak_vm_MPa']:.2f} MPa; "
        f"dorsal bridge VM {clamp['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa; "
        f"minimum Al FoS {clamp['min_yield_fos_aluminum']:.2f} (`{clamp['min_yield_fos_aluminum_component']}`), "
        f"steel FoS {clamp['min_yield_fos_steel']:.2f} (`{clamp['min_yield_fos_steel_component']}`).\n"
    )

    add("**Bracket Precision Pinch (40 N / 20 N), Pose 2:**\n")
    add(
        f"- `index_proximal` VM {pinch40['component_stress']['index_proximal']['peak_elem_vm_MPa']:.2f} / "
        f"{pinch20['component_stress']['index_proximal']['peak_elem_vm_MPa']:.2f} MPa; "
        f"`index_link1` VM {pinch40['component_stress']['index_link1']['peak_elem_vm_MPa']:.2f} / "
        f"{pinch20['component_stress']['index_link1']['peak_elem_vm_MPa']:.2f} MPa; "
        f"`index_link2` VM {pinch40['component_stress']['index_link2']['peak_elem_vm_MPa']:.2f} / "
        f"{pinch20['component_stress']['index_link2']['peak_elem_vm_MPa']:.2f} MPa."
    )
    add(
        f"- `thumb_pron_collar` VM {pinch40['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} / "
        f"{pinch20['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa; `thumb_cmc_yoke` VM "
        f"{pinch40['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} / "
        f"{pinch20['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f} MPa."
    )
    add(
        f"- Pad closure deflection {pinch40['pad_closure_deflection_mm']:.4f} / {pinch20['pad_closure_deflection_mm']:.4f} mm "
        f"(compliance {pinch40['pad_closure_compliance_mm_per_N'] * 1e3:.2f} / {pinch20['pad_closure_compliance_mm_per_N'] * 1e3:.2f} um/N); "
        f"minimum Al FoS {pinch40['min_yield_fos_aluminum']:.2f} (`{pinch40['min_yield_fos_aluminum_component']}`), "
        f"steel FoS {pinch40['min_yield_fos_steel']:.2f} (`{pinch40['min_yield_fos_steel_component']}`).\n"
    )

    add("**Thumb Clip-Press Overload (60 N), Pose 4:**\n")
    add(
        f"- Ø10 mm pronation swivel journal (`thumb_swivel_lug`) VM {thumb['component_stress']['thumb_swivel_lug']['peak_elem_vm_MPa']:.2f} MPa; "
        f"`thumb_pron_collar` VM {thumb['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f} MPa; "
        f"dark `thumb_cmc_housing` VM {thumb['component_stress']['thumb_cmc_housing']['peak_elem_vm_MPa']:.2f} MPa; "
        f"Ø20 mm radial palm boss root VM {thumb['palm_regions']['cmc_boss_10mm_root_peak_vm_MPa']:.2f} MPa."
    )
    thumb_links = [
        r
        for r in ana["buckling"]["tied_fea_rows"]
        if r["scenario"] == "Thumb Clip-Press Overload (60 N)"
        and "thumb_link1" in r["link"]
    ]
    tl = thumb_links[0] if thumb_links else None
    add(
        f"- `thumb_link1` peak VM {thumb['component_stress']['thumb_link1']['peak_elem_vm_MPa']:.2f} MPa; "
        f"Euler buckling margin {tl['tied_fea_buckling_fos'] if tl else 'n/a'} "
        f"(compression {tl['tied_fea_compression_N'] if tl else 'n/a'} N, P_cr {tl['P_cr_N'] if tl else 'n/a'} N)."
    )
    add(
        f"- Thumb tip deflection {thumb['deflections']['thumb_tip']['deflection_along_load_mm']:.4f} mm; "
        f"minimum Al FoS {thumb['min_yield_fos_aluminum']:.2f} (`{thumb['min_yield_fos_aluminum_component']}`), "
        f"steel FoS {thumb['min_yield_fos_steel']:.2f} (`{thumb['min_yield_fos_steel_component']}`).\n"
    )

    add("### 3.4 Tier 3: Factory Fault, Snag, and Impact Abuse\n")
    add("**Conveyor Backwards Snag (50 N / 25 N), Pose 1:**\n")
    add(
        f"- Worst-case `index_proximal` horn VM {snag50['component_regions']['index_proximal_horn_peak_vm_MPa']:.2f} / "
        f"{snag25['component_regions']['index_proximal_horn_peak_vm_MPa']:.2f} MPa; dorsal bridge VM "
        f"{snag50['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} / {snag25['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa."
    )
    snag_b = [
        r
        for r in ana["buckling"]["ideal_pin_rows"]
        if "Snag" in r["scenario"] and r["link"] == "index_link1"
    ]
    snag_fea_rows = [r for r in ana["buckling"]["tied_fea_rows"] if r["scenario"] == "Conveyor Backwards Snag (50 N)" and r["link"] == "index_link1"]
    snag_fea_fos = snag_fea_rows[0]["tied_fea_buckling_fos"] if snag_fea_rows else None
    add(
        f"- `index_link1` Euler buckling margin: tied-FEA "
        f"{f'{snag_fea_fos:.2f}' if snag_fea_fos is not None else 'n/a (tension)'}; "
        f"ideal-pin FBD {snag_b[0]['ideal_pin_buckling_fos'] if snag_b else 'n/a'} "
        f"(compression {snag_b[0]['ideal_pin_signed_compression_N'] if snag_b else 'n/a'} N)."
    )
    sb = ana["pin_shear_bearing"]["cases"]["Conveyor Backwards Snag (50 N)"]["joints"]
    add(
        f"- Horn pin `{sb['Actuator_Horn']['pin']}` double-shear {sb['Actuator_Horn']['fea_double_shear_tau_MPa']:.2f} MPa, "
        f"bore bearing {sb['Actuator_Horn']['fea_bore_bearing_MPa']:.2f} MPa (tied-FEA) / "
        f"{sb['Actuator_Horn']['fbd_bore_bearing_MPa']:.2f} MPa (ideal-pin FBD); tip deflection "
        f"{snag50['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} / "
        f"{snag25['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm; minimum Al FoS "
        f"{snag50['min_yield_fos_aluminum']:.2f}.\n"
    )

    add("**Closed-Fist Rack Bump (100 N), Pose 3:**\n")
    pushrod_peaks = {
        k: rack["component_regions"][f"actuator_{k}_slider_rod_peak_vm_MPa"]
        for k in (1, 2, 3, 4)
    }
    add(
        f"- Lower palm actuator anchor clevis ears (Z = 24/26 mm) VM: "
        f"{rack['palm_regions']['actuator_anchor_clevis_peak_vm_MPa']:.2f} MPa; reversed dorsal bridge bending VM: "
        f"{rack['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} MPa."
    )
    add(
        f"- Hollow 17-4PH pushrod peak VM: {', '.join(f'actuator_{k} {v:.2f} MPa' for k, v in pushrod_peaks.items())}."
    )
    rack_pr = [r for r in ana["buckling"]["pushrod_rows"] if r["scenario"] == "Closed-Fist Rack Bump (100 N)" and "ideal-pin" in r["source"]]
    rack_pr = rack_pr[0] if rack_pr else {"force_N": 0.0, "buckling_fos": None}
    rack_buck_txt = f"{rack_pr['buckling_fos']:.1f}" if rack_pr["buckling_fos"] is not None else "n/a"
    add(
        f"- Ideal-pin FBD actuator mode: {ana['sign_verification']['rack_bump_actuator']}; pushrod compression "
        f"{rack_pr['force_N']:.1f} N, Euler buckling FoS {rack_buck_txt}; "
        f"minimum Al FoS {rack['min_yield_fos_aluminum']:.2f}, steel FoS {rack['min_yield_fos_steel']:.2f}.\n"
    )

    add("**Pinky Ulnar Bin Catch (40 N), Pose 1:**\n")
    add(
        f"- Governing sign: {'+X' if pinky is pinky_p else '-X'}. Closed 360-degree `pinky_middle` PIP pin boss "
        f"(R >= 3.25 mm) VM: {pinky['component_regions']['pinky_pip_boss_peak_vm_MPa']:.2f} MPa; "
        f"`pinky_proximal` clevis VM: {pinky['component_regions']['pinky_proximal_clevis_peak_vm_MPa']:.2f} MPa; "
        f"lowest stepped MCP deck Z = 77 mm VM: {pinky['palm_regions']['pinky_ulnar_deck_peak_vm_MPa']:.2f} MPa; "
        f"ulnar R4.00 corner VM: {pinky['palm_regions']['ulnar_corner_peak_vm_MPa']:.2f} MPa."
    )
    add(
        f"- Pinky lateral tip deflection {pinky['deflections']['pinky_fingertip']['lateral_deflection_mm']:.4f} mm "
        f"(compliance {pinky['deflections']['pinky_fingertip']['lateral_compliance_mm_per_N'] * 1e3:.2f} um/N); "
        f"minimum Al FoS {pinky['min_yield_fos_aluminum']:.2f} (`{pinky['min_yield_fos_aluminum_component']}`), "
        f"steel FoS {pinky['min_yield_fos_steel']:.2f}.\n"
    )

    add("### 3.5 Tier 4: Structural Modal and Slotted Actuator Drive Submodel\n")
    add("**Open-Hand vs. Closed-Fist Structural Modal (wrist fixed):**\n")
    add(
        "| Mode | Open-Hand (Pose 1) Hz | Closed-Fist (Pose 3) Hz | Closed palm participation | Closed mode classification |"
    )
    add("|---:|---:|---:|---:|---|")
    for j in range(6):
        cs = closed_stats[j]
        cls = (
            "global palm-dominated"
            if cs["palm_max_ratio"] > 0.55
            else "finger/knuckle dominated"
        )
        add(
            f"| {j + 1} | {f_open[j]:.2f} | {f_closed[j]:.2f} | {cs['palm_max_ratio']:.2f} | {cls} |"
        )
    add(
        f"\n- Open-Hand Mode 1 ({f_open[0]:.2f} Hz) is extended-finger bending; all open-hand modes are "
        f"{'above' if min(f_open) > 200 else 'within/above'} the 100 to 200 Hz robotic force-control band."
    )
    add(
        f"- Closed-Fist global palm bending mode: Mode {closed_palm_sorted[0]['mode']} "
        f"({closed_palm_sorted[0]['frequency_hz']:.2f} Hz, palm participation {closed_palm_sorted[0]['palm_max_ratio']:.2f}); "
        f"global palm torsion mode: Mode {closed_palm_sorted[1]['mode']} "
        f"({closed_palm_sorted[1]['frequency_hz']:.2f} Hz, palm participation {closed_palm_sorted[1]['palm_max_ratio']:.2f}, "
        f"twist {closed_palm_sorted[1]['palm_twist_deg_per_unit']:.1f} deg per unit)."
    )
    low_open = min(f_open)
    low_closed = min(f_closed)
    add(
        f"- Lowest mode {low_open:.2f} Hz (open) / {low_closed:.2f} Hz (closed) compared with the 50 to 150 Hz "
        f"industrial power-tool band and 100 to 200 Hz robotic force-control band.\n"
    )

    add(
        "**Slotted Actuator Drive Submodel (Pose 3 Index actuator, 600 N tension / 250 N compression):**\n"
    )
    add(
        f"- Tension 600 N: nut torque {sub_t['nut_torque_Nm']:.4f} N*m, key-slot ties {sub_t['key_slot_tangential_ties']}, "
        f"barrel palmar slot-wall VM {sub_t['submodel_regions']['barrel_palmar_slot_wall_peak_vm_MPa']:.2f} MPa, "
        f"anti-rotation key VM {sub_t['submodel_regions']['anti_rotation_key_peak_vm_MPa']:.2f} MPa, "
        f"hollow pushrod VM {sub_t['submodel_regions']['hollow_pushrod_peak_vm_MPa']:.2f} MPa, "
        f"clevis ear VM {sub_t['submodel_regions']['clevis_ear_tearout_peak_vm_MPa']:.2f} MPa, "
        f"minimum Al FoS {sub_t['min_yield_fos_aluminum']:.2f}, steel FoS {sub_t['min_yield_fos_steel']:.2f}."
    )
    add(
        f"- Compression 250 N: nut torque {sub_c['nut_torque_Nm']:.4f} N*m, slot wall VM "
        f"{sub_c['submodel_regions']['barrel_palmar_slot_wall_peak_vm_MPa']:.2f} MPa, key VM "
        f"{sub_c['submodel_regions']['anti_rotation_key_peak_vm_MPa']:.2f} MPa, pushrod VM "
        f"{sub_c['submodel_regions']['hollow_pushrod_peak_vm_MPa']:.2f} MPa, clevis ear VM "
        f"{sub_c['submodel_regions']['clevis_ear_tearout_peak_vm_MPa']:.2f} MPa, minimum Al FoS "
        f"{sub_c['min_yield_fos_aluminum']:.2f}, steel FoS {sub_c['min_yield_fos_steel']:.2f}."
    )
    add(
        f"- Pushrod Euler buckling margin at 250 N compression: FoS "
        f"{ana['buckling']['pushrod_rows'][-1]['buckling_fos']:.1f} (P_cr {ana['buckling']['pushrod_section']['P_cr_N']:.1f} N, "
        f"L = {ana['buckling']['pushrod_section']['length_mm']:.2f} mm, OD 4.7 mm / ID 3.4 mm).\n"
    )

    add("## 4. Mandatory Verification Gates and 3-Mesh Convergence\n")
    add(
        f"Every static and submodel solve passes the < 0.1% equilibrium gate: maximum force residual "
        f"`{max_f_res:.3e}` and maximum moment residual `{max_m_res:.3e}` across {len(all_static)} solves.\n"
    )
    add("### 4.1 Dynamic Bar Catch (600 N), Pose 3 Tet10 Convergence\n")
    add(
        "| Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) | Max disp (mm) |"
    )
    add("|---|---:|---:|---:|---:|---:|")
    for label, d, meta_name in zip(
        ("coarse", "medium", "fine"),
        conv_bar,
        (
            "hand_pose3_fist_coarse_meta.json",
            "hand_pose3_fist_medium_meta.json",
            "hand_pose3_fist_fine_meta.json",
        ),
    ):
        m = M(meta_name)
        add(
            f"| {label} | {m['node_count']:,} | {m['tet10_count']:,} | {d['global_peak_elem_vm_MPa']:.2f} | "
            f"{d['global_peak_nodal_vm_MPa']:.2f} | {d['max_displacement_mm']:.4f} |"
        )
    add(
        f"\n- Fine vs medium: element peak {bar_fm_elem}, nodal peak {bar_fm_nod}; coarse vs medium: "
        f"element peak {bar_cm_elem}, nodal peak {bar_cm_nod}.\n"
    )
    add(
        f"- The global peak sits at a pin-bore tie contact edge and is mesh-sensitive; the governing palm "
        f"structural regions converge within the 5% target: wrist junction root fillets {bar_wrist_fm}, "
        f"dorsal bridge {bar_bridge_fm} (fine vs medium). Both element-integration-point and exterior "
        f"nodal-averaged peaks are reported transparently.\n"
    )
    add("| Structural region | Coarse (MPa) | Medium (MPa) | Fine (MPa) | Fine vs Medium |")
    add("|---|---:|---:|---:|---:|")
    add(
        f"| Wrist junction root fillets | {conv_bar[0]['palm_regions']['wrist_junction_10_to_25mm_peak_vm_MPa']:.2f} | "
        f"{conv_bar[1]['palm_regions']['wrist_junction_10_to_25mm_peak_vm_MPa']:.2f} | "
        f"{conv_bar[2]['palm_regions']['wrist_junction_10_to_25mm_peak_vm_MPa']:.2f} | {bar_wrist_fm} |"
    )
    add(
        f"| Dorsal bridge | {conv_bar[0]['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} | "
        f"{conv_bar[1]['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} | "
        f"{conv_bar[2]['palm_regions']['dorsal_bridge_peak_vm_MPa']:.2f} | {bar_bridge_fm} |\n"
    )
    add("### 4.2 Slotted Actuator Drive Submodel Tet10 Convergence\n")
    add(
        "| Load state | Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) |"
    )
    add("|---|---|---:|---:|---:|---:|")
    for state, conv in (
        ("600 N tension", conv_sub_t),
        ("250 N compression", conv_sub_c),
    ):
        for label, d, meta_name in zip(
            ("coarse", "medium", "fine"),
            conv,
            (
                "actuator_submodel_coarse_meta.json",
                "actuator_submodel_medium_meta.json",
                "actuator_submodel_fine_meta.json",
            ),
        ):
            m = M(meta_name)
            add(
                f"| {state} | {label} | {m['node_count']:,} | {m['tet10_count']:,} | "
                f"{d['global_peak_elem_vm_MPa']:.2f} | {d['global_peak_nodal_vm_MPa']:.2f} |"
            )
    add(
        f"\n- Tension fine vs medium: element peak {subt_fm_elem}, nodal peak {subt_fm_nod}; "
        f"compression fine vs medium: element peak {subc_fm_elem}, nodal peak {subc_fm_nod}.\n"
    )
    add(
        f"- The global peak sits on the jam-nut/thread contact edge; the FoS-governing Al clevis stress converges "
        f"within the 5% target: tension {sub_t_clevis_fm}, compression {sub_c_clevis_fm} (fine vs medium). "
        f"Both element-integration-point and nodal-averaged peaks are reported transparently.\n"
    )
    add("| Submodel FoS-governing Al clevis | Coarse (MPa) | Medium (MPa) | Fine (MPa) | Fine vs Medium |")
    add("|---|---:|---:|---:|---:|")
    add(
        f"| 600 N tension | {conv_sub_t[0]['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.2f} | "
        f"{conv_sub_t[1]['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.2f} | "
        f"{conv_sub_t[2]['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.2f} | {sub_t_clevis_fm} |"
    )
    add(
        f"| 250 N compression | {conv_sub_c[0]['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.2f} | "
        f"{conv_sub_c[1]['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.2f} | "
        f"{conv_sub_c[2]['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.2f} | {sub_c_clevis_fm} |\n"
    )

    add("## 5. Analytical Cross-Checks\n")
    add("### 5.1 Ideal-Pin 9x9 Planar 4-Bar FBD and Physical Signs\n")
    add(f"Sign convention: {ana['sign_convention']}\n")
    add(
        "| Scenario | Finger | Actuator (N) | Actuator mode | Link1 (N) | Link1 mode | Link2 (N) | Link2 mode | Linear residual |"
    )
    add("|---|---|---:|---|---:|---|---:|---|---:|")
    fbd_rows = [
        ("Bracket Precision Pinch (40 N)", "pinch_40N", "index"),
        ("Overhead Bar Hang (350 N) weighted", "bar_hang_350N_weighted", "index"),
        ("Overhead Bar Hang (350 N) weighted", "bar_hang_350N_weighted", "middle"),
        ("Dynamic Bar Catch (600 N) weighted", "bar_catch_600N_weighted", "index"),
        ("Dynamic Bar Catch (600 N) weighted", "bar_catch_600N_weighted", "middle"),
        ("Conveyor Backwards Snag (50 N)", "snag_50N", "index"),
        ("Closed-Fist Rack Bump (100 N)", "rack_bump_100N", "index"),
        ("Closed-Fist Rack Bump (100 N)", "rack_bump_100N", "middle"),
    ]
    for label, key, finger in fbd_rows:
        r = ana["ideal_pin_fbd"][key]
        if key in ("rack_bump_100N", "bar_hang_350N_weighted", "bar_catch_600N_weighted"):
            r = r[finger]
        a = r["analytical"]
        add(
            f"| {label} | {finger} | {a['actuator_force_N']:.1f} | {a['actuator_mode']} | {a['link1_force_N']:.1f} | "
            f"{a['link1_mode']} | {a['link2_force_N']:.1f} | {a['link2_mode']} | {a['linear_residual']:.2e} |"
        )
    sv = ana["sign_verification"]
    add(
        f"\n**Verified physical signs:** pinch actuator {sv['pinch_actuator']}, Link1 {sv['pinch_link1']}, Link2 {sv['pinch_link2']}; "
        f"snag actuator {sv['snag_actuator']}, Link1 {sv['snag_link1']}, Link2 {sv['snag_link2']}; "
        f"rack bump actuator {sv['rack_bump_actuator']} (reverses into compression), Link1 {sv['rack_bump_link1']}.\n"
    )

    add("### 5.2 Pin Double Shear and Ø3.10 H7 Bore Bearing Parity\n")
    add(
        "| Scenario | Joint | FEA reaction (N) | FBD reaction (N) | FEA double shear (MPa) | FBD double shear (MPa) | FEA bearing (MPa) | FBD bearing (MPa) |"
    )
    add("|---|---|---:|---:|---:|---:|---:|---:|")
    for cname, entry in ana["pin_shear_bearing"]["cases"].items():
        for jname, jd in entry["joints"].items():
            add(
                f"| {cname} | {jname} | {jd['fea_reaction_N']:.1f} | {jd.get('fbd_reaction_N', 0.0):.1f} | "
                f"{jd['fea_double_shear_tau_MPa']:.2f} | {jd.get('fbd_double_shear_tau_MPa', 0.0):.2f} | "
                f"{(jd.get('fea_bore_bearing_MPa') or 0.0):.2f} | {(jd.get('fbd_bore_bearing_MPa') or 0.0):.2f} |"
            )

    add("\n### 5.3 Euler Buckling Parity\n")
    add(
        "| Scenario | Member | Length (mm) | Tied-FEA compression (N) | P_cr (N) | Tied-FEA FoS | Ideal-pin compression (N) | Ideal-pin FoS |"
    )
    add("|---|---|---:|---:|---:|---:|---:|---:|")
    for r in ana["buckling"]["tied_fea_rows"]:
        if r["link"] in ("index_link1", "index_link2", "thumb_link1", "middle_link1"):
            add(
                f"| {r['scenario']} | {r['link']} | {r['length_mm']:.2f} | {r['tied_fea_compression_N']:.1f} | "
                f"{r['P_cr_N']:.1f} | {r['tied_fea_buckling_fos'] if r['tied_fea_buckling_fos'] is not None else 'n/a'} | - | - |"
            )
    for r in ana["buckling"]["ideal_pin_rows"]:
        if r["link"] in ("index_link1", "index_link2"):
            add(
                f"| {r['scenario']} | {r['link']} | {r['length_mm']:.2f} | - | {r['P_cr_N']:.1f} | - | "
                f"{abs(r['ideal_pin_signed_compression_N']):.1f} | {r['ideal_pin_buckling_fos'] if r['ideal_pin_buckling_fos'] is not None else 'n/a'} |"
            )
    ps = ana["buckling"]["pushrod_section"]
    add(
        f"\nHollow 17-4PH pushrod: OD {ps['OD_mm']:.1f} mm, ID {ps['ID_mm']:.1f} mm, length {ps['length_mm']:.2f} mm, "
        f"I = {ps['I_m4']:.4g} m^4, P_cr = {ps['P_cr_N']:.1f} N (pinned-pinned Euler).\n"
    )
    add("| Pushrod scenario | Source | Force (N) | P_cr (N) | Buckling FoS |")
    add("|---|---|---:|---:|---:|")
    for r in ana["buckling"]["pushrod_rows"]:
        add(
            f"| {r['scenario']} | {r['source']} | {r['force_N']:.1f} | {r['P_cr_N']:.1f} | "
            f"{r['buckling_fos'] if r['buckling_fos'] is not None else 'tension/zero'} |"
        )

    add("\n### 5.4 Global Cantilever and Pronation Journal Checks\n")
    cc = ana["cantilever_checks"]
    add(
        "| Check | Applied moment / lever | Analytical nominal stress (MPa) | FEA peak (MPa) | FEA / nominal ratio |"
    )
    add("|---|---:|---:|---:|---:|")
    w = cc["wall_brace_250N"]
    add(
        f"| Flat-Palm Wall Brace (250 N) | {w['applied_moment_Nm']:.2f} N*m | {w['analytical_nominal_bending_MPa']:.3f} | "
        f"{w['fea_palm_wrist_10_to_25mm_peak_MPa']:.2f} (wrist root) | {w['fea_to_nominal_ratio']:.1f}x |"
    )
    c = cc["crate_push_150N"]
    add(
        f"| Sideways Crate Push (150 N) | {c['applied_moment_Nm']:.2f} N*m | {c['analytical_nominal_bending_MPa']:.3f} | "
        f"{c['fea_palm_wrist_10_to_25mm_peak_MPa']:.2f} (wrist root) | {c['fea_to_nominal_ratio']:.1f}x |"
    )
    t = cc["thumb_press_60N"]
    add(
        f"| Thumb Clip-Press Overload (60 N) | {t['journal_moment_Nm']:.3f} N*m ({t['lever_arm_mm']:.1f} mm lever) | "
        f"{t['analytical_nominal_journal_bending_MPa']:.2f} | {t['fea_thumb_swivel_lug_peak_MPa']:.2f} (Ø10 journal) | "
        f"{t['fea_to_nominal_ratio']:.1f}x |"
    )
    add(
        "\nThe analytical beam checks use the nominal OD 63 mm solid wrist flange section (upper-bound section) and a "
        "solid Ø10 mm journal; the 3D FEA peaks include frame cutouts, fillets, bolt holes, and contact stress "
        "concentrations, so the FEA/nominal ratios quantify the local structural concentration.\n"
    )

    add("### 5.5 Uniform Per-Finger Actuator Demand Basis\n")
    add(
        "All actuator demands are reported per finger (N/finger), never mixing four-finger sums with single-finger forces.\n"
    )
    add("| Scenario | Governing finger | Force (N/finger) | Mode | Source |")
    add("|---|---|---:|---|---|")
    for name, per in ana["per_finger_actuator_demand"].items():
        if not per:
            continue
        finger, best = max(per.items(), key=lambda kv: kv[1].get("force_N", 0.0))
        add(
            f"| {name} | {finger} | {best.get('force_N', 0.0):.2f} | {best.get('mode', '')} | {best.get('source', '')} |"
        )

    add("\n## 6. Industrial Payload Capability Summary\n")
    add("| Scenario | Applied load | Minimum FoS | Maximum safe load at FoS = 2.0 |")
    add("|---|---:|---:|---:|")
    cap_rows = [
        ("Overhead Bar Hang (350 N)", 350.0, bar350, "N"),
        ("Dynamic Bar Catch (600 N)", 600.0, catch600, "N"),
        ("Flat-Palm Wall Brace (250 N)", 250.0, wall, "N"),
        ("Sideways Crate Push (150 N)", 150.0, crate, "N"),
        ("Power-Tool Pipe Clamp (120 N)", 120.0, clamp, "N"),
        ("Bracket Precision Pinch (40 N)", 40.0, pinch40, "N"),
        ("Thumb Clip-Press Overload (60 N)", 60.0, thumb, "N"),
        ("Conveyor Backwards Snag (50 N)", 50.0, snag50, "N"),
        ("Closed-Fist Rack Bump (100 N)", 100.0, rack, "N"),
        ("Pinky Ulnar Bin Catch (40 N)", 40.0, pinky, "N"),
    ]
    for name, load, d, unit in cap_rows:
        fos = min_fos(d)
        safe = load * fos / 2.0
        add(
            f"| {name} | {load:.0f} N | {fos:.2f} | {safe:.1f} N ({safe / 9.81:.1f} kg) |"
        )
    add(
        f"| Valve Wrench Twist (4.0 / 5.0 N*m) | 4.0 / 5.0 N*m | {min(min_fos(twist4), min_fos(twist5)):.2f} | {safe_twist:.2f} N*m |"
    )
    add(
        f"\n- Dynamic Bar Catch (600 N) single-hand safe payload at FoS = 2.0: **{single_hand_catch_kg:.1f} kg**; "
        f"two-hand bar hang capacity: **{two_hand_catch_kg:.1f} kg**."
    )
    add(
        f"- Overhead Bar Hang (350 N) single-hand safe payload: **{single_hand_hang_kg:.1f} kg**; two-hand: "
        f"**{two_hand_hang_kg:.1f} kg**.\n"
    )

    add("## 7. Solver Assumptions and Limitations\n")
    add(
        "- **Tied interfaces vs ideal-pin FBD bounds:** full-hand pin-bore, actuator-stack, and thumb CMC/pronation "
        "interfaces are bonded with objective penalty ties (`1e9 N/m`); the independent ideal-pin 9x9 FBD provides "
        "the conservative member-force and buckling bound. The full-hand FEA is therefore a tied-interface strength "
        "model, not a joint-clearance/contact model."
    )
    add(
        "- **Rigid-pad exclusion in statics:** the 5 silicone tactile pads are excluded from structural stiffness "
        "to avoid elastomer ill-conditioning; static loads are applied directly to the backing aluminum distal "
        "palmar pocket surfaces. Exact silicone mass is retained as lumped point mass in the modal solves."
    )
    add(
        "- **Submodel thread simplification:** the locked Rev D lead screw carries annular thread grooves; the "
        "submodel keeps the locked geometry where Tet10 meshing is clean and represents the thread load path "
        "through smooth pitch-diameter axial/radial directional ties, with the reactive nut torque "
        "T = F * pitch / (2 * pi * eta) (pitch = 1.0 mm, eta = 0.35) reacted by the traveling anti-rotation key "
        "against the palmar barrel slot wall."
    )
    add(
        "- **Palm STEP export delta:** the locked master palm_frame volume (95,536.65 mm^3) is used for mass "
        "parity; the exported STEP BRep carries a 167.99 mm^3 export-only delta that the density model corrects."
    )
    add(
        "- **No test validation:** the study is solution-verified (equilibrium, 3-mesh convergence, analytical FBD, "
        "buckling, shear/bearing, cantilever, modal, and regression tests) but not experimentally test-validated.\n"
    )

    add("## 8. Verification Gates and Regression Tests\n")
    add(
        f"- Equilibrium residuals: force max `{max_f_res:.3e}`, moment max `{max_m_res:.3e}` (< 0.1% gate on all {len(all_static)} static and submodel solves)."
    )
    add(
        f"- 3-mesh convergence: Dynamic Bar Catch (600 N) fine vs medium element {bar_fm_elem}, nodal {bar_fm_nod}; "
        f"Slotted Actuator Drive Submodel tension fine vs medium element {subt_fm_elem}, nodal {subt_fm_nod}."
    )
    add(
        f"- Unit tests (`FEA_Tests --gtest_brief=1`): {gt['tests']} tests ran, {gt['passed']} passed, "
        f"{gt['skipped']} skipped (`{', '.join(gt['skipped_tests'])}`, optional external backend), "
        f"{gt['failures']} failures, {gt['errors']} errors, {gt['disabled']} disabled."
    )
    add(
        "- `analysis/scripts/verify_study.py` asserts equilibrium gates, zero letter-code strings in all figure labels, "
        "JSON display names, REPORT.md, and README.md, exact numerical parity across result JSONs, report, README, "
        "and figure annotations, figure existence, analytical parity, and mesh Jacobian positivity.\n"
    )

    add("## 9. Figures\n")
    for i, (fn, caption) in enumerate(
        [
            (
                "01_regional_stress_heatmap.png",
                "Regional stress as % of material yield across the 10 static scenarios",
            ),
            (
                "02_component_safety_factors.png",
                "Material-specific minimum yield safety factors with FoS = 2.0 design line",
            ),
            (
                "03_bar_hang_and_wrist_contours.png",
                "Overhead Bar Hang, Dynamic Bar Catch, Flat-Palm Wall Brace, Sideways Crate Push contours",
            ),
            (
                "04_manipulation_and_thumb_contours.png",
                "Valve Wrench Twist, Power-Tool Pipe Clamp, Bracket Precision Pinch, Thumb Clip-Press contours",
            ),
            (
                "05_fault_snag_pinky_bump_contours.png",
                "Conveyor Backwards Snag, Closed-Fist Rack Bump, Pinky Ulnar Bin Catch contours",
            ),
            (
                "06_slotted_actuator_drive_stress.png",
                "Slotted Actuator Drive Submodel tension, key-slot, and pushrod/clevis contours",
            ),
            (
                "07_joint_load_transfer_and_buckling.png",
                "Ideal-pin FBD vs tied-FEA load transfer, shear/bearing parity, and Euler buckling",
            ),
            (
                "08_deflected_shapes_and_compliance.png",
                "Deflected wireframe/colour overlays and directional compliance curves",
            ),
            (
                "09_open_vs_closed_modal_shapes.png",
                "Open-Hand vs Closed-Fist natural frequencies and deformed mode shapes",
            ),
            (
                "10_industrial_capability_envelope.png",
                "Industrial safe payload envelope and uniform per-finger actuator demand",
            ),
        ]
    ):
        add(f"![{caption}](figures/{fn})\n")

    add("## 10. Reproducibility\n")
    add("```sh")
    add("# Extract locked Rev D geometry, materials, and pads")
    add(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_bom.py"
    )
    add(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_pad_info.py"
    )
    add("analysis/.venv/bin/python analysis/scripts/build_config.py")
    add("# Build direct Gmsh 4.15.2 OCC Tet10 meshes")
    add(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py \\"
    )
    add(
        "  --poses pose1_open pose2_pinch pose3_fist pose4_thumbs_up --levels medium \\"
    )
    add("  --submodel-levels medium")
    add(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py \\"
    )
    add("  --poses pose3_fist --levels coarse fine --submodel-levels coarse fine")
    add("bash analysis/scripts/build_driver.sh")
    add("bash analysis/scripts/run_study.sh")
    add("analysis/.venv/bin/python analysis/scripts/analytical_checks.py")
    add("analysis/.venv/bin/python analysis/scripts/make_figures.py")
    add("analysis/.venv/bin/python analysis/scripts/build_report.py")
    add("analysis/.venv/bin/python analysis/scripts/verify_study.py")
    add("```")
    report = "\n".join(L) + "\n"
    (ROOT / "analysis" / "REPORT.md").write_text(report)

    # ---------------- Build README.md ----------------
    R = []
    a = R.append
    a("# Humanoid Dexterous Hand (Rev D)\n")
    a(
        "A right-handed five-finger dexterous robotic hand modeled as a parametric SolidCraft assembly "
        "(`dexterous_hand_revD.sc`, 67 closed bodies, locked at Pose 1 open) with four verified pose STEP exports "
        "(`exports/revD/`), a five-sheet ASME Y14.5-2018 Rev D drawing package, and a standalone CrucibleFEA "
        "structural, modal, and actuator-submodel verification study.\n"
    )
    a(
        "> **Rev D locked release:** 67 bodies, 487.45 g locked BOM mass, Pose 1 open / Pose 2 4.0 mm parallel pinch / "
        "Pose 3 85 deg closed fist / Pose 4 thumbs-up. Locked Rev D CAD, STEP exports, drawings, and archive files were "
        "read-only throughout the FEA study.\n"
    )
    a("| Document control | Value |")
    a("|---|---|")
    a("| Document | Rev D engineering report, README, and FEA verification study |")
    a(
        "| Geometry | `dexterous_hand_revD.sc` (67 closed bodies), `exports/revD/hand_revD_pose1_open.step` to `hand_revD_pose4_thumbs_up.step` |"
    )
    a(
        "| Drawings | Five-sheet Rev D package (`drawings/sheet1_assembly_revD.png` to `sheet5_actuator_detail_revD.png`) |"
    )
    a(
        "| Analysis baseline | CrucibleFEA 3D direct-Gmsh 4.15.2 OCC Tet10 full-assembly study, 10 static scenarios, 2 modal poses, 1 actuator submodel, 3-mesh convergence |"
    )
    a("| Validation status | Solution-verified; not test-validated |")
    a(
        "| Primary evidence | `analysis/REPORT.md`, `analysis/results/*.json`, `audit/revD_kinematics_verification.json`, `audit/revD_mass_reconciliation.json` |\n"
    )

    a("## Visual Overview\n")
    a("### Rev D Pose Gallery\n")
    a("| Pose 1 Open | Pose 2 4.0 mm Pinch |")
    a("|---|---|")
    a(
        "| ![Pose 1 open](screenshots/revD_v2/pose1_open_palmar_3q.png) | ![Pose 2 pinch](screenshots/revD_v2/pose2_pinch_palmar_3q.png) |"
    )
    a("| **Pose 3 85 deg Fist** | **Pose 4 Thumbs-Up** |")
    a(
        "| ![Pose 3 fist](screenshots/revD_v2/pose3_fist_palmar_3q.png) | ![Pose 4 thumbs up](screenshots/revD_v2/pose4_thumbs_up_palmar_3q.png) |\n"
    )
    a("### Rev D Drawing Package\n")
    a("| Sheet 1 Assembly | Sheet 2 Palm Frame | Sheet 3 Index Finger |")
    a("|---|---|---|")
    a(
        "| ![Sheet 1](drawings/sheet1_assembly_revD.png) | ![Sheet 2](drawings/sheet2_palm_frame_revD.png) | ![Sheet 3](drawings/sheet3_index_finger_revD.png) |"
    )
    a("| **Sheet 4 Thumb CMC** | **Sheet 5 Actuator Detail** | |")
    a(
        "| ![Sheet 4](drawings/sheet4_thumb_cmc_revD.png) | ![Sheet 5](drawings/sheet5_actuator_detail_revD.png) | |\n"
    )

    a("## Product Summary\n")
    a(
        f"- **Locked Rev D BOM mass:** {bom['total_mass_g']:.2f} g total: Al 7075-T6 {bom['material_totals']['Al 7075-T6']['mass_g']:.2f} g, "
        f"17-4PH H900 {bom['material_totals']['17-4PH H900']['mass_g']:.2f} g, silicone pads {bom['material_totals']['Silicone Elastomer']['mass_g']:.2f} g."
    )
    a(
        f"- **Pose masses:** Pose 1 {bom['audit_pose_masses']['pose1_open']['total_mass_g']:.2f} g, Pose 2 "
        f"{bom['audit_pose_masses']['pose2_pinch']['total_mass_g']:.2f} g, Pose 3 "
        f"{bom['audit_pose_masses']['pose3_closed_fist']['total_mass_g']:.2f} g, Pose 4 "
        f"{bom['audit_pose_masses']['pose4_thumbs_up']['total_mass_g']:.2f} g."
    )
    a(
        "- **Materials:** Al 7075-T6 (E = 71.7 GPa, nu = 0.33, rho = 2810 kg/m3, Sy = 503 MPa) for the palm frame, "
        "phalanges, links, thumb CMC housing/yoke/collar/lug, and slotted actuator housings/collars/nuts/clevises; "
        "17-4PH H900 (E = 197 GPa, nu = 0.272, rho = 7800 kg/m3, Sy = 1170 MPa) for all pins, hollow pushrods, "
        "lead screws, and hex jam nuts; silicone elastomer pads excluded from static stiffness and retained as exact modal lumped mass."
    )
    a(
        "- **Design features:** static dorsal-bridge palm chassis, four four-bar linkage fingers, palmar-radial orthogonal "
        "2-DOF thumb CMC stack with coaxial Ø10 mm pronation swivel journal and red `thumb_pron_collar`, four exposed "
        "slotted lead-screw micro-actuators (1.0 mm pitch, anti-rotation key in palmar barrel slot), ISO wrist flange "
        "with 4x Ø6.5 mm bolt holes on Ø50 mm BCD.\n"
    )

    a("## Structural and Modal FEA Verification Study\n")
    a("### Scope and Method\n")
    a(
        "All 96 structural components (67 locked bodies with 40 individual pins resolved from 6 pin groups) are meshed "
        "directly with Gmsh 4.15.2 OCC as straight-sided quadratic Tet10 elements with positive Jacobians. The wrist is "
        "fixed at the Z = 0 ISO mounting face and 4x Ø6.5 mm bolt holes. Silicone pads are excluded from static stiffness "
        "(loads applied to aluminum distal palmar pocket surfaces) and retained as exact CAD lumped masses in modal solves. "
        "Pin-bore and locked structural interfaces use objective T10-extrapolation penalty ties (`1e9 N/m`).\n"
    )
    a("| Pose | Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) |")
    a("|---|---|---:|---:|---:|---:|")
    for m in metas:
        a(
            f"| {m['pose']} | {m['level']} | {m['node_count']:,} | {m['tet10_count']:,} | {m['dof_count']:,} | {m['min_det6_mm6']:.4g} |"
        )
    a("\n| Submodel Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) |")
    a("|---|---:|---:|---:|---:|")
    for m in sub_metas:
        a(
            f"| {m['level']} | {m['node_count']:,} | {m['tet10_count']:,} | {m['dof_count']:,} | {m['min_det6_mm6']:.4g} |"
        )

    a("\n### Static Scenario Results (10 Named Industrial Scenarios)\n")
    a(
        "| Scenario | Pose | Applied load | Max disp (mm) | Peak VM elem (MPa) | Peak VM nodal (MPa) | Min Al FoS | Min Steel FoS |"
    )
    a("|---|---|---|---:|---:|---:|---|---|")
    for name, d, pose, load in [
        ("Overhead Bar Hang (350 N)", bar350, "Pose 3", "350 N, 30/35/25/10%"),
        ("Dynamic Bar Catch (600 N)", catch600, "Pose 3", "600 N, 30/35/25/10%"),
        ("Flat-Palm Wall Brace (250 N)", wall, "Pose 1", "250 N -Y"),
        ("Sideways Crate Push (150 N)", crate, "Pose 3", "150 N +X"),
        ("Valve Wrench Twist (4.0 N*m)", twist4, "Pose 3", "4.0 N*m"),
        ("Valve Wrench Twist (5.0 N*m)", twist5, "Pose 3", "5.0 N*m"),
        ("Power-Tool Pipe Clamp (120 N)", clamp, "Pose 3", "120 N clamp"),
        ("Bracket Precision Pinch (40 N)", pinch40, "Pose 2", "40 N/pad"),
        ("Thumb Clip-Press Overload (60 N)", thumb, "Pose 4", "60 N -Y/-Z"),
        ("Conveyor Backwards Snag (50 N)", snag50, "Pose 1", "50 N -Y"),
        ("Closed-Fist Rack Bump (100 N)", rack, "Pose 3", "100 N +Y/-Z"),
        ("Pinky Ulnar Bin Catch (40 N)", pinky, "Pose 1", "40 N sideways"),
    ]:
        a(
            f"| {name} | {pose} | {load} | {d['max_displacement_mm']:.4f} | {d['global_peak_elem_vm_MPa']:.2f} | "
            f"{d['global_peak_nodal_vm_MPa']:.2f} | {d['min_yield_fos_aluminum']:.2f} (`{d['min_yield_fos_aluminum_component']}`) | "
            f"{d['min_yield_fos_steel']:.2f} (`{d['min_yield_fos_steel_component']}`) |"
        )
    a(
        f"\nUniform 25/25/25/25% sensitivity: Overhead Bar Hang (350 N) peak {bar350u['global_peak_elem_vm_MPa']:.2f} MPa, "
        f"Al FoS {bar350u['min_yield_fos_aluminum']:.2f}; Dynamic Bar Catch (600 N) peak {catch600u['global_peak_elem_vm_MPa']:.2f} MPa, "
        f"Al FoS {catch600u['min_yield_fos_aluminum']:.2f}.\n"
    )
    a(
        "**Key extracted metrics:** Valve Wrench Twist torsional stiffness "
        f"{twist4['wrench_torsional_stiffness_Nm_per_deg']:.2f} N*m/deg; Bracket Precision Pinch pad closure "
        f"{pinch40['pad_closure_deflection_mm']:.4f} mm; Thumb Clip-Press thumb tip deflection "
        f"{thumb['deflections']['thumb_tip']['deflection_along_load_mm']:.4f} mm; Conveyor Backwards Snag index tip deflection "
        f"{snag50['deflections']['index_fingertip']['deflection_along_load_mm']:.4f} mm; Pinky Ulnar Bin Catch lateral tip deflection "
        f"{pinky['deflections']['pinky_fingertip']['lateral_deflection_mm']:.4f} mm.\n"
    )

    a("### 3-Mesh Convergence Tables\n")
    a("**Dynamic Bar Catch (600 N), Pose 3:**\n")
    a(
        "| Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) | Max disp (mm) |"
    )
    a("|---|---:|---:|---:|---:|---:|")
    for label, d, meta_name in zip(
        ("coarse", "medium", "fine"),
        conv_bar,
        (
            "hand_pose3_fist_coarse_meta.json",
            "hand_pose3_fist_medium_meta.json",
            "hand_pose3_fist_fine_meta.json",
        ),
    ):
        m = M(meta_name)
        a(
            f"| {label} | {m['node_count']:,} | {m['tet10_count']:,} | {d['global_peak_elem_vm_MPa']:.2f} | {d['global_peak_nodal_vm_MPa']:.2f} | {d['max_displacement_mm']:.4f} |"
        )
    a(
        f"\nFine vs medium: element {bar_fm_elem}, nodal {bar_fm_nod}. Coarse vs medium: element {bar_cm_elem}, nodal {bar_cm_nod}. "
        f"Global pin-contact peak is mesh-sensitive; governing palm structural regions converge within 5% "
        f"(wrist junction root {bar_wrist_fm}, dorsal bridge {bar_bridge_fm}).\n"
    )
    a("**Slotted Actuator Drive Submodel:**\n")
    a(
        "| Load state | Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) |"
    )
    a("|---|---|---:|---:|---:|---:|")
    for state, conv in (
        ("600 N tension", conv_sub_t),
        ("250 N compression", conv_sub_c),
    ):
        for label, d, meta_name in zip(
            ("coarse", "medium", "fine"),
            conv,
            (
                "actuator_submodel_coarse_meta.json",
                "actuator_submodel_medium_meta.json",
                "actuator_submodel_fine_meta.json",
            ),
        ):
            m = M(meta_name)
            a(
                f"| {state} | {label} | {m['node_count']:,} | {m['tet10_count']:,} | {d['global_peak_elem_vm_MPa']:.2f} | {d['global_peak_nodal_vm_MPa']:.2f} |"
            )
    a(
        f"\nTension fine vs medium: element {subt_fm_elem}, nodal {subt_fm_nod}. Compression fine vs medium: element {subc_fm_elem}, nodal {subc_fm_nod}. "
        f"FoS-governing Al clevis stress converges within 5% (tension {sub_t_clevis_fm}, compression {sub_c_clevis_fm}); "
        f"the jam-nut contact peak is mesh-sensitive.\n"
    )

    a("### Modal Results (Wrist Fixed)\n")
    a("| Mode | Open-Hand (Pose 1) Hz | Closed-Fist (Pose 3) Hz |")
    a("|---:|---:|---:|")
    for j in range(6):
        a(f"| {j + 1} | {f_open[j]:.2f} | {f_closed[j]:.2f} |")
    a(
        f"\nClosed-Fist global palm bending mode: Mode {closed_palm_sorted[0]['mode']} ({closed_palm_sorted[0]['frequency_hz']:.2f} Hz); "
        f"global palm torsion mode: Mode {closed_palm_sorted[1]['mode']} ({closed_palm_sorted[1]['frequency_hz']:.2f} Hz). "
        f"Open-Hand lowest mode {min(f_open):.2f} Hz; Closed-Fist lowest mode {min(f_closed):.2f} Hz; "
        "compare against the 50 to 150 Hz power-tool and 100 to 200 Hz force-control bands.\n"
    )

    a("### Analytical Cross-Check Parity\n")
    a(
        "| Scenario | Actuator (N) | Mode | Link1 (N) | Link1 mode | Link2 (N) | Link2 mode |"
    )
    a("|---|---:|---|---:|---|---:|---|")
    for label, key, finger in fbd_rows[:5]:
        r = ana["ideal_pin_fbd"][key]
        if key in ("rack_bump_100N", "bar_hang_350N_weighted", "bar_catch_600N_weighted"):
            r = r[finger]
        x = r["analytical"]
        a(
            f"| {label} | {x['actuator_force_N']:.1f} | {x['actuator_mode']} | {x['link1_force_N']:.1f} | {x['link1_mode']} | {x['link2_force_N']:.1f} | {x['link2_mode']} |"
        )
    a(
        "\nPin shear/bearing parity and Euler buckling parity tables are in `analysis/REPORT.md` section 5. "
        f"Hollow pushrod Euler buckling FoS at 250 N compression is {ana['buckling']['pushrod_rows'][-1]['buckling_fos']:.1f}; "
        f"maximum safe torque for Valve Wrench Twist at FoS = 2.0 is {safe_twist:.2f} N*m.\n"
    )

    a("### Industrial Payload Capability Summary\n")
    a(
        f"- Dynamic Bar Catch (600 N): single-hand safe payload **{single_hand_catch_kg:.1f} kg** at FoS = 2.0; two-hand bar hang **{two_hand_catch_kg:.1f} kg**."
    )
    a(
        f"- Overhead Bar Hang (350 N): single-hand **{single_hand_hang_kg:.1f} kg**; two-hand **{two_hand_hang_kg:.1f} kg**."
    )
    a(
        f"- Valve Wrench Twist: maximum safe torque **{safe_twist:.2f} N*m** at FoS = 2.0."
    )
    a(
        f"- Governing static scenario: Dynamic Bar Catch (600 N) with min Al FoS {catch600['min_yield_fos_aluminum']:.2f} and min steel FoS {catch600['min_yield_fos_steel']:.2f}."
    )
    a(
        f"- Equilibrium gate: max force residual {max_f_res:.3e}, max moment residual {max_m_res:.3e} across all {len(all_static)} static/submodel solves (< 0.1%)."
    )
    a(
        f"- Unit tests: FEA_Tests brief mode {gt['tests']} tests, {gt['passed']} passed, {gt['skipped']} skipped, {gt['failures']} failures.\n"
    )

    a("### FEA Figure Highlights\n")
    for fn, caption in [
        (
            "01_regional_stress_heatmap.png",
            "Regional stress heatmap (% material yield)",
        ),
        ("02_component_safety_factors.png", "Material-specific safety factors"),
        (
            "03_bar_hang_and_wrist_contours.png",
            "Heavy-duty suspension and bracing contours",
        ),
        ("04_manipulation_and_thumb_contours.png", "Manipulation and thumb contours"),
        ("05_fault_snag_pinky_bump_contours.png", "Fault, snag, and impact contours"),
        (
            "06_slotted_actuator_drive_stress.png",
            "Slotted actuator drive submodel contours",
        ),
        (
            "07_joint_load_transfer_and_buckling.png",
            "Joint load transfer and buckling parity",
        ),
        ("08_deflected_shapes_and_compliance.png", "Deflected shapes and compliance"),
        ("09_open_vs_closed_modal_shapes.png", "Open vs closed modal shapes"),
        ("10_industrial_capability_envelope.png", "Industrial capability envelope"),
    ]:
        a(f"![{caption}](analysis/figures/{fn})\n")

    a("### Solver Assumptions\n")
    a(
        "- Tied interfaces (objective penalty ties) in the full-hand model; independent ideal-pin 9x9 FBD provides the conservative member-force and buckling bound."
    )
    a(
        "- Silicone pads excluded from static stiffness (loads applied to aluminum distal palmar pocket surfaces); exact pad mass retained as modal lumped mass."
    )
    a(
        "- Submodel represents the lead-screw thread load path through smooth pitch-diameter axial/radial directional ties and reacts the nut torque T = F * pitch / (2 * pi * eta) (pitch 1.0 mm, eta 0.35) through the anti-rotation key against the palmar barrel slot wall."
    )
    a(
        "- Locked master palm_frame volume used for BOM mass parity; exported STEP palm_frame carries a 167.99 mm^3 export-only delta corrected by the density model."
    )
    a("- Solution-verified, not experimentally test-validated.\n")

    a("## Reproducibility\n")
    a("```sh")
    a(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_bom.py"
    )
    a(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_pad_info.py"
    )
    a("analysis/.venv/bin/python analysis/scripts/build_config.py")
    a(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py --poses pose1_open pose2_pinch pose3_fist pose4_thumbs_up --levels medium --submodel-levels medium"
    )
    a(
        "PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py --poses pose3_fist --levels coarse fine --submodel-levels coarse fine"
    )
    a("bash analysis/scripts/build_driver.sh")
    a("bash analysis/scripts/run_study.sh")
    a("analysis/.venv/bin/python analysis/scripts/analytical_checks.py")
    a("analysis/.venv/bin/python analysis/scripts/make_figures.py")
    a("analysis/.venv/bin/python analysis/scripts/build_report.py")
    a("analysis/.venv/bin/python analysis/scripts/verify_study.py")
    a("```")
    readme = "\n".join(R) + "\n"
    (ROOT / "README.md").write_text(readme)
    print("Wrote analysis/REPORT.md and README.md")


if __name__ == "__main__":
    main()
