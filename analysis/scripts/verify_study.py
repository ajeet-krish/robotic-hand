#!/usr/bin/env python3
"""Consistency and acceptance gates for the Rev D CrucibleFEA study."""

import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"
FIG = ROOT / "analysis" / "figures"
MSH = ROOT / "analysis" / "meshes"


def J(name):
    with open(RES / name) as f:
        return json.load(f)


def M(name):
    with open(MSH / name) as f:
        return json.load(f)


def main():
    errors = []

    def check(cond, msg):
        if not cond:
            errors.append(msg)

    expected_static = [
        "overhead_bar_hang_350N_weighted_medium.json",
        "overhead_bar_hang_350N_uniform_medium.json",
        "dynamic_bar_catch_600N_weighted_medium.json",
        "dynamic_bar_catch_600N_uniform_medium.json",
        "flat_palm_wall_brace_250N_medium.json",
        "sideways_crate_push_150N_medium.json",
        "valve_wrench_twist_4Nm_medium.json",
        "valve_wrench_twist_5Nm_medium.json",
        "power_tool_pipe_clamp_120N_medium.json",
        "bracket_precision_pinch_40N_medium.json",
        "bracket_precision_pinch_20N_medium.json",
        "thumb_clip_press_overload_60N_medium.json",
        "conveyor_backwards_snag_50N_medium.json",
        "conveyor_backwards_snag_25N_medium.json",
        "closed_fist_rack_bump_100N_medium.json",
        "pinky_ulnar_bin_catch_40N_posX_medium.json",
        "pinky_ulnar_bin_catch_40N_negX_medium.json",
        "conv_bar_catch_coarse_600N.json",
        "conv_bar_catch_medium_600N.json",
        "conv_bar_catch_fine_600N.json",
        "slotted_actuator_drive_tension_600N_coarse.json",
        "slotted_actuator_drive_tension_600N_medium.json",
        "slotted_actuator_drive_tension_600N_fine.json",
        "slotted_actuator_drive_compression_250N_coarse.json",
        "slotted_actuator_drive_compression_250N_medium.json",
        "slotted_actuator_drive_compression_250N_fine.json",
    ]
    for fn in expected_static:
        if not (RES / fn).exists():
            errors.append(f"missing result {fn}")
    if errors:
        print("FAILED:\n" + "\n".join(errors))
        sys.exit(1)

    # 1. Equilibrium gate on every static and submodel solve
    max_f = max_m = 0.0
    for fn in expected_static:
        d = J(fn)
        e = d["equilibrium"]
        max_f = max(max_f, e["force_residual"])
        max_m = max(max_m, e["moment_residual"])
        if not (e["force_residual"] < 1e-3 and e["moment_residual"] < 1e-3):
            errors.append(f"equilibrium gate failed: {fn}")

    # 2. Material / CAD mass parity
    bom = J("bom_materials.json")
    check(bom["mass_parity"]["pass"], "BOM vs audit mass parity failed")
    check(abs(bom["total_mass_g"] - 487.45) <= 0.01, "total mass != 487.45 g")
    check(
        abs(bom["material_totals"]["Al 7075-T6"]["mass_g"] - 452.64) <= 0.01,
        "Al mass mismatch",
    )
    check(
        abs(bom["material_totals"]["17-4PH H900"]["mass_g"] - 32.22) <= 0.01,
        "steel mass mismatch",
    )
    check(
        abs(bom["material_totals"]["Silicone Elastomer"]["mass_g"] - 2.59) <= 0.01,
        "silicone mass mismatch",
    )
    cfg = J("study_config.json")
    for pose, audit_mass in (
        ("pose1_open", 487.45),
        ("pose2_pinch", 487.4633),
        ("pose3_fist", 487.3841),
        ("pose4_thumbs_up", 487.4575),
    ):
        tot = 0.0
        for n, v in cfg["cad_volumes_mm3"][pose].items():
            mat = cfg["component_material"][n]
            tot += v * cfg["materials"][mat]["rho_kg_m3"] / 1e6
        if abs(tot - audit_mass) > 0.01:
            errors.append(f"pose mass parity failed {pose}: {tot:.4f} vs {audit_mass}")

    # 3. Mesh Jacobians and Gmsh version
    for mn in (
        "hand_pose1_open_medium_meta.json",
        "hand_pose2_pinch_medium_meta.json",
        "hand_pose3_fist_coarse_meta.json",
        "hand_pose3_fist_medium_meta.json",
        "hand_pose3_fist_fine_meta.json",
        "hand_pose4_thumbs_up_medium_meta.json",
        "actuator_submodel_coarse_meta.json",
        "actuator_submodel_medium_meta.json",
        "actuator_submodel_fine_meta.json",
    ):
        m = M(mn)
        check(m["min_det6_mm6"] > 0.0, f"non-positive Jacobian in {mn}")
        check(m["gmsh_version"] == "4.15.2", f"gmsh version mismatch in {mn}")

    # 4. 3-mesh convergence (fine vs medium)
    def delta(a, b):
        return 100.0 * (a - b) / b

    conv = {}
    for label, coarse, medium, fine in (
        (
            "Dynamic Bar Catch (600 N)",
            "conv_bar_catch_coarse_600N.json",
            "conv_bar_catch_medium_600N.json",
            "conv_bar_catch_fine_600N.json",
        ),
        (
            "Slotted Actuator Drive Submodel 600 N tension",
            "slotted_actuator_drive_tension_600N_coarse.json",
            "slotted_actuator_drive_tension_600N_medium.json",
            "slotted_actuator_drive_tension_600N_fine.json",
        ),
        (
            "Slotted Actuator Drive Submodel 250 N compression",
            "slotted_actuator_drive_compression_250N_coarse.json",
            "slotted_actuator_drive_compression_250N_medium.json",
            "slotted_actuator_drive_compression_250N_fine.json",
        ),
    ):
        c, m, f = J(coarse), J(medium), J(fine)
        de = delta(f["global_peak_elem_vm_MPa"], m["global_peak_elem_vm_MPa"])
        dn = delta(f["global_peak_nodal_vm_MPa"], m["global_peak_nodal_vm_MPa"])
        conv[label] = (de, dn)
        if label == "Dynamic Bar Catch (600 N)":
            dw = delta(
                f["palm_regions"]["wrist_junction_10_to_25mm_peak_vm_MPa"],
                m["palm_regions"]["wrist_junction_10_to_25mm_peak_vm_MPa"],
            )
            db = delta(
                f["palm_regions"]["dorsal_bridge_peak_vm_MPa"],
                m["palm_regions"]["dorsal_bridge_peak_vm_MPa"],
            )
            if abs(dw) >= 5.0 or abs(db) >= 5.0:
                errors.append(
                    f"structural region convergence >5% for {label}: wrist {dw:+.2f}% bridge {db:+.2f}%"
                )
        else:
            dc = delta(
                f["component_stress"]["actuator_1_clevis"]["peak_elem_vm_MPa"],
                m["component_stress"]["actuator_1_clevis"]["peak_elem_vm_MPa"],
            )
            if abs(dc) >= 5.0:
                errors.append(
                    f"FoS-governing clevis convergence >5% for {label}: {dc:+.2f}%"
                )

    # 5. Analytical checks and signs
    ana = J("analytical_checks.json")
    sv = ana["sign_verification"]
    check(sv["pinch_actuator"] == "tension", "pinch actuator should be tension")
    check(
        sv["pinch_link1"] == "compression" and sv["pinch_link2"] == "compression",
        "pinch links should be compression",
    )
    check(sv["snag_actuator"] == "tension", "snag actuator should be tension")
    check(
        sv["snag_link1"] == "compression" and sv["snag_link2"] == "compression",
        "snag links should be compression",
    )
    check(
        sv["rack_bump_actuator"] == "compression",
        "rack bump actuator should be compression",
    )
    for key in ("pinch_40N", "snag_50N"):
        check(
            ana["ideal_pin_fbd"][key]["analytical"]["linear_residual"] < 1e-6,
            f"FBD residual {key}",
        )
    for r in ana["buckling"]["pushrod_rows"]:
        if r.get("buckling_fos") is not None:
            check(r["buckling_fos"] > 1.0, f"pushrod buckling FoS <= 1: {r}")
    check(ana["pin_shear_bearing"]["pin_diameter_mm"] == 3.0, "pin diameter mismatch")
    check(
        ana["pin_shear_bearing"]["bore_diameter_mm"] == 3.10, "bore diameter mismatch"
    )
    check(
        len(ana["per_finger_actuator_demand"]) >= 10,
        "per-finger demand entries missing",
    )

    # 6. Zero letter-code strings in deliverables
    pat = re.compile(r"\bCases?\s+[A-H]\b")
    scan_files = [
        ROOT / "analysis" / "REPORT.md",
        ROOT / "README.md",
        ROOT / "analysis" / "scripts" / "make_figures.py",
        ROOT / "analysis" / "scripts" / "analytical_checks.py",
        ROOT / "analysis" / "scripts" / "build_report.py",
        ROOT / "analysis" / "scripts" / "verify_study.py",
        ROOT / "analysis" / "scripts" / "run_study.sh",
        ROOT / "analysis" / "scripts" / "mesh_assembly.py",
        ROOT / "analysis" / "scripts" / "extract_bom.py",
        ROOT / "analysis" / "scripts" / "extract_pad_info.py",
        ROOT / "analysis" / "scripts" / "build_config.py",
    ]
    for p in scan_files:
        txt = p.read_text()
        if pat.search(txt):
            errors.append(f"letter-code string found in {p}")
    # result JSON display names
    for fn in expected_static + [
        "modal_open_hand_pose1_medium.json",
        "modal_closed_fist_pose3_medium.json",
        "analytical_checks.json",
        "figure_annotations.json",
        "gtest_results.json",
    ]:
        txt = (RES / fn).read_text()
        if pat.search(txt):
            errors.append(f"letter-code string found in JSON {fn}")
    # no Rev B/C comparison text in report/readme
    for p in (ROOT / "analysis" / "REPORT.md", ROOT / "README.md"):
        txt = p.read_text()
        if "Rev B" in txt or "Rev C" in txt:
            errors.append(f"legacy revision reference in {p}")

    # 7. Figures exist, referenced, and annotations parity
    figs = [
        "01_regional_stress_heatmap.png",
        "02_component_safety_factors.png",
        "03_bar_hang_and_wrist_contours.png",
        "04_manipulation_and_thumb_contours.png",
        "05_fault_snag_pinky_bump_contours.png",
        "06_slotted_actuator_drive_stress.png",
        "07_joint_load_transfer_and_buckling.png",
        "08_deflected_shapes_and_compliance.png",
        "09_open_vs_closed_modal_shapes.png",
        "10_industrial_capability_envelope.png",
    ]
    rep = (ROOT / "analysis" / "REPORT.md").read_text()
    readme = (ROOT / "README.md").read_text()
    for f in figs:
        p = FIG / f
        if not p.exists() or p.stat().st_size < 20000:
            errors.append(f"missing or small figure {f}")
        if f not in rep:
            errors.append(f"figure not referenced in REPORT.md: {f}")
        if f not in readme:
            errors.append(f"figure not referenced in README.md: {f}")
    ann = J("figure_annotations.json")
    check(len(ann["scenario_names"]) == 10, "figure scenario count != 10")
    catch = J("dynamic_bar_catch_600N_weighted_medium.json")
    check(
        ann["peaks"]["Dynamic Bar Catch (600 N)"]["global_peak_elem_vm_MPa"]
        == round(catch["global_peak_elem_vm_MPa"], 2),
        "figure annotation peak mismatch",
    )
    check(
        ann["modal"]["open_hz"]
        == [
            round(x, 2)
            for x in J("modal_open_hand_pose1_medium.json")["frequencies_hz"]
        ],
        "figure modal annotation mismatch",
    )

    # 8. Numerical parity across JSON, REPORT.md, README.md
    bar = J("overhead_bar_hang_350N_weighted_medium.json")
    wall = J("flat_palm_wall_brace_250N_medium.json")
    crate = J("sideways_crate_push_150N_medium.json")
    twist4 = J("valve_wrench_twist_4Nm_medium.json")
    twist5 = J("valve_wrench_twist_5Nm_medium.json")
    clamp = J("power_tool_pipe_clamp_120N_medium.json")
    pinch = J("bracket_precision_pinch_40N_medium.json")
    thumb = J("thumb_clip_press_overload_60N_medium.json")
    snag = J("conveyor_backwards_snag_50N_medium.json")
    rack = J("closed_fist_rack_bump_100N_medium.json")
    pp = J("pinky_ulnar_bin_catch_40N_posX_medium.json")
    pn = J("pinky_ulnar_bin_catch_40N_negX_medium.json")
    pinky = pp if pp["global_peak_elem_vm_MPa"] >= pn["global_peak_elem_vm_MPa"] else pn
    modal_open = J("modal_open_hand_pose1_medium.json")
    modal_closed = J("modal_closed_fist_pose3_medium.json")
    sub_t = J("slotted_actuator_drive_tension_600N_medium.json")
    sub_c = J("slotted_actuator_drive_compression_250N_medium.json")
    min_fos = lambda d: min(
        float(d["min_yield_fos_aluminum"]), float(d["min_yield_fos_steel"])
    )
    safe_twist = min(4.0 * min_fos(twist4) / 2.0, 5.0 * min_fos(twist5) / 2.0)
    single_kg = 600.0 * min_fos(catch) / 2.0 / 9.81
    common_strings = [
        "487.45",
        "452.64",
        "32.22",
        "2.59",
        f"{catch['global_peak_elem_vm_MPa']:.2f}",
        f"{catch['min_yield_fos_aluminum']:.2f}",
        f"{bar['global_peak_elem_vm_MPa']:.2f}",
        f"{wall['global_peak_elem_vm_MPa']:.2f}",
        f"{crate['global_peak_elem_vm_MPa']:.2f}",
        f"{twist4['wrench_torsional_stiffness_Nm_per_deg']:.2f}",
        f"{twist5['wrench_torsional_stiffness_Nm_per_deg']:.2f}",
        f"{safe_twist:.2f} N*m",
        f"{pinch['pad_closure_deflection_mm']:.4f}",
        f"{thumb['deflections']['thumb_tip']['deflection_along_load_mm']:.4f}",
        f"{snag['deflections']['index_fingertip']['deflection_along_load_mm']:.4f}",
        f"{pinky['deflections']['pinky_fingertip']['lateral_deflection_mm']:.4f}",
        f"{modal_open['frequencies_hz'][0]:.2f}",
        f"{modal_closed['frequencies_hz'][0]:.2f}",
        f"{sub_t['global_peak_elem_vm_MPa']:.2f}",
        f"{sub_c['global_peak_elem_vm_MPa']:.2f}",
        f"{single_kg:.1f} kg",
        f"{2 * single_kg:.1f} kg",
    ]
    for s in common_strings:
        if s not in rep:
            errors.append(f"REPORT.md parity missing: {s}")
        if s not in readme:
            errors.append(f"README.md parity missing: {s}")
    # convergence strings in report and readme
    for label, (de, dn) in conv.items():
        for s in (f"{de:+.2f}%", f"{dn:+.2f}%"):
            if s not in rep:
                errors.append(f"REPORT.md convergence parity missing {label}: {s}")
    # pin shear/bearing and buckling parity values in report
    sb = ana["pin_shear_bearing"]["cases"]["Conveyor Backwards Snag (50 N)"]["joints"][
        "Actuator_Horn"
    ]
    for s in (
        f"{sb['fea_double_shear_tau_MPa']:.2f}",
        f"{sb['fea_bore_bearing_MPa']:.2f}",
    ):
        if s not in rep:
            errors.append(f"REPORT.md pin shear/bearing parity missing {s}")
    ps = ana["buckling"]["pushrod_rows"][-1]
    if f"{ps['buckling_fos']:.1f}" not in rep:
        errors.append("REPORT.md pushrod buckling parity missing")
    # clamp / pinch / rack / pinky specific values
    for s in (
        f"{clamp['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.2f}",
        f"{clamp['component_stress']['thumb_cmc_yoke']['peak_elem_vm_MPa']:.2f}",
        f"{pinch['component_stress']['index_proximal']['peak_elem_vm_MPa']:.2f}",
        f"{thumb['component_stress']['thumb_swivel_lug']['peak_elem_vm_MPa']:.2f}",
        f"{rack['palm_regions']['actuator_anchor_clevis_peak_vm_MPa']:.2f}",
        f"{pinky['component_regions']['pinky_pip_boss_peak_vm_MPa']:.2f}",
    ):
        if s not in rep:
            errors.append(f"REPORT.md scenario metric missing {s}")

    # 9. Unit tests
    gt = J("gtest_results.json")
    if (
        gt.get("failures", 1) != 0
        or gt.get("errors", 1) != 0
        or gt.get("disabled", 1) != 0
    ):
        errors.append("gtest failures/errors/disabled nonzero")
    if gt.get("passed", 0) <= 0:
        errors.append("gtest no passing tests")

    if errors:
        print("VERIFY FAILED:")
        for e in errors:
            print(" -", e)
        sys.exit(1)
    print("VERIFY PASSED")
    print(f"  equilibrium max force {max_f:.3e}, moment {max_m:.3e}")
    for label, (de, dn) in conv.items():
        print(f"  convergence {label}: elem {de:+.2f}%, nodal {dn:+.2f}%")
    print(
        f"  total mass {bom['total_mass_g']:.2f} g; figures {len(figs)}; gtest {gt['passed']}/{gt['tests']} passed"
    )


if __name__ == "__main__":
    main()
