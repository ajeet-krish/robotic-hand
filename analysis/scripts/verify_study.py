#!/usr/bin/env python3
"""Consistency checks for the Rev C FEA study outputs, REPORT.md, and README.md."""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"
FIG = ROOT / "analysis" / "figures"


def J(n):
    return json.load(open(RES / n))


def main():
    errors = []

    # 1. Equilibrium gate on all 22 static and convergence results
    static_files = [
        "caseA_pinch20_medium.json", "caseA_pinch40_medium.json",
        "caseB_grasp_medium.json",
        "caseC_lateral30_medium.json", "caseC_lateral50_medium.json",
        "caseE1_tray50_medium.json", "caseE1_tray50_palm20_medium.json",
        "caseE2_snag25_medium.json", "caseE2_snag40_medium.json",
        "caseF_bag100_medium.json", "caseF_bag150_medium.json", "caseF_bag150_weighted_medium.json",
        "caseG_twist20_medium.json", "caseG_twist35_medium.json",
        "caseH1_poke40_medium.json", "caseH2_key30_medium.json",
        "conv_caseA_coarse_40N.json", "conv_caseA_medium_40N.json", "conv_caseA_fine_40N.json",
        "conv_caseC_coarse_50N.json", "conv_caseC_medium_50N.json", "conv_caseC_fine_50N.json",
        "conv_caseF_coarse_150N.json", "conv_caseF_medium_150N.json", "conv_caseF_fine_150N.json",
    ]
    max_f = max_m = 0.0
    for fn in static_files:
        d = J(fn)
        e = d["equilibrium"]
        max_f = max(max_f, e["force_residual"])
        max_m = max(max_m, e["moment_residual"])
        if not (e["force_residual"] < 1e-3 and e["moment_residual"] < 1e-3):
            errors.append(f"equilibrium gate failed {fn}")

    # 2. REPORT.md checks (Rev C values, no Rev B deltas, polish items)
    rep = (ROOT / "analysis" / "REPORT.md").read_text()
    a40 = J("caseA_pinch40_medium.json")
    b = J("caseB_grasp_medium.json")
    c50 = J("caseC_lateral50_medium.json")
    modal = J("caseD_modal_medium.json")
    f150 = J("caseF_bag150_medium.json")
    g35 = J("caseG_twist35_medium.json")

    for x in [
        "Rev C",
        "static equilibrium residual",
        "proud of inner concave / palmar face (3.30 / 4.50 mm above pocket floor)",
        "65,189 to 66,306",
        f"{a40['deflections']['index_pad']['normal_deflection_mm']:.4f}",
        f"{a40['global_peak_elem_vm_MPa']:.2f}",
        f"{b['global_peak_elem_vm_MPa']:.2f}",
        f"{c50['deflections']['index_fingertip']['lateral_deflection_mm']:.4f}",
        f"{modal['frequencies_hz'][0]:.2f}",
        f"{f150['global_peak_elem_vm_MPa']:.2f}",
        f"{g35['global_peak_elem_vm_MPa']:.2f}",
        "Fine vs Medium `(fine - medium)/medium`",
        "Coarse vs Medium `(coarse - medium)/medium`",
    ]:
        if x not in rep:
            errors.append(f"missing REPORT.md item: {x}")

    if "Rev B" in rep or "revB" in rep:
        errors.append("REPORT.md contains Rev B reference")

    # 3. Figures exist and referenced
    figs = [
        "01_component_safety_factors.png",
        "02_joint_load_transfer.png",
        "03_stiffness_compliance_curves.png",
        "04_palm_cmc_stress_contours.png",
        "05_lateral_impact_and_deflection.png",
        "06_modal_spectrum_and_shapes.png",
        "07_realworld_carrying_and_twist.png",
        "08_realworld_capability_envelope.png",
    ]
    for name in figs:
        p = FIG / name
        if not p.exists() or p.stat().st_size < 10000:
            errors.append(f"missing figure {name}")
        if name not in rep:
            errors.append(f"figure not referenced in REPORT.md: {name}")

    # 4. README.md checks
    readme = (ROOT / "README.md").read_text()
    for x in [
        "Rev C",
        "5 to 75 deg",
        "5 to 70 deg",
        "Pose 4 Thumbs-Up",
        "Real-World Fitness-for-Use Capability Table",
        "No CFD or thermal-fluid analysis was performed",
        "326.98, 366.77, 379.33, 410.70, 417.07, 435.91 Hz",
    ]:
        if x not in readme:
            errors.append(f"missing README.md item: {x}")
    if "Rev B" in readme or "revB" in readme or "gt_wing_master" in readme:
        errors.append("README.md contains Rev B or legacy backup reference")

    img_links = [a or b for a, b in re.findall(r'!\[[^\]]*\]\(([^)]+)\)|<img src="([^"]+)"', readme)]
    for rel in img_links:
        if not rel.startswith("http") and not (ROOT / rel).exists():
            errors.append(f"README image link missing: {rel}")

    if (ROOT / "build" / "gt_wing_master_clean_backup.sc").exists():
        errors.append("legacy build/gt_wing_master_clean_backup.sc still exists")

    # 5. Unit tests
    gt = J("gtest_results.json")
    if gt.get("failures", 1) != 0 or gt.get("errors", 1) != 0 or gt.get("disabled", 1) != 0:
        errors.append("gtest failures/errors/disabled nonzero")

    # 6. Analytical checks & report polish assertions
    ana = J("analytical_checks.json")
    for k in ("index_4bar_fbd_40N", "index_4bar_fbd_E2_40N", "index_4bar_fbd_F_150N", "index_4bar_fbd_H1_40N"):
        if not (ana[k]["analytical"]["linear_residual"] < 1e-9):
            errors.append(f"FBD linear residual too high in {k}")
    if ana["index_4bar_fbd_40N"]["analytical"]["link1_mode"] != "compression":
        errors.append("Case A FBD link1_mode should be compression")
    if ana["index_4bar_fbd_E2_40N"]["analytical"]["link1_mode"] != "compression":
        errors.append("Case E2 FBD link1_mode should be compression")
    if ana["index_4bar_fbd_H1_40N"]["analytical"]["link1_mode"] != "tension":
        errors.append("Case H1 FBD link1_mode should be tension")
    if round(ana["euler_buckling"]["ideal_pin_governing"]["buckling_fos"], 2) != 8.64:
        errors.append("ideal-pin Euler buckling FoS should be 8.64")
    for req_rep in ("192.90 (compression)", "272.62 (compression)", "4.14 N*m", "SF = 8.64" if "SF = 8.64" in rep else "8.64", "15.71 MPa", "34.30 MPa", "10.54 MPa"):
        if req_rep not in rep:
            errors.append(f"missing polished REPORT.md item: {req_rep}")
    if "4.15 N*m" in rep or "4.15 N*m" in readme:
        errors.append("stale 4.15 N*m found in REPORT.md or README.md")

    print(json.dumps({
        "max_force_residual": max_f,
        "max_moment_residual": max_m,
        "gtest_tests": gt.get("tests"),
        "gtest_passed": gt.get("tests", 0) - gt.get("skipped", 0),
        "gtest_skipped": gt.get("skipped", 0),
        "gtest_failures": gt.get("failures"),
        "readme_images": len(img_links),
        "errors": errors,
    }, indent=2))
    if errors:
        sys.exit(1)
    print("ALL CONSISTENCY CHECKS PASSED")


if __name__ == "__main__":
    main()
