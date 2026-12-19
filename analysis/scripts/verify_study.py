#!/usr/bin/env python3
"""Consistency checks for the generated FEA study outputs."""
import json, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"
FIG = ROOT / "analysis" / "figures"

def J(n): return json.load(open(RES / n))

def main():
    errors = []
    # 1. equilibrium gate on all final static results
    static_files = ["caseA_pinch20_medium.json", "caseA_pinch40_medium.json", "caseB_grasp_medium.json",
                    "caseC_lateral30_medium.json", "caseC_lateral50_medium.json",
                    "conv_caseA_coarse_40N.json", "conv_caseA_medium_40N.json", "conv_caseA_fine_40N.json",
                    "conv_caseC_coarse_50N.json", "conv_caseC_medium_50N.json", "conv_caseC_fine_50N.json"]
    max_f = max_m = 0.0
    for fn in static_files:
        d = J(fn); e = d["equilibrium"]
        max_f = max(max_f, e["force_residual"]); max_m = max(max_m, e["moment_residual"])
        if not (e["force_residual"] < 1e-3 and e["moment_residual"] < 1e-3):
            errors.append(f"equilibrium gate failed {fn}")
    # 2. report consistency on key values
    rep = (ROOT / "analysis" / "REPORT.md").read_text()
    a40 = J("caseA_pinch40_medium.json"); b = J("caseB_grasp_medium.json")
    c50 = J("caseC_lateral50_medium.json"); modal = J("caseD_modal_medium.json")
    checks = [
        f"{a40['deflections']['index_pad']['normal_deflection_mm']:.4f}",
        f"{a40['global_peak_elem_vm_MPa']:.2f}",
        f"{b['global_peak_elem_vm_MPa']:.2f}",
        f"{c50['deflections']['index_fingertip']['lateral_deflection_mm']:.4f}",
        f"{modal['frequencies_hz'][0]:.2f}",
        "Fine vs Medium `(fine - medium)/medium`",
        "Coarse vs Medium `(coarse - medium)/medium`",
    ]
    for x in checks:
        if x not in rep: errors.append(f"missing report value: {x}")
    # 3. figures exist and referenced
    for name in ["01_component_safety_factors.png", "02_joint_load_transfer.png",
                 "03_stiffness_compliance_curves.png", "04_palm_cmc_stress_contours.png",
                 "05_lateral_impact_and_deflection.png", "06_modal_spectrum_and_shapes.png"]:
        p = FIG / name
        if not p.exists() or p.stat().st_size < 10000: errors.append(f"missing figure {name}")
        if name not in rep: errors.append(f"figure not referenced in REPORT.md: {name}")
    # 4. unit tests
    gt = J("gtest_results.json")
    if gt.get("failures", 1) != 0 or gt.get("errors", 1) != 0 or gt.get("disabled", 1) != 0:
        errors.append("gtest failures/errors/disabled nonzero")
    if gt.get("tests") != 104:
        errors.append(f"unexpected gtest test count {gt.get('tests')}")
    # 5. raw analytical
    ana = J("analytical_checks.json")
    if not (ana["index_4bar_fbd_40N"]["analytical"]["linear_residual"] < 1e-9):
        errors.append("FBD linear residual too high")
    print(json.dumps({"max_force_residual": max_f, "max_moment_residual": max_m,
                      "gtest_tests": gt.get("tests"), "gtest_failures": gt.get("failures"),
                      "errors": errors}, indent=2))
    if errors:
        sys.exit(1)
    print("ALL CONSISTENCY CHECKS PASSED")

if __name__ == "__main__":
    main()
