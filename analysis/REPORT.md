# Structural and Modal FEA Verification Study: 5-Finger Dexterous Robotic Hand (Rev C)

CrucibleFEA multi-pose verification study on the locked Rev C static dorsal-bridge chassis (`dexterous_hand_revC.sc` and `exports/revC/`). All dimensions in mm, forces in N, torques in N*m, stresses in MPa unless noted. Locked Rev C CAD geometry, STEP exports, and drawings were read-only.

## 1. Executive Summary

This study builds a full 45-component-group (79 STEP solids including 40 physical dowel pins and 5 silicone tactile pads) quadratic Tet10 assembly model of the Rev C humanoid hand from the three locked Rev C STEP exports. All 74 structural solids—including the Rev C static dorsal-bridge `palm_frame` (`delta_V = 0.000 mm^3` invariant across poses)—mesh **directly via Gmsh 4.15.2 OCC** as straight-sided linear-geometry 10-node tetrahedra (`MeshSizeExtendFromBoundary=1`, positive Jacobians verified) with zero surface-repair workarounds. The 5 silicone pads are excluded from structural stiffness (loads mapped uniformly onto aluminum pocket floors) and their exact CAD masses are retained as point masses for modal analysis.

Key findings on the medium mesh (65,189 to 66,306 Tet10 elements depending on pose; sparse direct `SimplicialLDLT`):

- **Case A (Pose 2 Precision Pinch, 40 N/pad + 12 N shear):** Index pad normal deflection is 0.1288 mm (compliance 3.221 um/N); thumb pad normal deflection is 0.3058 mm. Governing Al FoS is 3.97 (`thumb_cmc_yoke`) and steel FoS is 5.62 (`thumb_pins_1`).
- **Case B (Pose 3 Cylindrical Power Grasp, 100 N fingers + 50 N thumb):** Global peak element VM is 317.95 MPa; governing Al FoS is 3.30 (`thumb_cmc_yoke`) and steel FoS is 3.68 (`thumb_pins_1`).
- **Case C (Pose 1 Lateral Impact, 50 N +X):** Index fingertip lateral deflection is 0.9120 mm (compliance 18.24 um/N); governing Al FoS is 3.21 (`index_proximal`), steel FoS is 3.99 (`index_pins_2`).
- **Case D (Pose 1 Structural Modal, Wrist Fixed):** First six natural frequencies are 326.98, 366.77, 379.33, 410.70, 417.07, 435.91 Hz. Mode 1 (326.98 Hz, extended-finger bending) sits 1.63x above the 100 to 200 Hz force-control band; palm participation is negligible below 435.91 Hz.
- **Case E1 & E2 (Open-Palm Carry 50 N & Single-Finger Backwards Snag 40 N):** Tray carry is structurally benign (Al FoS 13.88; drops to 0.1550 mm max disp when 20 N is carried on the palm). At 40 N backwards snag, structural Al FoS is 4.89 (`index_proximal`), **but** the ideal-pin FBD reveals 484.9 N actuator tension (~12.1:1 leverage), so a physical dorsal extension hard-stop is strongly recommended.
- **Case F (Hook-Grip Bag Carry, 150 N +Z):** The Rev C static dorsal bridge and stepped MCP pedestals carry 150 N with 0.2244 mm max displacement, dorsal bridge peak VM 14.65 MPa, Al FoS 9.05 (`ring_proximal`), and steel FoS 10.59 (`actuator_3_rod`). Weighted 30/35/25/10% distribution yields Al FoS 8.41, steel FoS 7.62.
- **Case G (Jar Lid Twist, 3.5 N*m):** Torsional twist is 0.221 deg (stiffness 15.83 N*m/deg); `thumb_cmc_yoke` governs at Al FoS 2.37 (`212.38 MPa`), while the open-front dorsal bridge sees 11.28 MPa.
- **Case H1 & H2 (40 N Axial Poke & 30 N Key Pinch):** Axial poke is stiffest (0.0167 mm, Al FoS 22.42); lateral key pinch (auto-selected Pose 2) gives Al FoS 9.08 (`thumb_proximal`).
- **Mandatory Gates:** Maximum static equilibrium residual across all 22 static and convergence solves is 1.374e-09 (force) and 1.705e-09 (moment), well below 0.1% (`1e-3`). Unit tests (`FEA_Tests`): 151 tests ran, 151 passed, 0 failed, 0 disabled (1 optional external-backend test skipped).

## 2. Geometry, Materials, Interfaces, and Direct OCC Meshing

### 2.1 Locked Rev C Geometry and BOM Materials

Inputs: `exports/revC/hand_revC_pose1_open.step`, `exports/revC/hand_revC_pose2_pinch.step`, `exports/revC/hand_revC_pose3_grasp.step`, and `dexterous_hand_revC.sc`. `palm_frame` is a single invariant watertight BRep across all poses (`V = 95704.6346 mm^3`, `delta_V = 0.000 mm^3`). Pose 2 total CAD mass is 495.69 g (492.03 g structural + 3.66 g silicone pads). Note: the `exports/revC/*.step` `palm_frame` (`95,704.63 mm^3`, `268.93 g`, `252` faces) is `0.47 g` (`167.99 mm^3`) above the Rev C drawing Sheet 1/2 BOM (`268.46 g`, `95,536.65 mm^3`, `230` faces in `audit/revC_sweep_verification.json`) because the final STEP export incorporates the 2026-12-21 clevis cheek-web fill and outer dorsal rail trim polish pass.

| Material | E (GPa) | nu | rho (kg/m3) | Sy (MPa) | Pose 2 Mass (g) | Assignment |
|---|---:|---:|---:|---:|---:|---|
| Al 7075-T6 | 71.7 | 0.33 | 2810 | 503 | 463.32 | `palm_frame`, `thumb_cmc_yoke`, `thumb_cmc_housing`, phalanges, coupler bars, actuator barrels |
| 17-4PH H900 | 200.0 | 0.29 | 7800 | 1170 | 28.70 | 40 dowel pins and 4 linear actuator rods |
| Silicone Elastomer | rigid map | 0.45 | 1150 | n/a | 3.66 | Excluded from stiffness (loads mapped to pocket floors); exact CAD mass retained as modal point masses |

### 2.2 Constraints, Tactile Pads, and Direct OCC Meshes

- **Wrist Fixity:** All translational DOFs fixed on `Z = 0` ISO wrist flange bottom face and all 4x Ø6.5 mm bolt-hole walls (25 mm bolt circle).
- **Tactile Pads:** Silicone pads sit proud of inner concave / palmar face (3.30 / 4.50 mm above pocket floor). Loads are mapped uniformly onto aluminum pocket floor faces.
- **Pin-Bore & Locked Ties:** All 40 dowel pins are coupled to true cylindrical bore walls via objective multi-node T10-extrapolation penalty ties (`1e9 N/m`); locked actuator barrel-rod and CMC housing/yoke interfaces use projected ties (`1e9 N/m`).
- **Direct OCC Meshing:** All 74 structural solids (including `palm_frame`) meshed directly with Gmsh 4.15.2 OCC (`MeshSizeExtendFromBoundary=1`, straight-sided linear-geometry Tet10, positive Jacobians verified).

| Pose | Level | Size Factor | Palm Surface (mm) | Nodes | Tet10 | DOFs |
|---|---|---:|---:|---:|---:|---:|
| pose1_open | coarse | 1.75 | 6.50 | 92,640 | 43,792 | 277,920 |
| pose1_open | medium | 1.20 | 5.00 | 136,698 | 66,306 | 410,094 |
| pose1_open | fine | 0.92 | 3.00 | 241,108 | 125,521 | 723,324 |
| pose2_pinch | coarse | 1.75 | 6.50 | 91,239 | 43,170 | 273,717 |
| pose2_pinch | medium | 1.20 | 5.00 | 135,584 | 65,899 | 406,752 |
| pose2_pinch | fine | 0.92 | 3.00 | 239,057 | 124,578 | 717,171 |
| pose3_grasp | coarse | 1.75 | 6.50 | 90,450 | 42,814 | 271,350 |
| pose3_grasp | medium | 1.20 | 5.00 | 134,132 | 65,189 | 402,396 |
| pose3_grasp | fine | 0.92 | 3.00 | 236,873 | 123,458 | 710,619 |

## 3. Multi-Pose Static & Modal Results (Cases A through H)

### 3.1 Summary Matrix

| Case | Pose | Applied Load | Max Disp (mm) | Global Peak VM (MPa) | Min Al FoS (Component) | Min Steel FoS (Component) | Dorsal Bridge VM (MPa) |
|---|---|---|---:|---:|---|---|---:|
| A (Nominal) | Pose 2 | 20 N/pad + 6 N shear | 0.1978 | 104.04 | 7.94 (`thumb_cmc_yoke`) | 11.25 (`thumb_pins_1`) | 8.58 |
| A (Peak) | Pose 2 | 40 N/pad + 12 N shear | 0.3956 | 208.08 | 3.97 (`thumb_cmc_yoke`) | 5.62 (`thumb_pins_1`) | 17.15 |
| B (Power Grasp) | Pose 3 | 100 N fingers + 50 N thumb | 0.4956 | 317.95 | 3.30 (`thumb_cmc_yoke`) | 3.68 (`thumb_pins_1`) | 6.77 |
| C (Nominal) | Pose 1 | 30 N +X index tip | 0.5567 | 175.99 | 5.35 (`index_proximal`) | 6.65 (`index_pins_2`) | 58.50 |
| C (Overload) | Pose 1 | 50 N +X index tip | 0.9278 | 293.32 | 3.21 (`index_proximal`) | 3.99 (`index_pins_2`) | 97.49 |
| E1 (Tray Carry) | Pose 1 | 50 N -Y (4 fingers) | 0.2563 | 51.20 | 13.88 (`ring_proximal`) | 22.85 (`ring_pins_5`) | 12.28 |
| E1 (Palm Sens.) | Pose 1 | 30 N fingers + 20 N palm -Y | 0.1550 | 30.74 | 23.11 (`ring_proximal`) | 38.06 (`ring_pins_5`) | 7.37 |
| E2 (Nominal) | Pose 1 | 25 N -Y index tip | 0.4077 | 108.49 | 7.83 (`index_proximal`) | 10.78 (`index_pins_2`) | 14.42 |
| E2 (Overload) | Pose 1 | 40 N -Y index tip | 0.6523 | 173.58 | 4.89 (`index_proximal`) | 6.74 (`index_pins_2`) | 23.07 |
| F (Nominal) | Pose 3 | 100 N +Z (equal 4 fingers) | 0.1496 | 73.67 | 13.58 (`ring_proximal`) | 15.88 (`actuator_3_rod`) | 9.77 |
| F (Peak) | Pose 3 | 150 N +Z (equal 4 fingers) | 0.2244 | 110.50 | 9.05 (`ring_proximal`) | 10.59 (`actuator_3_rod`) | 14.65 |
| F (Weighted) | Pose 3 | 150 N +Z (30/35/25/10%) | 0.2858 | 153.56 | 8.41 (`middle_proximal`) | 7.62 (`actuator_2_rod`) | 14.23 |
| G (Nominal) | Pose 3 | 2.0 N*m grasp-axis torque | 0.3933 | 201.10 | 4.14 (`thumb_cmc_yoke`) | 5.82 (`thumb_pins_1`) | 6.44 |
| G (Peak) | Pose 3 | 3.5 N*m grasp-axis torque | 0.6884 | 351.93 | 2.37 (`thumb_cmc_yoke`) | 3.32 (`thumb_pins_1`) | 11.28 |
| H1 (Axial Poke) | Pose 1 | 40 N -Z index tip | 0.1035 | 41.15 | 22.42 (`index_proximal`) | 28.43 (`index_pins_6`) | 2.87 |
| H2 (Key Pinch) | Pose 2 | 30 N opposing thumb/index_middle | 0.2324 | 119.03 | 9.08 (`thumb_proximal`) | 9.83 (`thumb_pins_1`) | 24.05 |

### 3.2 Directional Deflections, Torsion & Modal Dynamics

- **Case A (40 N Pinch):** Index pad normal deflection 0.1288 mm (3.221 um/N); thumb pad 0.3058 mm; palm Z-twist -0.00029 deg.
- **Case B (100 N Power Grasp):** Per-finger distal palmar deflections: index 0.0429 mm, middle 0.0625 mm, ring 0.0594 mm, pinky 0.0333 mm; thumb pad 0.3909 mm.
- **Case C (50 N Lateral Impact):** Lateral tip deflection 0.9120 mm (compliance 18.24 um/N); MCP pedestal VM 67.02 MPa.
- **Case D (Modal, Pose 1):** Modes 1–6 = 326.98 Hz, 366.77 Hz, 379.33 Hz, 410.70 Hz, 417.07 Hz, 435.91 Hz. Lowest mode (326.98 Hz) is extended-finger bending (1.63x above 200 Hz). First palm-dominated mode lies above 435.91 Hz.
- **Case E2 (40 N Backwards Snag):** Backwards tip deflection 0.5480 mm (hyperextension compliance 13.70 um/N).
- **Case G (Jar Twist):** 2.0 N*m twist = 0.126 deg, 3.5 N*m twist = 0.221 deg; torsional stiffness = 15.83 N*m/deg.
- **Case H2 (30 N Lateral Key Pinch):** Auto-selected `pose2_pinch` (center-to-center distance 34.28 mm vs 51.51 mm in Pose 3; `index_middle` radial `-X` face area 359.3 mm2, normal `[-1, 0.0, -0.0]`). Thumb pad deflection 0.1035 mm; `index_middle` radial deflection 0.1394 mm.

![Component safety factors](figures/01_component_safety_factors.png)

![Stiffness compliance curves](figures/03_stiffness_compliance_curves.png)

![Palm and CMC contours](figures/04_palm_cmc_stress_contours.png)

![Lateral impact and deflection](figures/05_lateral_impact_and_deflection.png)

![Modal spectrum and shapes](figures/06_modal_spectrum_and_shapes.png)

![Real-world carrying and twist](figures/07_realworld_carrying_and_twist.png)

## 4. Mandatory Verification Gates & Analytical Cross-Checks

### 4.1 Global Equilibrium & 3-Mesh Tet10 Convergence

Every static and convergence solve passes the `< 0.1%` (`< 1e-3`) equilibrium gate (max force residual `1.374e-09`, max moment residual `1.705e-09`).

| Case | Mesh | Nodes | Tet10 | Tip / Pad Defl (mm) | `palm_frame` Peak VM (MPa) | Governing Clevis Peak VM (MPa) |
|---|---|---:|---:|---:|---:|---:|
| Case A 40 N pinch | coarse | 91,239 | 43,170 | 0.1526 | 30.90 | 187.44 |
| Case A 40 N pinch | medium | 135,584 | 65,899 | 0.1288 | 28.79 | 113.93 |
| Case A 40 N pinch | fine | 239,057 | 124,578 | 0.1157 | 21.57 | 90.27 |
| Case A 40 N pinch | Fine vs Medium `(fine - medium)/medium` | | | -10.21% | | |
| Case A 40 N pinch | Coarse vs Medium `(coarse - medium)/medium` | | | +18.44% | | |
| Case A 40 N pinch | Fine vs Medium `(fine - medium)/medium` | | | | -25.09% | |
| Case A 40 N pinch | Coarse vs Medium `(coarse - medium)/medium` | | | | +7.31% | |
| Case A 40 N pinch | Fine vs Medium `(fine - medium)/medium` | | | | | -20.76% |
| Case A 40 N pinch | Coarse vs Medium `(coarse - medium)/medium` | | | | | +64.52% |
| Case C 50 N lateral | coarse | 92,640 | 43,792 | 1.0779 | 106.09 | 235.60 |
| Case C 50 N lateral | medium | 136,698 | 66,306 | 0.9120 | 97.49 | 156.81 |
| Case C 50 N lateral | fine | 241,108 | 125,521 | 0.8623 | 115.58 | 116.97 |
| Case C 50 N lateral | Fine vs Medium `(fine - medium)/medium` | | | -5.45% | | |
| Case C 50 N lateral | Coarse vs Medium `(coarse - medium)/medium` | | | +18.19% | | |
| Case C 50 N lateral | Fine vs Medium `(fine - medium)/medium` | | | | +18.55% | |
| Case C 50 N lateral | Coarse vs Medium `(coarse - medium)/medium` | | | | +8.82% | |
| Case C 50 N lateral | Fine vs Medium `(fine - medium)/medium` | | | | | -25.41% |
| Case C 50 N lateral | Coarse vs Medium `(coarse - medium)/medium` | | | | | +50.24% |
| Case F 150 N bag hook | coarse | 90,450 | 42,814 | 0.2752 | 23.56 | 55.94 |
| Case F 150 N bag hook | medium | 134,132 | 65,189 | 0.2244 | 22.30 | 55.56 |
| Case F 150 N bag hook | fine | 236,873 | 123,458 | 0.2187 | 21.08 | 58.77 |
| Case F 150 N bag hook | Fine vs Medium `(fine - medium)/medium` | | | -2.56% | | |
| Case F 150 N bag hook | Coarse vs Medium `(coarse - medium)/medium` | | | +22.66% | | |
| Case F 150 N bag hook | Fine vs Medium `(fine - medium)/medium` | | | | -5.50% | |
| Case F 150 N bag hook | Coarse vs Medium `(coarse - medium)/medium` | | | | +5.65% | |
| Case F 150 N bag hook | Fine vs Medium `(fine - medium)/medium` | | | | | +5.78% |
| Case F 150 N bag hook | Coarse vs Medium `(coarse - medium)/medium` | | | | | +0.68% |

*Note on penalty-tie mesh sensitivity:* Local stress peaks right at tied cylindrical bore rims can shift with refinement as penalty tie nodal density changes; global deflections converge smoothly.

### 4.2 Ideal-Pin 9x9 Rigid-Body FBD & Actuator Sizing Rule

> **Actuator & Pin Sizing Rule:** Because bonded T10-extrapolation penalty ties carry local joint bending moments, tied-FEA pin reactions under-predict pure-pin actuation demand. Always size COTS linear actuators and dowel pins to the **ideal-pin 9x9 analytical FBD loads** below.

| Case (Index 4-Bar) | Actuator Force (N) | Mode | MCP (N) | PIP (N) | DIP (N) | Link1 (N) | Link2 (N) | Linear Residual |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| Case A: 40 N Pinch (Pose 2) | 222.14 | tension | 147.50 | 282.49 | 118.91 | 192.90 (compression) | 83.62 (compression) | 2.84e-14 |
| Case E2: 40 N Backwards Snag (Pose 1) | 484.94 | tension | 292.61 | 388.21 | 118.00 | 272.62 (compression) | 106.17 (compression) | 3.41e-13 |
| Case F: 150 N Bag Hook (37.5 N/finger, Pose 3) | 149.06 | tension | 77.08 | 72.07 | 0.00 | 38.13 (compression) | 0.00 | 5.68e-14 |
| Case H1: 40 N Axial Poke (Pose 1) | 63.15 | compression | 29.21 | 94.25 | 53.79 | 40.89 (tension) | 13.87 (tension) | 1.14e-13 |

![Joint load transfer](figures/02_joint_load_transfer.png)

### 4.3 Euler Critical Buckling, Lateral Cantilever, Double-Shear & Bearing Checks

- **Euler Buckling (`5.5 x 2.2 mm` Al 7075-T6 coupler bars, `P_cr = pi^2 E I_min / L^2`):** Across all 16 static solves (noting that backwards flexion in Cases E1/E2 flips compression between `link1` and `link2`), the tied-FEA governing minimum buckling FoS is **22.41** (`Case_C_50N`, `index_link1`, `L = 38.29 mm`, `P_comp = 105.13 N`, `P_cr = 2355.46 N`). Using conservative ideal-pin 9x9 FBD axial loads (`index_link1` under Case E2 40 N backwards snag: `P_comp = 272.62 N` vs. `P_cr = 2355.46 N`), the minimum buckling FoS is **8.64**, confirming ample buckling reserve.
- **Case C (50 N) Lateral Cantilever Check:** Nominal beam tip deflection `delta_nom = 0.1831 mm` vs FEA `0.9120 mm` (ratio 4.98x due to clevis/pin compliance); nominal root bending `23.04 MPa` vs FEA `index_proximal` peak `156.81 MPa` (Kt = 6.81).
- **Double-Shear & Bore Bearing (`Actuator_Anchor`, `d = 3.0 mm`):**
  - Case A (40 N Pinch): Tied-FEA double-shear `6.71 MPa` / bore bearing `8.33 MPa`; Ideal-pin FBD `15.71 MPa` / `19.49 MPa`.
  - Case E2 (40 N Back Snag): Tied-FEA double-shear `18.37 MPa` / bore bearing `23.12 MPa`; Ideal-pin FBD `34.30 MPa` / `43.18 MPa`.
  - Case F (150 N Bag Hook): Tied-FEA double-shear `7.66 MPa` / bore bearing `9.50 MPa`; Ideal-pin FBD `10.54 MPa` / `13.07 MPa`.

### 4.4 Unit Test Suite & Standalone CLI Benchmark

- **CrucibleFEA Unit Tests (`FEA_Tests --gtest_brief=1`):** 151 tests ran, 151 passed, 0 failures, 0 errors, 0 disabled (1 optional external-backend test skipped because no external solver backend is built).

- **Standalone `anvil` + `crucible` CLI Benchmark (`exports/revC/palm_frame_revC.step`):** Validated `sim-contract-v2` end-to-end on the single-body chassis (`anvil geometry inspect -> check -> plan -> mesh generate` -> `crucible inspect -> validate -> plan -> run`). With `solver: "eigen"`, all linear/equilibrium/reaction/energy checks passed (`1.66 s`, `814 MB`), while `crucible` flagged `10` curved-T10 negative-Jacobian elements emitted by `anvil` (`exit_code: 8`, `mesh_validity`). Full CLI gap analysis and upgrade prompt are recorded in `analysis/cli_benchmark/README.md` and `analysis/cli_benchmark/tool_repo_upgrade_prompt.md`.

## 5. Real-World Fitness-for-Use Capability Assessment

| Case | Everyday Scenario | Ref Load | Max Safe Payload (`FoS >= 2.0`) | Ideal-Pin Actuator Demand (FBD) | Governing Failure Mode | Verdict |
|---|---|---:|---:|---|---|---|
| A | Precision Pinch (Pose 2) | 40 N/pad | 8.1 kg (79 N/pad) | 222.1 N Tension | Al yield (`thumb_cmc_yoke`) | PASS |
| B | Power Grasp (Pose 3) | 100 N | 16.8 kg (165 N) | ~180 N Tension/finger | Al yield (`thumb_cmc_yoke`) | PASS |
| C | Accidental Lateral Impact | 50 N | 8.2 kg (80 N) | Out-of-plane (+X) | Al yield (`index_proximal`) | PASS |
| E1 | Open-Palm Tray Carry | 50 N | 35.4 kg (347 N) | ~145 N Tension/finger (at 12.5 N) | Actuator back-drive / Al yield | CONDITIONAL (needs hard-stop) |
| E2 | Backwards Finger Snag | 40 N | 10.0 kg (98 N) | 484.9 N Tension (~12.1:1) | Actuator tear-out / back-drive | CONDITIONAL (add dorsal hard-stop) |
| F | Hook-Grip Bag Carry | 150 N | 69.2 kg (679 N) | 149.1 N Tension/finger (37.5 N) | Al yield (`ring_proximal`) | PASS (69.2 kg static) |
| G | Jar Lid / Knob Twist | 3.5 N*m | 4.14 N*m | CMC rotary ~1.6 N*m | Al yield (`thumb_cmc_yoke`) | PASS (up to 4.14 N*m) |
| H1 | Axial Poke (Pose 1) | 40 N | 45.7 kg (448 N) | 63.2 N Compression | Al yield (`index_proximal`) | PASS |
| H2 | Lateral Key Pinch (Pose 2) | 30 N | 13.9 kg (136 N) | Out-of-plane / CMC | Al yield (`thumb_proximal`) | PASS |

**Dorsal Extension Hard-Stop Recommendation:** Although the Rev C aluminum/steel structure has ample yield margin under backwards hyperextension (`FoS = 4.89` at `40 N` in Case E2), the Pose 1 linkage geometry creates a **~12.1:1 mechanical disadvantage** (`484.9 N` actuator tension for a `40 N` fingertip snag). **A physical dorsal extension hard-stop on the MCP pedestal / proximal root is recommended** for heavy open-palm carrying or wall-bracing to offload the COTS linear actuators.

![Real-world capability envelope](figures/08_realworld_capability_envelope.png)
