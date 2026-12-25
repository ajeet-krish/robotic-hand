# Humanoid Dexterous Hand

<p align="center">
  <video src="animation/out/dexterous_hand_revD_stealth_red_1x1_readme.mp4" width="540" controls loop muted playsinline></video>
</p>

A right-handed five-finger dexterous robotic hand modeled as a parametric SolidCraft assembly with four verified pose STEP exports (`exports/revD/`), a five-sheet ASME Y14.5-2018 Rev D drawing package, and a standalone CrucibleFEA structural, modal, and actuator-submodel verification study.

> **Rev D locked release:** 67 bodies, 487.45 g locked BOM mass, Pose 1 open / Pose 2 4.0 mm parallel pinch / Pose 3 85 deg closed fist / Pose 4 thumbs-up. Locked Rev D CAD, STEP exports, drawings, and archive files were read-only throughout the FEA study.

| Document control | Value |
|---|---|
| Document | Rev D engineering report, README, and FEA verification study |
| Geometry | `dexterous_hand_revD.sc` (67 closed bodies), `exports/revD/hand_revD_pose1_open.step` to `hand_revD_pose4_thumbs_up.step` |
| Drawings | Five-sheet Rev D package (`drawings/sheet1_assembly_revD.png` to `sheet5_actuator_detail_revD.png`) |
| Analysis baseline | CrucibleFEA 3D direct-Gmsh 4.15.2 OCC Tet10 full-assembly study, 10 static scenarios, 2 modal poses, 1 actuator submodel, 3-mesh convergence |
| Validation status | Solution-verified; not test-validated |
| Primary evidence | `analysis/REPORT.md`, `analysis/results/*.json`, `audit/revD_kinematics_verification.json`, `audit/revD_mass_reconciliation.json` |

## Visual Overview

### Design Iteration History

| Master / V2 (Dec 17) | Rev C (Dec 21) | Rev C2 (Dec 23) |
|---|---|---|
| ![Master / V2](docs/iterations/1_master_v2_palmar_iso.png) | ![Rev C](docs/iterations/2_revC_palmar_iso.png) | ![Rev D](docs/iterations/3_revD_palmar_3q.png) |
| 45 closed bodies. Square window-frame palm, internal actuator barrels, palmar-base thumb, three poses. | 65 closed bodies. Exposed slotted lead-screw micro-actuators, revised palm and thumb chain, fourth thumbs-up pose, first drawing package. | 67 closed bodies. Shortened slotted actuators, humanoid fist kinematics, rounded joints and fingertip domes, 8-DOF thumb with coaxial pronation swivel, 4.0 mm exact pinch, five-sheet ASME Y14.5 drawing package, 487.45 g BOM, CrucibleFEA verification study. |

### Studio Renders

| Four-Pose Lineup (Open / 4.0 mm Pinch / 85 deg Fist / Thumbs-Up) |
|---|
| ![Rev D four-pose lineup](renders/robotic_hand_revD_stealth_red/07_four_pose_lineup.png) |

| Exploded Full Assembly (Dark) |
|---|
| ![Rev D exploded full assembly](renders/robotic_hand_revD_stealth_red/08_exploded_full_dark.png) |

| Slotted Actuator Macro | Pinch Nut Macro | Thumb 3-DOF Stack Macro |
|---|---|---|
| ![Slotted actuator macro](renders/robotic_hand_revD_stealth_red/04_macro_slotted_actuators.png) | ![Pinch nut macro](renders/robotic_hand_revD_stealth_red/05_macro_pinch_nut.png) | ![Thumb 3-DOF stack macro](renders/robotic_hand_revD_stealth_red/06_macro_thumb_3dof_stack.png) |

| Palm Frame | Index 4-Bar | Slotted Actuator Cutaway | Thumb 3-DOF Stack |
|---|---|---|---|
| ![Palm frame part render](renders/robotic_hand_revD_stealth_red/09_parts/part_palm_frame.png) | ![Index 4-bar part render](renders/robotic_hand_revD_stealth_red/09_parts/part_index_4bar_revD.png) | ![Slotted actuator cutaway part render](renders/robotic_hand_revD_stealth_red/09_parts/part_slotted_actuator_cutaway.png) | ![Thumb 3-DOF stack part render](renders/robotic_hand_revD_stealth_red/09_parts/part_thumb_3dof_stack.png) |

### Engineering Drawings

| Sheet 1 Assembly | Sheet 2 Palm Frame | Sheet 3 Index Finger |
|---|---|---|
| ![Sheet 1](drawings/sheet1_assembly_revD.png) | ![Sheet 2](drawings/sheet2_palm_frame_revD.png) | ![Sheet 3](drawings/sheet3_index_finger_revD.png) |
| **Sheet 4 Thumb CMC** | **Sheet 5 Actuator Detail** | |
| ![Sheet 4](drawings/sheet4_thumb_cmc_revD.png) | ![Sheet 5](drawings/sheet5_actuator_detail_revD.png) | |

## Product Summary

- **Locked Rev D BOM mass:** 487.45 g total: Al 7075-T6 452.64 g, 17-4PH H900 32.22 g, silicone pads 2.59 g.
- **Pose masses:** Pose 1 487.45 g, Pose 2 487.46 g, Pose 3 487.38 g, Pose 4 487.46 g.
- **Materials:** Al 7075-T6 (E = 71.7 GPa, nu = 0.33, rho = 2810 kg/m3, Sy = 503 MPa) for the palm frame, phalanges, links, thumb CMC housing/yoke/collar/lug, and slotted actuator housings/collars/nuts/clevises; 17-4PH H900 (E = 197 GPa, nu = 0.272, rho = 7800 kg/m3, Sy = 1170 MPa) for all pins, hollow pushrods, lead screws, and hex jam nuts; silicone elastomer pads excluded from static stiffness and retained as exact modal lumped mass.
- **Design features:** static dorsal-bridge palm chassis, four four-bar linkage fingers, palmar-radial orthogonal 2-DOF thumb CMC stack with coaxial Ø10 mm pronation swivel journal and red `thumb_pron_collar`, four exposed slotted lead-screw micro-actuators (1.0 mm pitch, anti-rotation key in palmar barrel slot), ISO wrist flange with 4x Ø6.5 mm bolt holes on Ø50 mm BCD.

## Structural and Modal FEA Verification Study

### Scope and Method

All 96 structural components (67 locked bodies with 40 individual pins resolved from 6 pin groups) are meshed directly with Gmsh 4.15.2 OCC as straight-sided quadratic Tet10 elements with positive Jacobians. The wrist is fixed at the Z = 0 ISO mounting face and 4x Ø6.5 mm bolt holes. Silicone pads are excluded from static stiffness (loads applied to aluminum distal palmar pocket surfaces) and retained as exact CAD lumped masses in modal solves. Pin-bore and locked structural interfaces use objective T10-extrapolation penalty ties (`1e9 N/m`).

| Pose | Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) |
|---|---|---:|---:|---:|---:|
| pose1_open | medium | 174,112 | 84,128 | 522,336 | 0.002748 |
| pose2_pinch | medium | 174,457 | 84,368 | 523,371 | 0.002748 |
| pose3_fist | coarse | 128,462 | 60,948 | 385,386 | 0.001486 |
| pose3_fist | medium | 173,985 | 84,083 | 521,955 | 0.002748 |
| pose3_fist | fine | 231,263 | 114,486 | 693,789 | 0.001834 |
| pose4_thumbs_up | medium | 174,402 | 84,352 | 523,206 | 0.002748 |

| Submodel Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) |
|---|---:|---:|---:|---:|
| coarse | 32,824 | 16,775 | 98,472 | 0.0214 |
| medium | 59,281 | 31,382 | 177,843 | 0.01369 |
| fine | 110,703 | 62,274 | 332,109 | 0.005 |

### Static Scenario Results (10 Named Industrial Scenarios)

| Scenario | Pose | Applied load | Max disp (mm) | Peak VM elem (MPa) | Peak VM nodal (MPa) | Min Al FoS | Min Steel FoS |
|---|---|---|---:|---:|---:|---|---|
| Overhead Bar Hang (350 N) | Pose 3 | 350 N, 30/35/25/10% | 0.2132 | 146.81 | 144.87 | 6.07 (`middle_proximal`) | 7.97 (`middle_pins_6`) |
| Dynamic Bar Catch (600 N) | Pose 3 | 600 N, 30/35/25/10% | 0.3655 | 251.67 | 248.35 | 3.54 (`middle_proximal`) | 4.65 (`middle_pins_6`) |
| Flat-Palm Wall Brace (250 N) | Pose 1 | 250 N -Y | 0.1325 | 21.42 | 19.85 | 30.28 (`palm_frame`) | 54.62 (`pinky_pins_2`) |
| Sideways Crate Push (150 N) | Pose 3 | 150 N +X | 0.1725 | 70.48 | 65.59 | 11.48 (`index_proximal`) | 16.60 (`middle_pins_6`) |
| Valve Wrench Twist (4.0 N*m) | Pose 3 | 4.0 N*m | 0.1429 | 77.91 | 75.05 | 9.91 (`pinky_proximal`) | 15.02 (`pinky_pins_7`) |
| Valve Wrench Twist (5.0 N*m) | Pose 3 | 5.0 N*m | 0.1787 | 97.39 | 93.81 | 7.93 (`pinky_proximal`) | 12.01 (`pinky_pins_7`) |
| Power-Tool Pipe Clamp (120 N) | Pose 3 | 120 N clamp | 1.0082 | 293.12 | 293.12 | 1.72 (`thumb_swivel_lug`) | 6.33 (`thumb_pins_4`) |
| Bracket Precision Pinch (40 N) | Pose 2 | 40 N/pad | 0.3489 | 135.23 | 135.23 | 4.64 (`thumb_swivel_lug`) | 8.65 (`index_pins_7`) |
| Thumb Clip-Press Overload (60 N) | Pose 4 | 60 N -Y/-Z | 0.3895 | 145.91 | 145.91 | 3.45 (`thumb_swivel_lug`) | 20.13 (`thumb_pins_3`) |
| Conveyor Backwards Snag (50 N) | Pose 1 | 50 N -Y | 0.6537 | 220.09 | 220.09 | 4.96 (`index_proximal`) | 5.32 (`index_pins_6`) |
| Closed-Fist Rack Bump (100 N) | Pose 3 | 100 N +Y/-Z | 0.0525 | 29.16 | 29.16 | 53.88 (`actuator_3_clevis`) | 40.12 (`actuator_4_screw`) |
| Pinky Ulnar Bin Catch (40 N) | Pose 1 | 40 N sideways | 0.3008 | 134.36 | 133.06 | 5.63 (`pinky_proximal`) | 8.71 (`pinky_pins_2`) |

Uniform 25/25/25/25% sensitivity: Overhead Bar Hang (350 N) peak 104.80 MPa, Al FoS 8.41; Dynamic Bar Catch (600 N) peak 179.66 MPa, Al FoS 4.91.

**Key extracted metrics:** Valve Wrench Twist torsional stiffness 129.93 N*m/deg; Bracket Precision Pinch pad closure 0.3881 mm; Thumb Clip-Press thumb tip deflection 0.2814 mm; Conveyor Backwards Snag index tip deflection 0.5379 mm; Pinky Ulnar Bin Catch lateral tip deflection 0.2891 mm.

### 3-Mesh Convergence Tables

**Dynamic Bar Catch (600 N), Pose 3:**

| Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) | Max disp (mm) |
|---|---:|---:|---:|---:|---:|
| coarse | 128,462 | 60,948 | 383.24 | 383.24 | 0.3945 |
| medium | 173,985 | 84,083 | 251.67 | 248.35 | 0.3655 |
| fine | 231,263 | 114,486 | 277.65 | 265.11 | 0.3594 |

Fine vs medium: element +10.32%, nodal +6.75%. Coarse vs medium: element +52.28%, nodal +54.31%. Global pin-contact peak is mesh-sensitive; governing palm structural regions converge within 5% (wrist junction root +0.40%, dorsal bridge +2.58%).

**Slotted Actuator Drive Submodel:**

| Load state | Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) |
|---|---|---:|---:|---:|---:|
| 600 N tension | coarse | 32,824 | 16,775 | 191.99 | 182.91 |
| 600 N tension | medium | 59,281 | 31,382 | 202.76 | 197.49 |
| 600 N tension | fine | 110,703 | 62,274 | 218.90 | 218.90 |
| 250 N compression | coarse | 32,824 | 16,775 | 80.00 | 76.21 |
| 250 N compression | medium | 59,281 | 31,382 | 84.48 | 82.29 |
| 250 N compression | fine | 110,703 | 62,274 | 91.21 | 91.21 |

Tension fine vs medium: element +7.96%, nodal +10.84%. Compression fine vs medium: element +7.96%, nodal +10.84%. FoS-governing Al clevis stress converges within 5% (tension +4.62%, compression +4.62%); the jam-nut contact peak is mesh-sensitive.

### Modal Results (Wrist Fixed)

| Mode | Open-Hand (Pose 1) Hz | Closed-Fist (Pose 3) Hz |
|---:|---:|---:|
| 1 | 364.60 | 508.79 |
| 2 | 478.37 | 530.70 |
| 3 | 504.17 | 564.90 |
| 4 | 519.45 | 572.67 |
| 5 | 546.17 | 708.97 |
| 6 | 550.64 | 817.05 |

Closed-Fist global palm bending mode: Mode 5 (708.97 Hz); global palm torsion mode: Mode 1 (508.79 Hz). Open-Hand lowest mode 364.60 Hz; Closed-Fist lowest mode 508.79 Hz; compare against the 50 to 150 Hz power-tool and 100 to 200 Hz force-control bands.

### Analytical Cross-Check Parity

| Scenario | Actuator (N) | Mode | Link1 (N) | Link1 mode | Link2 (N) | Link2 mode |
|---|---:|---|---:|---|---:|---|
| Bracket Precision Pinch (40 N) | 168.0 | tension | 235.4 | compression | 102.8 | compression |
| Overhead Bar Hang (350 N) weighted | 191.7 | compression | 221.6 | compression | 148.0 | compression |
| Overhead Bar Hang (350 N) weighted | 277.6 | compression | 271.7 | compression | 174.8 | compression |
| Dynamic Bar Catch (600 N) weighted | 328.7 | compression | 379.9 | compression | 253.8 | compression |
| Dynamic Bar Catch (600 N) weighted | 475.9 | compression | 465.8 | compression | 299.7 | compression |

Pin shear/bearing parity and Euler buckling parity tables are in `analysis/REPORT.md` section 5. Hollow pushrod Euler buckling FoS at 250 N compression is 135.1; maximum safe torque for Valve Wrench Twist at FoS = 2.0 is 19.82 N*m.

### Industrial Payload Capability Summary

- Dynamic Bar Catch (600 N): single-hand safe payload **108.3 kg** at FoS = 2.0; two-hand bar hang **216.6 kg**.
- Overhead Bar Hang (350 N): single-hand **108.3 kg**; two-hand **216.6 kg**.
- Valve Wrench Twist: maximum safe torque **19.82 N*m** at FoS = 2.0.
- Governing static scenario: Dynamic Bar Catch (600 N) with min Al FoS 3.54 and min steel FoS 4.65.
- Equilibrium gate: max force residual 7.724e-10, max moment residual 1.174e-08 across all 26 static/submodel solves (< 0.1%).
- Unit tests: FEA_Tests brief mode 151 tests, 150 passed, 1 skipped, 0 failures.

### FEA Figure Highlights

![Regional stress heatmap (% material yield)](analysis/figures/01_regional_stress_heatmap.png)

![Material-specific safety factors](analysis/figures/02_component_safety_factors.png)

![Heavy-duty suspension and bracing contours](analysis/figures/03_bar_hang_and_wrist_contours.png)

![Manipulation and thumb contours](analysis/figures/04_manipulation_and_thumb_contours.png)

![Fault, snag, and impact contours](analysis/figures/05_fault_snag_pinky_bump_contours.png)

![Slotted actuator drive submodel contours](analysis/figures/06_slotted_actuator_drive_stress.png)

![Joint load transfer and buckling parity](analysis/figures/07_joint_load_transfer_and_buckling.png)

![Deflected shapes and compliance](analysis/figures/08_deflected_shapes_and_compliance.png)

![Open vs closed modal shapes](analysis/figures/09_open_vs_closed_modal_shapes.png)

![Industrial capability envelope](analysis/figures/10_industrial_capability_envelope.png)

### Solver Assumptions

- Tied interfaces (objective penalty ties) in the full-hand model; independent ideal-pin 9x9 FBD provides the conservative member-force and buckling bound.
- Silicone pads excluded from static stiffness (loads applied to aluminum distal palmar pocket surfaces); exact pad mass retained as modal lumped mass.
- Submodel represents the lead-screw thread load path through smooth pitch-diameter axial/radial directional ties and reacts the nut torque T = F * pitch / (2 * pi * eta) (pitch 1.0 mm, eta 0.35) through the anti-rotation key against the palmar barrel slot wall.
- Locked master palm_frame volume used for BOM mass parity; exported STEP palm_frame carries a 167.99 mm^3 export-only delta corrected by the density model.
- Solution-verified, not experimentally test-validated.

## Reproducibility

```sh
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_bom.py
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_pad_info.py
analysis/.venv/bin/python analysis/scripts/build_config.py
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py --poses pose1_open pose2_pinch pose3_fist pose4_thumbs_up --levels medium --submodel-levels medium
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py --poses pose3_fist --levels coarse fine --submodel-levels coarse fine
bash analysis/scripts/build_driver.sh
bash analysis/scripts/run_study.sh
analysis/.venv/bin/python analysis/scripts/analytical_checks.py
analysis/.venv/bin/python analysis/scripts/make_figures.py
analysis/.venv/bin/python analysis/scripts/build_report.py
analysis/.venv/bin/python analysis/scripts/verify_study.py
```
