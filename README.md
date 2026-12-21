# Humanoid Dexterous Hand (Rev C)

A right-handed five-finger dexterous robotic hand modeled as a parametric SolidCraft assembly (`dexterous_hand_revC.sc`) with an invariant static dorsal-bridge palm chassis (`palm_frame`, `delta_V = 0.000 mm^3` across all poses), four verified pose states (`Pose 1 Open`, `Pose 2 Pinch`, `Pose 3 Grasp`, `Pose 4 Thumbs-Up`), four STEP exports (`exports/revC/`), and a four-sheet Rev C ASME Y14.5-2018 drawing package (`HAND-REV-C-01` through `HAND-REV-C-04`). Four linkage-driven fingers pair with a palmar-radial orthogonal two-degree-of-freedom thumb CMC stack on a closed dorsal-bridge perimeter chassis with an ISO wrist flange interface. This README documents the Rev C mechanical release and its standalone multi-pose structural and modal finite element analysis (FEA) verification study in `CrucibleFEA` (Cases A through H, 3-mesh convergence on Cases A, C, and F, 9x9 analytical FBD cross-checks, Euler buckling across all static cases, and real-world fitness-for-use assessment). No CFD or thermal-fluid analysis was performed because no fluid or thermal domain exists in the design.

<p align="center">
  <img src="https://img.shields.io/badge/SolidCraft-Rev_C_CAD-2F6F8F?style=flat-square" />
  <img src="https://img.shields.io/badge/ASME_Y14.5-2018-1F883D?style=flat-square" />
  <img src="https://img.shields.io/badge/ISO_2768-mK_General_Tolerances-8250DF?style=flat-square" />
  <img src="https://img.shields.io/badge/STEP-4_Pose_Exports-555555?style=flat-square" />
  <img src="https://img.shields.io/badge/Tet10_FEA-Cases_A_to_H-18A6B8?style=flat-square" />
  <img src="https://img.shields.io/badge/Validation-Solution_Verified-6C757D?style=flat-square" />
</p>

**Document status:** Rev C static dorsal-bridge chassis and animation-ready master (`dexterous_hand_revC.sc`) is the active release (45 component groups, 79 STEP solids, 4 verified pose states, verified collision-free ROM caps of `5 to 75 deg` for Index/Middle/Ring and `5 to 70 deg` for Pinky, and four-sheet Rev C drawings `HAND-REV-C-01` to `HAND-REV-C-04`). **Model credibility status:** solution-verified with equilibrium, 3-mesh convergence, analytical FBD/buckling/cantilever, and regression-test checks; not test-validated against physical hardware. All structural performance values in this README are taken directly from the executed CrucibleFEA study recorded in [analysis/REPORT.md](analysis/REPORT.md) and `analysis/results/`.

| Document control | Value |
|---|---|
| Document | Engineering technical report and project README (Rev C) |
| Geometry | Rev C static dorsal-bridge chassis (`dexterous_hand_revC.sc`, 45 component groups, 79 STEP solids, master saved at Pose 1 open) |
| Drawings | Rev C, four-sheet ASME Y14.5-2018 A3 package `HAND-REV-C-01` to `HAND-REV-C-04`, status Released |
| Analysis baseline | CrucibleFEA 3D direct-OCC Tet10 full-assembly study on Rev C geometry: Cases A through H static; Case D modal; coarse/medium/fine convergence on Cases A, C, and F |
| Validation status | Solution-verified; not test-validated |
| Primary evidence | [analysis/REPORT.md](analysis/REPORT.md), `analysis/results/*.json`, `audit/revC_sweep_verification.json`, `audit/revC_drawings_qa.json` |

---

## Visual Overview

### Assembled Rev C Assembly

<p align="center">
  <img src="revC/renders/full_pose1_open_palmar_iso.png" alt="Rev C Pose 1 open palmar isometric view" width="100%"/>
  <br/>
  <em>Rev C Pose 1 Open, Palmar Isometric: ISO wrist flange, static dorsal-bridge palm frame, four linkage-driven fingers, palmar-radial CMC housing and yoke, and silicone tactile pads.</em>
</p>

### Rev C Pose Gallery (Poses 1 to 4)

<table>
  <tr>
    <td width="50%" align="center">
      <img src="revC/renders/full_pose1_open_dorsal_iso.png" alt="Rev C Pose 1 open dorsal isometric view" width="100%"/>
      <br/>
      <em>Pose 1 Open, Dorsal Isometric (Static Dorsal-Bridge Chassis)</em>
    </td>
    <td width="50%" align="center">
      <img src="revC/renders/full_pose2_pinch_palmar_iso.png" alt="Rev C Pose 2 pinch palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 2 Precision Pinch, Palmar Isometric (3.99 mm parallel pad gap)</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="revC/renders/full_pose3_grasp_palmar_iso.png" alt="Rev C Pose 3 power grasp palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 3 Power Grasp, Palmar Isometric</em>
    </td>
    <td width="50%" align="center">
      <img src="revC/renders/full_pose4_thumbs_up_palmar_iso.png" alt="Rev C Pose 4 thumbs-up palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 4 Thumbs-Up, Palmar Isometric</em>
    </td>
  </tr>
</table>

### Knuckle & Section Clearances (Rev C)

<table>
  <tr>
    <td width="50%" align="center">
      <img src="revC/renders/knuckle_dorsal_closeup_pose1_open.png" alt="Rev C knuckle dorsal closeup" width="100%"/>
      <br/>
      <em>Knuckle Dorsal Closeup: Stepped MCP Pedestals &amp; Dorsal Bridge</em>
    </td>
    <td width="50%" align="center">
      <img src="revC/renders/knuckle_palmar_closeup_pose3_grasp.png" alt="Rev C knuckle palmar closeup in grasp" width="100%"/>
      <br/>
      <em>Knuckle Palmar Closeup (Pose 3 Grasp)</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="revC/renders/section_index_x-29.25_curl75.png" alt="Index section at 75 deg curl" width="100%"/>
      <br/>
      <em>Index Section (x = -29.25 mm) at 75 deg ROM Cap</em>
    </td>
    <td width="50%" align="center">
      <img src="revC/renders/section_pinky_x+29.25_curl65.png" alt="Pinky section at 65 deg curl" width="100%"/>
      <br/>
      <em>Pinky Section (x = +29.25 mm) at 65 deg Curl</em>
    </td>
  </tr>
</table>

### Rev C Four-Sheet Drawing Package

The released Rev C drawing package is `drawings/dexterous_hand_revC_drawings.pdf` with native document `drawings/dexterous_hand_revC.scdwg`, drawing source `drawings/dexterous_hand_revC_source.sc`, and 300 DPI sheet PNGs. Automated QA in `audit/revC_drawings_qa.json` confirms 0 character overlaps, 0 title-block-top text crossings, 0 text overflow, enclosed BOM total row, clear Sheet 2 18.00 and Ø63.00 labels, and exact BOM/title-block mass equality.

<table>
  <tr>
    <td width="50%" align="center">
      <a href="drawings/sheet1_assembly_revC.png"><img src="drawings/sheet1_assembly_revC.png" alt="HAND-REV-C-01 assembly and BOM drawing sheet" width="100%"/></a>
      <br/>
      <em>HAND-REV-C-01: Assembly, Poses 1 to 4, verified ROM note, and Rev C BOM (Pose 1 total 496.54 g)</em>
    </td>
    <td width="50%" align="center">
      <a href="drawings/sheet2_palm_frame_revC.png"><img src="drawings/sheet2_palm_frame_revC.png" alt="HAND-REV-C-02 palm frame chassis detail drawing sheet" width="100%"/></a>
      <br/>
      <em>HAND-REV-C-02: Rev C palm_frame chassis detail, Section A-A at Z = 27.00 mm, Section B-B at X = -35.975 mm, direct CAD dimensions, and palm mass 268.46 g</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <a href="drawings/sheet3_index_finger_revC.png"><img src="drawings/sheet3_index_finger_revC.png" alt="HAND-REV-C-03 index finger kinematic detail drawing sheet" width="100%"/></a>
      <br/>
      <em>HAND-REV-C-03: Index finger kinematic detail, phalanx scaling table, and verified 29.45 g index finger sub-assembly mass</em>
    </td>
    <td width="50%" align="center">
      <a href="drawings/sheet4_thumb_cmc_revC.png"><img src="drawings/sheet4_thumb_cmc_revC.png" alt="HAND-REV-C-04 thumb CMC stack detail drawing sheet" width="100%"/></a>
      <br/>
      <em>HAND-REV-C-04: Thumb CMC stack detail, Datum E FCFs, and 44.59 g thumb stack mass</em>
    </td>
  </tr>
</table>

### FEA Analysis Highlights (Rev C, Cases A–H)

All contour figures use actual Tet10 exterior surface triangles (no node scatter, no unconstrained 2D Delaunay bridging).

<table>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/01_component_safety_factors.png" alt="Material-specific minimum yield factor of safety across Cases A to H" width="100%"/>
      <br/>
      <em>Figure 01: Material-specific minimum yield FoS (Sy / peak VM) across Cases A–H. Log y-axis capped at 100; unloaded bars labeled <code>&gt;100 (unloaded)</code>.</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/02_joint_load_transfer.png" alt="FEA vs ideal-pin FBD joint reactions and bore bearing stress" width="100%"/>
      <br/>
      <em>Figure 02: Tied FEA vs. ideal-pin 9x9 FBD joint forces and bore bearing stresses across Pinch (40 N), Backwards Snag (40 N), and Bag Hook (150 N).</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/03_stiffness_compliance_curves.png" alt="Directional stiffness compliance curves" width="100%"/>
      <br/>
      <em>Figure 03: Linear-elastic compliance curves across Lateral (+X, 18.24 um/N), Backwards Flexion (-Y, 13.70 um/N), Normal Pinch (3.22 um/N), and Axial Poke (-Z, 0.42 um/N).</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/04_palm_cmc_stress_contours.png" alt="Rev C palm_frame and thumb_cmc_yoke exterior von Mises contours" width="100%"/>
      <br/>
      <em>Figure 04: Rev C dorsal-bridge <code>palm_frame</code> (40 N pinch, 150 N bag hook, 3.5 N*m jar twist) and <code>thumb_cmc_yoke</code> (40 N pinch, 100 N power grasp, 3.5 N*m jar twist) exterior von Mises contours.</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/05_lateral_impact_and_deflection.png" alt="Lateral impact clevis stress and deformed overlays" width="100%"/>
      <br/>
      <em>Figure 05: 50 N lateral impact <code>index_proximal</code> von Mises and undeformed wireframe vs. deflected overlays for Pinch (40 N), Lateral (50 N), and Backwards Snag (40 N).</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/06_modal_spectrum_and_shapes.png" alt="Modal spectrum and normalized mode shapes" width="100%"/>
      <br/>
      <em>Figure 06: Modes 1–6 natural frequencies (326.98 to 435.91 Hz, well above the 100–200 Hz control band) and normalized 0.0–1.0 mode shapes.</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/07_realworld_carrying_and_twist.png" alt="Real-world carrying and torsion contours" width="100%"/>
      <br/>
      <em>Figure 07: Real-world carrying and torsion exterior von Mises + deformed wireframes for Case E1 (50 N tray), Case F (150 N bag hook), and Case G (3.5 N*m jar twist).</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/08_realworld_capability_envelope.png" alt="Real-world capability envelope and actuator demand" width="100%"/>
      <br/>
      <em>Figure 08: Max safe structural payload at FoS = 2.0 alongside ideal-pin COTS linear actuator holding force (tension vs. compression).</em>
    </td>
  </tr>
</table>

---

## Contents

1. [Project Summary](#project-summary)
2. [Geometry, Kinematics, and Drawings](#geometry-kinematics-and-drawings)
3. [Structural and Modal FEA (Cases A–H)](#structural-and-modal-fea-cases-a-h)
4. [Verification Gates & Analytical Cross-Checks](#verification-gates--analytical-cross-checks)
5. [Real-World Fitness-for-Use Capability Table](#real-world-fitness-for-use-capability-table)
6. [Standards Traceability](#standards-traceability)
7. [Reproducibility and Project Structure](#reproducibility-and-project-structure)

---

## Project Summary

This project is a right-handed humanoid dexterous hand for precision pinch, power grasp, carrying, and human-scale robotic manipulation. Coordinates are in millimeters and degrees with `Z = 0` at the ISO wrist flange bottom, `+Z` distal toward the fingertips, `+Y` palmar, and `+X` ulnar.

- **Rev C Static Dorsal-Bridge Chassis:** `palm_frame` is a single invariant watertight BRep (`V = 95,704.63 mm^3` OCC / `95,536.65 mm^3` SolidCraft kernel, `delta_V = 0.000 mm^3` across all poses) with a 10 mm dorsal bridge, stepped MCP pedestals, and shortened `actuator_4_barrel` (`44 mm`) for collision-free pinky clearance.
- **Mass Breakdown (Pose 2):** Total CAD mass is **495.69 g** (`492.03 g` structural + `3.66 g` silicone pads): `Al 7075-T6` `463.32 g` (30 solids), `17-4PH H900` `28.70 g` (44 solids: 40 pins + 4 rods), and `Silicone Elastomer` `3.66 g` (5 pads).
- **Verified Collision-Free ROM:** `5 to 75 deg` for Index, Middle, and Ring fingers; `5 to 70 deg` for Pinky (`0` interference across all 45 bodies; `>= 0.5 mm` palm clearance).

---

## Geometry, Kinematics, and Drawings

- **Pose Exports (`exports/revC/`):** `hand_revC_pose1_open.step`, `hand_revC_pose2_pinch.step`, `hand_revC_pose3_grasp.step`, `hand_revC_pose4_thumbs_up.step`, and `palm_frame_revC.step`.
- **Tactile Pads:** Five replaceable silicone pads sit proud of inner concave / palmar face (`3.30 / 4.50 mm` above pocket floor). In FEA, silicone compliance is excluded and loads map uniformly onto aluminum pocket floor faces; exact pad masses are retained as point masses in modal analysis.
- **Rev C Drawing Package (`drawings/`):** Four-sheet ASME Y14.5-2018 A3 package (`HAND-REV-C-01` to `HAND-REV-C-04`), general tolerances ISO 2768-mK (`drawings/dexterous_hand_revC_drawings.pdf`, `drawings/dexterous_hand_revC.scdwg`, `drawings/dexterous_hand_revC_source.sc`). Sheet PNGs are `drawings/sheet1_assembly_revC.png`, `drawings/sheet2_palm_frame_revC.png`, `drawings/sheet3_index_finger_revC.png`, and `drawings/sheet4_thumb_cmc_revC.png`. The drawing package is generated from `dexterous_hand_revC.sc` and `audit/revC_sweep_verification.json`.
- **Rev C Drawing Masses (`audit/revC_drawings_qa.json`):** Sheet 1 Pose 1 BOM total 496.54 g with 18 grouped line items; `palm_frame` 268.46 g on Sheet 1 item 1 and Sheet 2; index finger sub-assembly 29.45 g on Sheet 3; thumb stack 44.59 g on Sheet 4. Rev C Sheet 1 also records the verified collision-free ROM summary: Index/Middle/Ring curl 5 to 75 deg and Pinky curl 5 to 70 deg maximum (>= 1.0 mm actuator rod clearance to barrel rim).

---

## Structural and Modal FEA (Cases A–H)

All 74 structural bodies (including `palm_frame`) were meshed **directly via Gmsh 4.15.2 OCC** as straight-sided linear-geometry Tet10 elements (`MeshSizeExtendFromBoundary=1`, positive Jacobians verified). Medium meshes span **65,189 to 66,306 Tet10 elements** (`402,396 to 410,094 DOFs`), solved with `CrucibleFEA` sparse direct `SimplicialLDLT` with `Z = 0` wrist + 4x Ø6.5 mm bolt-wall fixity and `1e9 N/m` objective T10-extrapolation pin-bore ties.

| Case | Pose | Applied Load | Max Disp (mm) | Peak VM (MPa) | Min Al FoS | Min Steel FoS | Dorsal Bridge VM (MPa) |
|---|---|---|---:|---:|---:|---:|---:|
| A (Pinch Peak) | Pose 2 | 40 N/pad + 12 N shear | 0.3956 | 208.08 | 3.97 (`thumb_cmc_yoke`) | 5.62 (`thumb_pins_1`) | 17.15 |
| B (Power Grasp) | Pose 3 | 100 N fingers + 50 N thumb | 0.4956 | 317.95 | 3.30 (`thumb_cmc_yoke`) | 3.68 (`thumb_pins_1`) | 6.77 |
| C (Lateral Overload) | Pose 1 | 50 N +X index tip | 0.9278 | 293.32 | 3.21 (`index_proximal`) | 3.99 (`index_pins_2`) | 97.49 |
| E1 (Tray Carry) | Pose 1 | 50 N -Y (4 fingers) | 0.2563 | 51.20 | 13.88 (`ring_proximal`) | 22.85 (`ring_pins_5`) | 12.28 |
| E1 (Palm Sens.) | Pose 1 | 30 N fingers + 20 N palm -Y | 0.1550 | 30.74 | 23.11 (`ring_proximal`) | 38.06 (`ring_pins_5`) | 7.37 |
| E2 (Back Snag Peak) | Pose 1 | 40 N -Y index tip | 0.6523 | 173.58 | 4.89 (`index_proximal`) | 6.74 (`index_pins_2`) | 23.07 |
| F (Bag Hook Peak) | Pose 3 | 150 N +Z (equal) | 0.2244 | 110.50 | 9.05 (`ring_proximal`) | 10.59 (`actuator_3_rod`) | 14.65 |
| F (Bag Weighted) | Pose 3 | 150 N +Z (30/35/25/10%) | 0.2858 | 153.56 | 8.41 (`middle_proximal`) | 7.62 (`actuator_2_rod`) | 14.23 |
| G (Jar Twist Peak) | Pose 3 | 3.5 N*m grasp-axis torque | 0.6884 | 351.93 | 2.37 (`thumb_cmc_yoke`) | 3.32 (`thumb_pins_1`) | 11.28 |
| H1 (Axial Poke) | Pose 1 | 40 N -Z index tip | 0.1035 | 41.15 | 22.42 (`index_proximal`) | 28.43 (`index_pins_6`) | 2.87 |
| H2 (Key Pinch) | Pose 2 | 30 N opposing thumb/index_middle | 0.2324 | 119.03 | 9.08 (`thumb_proximal`) | 9.83 (`thumb_pins_1`) | 24.05 |

- **Case D (Modal, Pose 1):** First 6 natural frequencies are **326.98, 366.77, 379.33, 410.70, 417.07, 435.91 Hz**. Mode 1 sits `1.63x` above the `100 to 200 Hz` force-control band; palm participation is negligible below `435.91 Hz`.

---

## Verification Gates & Analytical Cross-Checks

- **Static Equilibrium Residual Gate:** Every static and convergence solve passes `< 0.1%` (`< 1e-3`); worst residual across all 22 solves is `1.374e-09` (force) and `1.705e-09` (moment).
- **3-Mesh Tet10 Convergence:** Executed on Case A (`40 N` pinch), Case C (`50 N` lateral), and Case F (`150 N` bag hook); full tables and exact `(fine - medium)/medium` and `(coarse - medium)/medium` shifts are in [analysis/REPORT.md](analysis/REPORT.md) Section 4.1.
- **9x9 Ideal-Pin FBD & Actuator Sizing Rule:** Always size COTS linear actuators and dowel pins to ideal-pin analytical FBD loads (Case A `222.1 N` tension; Case E2 `484.9 N` tension; Case F `149.1 N` tension/finger; Case H1 `63.2 N` compression), not tied-FEA reactions.
- **Euler Critical Buckling:** Across all 16 static solves (`5.5 x 2.2 mm` Al 7075-T6 coupler bars), tied-FEA minimum buckling FoS is **22.41** (`Case_C_50N`, `index_link1`), and conservative ideal-pin 9x9 FBD minimum buckling FoS is **8.64** (`Case_E2_snag40`, `index_link1`, `P_comp = 272.62 N` vs. `P_cr = 2,355.46 N`).
- **CrucibleFEA Unit Tests (`FEA_Tests`):** `151` tests from `76` suites ran; `150` passed, `0` failed, `0` disabled (`1` optional external-backend test skipped).
- **Standalone CLI Benchmark:** `palm_frame_revC.step` was also exercised through pure `anvil` + `crucible` CLI (`sim-contract-v2`); documented in [analysis/cli_benchmark/README.md](analysis/cli_benchmark/README.md) and [analysis/cli_benchmark/tool_repo_upgrade_prompt.md](analysis/cli_benchmark/tool_repo_upgrade_prompt.md).

---

## Real-World Fitness-for-Use Capability Table

| Case | Everyday Scenario | Max Safe Payload (`FoS >= 2.0`) | Ideal-Pin Actuator Demand (FBD) | Governing Failure Mode | Verdict |
|---|---|---:|---|---|---|
| A | Precision Pinch (Pose 2) | **8.1 kg** (79 N/pad) | 222.1 N Tension | Al yield (`thumb_cmc_yoke`) | **PASS** |
| B | Power Grasp (Pose 3) | **16.8 kg** (165 N) | ~180 N Tension/finger | Al yield (`thumb_cmc_yoke`) | **PASS** |
| C | Accidental Lateral Impact | **8.2 kg** (80 N) | Out-of-plane (+X) | Al yield (`index_proximal`) | **PASS** |
| E1 | Open-Palm Tray Carry | **35.4 kg** (347 N) | ~145 N Tension/finger (at 12.5 N) | Actuator back-drive / Al yield | **CONDITIONAL (needs hard-stop)** |
| E2 | Backwards Finger Snag | **10.0 kg** (98 N) | **484.9 N Tension (~12.1:1)** | Actuator tear-out / back-drive | **CONDITIONAL (add dorsal hard-stop)** |
| F | Hook-Grip Bag Carry | **69.2 kg** (679 N) | 149.1 N Tension/finger (37.5 N) | Al yield (`ring_proximal`) | **PASS** |
| G | Jar Lid / Knob Twist | **4.14 N*m** | CMC rotary ~1.6 N*m | Al yield (`thumb_cmc_yoke`) | **PASS** |
| H1 | Axial Poke (Pose 1) | **45.7 kg** (448 N) | 63.2 N Compression | Al yield (`index_proximal`) | **PASS** |
| H2 | Lateral Key Pinch (Pose 2) | **13.9 kg** (136 N) | Out-of-plane / CMC | Al yield (`thumb_proximal`) | **PASS** |

**Dorsal Extension Hard-Stop Recommendation:** Because Pose 1 hyperextension imposes a **~12.1:1** mechanical disadvantage on the linear actuator (`484.9 N` tension for a `40 N` tip snag), a physical dorsal extension hard-stop on the MCP pedestal / proximal root is recommended for heavy open-palm carrying or wall-bracing.

---

## Standards Traceability

| Standard | Application |
|---|---|
| ASME Y14.5-2018 | Geometric dimensioning and tolerancing in `HAND-REV-C-01` to `HAND-REV-C-04` |
| ISO 2768-mK | General linear/angular tolerances on Rev C drawings |
| ASME V&V 10-2019 / V&V 20-2009 | Verification of computational solid mechanics (equilibrium, mesh convergence, analytical checks) |
| NASA-STD-7009B / NAFEMS R0098 / R0134 | Model credibility boundary (solution-verified; experimental hardware test correlation open) |
| AB-520 | Engineering verification documentation structure |

---

## Reproducibility and Project Structure

```bash
# Build Rev C static palm chassis, pose exports, and renders
bash scripts/revC_build.sh
bash scripts/revC_render.sh

# Regenerate and verify the Rev C four-sheet drawing package
python3 scripts/revC_drawings_build.py
python3 scripts/revC_drawings_qa.py
python3 -m json.tool audit/revC_sweep_verification.json > /dev/null
python3 -m json.tool audit/revC_drawings_qa.json > /dev/null
```

```text
humanoid-hand/
├── dexterous_hand_revC.sc          Rev C parametric SolidCraft master (Pose 1 open)
├── README.md                       Rev C engineering overview & FEA summary
├── AGENTS.md                       Project conventions and solver workflow
├── analysis/
│   ├── REPORT.md                   Full Rev C multi-pose structural & modal FEA report
│   ├── cli_benchmark/              Standalone anvil+crucible CLI benchmark & upgrade prompt
│   ├── figures/                    01 through 08 publication PNGs
│   ├── meshes/                     Nine direct-OCC Tet10 assembly .msh files & metadata
│   ├── results/                    Raw JSON, logs, GTest JSON, and binary fields
│   ├── scripts/                    Extraction, meshing, study, analytical, figure, report, verify scripts
│   └── src/main_hand_study.cpp     CrucibleFEA C++ multi-pose study driver
├── audit/
│   ├── revC_sweep_verification.json Rev C static chassis & collision-free ROM audit
│   └── revC_drawings_qa.json       Rev C drawing QA report (0 overlaps, 0 crossings, exact masses)
├── drawings/
│   ├── dexterous_hand_revC.scdwg   Rev C native drawing document
│   ├── dexterous_hand_revC_drawings.pdf Rev C four-sheet vector package
│   ├── dexterous_hand_revC_source.sc Rev C drawing source with four pose configurations
│   ├── sheet1_assembly_revC.png    HAND-REV-C-01 assembly, poses, BOM
│   ├── sheet2_palm_frame_revC.png  HAND-REV-C-02 palm_frame chassis detail
│   ├── sheet3_index_finger_revC.png HAND-REV-C-03 index finger detail
│   ├── sheet4_thumb_cmc_revC.png   HAND-REV-C-04 thumb CMC stack detail
├── exports/revC/                   Locked Rev C STEP exports (Poses 1–4 + palm_frame)
├── revC/renders/                   Rev C CAD renders and section cuts
└── scripts/
    ├── revC_build.sh               Rev C master and STEP export builder
    ├── revC_render.sh              Rev C render batch
    ├── revC_drawings_build.py      Rev C CAD extraction and drawing generator
    ├── revC_drawings_qa.py         Rev C pdfplumber QA gate
    └── (CAD generator and kinematic helpers)
```
