# Humanoid Dexterous Hand (Rev C)

<p align="center">
  <video src="animation/out/dexterous_hand_revC_1x1_readme.mp4" poster="revC/renders/full_pose1_open_palmar_iso.png" width="540" controls loop muted playsinline></video>
  <br/>
  <em>Rev C 1:1 product showcase (1080x1080, 60 fps, 15.5 s seamless loop, silent): simultaneous power grasp, macro slotted lead-screw wave cascade (1.0 mm/rev), radial 4.00 mm parallel precision pinch, 3/4 thumbs-up, and 65-body exploded assembly/reassembly. Direct file: <a href="animation/out/dexterous_hand_revC_1x1_readme.mp4">dexterous_hand_revC_1x1_readme.mp4</a> (3.4 MB) | <a href="animation/out/dexterous_hand_revC_1x1_master.mp4">master CRF 17</a> (6.3 MB).</em>
</p>

A right-handed five-finger dexterous robotic hand modeled as a parametric SolidCraft assembly (`dexterous_hand_revC.sc`) with an invariant static dorsal-bridge palm chassis (`palm_frame`, `delta_V = 0.000 mm^3` across all poses), four verified pose states (`Pose 1 Open`, `Pose 2 Pinch`, `Pose 3 Grasp`, `Pose 4 Thumbs-Up`), four STEP exports (`exports/revC/`), and a four-sheet Rev C ASME Y14.5-2018 A3 drawing package (`HAND-REV-C-01` through `HAND-REV-C-04`). Four linkage-driven fingers pair with a palmar-radial orthogonal two-degree-of-freedom thumb CMC stack on a closed dorsal-bridge perimeter chassis with an ISO wrist flange interface. This README is the project engineering report and documents the Rev C mechanical release alongside its standalone multi-pose structural and modal finite element analysis (FEA) verification study in `CrucibleFEA` (Cases A through H, 3-mesh convergence on Cases A, C, and F, 9x9 analytical FBD cross-checks, Euler buckling across all static cases, and real-world fitness-for-use assessment). No CFD or thermal-fluid analysis was performed because no fluid or thermal domain exists in the design.

<p align="center">
  <img src="https://img.shields.io/badge/SolidCraft-Rev_C_CAD-2F6F8F?style=flat-square" />
  <img src="https://img.shields.io/badge/ASME_Y14.5-2018-1F883D?style=flat-square" />
  <img src="https://img.shields.io/badge/ISO_2768-mK_General_Tolerances-8250DF?style=flat-square" />
  <img src="https://img.shields.io/badge/STEP-4_Pose_Exports-555555?style=flat-square" />
  <img src="https://img.shields.io/badge/Tet10_FEA-Cases_A_to_H-18A6B8?style=flat-square" />
  <img src="https://img.shields.io/badge/Validation-Solution_Verified-6C757D?style=flat-square" />
</p>

**Document status:** Rev C static dorsal-bridge chassis and animation-ready master (`dexterous_hand_revC.sc`) is the active release (45 component groups, 79 STEP solids, 4 verified pose states, collision-free ROM caps of 5 to 75 deg for Index/Middle/Ring and 5 to 70 deg for Pinky, and four-sheet Rev C drawings `HAND-REV-C-01` to `HAND-REV-C-04`).

> **Rev C actuator redesign (2026-12-21):** `dexterous_hand_revC.sc` now carries **65 closed bodies**: the eight plain barrel/rod actuator bodies were replaced by **28 exposed slotted lead-screw micro-actuator bodies** (`actuator_{1..4}_housing`, `_collar`, `_screw`, `_nut`, `_slider_rod`, `_jam_nut`, `_clevis`). `palm_frame`, the four-bar linkages, phalanges, dowel pins, Option 2 thumb CMC stack and ISO wrist flange are unchanged (37 locked bodies verified identical to the Rev C palm baseline). All 20 sweep/keyframe samples have 0 overlaps; `palm_frame` volume delta is `0.000000 mm^3`; max-curl exposed rods are 2.4929 / 2.2387 / 2.0267 / 1.9070 mm (Index/Middle/Ring/Pinky) and the lead screw telescopes inside the hollow pushrod at 0.10 mm radial clearance. Pose 1 total mass is 483.2093 g (Pose 2 484.4934 g). Evidence: `audit/revC_sweep_verification.json`, rig metadata: `audit/revC_actuator_rig_spec.json`, renders: `screenshots/revC_actuators/`, build commands: `scripts/revC_actuator_build.py` + `scripts/revC_build.sh`. 

**Model credibility status:** solution-verified with equilibrium, 3-mesh convergence, analytical FBD/buckling/cantilever, and regression-test checks; not test-validated because no experimental hardware data exist in the project. All structural performance values in this README are taken directly from the executed CrucibleFEA study recorded in [`analysis/REPORT.md`](analysis/REPORT.md) and `analysis/results/`.

| Document control | Value |
|---|---|
| Document | Engineering technical report and project README (Rev C) |
| Geometry | Rev C static dorsal-bridge chassis (`dexterous_hand_revC.sc`, 45 component groups, 79 STEP solids, master saved at Pose 1 open) |
| Drawings | Rev C, four-sheet ASME Y14.5-2018 A3 package (`HAND-REV-C-01` to `HAND-REV-C-04`), status Released |
| Analysis baseline | CrucibleFEA 3D direct-OCC Tet10 full-assembly study on Rev C geometry: Cases A through H static; Case D modal; coarse/medium/fine convergence on Cases A, C, and F |
| Validation status | Solution-verified; not test-validated |
| Primary evidence | [`analysis/REPORT.md`](analysis/REPORT.md), `analysis/results/*.json`, `audit/revC_sweep_verification.json`, `audit/revC_drawings_qa.json` |
| Revision history | Rev B: locked 45-body baseline with dynamic palm clearance cuts. Rev C: invariant static dorsal-bridge palm chassis (`delta_V = 0.000 mm^3`), shortened 44 mm pinky actuator barrel, Polish Pass 2026-12-21, Pose 4 Thumbs-Up export, four-sheet Rev C drawings, full Cases A-H FEA, and 1:1 60 fps product showcase video. |

---

## Visual Overview

### Assembled Rev C Assembly

<p align="center">
  <img src="revC/renders/full_pose1_open_palmar_iso.png" alt="Rev C Pose 1 open palmar isometric view" width="100%"/>
  <br/>
  <em>Rev C Pose 1 Open, Palmar Isometric: ISO wrist flange, static dorsal-bridge palm frame, four linkage-driven fingers, exposed palmar clevis forks, palmar-radial CMC housing and yoke, and silicone tactile pads.</em>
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

<p align="center"><em>Static palmar step-back and shortened 44 mm pinky actuator barrel clear full finger curl without pose-driven palm cuts.</em></p>

### Drawing Package Previews

<table>
  <tr>
    <td width="50%" align="center">
      <a href="drawings/sheet1_assembly_revC.png"><img src="drawings/sheet1_assembly_revC.png" alt="HAND-REV-C-01 assembly and BOM drawing sheet" width="100%"/></a>
      <br/>
      <em>Sheet 1, HAND-REV-C-01: assembly, Poses 1 to 4, verified ROM note, and Rev C BOM (496.54 g)</em>
    </td>
    <td width="50%" align="center">
      <a href="drawings/sheet2_palm_frame_revC.png"><img src="drawings/sheet2_palm_frame_revC.png" alt="HAND-REV-C-02 palm frame chassis detail drawing sheet" width="100%"/></a>
      <br/>
      <em>Sheet 2, HAND-REV-C-02: palm_frame chassis detail, Sections A-A and B-B, and palm mass 268.46 g</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <a href="drawings/sheet3_index_finger_revC.png"><img src="drawings/sheet3_index_finger_revC.png" alt="HAND-REV-C-03 index finger kinematic detail drawing sheet" width="100%"/></a>
      <br/>
      <em>Sheet 3, HAND-REV-C-03: index four-bar detail, phalanx scaling table, and 29.45 g sub-assembly mass</em>
    </td>
    <td width="50%" align="center">
      <a href="drawings/sheet4_thumb_cmc_revC.png"><img src="drawings/sheet4_thumb_cmc_revC.png" alt="HAND-REV-C-04 thumb CMC stack detail drawing sheet" width="100%"/></a>
      <br/>
      <em>Sheet 4, HAND-REV-C-04: thumb CMC stack detail, Datum E FCFs, and 44.59 g thumb stack mass</em>
    </td>
  </tr>
</table>

<p align="center"><em>Rev C ASME Y14.5-2018 A3 drawing package. Status Released; combined vector PDF at <code>drawings/dexterous_hand_revC_drawings.pdf</code>.</em></p>

### FEA Analysis Highlights (Rev C, Cases A to H)

All contour figures use actual Tet10 exterior surface triangles (no node scatter, no unconstrained 2D Delaunay bridging). No CFD or CHT simulation applies because the locked mechanical assembly has no fluid or thermal domain.

<table>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/01_component_safety_factors.png" alt="Material-specific minimum yield factor of safety across Cases A to H" width="100%"/>
      <br/>
      <em>Figure 01: Material-specific minimum yield FoS (Sy / peak VM) across Cases A to H. Log y-axis capped at 100; unloaded bars labeled <code>&gt;100 (unloaded)</code>.</em>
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
      <em>Figure 04: Rev C dorsal-bridge <code>palm_frame</code> (40 N pinch, 150 N bag hook, 3.5 N*m jar twist) and <code>thumb_cmc_yoke</code> exterior von Mises contours.</em>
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
      <em>Figure 06: Modes 1 to 6 natural frequencies (326.98 to 435.91 Hz, above the 100 to 200 Hz control band) and normalized 0.0 to 1.0 mode shapes.</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/07_realworld_carrying_and_twist.png" alt="Real-world carrying and torsion contours" width="100%"/>
      <br/>
      <em>Figure 07: Exterior von Mises and deformed wireframes for Case E1 (50 N tray), Case F (150 N bag hook), and Case G (3.5 N*m jar twist).</em>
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
2. [Product Breakdown](#product-breakdown)
3. [Configuration, Drawings, and Manufacturing](#configuration-drawings-and-manufacturing)
4. [Analysis Requirements and Verification Basis](#analysis-requirements-and-verification-basis)
5. [Structural and Modal FEA](#structural-and-modal-fea)
6. [Analysis Verification and Quality Gates](#analysis-verification-and-quality-gates)
7. [Design Implications and Real-World Usage](#design-implications-and-real-world-usage)
8. [Limitations and Risks](#limitations-and-risks)
9. [Standards Traceability](#standards-traceability)
10. [References](#references)
11. [Reproducibility and Project Structure](#reproducibility-and-project-structure)
12. [Documentation](#documentation)
13. [Appendices](#appendices)

---

## Project Summary

This project is a right-handed humanoid dexterous hand for precision pinch, power grasp, carrying, and human-scale robotic manipulation. Coordinates are in millimeters and degrees with `Z = 0` at the ISO wrist flange bottom, `+Z` distal toward the fingertips, `+Y` palmar, and `+X` ulnar.

Rev C replaces Rev B's pose-dependent palm clearance booleans with a single invariant static dorsal-bridge chassis (`palm_frame`, `V = 95,704.63 mm^3` OCC / `95,536.65 mm^3` SolidCraft kernel, `delta_V = 0.000 mm^3` across all poses), stepped MCP pedestals, a palmar step-back exposing the upper actuator rods and clevis forks, and a shortened `actuator_4_barrel` (`44 mm` vs. `48 mm`) for collision-free pinky clearance. Four linkage-driven fingers sit on a `19.5 mm` pitch and pair with an orthogonal 2-DOF palmar-radial thumb CMC stack.

### Decision Summary

| Decision item | Result | Design effect |
|---|---|---|
| Governing aluminum (manipulation) | `thumb_cmc_yoke`: FoS 3.97 pinch (40 N), 3.30 grasp (100 N + 50 N), 2.37 jar twist (3.5 N*m) | Primary aluminum strength driver and first future topology target |
| Governing steel (manipulation) | `thumb_pins_1`: FoS 5.62 pinch, 3.68 grasp, 3.32 jar twist | Size pins and actuators using ideal-pin analytical FBD loads, not tied-FEA reactions |
| Static Rev C chassis | `palm_frame` invariant (`delta_V = 0.000 mm^3`); dorsal bridge sees 14.65 MPa at 150 N bag hook | Eliminates pose-driven palm cuts; enables unrestricted 5 to 75 deg animation (5 to 70 deg pinky) |
| Backwards snag leverage | Case E2 (40 N `-Y`): Al FoS 4.89, **484.9 N ideal-pin actuator tension (~12.1:1)** | Add physical dorsal extension hard-stop on MCP pedestal / proximal root for heavy open-palm loads |
| Modal bandwidth | Modes 1 to 6: 326.98 to 435.91 Hz | Lowest extended-finger bending mode is 1.63x above the 200 Hz upper edge of the 100 to 200 Hz control band |
| Lateral vs. normal compliance | Lateral 18.24 um/N vs. normal pinch 3.22 um/N vs. axial poke 0.42 um/N | Lateral stiffness is clevis and pin dominated (4.98x prismatic beam deflection) |
| Credibility | Solution-verified; not test-validated | Perform bench load, modal, and cyclic testing before production release |

### Headline Performance Summary (Medium Mesh)

| Case | Pose | Applied Load | Max Disp (mm) | Peak VM (MPa) | Min Al FoS | Min Steel FoS | Dorsal Bridge VM (MPa) |
|---|---|---|---:|---:|---:|---:|---:|
| A (Pinch Peak) | Pose 2 | 40 N/pad + 12 N shear | 0.3956 | 208.08 | 3.97 (`thumb_cmc_yoke`) | 5.62 (`thumb_pins_1`) | 17.15 |
| B (Power Grasp) | Pose 3 | 100 N fingers + 50 N thumb | 0.4956 | 317.95 | 3.30 (`thumb_cmc_yoke`) | 3.68 (`thumb_pins_1`) | 6.77 |
| C (Lateral Overload) | Pose 1 | 50 N +X index tip | 0.9278 | 293.32 | 3.21 (`index_proximal`) | 3.99 (`index_pins_2`) | 97.49 |
| F (Bag Hook Peak) | Pose 3 | 150 N +Z (equal) | 0.2244 | 110.50 | 9.05 (`ring_proximal`) | 10.59 (`actuator_3_rod`) | 14.65 |
| G (Jar Twist Peak) | Pose 3 | 3.5 N*m grasp-axis torque | 0.6884 | 351.93 | 2.37 (`thumb_cmc_yoke`) | 3.32 (`thumb_pins_1`) | 11.28 |
| D (Modal) | Pose 1 | Wrist fixed, full mass | n/a | n/a | n/a | n/a | Frequencies 326.98 to 435.91 Hz |

The full 16-row static matrix, 3-mesh convergence tables, analytical checks, and limitations are in Sections 5, 6, and 8 and in [`analysis/REPORT.md`](analysis/REPORT.md).

---

## Product Breakdown

| Subsystem | Geometry | Function |
|---|---|---|
| `palm_frame` | One closed static dorsal-bridge perimeter frame, 10 mm dorsal bridge, stepped MCP pedestals, ISO wrist flange, CMC boss | Primary invariant chassis, wrist mount, actuator reaction rail, finger and thumb mounting |
| Wrist interface | Ø63.0 mm OD x 10.0 mm thick flange, Ø50.0 mm BCD, 4x Ø6.50 mm through holes at 45 deg, Ø16.0 mm bore | Base mounting to robot forearm; fixed in all FEA load cases |
| Four fingers | Index, middle, ring, pinky on 19.5 mm pitch; MCP X = -29.25, -9.75, +9.75, +29.25 mm; MCP Z = 92, 96, 93, 86 mm | Precision pinch, power grasp, and carrying contact members |
| Four-bar linkages | Link1 and link2 coupler bars per finger, 2.20 mm x 5.50 mm section, Ø3.00 mm dowel pins in Ø3.10 H7 bores | Couple linear actuator pushrod motion to phalanx curl |
| Thumb CMC stack | Orthogonal 2-DOF palmar-radial stack at seat (-44, 14, 27.0297) mm, outer axis +Y, inner hinge world X | Opposition and flexion of the thumb |
| Thumb phalanges | Proximal 34.0 mm joint-to-joint, distal 26.0 mm pivot-to-tip, IP pin Ø3.0 x 15.0 mm flush, `thumb_link1` pitch 39.14 mm | Planar thumb IP chain and tactile contact |
| Actuators 1 to 4 | Four coaxial exposed slotted lead-screw micro-actuators: dark motor/encoder can + slotted guide barrel (`OD 10.0`, `ID 6.8`, palmar slot 3.2 wide) + brass gland collar + steel lead screw (1.0 mm pitch, 0.35 mm annular grooves); brass traveling nut + key, hollow steel telescoping pushrod (OD 4.7, ID 3.4), steel hex jam nut (AF 6.5 x 2.0) and brass clevis yoke pinned to the horn | Drive finger four-bar linkages through the palmar window; nuts visibly ride the palmar slots |
| Pins | Forty physical dowel pin solids, 17-4PH H900 steel, Ø3.0 mm nominal | Revolute joints and coupler pivots |
| Tactile pads | Five replaceable silicone pads (4 finger + 1 thumb), 3.30 / 4.50 mm above pocket floor | Contact surface; excluded from FEA stiffness, retained as exact modal point masses |

### Key Dimensions

| Parameter | Value |
|---|---|
| Overall height (Pose 1) | 191.21 mm, wrist flange Z = 0 to middle fingertip tangent |
| Wrist flange | Ø63.00 mm OD x 10.00 mm thick, Ø50.00 mm BCD, 4x Ø6.50 mm thru holes at 45 deg, Ø16.00 mm bore |
| Palm reference envelope | 88.0 mm reference width (98.0 mm w/ CMC boss), 28.0 mm thickness, 10.0 mm dorsal bridge |
| Finger pitch & scales | 19.5 mm pitch; index 0.94, middle 1.00, ring 0.95, pinky 0.78 |
| Linkage bar section | 2.20 mm thick x 5.50 mm wide; pin bore Ø3.10 H7; dowel pin Ø3.00 mm |
| Actuator stack (Rev C redesign) | `s_barrel_top` 48.5 / 49.0 / 48.0 / 42.4 mm (Index/Middle/Ring/Pinky); strokes 15.378 / 15.592 / 15.368 / 14.561 mm; max-curl exposed rod 2.493 / 2.239 / 2.027 / 1.907 mm; lead screw pitch 1.0 mm/rev |
| Thumb CMC seat | (-44.00, 14.00, 27.0297) mm; pivot offset 25.7524 mm along +Y |
| Mass breakdown (Pose 2 STEP) | 495.69 g total (492.03 g structural + 3.66 g silicone pads) |
| Drawing BOM mass (Pose 1) | 496.54 g total (`palm_frame` 268.46 g; index sub-assembly 29.45 g; thumb stack 44.59 g) |

---

## Exposed Slotted Lead-Screw Micro-Actuators (Rev C Redesign)

Each finger `k` (1 = Index, 2 = Middle, 3 = Ring, 4 = Pinky) is driven by a two-sub-group coaxial actuator aligned on `u_act = (P_horn - P_rear) / ||P_horn - P_rear||` from the fixed lower palm anchor pin `P_rear` to the moving proximal horn pin `P_horn`:

- **Stationary aiming sub-group (pivots on `P_rear`):** `actuator_k_housing` (Anodized 7075 Dark Gray) is a base clevis lug with an `Ø3.10 H7` bore on the anchor pin, a `Ø4.4` neck, a rear encoder endcap (Ø9.8) and seam groove, a micro-BLDC can (Ø9.9), a gearbox step collar (Ø10.2) and a slotted guide barrel (OD 10.0, ID 6.8) with a 3.2 mm wide longitudinal anti-rotation slot with rounded ends milled through the palmar (+Y) wall. `actuator_k_collar` (C36000 Brass) is the stepped gland collar / wiper bushing (Ø10.1 base flange, 2.5 mm tall, Ø5.0 bore = 0.15 mm radial clearance on the pushrod). `actuator_k_screw` (17-4PH Steel) is the Ø3.2 mm stationary lead screw with 23 / 23 / 23 / 20 annular trapezoidal thread grooves (1.0 mm pitch, 0.35 mm radial depth) and 0.10 mm radial clearance inside the hollow pushrod.
- **Translating sub-group (slides along `u_act` with `P_horn`):** `actuator_k_nut` (C36000 Brass) is the 5.0 mm long traveling nut (Ø6.4 = 0.20 mm radial clearance in the barrel bore, Ø3.4 bore = 0.10 mm radial clearance on the screw) with an integral 2.9 mm wide palmar guide key 0.20 mm proud of the barrel OD. `actuator_k_slider_rod` (17-4PH Steel) is the hollow telescoping pushrod (OD 4.7, ID 3.4). `actuator_k_jam_nut` (17-4PH Steel) is the AF 6.5 x 2.0 mm hex locknut seated under the yoke. `actuator_k_clevis` (C36000 Brass) is the clevis yoke with a `Ø3.10 H7` bore on `P_horn` and a 6.0 mm base seat below the pin.

| Finger | L(5 deg) mm | L(max curl) mm | Stroke mm | `s_motor_top` / `s_barrel_top` mm | Slot span mm | Max-curl exposed rod mm |
|---|---:|---:|---:|---:|---:|---:|
| Index | 76.871 | 61.493 (75 deg) | 15.378 | 20.0 / 48.5 | 23.122 to 47.500 | 2.493 |
| Middle | 77.331 | 61.739 (75 deg) | 15.592 | 20.0 / 49.0 | 23.408 to 48.000 | 2.239 |
| Ring | 75.895 | 60.527 (75 deg) | 15.368 | 20.0 / 48.0 | 22.632 to 47.000 | 2.027 |
| Pinky | 69.368 | 54.807 (70 deg) | 14.561 | 18.0 / 42.4 | 19.039 to 41.600 | 1.907 |

**Rig coupling.** All actuator bodies are modelled in a canonical frame (Z = `u_act`, +Y = palmar perpendicular, Z origin at `P_rear`) and rigidly placed at every rebuild by `R_y(atan2(ux, uz)) * R_x(-asin(uy))`, then translated by `P_rear` (stator) or `P_rear + u_act * dL` (translator) with `dL = L(curl) - L(5 deg)`. For Blender/video the screw spin is `theta_screw_deg = 360 * (L(curl) - L(5 deg)) / 1.0` (lead 1.0 mm/rev). Full rig metadata, per-body roles and stations are in `audit/revC_actuator_rig_spec.json`. Visual QA renders are in `screenshots/revC_actuators/` (palmar macro close-ups at Pose 1, mid-wave [5, 35, 65, 70] and Pose 3; YZ cutaways of Index at X = -29.25 and Pinky at X = +29.25 at 5 deg and max curl).

---

## Configuration, Drawings, and Manufacturing

### Pose Configurations

| Parameter | Pose 1: Open | Pose 2: Pinch | Pose 3: Grasp | Pose 4: Thumbs-Up |
|---|---:|---:|---:|---:|
| `index_curl_deg` | 5 | 72 | 60 | 60 |
| `middle_curl_deg` | 5 | 20 | 60 | 60 |
| `ring_curl_deg` | 5 | 30 | 60 | 60 |
| `pinky_curl_deg` | 5 | 40 | 60 | 60 |
| `thumb_opp_deg` | 80 | 65 | 45 | 80 |
| `thumb_curl_deg` | 5 | 0.4259935485 | -10 | 5 |
| STEP export (`exports/revC/`) | `hand_revC_pose1_open.step` | `hand_revC_pose2_pinch.step` | `hand_revC_pose3_grasp.step` | `hand_revC_pose4_thumbs_up.step` |

### Bill of Materials (Material Summary, Pose 2 STEP)

| # | Material | E (GPa) | nu | Density (kg/m^3) | Sy (MPa) | Pose 2 Mass (g) | Solid Count | Assigned Components |
|---|---|---:|---:|---:|---:|---:|---:|---|
| 1 | Al 7075-T6 | 71.7 | 0.33 | 2810 | 503 | 463.32 | 30 | `palm_frame`, `thumb_cmc_yoke`, `thumb_cmc_housing`, phalanges, coupler bars, actuator barrels |
| 2 | 17-4PH H900 Steel | 200.0 | 0.29 | 7800 | 1170 | 28.70 | 44 | 40 dowel pins and 4 linear actuator rods |
| 3 | Silicone Elastomer | rigid map | 0.45 | 1150 | n/a | 3.66 | 5 | 4 finger pads and 1 thumb tactile pad |
| **Total** | | | | | | **495.69** | **79** | 45 BOM component groups |

*Note:* The `exports/revC/*.step` `palm_frame` (`95,704.63 mm^3`, `268.93 g`, `252` faces) is `0.47 g` (`167.99 mm^3`) above the Rev C drawing Sheet 1/2 BOM (`268.46 g`, `95,536.65 mm^3`, `230` faces in `audit/revC_sweep_verification.json`) because the final STEP export incorporates the 2026-12-21 clevis cheek-web fill and outer dorsal rail trim polish pass.

### Drawing Package and Release Status

The released Rev C drawing package contains four standalone ISO A3 landscape sheets per ASME Y14.5-2018 and ISO 2768-mK (`drawings/dexterous_hand_revC_drawings.pdf`, native `drawings/dexterous_hand_revC.scdwg`, source `drawings/dexterous_hand_revC_source.sc`).

| Sheet | Drawing ID | Title | PNG Preview | Sheet Contents |
|---|---|---|---|---|
| 1/4 | `HAND-REV-C-01` | DEXTEROUS HAND ASSY & BOM | `drawings/sheet1_assembly_revC.png` | Assembly, Poses 1 to 4, verified ROM note, 18-line-item BOM (Pose 1 total 496.54 g) |
| 2/4 | `HAND-REV-C-02` | PALM FRAME CHASSIS DETAIL | `drawings/sheet2_palm_frame_revC.png` | Rev C `palm_frame`, Section A-A (`Z = 27.00 mm`), Section B-B (`X = -35.975 mm`), mass 268.46 g |
| 3/4 | `HAND-REV-C-03` | INDEX FINGER KINEMATIC DETAIL | `drawings/sheet3_index_finger_revC.png` | Index four-bar detail, phalanx scaling table, 29.45 g sub-assembly mass |
| 4/4 | `HAND-REV-C-04` | THUMB CMC STACK DETAIL | `drawings/sheet4_thumb_cmc_revC.png` | Orthogonal 2-DOF CMC stack, Datum E FCFs, 44.59 g thumb stack mass |

Automated QA in `audit/revC_drawings_qa.json` confirms 0 character overlaps, 0 title-block-top text crossings, 0 text overflow, enclosed BOM total row, clear Sheet 2 `18.00` and `Ø63.00` labels, and exact BOM/title-block mass equality.

### CAD Build and Parametric System

The Rev C master is built directly on the locked Rev B design using `revC/revC_palm_commands.json` and `scripts/revC_build.sh`. Key Rev C modifications include suppressing all pose-driven `PalmClearance_*` features, adding the palmar step-back (`RevC_StepBackCut`) and dorsal bridge (`RevC_BridgeSketch`), trimming the outer dorsal rails flush to the Index (`83 mm`) and Pinky (`77 mm`) decks with `R4.0` blends, filling MCP cheek webs, and shortening `actuator_4_barrel` to `44 mm`.

### Design and Manufacturing Notes

| Item | Configuration or requirement |
|---|---|
| Structural aluminum | Al 7075-T6 (satin or dark anodized Type II/III per MIL-A-8625; H7 pin bores masked) |
| Pins and pushrods | 17-4PH H900 stainless steel, Ø3.00 mm nominal dowel pins in Ø3.10 H7 bores |
| Tactile pads | Replaceable silicone elastomer pads seated 3.30 / 4.50 mm above aluminum pocket floors |
| Surface finish | General machined Ra 1.6 um; pin bores and bearing seats Ra 0.8 um; break sharp edges 0.25 mm max |
| Pinky barrel clearance | At 75 deg curl, fork-to-barrel-rim clearance is 0.484 mm; >= 1.0 mm rim clearance holds up to 71.0 deg |

### Geometry and Model Quality Checks

| Check | Result |
|---|---|
| Watertight bodies | PASS, 45 closed component groups / 79 STEP solids across all poses |
| Invariant `palm_frame` | PASS, `delta_V = 0.000 mm^3`, `delta_mass = 0.000 g` across sweep |
| Pairwise volume interference | PASS, 0 overlaps across all 45 bodies |
| Pose 2 pinch gap | PASS, `3.988 mm` against `4.0 mm` target |
| Pose 3 thumb-to-finger clearance | PASS, `17.4221 mm` (`middle_proximal` to `thumb_distal`) against `5.0 mm` target |
| Rev C drawing QA (`audit/revC_drawings_qa.json`) | PASS, 0 overlaps, 0 crossings, 0 overflow, exact mass equality |

### Study Data Package

| File | Contents | Intended use |
|---|---|---|
| `exports/revC/hand_revC_pose1_open.step` | 79 solids, Pose 1 Open | Cases C, D, E1, E2, H1 FEA, CAD review, renders |
| `exports/revC/hand_revC_pose2_pinch.step` | 79 solids, Pose 2 Pinch | Cases A, H2 FEA, precision pinch review |
| `exports/revC/hand_revC_pose3_grasp.step` | 79 solids, Pose 3 Grasp | Cases B, F, G FEA, power grasp / carry / twist review |
| `exports/revC/hand_revC_pose4_thumbs_up.step` | 79 solids, Pose 4 Thumbs-Up | Release pose export |
| `exports/revC/palm_frame_revC.step` | Single invariant chassis solid | Standalone `anvil` + `crucible` CLI benchmark |
| `animation/out/dexterous_hand_revC_1x1_master.mp4` | 1080x1080, 60 fps, 23.95 s, CRF 17 (7.1 MB) | Social master (LinkedIn / X) |
| `animation/out/dexterous_hand_revC_1x1_readme.mp4` | 1080x1080, 60 fps, 23.95 s, CRF 22 (3.8 MB) | GitHub README embed (< 10 MB) |

---

## Analysis Requirements and Verification Basis

| ID | Requirement or acceptance criterion | Verification method | Result | Basis or source |
|---|---|---|---|---|
| R1 | Static invariant `palm_frame`, 45 closed groups, zero interference | SolidCraft sweep audit (`audit/revC_sweep_verification.json`) | PASS (`delta_V = 0.000 mm^3`, 0 overlaps) | Project geometry requirement; ASME Y14.100-2017 |
| R2 | Four-sheet Rev C ASME Y14.5-2018 A3 drawing package | `scripts/revC_drawings_qa.py` pdfplumber QA | PASS (0 overlaps, 0 overflow, 0 crossings) | ASME Y14.5-2018; ISO 2768-mK |
| R3 | Direct-OCC Tet10 meshing of all 74 structural solids | Gmsh 4.15.2 OCC, straight-sided T10, Jacobian check | PASS (9 meshes, positive Jacobians) | ASME V&V 10-2019; NAFEMS R0098 |
| R4 | Wrist fixity at `Z = 0` flange bottom and 4x Ø6.5 mm bolt walls | Driver boundary-condition verification | PASS on all static and modal solves | Project boundary condition |
| R5 | Static equilibrium residual < 0.1% (`1e-3`) on all solves | Reaction force/moment vs. applied load check | PASS (max force `1.374e-09`, moment `1.705e-09`) | ASME V&V 10-2019 |
| R6 | First dry modal frequency above 100 to 200 Hz control band | Case D undamped wrist-fixed modal solve | PASS (Mode 1 = `326.98 Hz`, 1.63x above 200 Hz) | Project modal requirement |
| R7 | 3-mesh Tet10 convergence on Cases A, C, and F | Coarse / medium / fine solves and `%` shifts | COMPLETE (reported in Section 6) | ASME V&V 10-2019; NAFEMS R0098 |
| R8 | Analytical 9x9 FBD, Euler buckling, cantilever, and bearing checks | `analysis/scripts/analytical_checks.py` | PASS (FBD res <= `3.41e-13`; min buckling FoS 8.64) | AB-520 hand-calculation verification |
| R9 | CrucibleFEA unit test suite | `./build/FEA_Tests --gtest_brief=1` | PASS (151 ran, 151 passed, 0 failed, 1 optional skipped) | NASA-STD-7009B software verification |
| R10 | Validation status stated explicitly | Experimental data review | Solution-verified; not test-validated | ASME V&V 10-2019; NASA-STD-7009B |

---

## Structural and Modal FEA

### Scope and Method

All 74 structural bodies (including `palm_frame`) were meshed **directly via Gmsh 4.15.2 OCC** as straight-sided linear-geometry Tet10 elements (`MeshSizeExtendFromBoundary=1`, positive Jacobians verified) with zero surface-repair workarounds. The 5 silicone pads are excluded from structural stiffness (loads mapped uniformly onto aluminum pocket floors) and retained as exact CAD point masses in modal analysis. All 40 dowel pins are coupled to cylindrical bore walls via objective multi-node T10-extrapolation penalty ties (`1e9 N/m`).

| Pose | Level | Size Factor | Palm Surface (mm) | Nodes | Tet10 | DOFs |
|---|---|---:|---:|---:|---:|---:|
| `pose1_open` | coarse / medium / fine | 1.75 / 1.20 / 0.92 | 6.50 / 5.00 / 3.00 | 92,640 / 136,698 / 241,108 | 43,792 / 66,306 / 125,521 | 277,920 / 410,094 / 723,324 |
| `pose2_pinch` | coarse / medium / fine | 1.75 / 1.20 / 0.92 | 6.50 / 5.00 / 3.00 | 91,239 / 135,584 / 239,057 | 43,170 / 65,899 / 124,578 | 273,717 / 406,752 / 717,171 |
| `pose3_grasp` | coarse / medium / fine | 1.75 / 1.20 / 0.92 | 6.50 / 5.00 / 3.00 | 90,450 / 134,132 / 236,873 | 42,814 / 65,189 / 123,458 | 271,350 / 402,396 / 710,619 |

### Multi-Pose Static Summary Matrix (Cases A through H)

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

### Directional Deflections, Torsion & Modal Dynamics (Case D)

- **Case A (40 N Pinch):** Index pad normal deflection `0.1288 mm` (`3.221 um/N`); thumb pad `0.3058 mm`; palm Z-twist `-0.00029 deg`.
- **Case B (100 N Power Grasp):** Per-finger distal palmar deflections: index `0.0429 mm`, middle `0.0625 mm`, ring `0.0594 mm`, pinky `0.0333 mm`; thumb pad `0.3909 mm`.
- **Case C (50 N Lateral Impact):** Lateral tip deflection `0.9120 mm` (`18.24 um/N`); MCP pedestal VM `67.02 MPa`.
- **Case D (Modal, Pose 1, Wrist Fixed):** First six natural frequencies are **326.98, 366.77, 379.33, 410.70, 417.07, and 435.91 Hz**. Mode 1 (`326.98 Hz`, extended-finger bending) sits `1.63x` above the `100 to 200 Hz` force-control band; palm participation is negligible below `435.91 Hz`.
- **Case E2 (40 N Backwards Snag):** Backwards tip deflection `0.5480 mm` (`13.70 um/N`).
- **Case G (Jar Twist):** `2.0 N*m` twist = `0.126 deg`, `3.5 N*m` twist = `0.221 deg`; torsional stiffness = `15.83 N*m/deg`.
- **Case H2 (30 N Lateral Key Pinch):** Auto-selected `pose2_pinch`; thumb pad deflection `0.1035 mm`, `index_middle` radial deflection `0.1394 mm`.

---

## Analysis Verification and Quality Gates

### Static Equilibrium & 3-Mesh Tet10 Convergence

Every static and convergence solve passes the `< 0.1%` (`< 1e-3`) equilibrium gate (max force residual `1.374e-09`, max moment residual `1.705e-09`).

| Case | Mesh | Nodes | Tet10 | Tip / Pad Defl (mm) | `palm_frame` Peak VM (MPa) | Governing Clevis Peak VM (MPa) |
|---|---|---:|---:|---:|---:|---:|
| Case A 40 N pinch | coarse / medium / fine | 91,239 / 135,584 / 239,057 | 43,170 / 65,899 / 124,578 | 0.1526 / 0.1288 / 0.1157 | 30.90 / 28.79 / 21.57 | 187.44 / 113.93 / 90.27 |
| Case A shift | Fine vs Medium / Coarse vs Medium | | | -10.21% / +18.44% | -25.09% / +7.31% | -20.76% / +64.52% |
| Case C 50 N lateral | coarse / medium / fine | 92,640 / 136,698 / 241,108 | 43,792 / 66,306 / 125,521 | 1.0779 / 0.9120 / 0.8623 | 106.09 / 97.49 / 115.58 | 235.60 / 156.81 / 116.97 |
| Case C shift | Fine vs Medium / Coarse vs Medium | | | -5.45% / +18.19% | +18.55% / +8.82% | -25.41% / +50.24% |
| Case F 150 N bag hook | coarse / medium / fine | 90,450 / 134,132 / 236,873 | 42,814 / 65,189 / 123,458 | 0.2752 / 0.2244 / 0.2187 | 23.56 / 22.30 / 21.08 | 55.94 / 55.56 / 58.77 |
| Case F shift | Fine vs Medium / Coarse vs Medium | | | -2.56% / +22.66% | -5.50% / +5.65% | +5.78% / +0.68% |

### Ideal-Pin 9x9 Rigid-Body FBD & Analytical Checks

> **Actuator & Pin Sizing Rule:** Because bonded T10-extrapolation penalty ties carry local joint bending moments, tied-FEA pin reactions under-predict pure-pin actuation demand. Always size COTS linear actuators and dowel pins to the ideal-pin 9x9 analytical FBD loads below.

| Case (Index 4-Bar) | Actuator Force (N) | Mode | MCP (N) | PIP (N) | DIP (N) | Link1 (N) | Link2 (N) | Linear Residual |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| Case A: 40 N Pinch (Pose 2) | 222.14 | tension | 147.50 | 282.49 | 118.91 | 192.90 (comp.) | 83.62 (comp.) | 2.84e-14 |
| Case E2: 40 N Backwards Snag (Pose 1) | 484.94 | tension | 292.61 | 388.21 | 118.00 | 272.62 (comp.) | 106.17 (comp.) | 3.41e-13 |
| Case F: 150 N Bag Hook (37.5 N/finger) | 149.06 | tension | 77.08 | 72.07 | 0.00 | 38.13 (comp.) | 0.00 | 5.68e-14 |
| Case H1: 40 N Axial Poke (Pose 1) | 63.15 | compression | 29.21 | 94.25 | 53.79 | 40.89 (tens.) | 13.87 (tens.) | 1.14e-13 |

- **Euler Critical Buckling (`5.5 x 2.2 mm` Al 7075-T6 coupler bars):** Tied-FEA minimum buckling FoS is **22.41** (`Case_C_50N`, `index_link1`); conservative ideal-pin FBD minimum buckling FoS is **8.64** (`Case_E2_snag40`, `index_link1`, `P_comp = 272.62 N` vs. `P_cr = 2,355.46 N`).
- **Lateral Cantilever (Case C, 50 N):** Nominal beam tip deflection `0.1831 mm` vs. FEA `0.9120 mm` (4.98x ratio from clevis/pin compliance).
- **CrucibleFEA Unit Tests (`FEA_Tests`):** 151 tests ran, 151 passed, 0 failed, 0 disabled (1 optional external-backend test skipped).
- **Standalone CLI Benchmark (`palm_frame_revC.step`):** Exercised via `anvil` + `crucible` (`sim-contract-v2`); documented in [`analysis/cli_benchmark/README.md`](analysis/cli_benchmark/README.md) and [`analysis/cli_benchmark/tool_repo_upgrade_prompt.md`](analysis/cli_benchmark/tool_repo_upgrade_prompt.md).

**Credibility and validation statement (NASA-STD-7009B, ASME V&V 10-2019, ASME V&V 20-2009):** The models are solution-verified with documented equilibrium, grid-sensitivity, analytical, and regression-test evidence. No experimental hardware validation exists in this project.

---

## Design Implications and Real-World Usage

### Real-World Fitness-for-Use Capability Table

| Case | Everyday Scenario | Ref Load | Max Safe Payload (`FoS >= 2.0`) | Ideal-Pin Actuator Demand (FBD) | Governing Failure Mode | Verdict |
|---|---|---:|---:|---|---|---|
| A | Precision Pinch (Pose 2) | 40 N/pad | **8.1 kg** (79 N/pad) | 222.1 N Tension | Al yield (`thumb_cmc_yoke`) | PASS |
| B | Power Grasp (Pose 3) | 100 N | **16.8 kg** (165 N) | ~180 N Tension/finger | Al yield (`thumb_cmc_yoke`) | PASS |
| C | Accidental Lateral Impact | 50 N | **8.2 kg** (80 N) | Out-of-plane (+X) | Al yield (`index_proximal`) | PASS |
| E1 | Open-Palm Tray Carry | 50 N | **35.4 kg** (347 N) | ~145 N Tension/finger (at 12.5 N) | Actuator back-drive / Al yield | CONDITIONAL (needs hard-stop) |
| E2 | Backwards Finger Snag | 40 N | **10.0 kg** (98 N) | **484.9 N Tension (~12.1:1)** | Actuator tear-out / back-drive | CONDITIONAL (add dorsal hard-stop) |
| F | Hook-Grip Bag Carry | 150 N | **69.2 kg** (679 N) | 149.1 N Tension/finger (37.5 N) | Al yield (`ring_proximal`) | PASS (69.2 kg static) |
| G | Jar Lid / Knob Twist | 3.5 N*m | **4.14 N*m** | CMC rotary ~1.6 N*m | Al yield (`thumb_cmc_yoke`) | PASS (up to 4.14 N*m) |
| H1 | Axial Poke (Pose 1) | 40 N | **45.7 kg** (448 N) | 63.2 N Compression | Al yield (`index_proximal`) | PASS |
| H2 | Lateral Key Pinch (Pose 2) | 30 N | **13.9 kg** (136 N) | Out-of-plane / CMC | Al yield (`thumb_proximal`) | PASS |

### Recommended Next Steps

| Action | Priority | Basis |
|---|---|---|
| Add physical dorsal extension hard-stop on MCP pedestal / proximal root | High | Pose 1 hyperextension imposes ~12.1:1 actuator leverage (484.9 N tension for 40 N snag) |
| Bench load, modal, and cyclic testing | High | Models are solution-verified only; no experimental test data exist |
| Topology-optimize `thumb_cmc_yoke` root and riser in future revision | Medium | Primary aluminum strength driver across pinch (FoS 3.97), grasp (3.30), and twist (2.37) |
| Verify pinky actuator rod stick-out limit for dynamic animations | Low | At 75 deg curl, fork-to-rim clearance is 0.484 mm; >= 1.0 mm holds up to 71.0 deg |

---

## Limitations and Risks

- **No experimental validation:** No physical bench load, hammer modal, or cyclic fatigue test data exist; results are solution-verified only.
- **Penalty-tie bore stress sensitivity:** Local stresses right at tied cylindrical bore rims vary with mesh density; global deflections converge smoothly.
- **Tied joint idealization:** Bonded T10 ties carry local joint bending moments, making FEA an upper bound on stiffness/frequency and a lower bound on linkage/actuator axial forces (use 9x9 FBD loads for sizing).
- **Silicone pad compliance excluded:** Pads are modeled as rigid uniform load maps in static FEA and exact point masses in modal analysis.
- **Drawing vs. STEP polish delta:** `exports/revC/*.step` `palm_frame` is `0.47 g` (`167.99 mm^3`) above the Rev C drawing Sheet 1/2 BOM due to the 2026-12-21 clevis cheek-web fill and outer dorsal rail trim pass.

---

## Standards Traceability

| Standard | Application |
|---|---|
| ASME Y14.5-2018 | Geometric dimensioning and tolerancing in `HAND-REV-C-01` to `HAND-REV-C-04` |
| ISO 2768-mK | General linear/angular tolerances on Rev C drawings |
| ASME V&V 10-2019 / V&V 20-2009 | Verification of computational solid mechanics (equilibrium, mesh convergence, analytical checks) |
| NASA-STD-7009B / NAFEMS R0098 / R0134 | Model credibility boundary (solution-verified; experimental validation open) |
| AB-520 | Engineering verification documentation structure |

---

## References

1. ASME Y14.5-2018, *Dimensioning and Tolerancing*, ASME.
2. ASME V&V 10-2019 (R2025), *Standard for Verification and Validation in Computational Solid Mechanics*, ASME.
3. ASME V&V 20-2009 (R2021), *Standard for Verification and Validation in Computational Fluid Dynamics and Heat Transfer*, ASME.
4. NASA-STD-7009B, *Standard for Models and Simulations*, NASA, 2024.
5. MMPDS, *Metallic Materials Properties Development and Standardization*, FAA.
6. NAFEMS, *A Designer's Guide to Simulation with Finite Element Analysis*, R0098.
7. Roark, R.J. and Young, W.C., *Formulas for Stress and Strain*, McGraw-Hill.
8. Project reports: [`analysis/REPORT.md`](analysis/REPORT.md), `audit/revC_sweep_verification.json`, `audit/revC_drawings_qa.json`.

---

## Reproducibility and Project Structure

### Tech Stack

| Tool | Purpose |
|---|---|
| SolidCraft MCP / CLI | Parametric modeling, Rev C static chassis rebuild, interference audits, GLB/STEP exports |
| Gmsh 4.15.2 (OCC) | Direct straight-sided Tet10 full-assembly meshing across 3 poses x 3 levels |
| CrucibleFEA | 3D linear static, modal, and reaction-equilibrium verification |
| Blender 5.2 (Cycles Metal GPU) + FFmpeg | Analytical kinematic rig animation, Titanium & TiN Gold lookdev, 60 fps `minterpolate` mastering |

### Reproducing the Build, Analysis, and Video

```bash
# Build Rev C static palm chassis, pose exports, and renders
bash scripts/revC_build.sh
bash scripts/revC_render.sh

# Regenerate and verify the Rev C four-sheet drawing package
python3 scripts/revC_drawings_build.py
python3 scripts/revC_drawings_qa.py
python3 -m json.tool audit/revC_sweep_verification.json > /dev/null
python3 -m json.tool audit/revC_drawings_qa.json > /dev/null

# Verify analytical animation kinematics against Rev C GLBs
python3 animation/scripts/kinematics.py --verify --revC
```

### Project Structure

```text
humanoid-hand/
├── AGENTS.md                       Project conventions and solver workflow
├── README.md                       Rev C engineering report & showcase video
├── dexterous_hand_revC.sc          Rev C parametric SolidCraft master (Pose 1 open)
├── dexterous_hand_master.sc        Locked Rev B parametric SolidCraft master
├── analysis/
│   ├── REPORT.md                   Full Rev C multi-pose structural & modal FEA report
│   ├── cli_benchmark/              Standalone anvil+crucible CLI benchmark & upgrade prompt
│   ├── figures/                    01 through 08 publication PNGs
│   ├── meshes/                     Nine direct-OCC Tet10 assembly .msh files & metadata
│   ├── results/                    Raw JSON, logs, GTest JSON, and binary fields
│   ├── scripts/                    Extraction, meshing, study, analytical, figure, report, verify scripts
│   └── src/main_hand_study.cpp     CrucibleFEA C++ multi-pose study driver
├── animation/
│   ├── out/                        dexterous_hand_revC_1x1_master.mp4, _readme.mp4, product_film.mp4
│   ├── assets/geo/                 Exported GLBs and FEA surface meshes
│   └── scripts/                    kinematics.py, build_film_revC.py, build_film.py, render.py
├── audit/
│   ├── revC_sweep_verification.json Rev C static chassis & collision-free ROM audit
│   └── revC_drawings_qa.json       Rev C drawing QA report
├── drawings/
│   ├── dexterous_hand_revC.*       Native .scdwg, combined vector PDF, source .sc
│   └── sheet[1-4]_*_revC.png       300 DPI A3 drawing previews
├── exports/revC/                   Locked Rev C STEP exports (Poses 1 to 4 + palm_frame)
├── revC/
│   ├── revC_palm_commands.json     SolidCraft Rev C chassis command batch
│   └── renders/                    Rev C CAD renders and section cuts
└── scripts/
    ├── revC_build.sh               Rev C master and STEP export builder
    ├── revC_render.sh              Rev C render batch
    ├── revC_drawings_build.py      Rev C CAD extraction and drawing generator
    └── revC_drawings_qa.py         Rev C pdfplumber QA gate
```

---

## Documentation

| Document | Contents |
|---|---|
| [`analysis/REPORT.md`](analysis/REPORT.md) | Full Rev C multi-pose structural and modal FEA methods, tables, figures, and limitations |
| `audit/revC_sweep_verification.json` | Machine-readable Rev C static chassis volume invariance, clearances, and ROM audit |
| `audit/revC_drawings_qa.json` | Automated pdfplumber QA report for `HAND-REV-C-01` to `HAND-REV-C-04` |
| `drawings/` | Released Rev C 4-sheet ASME Y14.5-2018 A3 drawing package |
| `AGENTS.md` | Quick commands, conventions, project map, and FEA workflow |
| `README.md` | Primary engineering report following the portfolio standard structure |

---

## Appendices

<details>
<summary>Appendix A: Rev C CAD Changes Summary</summary>

- Suppressed all pose-dependent `PalmClearance_*` cuts so `palm_frame` is static and invariant (`delta_V = 0.000 mm^3`) across all poses.
- Added `RevC_StepBackCut` palmar step-back exposing upper actuator rods and TiN gold clevis forks, plus `RevC_BridgeSketch` 10 mm dorsal bridge.
- Shortened `actuator_4_barrel` from `48 mm` to `44 mm` (`pinky_barrel_len`) for unrestricted pinky curl clearance.
- Polish pass (2026-12-21): trimmed outer dorsal rails flush to Index (`83 mm`) and Pinky (`77 mm`) decks with `R4.0` corner blends and filled MCP cheek webs.

</details>

<details>
<summary>Appendix B: Rev C Drawing Package Files</summary>

| Sheet | Drawing ID | File |
|---|---|---|
| 1/4 | `HAND-REV-C-01` | `drawings/sheet1_assembly_revC.png` |
| 2/4 | `HAND-REV-C-02` | `drawings/sheet2_palm_frame_revC.png` |
| 3/4 | `HAND-REV-C-03` | `drawings/sheet3_index_finger_revC.png` |
| 4/4 | `HAND-REV-C-04` | `drawings/sheet4_thumb_cmc_revC.png` |
| Combined | Vector PDF | `drawings/dexterous_hand_revC_drawings.pdf` |
| Native | SolidCraft Drawing | `drawings/dexterous_hand_revC.scdwg` |

</details>

<details>
<summary>Appendix C: Product Showcase Video Deliverables</summary>

| Deliverable | Resolution | FPS | Duration | Size | Purpose |
|---|---|---:|---:|---:|---|
| `animation/out/dexterous_hand_revC_1x1_master.mp4` | 1080x1080 (1:1) | 60 | 23.95 s | 7.1 MB | LinkedIn / X master (H.264 High, CRF 17, bt709, silent) |
| `animation/out/dexterous_hand_revC_1x1_readme.mp4` | 1080x1080 (1:1) | 60 | 23.95 s | 3.8 MB | GitHub README embed (H.264 High, CRF 22, < 10 MB, silent) |

Rendered with Blender 5.2 Cycles (Metal GPU, 32 adaptive samples + OpenImageDenoise) using exact analytical kinematics (`animation/scripts/kinematics.py`) and optical-flow interpolated to 60 fps with FFmpeg `minterpolate`.

</details>

<details>
<summary>Appendix D: Symbols and Abbreviations</summary>

| Symbol or term | Meaning |
|---|---|
| `CMC` | Carpometacarpal (thumb 2-DOF base joint) |
| `MCP` / `PIP` / `DIP` | Metacarpophalangeal / Proximal / Distal interphalangeal joints |
| `FBD` | Free-body diagram |
| `FEA` | Finite element analysis |
| `FoS` | Factor of safety (`Sy / peak von Mises`) |
| `GD&T` | Geometric dimensioning and tolerancing |
| `ROM` | Range of motion |
| `STEP` | Standard for the exchange of product model data (ISO 10303) |
| `TiN` | Titanium nitride (gold PVD finish used in showcase renders) |
| `VM` | von Mises equivalent stress |

</details>
