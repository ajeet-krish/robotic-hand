# Humanoid Dexterous Hand

A right-handed five-finger dexterous robotic hand modeled as a parametric SolidCraft assembly and released as a locked 45-body Rev B solid with three verified pose states, three STEP exports, and a four-sheet Rev B ASME Y14.5-2018 drawing package. Four linkage-driven fingers pair with a palmar-radial orthogonal two-degree-of-freedom thumb CMC stack, all mounted to a closed perimeter palm frame with an ISO wrist flange interface. This README is the project engineering report and is centered on the multi-pose structural and modal finite element analysis (FEA) verification study: a 79-solid, 45-component-group Tet10 assembly model is solved for precision pinch, power grasp, lateral impact, and full-assembly modal response, with equilibrium, convergence, analytical, and regression verification. No CFD or thermal-fluid analysis was performed for this project because no fluid or thermal domain exists in the locked design; the computational analysis in this report is structural and modal FEA only.

<p align="center">
  <img src="https://img.shields.io/badge/SolidCraft-Parametric_CAD-2F6F8F?style=flat-square" />
  <img src="https://img.shields.io/badge/ASME_Y14.5-2018-1F883D?style=flat-square" />
  <img src="https://img.shields.io/badge/ISO_2768-mK_General_Tolerances-8250DF?style=flat-square" />
  <img src="https://img.shields.io/badge/STEP-3_Pose_Exports-555555?style=flat-square" />
  <img src="https://img.shields.io/badge/Tet10_FEA-Cases_A_to_D-18A6B8?style=flat-square" />
  <img src="https://img.shields.io/badge/Validation-Solution_Verified-6C757D?style=flat-square" />
</p>

**Document status:** Rev B locked geometry, 45 closed bodies, three pose STEP exports, and Rev B four-sheet drawings (Released). The structural and modal FEA study is complete with medium-mesh multi-pose results plus coarse and fine convergence solves for Cases A and C. **Model credibility status:** solution-verified with analytic, equilibrium, mesh-sensitivity, and regression-test checks; not test-validated because no experimental data exist in the project. All structural performance values in this README are taken from the executed CrucibleFEA study recorded in `analysis/REPORT.md` and `analysis/results/`.

| Document control | Value |
|---|---|
| Document | Engineering technical report and project README |
| Geometry | Rev B locked, 45 closed bodies, master saved at Pose 1 open |
| Drawings | Rev B, four-sheet ASME Y14.5-2018 A3 package, status Released |
| Analysis baseline | CrucibleFEA 3D Tet10 full-assembly study: Cases A, B, C static; Case D modal; coarse/medium/fine convergence on Cases A and C |
| Validation status | Solution-verified; not test-validated |
| Primary evidence | `analysis/REPORT.md`, `analysis/results/*.json`, `audit/verification.json`, `build/build_eval.json` |
| Revision history | Rev B geometry, pose exports, and four-sheet drawings. Analysis pass: full multi-pose structural and modal FEA, analytical cross-checks, convergence gates, figure and report polish. No locked CAD or drawing changes were made in the analysis pass. |

---

## Visual Overview

### Assembled Assembly

<p align="center">
  <img src="screenshots/hand_pose1_open/hand_pose1_palmar_iso.png" alt="Pose 1 open palmar isometric view of the humanoid dexterous hand" width="100%"/>
  <br/>
  <em>Pose 1 open, palmar isometric: wrist flange, closed perimeter palm frame with lower actuator rail, four linkage-driven fingers, palmar-radial CMC housing and yoke, and thumb pad. Overall height is 191.21 mm from the wrist flange bottom to the middle fingertip tangent.</em>
</p>

### Pose Views

<table>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/hand_pose1_dorsal_iso.png" alt="Pose 1 open dorsal isometric view" width="100%"/>
      <br/>
      <em>Pose 1 Open, Dorsal Isometric</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/hand_pose1_side_yz.png" alt="Pose 1 open side YZ view" width="100%"/>
      <br/>
      <em>Pose 1 Open, Side YZ View</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose2_pinch/hand_pose2_palmar_iso.png" alt="Pose 2 pinch palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 2 Pinch, Palmar Isometric: 4.00 mm parallel inner pad gap</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose3_grasp/hand_pose3_palmar_iso.png" alt="Pose 3 power grasp palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 3 Power Grasp, Palmar Isometric</em>
    </td>
  </tr>
</table>

### Component Gallery

<table>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/index_linkage_tactile_closeup.png" alt="Closeup of the index four-bar linkage and tactile pad" width="100%"/>
      <br/>
      <em>Index Four-Bar Linkage and Tactile Pad Closeup</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/hand_pose1_thumb_cmc_closeup.png" alt="Closeup of the thumb CMC housing, yoke, and tactile pad" width="100%"/>
      <br/>
      <em>Thumb CMC Stack and Inner Tactile Pad Closeup</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose2_pinch/hand_pose2_pinch_closeup.png" alt="Pose 2 pinch closeup showing index and thumb pad gap" width="100%"/>
      <br/>
      <em>Pose 2 Pinch Closeup: opposing index and thumb pads</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose3_grasp/hand_pose3_side_yz.png" alt="Pose 3 grasp side view showing thumb wrap and finger curl" width="100%"/>
      <br/>
      <em>Pose 3 Grasp, Side YZ View</em>
    </td>
  </tr>
</table>

### FEA Analysis Highlights (No CFD in This Study)

The locked project contains no fluid, coolant, or thermal domain, so no CFD or CHT simulation is applicable or claimed. The computational study is a full-assembly structural and modal FEA of the locked mechanical hardware. All contour figures use actual Tet10 exterior surface triangles, not node scatter or Delaunay reconstruction.

<table>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/01_component_safety_factors.png" alt="Material-specific minimum yield factor of safety across pinch, power grasp, and lateral impact" width="100%"/>
      <br/>
      <em>Material-specific minimum yield FoS (Sy / peak von Mises). Log axis is capped at 100; the unloaded thumb_cmc_yoke lateral-impact value is 12,688 and is clipped with label <code>&gt;100 (12,688; unloaded)</code>. Governing aluminum is thumb_cmc_yoke at 3.97 pinch and 3.30 grasp; governing steel is thumb_pins_1 at 5.63 and 3.68. The medium-mesh index_proximal 2.84 pinch value is a conservative penalty-tie artifact (fine-mesh FoS 6.36).</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/02_joint_load_transfer.png" alt="Joint reaction forces and aluminum bore bearing stresses for index and thumb chains at 40 N pinch" width="100%"/>
      <br/>
      <em>Joint reactions and effective aluminum bore bearing at 40 N pinch. Tied-FEA reactions (actuator anchor 109.4 N, PIP 42.9 N) are below ideal-pin analytical FBD loads (223.0 N, 284.8 N) because the bonded ties carry joint bending moments.</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/03_stiffness_compliance_curves.png" alt="Linear elastic stiffness compliance curves for pinch and lateral impact" width="100%"/>
      <br/>
      <em>Linear-elastic compliance curves. Index pad normal pinch compliance is 2.936 um/N; extended index fingertip lateral compliance is 15.49 um/N. The lateral axis is shown to 52 N so the 50 N red square marker is fully inside the frame.</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/04_palm_cmc_stress_contours.png" alt="Palm frame and thumb CMC yoke exterior von Mises contours at 40 N pinch and 100 N grasp" width="100%"/>
      <br/>
      <em>Palm frame and thumb CMC yoke exterior von Mises contours at 40 N pinch and 100 N grasp. Center zoom panels share the palm color scale of the left panel. Integration-point and nodal-averaged peaks match for these components: palm 25.0/25.0 MPa (pinch) and 11.5/11.5 MPa (grasp); yoke 126.6/126.6 MPa and 152.5/152.5 MPa.</em>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="analysis/figures/05_lateral_impact_and_deflection.png" alt="Lateral impact clevis stress and deformed versus undeformed hand surfaces" width="100%"/>
      <br/>
      <em>Left: 50 N lateral impact index_proximal exterior von Mises (integration-point 121.5 MPa, nodal-averaged 121.5 MPa). Center and right: deflected surfaces colored by deformation magnitude with undeformed wireframe overlay; 40 N pinch maximum displacement 0.395 mm, 50 N lateral impact maximum displacement 0.792 mm.</em>
    </td>
    <td width="50%" align="center">
      <img src="analysis/figures/06_modal_spectrum_and_shapes.png" alt="First six natural frequencies and normalized mode shapes for the wrist-fixed hand" width="100%"/>
      <br/>
      <em>First six natural frequencies (343.80 to 462.04 Hz), all above the 100 to 200 Hz force-control band. Each mode shape is normalized by its own global maximum displacement magnitude so all three colorbars span 0.0 to 1.0.</em>
    </td>
  </tr>
</table>

---

## Contents

1. [Project Summary](#project-summary)
2. [Product Breakdown](#product-breakdown)
3. [Geometry, Configuration, and Drawings](#geometry-configuration-and-drawings)
4. [Analysis Requirements and Verification Basis](#analysis-requirements-and-verification-basis)
5. [Structural and Modal FEA](#structural-and-modal-fea)
6. [Analysis Verification and Quality Gates](#analysis-verification-and-quality-gates)
7. [Design Implications and Real-World Usage](#design-implications-and-real-world-usage)
8. [Rev C Topology Optimization Recommendations](#rev-c-topology-optimization-recommendations)
9. [Limitations and Risks](#limitations-and-risks)
10. [Standards Traceability](#standards-traceability)
11. [References](#references)
12. [Reproducibility and Project Structure](#reproducibility-and-project-structure)
13. [Documentation](#documentation)
14. [Appendices](#appendices)

---

## Project Summary

This project is a right-handed humanoid dexterous hand for precision pinch, power grasp, and human-scale robotic manipulation. The hand is a parametric SolidCraft assembly in millimeters and degrees with the origin at the wrist flange bottom at Z = 0, +Z distal toward the fingertips, +Y palmar, and +X ulnar. The locked Rev B master `dexterous_hand_master.sc` has 45 closed bodies and is saved at Pose 1 open; the internal rebuild label in the audit JSON is V5 (thumb inner pad plus orthogonal 2-DOF CMC rebuild, 2026-12-17). Poses 2 pinch and 3 grasp are parameter states of the same master and are released as separate STEP exports. The Rev B geometry is locked; the four-sheet Rev B drawing package is Released; no CAD geometry, STEP file, or drawing was changed during the analysis pass.

The mechanical architecture has four linkage-driven fingers on a 19.5 mm pitch, each with proximal, middle, and distal phalanges, two four-bar coupler bars, and 3 mm dowel pins in Ø3.10 H7 bores, plus a thumb with a palmar-radial orthogonal two-degree-of-freedom CMC stack, a planar thumb IP clevis, a thumb link bar, and inner and outer silicone tactile pads. Four COTS linear actuator barrels and trimmed rods are modeled as structural solids with locked BOM densities. The palm is a single closed perimeter frame with an integrated wrist flange, lower actuator rail, MCP clevis bores, and a 20 mm CMC boss and housing interface.

### Decision Summary

| Decision item | Result | Design effect |
|---|---|---|
| Governing aluminum in manipulation | thumb_cmc_yoke: FoS 3.97 pinch (40 N), 3.30 power grasp (100 N fingers plus 50 N thumb) | Thumb CMC yoke root and riser are the primary aluminum strength drivers and the first Rev C topology target |
| Governing steel in manipulation | thumb_pins_1: FoS 5.63 pinch, 3.68 grasp | CMC flexion pin carries full holding torque because the locked tie acts as a braked shaft; size with the ideal-pin analytical FBD load and confirm with a bearing and shear check |
| Index proximal clevis stress | Medium-mesh 176.8 MPa (FoS 2.84) drops to 79.05 MPa (fine FoS 6.36) | Medium-mesh 2.84 is a conservative fixed-stiffness penalty-tie artifact, not the true aluminum margin; add fillets and local bore refinement in Rev C |
| Pinch compliance | Index pad normal 2.936 um/N; thumb pad 7.638 um/N | Index side is about 2.6x stiffer than the thumb side; grasp force control sees asymmetric pad compliance |
| Lateral impact compliance | Extended index fingertip 15.49 um/N; 0.7746 mm at 50 N | 5.3x softer than normal pinch; stiffness is joint and clevis dominated, 4.23x the prismatic beam estimate |
| Modal bandwidth | First six modes 343.80 to 462.04 Hz | Lowest extended-finger bending mode is 1.72x above the 200 Hz upper edge of the 100 to 200 Hz robotics force-control band |
| Palm mass | 292.9 g Pose 2, 56% of 520.12 g total; palm peak stress 25.0 MPa pinch, 11.5 MPa grasp, 76.0 MPa lateral | Palm is over-designed for the present load cases and is the largest topology mass-removal opportunity |
| Actuator and pin sizing basis | Use ideal-pin analytical FBD loads (223.0 N actuator, 284.8 N PIP), not tied-FEA reactions (109.4 N, 42.9 N) | Bonded ties make FEA an upper bound on bending stiffness and modal frequency and a lower bound on index linkage and actuator forces |
| Credibility | Solution-verified; not test-validated | Perform bench load, modal, and cyclic tests before production release |

### Headline Results by Load Case

| Case | Load condition | Max displacement (mm) | Global peak VM element / nodal (MPa) | Minimum aluminum FoS | Minimum steel FoS | Governing aluminum / steel |
|---|---|---:|---:|---:|---:|---|
| A, 40 N peak | Pose 2 precision pinch, 40 N normal plus 12 N shear per pad | 0.3953 | 207.80 / 203.24 | 3.97 thumb_cmc_yoke (true); medium index_proximal 2.84 artifact | 5.63 thumb_pins_1 | thumb_cmc_yoke / thumb_pins_1 |
| B | Pose 3 power grasp, 25 N per finger plus 50 N thumb reaction | 0.4955 | 317.92 / 316.78 | 3.30 thumb_cmc_yoke | 3.68 thumb_pins_1 | thumb_cmc_yoke / thumb_pins_1 |
| C, 50 N | Pose 1 lateral impact at extended index fingertip | 0.7918 global; 0.7746 fingertip lateral | 308.33 / 252.42 | 4.14 index_proximal | 3.79 index_pins_2 | index_proximal / index_pins_2 |
| D, modal | Pose 1 open, wrist fixed, full mass | n/a | n/a | n/a | n/a | Frequencies 343.80, 403.55, 407.97, 427.13, 432.67, 462.04 Hz |

Detailed tables, convergence shifts, analytical checks, and limitations are in Sections 5, 6, and 9 and in [`analysis/REPORT.md`](analysis/REPORT.md).

---

## Product Breakdown

| Subsystem | Geometry | Function |
|---|---|---|
| `palm_frame` | One closed perimeter frame, 88 mm reference width (98 mm overall including CMC boss), 28 mm Y thickness, 102 mm frame height, wrist flange, lower actuator rail, MCP clevis bores, CMC boss | Primary structure, wrist mount, actuator reaction rail, finger and thumb mounting |
| Wrist interface | Ø63 mm OD x 10 mm thick flange, Ø50 mm bolt circle, 4x Ø6.50 mm through holes at 45 deg, Ø16 mm central bore | Base mounting to robot forearm; fixed in all FEA load cases |
| Four fingers | Index, middle, ring, pinky on 19.5 mm pitch, MCP X = -29.25, -9.75, +9.75, +29.25 mm, MCP Z = 92, 96, 93, 86 mm | Precision pinch and power grasp contact members |
| Four-bar linkages | Link1 and link2 coupler bars per finger, 2.20 mm x 5.50 mm section, Ø3.00 mm dowel pins in Ø3.10 H7 bores, 0.25 mm radial clearance per side | Couple actuator pushrod motion to phalanx curl |
| Thumb CMC stack | Orthogonal 2-DOF palmar-radial stack at seat (-44, 14, 27.0297) mm, outer axis +Y, inner hinge world X, Ø20 x 14 mm housing, single-shell yoke with Ø18 x 3 mm rotor | Opposition and flexion of the thumb |
| Thumb phalanges | Proximal 34.0 mm joint-to-joint, distal 26.0 mm pivot-to-tip, IP pin Ø3.0 x 15.0 mm flush, thumb link1 pitch 39.14 mm | Planar thumb IP chain and tactile contact |
| Actuators 1 to 4 | Four COTS linear actuator barrels and rods modeled with locked BOM densities | Drive the finger four-bar linkages; rods trimmed to pose-dependent length in each STEP |
| Pins | Forty physical dowel pin solids, 17-4PH steel, Ø3.0 mm nominal, seated in Ø3.10 H7 bores | Revolute joints and coupler pivots; 0.25 mm nominal clearance |
| Tactile pads | Five silicone pads: four finger pads and one thumb pad, 1.3 to 1.5 mm proud of pocket floor | Contact surface; excluded from structural stiffness and retained as exact point mass in modal |
| Fasteners | Wrist mounting screws are not modeled as solids | Wrist flange bottom face and four bolt hole walls are fixed in the FEA boundary condition |

### Key Dimensions

| Parameter | Value |
|---|---|
| Overall height | 191.21 mm, wrist flange Z = 0 to middle fingertip tangent |
| Palm envelope | 88.0 mm reference width, 98.0 mm overall including CMC boss, 28.0 mm thickness, 102.0 mm frame height |
| Wrist flange | Ø63.00 mm OD x 10.00 mm thick, Ø50.00 mm BCD, 4x Ø6.50 mm through holes at 45 deg, Ø16.00 mm bore |
| MCP layout | X = -29.25, -9.75, +9.75, +29.25 mm; Z = 92, 96, 93, 86 mm |
| Finger scales | Index 0.94, middle 1.00, ring 0.95, pinky 0.78 |
| Linkage bar section | 2.20 mm thick x 5.50 mm wide; pin bore Ø3.10 H7; dowel pin Ø3.00 mm; clearance 0.25 mm per side |
| Thumb CMC seat | (-44.00, 14.00, 27.0297) mm; outer axis +Y; inner hinge axis world X; pivot offset 25.7524 mm along +Y |
| Thumb CMC housing and yoke | Housing Ø20.0 x 14.0 mm over y = 14 to 28 mm; rotor Ø18.0 x 3.0 mm; axial clearance 0.25 mm |
| Thumb phalanges | Proximal 34.0 mm, distal 26.0 mm, thumb_link1 center-to-center pitch 39.14 mm |
| Thumb tactile pad | Pad 13.70 x 11.20 x 3.30 mm, protrudes 1.30 mm; pocket 14.00 x 11.50 x 2.00 mm, floor local y = 4.25 |
| Locked CAD mass | Pose 1 drawing BOM 522.64 g; Pose 2 STEP CAD mass 520.12 g; difference 2.52 g from retracted actuator rod trim lengths in Pose 2 |

### Materials

Material assignments are the locked SolidCraft BOM labels. The FEA uses 7075-T6 properties for both Al 7075-T6 Satin and Anodized 7075 Dark Gray because the anodized parts are 7075-T6 substrate. No 6061 substitution is made.

| Material | E (GPa) | nu | rho (kg/m3) | Sy (MPa) | Assigned components |
|---|---:|---:|---:|---:|---|
| Al 7075-T6 Satin | 71.7 | 0.33 | 2810 | 503 | palm_frame, thumb_cmc_yoke, thumb_proximal, thumb_distal, proximal, middle, and distal phalanges of all four fingers |
| Anodized 7075 Dark Gray | 71.7 | 0.33 | 2810 | 503 | thumb_cmc_housing, thumb_link1, link1 and link2 bars of all four fingers, actuator_1 through actuator_4 barrels |
| 17-4PH H900 Steel | 200.0 | 0.29 | 7800 | 1170 | all dowel pins and actuator_1 through actuator_4 rods |
| Silicone Elastomer | rigid load map | 0.45 | 1150 | n/a | thumb_pad and the tactile pads of all four fingers; exact mass retained in modal, compliance excluded from structural stiffness |

Pose 2 material totals: aluminum 488.25 g (173,755 mm3, 30 solids), 17-4PH steel 28.21 g (3,616.1 mm3, 44 solids), silicone 3.66 g (3,186.8 mm3, 5 solids). Total CAD mass is 520.12 g; structural mass excluding pads is 516.46 g; silicone pad mass is 3.66 g.

---

## Geometry, Configuration, and Drawings

### Pose Configurations

| Parameter | Pose 1: hand_pose1_open | Pose 2: hand_pose2_pinch | Pose 3: hand_pose3_grasp |
|---|---|---|---|
| index_curl_deg | 5 | 72 (reduced from 74.5) | 60 |
| middle_curl_deg | 5 | 20 | 60 |
| ring_curl_deg | 5 | 30 | 60 |
| pinky_curl_deg | 5 | 40 | 60 |
| thumb_opp_deg | 80 | 65 | 45 |
| thumb_curl_deg | 5 | 0.4259935485 | -10 |
| Saved in master | Yes, default state | No, exported state | No, exported state |
| Closed bodies / interferences / errors | 45 / 0 / 0 | 45 / 0 / 0 | 45 / 0 / 0 |
| STEP export | `exports/hand_pose1_open/hand_pose1_open.step` (3.77 MB) | `exports/hand_pose2_pinch/hand_pose2_pinch.step` (3.96 MB) | `exports/hand_pose3_grasp/hand_pose3_grasp.step` (3.91 MB) |

### Pose Verification Evidence

| Check | Measured evidence |
|---|---|
| Pose 1 clearances | thumb_proximal to palm 20.071 mm; thumb_distal to palm 22.66 mm; thumb_pad to palm 34.1 mm; housing to palm 0.0 mm (seated); yoke to housing axial 0.25 mm; proximal to distal 0.25 mm |
| Pose 2 pinch | thumb-index pad gap 3.99984 mm; pad face normal error 0.10031 deg; pad face center offset 0.09175 mm; zero_contact true; index pad to thumb pad clearance 3.988 mm; index pad to thumb distal 3.874 mm; index distal to thumb distal 4.474 mm |
| Pose 3 grasp | grasp cylinder center four-pad centroid [-0.07, 60.62, 90.86] mm; inner pad normal alignment to centroid dot 0.86398 (30.26 deg); index pad to thumb distal 28.561 mm; index pad to thumb pad 30.597 mm; middle pad to thumb pad 35.193 mm; minimum measured clearance 28.561 mm against 5.0 mm requirement |
| Master revision and body quality | V5 thumb inner pad plus orthogonal 2-DOF CMC rebuild (2026-12-17); 45 closed bodies; palm_frame single closed body in all poses; 0 timeline recompute errors; 0 interference in all three poses |
| Palm frame volumes | Pose 1 104,654.7 mm3; Pose 2 104,226.11 mm3; Pose 3 104,013.7 mm3 |
| Geometry lock | Locked STEP exports, master `.sc`, and drawing package were read only during the FEA study; no CAD or drawing changes were made in the analysis pass |

### Drawing Package and Release Status

The released Rev B drawing package contains four A3 sheets with document status Released, revision B, date of issue 2026-12-18, legal owner Humanoid Hand Project, general tolerances ISO 2768-mK, and ASME Y14.5-2018 dimensional and tolerancing interpretation. The combined vector package is `drawings/dexterous_hand_revB_drawings.pdf`; the native drawing document is `drawings/dexterous_hand_revB.scdwg`.

| Sheet | Drawing ID | Title | Files | Contents |
|---|---|---|---|---|
| 1 of 4 | HAND-REV-B-01 | DEXTEROUS HAND ASSY & BOM | `drawings/sheet1_assembly.png` | Assembly views, Pose 2 pinch YZ, Pose 3 grasp YZ, cylindrical grasp envelope Ø28.56 mm, 18-line-item functional BOM, Pose 1 total mass 522.64 g, general notes |
| 2 of 4 | HAND-REV-B-02 | PALM FRAME CHASSIS DETAIL | `drawings/sheet2_palm_frame.png` | Datums A/B/C, MCP clevis rail, ISO wrist flange, palmar front, section A-A at Z = 27 mm, CMC boss and housing interface notes, palm mass 294.1 g |
| 3 of 4 | HAND-REV-B-03 | INDEX FINGER KINEMATIC DETAIL | `drawings/sheet3_index_finger.png` | Index four-bar exploded and section B-B views, phalanx scaling table, coupler lengths and offsets, pin bores, tactile pad pocket |
| 4 of 4 | HAND-REV-B-04 | THUMB CMC STACK DETAIL | `drawings/sheet4_thumb_cmc.png` | Orthogonal 2-DOF CMC stack views, thumb distal inner pocket, thumb_link1 detail F, thumb pad and clearance notes, pin and link pitch tolerances |

General drawing notes on Sheet 1: interpret dimensions and tolerances per ASME Y14.5-2018; unspecified tolerances per ISO 2768-mK; break all sharp edges 0.25 mm maximum and deburr all pin bores and linkage slots; general machined finish Ra 1.6 um with pin bores and bearing or bushing seats Ra 0.8 um; aluminum parts clear or hard Type II/III anodize per MIL-A-8625 with H7 pin bores masked.

### CAD Build and Parametric Summary

The design lives in one parametric SolidCraft master, `dexterous_hand_master.sc`, saved at Pose 1. Named parameters drive the wrist flange, palm width, finger pitch, finger scales, phalanx lengths, link bar section, pin diameter, joint clearance, CMC seat and orthogonal axes, and thumb pad and pocket geometry. The three pose states change the finger curl and thumb opposition and flexion parameters and let the dynamic palm clearance features re-reference the current pose. Command batch generation scripts are in `scripts/` and are run through `scripts/rebuild_all.sh`; applying the batches to the master requires the SolidCraft MCP tools. The design rationale history is recorded in `docs/decisions.md`, and the analysis model inputs are the locked STEP exports, not a re-meshed CAD rebuild.

### Geometry and Model Quality Checks

| Check | Result |
|---|---|
| Watertight bodies | PASS, 45 closed bodies in each of the 3 poses |
| Palm frame single closed body | PASS in all 3 poses |
| Pairwise interference scan | PASS, 0 overlaps in each of the 3 poses |
| Timeline recompute | PASS, 0 errors |
| Coordinate frame | mm and deg; Z = 0 wrist flange bottom, +Z distal, +Y palmar, +X ulnar |
| CAD mass | Pose 1 drawing BOM 522.64 g; Pose 2 STEP CAD mass 520.12 g; difference 2.52 g from retracted actuator rod trim lengths in the Pose 2 STEP |
| FEA assembly extraction | 79 STEP solids classified into 45 BOM component groups, including 40 physical pin solids and 5 pads; 74 structural components meshed |
| Drawing package files | 4 sheets, native `.scdwg`, combined vector PDF, 4 sheet PNGs, and source model present |

### Mass and Material Breakdown (Pose 2)

| Material | Volume pose 2 (mm3) | Mass pose 2 (g) | Solid count |
|---|---:|---:|---:|
| Al 7075-T6 | 173,755.0 | 488.25 | 30 |
| 17-4PH H900 | 3,616.1 | 28.21 | 44 |
| Silicone Elastomer | 3,186.8 | 3.66 | 5 |
| **Total** | **180,557.9** | **520.12** | **79** |

---

## Analysis Requirements and Verification Basis

The study was checked against the following requirements and evidence. Project-defined gates are labeled as project requirements; standards citations identify the reporting and verification framework, not formal certification.

| ID | Requirement or acceptance criterion | Verification method | Result | Basis or source |
|---|---|---|---|---|
| R1 | Locked CAD, STEP exports, and drawings read only; 45 closed bodies; zero interference in all three poses | SolidCraft audit JSON and geometry extraction | PASS; no geometry or drawing changes | Project geometry requirement; ASME Y14.100-2017 and ISO 10007:2017 document control |
| R2 | Locked BOM material assignment; Al 7075-T6 for both Satin and Anodized 7075 Dark Gray; 17-4PH H900 steel; silicone pads as rigid load map with mass retained | BOM material extraction and FEA material assignment | PASS; material-specific yield FoS only | Locked BOM; MMPDS and NASA-STD-6016C allowables |
| R3 | Full assembly Tet10 model of 45 component groups and 79 solids; 74 structural components meshed; 5 pads mass-only | Gmsh/TetGen assembly meshing and metadata audit | PASS; 9 meshes, 3 poses x 3 levels | ASME V&V 10-2019; NAFEMS FEA report guidance |
| R4 | Wrist flange bottom face and four bolt hole walls fixed in all DOFs on every static and modal case | Mesh node constraint check in driver | PASS; 1,262 to 1,264 palm nodes fixed per pose | Project boundary condition; AB-520 model verification guidance |
| R5 | Case A Pose 2 pinch at 20 N nominal and 40 N peak normal per pad plus 0.3x shear | Static Tet10 solve, pad normal and total deflection, equilibrium check | PASS; 40 N index pad normal 0.1174 mm; force residual 8.21e-10 max | Project load case; ASME V&V 10-2019 |
| R6 | Case B Pose 3 power grasp at 100 N total finger load plus 50 N thumb pad reaction | Static Tet10 solve, per-finger and pad deflection, equilibrium check | PASS; peak VM 317.92 MPa; strategy equilibrium residual 2.80e-10 | Project load case; ASME V&V 10-2019 |
| R7 | Case C Pose 1 lateral impact at 30 N nominal and 50 N overload at extended index fingertip | Static Tet10 solve, fingertip lateral deflection, equilibrium check | PASS; 50 N lateral 0.7746 mm; force residual 3.40e-10 | Project load case; ASME V&V 10-2019 |
| R8 | Case D Pose 1 modal, wrist fixed, unloaded undamped, first 6 modes with full assembly mass | Tet10 modal solve with exact component masses and retained pad point masses | PASS; modes 343.80 to 462.04 Hz; all above 100 to 200 Hz band; eigen residual 1.31e-04 | Project modal requirement; NASA-STD-5001B margin context |
| R9 | Coarse/medium/fine Tet10 convergence on Case A 40 N and Case C 50 N with explicit percent shifts | Three-mesh convergence study on each case; `(fine - medium)/medium` and `(coarse - medium)/medium` shifts | COMPLETE; shifts tabulated in Section 5.4 with convergence caveat | Project convergence gate; ASME V&V 10-2019; NAFEMS R0098 |
| R10 | Analytical FBD, Euler buckling, lateral cantilever, and pin shear and bore bearing cross-checks | Rigid-body FBD solve, Euler column and beam hand calculations, pin and bearing formulas | COMPLETE; FBD residual 9.09e-13 N mm; governing link2 buckling FoS 114.6; analytical checks in `analysis/results/analytical_checks.json` | AB-520 Section 7.3.4 hand calculation verification; Roark and Euler hand checks |
| R11 | Full CrucibleFEA unit test suite with zero failures and zero skipped tests | `./build/FEA_Tests --gtest_brief=1` | PASS; 104 of 104 tests from 46 suites, 0 failed, 0 skipped | Software verification; NASA-STD-7009B |
| R12 | Validation status stated explicitly | Assessment of available test data | Solution-verified, not test-validated; no experimental dataset exists | ASME V&V 10-2019; ASME V&V 20-2009; NASA-STD-7009B; NAFEMS R0134 |

---

## Structural and Modal FEA

### Scope and Method

- **Solver and discretization:** CrucibleFEA 3D linear elastic static and undamped modal analysis with linear 10-node tetrahedra (Tet10) and a sparse direct Eigen `SimplicialLDLT` solver. Straight-sided linear-geometry T10 elements have mid-side nodes at exact edge midpoints to guarantee positive Jacobians.
- **Assembly model:** 45 BOM component groups and 79 STEP solids classified into 74 structural bodies plus 5 silicone pads. The pads are excluded from structural stiffness and their exact CAD mass is retained as point masses in the modal solve.
- **Palm mesh repair:** the exported palm BRep has a small self-intersecting boolean sliver near the pinky MCP region that prevents direct Gmsh 3D meshing. The palm is meshed from exact surface triangulation, repaired with `pymeshfix`, and tetrahedralized with TetGen; locked kernel palm volumes from `audit/verification.json` are used for mass.
- **Joint and coupling model:** every physical pin is coupled to its cylindrical bore walls through a multi-node T10-extrapolation penalty tie with 1e9 N/m per scalar constraint. The weights reproduce linear fields exactly, so the tie is objective under rigid translation and rotation and leaves zero net internal force and moment. Locked actuator barrel-rod pairs and the CMC housing-palm and yoke-housing interfaces use projected ties on true contact surfaces only, not on non-contacting clearance faces.
- **Materials:** Al 7075-T6 (E = 71.7 GPa, nu = 0.33, rho = 2810 kg/m3, Sy = 503 MPa) for all aluminum including anodized link bars and actuator barrels; 17-4PH H900 (E = 200 GPa, nu = 0.29, rho = 7800 kg/m3, Sy = 1170 MPa) for all pins and actuator rods. Yield FoS is material-specific: Sy_Al is never divided by steel stress and Sy_steel is never divided by aluminum stress.
- **Wrist boundary condition:** the palm frame bottom face at Z = 0 and the four ISO wrist flange bolt hole walls (four holes at radius 25 mm on the 45 deg diagonals, diameter 6.5 mm, flange thickness 10 mm) are fixed in all translational DOFs on every static and modal case.
- **Mesh inventory:** nine deterministic assembly meshes, 3 poses x 3 levels. Coarse, medium, and fine size factors are 1.75, 1.20, and 0.92; palm surface sizes are 6.5, 5.0, and 3.0 mm.

| Pose | Level | Nodes | Tet10 | DOFs |
|---|---|---:|---:|---:|
| pose1_open | coarse / medium / fine | 93,476 / 138,050 / 232,754 | 44,033 / 66,545 / 117,913 | 280,428 / 414,150 / 698,262 |
| pose2_pinch | coarse / medium / fine | 90,159 / 135,616 / 230,295 | 42,449 / 65,433 / 116,731 | 270,477 / 406,848 / 690,885 |
| pose3_grasp | coarse / medium / fine | 92,173 / 135,182 / 228,646 | 43,490 / 65,222 / 115,992 | 276,519 / 405,546 / 685,938 |

![Component safety factors](analysis/figures/01_component_safety_factors.png)

*Figure 01. Material-specific minimum yield factor of safety across pinch, power grasp, and lateral impact, from peak element von Mises stresses. The log y-axis is capped at 100; the unloaded thumb_cmc_yoke lateral-impact value of 12,688 is clipped and labeled `>100 (12,688; unloaded)`.*

### Case A: Pose 2 Precision Pinch (20 N Nominal, 40 N Peak)

The pinch case applies 20 N and 40 N normal per pad along opposing parallel pad normals, plus 0.3x tangential pull-out shear (6 N and 12 N per pad). The pose 2 pad normals oppose with dot = 0.999998 and a 4.0 mm outer-face gap. The two opposing normal forces cancel globally, so the net applied nodal force is pure pull-out shear: 12.025 N at 20 N and 24.050 N at 40 N.

| Result | 20 N nominal | 40 N peak |
|---|---:|---:|
| Index pad normal deflection (mm) | 0.0587 | 0.1174 |
| Thumb pad normal deflection (mm) | 0.1528 | 0.3055 |
| Index pad total mean deflection (mm) | 0.0864 | 0.1728 |
| Thumb pad total mean deflection (mm) | 0.1548 | 0.3096 |
| Index pad normal pinch compliance (um/N) | 2.936 | 2.936 |
| Thumb pad normal pinch compliance (um/N) | 7.638 | 7.638 |
| Global maximum displacement (mm) | 0.1976 | 0.3953 |
| Palm upper-band elastic twist about Z (deg) | 5.728e-04 | 0.00115 |
| Palm wrist-flange junction peak VM, z <= 20 mm (MPa) | 2.91 | 5.83 |
| Palm radial CMC boss root peak VM (MPa) | 2.91 | 5.83 |
| Palm perimeter rail peak VM (MPa) | 12.48 | 24.96 |
| thumb_cmc_yoke peak VM / FoS | 63.29 / 7.95 | 126.57 / 3.97 |
| index_proximal peak VM / FoS | 88.41 / 5.69 | 176.83 / 2.84 |
| index_link1 peak VM / FoS | 15.24 / 33.00 | 30.49 / 16.50 |
| index_link2 peak VM / FoS | 21.46 / 23.44 | 42.91 / 11.72 |
| Global peak element / nodal-averaged VM (MPa) | 103.90 / 101.62 | 207.80 / 203.24 |
| Minimum Al / steel yield FoS | 5.69 / 11.26 | 2.84 / 5.63 |

**Penalty-tie note:** the medium-mesh `index_proximal` Case A peak VM of 176.83 MPa (FoS 2.84) is a conservative penalty-tie artifact. `index_proximal` Case A peak VM drops monotonically from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine) because a fixed per-node penalty stiffness of 1e9 N/m concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. On the fine mesh (`index_proximal` FoS 6.36), `thumb_cmc_yoke` (FoS 3.97 pinch, 3.30 grasp) is the true governing aluminum component across both manipulation poses.

Index chain FEA pin reactions at 40 N: DIP `index_pins_2` 88.10 N, PIP `index_pins_7` 42.91 N, MCP `index_pins_5` 80.81 N, actuator pushrod/anchor `index_pins_1` 109.41 N. The maximum pin peak VM across the full hand is 207.80 MPa in `thumb_pins_1` (17-4PH H900, FoS 5.63); the maximum index pin peak is 120.22 MPa in `index_pins_6` (FoS 9.73). The ideal-pin analytical FBD loads are higher (actuator 223.00 N, PIP 284.82 N) because bonded ties carry joint bending moments; actuator and pin sizing should use the analytical loads, not the tied-FEA reactions.

![Joint load transfer](analysis/figures/02_joint_load_transfer.png)

*Figure 02. Joint reaction forces and effective aluminum bore bearing stress at 40 N pinch for the index and thumb chains and the locked CMC mount, comparing FEA reactions with ideal-pin analytical FBD loads.*

### Case B: Pose 3 Power Grasp (100 N Fingers Plus 50 N Thumb Reaction)

Case B applies 25 N per finger over the selected palmar contact faces of the middle and distal phalanges (100 N total finger load) plus 50 N normal reaction on `thumb_pad`. Global maximum displacement is 0.4955 mm at CAD coordinates [-6.13, 27.26, 71.98] mm. Global peak element VM is 317.92 MPa (nodal-averaged 316.78 MPa).

| Finger or pad | Mean deflection (mm) |
|---|---:|
| index_distal_palmar | 0.0303 |
| middle_distal_palmar | 0.0465 |
| ring_distal_palmar | 0.0551 |
| pinky_distal_palmar | 0.0219 |
| thumb_pad | 0.3908 |

- Closed palm perimeter rail peak VM = 11.49 MPa; wrist-flange junction peak VM = 5.45 MPa for z <= 20 mm and 5.45 MPa in the 10 to 25 mm band.
- Actuator anchor clevis peak VM in `palm_frame` = 4.31 MPa; `thumb_cmc_yoke` peak VM = 152.51 MPa (FoS 3.30); `thumb_proximal` = 130.51 MPa (FoS 3.85); `thumb_link1` = 77.40 MPa (FoS 6.50).
- Component minimum yield FoS across the full hand: aluminum 3.30 in `thumb_cmc_yoke`, steel 3.68 in `thumb_pins_1`; overall governing component is `thumb_cmc_yoke` at FoS 3.30.

### Case C: Pose 1 Accidental Lateral Impact (30 N Nominal, 50 N Overload)

Lateral load is applied along +X directly on the index fingertip cap faces within 2.5 mm of the tip along the middle-to-distal axis. Negative X is the exact linear sign reversal and gives identical magnitudes.

| Result | 30 N nominal | 50 N overload |
|---|---:|---:|
| Lateral fingertip deflection (mm) | 0.4648 | 0.7746 |
| Lateral compliance (um/N) | 15.49 | 15.49 |
| Global maximum displacement (mm) | 0.4751 | 0.7918 |
| MCP/PIP clevis `index_proximal` peak VM / FoS | 72.93 / 6.90 | 121.54 / 4.14 |
| `index_middle` peak VM / FoS | 51.64 / 9.74 | 86.06 / 5.84 |
| Highest index pin `index_pins_2` peak VM / FoS | 185.00 / 6.32 | 308.33 / 3.79 |
| `palm_frame` peak VM / FoS | 45.60 / 11.03 | 76.01 / 6.62 |
| Global peak element VM (MPa) | 185.00 | 308.33 |
| Minimum Al / steel yield FoS | 6.90 / 6.32 | 4.14 / 3.79 |

The lateral fingertip compliance of 15.49 um/N is about 5.3x the normal pinch pad compliance of 2.936 um/N, and the FEA tip deflection at 50 N is 4.23x the prismatic root beam estimate of 0.183 mm. The difference is caused by joint and clevis local flexibility, coupled link load paths, and sharp-edge bore and clevis stress concentrations at the tied pin interfaces rather than a prismatic beam root.

### Case D: Pose 1 Structural Modal (Wrist Flange Fixed)

Modal mesh: Pose 1 medium, 138,050 nodes, 66,545 Tet10, 414,150 DOFs, 1,264 wrist nodes fixed in all DOFs. Full assembly mass includes all structural components plus exact pad point masses, with per-component density correction scales from 0.9925 to 1.0840. Eigenproblem relative residual is 1.31391e-04. Undamped free vibration. Mode shape metrics and Figure 06 are normalized by each mode's own global maximum displacement magnitude so colorbars span 0.0 to 1.0.

| Mode | Frequency (Hz) | Dominant exterior motion | Dominant component max normalized displacement (mode max = 1.00) | Palm frame max / RMS (normalized) |
|---:|---:|---|---|---|
| 1 | 343.80 | Coupled extended-finger bending (ring and middle lead, index follows) | ring_distal 1.00, middle_distal 0.82 | 0.058 / 0.029 |
| 2 | 403.55 | Middle and ring finger bending | middle_distal 1.00, ring_distal 0.67 | 0.015 / 0.007 |
| 3 | 407.97 | Ring finger led bending with middle coupling | ring_distal 1.00, middle_distal 0.55 | 0.030 / 0.020 |
| 4 | 427.13 | Middle and ring finger bending (higher order) | middle_distal 1.00, ring_distal 0.88 | 0.017 / 0.009 |
| 5 | 432.67 | Index finger bending | index_distal 1.00, index_middle 0.71 | 0.023 / 0.009 |
| 6 | 462.04 | Index finger bending (second shape) | index_distal 1.00, index_middle 0.71 | 0.033 / 0.020 |

The lowest extended-finger bending mode is Mode 1 at 343.80 Hz, 1.72x above the 200 Hz upper edge of the 100 to 200 Hz robotics force-control band. Palm_frame participation is small in all six extracted modes (maximum normalized component metric 0.058 in Mode 1); the first palm-dominated mode is above 462.04 Hz and is not among the first six. No mode falls inside the 100 to 200 Hz band.

![Modal spectrum and shapes](analysis/figures/06_modal_spectrum_and_shapes.png)

*Figure 06. First six natural frequencies and normalized Mode 1 to 3 exterior deformation magnitude contours for the wrist-fixed hand with full assembly mass. Mode shapes use actual Tet10 exterior surface triangles and per-mode 0.0 to 1.0 normalization.*

### Structural Contours and Stiffness Summary

![Palm and CMC contours](analysis/figures/04_palm_cmc_stress_contours.png)

*Figure 04. Palm frame and thumb CMC yoke exterior surface von Mises contours at 40 N pinch and 100 N power grasp. Center zoom panels omit redundant colorbars and state that they use the same color scale as the left panel. Captions state integration-point and nodal-averaged peaks.*

![Lateral impact and deflection](analysis/figures/05_lateral_impact_and_deflection.png)

*Figure 05. Left: index MCP clevis (`index_proximal`) exterior von Mises at 50 N lateral impact. Center and right: deflected exterior surfaces colored by deformation magnitude with undeformed wireframe overlay for 40 N pinch and 50 N lateral impact.*

![Stiffness compliance curves](analysis/figures/03_stiffness_compliance_curves.png)

*Figure 03. Linear-elastic stiffness compliance curves for Pose 2 normal pinch and Pose 1 lateral impact. Markers are the executed 20/40 N and 30/50 N FEA results; lines are linear slopes through the origin. The x-axis extends to 52 N so the 50 N marker is fully inside the frame.*

### Analytical Cross-Checks, Convergence, and Unit Tests

#### Reaction Equilibrium Gate

For every static solve, reactions are recovered as nodal internal minus applied force at constrained wrist nodes, including element and tie contributions. Acceptance gate: relative force and moment residual below 0.1% (0.001). All static solves pass by many orders of magnitude. Maximum force residual is 8.207e-10 and maximum moment residual is 6.234e-10 across all case and convergence results; these correspond to 8.207e-08% and 6.234e-08% residuals.

| Result file | Case | Force residual (%) | Moment residual (%) | Gate |
|---|---|---:|---:|---|
| caseA_pinch20_medium.json | pinch pose2_pinch | 1.965e-08 | 2.549e-08 | PASS |
| caseA_pinch40_medium.json | pinch pose2_pinch | 1.965e-08 | 2.549e-08 | PASS |
| conv_caseA_coarse_40N.json | pinch pose2_pinch | 8.207e-08 | 5.327e-08 | PASS |
| conv_caseA_fine_40N.json | pinch pose2_pinch | 3.376e-08 | 6.234e-08 | PASS |
| caseB_grasp_medium.json | grasp pose3_grasp | 2.800e-08 | 3.421e-08 | PASS |
| caseC_lateral30_medium.json | lateral pose1_open | 3.404e-08 | 2.886e-08 | PASS |
| caseC_lateral50_medium.json | lateral pose1_open | 3.404e-08 | 2.887e-08 | PASS |
| conv_caseC_coarse_50N.json | lateral pose1_open | 6.754e-09 | 5.889e-09 | PASS |
| conv_caseC_fine_50N.json | lateral pose1_open | 5.463e-08 | 3.758e-08 | PASS |

#### Coarse, Medium, and Fine Tet10 Convergence

Percent shifts use `(fine - medium) / medium` for Fine vs Medium and `(coarse - medium) / medium` for Coarse vs Medium. Fingertip deflection is the index pad normal deflection for Case A and the index fingertip lateral deflection for Case C. Palm peak VM is `component_stress.palm_frame.peak_elem_vm_MPa`; MCP clevis peak VM is `component_stress.index_proximal.peak_elem_vm_MPa`.

| Case | Mesh | Nodes | Tet10 | Fingertip deflection (mm) | palm_frame peak VM (MPa) | MCP clevis peak VM (MPa) |
|---|---|---:|---:|---:|---:|---:|
| Case A 40 N pinch | coarse | 90,159 | 42,449 | 0.14712 | 23.56 | 398.69 |
| Case A 40 N pinch | medium | 135,616 | 65,433 | 0.11745 | 24.96 | 176.83 |
| Case A 40 N pinch | fine | 230,295 | 116,731 | 0.10648 | 18.90 | 79.05 |
| Case A 40 N pinch | Fingertip deflection shift, Fine vs Medium |  |  | -9.34% |  |  |
| Case A 40 N pinch | Fingertip deflection shift, Coarse vs Medium |  |  | 25.27% |  |  |
| Case A 40 N pinch | palm_frame peak VM shift, Fine vs Medium |  |  |  | -24.29% |  |
| Case A 40 N pinch | palm_frame peak VM shift, Coarse vs Medium |  |  |  | -5.62% |  |
| Case A 40 N pinch | MCP clevis peak VM shift, Fine vs Medium |  |  |  |  | -55.29% |
| Case A 40 N pinch | MCP clevis peak VM shift, Coarse vs Medium |  |  |  |  | 125.47% |
| Case C 50 N lateral | coarse | 93,476 | 44,033 | 0.87803 | 71.38 | 240.47 |
| Case C 50 N lateral | medium | 138,050 | 66,545 | 0.77461 | 76.01 | 121.54 |
| Case C 50 N lateral | fine | 232,754 | 117,913 | 0.69939 | 77.34 | 108.80 |
| Case C 50 N lateral | Fingertip deflection shift, Fine vs Medium |  |  | -9.71% |  |  |
| Case C 50 N lateral | Fingertip deflection shift, Coarse vs Medium |  |  | 13.35% |  |  |
| Case C 50 N lateral | palm_frame peak VM shift, Fine vs Medium |  |  |  | 1.75% |  |
| Case C 50 N lateral | palm_frame peak VM shift, Coarse vs Medium |  |  |  | -6.09% |  |
| Case C 50 N lateral | MCP clevis peak VM shift, Fine vs Medium |  |  |  |  | -10.48% |
| Case C 50 N lateral | MCP clevis peak VM shift, Coarse vs Medium |  |  |  |  | 97.85% |

Fingertip deflections shift by -9.34% for Case A and -9.71% for Case C between medium and fine meshes, and by 25.27% and 13.35% between coarse and medium meshes. Local palm and clevis peak stresses are controlled by sharp edges and tied pin-bore contact concentrations and are mesh-sensitive at the tied interface. `index_proximal` Case A peak VM drops monotonically from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine) because a fixed per-node penalty stiffness of 1e9 N/m concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. Consequently, the medium-mesh FoS = 2.84 is a conservative penalty-tie artifact; on the fine mesh (FoS = 6.36), `thumb_cmc_yoke` (FoS = 3.97 pinch, 3.30 grasp) is the true governing aluminum component across both manipulation poses.

#### Analytical Hand-Calculation Cross-Checks

| Check | Method and governing result | Comparison with FEA and design interpretation |
|---|---|---|
| 2D rigid-body static FBD, index 5-link/2-loop four-bar at 40 N pinch | Planar YZ pin centers from CAD: MCP [0.00, 92.00], PIP [39.34, 104.78], DIP [58.46, 86.70], actuator horn [11.01, 84.01], rear anchor [-5.00, 24.00] mm; 9x9 equilibrium residual 9.09e-13 N mm | MCP 148.28 N vs FEA 80.81 N; PIP 284.82 N vs 42.91 N; DIP 119.95 N vs 88.10 N; actuator 223.00 N vs 109.41 N. Bonded ties carry joint moments, so FEA is an upper bound on bending stiffness and modal frequency and a lower bound on index linkage and actuator forces. Use ideal-pin FBD loads (223.0 N actuator, 284.8 N PIP) for actuator and pin sizing; on thumb_pins_1 the locked tie acts as the braked CMC flexion shaft carrying full holding torque. |
| Euler critical buckling of highest-compression link bar | 5.5 x 2.2 mm Al 7075-T6 bar, pinned-pinned, I_min = 4.8803e-12 m4, area 12.10 mm2; governing index_link2 in Case A, L = 24.51 mm, compression 50.18 N; P_cr = 5751.2 N | Buckling FoS = P_cr / P_comp = 114.6; Euler critical stress 475.3 MPa. Link bars have large buckling reserve for the present load cases. |
| Lateral cantilever beam check, 50 N impact | Extended index length MCP to tip 90.1 mm; proximal root section 9.5 x 13.0 mm, I = 9.2882e-10 m4, c = 0.0047 m; M_root = 4.505 N m | Nominal sigma = 23.04 MPa and delta = 0.183 mm; FEA tip 0.775 mm (4.23x nominal) and index_proximal peak VM 121.54 MPa (5.28x nominal). Joint and clevis flexibility and tied bore stress concentration dominate over prismatic beam bending. |
| Pin shear and aluminum bore bearing at 40 N pinch | Double shear F / (2A) with pin d = 3.0 mm, A = 7.069 mm2; bearing F / (d t) with CAD contact span t | DIP 88.10 N: tau 6.23 MPa, bearing 2.77 MPa; PIP 42.91 N: tau 3.03 MPa, bearing 2.49 MPa; MCP 80.81 N: tau 5.72 MPa, bearing 4.71 MPa; actuator anchor 109.41 N: tau 7.74 MPa, bearing 9.60 MPa; thumb IP 37.45 N: tau 2.65 MPa, bearing 1.80 MPa; thumb CMC flexion 37.45 N: tau 2.65 MPa, bearing 1.60 MPa. Hand shear and bearing margins are large; FEA pin peak VM (38.85 to 207.80 MPa) includes local bending and contact concentration. |

#### Full CrucibleFEA Unit Test Suite

Command run in the solver repo `/Users/ajeet/Projects/crucible-fea`: `./build/FEA_Tests --gtest_brief=1`. Result: 104 tests from 46 test suites ran, all 104 passed, 0 failed, 0 skipped. Raw logs are `analysis/results/unit_tests.log` and `analysis/results/gtest_results.json`.

---

## Analysis Verification and Quality Gates

| Gate or check | Target | Measured | Status |
|---|---:|---:|---|
| Geometry rebuild and interference | 45 closed bodies, 0 interference in 3 poses | 45 closed, 0 interference, 0 errors | PASS |
| Static reaction equilibrium, all cases and convergence solves | below 0.1% force and moment | max force 8.207e-08%, max moment 6.234e-08% | PASS |
| Coarse/medium/fine Tet10 convergence, Case A 40 N and Case C 50 N | reported with explicit percent shifts | Complete; shifts tabulated in Section 5.4 | PASS with local tied stress caveat |
| Analytical FBD, Euler buckling, cantilever, pin and bearing checks | independent hand calculations | Complete; FBD residual 9.09e-13 N mm; buckling FoS 114.6 | PASS |
| Full CrucibleFEA test suite | zero failures and zero skipped tests | 104 of 104 passed, 46 suites, 0 failed, 0 skipped | PASS |
| Figures | six PNGs from actual Tet10 exterior triangles, inspected | 6 of 6 generated, visually checked, text and values match REPORT.md | PASS |
| Plot and report agreement | numerical agreement | Figures 01 to 06 match REPORT.md JSON values and subtitles | PASS |
| Locked CAD, STEP, and drawings unchanged | read-only analysis inputs | No CAD or drawing changes; locked files untouched | PASS |
| Experimental validation | test correlation | No test data available | Open, not validated |

**Credibility and validation statement (NASA-STD-7009B, ASME V&V 10-2019, ASME V&V 20-2009, NAFEMS R0134):** the models are solution-verified with documented equilibrium, mesh-sensitivity, analytical hand-check, and regression-test evidence. Validation against independent experimental data has not been performed. Formal NASA-STD-7009B capability and results factor ratings, quantitative uncertainty quantification, and risk acceptance are not claimed. The limitations and open items in Section 9 define the current credibility boundary. Backup data are in `analysis/REPORT.md`, `analysis/results/`, `audit/verification.json`, and `build/build_eval.json`.

---

## Design Implications and Real-World Usage

### Thumb CMC Load Path Governs Manipulation Strength

Under 40 N pinch and 100 N power grasp, the true governing aluminum component is `thumb_cmc_yoke`: 126.57 MPa (FoS 3.97) in pinch and 152.51 MPa (FoS 3.30) in grasp, with `thumb_proximal` at 90.3 MPa and 130.5 MPa. The governing steel component is `thumb_pins_1` at 207.80 MPa (FoS 5.63) in pinch and 317.92 MPa (FoS 3.68) in grasp. The thumb chain is therefore the lowest material-specific margin in both manipulation poses. The medium-mesh `index_proximal` pinch value of FoS 2.84 is a conservative penalty-tie artifact; on the fine mesh its FoS rises to 6.36, leaving `thumb_cmc_yoke` as the governing aluminum component.

### Actuator and Pin Sizing Must Use Ideal-Pin Analytical Loads

Because the bonded pin-to-bore penalty ties transmit joint bending moments like fixed joints, the FEA acts as an upper bound on bending stiffness and modal frequency and a lower bound on index linkage and actuator forces. Actuator and pin sizing should therefore use the ideal-pin analytical FBD loads (223.0 N actuator, 284.8 N PIP) rather than the tied-FEA reactions (109.4 N, 42.9 N). The exception is `thumb_pins_1`, where the locked tie acts as the braked CMC flexion shaft and transfers the full holding torque. The hand shear and bearing checks at these analytical loads are far below yield, but local pin bending and contact stress remain the fatigue-screening quantities.

### Pinch, Grasp, and Lateral Stiffness

- **Normal pinch:** index pad normal compliance is 2.936 um/N and thumb pad normal compliance is 7.638 um/N. The thumb side is about 2.6x softer than the index side, so pinch force control sees asymmetric pad and chain compliance.
- **Power grasp:** distal palmar deflections are 0.0303 mm (index), 0.0465 mm (middle), 0.0551 mm (ring), and 0.0219 mm (pinky); thumb pad mean deflection is 0.3908 mm at 50 N thumb reaction. Palm twist about Z is 0.00219 deg in grasp and 0.00115 deg in 40 N pinch, so palm torsional compliance is not a manipulator precision limit.
- **Lateral impact:** extended index fingertip lateral compliance is 15.49 um/N, about 5.3x the normal pinch pad compliance, and the 50 N tip deflection is 0.7746 mm. Stiffness is governed by cleared pin-bore joints and clevis cheeks rather than the beam section; topology optimization should preserve boss and bore thickness and remove mass from low-stress side pockets and link webs.

### Modal Bandwidth and Control Implications

The first six natural frequencies are 343.80, 403.55, 407.97, 427.13, 432.67, and 462.04 Hz. The lowest mode is coupled extended-finger bending at 343.80 Hz, 1.72x above the 200 Hz upper edge of the 100 to 200 Hz robotics force-control band. Palm participation is small in all six modes, and no mode falls inside the control band. Mass reduction in the palm and link bars will lower these frequencies; the topology study should include a modal constraint floor above 200 Hz and re-solve the reduced model to confirm.

### Mass Budget and Topology Opportunity

Pose 2 total CAD mass is 520.12 g, with 488.25 g aluminum, 28.21 g steel, and 3.66 g silicone. The palm_frame is the single largest component at 104,226 mm3 and 292.9 g, about 56% of total mass, yet its medium peak stress is only 25.0 MPa in 40 N pinch, 11.5 MPa in power grasp, and 76.0 MPa in 50 N lateral impact (FoS 6.62). The palm is over-designed for the present load cases and is the largest mass-removal opportunity, provided the wrist flange root, four bolt-hole bosses, CMC radial boss ring, and lower actuator clevis rail are preserved.

### Operating Envelope and Application Guidance

| Parameter | Range or value | Design use |
|---|---|---|
| Precision pinch load | 20 N nominal, 40 N peak normal per pad plus 0.3x shear | Index pad normal deflection 0.1174 mm at 40 N; thumb pad 0.3055 mm; index compliance 2.936 um/N |
| Power grasp load | 100 N total finger load (25 N per finger) plus 50 N thumb pad reaction | Per-finger distal deflection 0.022 to 0.055 mm; thumb pad 0.3908 mm; peak VM 317.92 MPa |
| Lateral impact load | 30 N nominal, 50 N overload at extended index fingertip | Fingertip lateral deflection 0.7746 mm at 50 N; lateral compliance 15.49 um/N |
| Assembly mass | 520.12 g Pose 2 CAD mass; 522.64 g Pose 1 drawing BOM mass | Wrist and actuator payload budget; 2.52 g difference from retracted actuator rod trim lengths in Pose 2 |
| First dry mode | 343.80 Hz | Above the 100 to 200 Hz robotics force-control band by 1.72x |
| Material margins | Aluminum minimum FoS 3.30 (grasp); steel minimum FoS 3.68 (grasp); fine-mesh index_proximal 6.36 | Yields ample margin for the analyzed loads; use analytical FBD loads for actuator and pin sizing |
| Tactile pads | Five silicone pads, 1.3 to 1.5 mm proud of pocket floor | Replaceable contact surface; compliance not modeled in structural stiffness; pad mass retained in modal |

**Real-world usage.** This hand is intended for human-scale robotic manipulation where a compact five-finger assembly must perform precision pinch, power grasp, and accidental lateral contact without yielding. The locked Rev B design has verified strength and stiffness margins for 40 N pinch, 100 N finger load with 50 N thumb reaction, and 50 N fingertip lateral overload, and its first six modes sit well above typical 100 to 200 Hz force-control bandwidth. The thumb CMC yoke, its flexion pin, and the palm mass are the primary design levers for a Rev C topology-optimized concept. The model is solution-verified but not test-validated; bench load testing of the thumb CMC stack, pinch and grasp stiffness measurement, modal tap testing, and cyclic life testing are recommended before production release.

### Recommended Next Steps

| Action | Priority | Basis |
|---|---|---|
| Apply Rev C topology optimization to the palm perimeter frame and link webs, keeping boss, bore, wrist root, and actuator rail thickness | High | Palm is 56% of mass with only 25.0 MPa pinch, 11.5 MPa grasp, 76.0 MPa lateral peak stress |
| Thicken and fillet the thumb CMC yoke root and riser; review `thumb_pins_1` and `thumb_pins_2` diameter and condition | High | Yoke FoS 3.97 pinch and 3.30 grasp; `thumb_pins_1` FoS 5.63 pinch and 3.68 grasp; `thumb_proximal` 3.85 grasp |
| Add cheek and boss root fillets and local bore refinement at the index MCP and PIP clevis | High | Medium-mesh index_proximal is a tied-bore artifact; lateral impact index_proximal FoS 4.14 and index_pins_2 FoS 3.79 |
| Size actuators and pins with ideal-pin analytical FBD loads (223.0 N actuator, 284.8 N PIP), not tied-FEA reactions | High | Bonded ties carry bending moments and under-predict index linkage and actuator forces |
| Perform bench load, pinch and grasp stiffness, modal, and cyclic tests | High | Current study is solution-verified only; no experimental validation data exist |
| Model silicone pad compliance and friction distribution in a future contact study | Medium | Current pads are rigid load maps on the aluminum pocket floor; pad compliance and pull-out friction are not represented |
| Re-solve modal and structural cases after any Rev C mass removal | Medium | Mass reduction lowers the 343.80 Hz first mode and changes load paths |
| Confirm ISO 2768 edition before the next drawing revision | Low | Released Rev B drawings cite ISO 2768-mK; confirm current edition at next release |

---

## Rev C Topology Optimization Recommendations

1. **Thumb CMC load path governs the current design.** Under 40 N pinch and 100 N power grasp `thumb_cmc_yoke` reaches 126.6 MPa and 152.5 MPa (Al FoS 3.97 and 3.30), `thumb_pins_1` reaches 207.8 MPa and 317.9 MPa (steel FoS 5.63 and 3.68), and `thumb_proximal` reaches 90.3 MPa and 130.5 MPa. `index_proximal` Case A peak VM drops monotonically from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine) because a fixed per-node penalty stiffness of 1e9 N/m concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. Consequently, the medium-mesh FoS = 2.84 is a conservative penalty-tie artifact; on the fine mesh (FoS = 6.36), `thumb_cmc_yoke` (FoS = 3.97 pinch, 3.30 grasp) is the true governing aluminum component across both manipulation poses. Rev C should thicken the yoke root and riser transition, add root fillets around the pivot boss and link ear, and consider a larger diameter or higher-strength condition pin at `thumb_pins_1` and `thumb_pins_2`.
2. **Index proximal clevis is a tied-bore stress indicator and lateral impact hotspot.** At 40 N pinch `index_proximal` shows 176.8 MPa on the medium mesh (FoS 2.84), dropping to 79.05 MPa on the fine mesh (FoS 6.36) under the penalty-tie behavior explained above; at 50 N lateral impact the MCP/PIP clevis body reaches 121.5 MPa (FoS 4.14) with the highest index pin `index_pins_2` at 308.3 MPa (steel FoS 3.79). The coarse mesh shows a higher local peak of 398.7 MPa at the tied bores, indicating sharp-edge sensitivity. Add cheek root fillets, local web thickening around the MCP and PIP pin bores, and smooth the clevis slot corners before topology material removal.
3. **Lateral stiffness is joint-dominated but remains within yield.** The extended index fingertip lateral compliance is 15.49 um/N, about 5.3x the normal pinch pad compliance of 2.94 um/N, and FEA tip deflection is 4.23x the prismatic root beam estimate. Stiffness is governed by the cleared pin-bore joints and clevis cheeks rather than the beam section, so topology optimization of the phalanx shells should preserve boss and bore thickness and focus mass removal on low-stress side pockets and link webs.
4. **Palm mass is topologically over-designed for the present load cases.** The `palm_frame` is the single largest mass component (104,226 mm3 Pose 2, 292.9 g, 56% of total mass), but its medium peak stress is only 25.0 MPa in 40 N pinch, 11.5 MPa in power grasp, and 76.0 MPa in 50 N lateral impact (FoS 6.62). Topology optimization can remove mass from the closed perimeter frame side walls and central window rails while preserving the wrist flange root, four bolt-hole bosses, the CMC radial boss ring, and the lower actuator clevis rail. Add fillets at the existing sharp rail-to-flange and boss junctions to reduce local peaks.
5. **Link bars and buckling margin have substantial reserve.** Maximum finger link bar peak VM is 112.3 MPa in `index_link1` at 50 N lateral impact (Al FoS 4.48); the highest-compression link bar in pinch and grasp has Euler buckling safety factor 114.6. Link bars can be slimmed in low-stress spans or converted to a topologically shaped web while keeping pin boss eyes and minimum thickness for buckling.
6. **Modal bandwidth is not the limiting constraint.** The first six modes lie at 343.8 to 462.0 Hz, with the lowest extended-finger bending mode at 343.8 Hz, well above the 100 to 200 Hz force-control band. Mass reduction in the palm and link bars will lower these frequencies, so the topology study should include a modal constraint floor above 200 Hz: the palm mode is already outside the first six modes, and removing moderate palm mass is unlikely to pull the first bending mode into the control band, but the reduced model must be re-solved to confirm.
7. **Pads and non-contacting clearance interfaces remain design levers.** Rigid load mapping shows the aluminum pocket floor stresses are low; pad compliance and friction distribution are not included. Rev C should add a replaceable silicone pad seat or chamfer and keep clearance faces free of unintended contact loads.

---

## Limitations and Risks

- **No experimental validation:** no bench load, stiffness, modal, or fatigue test data exist in the project. ASME V&V 10-2019 and ASME V&V 20-2009 validation is not satisfied; all results are solution-verified and unvalidated.
- **No CFD or thermal analysis:** the locked design has no fluid or thermal domain. No CFD or CHT result is claimed; if a future thermal or fluid study is added, ASME V&V 20-2009 and AIAA G-077-1998 apply.
- **Locked CAD sliver repair:** the exported palm BRep contains a tiny self-intersecting boolean sliver near the pinky MCP region; the structural palm mesh is built from cleaned surface triangulation and TetGen. Locked kernel palm volumes from `audit/verification.json` are used for mass. This local repair is the only geometric idealization and is documented in the mesh metadata (`analysis/meshes/*_meta.json`).
- **Tied joints and actuator or CMC coupling:** pin-to-bore and locked actuator and CMC interfaces are penalty constraints, so they transmit both force and moment like bonded joints; frictionless pin rotation, contact separation, clearance take-up, and nonlinear friction are not modeled. This is why the ideal-pin analytical FBD differs from FEA joint reaction forces and why actuator and pin sizing must use the FBD loads.
- **Penalty-tie mesh behavior:** a fixed per-node penalty stiffness of 1e9 N/m concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. `index_proximal` Case A peak VM drops from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine); the medium-mesh FoS 2.84 is a conservative artifact, and the fine-mesh `thumb_cmc_yoke` FoS values govern the aluminum margin.
- **Rigid tactile pads:** silicone compliance is excluded; loads are mapped uniformly to the aluminum pocket floors. Pad mass is retained for modal analysis, but pad stiffness, friction, viscoelasticity, and contact pressure distribution are not modeled.
- **Linear static and undamped modal assumptions:** small displacement, linear elastic isotropic materials, no plasticity, no pre-stress, no gravity, and no damping. Linear T10 straight-sided elements approximate curved CAD surfaces with faceted surface meshes; curved second-order elements were avoided to eliminate negative Jacobians on small pins.
- **Convergence:** fingertip deflections shift by -9.34% for Case A and -9.71% for Case C between medium and fine meshes, and by 25.27% and 13.35% between coarse and medium meshes. Local peak stresses at tied clevis and pin interfaces are mesh-sensitive and should be refined with fillets and local mesh refinement in Rev C; material-specific FoS estimates based on the medium mesh are conservative for global load-path assessment but are not a substitute for fatigue qualification.
- **Actuator mass and stiffness:** CAD barrels, rods, housing, and yoke are structural solids with locked BOM densities and locked tie coupling. No unlisted motor rotor, gearbox, brake, or electronics mass or inertia is included; the modal solve covers the locked CAD hardware mass plus exact pad mass only.
- **Loading idealizations:** Case C uses the +X direction; -X is the exact linear sign reversal. Case B palmar-face selection uses the locked finger pad normal to pick faces normal to the local grasp surface. Case A pull-out direction is the global +Z direction projected into the pad plane. Opposite finger normal loads cancel globally in the pinch model and the net applied force is pure pull-out shear.
- **Geometry and drawing status:** Rev B CAD has sharp edges and omitted pocket fillets and chamfers in some locations because of CAD recompute stability; the Rev B drawings are Released with general tolerance ISO 2768-mK and the edition should be confirmed before the next drawing revision. No CAD or drawing changes were made in the analysis pass.

---

## Standards Traceability

Research into industry standard report requirements for CAD, CFD, and FEA documentation identified the expected report elements summarized below: document and configuration control; an executive summary and introduction that state the component, design conditions, governing basis, software and drawings; a description and verification of the model; clear presentation of results with labeled figures, units, locations, stress averaging, and deformed-shape scale; an explicit conclusion and statement of design acceptability; and attachment of supporting calculations, drawings, and data pedigree. For structural FEA, the commonly cited report contents are the executive summary, introduction, model description and verification, results presentation, conclusion, document control and page numbering, figure and table referencing, drawing attachment, and supporting documentation in AB-520 Section 5.3; NAFEMS R0098 identifies project reporting as a quality-assurance and posterity record and NAFEMS R0134 defines the validation evidence spectrum. For CFD or CHT, the comparable framework is ASME V&V 20-2009 with iterative convergence, conservation, grid sensitivity, and validation uncertainty, but no CFD or CHT case exists in this project.

This table maps the report sections to the standards and guidance used for structure, data control, verification, and credibility. It is a methodological traceability matrix, not a claim of formal certification. Paywalled standards were used through official scope pages; the ISO 2768 edition status is from secondary summaries and should be confirmed before altering drawings.

| Report section | Must state | Primary standards and sources |
|---|---|---|
| Document status, revision, configuration control | Revision, release status, change history, approval state, data package, locked inputs | ASME Y14.100-2017; ASME Y14.35-2025; ISO 10007:2017; MIL-STD-31000B |
| Executive summary, decision summary, conclusions | Best estimate, credibility, fitness for intended use, where to find backup data, design impact | ANSI/NISO Z39.18-2005 (R2010); NASA-STD-7009B; AB-520 Section 5.3.1 and 5.3.5 |
| Scope, intended use, requirements | What is analyzed and excluded, requirement-to-evidence trace, no CFD statement | ISO/IEC/IEEE 15288:2023; NASA/SP-2016-6105 Rev 2; ASME V&V 40-2018 |
| Configuration, geometry, tolerances, drawings | Geometry revision, 45 closed bodies, STEP AP21/AP242 files, four-sheet drawing package, BOM, ISO 2768-mK note | MIL-STD-31000B; ASME Y14.5-2018; ASME Y14.24-2020; ASME Y14.34-2013; ASME Y14.41-2026; ISO 10303-21:2016; ISO 10303-242:2022 |
| CAD model quality | Closed solids, single palm shell, zero interference, mass properties, volume cross-check, drawing presence | Engineering QA; verification concept in NASA-STD-7009B and ISO/IEC/IEEE 15288:2023 |
| FEA method and materials | Idealization, T10 elements, ties, contacts, loads, mass lumping, material allowables, boundary conditions | ASME V&V 10-2019; NASA-STD-7009B; NASA-STD-6016C; MMPDS; NAFEMS R0098 |
| FEA verification and validation | Mesh convergence, reaction equilibrium, analytic hand checks, regression tests, validation gap | ASME V&V 10-2019; NASA-STD-7009B; NAFEMS R0098; NAFEMS R0134; AB-520 Sections 7.3 and 8 |
| Factors of safety and margins | Factor, allowable, margin of safety, material-specific yield FoS, interpretation of penalty-tie artifacts | NASA-STD-5001B w/Change 3; NASA-STD-6016C; MMPDS |
| Results presentation | Labeled figures and tables, location, stress type and averaging, deformed shape scale, comparison with criteria | AB-520 Sections 7.3.2, 7.3.3, and 8.1; NAFEMS R0098 |
| Limitations, risks, caveats | Unmet criteria, violated assumptions, defects, residual risk, validation boundary | NASA-STD-7009B; ASME V&V 40-2018; NAFEMS R0134 |
| Traceability, references, appendices | Requirements matrix, file index, data pedigree, glossary | MIL-STD-31000B; ISO 10007:2017; NASA-STD-7009B; ASME VVUQ 1-2022 |
| CFD or CHT if added in a future revision | Governance equations, mesh, boundary conditions, conservation, grid sensitivity, validation uncertainty | ASME V&V 20-2009 (R2021); AIAA G-077-1998; Celik et al. 2008 |
| Report certification and operator statement | Certified operator statement, document number, page numbering, attached drawings and supporting calculations | AB-520 Sections 5.3.6 and 5.3.7; not claimed in this project report |

**Interpretation of the standards mapping.** ASME V&V 10-2019 applies computational solid mechanics verification and validation; ASME V&V 20-2009 applies CFD and heat-transfer verification and validation and is listed only for completeness because no CFD is performed here; ASME V&V 40-2018 provides risk-informed credibility guidance; NASA-STD-7009B is the controlling NASA models-and-simulations credibility standard; NASA-STD-5001B provides structural design and test factors and margin-of-safety concepts; AB-520 Section 5.3 defines FEA report contents for pressure-equipment design-by-analysis submissions and is used here as a report-quality reference only. The project does not claim formal compliance, certification, or a Professional Engineer certification statement.

---

## References

**Standards and government guidance**

1. ANSI/NISO Z39.18-2005 (R2010), *Scientific and Technical Reports: Preparation, Presentation, and Preservation*, National Information Standards Organization. https://www.niso.org/publications/z39.18-2005-r2010
2. ISO/IEC/IEEE 15288:2023, *Systems and software engineering: System life cycle processes*, ISO/IEC/IEEE. https://www.iso.org/standard/81702.html
3. ISO 10007:2017, *Quality management: Guidelines for configuration management*, ISO. https://www.iso.org/standard/10007
4. MIL-STD-31000B, *Technical Data Packages*, U.S. Department of Defense, 2018-10-31. https://quicksearch.dla.mil/qsDocDetails.aspx?ident_number=276980
5. ASME Y14.5-2018, *Dimensioning and Tolerancing*, ASME. https://www.asme.org/codes-standards/find-codes-standards/y14-5-dimensioning-tolerancing/2018
6. ASME Y14.100-2017, *Engineering Drawing Practices*, ASME. https://www.asme.org/codes-standards/find-codes-standards/y14-100-engineering-drawing-practices
7. ASME Y14.24-2020, *Types and Applications of Engineering Drawings*, ASME. https://www.asme.org/codes-standards/find-codes-standards/y14-24-types-applications-engineering-drawings
8. ASME Y14.34-2013, *Associated Lists*, ASME. https://www.asme.org/codes-standards/find-codes-standards/y14-34-associated-lists
9. ASME Y14.35-2025, *Revision of Engineering Product Definition Datasets and Associated Documents*, ASME. https://www.asme.org/codes-standards/find-codes-standards/y14-35-revision-engineering-product-definition-datasets-associated-documents
10. ASME Y14.41-2026, *Digital Product Definition Data Practices*, ASME. https://www.asme.org/codes-standards/find-codes-standards/y14-41-digital-product-definition-data-practices
11. ISO 10303-21:2016, *Industrial automation systems and integration: Product data representation and exchange, Part 21: Implementation methods: Clear text encoding of the exchange structure*, ISO. https://www.iso.org/standard/63141.html
12. ISO 10303-242:2022, *Industrial automation systems and integration: Product data representation and exchange, Part 242: Managed model-based 3D engineering*, ISO. https://www.iso.org/standard/84667.html
13. ASME V&V 10-2019 (R2025), *Standard for Verification and Validation in Computational Solid Mechanics*, ASME. https://www.asme.org/codes-standards/find-codes-standards/standard-for-verification-and-validation-in-computational-solid-mechanics
14. ASME V&V 20-2009 (R2021), *Standard for Verification and Validation in Computational Fluid Dynamics and Heat Transfer*, ASME. https://www.asme.org/codes-standards/find-codes-standards/standard-for-verification-and-validation-in-computational-fluid-dynamics-and-heat-transfer
15. ASME V&V 40-2018, *Assessing Credibility of Computational Modeling through Verification and Validation: Application to Medical Devices*, ASME. https://www.asme.org/codes-standards/find-codes-standards/assessing-credibility-of-computational-modeling-through-verification-and-validation-application-to-medical-devices
16. ASME VVUQ 1-2022, *Verification, Validation, and Uncertainty Quantification Terminology in Computational Modeling and Simulation*, ASME. https://www.asme.org/codes-standards/publications-information/verification-validation-uncertainty
17. AIAA G-077-1998 (2002), *Guide for the Verification and Validation of Computational Fluid Dynamics Simulations*, AIAA. https://doi.org/10.2514/4.472855
18. Celik, I.B., Ghia, U., Roache, P.J., Freitas, C.J., Coleman, H., and Raad, P.E., "Procedure for Estimation and Reporting of Uncertainty Due to Discretization in CFD Applications," *ASME Journal of Fluids Engineering*, 130(7):078001, 2008. https://doi.org/10.1115/1.2960953
19. NASA/SP-2016-6105 Rev 2, *NASA Systems Engineering Handbook*, NASA. https://www.nasa.gov/wp-content/uploads/2018/09/nasa_systems_engineering_handbook_0.pdf
20. NASA-STD-7009B, *Standard for Models and Simulations*, NASA, 2024-03-05. https://standards.nasa.gov/standard/NASA/NASA-STD-7009
21. NASA-HDBK-7009B, *Models and Simulations Handbook*, NASA, 2026-02-03. https://standards.nasa.gov/standard/NASA/NASA-HDBK-7009
22. NASA-STD-5001B w/Change 3, *Structural Design and Test Factors of Safety for Spaceflight Hardware*, NASA, revalidated 2022-10-24. https://standards.nasa.gov/sites/default/files/standards/NASA/B-w/CHANGE-3/3/2022-10-24-NASA-STD-5001B-w-Change-3-Approved.pdf
23. NASA-STD-6016C w/Change 2, *Standard Materials and Processes Requirements for Spacecraft*, NASA. https://standards.nasa.gov/standard/NASA/NASA-STD-6016
24. MMPDS, *Metallic Materials Properties Development and Standardization*, Federal Aviation Administration and participating agencies. https://www.mmpds.org/
25. GSFC-STD-7000B, *General Environmental Verification Standard (GEVS) for GSFC Flight Programs and Projects*, NASA Goddard, 2021-04-28. https://standards.nasa.gov/standard/GSFC/GSFC-STD-7000
26. NAFEMS, *A Designer's Guide to Simulation with Finite Element Analysis*, R0098. https://www.nafems.org/publications/resource_center/r0098/
27. NAFEMS, *Guidelines for Validation of Engineering Simulations*, R0134, 2024-12-02. https://www.nafems.org/publications/resource_center/r0134/
28. NAFEMS, *Engineering Simulation Quality Management Guidelines*, R0129, 2020-04-30. https://www.nafems.org/publications/resource_center/r0129/
29. ABSA, *Finite Element Analysis (FEA) Guidelines*, AB-520 Edition 2, Revision 0, 2023-10-26. https://www.absa.ca/media/1210/ab-520-finite-element-analysis-fea-requirements.pdf
30. ISO 2768-mK project drawing note; ISO 2768:2026 and ISO 22081:2021 edition transition noted from industry standards summaries and subject to ISO catalogue confirmation. https://www.iso.org/standard/85741.html and https://www.iso.org/standard/7748.html

**Project and technical references**

31. Roark, R.J. and Young, W.C., *Formulas for Stress and Strain*, McGraw-Hill (beam and column hand checks).
32. Timoshenko, S.P. and Goodier, J.N., *Theory of Elasticity*, McGraw-Hill (linear elasticity and contact stress background).
33. Gere, J.M. and Timoshenko, S.P., *Mechanics of Materials*, Thomson (Euler buckling and pin shear and bearing checks).
34. SolidCraft documentation for parametric modeling, topology inspection, interference checking, and STEP export.
35. CrucibleFEA solver and CLI documentation, `/Users/ajeet/Projects/crucible-fea/SKILL.md` and `docs/agent-usage.md` (Tet10 static and modal solves, verification gates).
36. Project reports: `analysis/REPORT.md` (full multi-pose structural and modal FEA methods, tables, figures, and limitations); `analysis/results/` (raw JSON and binary field data); `audit/verification.json` (machine-readable Rev B geometry audit); `drawings/dexterous_hand_revB_drawings.pdf` (four-sheet Rev B drawing package).

---

## Reproducibility and Project Structure

### Tech Stack

| Tool | Purpose |
|---|---|
| SolidCraft MCP and desktop app | Parametric solid modeling, pose parameter states, interference and clearance inspection, screenshots, STEP export, and Rev B drawing package |
| Python 3 with numpy, scipy, matplotlib, Gmsh, TetGen, and pymeshfix | Assembly mesh generation, palm surface repair, analytical hand checks, figure generation, and report assembly |
| CrucibleFEA | 3D Tet10 static and modal FEA, tie constraints, reaction equilibrium recovery, component stress and yield FoS, and full unit test suite |
| Eigen sparse direct solver (`SimplicialLDLT`) | Sparse direct solve for the 270k to 698k DOF assembly models |
| GTest | CrucibleFEA unit test suite: 104 tests from 46 suites, 0 failed, 0 skipped |
| STEP AP21/AP242 | Neutral solid export for each pose |
| PNG 1600 x 1200 and 300 DPI figures | Pose screenshots and analysis figures |

### Reproducing the Build and Analysis

```bash
# Rebuild CAD command batches (applying batches requires SolidCraft MCP tools)
bash scripts/rebuild_all.sh

# Validate machine-readable geometry and build evidence
python3 -m json.tool audit/verification.json > /dev/null
python3 -m json.tool build/build_eval.json > /dev/null

# Rebuild the study driver and regenerate study inputs (from repo root)
bash analysis/scripts/build_driver.sh
analysis/.venv/bin/python analysis/scripts/extract_bom.py
analysis/.venv/bin/python analysis/scripts/extract_pad_info.py
analysis/.venv/bin/python analysis/scripts/build_config.py

# Regenerate the nine coarse/medium/fine assembly meshes
analysis/.venv/bin/python analysis/scripts/mesh_assembly.py --poses pose1_open pose2_pinch pose3_grasp --levels coarse medium fine

# Run the full FEA matrix (Cases A to D plus convergence solves) if a re-solve is intended
bash analysis/scripts/run_study.sh

# Regenerate analytical checks, figures, report, and consistency verification from existing results
analysis/.venv/bin/python analysis/scripts/analytical_checks.py
analysis/.venv/bin/python analysis/scripts/make_figures.py
analysis/.venv/bin/python analysis/scripts/build_report.py
python3 analysis/scripts/verify_study.py

# Run the full CrucibleFEA unit test suite
(cd /Users/ajeet/Projects/crucible-fea && ./build/FEA_Tests --gtest_brief=1)
```

The report and target figure polish in this task were produced from the existing results under `analysis/results/` without re-running any FEA solve and without modifying the locked CAD geometry, STEP exports, or drawings. Input meshes live under `analysis/meshes/`; intermediate binary displacement and mode fields live alongside result JSON under `analysis/results/`.

### Project Structure

```text
humanoid-hand/
├── AGENTS.md
├── README.md
├── dexterous_hand_master.sc
├── analysis/
│   ├── REPORT.md                   full structural and modal FEA verification report
│   ├── figures/                    01 through 06 publication PNGs
│   ├── meshes/                     nine assembly .msh files and metadata JSON
│   ├── results/                    raw JSON, logs, GTest JSON, and binary fields
│   ├── scripts/                    mesh, study, analytical, figure, report, and verify scripts
│   └── src/main_hand_study.cpp     CrucibleFEA C++ study driver
├── audit/
│   └── verification.json           machine-readable Rev B geometry and pose audit
├── build/
│   ├── build_eval.json             measured Rev B metrics and pose evidence
│   └── gt_wing_master_clean_backup.sc   legacy unrelated backup
├── docs/
│   ├── decisions.md                V2 design rationale history
│   └── pose_comparison.md          earlier pose evidence notes (pre-Rev B; use audit for current)
├── drawings/
│   ├── dexterous_hand_revB.scdwg   native drawing document
│   ├── dexterous_hand_revB_drawings.pdf   four-sheet vector package
│   ├── dexterous_hand_revB_source.sc      drawing source model
│   ├── sheet1_assembly.png         HAND-REV-B-01 assembly and BOM
│   ├── sheet2_palm_frame.png       HAND-REV-B-02 palm frame chassis detail
│   ├── sheet3_index_finger.png     HAND-REV-B-03 index finger kinematic detail
│   └── sheet4_thumb_cmc.png        HAND-REV-B-04 thumb CMC stack detail
├── exports/
│   ├── hand_pose1_open/hand_pose1_open.step
│   ├── hand_pose2_pinch/hand_pose2_pinch.step
│   └── hand_pose3_grasp/hand_pose3_grasp.step
├── screenshots/
│   ├── hand_pose1_open/            palmar, dorsal, side, closeups
│   ├── hand_pose2_pinch/           palmar, dorsal, side, pinch closeups
│   └── hand_pose3_grasp/           palmar, dorsal, side, closeups
├── scripts/
│   ├── rebuild_all.sh              CAD command-batch generator runner
│   ├── generator scripts           parameters, finger, thumb, and actuator batch builders
│   └── analysis helpers            kinematics and pose search studies
└── variants/
    └── README.md                   pose strategy note
```

---

## Documentation

| Document | Contents |
|---|---|
| `analysis/REPORT.md` | Full multi-pose structural and modal FEA report: geometry and BOM, methods, Cases A to D, convergence, analytical checks, Rev C findings, limitations, reproducibility, and verification snapshot |
| `analysis/results/` | Raw machine-readable results for BOM, geometry, pads, study config, all static cases, all convergence solves, modal response, analytical checks, GTest, and logs |
| `analysis/figures/` | Six publication figures generated from actual Tet10 exterior surface triangles: safety factors, joint load transfer, stiffness, palm and CMC contours, lateral impact and deflection, modal spectrum and shapes |
| `analysis/meshes/` | Coarse, medium, and fine meshes for all three poses with per-pose metadata JSON |
| `analysis/scripts/` | Reproducible scripts for extraction, config, meshing, study execution, analytical checks, figures, report generation, and verification |
| `drawings/` | Released Rev B four-sheet ASME Y14.5-2018 A3 package: native `.scdwg`, vector PDF, four sheet PNGs, and drawing source model |
| `audit/verification.json` | Machine-readable Rev B body volumes, surface counts, topology summaries, pose parameters, mass, and verification notes |
| `build/build_eval.json` | Measured Rev B body count, interference, pose parameters, clearances, and export metrics |
| `docs/decisions.md` and `docs/pose_comparison.md` | Historical V2 design rationale and pose notes; use `audit/verification.json`, `drawings/`, and `analysis/REPORT.md` for current Rev B data |
| `variants/README.md` | Explains that the three poses are parameter states of one master, not separate `.sc` variants |
| `AGENTS.md` | Quick commands, conventions, project map, status, and finite element analysis workflow |
| `README.md` | Primary engineering report: visual overview, project summary, product breakdown, geometry and drawing summary, FEA results, verification gates, design implications, standards traceability, references, and appendices |

---

## Appendices

<details>
<summary>Appendix A: Pose Parameters, Clearances, and Finger Scaling</summary>

### Pose Parameter Table

| Parameter | Pose 1: hand_pose1_open | Pose 2: hand_pose2_pinch | Pose 3: hand_pose3_grasp |
|---|---|---|---|
| index_curl_deg | 5 | 72 | 60 |
| middle_curl_deg | 5 | 20 | 60 |
| ring_curl_deg | 5 | 30 | 60 |
| pinky_curl_deg | 5 | 40 | 60 |
| thumb_opp_deg | 80 | 65 | 45 |
| thumb_curl_deg | 5 | 0.4259935485 | -10 |
| Saved in master | Yes, default state | No, exported state | No, exported state |

### Finger Scaling and Four-Bar Geometry

| Finger | Scale | Width (mm) | Lp (mm) | Lm (mm) | Ld (mm) | Link1 C-C (mm) | Link2 C-C (mm) | MCP X (mm) | MCP Z (mm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Index | 0.94 | 14.00 | 41.36 | 26.32 | 22.56 | 38.26 | 24.48 | -29.25 | 92.00 |
| Middle | 1.00 | 14.00 | 44.00 | 28.00 | 24.00 | 41.01 | 26.04 | -9.75 | 96.00 |
| Ring | 0.95 | 14.00 | 41.80 | 26.60 | 22.80 | 38.71 | 24.74 | 9.75 | 93.00 |
| Pinky | 0.78 | 14.00 | 34.32 | 21.84 | 18.72 | 30.92 | 20.31 | 29.25 | 86.00 |

Link bars are 2.20 mm thick x 5.50 mm wide. Pin bores are Ø3.10 H7; dowel pins are Ø3.00 mm, flush to ±0.20 mm maximum. Locked CAD joint spans are MCP 15.50 mm, PIP 10.00 mm, and DIP 11.40 mm. Coupler-ear pins are Ø3.00 mm: link1 A 4.00 mm and E 5.95 mm; link2 B 3.10 mm and E 6.90 mm. Index link x offsets are -4.85 mm for link1 and +6.30 mm for link2; the 4-bar radial clearance is 0.25 mm minimum to 0.30 mm maximum per side from a 6.50 mm slot and 6.00 mm tongue.

### Pose Evidence

- **Pose 1 open:** thumb_proximal to palm 20.071 mm; thumb_distal to palm 22.66 mm; thumb_pad to palm 34.1 mm; housing to palm 0.0 mm; yoke to housing axial clearance 0.25 mm; proximal to distal clearance 0.25 mm.
- **Pose 2 pinch:** pad gap 3.99984 mm; pad face normal error 0.10031 deg; face center offset 0.09175 mm; zero contact true; index pad to thumb pad clearance 3.988 mm; index pad to thumb distal 3.874 mm; index distal to thumb distal 4.474 mm.
- **Pose 3 grasp:** grasp cylinder center four-pad centroid [-0.07, 60.62, 90.86] mm; inner pad normal alignment to centroid dot 0.86398 (30.26 deg); index pad to thumb distal 28.561 mm; index pad to thumb pad 30.597 mm; middle pad to thumb pad 35.193 mm; middle distal to thumb pad 36.693 mm; minimum required clearance 5.0 mm; minimum measured clearance 28.561 mm.

</details>

<details>
<summary>Appendix B: Rev B Drawing Package and Manufacturing Notes</summary>

### Drawing Sheet Files

| Sheet | Drawing ID | Title | Native and Export Files |
|---|---|---|---|
| 1 of 4 | HAND-REV-B-01 | DEXTEROUS HAND ASSY & BOM | `drawings/sheet1_assembly.png`, combined PDF `drawings/dexterous_hand_revB_drawings.pdf`, native `drawings/dexterous_hand_revB.scdwg` |
| 2 of 4 | HAND-REV-B-02 | PALM FRAME CHASSIS DETAIL | `drawings/sheet2_palm_frame.png` |
| 3 of 4 | HAND-REV-B-03 | INDEX FINGER KINEMATIC DETAIL | `drawings/sheet3_index_finger.png` |
| 4 of 4 | HAND-REV-B-04 | THUMB CMC STACK DETAIL | `drawings/sheet4_thumb_cmc.png` |

All sheets are A3, document status Released, revision B, date of issue 2026-12-18, legal owner Humanoid Hand Project, general tolerances ISO 2768-mK, and dimensions and tolerances interpreted per ASME Y14.5-2018.

### Manufacturing and Inspection Notes

- Break all sharp edges 0.25 mm maximum; deburr all pin bores and linkage slots.
- General machined finish Ra 1.6 um; pin bores and bearing or bushing seats Ra 0.8 um.
- Aluminum parts clear or hard Type II/III anodize per MIL-A-8625; mask H7 pin bores.
- Wrist mounting holes are 4x Ø6.50 mm through, equally spaced on Ø50.00 mm bolt circle at 45 deg, true position Ø0.05(M) relative to Datums A and B.
- Palm Datum A is the ISO wrist flange bottom plane at Z = 0; Datum B is the central wrist pilot bore axis Ø16.00 mm; Datum C is the flat palmar front face at Y = +14.00 mm. Flatness of Datum A is 0.02 mm; perpendicularity of Datum B axis to A is 0.03 mm.
- CMC boss and housing interface: palm pad Ø20.00 mm x 2.50 mm thick over y = 11.50 to 14.00 mm; housing Ø20.00 mm x 14.00 mm long over y = 14.00 to 28.00 mm; yoke rotor Ø18.00 mm x 3.00 mm thick; axial clearance to housing 0.25 mm; no internal pilot bore in pad or housing.
- Thumb distal inner concave tactile pocket: 14.00 mm wide x 11.50 mm long x 2.00 mm deep; floor local y = 4.25 mm; footprint x = [-6.775, +7.225] mm. Thumb pad is 13.70 x 11.20 x 3.30 mm and protrudes 1.30 mm above the pocket floor (outer local y = 7.55 mm).
- Thumb pad clearances: 2.625 mm to thumb_link1; 0.437 mm to thumb pins; zero contact in all poses.
- Thumb_link1 center-to-center pitch is 39.14 ±0.02 mm; link bores Ø3.10 H7. Thumb pins flush to ±0.20 mm maximum.
- Drawing Sheet 1 BOM reports Pose 1 total assembly mass 522.64 g; Pose 2 STEP CAD mass is 520.12 g; the 2.52 g difference is from retracted linear actuator rod trim lengths in the Pose 2 STEP export.

</details>

<details>
<summary>Appendix C: Screenshot Definitions</summary>

All pose screenshots are 1600 x 1200 PNG, captured with the same camera framing definition for every pose.

- `screenshots/<pose>/<pose>_palmar_iso.png`: palmar isometric full assembly view.
- `screenshots/<pose>/<pose>_dorsal_iso.png`: dorsal isometric full assembly view.
- `screenshots/<pose>/<pose>_side_yz.png`: YZ side view of the full assembly.
- `screenshots/hand_pose1_open/index_linkage_tactile_closeup.png`: index four-bar linkage and tactile pad closeup.
- `screenshots/hand_pose1_open/hand_pose1_thumb_cmc_closeup.png`: thumb CMC housing, yoke, and pad closeup.
- `screenshots/hand_pose2_pinch/hand_pose2_pinch_closeup.png`: pinch closeup showing the 4.00 mm opposing pad gap.
- `screenshots/<pose>/<pose>_fingertip_closeup.png`: fingertip detail view for each pose.
- `screenshots/hand_pose1_open/hand_pose1_thumb_cmc_closeup.png`, `screenshots/hand_pose2_pinch/hand_pose2_thumb_cmc_closeup.png`, and `screenshots/hand_pose3_grasp/hand_pose3_thumb_cmc_closeup.png`: thumb CMC detail views for each pose.

</details>

<details>
<summary>Appendix D: Symbols and Abbreviations</summary>

| Symbol or term | Meaning |
|---|---|
| `CAD` | Computer-aided design |
| `CFD` | Computational fluid dynamics (not performed in this project) |
| `CHT` | Conjugate heat transfer (not performed in this project) |
| `CMC` | Carpometacarpal thumb base joint |
| `DOF` | Degree of freedom |
| `FEA` | Finite element analysis |
| `FoS` | Factor of safety, material-specific Sy / sigma_vm |
| `GD&T` | Geometric dimensioning and tolerancing |
| `GTest` | GoogleTest unit test framework |
| `LDLT` | Sparse direct Cholesky-type factorization for symmetric systems |
| `MCP` | Metacarpophalangeal finger joint |
| `PIP` | Proximal interphalangeal finger joint |
| `DIP` | Distal interphalangeal finger joint |
| `IP` | Interphalangeal thumb joint |
| `Tet10` | Linear 10-node tetrahedral finite element |
| `VM` | von Mises equivalent stress |
| `CAD mass` | Mass computed from locked CAD volumes and BOM densities |
| `Penalty tie` | Multi-node constraint approximating a pin-to-bore or locked coupling interface |
| `BOM` | Bill of materials |
| `STEP` | Standard for the exchange of product model data (ISO 10303) |
| `M&S` | Models and simulations |

</details>
