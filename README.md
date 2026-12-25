# Humanoid Dexterous Hand

*Design, Kinematics, and Structural Verification of a Five-Finger Robotic Hand (Rev D)*

<p align="center">
  <img src="renders/robotic_hand_revD_stealth_red/07_four_pose_lineup.png" alt="Four-pose lineup of the Rev D humanoid dexterous hand" width="100%">
</p>
<p align="center"><em><strong>Figure 1.</strong> The Rev D humanoid dexterous hand in its four target functional poses (left to right): open hand, 4.0 mm parallel pinch, 85 deg closed fist, and radial thumbs-up.</em></p>

<p align="center">
  <video src="animation/out/dexterous_hand_revD_stealth_red_1x1_readme.mp4" width="540" controls loop muted playsinline></video>
</p>
<p align="center"><em>Motion overview and exploded-assembly sequence (<a href="animation/out/dexterous_hand_revD_stealth_red_1x1_readme.mp4">open video directly</a>).</em></p>

---

## 1. Abstract

This project presents a right-handed, five-finger dexterous robotic hand modeled as a parametric Fusion 360 assembly. The design prioritizes high structural stiffness at low mass, compact exposed actuation, and anthropomorphic grip versatility within a 487.45 g envelope. Four planar four-bar linkage fingers pair with an 8-DOF thumb assembly featuring orthogonal palmar-radial flexion and a coaxial pronation swivel. Exposed slotted lead-screw micro-actuators drive finger flexion with a 1.0 mm pitch and an internal anti-rotation key.

To evaluate real-world capability prior to prototyping, the complete 67-body assembly (96 resolved structural components) underwent a direct-CAD quadratic tetrahedral (Tet10) finite element study in CrucibleFEA. Twelve static load variants spanning ten industrial scenarios, two wrist-fixed modal poses, and a dedicated actuator-drive submodel were solved with 3-mesh convergence checks and analytical cross-checks. Under the governing Dynamic Bar Catch (600 N) scenario, the hand achieves a minimum yield factor of safety (FoS) of 3.54 in aluminum and 4.65 in steel, corresponding to a single-hand safe payload rating of 108.3 kg at FoS = 2.0. Its lowest wrist-fixed natural frequency is 364.60 Hz open and 508.79 Hz closed, well above typical power-tool (50 to 150 Hz) and force-control (100 to 200 Hz) excitation bands. All results are **solution-verified through simulation and analytical parity; they are not yet experimentally test-validated.**

| Headline Metric | Value |
|---|---|
| Total mass (BOM) | 487.45 g (Al 7075-T6: 452.64 g; 17-4PH H900: 32.22 g; Silicone: 2.59 g) |
| Part count | 67 closed bodies (96 resolved structural components in FEA) |
| Actuation | 4 exposed slotted lead-screw micro-actuators (1.0 mm pitch) |
| Governing static load | Dynamic Bar Catch, 600 N (Al FoS 3.54, Steel FoS 4.65) |
| Single-hand safe payload (FoS = 2.0) | 108.3 kg (216.6 kg two-hand bar hang) |
| Max safe torsional load (FoS = 2.0) | 19.82 N*m (Valve Wrench Twist) |
| Torsional stiffness (wrist-fixed) | 129.93 N*m/deg |
| First natural frequency | 364.60 Hz (open) / 508.79 Hz (closed fist) |
| Validation status | Solution-verified; not experimentally test-validated |

<p align="center"><em><strong>Table 1.</strong> Summary of key mass, mechanical, and structural verification metrics for Rev D.</em></p>

---

## 2. Design Objectives and Iterative Evolution

The hand was developed around four core engineering goals:

1. **Anthropomorphic workspace:** Achieve a true parallel precision pinch (4.0 mm gap), an 85 deg inward fist wrap for power grasping, and an independent thumbs-up posture.
2. **High strength-to-weight ratio:** Keep total mass below 500 g while sustaining heavy suspension, bracing, and manipulation loads with generous yield margins.
3. **Serviceable actuation:** Replace concealed internal barrels with accessible, slotted lead-screw drives that simplify inspection, anti-rotation keying, and maintenance.
4. **Manufacturing readiness:** Pair the 3D CAD assembly with complete ASME Y14.5-2018 engineering drawings and verified structural margins before machining.

Across three major revisions, the architecture matured from an enclosed window-frame concept into a streamlined, fully verified assembly:

| Master / V2 (Dec 17) | Rev C (Dec 21) | Rev C2 (Dec 23) |
|---|---|---|
| <img src="docs/iterations/1_master_v2_palmar_iso.png" alt="Master / V2 design iteration" width="100%"> | <img src="docs/iterations/2_revC_palmar_iso.png" alt="Rev C design iteration" width="100%"> | <img src="docs/iterations/3_revD_palmar_3q.png" alt="Rev D design iteration" width="100%"> |
| 45 closed bodies. Square window-frame palm, internal actuator barrels, palmar-base thumb, and three poses. | 65 closed bodies. Exposed slotted lead-screw micro-actuators, revised palm and thumb chain, fourth thumbs-up pose, and initial drawing package. | 67 closed bodies. Shortened slotted actuators, humanoid fist kinematics, rounded joints and fingertip domes, 8-DOF thumb with coaxial pronation swivel, 4.0 mm exact pinch, five-sheet ASME Y14.5 drawing package, 487.45 g BOM, and CrucibleFEA verification study. |

<p align="center"><em><strong>Figure 2.</strong> Evolution from the initial enclosed-barrel concept (left) to exposed slotted actuators (center) and the final Rev D mechanical architecture (right).</em></p>

---

## 3. Mechanical Architecture and Actuation

The structural backbone is a static dorsal-bridge palm chassis terminating in an ISO wrist flange with 4x Ø6.5 mm mounting holes on a Ø50 mm bolt circle diameter (BCD). Four planar four-bar linkage fingers articulate across the palmar face, while the thumb mounts to a palmar-radial orthogonal 2-DOF CMC stack with a coaxial Ø10 mm pronation swivel journal and anodized red pronation collar.

Each finger is driven by an exposed slotted lead-screw micro-actuator with a 1.0 mm pitch. An anti-rotation key rides directly in the palmar barrel slot to react nut torque into the housing, converting rotary screw input into clean linear pushrod travel. Figure 3 illustrates the full mechanical layout in an exploded view.

<p align="center">
  <img src="renders/robotic_hand_revD_stealth_red/08_exploded_full_dark.png" alt="Exploded full assembly of the Rev D hand" width="100%">
</p>
<p align="center"><em><strong>Figure 3.</strong> Exploded assembly showing the dorsal-bridge palm chassis, four-bar finger linkages, 8-DOF thumb CMC stack, exposed slotted lead-screw actuators, pins, and elastomer tactile pads.</em></p>

Closer views of the primary mechanical subsystems highlight the load paths and clearances that govern both kinematics and stress concentration:

| Slotted Actuator Macro | Pinch Nut Macro | Thumb 3-DOF Stack Macro |
|---|---|---|
| <img src="renders/robotic_hand_revD_stealth_red/04_macro_slotted_actuators.png" alt="Slotted actuator macro view" width="100%"> | <img src="renders/robotic_hand_revD_stealth_red/05_macro_pinch_nut.png" alt="Pinch nut macro view" width="100%"> | <img src="renders/robotic_hand_revD_stealth_red/06_macro_thumb_3dof_stack.png" alt="Thumb 3-DOF stack macro view" width="100%"> |

<p align="center"><em><strong>Figure 4.</strong> Macro details of (left) the exposed slotted actuator barrels and anti-rotation slots, (center) the lead-screw pinch nut interface, and (right) the orthogonal 2-DOF thumb CMC stack with coaxial pronation swivel.</em></p>

Individual subassemblies are isolated in Figure 5, illustrating the internal bore geometry of the palm frame, the compact four-bar index finger chain, a cutaway of the slotted lead-screw drive, and the full thumb stack.

| Palm Frame | Index 4-Bar | Slotted Actuator Cutaway | Thumb 3-DOF Stack |
|---|---|---|---|
| <img src="renders/robotic_hand_revD_stealth_red/09_parts/part_palm_frame.png" alt="Palm frame part render" width="100%"> | <img src="renders/robotic_hand_revD_stealth_red/09_parts/part_index_4bar_revD.png" alt="Index 4-bar part render" width="100%"> | <img src="renders/robotic_hand_revD_stealth_red/09_parts/part_slotted_actuator_cutaway.png" alt="Slotted actuator cutaway" width="100%"> | <img src="renders/robotic_hand_revD_stealth_red/09_parts/part_thumb_3dof_stack.png" alt="Thumb 3-DOF stack render" width="100%"> |

<p align="center"><em><strong>Figure 5.</strong> Isolated subsystem renders: dorsal-bridge palm chassis, index finger four-bar linkage, cutaway of the slotted actuator showing the lead screw and pushrod path, and the articulated thumb CMC assembly.</em></p>

### 3.1 Materials and Mass Allocation

Material selection balances low moving inertia in the palm and phalanges against high bearing and shear strength in the joints and drive train. Table 2 summarizes the assigned engineering materials and their contribution to the 487.45 g total mass.

| Material | E (GPa) | Poisson's Ratio | Density (kg/m³) | Yield Strength (MPa) | Mass (g) | Assigned Components |
|---|---:|---:|---:|---:|---:|---|
| Al 7075-T6 | 71.7 | 0.33 | 2,810 | 503 | 452.64 | Palm frame, phalanges, links, thumb CMC housing/yoke/collar/lug, actuator housings/collars/nuts/clevises |
| 17-4PH H900 | 197.0 | 0.272 | 7,800 | 1,170 | 32.22 | All hinge pins, hollow pushrods, lead screws, hex jam nuts |
| Silicone Elastomer | N/A | N/A | N/A | N/A | 2.59 | Tactile fingertip and palmar pads (lumped mass in modal analysis; excluded from static stiffness) |
| **Total** | | | | | **487.45** | **67 closed bodies** |

<p align="center"><em><strong>Table 2.</strong> Material properties, yield limits, and mass breakdown of the Rev D assembly.</em></p>

### 3.2 Engineering Drawings

A five-sheet ASME Y14.5-2018 drawing package documents the overall assembly, primary structural frame, finger linkage geometry, thumb CMC stack, and slotted actuator details.

| Sheet 1: Assembly | Sheet 2: Palm Frame | Sheet 3: Index Finger |
|---|---|---|
| <img src="drawings/sheet1_assembly_revD.png" alt="Sheet 1 Assembly Drawing" width="100%"> | <img src="drawings/sheet2_palm_frame_revD.png" alt="Sheet 2 Palm Frame Drawing" width="100%"> | <img src="drawings/sheet3_index_finger_revD.png" alt="Sheet 3 Index Finger Drawing" width="100%"> |
| **Sheet 4: Thumb CMC** | **Sheet 5: Actuator Detail** | |
| <img src="drawings/sheet4_thumb_cmc_revD.png" alt="Sheet 4 Thumb CMC Drawing" width="100%"> | <img src="drawings/sheet5_actuator_detail_revD.png" alt="Sheet 5 Actuator Detail Drawing" width="100%"> | |

<p align="center"><em><strong>Figure 6.</strong> Five-sheet ASME Y14.5-2018 drawing package covering top-level assembly, dorsal-bridge palm chassis, index four-bar linkage, thumb CMC subassembly, and slotted lead-screw micro-actuator details.</em></p>

---

## 4. Kinematics and Functional Poses

The planar four-bar finger chains and 8-DOF thumb stack allow the hand to transition smoothly between four benchmark grasping and signaling poses (shown visually in Figure 1). Mass conservation across all four evaluated configurations stays within 0.08 g (under 0.02%), confirming clean geometric continuity across articulation.

| Pose | Description | Mass (g) | Functional Role |
|---|---|---:|---|
| Pose 1 | Open hand | 487.45 | Baseline neutral stance; flat-palm bracing, snag resistance, open modal baseline |
| Pose 2 | 4.0 mm parallel pinch | 487.46 | Precision opposition between thumb and index fingertips for assembly and bracket handling |
| Pose 3 | 85 deg closed fist | 487.38 | High-force power wrap for overhead suspension, bar catch, pipe clamping, and wrench torque |
| Pose 4 | Radial thumbs-up | 487.46 | Independent thumb extension and clip-press loading with fingers fully curled |

<p align="center"><em><strong>Table 3.</strong> Target kinematic poses, evaluated masses, and primary structural test roles.</em></p>

---

## 5. Structural and Modal Verification

### 5.1 Meshing and Boundary Conditions

All 96 structural components (the 67 CAD bodies with 40 individual pins resolved from 6 pin groups) were meshed directly in Gmsh 4.15.2 (OpenCASCADE kernel) using straight-sided quadratic tetrahedral (Tet10) elements with strictly positive Jacobians. The wrist is rigidly constrained at the Z = 0 ISO mounting face and its 4x Ø6.5 mm bolt holes. Pin-bore and structural interfaces use objective T10-extrapolation penalty ties (`1e9 N/m`). Silicone elastomer pads are omitted from static stiffness (loads act directly on the aluminum palmar pocket surfaces) and retained as exact lumped masses during modal analysis.

| Pose | Refinement Level | Nodes | Tet10 Elements | DOFs | Min det6 (mm⁶) |
|---|---|---:|---:|---:|---:|
| Pose 1 (open) | Medium | 174,112 | 84,128 | 522,336 | 0.002748 |
| Pose 2 (pinch) | Medium | 174,457 | 84,368 | 523,371 | 0.002748 |
| Pose 3 (fist) | Coarse | 128,462 | 60,948 | 385,386 | 0.001486 |
| Pose 3 (fist) | Medium | 173,985 | 84,083 | 521,955 | 0.002748 |
| Pose 3 (fist) | Fine | 231,263 | 114,486 | 693,789 | 0.001834 |
| Pose 4 (thumbs-up) | Medium | 174,402 | 84,352 | 523,206 | 0.002748 |

| Submodel Refinement | Nodes | Tet10 Elements | DOFs | Min det6 (mm⁶) |
|---|---:|---:|---:|---:|
| Coarse | 32,824 | 16,775 | 98,472 | 0.02140 |
| Medium | 59,281 | 31,382 | 177,843 | 0.01369 |
| Fine | 110,703 | 62,274 | 332,109 | 0.00500 |

<p align="center"><em><strong>Table 4.</strong> Direct-Gmsh Tet10 mesh statistics for the full-hand assemblies (top) and the isolated slotted actuator drive submodel (bottom).</em></p>

### 5.2 Static Scenario Results

Twelve static load variants spanning ten named industrial scenarios were evaluated across heavy-duty suspension, precision manipulation, and factory fault/impact conditions. Every solve passed equilibrium gates with a maximum force residual of `7.724e-10` and maximum moment residual of `1.174e-08` across all 26 static and submodel solves (well below the 0.1% threshold).

| Scenario | Pose | Applied Load | Max Disp (mm) | Peak VM Elem (MPa) | Peak VM Nodal (MPa) | Min Al FoS | Min Steel FoS |
|---|---|---|---:|---:|---:|---|---|
| Overhead Bar Hang (350 N) | Pose 3 | 350 N (30/35/25/10%) | 0.2132 | 146.81 | 144.87 | 6.07 (`middle_proximal`) | 7.97 (`middle_pins_6`) |
| Dynamic Bar Catch (600 N) | Pose 3 | 600 N (30/35/25/10%) | 0.3655 | 251.67 | 248.35 | 3.54 (`middle_proximal`) | 4.65 (`middle_pins_6`) |
| Flat-Palm Wall Brace (250 N) | Pose 1 | 250 N (-Y) | 0.1325 | 21.42 | 19.85 | 30.28 (`palm_frame`) | 54.62 (`pinky_pins_2`) |
| Sideways Crate Push (150 N) | Pose 3 | 150 N (+X) | 0.1725 | 70.48 | 65.59 | 11.48 (`index_proximal`) | 16.60 (`middle_pins_6`) |
| Valve Wrench Twist (4.0 N*m) | Pose 3 | 4.0 N*m | 0.1429 | 77.91 | 75.05 | 9.91 (`pinky_proximal`) | 15.02 (`pinky_pins_7`) |
| Valve Wrench Twist (5.0 N*m) | Pose 3 | 5.0 N*m | 0.1787 | 97.39 | 93.81 | 7.93 (`pinky_proximal`) | 12.01 (`pinky_pins_7`) |
| Power-Tool Pipe Clamp (120 N) | Pose 3 | 120 N clamp | 1.0082 | 293.12 | 293.12 | 1.72 (`thumb_swivel_lug`) | 6.33 (`thumb_pins_4`) |
| Bracket Precision Pinch (40 N) | Pose 2 | 40 N/pad | 0.3489 | 135.23 | 135.23 | 4.64 (`thumb_swivel_lug`) | 8.65 (`index_pins_7`) |
| Thumb Clip-Press Overload (60 N) | Pose 4 | 60 N (-Y/-Z) | 0.3895 | 145.91 | 145.91 | 3.45 (`thumb_swivel_lug`) | 20.13 (`thumb_pins_3`) |
| Conveyor Backwards Snag (50 N) | Pose 1 | 50 N (-Y) | 0.6537 | 220.09 | 220.09 | 4.96 (`index_proximal`) | 5.32 (`index_pins_6`) |
| Closed-Fist Rack Bump (100 N) | Pose 3 | 100 N (+Y/-Z) | 0.0525 | 29.16 | 29.16 | 53.88 (`actuator_3_clevis`) | 40.12 (`actuator_4_screw`) |
| Pinky Ulnar Bin Catch (40 N) | Pose 1 | 40 N sideways | 0.3008 | 134.36 | 133.06 | 5.63 (`pinky_proximal`) | 8.71 (`pinky_pins_2`) |

<p align="center"><em><strong>Table 5.</strong> Full-assembly static FEA results across 10 named industrial scenarios (12 variants) on the medium Tet10 mesh. Under a uniform 25/25/25/25% load-sharing sensitivity check, Overhead Bar Hang (350 N) peaks at 104.80 MPa (Al FoS 8.41) and Dynamic Bar Catch (600 N) peaks at 179.66 MPa (Al FoS 4.91).</em></p>

**Key compliance and deflection metrics:**
- Valve Wrench Twist torsional stiffness: **129.93 N*m/deg**
- Bracket Precision Pinch pad closure: **0.3881 mm**
- Thumb Clip-Press thumb-tip deflection: **0.2814 mm**
- Conveyor Backwards Snag index-tip deflection: **0.5379 mm**
- Pinky Ulnar Bin Catch lateral tip deflection: **0.2891 mm**

Note that Power-Tool Pipe Clamp (120 N) produces the lowest local aluminum safety factor (FoS 1.72 at `thumb_swivel_lug`), making the thumb swivel lug a primary region to monitor during future bench testing and fatigue evaluation.

### 5.3 Three-Mesh Convergence

Grid convergence was assessed across coarse, medium, and fine Tet10 discretizations for both the governing full-hand scenario (Dynamic Bar Catch, 600 N) and the isolated slotted actuator drive submodel.

| Mesh | Nodes | Tet10 Elements | Peak VM Elem (MPa) | Peak VM Nodal (MPa) | Max Disp (mm) |
|---|---:|---:|---:|---:|---:|
| Coarse | 128,462 | 60,948 | 383.24 | 383.24 | 0.3945 |
| Medium | 173,985 | 84,083 | 251.67 | 248.35 | 0.3655 |
| Fine | 231,263 | 114,486 | 277.65 | 265.11 | 0.3594 |

<p align="center"><em><strong>Table 6.</strong> Dynamic Bar Catch (600 N, Pose 3) 3-mesh convergence. Fine vs medium shifts +10.32% element and +6.75% nodal (coarse vs medium: +52.28% element, +54.31% nodal). Global pin-contact peaks are mesh-sensitive, while governing palm structural regions converge within 5% (wrist junction root +0.40%, dorsal bridge +2.58%).</em></p>

| Load State | Mesh | Nodes | Tet10 Elements | Peak VM Elem (MPa) | Peak VM Nodal (MPa) |
|---|---|---:|---:|---:|---:|
| 600 N tension | Coarse | 32,824 | 16,775 | 191.99 | 182.91 |
| 600 N tension | Medium | 59,281 | 31,382 | 202.76 | 197.49 |
| 600 N tension | Fine | 110,703 | 62,274 | 218.90 | 218.90 |
| 250 N compression | Coarse | 32,824 | 16,775 | 80.00 | 76.21 |
| 250 N compression | Medium | 59,281 | 31,382 | 84.48 | 82.29 |
| 250 N compression | Fine | 110,703 | 62,274 | 91.21 | 91.21 |

<p align="center"><em><strong>Table 7.</strong> Slotted actuator drive submodel 3-mesh convergence. Fine vs medium shifts +7.96% element and +10.84% nodal in both tension and compression. The FoS-governing aluminum clevis stress converges within 5% (+4.62%), whereas the jam-nut contact peak remains mesh-sensitive.</em></p>

### 5.4 Modal Analysis (Wrist Fixed)

The first six natural frequencies were extracted for both the open hand (Pose 1) and closed fist (Pose 3) with exact silicone-pad lumped masses included.

| Mode | Open Hand, Pose 1 (Hz) | Closed Fist, Pose 3 (Hz) |
|---:|---:|---:|
| 1 | 364.60 | 508.79 |
| 2 | 478.37 | 530.70 |
| 3 | 504.17 | 564.90 |
| 4 | 519.45 | 572.67 |
| 5 | 546.17 | 708.97 |
| 6 | 550.64 | 817.05 |

<p align="center"><em><strong>Table 8.</strong> First six wrist-fixed natural frequencies. In the closed fist, Mode 1 (508.79 Hz) corresponds to global palm torsion and Mode 5 (708.97 Hz) to global palm bending. Both lowest modes clear the 50 to 150 Hz power-tool and 100 to 200 Hz force-control bands.</em></p>

### 5.5 Analytical Cross-Checks and Payload Capability

An independent ideal-pin 9x9 planar four-bar free-body diagram (FBD) provides conservative member-force and buckling bounds to cross-check the tied 3D FEA solution.

| Scenario | Actuator (N) | Mode | Link 1 (N) | Link 1 Mode | Link 2 (N) | Link 2 Mode |
|---|---:|---|---:|---|---:|---|
| Bracket Precision Pinch (40 N) | 168.0 | Tension | 235.4 | Compression | 102.8 | Compression |
| Overhead Bar Hang (350 N), weighted | 191.7 | Compression | 221.6 | Compression | 148.0 | Compression |
| Overhead Bar Hang (350 N), weighted | 277.6 | Compression | 271.7 | Compression | 174.8 | Compression |
| Dynamic Bar Catch (600 N), weighted | 328.7 | Compression | 379.9 | Compression | 253.8 | Compression |
| Dynamic Bar Catch (600 N), weighted | 475.9 | Compression | 465.8 | Compression | 299.7 | Compression |

<p align="center"><em><strong>Table 9.</strong> Analytical member-force parity from the ideal-pin planar four-bar FBD. The hollow pushrod achieves an Euler buckling FoS of 135.1 under 250 N compression. Extended pin shear/bearing and buckling tables are available in the full technical report.</em></p>

**Industrial capability envelope (at FoS = 2.0):**
- **Overhead Bar Hang / Dynamic Bar Catch:** **108.3 kg** single-hand safe payload (**216.6 kg** two-hand).
- **Valve Wrench Twist:** **19.82 N*m** maximum safe torsional load.
- **Automated regression checks:** 151 unit tests executed (150 passed, 1 skipped, 0 failures).

### 5.6 Verification Figures

The ten figures below summarize stress distributions, safety factors, deformed shapes, submodel mechanics, analytical parity, modal behavior, and the resulting industrial capability envelope.

<p align="center">
  <img src="analysis/figures/01_regional_stress_heatmap.png" alt="Regional stress heatmap as percent of material yield" width="100%">
</p>
<p align="center"><em><strong>Figure 7.</strong> Regional von Mises stress expressed as a percentage of material yield across the ten named industrial scenarios, pinpointing peak utilization zones by structural region.</em></p>

<p align="center">
  <img src="analysis/figures/02_component_safety_factors.png" alt="Material-specific minimum yield safety factors" width="100%">
</p>
<p align="center"><em><strong>Figure 8.</strong> Material-specific minimum yield safety factors across all scenarios relative to the FoS = 2.0 design threshold.</em></p>

<p align="center">
  <img src="analysis/figures/03_bar_hang_and_wrist_contours.png" alt="Heavy-duty suspension and bracing contours" width="100%">
</p>
<p align="center"><em><strong>Figure 9.</strong> Full-assembly stress contours for heavy-duty suspension and wrist-bracing scenarios: Overhead Bar Hang, Dynamic Bar Catch, Flat-Palm Wall Brace, and Sideways Crate Push.</em></p>

<p align="center">
  <img src="analysis/figures/04_manipulation_and_thumb_contours.png" alt="Manipulation and thumb contours" width="100%">
</p>
<p align="center"><em><strong>Figure 10.</strong> Stress contours for precision and high-torque manipulation cases: Valve Wrench Twist, Power-Tool Pipe Clamp, Bracket Precision Pinch, and Thumb Clip-Press Overload.</em></p>

<p align="center">
  <img src="analysis/figures/05_fault_snag_pinky_bump_contours.png" alt="Fault, snag, and impact contours" width="100%">
</p>
<p align="center"><em><strong>Figure 11.</strong> Stress contours for factory fault, snag, and impact abuse cases: Conveyor Backwards Snag, Closed-Fist Rack Bump, and Pinky Ulnar Bin Catch.</em></p>

<p align="center">
  <img src="analysis/figures/06_slotted_actuator_drive_stress.png" alt="Slotted actuator drive submodel contours" width="100%">
</p>
<p align="center"><em><strong>Figure 12.</strong> Detailed stress contours inside the isolated slotted actuator drive submodel under axial tension, showing torque reaction at the anti-rotation key slot and load transfer through the pushrod and clevis.</em></p>

<p align="center">
  <img src="analysis/figures/07_joint_load_transfer_and_buckling.png" alt="Joint load transfer and buckling parity" width="100%">
</p>
<p align="center"><em><strong>Figure 13.</strong> Analytical cross-check comparing ideal-pin FBD forces against tied-FEA load transfer, pin double-shear and bore-bearing parity, and hollow pushrod Euler buckling margin.</em></p>

<p align="center">
  <img src="analysis/figures/08_deflected_shapes_and_compliance.png" alt="Deflected shapes and compliance curves" width="100%">
</p>
<p align="center"><em><strong>Figure 14.</strong> Deformed shape overlays and directional compliance curves quantifying tip deflections, pinch closure, and torsional wrist stiffness.</em></p>

<p align="center">
  <img src="analysis/figures/09_open_vs_closed_modal_shapes.png" alt="Open vs closed modal shapes" width="100%">
</p>
<p align="center"><em><strong>Figure 15.</strong> Comparison of wrist-fixed natural frequencies and deformed mode shapes between the open hand (Pose 1) and closed fist (Pose 3).</em></p>

<p align="center">
  <img src="analysis/figures/10_industrial_capability_envelope.png" alt="Industrial capability envelope" width="100%">
</p>
<p align="center"><em><strong>Figure 16.</strong> Resulting industrial safe payload envelope and uniform per-finger actuator demand basis at FoS = 2.0.</em></p>

### 5.7 Solver Assumptions

- **Interface idealization:** Pin-bore and structural joints use objective penalty ties in the full-hand FEA model; the independent ideal-pin 9x9 FBD bounds member forces and buckling conservatively.
- **Elastomer tactile pads:** Silicone pads are excluded from static stiffness (loads apply directly to the aluminum distal palmar pocket surfaces) and retained as exact lumped masses in modal solves.
- **Lead-screw submodel:** Thread load transfer is represented through smooth pitch-diameter axial/radial directional ties, reacting nut torque $T = F \cdot p / (2\pi\eta)$ (pitch $p = 1.0\text{ mm}$, efficiency $\eta = 0.35$) through the anti-rotation key against the palmar barrel slot wall.
- **Mass parity delta:** The exported STEP palm frame exhibits a 167.99 mm³ export-only volume difference relative to the master CAD body; the FEA density model corrects this delta to maintain exact BOM mass parity.

---

## 6. Limitations, Validation Status, and Future Work

All engineering claims in this study are **solution-verified** (numerically converged, equilibrium-checked, and cross-checked against closed-form analytical models), **not experimentally test-validated**. Physical prototyping and bench testing remain necessary before deploying the hand in safety-critical applications.

Key limitations and recommended next steps include:

1. **Physical contact and friction:** Replacing tied pin-bore interfaces with nonlinear contact and measured friction coefficients would tighten stress predictions near local pin and jam-nut contact peaks (where fine-vs-medium convergence currently stays mesh-sensitive).
2. **Thumb swivel lug fatigue:** Under Power-Tool Pipe Clamp (120 N), the `thumb_swivel_lug` exhibits the lowest aluminum safety margin (FoS 1.72); cyclic fatigue testing and local fillet optimization are recommended.
3. **Experimental characterization:** Fabricate a Rev D prototype to validate grip force, actuator backdrivability and efficiency ($\eta$), first natural frequency via impact hammer modal testing, and tactile pad compliance under sustained loading.
4. **Actuator and sensor integration:** Integrate motor controllers, current/torque sensing, and embedded fingertip tactile feedback to close the loop on precision pinch and slip recovery.

---

## Appendix: Artifacts and Reproducibility

| Deliverable | Location |
|---|---|
| Full FEA technical report | [`analysis/REPORT.md`](analysis/REPORT.md) |
| FEA result datasets (JSON) | [`analysis/results/`](analysis/results/) |
| Pose STEP exports (Poses 1 to 4) | [`exports/revD/`](exports/revD/) |
| ASME Y14.5-2018 drawing package | [`drawings/`](drawings/) |
| Kinematics & mass verification audits | [`audit/`](audit/) |
| Studio render suite | [`renders/robotic_hand_revD_stealth_red/`](renders/robotic_hand_revD_stealth_red/) |
| Animation reel | [`animation/out/`](animation/out/) |

<details>
<summary><strong>Reproduce the FEA study and figures</strong></summary>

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

</details>
