# Structural and Modal FEA Verification Study: 5-Finger Dexterous Robotic Hand

CrucibleFEA multi-pose verification study, Rev B locked input. All dimensions in mm, forces in N, stresses in MPa unless noted. Locked CAD geometry and drawings were read only.

## 1. Executive Summary

This study builds a full 45-component-group (79 STEP solids including 40 physical pins and 5 tactile pads) Tet10 assembly model of the locked humanoid hand from the three locked STEP exports. The 74 structural components are meshed as linear 10-node tetrahedra; the 5 silicone pads are excluded from structural stiffness and their exact CAD masses are retained as point masses for modal analysis. Pin-to-bore joints use T10-extrapolation multi-node penalty ties, which are objective under rigid rotation and produce equilibrium residuals below 1e-7 relative force and moment. Locked actuator barrel-rod pairs and the locked CMC housing-palm and yoke-housing interfaces use projected structural ties.

Key results from the medium mesh (42,449 to 66,545 Tet10 elements depending on pose):

- Case A, Pose 2 precision pinch: at 40 N per pad the index pad normal deflection is 0.1174 mm (compliance 2.936 um/N); thumb pad normal deflection is 0.3055 mm. Palm elastic twist about Z at the upper band is 0.00115 deg.
- Case A 40 N: global peak element von Mises is 207.80 MPa, nodal-averaged peak 203.24 MPa; minimum medium-mesh material-specific yield FoS is 2.84 in index_proximal (Al 7075-T6) and 5.63 in thumb_pins_1 (17-4PH H900). The index_proximal medium-mesh value is a conservative penalty-tie artifact (fine-mesh FoS 6.36); thumb_cmc_yoke at FoS 3.97 governs the aluminum load path.
- Case B, Pose 3 power grasp (100 N finger load plus 50 N thumb reaction): peak element von Mises is 317.92 MPa; component minimum yield FoS is 3.30 in thumb_cmc_yoke (Al) and 3.68 in thumb_pins_1 (steel). Per-finger distal palmar deflections are 0.0303, 0.0465, 0.0551, and 0.0219 mm (index, middle, ring, pinky); thumb pad mean deflection is 0.3908 mm.
- Case C, Pose 1 lateral impact: at 50 N the extended index fingertip lateral deflection is 0.7746 mm (lateral compliance 15.49 um/N); index_proximal peak VM is 121.54 MPa (FoS 4.14), and the highest pin peak is 308.33 MPa in index_pins_2 (17-4PH, FoS 3.79).
- Case D, Pose 1 modal: first six natural frequencies are 343.80 Hz, 403.55 Hz, 407.97 Hz, 427.13 Hz, 432.67 Hz, 462.04 Hz. The lowest extended-finger bending mode is Mode 1 at 343.80 Hz, about 1.72x above the 200 Hz upper edge of the 100 to 200 Hz robotics force-control band. Palm participation in Modes 1 to 6 is small; the first palm-dominated mode lies above the solved 6-mode range (462.04 Hz).
- Mandatory gates: every static solve has relative force and moment equilibrium residual below 1.0e-07 (limit 0.1%). The coarse/medium/fine convergence study is reported with exact percent shifts in Section 5. Full CrucibleFEA unit test suite result is recorded in Section 5.4.

## 2. Geometry, Materials, Interfaces and Boundary Conditions

### 2.1 Locked geometry and component volumes

Source geometry is the three locked STEP exports in the humanoid-hand repo: `exports/hand_pose1_open/hand_pose1_open.step`, `exports/hand_pose2_pinch/hand_pose2_pinch.step`, and `exports/hand_pose3_grasp/hand_pose3_grasp.step`. The locked master `dexterous_hand_master.sc` BOM maps 45 component names to four material assignments and 79 named STEP solids (40 pins and 5 pads are repeated name groups). Component volumes below are exact locked CAD kernel volumes; the palm frame uses the locked kernel values in `audit/verification.json` for each pose, because direct OCC mass integration on the exported palm BRep under-reports a local self-intersecting sliver.

| Component group | BOM material | Material used | Solids | Volume pose 1 (mm3) | Volume pose 2 (mm3) | Volume pose 3 (mm3) | Mass pose 2 (g) |
|---|---|---|---:|---:|---:|---:|---:|
| actuator_1_barrel | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 4808.84 | 4808.88 | 4808.87 | 13.513 |
| actuator_1_rod | 17-4PH Steel | 17-4PH H900 | 1 | 433.13 | 280.86 | 303.64 | 2.191 |
| actuator_2_barrel | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 4808.84 | 4808.85 | 4808.87 | 13.513 |
| actuator_2_rod | 17-4PH Steel | 17-4PH H900 | 1 | 445.29 | 408.80 | 319.02 | 3.189 |
| actuator_3_barrel | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 4808.85 | 4808.86 | 4808.88 | 13.513 |
| actuator_3_rod | 17-4PH Steel | 17-4PH H900 | 1 | 417.54 | 357.59 | 288.01 | 2.789 |
| actuator_4_barrel | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 4808.87 | 4808.89 | 4787.81 | 13.513 |
| actuator_4_rod | 17-4PH Steel | 17-4PH H900 | 1 | 318.31 | 233.76 | 191.95 | 1.823 |
| actuator_pins | 17-4PH Steel | 17-4PH H900 | 4 | 268.61 | 268.61 | 268.61 | 2.095 |
| index_distal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2466.17 | 2488.70 | 2493.82 | 6.993 |
| index_link1 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 481.95 | 481.95 | 481.95 | 1.354 |
| index_link2 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 315.21 | 315.21 | 315.21 | 0.886 |
| index_middle | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2307.83 | 2314.42 | 2317.30 | 6.504 |
| index_pad | Silicone Elastomer | Silicone Elastomer | 1 | 670.68 | 670.68 | 670.68 | 0.771 |
| index_pins | 17-4PH Steel | 17-4PH H900 | 8 | 451.33 | 451.33 | 451.33 | 3.520 |
| index_proximal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 3382.10 | 3506.94 | 3510.00 | 9.855 |
| middle_distal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2661.31 | 2675.31 | 2687.03 | 7.518 |
| middle_link1 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 515.25 | 515.25 | 515.25 | 1.448 |
| middle_link2 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 334.11 | 334.11 | 334.11 | 0.939 |
| middle_middle | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2430.71 | 2432.59 | 2443.83 | 6.836 |
| middle_pad | Silicone Elastomer | Silicone Elastomer | 1 | 670.68 | 670.68 | 670.68 | 0.771 |
| middle_pins | 17-4PH Steel | 17-4PH H900 | 8 | 451.33 | 451.33 | 451.33 | 3.520 |
| middle_proximal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 3551.92 | 3598.82 | 3680.97 | 10.113 |
| palm_frame | Al 7075-T6 Satin | Al 7075-T6 | 1 | 1.05e+05 | 1.04e+05 | 1.04e+05 | 292.875 |
| pinky_distal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 1946.09 | 1977.72 | 1989.81 | 5.557 |
| pinky_link1 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 393.19 | 393.19 | 393.19 | 1.105 |
| pinky_link2 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 264.80 | 264.80 | 264.80 | 0.744 |
| pinky_middle | Al 7075-T6 Satin | Al 7075-T6 | 1 | 1964.09 | 1969.10 | 1970.81 | 5.533 |
| pinky_pad | Silicone Elastomer | Silicone Elastomer | 1 | 670.68 | 668.40 | 658.26 | 0.769 |
| pinky_pins | 17-4PH Steel | 17-4PH H900 | 8 | 451.33 | 451.33 | 451.33 | 3.520 |
| pinky_proximal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2870.14 | 2968.63 | 2992.77 | 8.342 |
| ring_distal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2498.65 | 2522.30 | 2526.05 | 7.088 |
| ring_link1 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 487.51 | 487.51 | 487.51 | 1.370 |
| ring_link2 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 318.36 | 318.36 | 318.36 | 0.895 |
| ring_middle | Al 7075-T6 Satin | Al 7075-T6 | 1 | 2328.45 | 2334.24 | 2338.38 | 6.559 |
| ring_pad | Silicone Elastomer | Silicone Elastomer | 1 | 670.68 | 670.68 | 670.68 | 0.771 |
| ring_pins | 17-4PH Steel | 17-4PH H900 | 8 | 438.25 | 438.25 | 438.25 | 3.418 |
| ring_proximal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 3413.35 | 3489.88 | 3541.46 | 9.807 |
| thumb_cmc_housing | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 4367.86 | 4367.86 | 4367.86 | 12.274 |
| thumb_cmc_yoke | Al 7075-T6 Satin | Al 7075-T6 | 1 | 1241.37 | 1241.37 | 1241.37 | 3.488 |
| thumb_distal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 3848.71 | 3848.71 | 3848.71 | 10.815 |
| thumb_link1 | Anodized 7075 Dark Gray | Al 7075-T6 | 1 | 492.69 | 492.00 | 490.66 | 1.383 |
| thumb_pad | Silicone Elastomer | Silicone Elastomer | 1 | 506.35 | 506.35 | 506.35 | 0.582 |
| thumb_pins | 17-4PH Steel | 17-4PH H900 | 4 | 274.26 | 274.26 | 274.26 | 2.139 |
| thumb_proximal | Al 7075-T6 Satin | Al 7075-T6 | 1 | 4954.49 | 4954.49 | 4954.49 | 13.922 |
| **Total** | | | **79** | **1.81e+05** | **1.81e+05** | **1.80e+05** | **520.122** |

Material totals (pose 2 basis): Al 7075-T6: volume 1.7e+05 mm3, mass 488.25 g, 30 solids; 17-4PH H900: volume 3616.1 mm3, mass 28.21 g, 44 solids; Silicone Elastomer: volume 3186.8 mm3, mass 3.66 g, 5 solids. Total CAD mass = 520.12 g; structural mass excluding pads = 516.46 g; silicone pad mass = 3.66 g. Mass correction scales per component in modal analysis range from 0.9925 to 1.0840, so the modal mass matrix sums to the exact locked CAD component masses verbatim. Pose 2 total CAD mass (520.12 g) is 2.52 g below the Pose 1 drawing BOM mass (522.64 g) because retracted linear actuator rod trim lengths in the Pose 2 STEP export reduce the four actuator rod volumes.

| Material | E (GPa) | nu | rho (kg/m3) | Sy (MPa) | Assignment |
|---|---:|---:|---:|---:|---|
| Al 7075-T6 | 71.7 | 0.33 | 2810 | 503 | palm_frame, thumb_cmc_yoke, phalanges; Anodized 7075 Dark Gray link bars, actuator barrels, thumb_cmc_housing use the same 7075-T6 substrate |
| 17-4PH H900 | 200.0 | 0.29 | 7800 | 1170 | all dowel pins and actuator rods |
| Silicone Elastomer | rigid load map | 0.45 | 1150 | n/a | tactile pads excluded from structural stiffness; exact pad mass retained as point mass in modal |

### 2.2 Interfaces, pads, actuators and joints

- **Wrist constraint:** every static and modal load case fixes all translational DOFs of the palm frame bottom face at `Z = 0` and the four ISO wrist flange bolt hole walls (four holes at radius 25 mm on the 45 deg diagonals, diameter 6.5 mm, flange thickness 10 mm). The medium pose 2 model fixes 1262 palm nodes (3786 DOFs); the medium pose 1 model fixes 1264 palm nodes (3792 DOFs).
- **Tactile pads:** silicone compliance is excluded. Loads are mapped uniformly through the exact locked pad outer/inner footprint and normal from `analysis/results/pad_info.json` directly onto the aluminum distal pocket floor faces. Index pocket floor area = 154.0 mm2, thumb pocket floor area = 163.7 mm2; pose 2 pad normals are anti-parallel (dot = 0.999998, opposing) with a 4.0 mm locked outer-face gap.
- **Actuators and CMC drive:** actuator_1 through actuator_4 barrel and rod bodies, thumb_cmc_housing, and thumb_cmc_yoke are meshed as structural solids with locked BOM densities. The locked linear actuator is represented by tying the rod base nodes to the barrel front-elements over the physical engagement; the locked rotary CMC drive and mount are represented by projected ties between thumb_cmc_yoke and thumb_cmc_housing and between thumb_cmc_housing and palm_frame. No unlisted lumped motor mass is added.
- **Pinned joints and ties:** every physical pin solid is coupled to its surrounding body bores through a multi-node T10-extrapolation tie. The 10 master shape-function weights are evaluated at the slave pin node position, satisfying sum w = 1 and sum w x = x_slave exactly, so the constraint is objective under rigid translation and rotation and leaves zero net internal force and moment. Master candidate faces are filtered to true cylindrical bore walls (normal radial to the pin axis, radial shell around the pin axis) to avoid tying flat non-contacting clearance faces; isolated single/few-node clearance patches are pruned. All 74 structural components form one connected tie graph from the wrist-fixed palm frame. Pin tie stiffness is 1e9 N/m per scalar constraint and locked coupling tie stiffness is 1e9 N/m; the lowered stiffness compared with 1e10 preserves constraint accuracy (linear residual below 1e-8) while keeping the sparse direct LDLT matrix well conditioned.

### 2.3 Mesh construction

All components are meshed with Gmsh 4.15.2 OCC (per-volume target sizes, `MeshSizeExtendFromBoundary=1` so curved pin and link surfaces honor target sizes) except the palm frame: its exported STEP contains a small self-intersecting boolean sliver near the pinky MCP region that causes direct 3D meshing to fail. The palm is meshed from its exact CAD surface triangulation, repaired with pymeshfix local self-intersection cleanup, and tetrahedralized with TetGen; exact locked audit palm volumes are used for mass. One pin volume (`middle_pins_2`) has a periodic cylindrical surface that trips the combined mesher at intermediate sizes and is meshed isolated at every level for deterministic consistency. All meshes use straight-sided linear-geometry T10 elements (mid-side nodes at exact edge midpoints) to guarantee positive Jacobians; the mesh writer converts coordinates to SI meters and provides volume physical groups consumed by CrucibleFEA.

| Pose | Level | Size factor | Palm surface (mm) | Nodes | Tet10 | DOFs |
|---|---|---:|---:|---:|---:|---:|
| pose1_open | coarse | 1.75 | 6.50 | 93476 | 44033 | 280428 |
| pose1_open | medium | 1.20 | 5.00 | 138050 | 66545 | 414150 |
| pose1_open | fine | 0.92 | 3.00 | 232754 | 117913 | 698262 |
| pose2_pinch | coarse | 1.75 | 6.50 | 90159 | 42449 | 270477 |
| pose2_pinch | medium | 1.20 | 5.00 | 135616 | 65433 | 406848 |
| pose2_pinch | fine | 0.92 | 3.00 | 230295 | 116731 | 690885 |
| pose3_grasp | coarse | 1.75 | 6.50 | 92173 | 43490 | 276519 |
| pose3_grasp | medium | 1.20 | 5.00 | 135182 | 65222 | 405546 |
| pose3_grasp | fine | 0.92 | 3.00 | 228646 | 115992 | 685938 |

## 3. Multi-Pose Static Results

### 3.1 Case A: Pose 2 precision pinch (20 N nominal, 40 N peak)

Load: 20 N and 40 N normal per pad opposing along parallel pad normals, plus 0.3x tangential shear (6 N and 12 N per pad) along the pull-out direction. On the index pad the inward normal is `[0, -0.99998, 0.00584]` and the pull-out tangent is `[0, 0.00584, 0.99998]` in CAD coordinates. The two opposing normal forces cancel globally; the net applied nodal force is pure pull-out shear (12.025 N at 20 N, 24.050 N at 40 N).

| Result | 20 N nominal | 40 N peak |
|---|---:|---:|
| Index pad normal deflection (mm) | 0.0587 | 0.1174 |
| Thumb pad normal deflection (mm) | 0.1528 | 0.3055 |
| Index pad total mean deflection (mm) | 0.0864 | 0.1728 |
| Thumb pad total mean deflection (mm) | 0.1548 | 0.3096 |
| Index pad normal pinch compliance (um/N) | 2.936 | 2.936 |
| Thumb pad normal pinch compliance (um/N) | 7.638 | 7.638 |
| Global maximum displacement (mm) | 0.1976 | 0.3953 |
| Palm upper-band elastic twist about Z (deg) | 5.72839e-04 | 0.00115 |
| Palm wrist-flange junction peak VM, z <= 20 mm (MPa) | 2.91 | 5.83 |
| Palm radial CMC boss root peak VM (MPa) | 2.91 | 5.83 |
| Palm perimeter rail peak VM (MPa) | 12.48 | 24.96 |
| thumb_cmc_yoke peak VM (MPa) / FoS | 63.29 / 7.95 | 126.57 / 3.97 |
| index_proximal peak VM (MPa) / FoS | 88.41 / 5.69 | 176.83 / 2.84 |
| index_link1 peak VM (MPa) / FoS | 15.24 / 33.00 | 30.49 / 16.50 |
| index_link2 peak VM (MPa) / FoS | 21.46 / 23.44 | 42.91 / 11.72 |
| Global peak element / nodal-averaged VM (MPa) | 103.90 / 101.62 | 207.80 / 203.24 |
| Minimum Al / steel yield FoS | 5.69 / 11.26 | 2.84 / 5.63 |

Index chain FEA pin reactions at 40 N: DIP index_pins_2 = 88.10 N, PIP index_pins_7 = 42.91 N, MCP index_pins_5 = 80.81 N, actuator pushrod/anchor index_pins_1 = 109.41 N. The maximum dowel pin peak VM across the full hand is 207.80 MPa in thumb_pins_1 (17-4PH H900, FoS 5.63); the maximum index pin peak is 120.22 MPa in index_pins_6 (FoS 9.73). The medium-mesh index_proximal peak (FoS 2.84) is a conservative penalty-tie artifact; Section 5.2 shows it falls to 79.05 MPa (FoS 6.36) on the fine mesh, leaving thumb_cmc_yoke (FoS 3.97) as the governing aluminum component.

### 3.2 Case B: Pose 3 power grasp (100 N fingers plus 50 N thumb reaction)

25 N per finger is distributed over the selected palmar faces of distal and middle phalanges; total finger load is 100 N (25 N each), plus 50 N normal reaction on thumb_pad. Global maximum displacement is 0.4955 mm at CAD coordinates [-6.13, 27.26, 71.98]. Global peak element VM is 317.92 MPa (nodal-averaged 316.78 MPa).

| Finger / pad | Mean deflection (mm) |
|---|---:|
| index_distal_palmar | 0.0303 |
| middle_distal_palmar | 0.0465 |
| ring_distal_palmar | 0.0551 |
| pinky_distal_palmar | 0.0219 |
| thumb_pad | 0.3908 |

- Closed palm perimeter rail peak VM = 11.49 MPa; wrist-flange junction peak VM = 5.45 MPa (z <= 20 mm) and 5.45 MPa in the 10 to 25 mm band.
- Actuator anchor clevis peak VM in palm_frame = 4.31 MPa; thumb_cmc_yoke peak VM = 152.51 MPa (FoS 3.30); thumb_proximal = 130.51 MPa (FoS 3.85); thumb_link1 = 77.40 MPa (FoS 6.50).
- Component minimum yield FoS across the full hand: aluminum 3.30 in thumb_cmc_yoke, steel 3.68 in thumb_pins_1; overall governing component is thumb_cmc_yoke at FoS 3.30.

### 3.3 Case C: Pose 1 accidental lateral impact (30 N nominal, 50 N overload)

Lateral load is applied along +X directly on the index fingertip cap faces (within 2.5 mm of the tip along the middle-to-distal axis). Negative X is the exact linear sign reversal and has identical magnitudes.

| Result | 30 N nominal | 50 N overload |
|---|---:|---:|
| Lateral fingertip deflection (mm) | 0.4648 | 0.7746 |
| Lateral compliance (um/N) | 15.49 | 15.49 |
| Global maximum displacement (mm) | 0.4751 | 0.7918 |
| MCP/PIP clevis index_proximal peak VM (MPa) / FoS | 72.93 / 6.90 | 121.54 / 4.14 |
| index_middle peak VM (MPa) / FoS | 51.64 / 9.74 | 86.06 / 5.84 |
| Highest index pin peak VM (MPa) / FoS | 185.00 / 6.32 | 308.33 / 3.79 |
| palm_frame peak VM (MPa) / FoS | 45.60 / 11.03 | 76.01 / 6.62 |
| Global peak element VM (MPa) | 185.00 | 308.33 |
| Minimum Al / steel yield FoS | 6.90 / 6.32 | 4.14 / 3.79 |

### 3.4 Material-specific safety factor comparison and figures

| Component group | Pinch 40 N FoS | Grasp 100 N FoS | Lateral 50 N FoS |
|---|---:|---:|---:|
| palm_frame | 20.15 | 43.76 | 6.62 |
| thumb_cmc_yoke | 3.97 | 3.30 | 12687.77 |
| index_proximal | 2.84 | 15.02 | 4.14 |
| linkage_bars | 10.76 | 6.50 | 4.48 |
| dowel_pins | 5.63 | 3.68 | 3.79 |

Figure paths: `analysis/figures/01_component_safety_factors.png`, `02_joint_load_transfer.png`, `03_stiffness_compliance_curves.png`, `04_palm_cmc_stress_contours.png`, `05_lateral_impact_and_deflection.png`, `06_modal_spectrum_and_shapes.png`. All contour figures are rendered from actual Tet10 exterior surface triangles with nodal-averaged fields; plot subtitles state the integration-point and nodal-averaged component peaks where they differ.

## 4. Structural Modal Results (Case D, Pose 1 open, wrist flange fixed)

Modal mesh: pose 1 medium, 138050 nodes, 66545 Tet10, 414150 DOFs, 1264 wrist nodes fixed in all DOFs. Full assembly mass includes all structural components plus exact pad point masses (density correction scales 0.9925 to 1.0840). Eigenproblem relative residual = 1.31391e-04. Undamped free vibration. Mode shape metrics and Figure 06 are normalized by each mode's own global maximum displacement magnitude so colorbars span 0.0 to 1.0.

| Mode | Frequency (Hz) | Dominant exterior motion | Dominant component max normalized displacement (mode max = 1.00) | Palm frame max / RMS (normalized) |
|---:|---:|---|---|---|
| 1 | 343.80 | Coupled extended-finger bending (ring and middle lead, index follows) | ring_distal 1.00, middle_distal 0.82 | 0.058 / 0.029 |
| 2 | 403.55 | Middle and ring finger bending | middle_distal 1.00, ring_distal 0.67 | 0.015 / 0.007 |
| 3 | 407.97 | Ring finger led bending with middle coupling | ring_distal 1.00, middle_distal 0.55 | 0.030 / 0.020 |
| 4 | 427.13 | Middle and ring finger bending (higher order) | middle_distal 1.00, ring_distal 0.88 | 0.017 / 0.009 |
| 5 | 432.67 | Index finger bending | index_distal 1.00, index_middle 0.71 | 0.023 / 0.009 |
| 6 | 462.04 | Index finger bending (second shape) | index_distal 1.00, index_middle 0.71 | 0.033 / 0.020 |

- Lowest extended-finger bending mode: Mode 1 at 343.80 Hz, which is 1.72x above the 200 Hz upper edge of the 100 to 200 Hz robotics force-control bandwidth.
- Palm mode: palm_frame participation is small in all six extracted modes (maximum normalized component metric 0.058 in Mode 1); the first palm-dominated mode is above 462.04 Hz (not among the first six). Figure 06 marks the shaded 100 to 200 Hz force-control band; no mode falls inside it.

## 5. Analytical Cross-Checks and Verification Gates

### 5.1 Global reaction equilibrium gate

For every static solve, reactions are recovered as nodal internal minus applied force at constrained wrist nodes, including element and tie contributions. Acceptance gate: relative force and moment residual < 0.1% (0.001). All values below are raw relative residual ratios; percent residual is 100x the listed ratio.

| Result file | Case | Force residual | Moment residual | Force residual (%) | Moment residual (%) | Gate |
|---|---|---:|---:|---:|---:|---|
| caseA_pinch20_medium.json | pinch pose2_pinch | 1.965e-10 | 2.549e-10 | 1.965e-08 | 2.549e-08 | PASS |
| caseA_pinch40_medium.json | pinch pose2_pinch | 1.965e-10 | 2.549e-10 | 1.965e-08 | 2.549e-08 | PASS |
| conv_caseA_coarse_40N.json | pinch pose2_pinch | 8.207e-10 | 5.327e-10 | 8.207e-08 | 5.327e-08 | PASS |
| conv_caseA_fine_40N.json | pinch pose2_pinch | 3.376e-10 | 6.234e-10 | 3.376e-08 | 6.234e-08 | PASS |
| caseB_grasp_medium.json | grasp pose3_grasp | 2.800e-10 | 3.421e-10 | 2.800e-08 | 3.421e-08 | PASS |
| caseC_lateral30_medium.json | lateral pose1_open | 3.404e-10 | 2.886e-10 | 3.404e-08 | 2.886e-08 | PASS |
| caseC_lateral50_medium.json | lateral pose1_open | 3.404e-10 | 2.887e-10 | 3.404e-08 | 2.887e-08 | PASS |
| conv_caseC_coarse_50N.json | lateral pose1_open | 6.754e-11 | 5.889e-11 | 6.754e-09 | 5.889e-09 | PASS |
| conv_caseC_fine_50N.json | lateral pose1_open | 5.463e-10 | 3.758e-10 | 5.463e-08 | 3.758e-08 | PASS |

Note: `conv_caseA_medium_40N.json` and `conv_caseC_medium_50N.json` are copies of the 40 N pinch and 50 N lateral medium solves within the same run and have the same residuals as `caseA_pinch40_medium.json` (1.965e-08% and 2.549e-08%) and `caseC_lateral50_medium.json` (3.404e-08% and 2.887e-08%).

### 5.2 Coarse/medium/fine Tet10 convergence study

Percent shifts use `(fine - medium) / medium` for the Fine vs Medium column and `(coarse - medium) / medium` for the Coarse vs Medium column, explicitly labeled on every value. Fingertip deflection is the index pad normal deflection for Case A and the index fingertip lateral deflection for Case C. Palm peak VM is `component_stress.palm_frame.peak_elem_vm_MPa`; MCP clevis peak VM is `component_stress.index_proximal.peak_elem_vm_MPa` (the index proximal MCP/PIP clevis body).

| Case | Mesh | Nodes | Tet10 | Fingertip deflection (mm) | palm_frame peak VM (MPa) | MCP clevis peak VM (MPa) |
|---|---|---:|---:|---:|---:|---:|
| Case A 40 N pinch | coarse | 90159 | 42449 | 0.14712 | 23.56 | 398.69 |
| Case A 40 N pinch | medium | 135616 | 65433 | 0.11745 | 24.96 | 176.83 |
| Case A 40 N pinch | fine | 230295 | 116731 | 0.10648 | 18.90 | 79.05 |
| Case A 40 N pinch | Fingertip deflection shift, Fine vs Medium `(fine - medium)/medium` |  |  | -9.34% |  |  |
| Case A 40 N pinch | Fingertip deflection shift, Coarse vs Medium `(coarse - medium)/medium` |  |  | 25.27% |  |  |
| Case A 40 N pinch | palm_frame peak VM shift, Fine vs Medium `(fine - medium)/medium` |  |  |  | -24.29% |  |
| Case A 40 N pinch | palm_frame peak VM shift, Coarse vs Medium `(coarse - medium)/medium` |  |  |  | -5.62% |  |
| Case A 40 N pinch | MCP clevis peak VM shift, Fine vs Medium `(fine - medium)/medium` |  |  |  |  | -55.29% |
| Case A 40 N pinch | MCP clevis peak VM shift, Coarse vs Medium `(coarse - medium)/medium` |  |  |  |  | 125.47% |
| Case C 50 N lateral | coarse | 93476 | 44033 | 0.87803 | 71.38 | 240.47 |
| Case C 50 N lateral | medium | 138050 | 66545 | 0.77461 | 76.01 | 121.54 |
| Case C 50 N lateral | fine | 232754 | 117913 | 0.69939 | 77.34 | 108.80 |
| Case C 50 N lateral | Fingertip deflection shift, Fine vs Medium `(fine - medium)/medium` |  |  | -9.71% |  |  |
| Case C 50 N lateral | Fingertip deflection shift, Coarse vs Medium `(coarse - medium)/medium` |  |  | 13.35% |  |  |
| Case C 50 N lateral | palm_frame peak VM shift, Fine vs Medium `(fine - medium)/medium` |  |  |  | 1.75% |  |
| Case C 50 N lateral | palm_frame peak VM shift, Coarse vs Medium `(coarse - medium)/medium` |  |  |  | -6.09% |  |
| Case C 50 N lateral | MCP clevis peak VM shift, Fine vs Medium `(fine - medium)/medium` |  |  |  |  | -10.48% |
| Case C 50 N lateral | MCP clevis peak VM shift, Coarse vs Medium `(coarse - medium)/medium` |  |  |  |  | 97.85% |

Discussion: the fingertip deflection shifts are small for Case A (-9.34% Fine vs Medium and 25.27% Coarse vs Medium) and Case C (-9.71% Fine vs Medium and 13.35% Coarse vs Medium). Palm and clevis local peak stresses are controlled by sharp edges and tied pin-bore contact concentrations and are mesh-sensitive at the tied interface; this is listed as a limitation and motivates fillets and local mesh refinement in Rev C. index_proximal Case A peak VM drops monotonically from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine) because a fixed per-node penalty stiffness (1e9 N/m) concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. Consequently, the medium-mesh FoS = 2.84 is a conservative penalty-tie artifact; on the fine mesh (FoS = 6.36), thumb_cmc_yoke (FoS = 3.97 pinch, 3.30 grasp) is the true governing aluminum component across both manipulation poses.

### 5.3 Analytical hand-calculation cross-checks

#### 5.3.1 2D rigid-body static FBD of the index 5-link/2-loop four-bar linkage at 40 N pinch

The planar YZ rigid-body FBD uses exact pose 2 CAD pin centers in `analysis/results/analytical_checks.json`: MCP [0.00, 92.00], PIP [39.34, 104.78], DIP [58.46, 86.70], link1 ground/middle [7.00, 88.00]/[35.62, 113.38], link2 proximal/distal [38.76, 100.72]/[61.31, 91.21], actuator horn [11.01, 84.01], actuator rear anchor [-5.00, 24.00], and index pad center [53.64, 74.17]. Bodies: proximal, middle, distal plus two-force link1 and link2 bars; unknown actuator pushrod force acts along the exact CAD rear-anchor to horn line. The 9x9 equilibrium solve residual is 9.09e-13 N mm. Whole-finger lever moment estimate about MCP gives 106.00 N, within 3.1% of the FEA actuator horn pin reaction, while the ideal-pin multi-loop FBD predicts larger internal reactions because the bonded tie model also transmits joint fixity moments and redistributes load through the redundant pin-bore load paths.

| Quantity | Analytical FBD (N) | FEA joint reaction (N) | Difference (%) |
|---|---:|---:|---:|
| MCP pin reaction | 148.28 | 80.81 | 83.5 |
| PIP pin reaction | 284.82 | 42.91 | 563.8 |
| DIP pin reaction | 119.95 | 88.10 | 36.2 |
| Actuator pushrod/anchor pin | 223.00 | 109.41 | 103.8 |
| Link1 bar force | 194.48 | n/a | n/a |
| Link2 bar force | 84.66 | n/a | n/a |

Design takeaway: because bonded pin-to-bore ties carry joint bending moments, the FEA acts as an upper bound on bending stiffness and modal frequency and a lower bound on index linkage and actuator forces, so actuator and pin sizing should use the ideal-pin analytical FBD loads (223.0 N actuator, 284.8 N PIP) rather than the tied-FEA reactions (109.4 N, 42.9 N), whereas on thumb_pins_1 the locked tie acts as the braked CMC flexion shaft carrying full holding torque.

#### 5.3.2 Euler critical buckling of the highest-compression slender 4-bar coupler bar

Section: 5.5 mm x 2.2 mm rectangular aluminum 7075-T6 link bar, pinned-pinned. E = 71.7 GPa, I_min = b t^3 / 12 = 4.8803e-12 m4 (4.880 mm4), area = 12.10 mm2. Governing bar: index_link2 in Case_A_40N, length L = 24.51 mm, compression |P_comp| = 50.18 N. P_cr = pi^2 E I / L^2 = 5751.2 N; buckling safety factor P_cr / |P_comp| = 114.6; Euler critical stress = 475.3 MPa.

#### 5.3.3 Lateral cantilever beam check, Pose 1 50 N impact

Extended index finger length MCP to tip L_finger = 90.1 mm; nominal proximal root section b_x = 9.5 mm by h_y = 13.0 mm (I = 9.2882e-10 m4, c = 0.0047 m). For F = 50 N, M_root = F L = 4.505 N m, nominal bending stress sigma = M c / I = 23.04 MPa, nominal tip deflection delta = F L^3 / (3 E I) = 0.183 mm. FEA gives fingertip lateral deflection 0.775 mm (4.23x nominal) and index_proximal peak VM 121.54 MPa (5.28x nominal). The larger FEA values are caused by joint and clevis local flexibility, coupled link load paths, and sharp-edge bore/clevis stress concentrations at the tied pin interfaces rather than a prismatic beam root.

#### 5.3.4 Pin shear and aluminum bore bearing hand checks beside FEA peaks

Nominal pin diameter d = 3.0 mm, pin area A = 7.069 mm2. Hand shear uses double shear F / (2A); bore bearing uses F / (d t) where t is the CAD mesh axial contact span of the aluminum bore engagement. FEA pin peak VM is the peak element von Mises of the physical pin solid, which includes local bending and contact concentration.

| Chain joint | Pin | FEA reaction (N) | Double-shear tau (MPa) | t contact (mm) | Bore bearing (MPa) | FEA pin peak VM (MPa) |
|---|---|---:|---:|---:|---:|---:|
| DIP | index_pins_2 | 88.10 | 6.23 | 10.61 | 2.77 | 38.85 |
| PIP | index_pins_7 | 42.91 | 3.03 | 5.74 | 2.49 | 113.44 |
| MCP | index_pins_5 | 80.81 | 5.72 | 5.72 | 4.71 | 54.21 |
| Actuator_Anchor | index_pins_1 | 109.41 | 7.74 | 3.80 | 9.60 | 44.99 |
| Thumb_IP | thumb_pins_3 | 37.45 | 2.65 | 6.92 | 1.80 | 88.66 |
| Thumb_CMC_Flexion | thumb_pins_1 | 37.45 | 2.65 | 7.82 | 1.60 | 207.80 |

The hand shear and bearing stresses are far below the pin steel and aluminum yield strengths (for example actuator anchor bore bearing 9.60 MPa against Al 7075-T6 Sy 503 MPa), while the FEA pin peak VM is governed by the locked-tie local contact/bending distribution; this confirms the joint remains yield-safe with large bearing margin but pin local peak stress should be used for fatigue screening.

### 5.4 Full CrucibleFEA unit test suite

Command run in the solver repo `/Users/ajeet/Projects/crucible-fea`: `./build/FEA_Tests --gtest_brief=1`. Result: 104 tests from 46 test suites ran, all 104 passed, 0 failed, 0 skipped. Raw logs: `analysis/results/unit_tests.log` and `analysis/results/gtest_results.json`.

## 6. Design Findings for Rev C Topology Optimization

1. **Thumb CMC load path governs the current design.** Under 40 N pinch and 100 N power grasp the thumb_cmc_yoke reaches 126.6 MPa and 152.5 MPa (Al FoS 3.97 and 3.30), thumb_pins_1 reaches 207.8 MPa and 317.9 MPa (steel FoS 5.63 and 3.68), and thumb_proximal reaches 90.3 MPa and 130.5 MPa. index_proximal Case A peak VM drops monotonically from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine) because a fixed per-node penalty stiffness (1e9 N/m) concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. Consequently, the medium-mesh FoS = 2.84 is a conservative penalty-tie artifact; on the fine mesh (FoS = 6.36), thumb_cmc_yoke (FoS = 3.97 pinch, 3.30 grasp) is the true governing aluminum component across both manipulation poses. Rev C should thicken the yoke root/riser transition, add generous root fillets around the pivot boss and link ear, and consider a larger diameter or higher-strength condition pin at thumb_pins_1 and thumb_pins_2.
2. **Index proximal clevis is a tied-bore stress indicator and lateral impact hotspot.** At 40 N pinch index_proximal shows 176.8 MPa on the medium mesh (FoS 2.84), dropping to 79.05 MPa on the fine mesh (FoS 6.36) under the penalty-tie behavior explained above; at 50 N lateral impact the MCP/PIP clevis body reaches 121.5 MPa (FoS 4.14) with the highest index pin index_pins_2 at 308.3 MPa (steel FoS 3.79). The coarse mesh shows a higher local peak (398.7 MPa) at the tied bores, indicating sharp-edge sensitivity. Add cheek root fillets, local web thickening around the MCP and PIP pin bores, and smooth the clevis slot corners before topology material removal.
3. **Lateral stiffness is joint-dominated but remains within yield.** The extended index fingertip lateral compliance is 15.49 um/N, about 5.3x the normal pinch pad compliance of 2.94 um/N, and FEA tip deflection is 4.23x the prismatic root beam estimate. Stiffness is governed by the cleared pin-bore joints and clevis cheeks rather than the beam section, so topology optimization of the phalanx shells should preserve boss and bore thickness and focus mass removal on low-stress side pockets and link webs.
4. **Palm mass is topologically over-designed for the present load cases.** The palm_frame is the single largest mass component (104,226 mm3 pose 2, 292.9 g, 56% of total mass) but its medium peak stress is only 25.0 MPa in 40 N pinch, 11.5 MPa in power grasp, and 76.0 MPa in 50 N lateral impact (FoS 6.62). Topology optimization can remove mass from the closed perimeter frame side walls and central window rails while preserving the wrist flange root, four bolt-hole bosses, the CMC radial boss ring, and the lower actuator clevis rail. Add fillets at the existing sharp rail-to-flange and boss junctions to reduce local peaks.
5. **Link bars and buckling margin have substantial reserve.** Maximum finger link bar peak VM is 112.3 MPa in index_link1 at 50 N lateral impact (Al FoS 4.48); the highest-compression link bar in pinch/grasp has Euler buckling safety factor 114.6. Link bars can be slimmed in low-stress spans or converted to a topologically shaped web while keeping pin boss eyes and minimum thickness for buckling.
6. **Modal bandwidth is not the limiting constraint.** The first six modes lie at 343.8 to 462.0 Hz, with the lowest extended-finger bending mode at 343.8 Hz, well above the 100 to 200 Hz force-control band. Mass reduction in the palm and link bars will lower these frequencies, so the topology study should include a modal constraint floor above 200 Hz: the palm mode is already outside the first six modes, and removing moderate palm mass is unlikely to pull the first bending mode into the control band, but the reduced model must be re-solved to confirm.
7. **Pads and non-contacting clearance interfaces remain design levers.** Rigid load mapping shows the aluminum pocket floor stresses are low; pad compliance and friction distribution are not included. Rev C should add a replaceable silicone pad seat/chamfer and keep clearance faces free of unintended contact loads.

## 7. Limitations and Modeling Deviations

- **Locked CAD sliver repair:** the exported palm BRep contains a tiny self-intersecting boolean sliver near the pinky MCP region; the structural palm mesh is built from cleaned surface triangulation and TetGen. Locked kernel palm volumes from `audit/verification.json` are used for mass. This local repair is the only geometric idealization and is documented in the mesh metadata.
- **Tied joints and actuator/CMC coupling:** pin-to-bore and locked actuator/CMC interfaces are tied penalty constraints, so they transmit both force and moment like bonded joints; frictionless pin rotation, contact separation, clearance take-up, and nonlinear friction are not modeled. This is why the ideal-pin analytical FBD differs from FEA joint reaction forces.
- **Rigid tactile pads:** silicone compliance is excluded; loads are mapped uniformly to the aluminum pocket floors. Pad mass is retained for modal analysis.
- **Linear static and undamped modal assumptions:** small displacement, linear elastic isotropic materials, no plasticity, no pre-stress, no gravity, no damping. Linear T10 straight-sided elements approximate curved CAD surfaces with faceted surface meshes; curved second-order elements were avoided to eliminate negative Jacobians on small pins.
- **Convergence:** fingertip deflections shift by roughly 9.3% to 9.7% between medium and fine meshes and 13.4% to 25.3% between coarse and medium meshes (exact values in Section 5.2). index_proximal Case A peak VM drops monotonically from 398.69 MPa (coarse) to 176.83 MPa (medium) to 79.05 MPa (fine) because a fixed per-node penalty stiffness (1e9 N/m) concentrates pin load onto fewer bore nodes on coarser meshes and spreads smoothly on finer meshes. Consequently, the medium-mesh FoS = 2.84 is a conservative penalty-tie artifact; on the fine mesh (FoS = 6.36), thumb_cmc_yoke (FoS = 3.97 pinch, 3.30 grasp) is the true governing aluminum component across both manipulation poses. Peak stress values are therefore reported as local tied-boundary peaks and should be refined with fillets and local mesh refinement in Rev C; material-specific FoS estimates based on the medium mesh are conservative for global load path assessment but not a substitute for fatigue qualification.
- **Actuator mass and stiffness:** CAD barrels, rods, housing and yoke are structural solids with locked BOM densities and locked tie coupling. No unlisted motor rotor, gearbox, brake or electronics mass or inertia is included; the modal solve covers the locked CAD hardware mass plus exact pad mass only.
- **Loading idealizations:** Case C uses +X direction; -X is the exact linear sign reversal. Case B palmar-face selection uses the locked finger pad normal to pick faces normal to the local grasp surface. Case A pull-out direction is the global +Z direction projected into the pad plane (documented vector).

## 8. Reproducibility and Files

All deliverables live under `/Users/ajeet/Projects/CAD/humanoid-hand/analysis/`. The solver library/CLI is `/Users/ajeet/Projects/crucible-fea` (current renamed product repo); the study driver was compiled against its `src/` headers and `build/libcrucible_fea.a`.

Reproduction commands (from the humanoid-hand repo root):

```bash
bash analysis/scripts/build_driver.sh
analysis/.venv/bin/python analysis/scripts/extract_bom.py
analysis/.venv/bin/python analysis/scripts/extract_pad_info.py
analysis/.venv/bin/python analysis/scripts/build_config.py
analysis/.venv/bin/python analysis/scripts/mesh_assembly.py --poses pose1_open pose2_pinch pose3_grasp --levels coarse medium fine
bash analysis/scripts/run_study.sh
analysis/.venv/bin/python analysis/scripts/analytical_checks.py
analysis/.venv/bin/python analysis/scripts/make_figures.py
(cd /Users/ajeet/Projects/crucible-fea && ./build/FEA_Tests --gtest_brief=1)
```

Raw JSON result summaries in `analysis/results/`:
- `bom_materials.json`, `geometry_pose1_open.json`, `geometry_pose2_pinch.json`, `geometry_pose3_grasp.json`, `pad_info.json`, `study_config.json`
- `caseA_pinch20_medium.json`, `caseA_pinch40_medium.json`, `caseB_grasp_medium.json`, `caseC_lateral30_medium.json`, `caseC_lateral50_medium.json`, `caseD_modal_medium.json`
- `conv_caseA_coarse_40N.json`, `conv_caseA_medium_40N.json`, `conv_caseA_fine_40N.json`, `conv_caseC_coarse_50N.json`, `conv_caseC_medium_50N.json`, `conv_caseC_fine_50N.json`
- `analytical_checks.json`

Raw binary field files matching the driver format are `*_results.bin` (displacement and nodal-averaged VM) and `caseD_modal_medium_modes.bin` (six mode shapes). Mesh files and metadata are in `analysis/meshes/`; generated scripts and driver source are in `analysis/scripts/` and `analysis/src/`. Figures are in `analysis/figures/` and were visually inspected after generation. The locked STEP exports, master `.sc`, and drawings were not modified.

## 9. Final Verification Snapshot

| Check | Result |
|---|---|
| Locked CAD and drawings modified | No |
| Equilibrium force residual gate (<0.1% all static solves) | PASS; maximum relative residual across all listed solves is below 1e-6 (0.0001%) |
| 3-mesh Tet10 convergence study | Completed for Case A 40 N and Case C 50 N; exact shifts tabulated in Section 5.2 |
| Analytical FBD, buckling, cantilever, pin/bearing checks | Completed in `analytical_checks.json` and Section 5.3 |
| Full CrucibleFEA test suite | 104 of 104 passed, 0 failed, 0 skipped (46 suites) |
| Figures | 6 PNGs generated from actual Tet10 exterior triangles and visually inspected |
| Raw JSON | Present in `analysis/results/` |
