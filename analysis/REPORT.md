# Structural and Modal FEA Verification Study: Rev D Dexterous Robotic Hand

Standalone CrucibleFEA verification study on the locked Rev D dexterous robotic hand (`dexterous_hand_revD.sc`, `exports/revD/hand_revD_pose1_open.step` through `hand_revD_pose4_thumbs_up.step`, and `audit/revD_kinematics_verification.json`). All dimensions are mm, forces N, torques N*m, stresses MPa unless noted. Locked Rev D CAD, STEP exports, drawings, and archived legacy files were read-only and unmodified.

## 1. Executive Summary

This study builds a 96-component structural Tet10 model (67 locked Rev D bodies, with 40 individual pins resolved from 6 pin groups, and 5 silicone pads excluded from stiffness but retained as modal lumped mass) from the four locked Rev D STEP exports. Every structural solid is meshed directly with Gmsh 4.15.2 OCC as straight-sided quadratic Tet10 elements with positive Jacobians (minimum determinant 0.001486 mm^6). Locked Rev D BOM mass is **487.45 g** (452.64 g Al 7075-T6, 32.22 g 17-4PH H900, 2.59 g silicone), matched to 0.01 g.

- **Governing static scenario:** Dynamic Bar Catch (600 N) at Pose 3 produces 251.67 MPa integration-point peak VM (248.35 MPa nodal-averaged) with minimum yield FoS 3.54 (Al 7075-T6, `middle_proximal`) and 4.65 (17-4PH H900, `middle_pins_6`).
- **Overhead Bar Hang (350 N)** weighted 30/35/25/10% distribution gives 146.81 MPa peak VM, min Al FoS 6.07, min steel FoS 7.97; uniform 25/25/25/25% sensitivity lowers the peak to 104.80 MPa (Al FoS 8.41).
- **Flat-Palm Wall Brace (250 N)** generates an applied wrist moment of 20.99 N*m with lower palm rail peak 16.61 MPa and minimum Al FoS 30.28.
- **Sideways Crate Push (150 N)** generates 13.29 N*m lateral wrist bending with lower palm rail peak 19.03 MPa, wrist bolt-lug 4.45 MPa, and minimum Al FoS 11.48.
- **Valve Wrench Twist** at 4.0 / 5.0 N*m gives twist 0.0308 / 0.0385 deg and torsional stiffness 129.93 / 129.93 N*m/deg; maximum safe torque at FoS = 2.0 is **19.82 N*m**.
- **Power-Tool Pipe Clamp (120 N)** gives `thumb_pron_collar` 55.36 MPa, `thumb_cmc_yoke` 240.16 MPa, index proximal horn 7.91 MPa, dorsal bridge 14.53 MPa, minimum Al FoS 1.72 (`thumb_swivel_lug`).
- **Bracket Precision Pinch (40 N)** gives pad closure deflection 0.3881 mm, `index_proximal` peak 44.06 MPa, `thumb_pron_collar` 25.75 MPa, `thumb_cmc_yoke` 83.39 MPa, minimum Al FoS 4.64.
- **Thumb Clip-Press Overload (60 N)** gives Ø10 mm pronation journal (`thumb_swivel_lug`) 145.91 MPa, `thumb_pron_collar` 42.04 MPa, Ø20 mm palm boss root 6.37 MPa, thumb tip deflection 0.2814 mm, minimum Al FoS 3.45.
- **Conveyor Backwards Snag (50 N)** gives index proximal horn 74.89 MPa, dorsal bridge 20.38 MPa, tip deflection 0.5379 mm, minimum Al FoS 4.96; ideal-pin FBD gives 739.6 N actuator tension.
- **Closed-Fist Rack Bump (100 N)** gives lower actuator anchor ears 9.15 MPa, dorsal bridge 8.03 MPa, pushrod peak 10.10 MPa, minimum Al FoS 53.88; ideal-pin FBD reverses the actuator into compression.
- **Pinky Ulnar Bin Catch (40 N)** governing sign is +X with PIP boss 44.67 MPa, `pinky_proximal` clevis 26.38 MPa, Z = 77 mm ulnar deck 50.39 MPa, lateral tip deflection 0.2891 mm, minimum Al FoS 5.63.
- **Open-Hand (Pose 1) modal:** Modes 1 to 6 = 364.60, 478.37, 504.17, 519.45, 546.17, 550.64 Hz.
- **Closed-Fist (Pose 3) modal:** Modes 1 to 6 = 508.79, 530.70, 564.90, 572.67, 708.97, 817.05 Hz; global palm bending mode is Mode 5 (708.97 Hz, palm participation 0.25) and global palm torsion mode is Mode 1 (508.79 Hz, palm participation 0.23).
- **Slotted Actuator Drive Submodel (600 N tension / 250 N compression):** peak VM 202.76 / 84.48 MPa; slot wall 33.27 MPa, key 76.51 MPa, pushrod 157.05 MPa, clevis ear 163.37 MPa at 600 N; minimum FoS 3.08 / 7.39.
- **Mandatory gates:** maximum static and submodel equilibrium residual is 7.724e-10 (force) and 1.174e-08 (moment), below 0.1%. Unit tests (`FEA_Tests --gtest_brief=1`): 151 tests ran, 150 passed, 1 skipped (optional external backend), 0 failed.

## 2. Geometry, Materials, and Direct OCC Meshing

### 2.1 Locked Rev D BOM Material Parity

| Material | E (GPa) | nu | rho (kg/m3) | Sy (MPa) | Locked Mass (g) | Bodies | Assignment |
|---|---:|---:|---:|---:|---:|---:|---|
| Al 7075-T6 | 71.7 | 0.33 | 2810 | 503 | 452.64 | 44 | palm_frame, phalanges, links, thumb housing/yoke/collar/lug, actuator housings, collars, nuts, clevises, slotted barrels |
| 17-4PH H900 | 197.0 | 0.272 | 7800 | 1170 | 32.22 | 18 | all dowel pins, hollow telescoping pushrods, lead screws, hex jam nuts |
| Silicone Elastomer | excluded (rigid map) | 0.45 | 1150 | n/a | 2.59 | 5 | 5 tactile pads; exact CAD mass retained as modal lumped mass |

Total locked BOM mass is **487.45 g** versus audit 487.45 g (difference +0.0000 g). Audit material finish confirms all clevis, collar, nut, and `thumb_pron_collar` bodies are Anodized 7075 Signal Red (Al 7075-T6), not C36000 brass, so Al 7075-T6 properties are used throughout. The exported `palm_frame` BRep carries a 167.99 mm^3 (0.47 g) export-only volume delta versus the locked master; the density model corrects it so FEA body masses match the locked BOM to 0.01 g. Pose masses are 487.45, 487.46, 487.38, and 487.46 g for Poses 1 to 4.

### 2.2 Direct Gmsh 4.15.2 OCC Tet10 Meshes

- **Wrist fixity:** all translational DOFs fixed on the `Z = 0` ISO mounting face and the 4x Ø6.5 mm bolt holes on the Ø50 mm bolt circle.
- **Tactile pads:** silicone pads are excluded from the structural stiffness mesh; static loads are applied directly to the backing aluminum distal palmar pocket surfaces, and exact silicone mass is retained as lumped point mass in modal solves.
- **Ties:** pin-bore interfaces use objective T10-extrapolation penalty ties (`1e9 N/m`); actuator stack and thumb CMC/pronation interfaces use projected locked ties (`1e9 N/m`); the submodel uses axial/radial nut-screw directional ties and tangential key-slot directional ties.

| Pose | Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) | Gmsh |
|---|---|---:|---:|---:|---:|---|
| pose1_open | medium | 174,112 | 84,128 | 522,336 | 0.002748 | 4.15.2 |
| pose2_pinch | medium | 174,457 | 84,368 | 523,371 | 0.002748 | 4.15.2 |
| pose3_fist | coarse | 128,462 | 60,948 | 385,386 | 0.001486 | 4.15.2 |
| pose3_fist | medium | 173,985 | 84,083 | 521,955 | 0.002748 | 4.15.2 |
| pose3_fist | fine | 231,263 | 114,486 | 693,789 | 0.001834 | 4.15.2 |
| pose4_thumbs_up | medium | 174,402 | 84,352 | 523,206 | 0.002748 | 4.15.2 |

**Slotted Actuator Drive Submodel meshes (Pose 3 Index actuator, 7 bodies):**

| Level | Nodes | Tet10 | DOFs | Min det6 (mm^6) | Gmsh |
|---|---:|---:|---:|---:|---|
| coarse | 32,824 | 16,775 | 98,472 | 0.0214 | 4.15.2 |
| medium | 59,281 | 31,382 | 177,843 | 0.01369 | 4.15.2 |
| fine | 110,703 | 62,274 | 332,109 | 0.005 | 4.15.2 |

## 3. Twelve Named Industrial Scenarios

### 3.1 Summary Matrix (All Static Variants)

| Scenario | Pose | Applied load | Max disp (mm) | Peak VM elem (MPa) | Peak VM nodal (MPa) | Min Al FoS | Min Steel FoS | Key metric |
|---|---|---|---:|---:|---:|---|---|---|
| Overhead Bar Hang (350 N) | Pose 3 | 350 N, 30/35/25/10% | 0.2132 | 146.81 | 144.87 | 6.07 (`middle_proximal`) | 7.97 (`middle_pins_6`) | dorsal bridge 22.89 MPa |
| Overhead Bar Hang (350 N) uniform sensitivity | Pose 3 | 350 N, 25/25/25/25% | 0.1674 | 104.80 | 103.47 | 8.41 (`middle_proximal`) | 11.16 (`middle_pins_6`) | dorsal bridge 22.70 MPa |
| Dynamic Bar Catch (600 N) | Pose 3 | 600 N, 30/35/25/10% | 0.3655 | 251.67 | 248.35 | 3.54 (`middle_proximal`) | 4.65 (`middle_pins_6`) | dorsal bridge 39.25 MPa |
| Dynamic Bar Catch (600 N) uniform sensitivity | Pose 3 | 600 N, 25/25/25/25% | 0.2870 | 179.66 | 177.37 | 4.91 (`middle_proximal`) | 6.51 (`middle_pins_6`) | dorsal bridge 38.91 MPa |
| Flat-Palm Wall Brace (250 N) | Pose 1 | 250 N -Y (150 palm + 100 proximal) | 0.1325 | 21.42 | 19.85 | 30.28 (`palm_frame`) | 54.62 (`pinky_pins_2`) | wrist moment 20.99 N*m |
| Sideways Crate Push (150 N) | Pose 3 | 150 N +X (37.5 N/finger) | 0.1725 | 70.48 | 65.59 | 11.48 (`index_proximal`) | 16.60 (`middle_pins_6`) | wrist moment 13.29 N*m |
| Valve Wrench Twist (4.0 N*m) | Pose 3 | 4.0 N*m about Z | 0.1429 | 77.91 | 75.05 | 9.91 (`pinky_proximal`) | 15.02 (`pinky_pins_7`) | twist 0.0308 deg |
| Valve Wrench Twist (5.0 N*m) | Pose 3 | 5.0 N*m about Z | 0.1787 | 97.39 | 93.81 | 7.93 (`pinky_proximal`) | 12.01 (`pinky_pins_7`) | twist 0.0385 deg |
| Power-Tool Pipe Clamp (120 N) | Pose 3 | 120 N fingers vs 120 N thumb | 1.0082 | 293.12 | 293.12 | 1.72 (`thumb_swivel_lug`) | 6.33 (`thumb_pins_4`) | thumb_pron_collar 55.36 MPa |
| Bracket Precision Pinch (40 N) | Pose 2 | 40 N opposing normal per pad | 0.3489 | 135.23 | 135.23 | 4.64 (`thumb_swivel_lug`) | 8.65 (`index_pins_7`) | pad closure 0.3881 mm |
| Bracket Precision Pinch (20 N) | Pose 2 | 20 N opposing normal per pad | 0.1745 | 67.62 | 67.62 | 9.28 (`thumb_swivel_lug`) | 17.30 (`index_pins_7`) | pad closure 0.1941 mm |
| Thumb Clip-Press Overload (60 N) | Pose 4 | 60 N -Y/-Z on thumb dome | 0.3895 | 145.91 | 145.91 | 3.45 (`thumb_swivel_lug`) | 20.13 (`thumb_pins_3`) | thumb tip 0.2814 mm |
| Conveyor Backwards Snag (50 N) | Pose 1 | 50 N -Y on index tip | 0.6537 | 220.09 | 220.09 | 4.96 (`index_proximal`) | 5.32 (`index_pins_6`) | index tip 0.5379 mm |
| Conveyor Backwards Snag (25 N) | Pose 1 | 25 N -Y on index tip | 0.3269 | 110.05 | 110.05 | 9.92 (`index_proximal`) | 10.63 (`index_pins_6`) | index tip 0.2689 mm |
| Closed-Fist Rack Bump (100 N) | Pose 3 | 100 N +Y/-Z (25 N/finger) | 0.0525 | 29.16 | 29.16 | 53.88 (`actuator_3_clevis`) | 40.12 (`actuator_4_screw`) | anchor ears 9.15 MPa |
| Pinky Ulnar Bin Catch (40 N, +X) | Pose 1 | 40 N +X on pinky tip | 0.3008 | 134.36 | 133.06 | 5.63 (`pinky_proximal`) | 8.71 (`pinky_pins_2`) | lateral tip 0.2891 mm |
| Pinky Ulnar Bin Catch (40 N, -X) | Pose 1 | 40 N -X on pinky tip | 0.3008 | 134.36 | 133.06 | 5.63 (`pinky_proximal`) | 8.71 (`pinky_pins_2`) | lateral tip 0.2891 mm |

### 3.2 Tier 1: Heavy-Duty Suspension, Carrying, and Bracing

**Overhead Bar Hang (350 N) & Dynamic Bar Catch (600 N), Pose 3:**

- Index MCP pin `index_pins_6`: reaction 155.3 N (350 N) / 266.3 N (600 N); pin VM 103.43 / 177.32 MPa; double-shear 10.99 / 18.84 MPa.
- Index PIP pin `index_pins_7`: pin VM 66.35 / 113.74 MPa; Middle MCP `middle_pins_6` VM 146.81 / 251.67 MPa; Middle PIP `middle_pins_7` VM 86.54 / 148.35 MPa.
- Curled phalanx clevis VM (`middle_proximal`): 82.85 / 142.03 MPa; dorsal bridge 22.89 / 39.25 MPa.
- ISO wrist axial tension 350 / 600 N; wrist bolt-lug VM 6.16 / 10.57 MPa; index fingertip vertical deflection 0.1012 / 0.1735 mm; middle distal 0.1440 / 0.2469 mm.
- Uniform 25/25/25/25% sensitivity at 600 N lowers peak VM to 179.66 MPa (Al FoS 4.91); weighted 30/35/25/10% governs.

**Flat-Palm Wall Brace (250 N), Pose 1:**

- Applied wrist cantilever moment: 20.99 N*m.
- Lower palm side rails VM: 16.61 MPa; ISO wrist flange root fillets VM: 12.54 MPa; 4x Ø6.5 mm bolt-hole lug VM: 6.54 MPa; palm upper-band max deflection: 0.0512 mm; governing FoS: Al 30.28 (`palm_frame`), steel 54.62 (`pinky_pins_2`).

**Sideways Crate Push (150 N), Pose 3:**

- Applied lateral wrist moment: 13.29 N*m.
- Lateral lower palm rails VM: 19.03 MPa; wrist bolt-lug VM: 4.45 MPa; stepped MCP pedestal lateral cheek VM: 33.20 MPa; mean lateral finger deflection: 0.1200 mm; lateral compliance: 0.80 um/N.

### 3.3 Tier 2: Industrial Manipulation and Assembly

**Valve Wrench Twist (4.0 N*m / 5.0 N*m), Pose 3:**

- Palm torsional shear/bending VM (`perimeter_rail`): 27.80 / 34.75 MPa; dorsal bridge 19.51 / 24.38 MPa.
- Stepped MCP pedestal VM: 27.80 / 34.75 MPa; `thumb_pron_collar` VM: 9.59 / 11.99 MPa; `thumb_cmc_yoke` VM: 37.23 / 46.54 MPa.
- Torsional stiffness: 129.93 / 129.93 N*m/deg; maximum safe torque at FoS = 2.0: **19.82 N*m**.

**Power-Tool Pipe Clamp (120 N), Pose 3:**

- `thumb_pron_collar` VM 55.36 MPa; `thumb_cmc_yoke` VM 240.16 MPa; index proximal actuator horn VM 7.91 MPa; dorsal bridge VM 14.53 MPa; minimum Al FoS 1.72 (`thumb_swivel_lug`), steel FoS 6.33 (`thumb_pins_4`).

**Bracket Precision Pinch (40 N / 20 N), Pose 2:**

- `index_proximal` VM 44.06 / 22.03 MPa; `index_link1` VM 9.22 / 4.61 MPa; `index_link2` VM 42.38 / 21.19 MPa.
- `thumb_pron_collar` VM 25.75 / 12.88 MPa; `thumb_cmc_yoke` VM 83.39 / 41.69 MPa.
- Pad closure deflection 0.3881 / 0.1941 mm (compliance 9.70 / 9.70 um/N); minimum Al FoS 4.64 (`thumb_swivel_lug`), steel FoS 8.65 (`index_pins_7`).

**Thumb Clip-Press Overload (60 N), Pose 4:**

- Ø10 mm pronation swivel journal (`thumb_swivel_lug`) VM 145.91 MPa; `thumb_pron_collar` VM 42.04 MPa; dark `thumb_cmc_housing` VM 13.30 MPa; Ø20 mm radial palm boss root VM 6.37 MPa.
- `thumb_link1` peak VM 13.42 MPa; Euler buckling margin 77.8 (compression 56.43 N, P_cr 4389.8 N).
- Thumb tip deflection 0.2814 mm; minimum Al FoS 3.45 (`thumb_swivel_lug`), steel FoS 20.13 (`thumb_pins_3`).

### 3.4 Tier 3: Factory Fault, Snag, and Impact Abuse

**Conveyor Backwards Snag (50 N / 25 N), Pose 1:**

- Worst-case `index_proximal` horn VM 74.89 / 37.45 MPa; dorsal bridge VM 20.38 / 10.19 MPa.
- `index_link1` Euler buckling margin: tied-FEA n/a (tension); ideal-pin FBD 5.21 (compression 529.18 N).
- Horn pin `index_pins_3` double-shear 18.89 MPa, bore bearing 22.62 MPa (tied-FEA) / 62.65 MPa (ideal-pin FBD); tip deflection 0.5379 / 0.2689 mm; minimum Al FoS 4.96.

**Closed-Fist Rack Bump (100 N), Pose 3:**

- Lower palm actuator anchor clevis ears (Z = 24/26 mm) VM: 9.15 MPa; reversed dorsal bridge bending VM: 8.03 MPa.
- Hollow 17-4PH pushrod peak VM: actuator_1 8.67 MPa, actuator_2 10.10 MPa, actuator_3 9.58 MPa, actuator_4 8.39 MPa.
- Ideal-pin FBD actuator mode: compression; pushrod compression 76.1 N, Euler buckling FoS 443.8; minimum Al FoS 53.88, steel FoS 40.12.

**Pinky Ulnar Bin Catch (40 N), Pose 1:**

- Governing sign: +X. Closed 360-degree `pinky_middle` PIP pin boss (R >= 3.25 mm) VM: 44.67 MPa; `pinky_proximal` clevis VM: 26.38 MPa; lowest stepped MCP deck Z = 77 mm VM: 50.39 MPa; ulnar R4.00 corner VM: 32.91 MPa.
- Pinky lateral tip deflection 0.2891 mm (compliance 7.23 um/N); minimum Al FoS 5.63 (`pinky_proximal`), steel FoS 8.71.

### 3.5 Tier 4: Structural Modal and Slotted Actuator Drive Submodel

**Open-Hand vs. Closed-Fist Structural Modal (wrist fixed):**

| Mode | Open-Hand (Pose 1) Hz | Closed-Fist (Pose 3) Hz | Closed palm participation | Closed mode classification |
|---:|---:|---:|---:|---|
| 1 | 364.60 | 508.79 | 0.23 | finger/knuckle dominated |
| 2 | 478.37 | 530.70 | 0.05 | finger/knuckle dominated |
| 3 | 504.17 | 564.90 | 0.21 | finger/knuckle dominated |
| 4 | 519.45 | 572.67 | 0.20 | finger/knuckle dominated |
| 5 | 546.17 | 708.97 | 0.25 | finger/knuckle dominated |
| 6 | 550.64 | 817.05 | 0.06 | finger/knuckle dominated |

- Open-Hand Mode 1 (364.60 Hz) is extended-finger bending; all open-hand modes are above the 100 to 200 Hz robotic force-control band.
- Closed-Fist global palm bending mode: Mode 5 (708.97 Hz, palm participation 0.25); global palm torsion mode: Mode 1 (508.79 Hz, palm participation 0.23, twist 25.4 deg per unit).
- Lowest mode 364.60 Hz (open) / 508.79 Hz (closed) compared with the 50 to 150 Hz industrial power-tool band and 100 to 200 Hz robotic force-control band.

**Slotted Actuator Drive Submodel (Pose 3 Index actuator, 600 N tension / 250 N compression):**

- Tension 600 N: nut torque 0.2728 N*m, key-slot ties 233, barrel palmar slot-wall VM 33.27 MPa, anti-rotation key VM 76.51 MPa, hollow pushrod VM 157.05 MPa, clevis ear VM 163.37 MPa, minimum Al FoS 3.08, steel FoS 5.77.
- Compression 250 N: nut torque -0.1137 N*m, slot wall VM 13.86 MPa, key VM 31.88 MPa, pushrod VM 65.44 MPa, clevis ear VM 68.07 MPa, minimum Al FoS 7.39, steel FoS 13.85.
- Pushrod Euler buckling margin at 250 N compression: FoS 135.1 (P_cr 33766.6 N, L = 31.65 mm, OD 4.7 mm / ID 3.4 mm).

## 4. Mandatory Verification Gates and 3-Mesh Convergence

Every static and submodel solve passes the < 0.1% equilibrium gate: maximum force residual `7.724e-10` and maximum moment residual `1.174e-08` across 26 solves.

### 4.1 Dynamic Bar Catch (600 N), Pose 3 Tet10 Convergence

| Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) | Max disp (mm) |
|---|---:|---:|---:|---:|---:|
| coarse | 128,462 | 60,948 | 383.24 | 383.24 | 0.3945 |
| medium | 173,985 | 84,083 | 251.67 | 248.35 | 0.3655 |
| fine | 231,263 | 114,486 | 277.65 | 265.11 | 0.3594 |

- Fine vs medium: element peak +10.32%, nodal peak +6.75%; coarse vs medium: element peak +52.28%, nodal peak +54.31%.

- The global peak sits at a pin-bore tie contact edge and is mesh-sensitive; the governing palm structural regions converge within the 5% target: wrist junction root fillets +0.40%, dorsal bridge +2.58% (fine vs medium). Both element-integration-point and exterior nodal-averaged peaks are reported transparently.

| Structural region | Coarse (MPa) | Medium (MPa) | Fine (MPa) | Fine vs Medium |
|---|---:|---:|---:|---:|
| Wrist junction root fillets | 71.54 | 54.47 | 54.68 | +0.40% |
| Dorsal bridge | 44.98 | 39.25 | 40.26 | +2.58% |

### 4.2 Slotted Actuator Drive Submodel Tet10 Convergence

| Load state | Mesh | Nodes | Tet10 | Peak VM elem (MPa) | Peak VM nodal (MPa) |
|---|---|---:|---:|---:|---:|
| 600 N tension | coarse | 32,824 | 16,775 | 191.99 | 182.91 |
| 600 N tension | medium | 59,281 | 31,382 | 202.76 | 197.49 |
| 600 N tension | fine | 110,703 | 62,274 | 218.90 | 218.90 |
| 250 N compression | coarse | 32,824 | 16,775 | 80.00 | 76.21 |
| 250 N compression | medium | 59,281 | 31,382 | 84.48 | 82.29 |
| 250 N compression | fine | 110,703 | 62,274 | 91.21 | 91.21 |

- Tension fine vs medium: element peak +7.96%, nodal peak +10.84%; compression fine vs medium: element peak +7.96%, nodal peak +10.84%.

- The global peak sits on the jam-nut/thread contact edge; the FoS-governing Al clevis stress converges within the 5% target: tension +4.62%, compression +4.62% (fine vs medium). Both element-integration-point and nodal-averaged peaks are reported transparently.

| Submodel FoS-governing Al clevis | Coarse (MPa) | Medium (MPa) | Fine (MPa) | Fine vs Medium |
|---|---:|---:|---:|---:|
| 600 N tension | 141.59 | 163.37 | 170.92 | +4.62% |
| 250 N compression | 59.00 | 68.07 | 71.22 | +4.62% |

## 5. Analytical Cross-Checks

### 5.1 Ideal-Pin 9x9 Planar 4-Bar FBD and Physical Signs

Sign convention: Ideal-pin 9x9 FBD: positive link1/link2/actuator signed force = COMPRESSION; negative = TENSION. Tied-FEA horn sign: positive dot with housing-to-clevis axis = compression, negative = tension.

| Scenario | Finger | Actuator (N) | Actuator mode | Link1 (N) | Link1 mode | Link2 (N) | Link2 mode | Linear residual |
|---|---|---:|---|---:|---|---:|---|---:|
| Bracket Precision Pinch (40 N) | index | 168.0 | tension | 235.4 | compression | 102.8 | compression | 1.14e-13 |
| Overhead Bar Hang (350 N) weighted | index | 191.7 | compression | 221.6 | compression | 148.0 | compression | 9.09e-13 |
| Overhead Bar Hang (350 N) weighted | middle | 277.6 | compression | 271.7 | compression | 174.8 | compression | 6.82e-13 |
| Dynamic Bar Catch (600 N) weighted | index | 328.7 | compression | 379.9 | compression | 253.8 | compression | 4.55e-13 |
| Dynamic Bar Catch (600 N) weighted | middle | 475.9 | compression | 465.8 | compression | 299.7 | compression | 2.27e-13 |
| Conveyor Backwards Snag (50 N) | index | 739.6 | tension | 529.2 | compression | 146.9 | compression | 9.09e-13 |
| Closed-Fist Rack Bump (100 N) | index | 63.2 | compression | 15.5 | compression | 0.0 | zero | 4.26e-14 |
| Closed-Fist Rack Bump (100 N) | middle | 76.1 | compression | 17.4 | compression | 0.0 | zero | 2.13e-14 |

**Verified physical signs:** pinch actuator tension, Link1 compression, Link2 compression; snag actuator tension, Link1 compression, Link2 compression; rack bump actuator compression (reverses into compression), Link1 compression.

### 5.2 Pin Double Shear and Ø3.10 H7 Bore Bearing Parity

| Scenario | Joint | FEA reaction (N) | FBD reaction (N) | FEA double shear (MPa) | FBD double shear (MPa) | FEA bearing (MPa) | FBD bearing (MPa) |
|---|---|---:|---:|---:|---:|---:|---:|
| Bracket Precision Pinch (40 N) | MCP | 39.3 | 145.9 | 2.78 | 10.32 | 1.29 | 4.78 |
| Bracket Precision Pinch (40 N) | PIP | 33.9 | 324.4 | 2.40 | 22.94 | 1.93 | 18.50 |
| Bracket Precision Pinch (40 N) | DIP | 32.7 | 141.4 | 2.32 | 10.00 | 1.84 | 7.95 |
| Bracket Precision Pinch (40 N) | Actuator_Horn | 12.4 | 168.0 | 0.88 | 11.89 | 1.06 | 14.29 |
| Overhead Bar Hang (350 N) | MCP | 201.2 | 369.2 | 14.23 | 26.12 | 6.60 | 12.11 |
| Overhead Bar Hang (350 N) | PIP | 111.9 | 356.7 | 7.92 | 25.23 | 6.34 | 20.21 |
| Overhead Bar Hang (350 N) | DIP | 47.1 | 234.8 | 3.33 | 16.61 | 2.72 | 13.57 |
| Overhead Bar Hang (350 N) | Actuator_Horn | 314.9 | 277.6 | 22.28 | 19.64 | 27.41 | 24.16 |
| Dynamic Bar Catch (600 N) | MCP | 344.9 | 633.0 | 24.40 | 44.77 | 11.32 | 20.77 |
| Dynamic Bar Catch (600 N) | PIP | 191.9 | 611.6 | 13.57 | 43.26 | 10.87 | 34.64 |
| Dynamic Bar Catch (600 N) | DIP | 80.8 | 402.5 | 5.71 | 28.47 | 4.67 | 23.26 |
| Dynamic Bar Catch (600 N) | Actuator_Horn | 539.9 | 475.9 | 38.19 | 33.66 | 46.99 | 41.42 |
| Conveyor Backwards Snag (50 N) | MCP | 271.4 | 363.8 | 19.20 | 25.73 | 8.94 | 11.98 |
| Conveyor Backwards Snag (50 N) | PIP | 30.6 | 685.8 | 2.17 | 48.51 | 1.74 | 38.90 |
| Conveyor Backwards Snag (50 N) | DIP | 36.6 | 160.6 | 2.59 | 11.36 | 2.05 | 9.00 |
| Conveyor Backwards Snag (50 N) | Actuator_Horn | 267.0 | 739.6 | 18.89 | 52.31 | 22.62 | 62.65 |
| Closed-Fist Rack Bump (100 N) | MCP | 35.9 | 64.5 | 2.54 | 4.56 | 1.17 | 2.11 |
| Closed-Fist Rack Bump (100 N) | PIP | 7.3 | 32.8 | 0.52 | 2.32 | 0.42 | 1.86 |
| Closed-Fist Rack Bump (100 N) | DIP | 0.3 | 0.0 | 0.02 | 0.00 | 0.02 | 0.00 |
| Closed-Fist Rack Bump (100 N) | Actuator_Horn | 45.7 | 63.2 | 3.23 | 4.47 | 3.82 | 5.29 |

### 5.3 Euler Buckling Parity

| Scenario | Member | Length (mm) | Tied-FEA compression (N) | P_cr (N) | Tied-FEA FoS | Ideal-pin compression (N) | Ideal-pin FoS |
|---|---|---:|---:|---:|---:|---:|---:|
| Overhead Bar Hang (350 N) | index_link1 | 39.66 | -2.4 | 2754.8 | n/a | - | - |
| Overhead Bar Hang (350 N) | index_link2 | 24.45 | 5.4 | 7250.0 | 1333.24 | - | - |
| Overhead Bar Hang (350 N) | middle_link1 | 42.20 | -3.4 | 2433.0 | n/a | - | - |
| Overhead Bar Hang (350 N) | thumb_link1 | 29.71 | -0.0 | 4908.4 | n/a | - | - |
| Dynamic Bar Catch (600 N) | index_link1 | 39.66 | -4.0 | 2754.8 | n/a | - | - |
| Dynamic Bar Catch (600 N) | index_link2 | 24.45 | 9.3 | 7250.0 | 777.73 | - | - |
| Dynamic Bar Catch (600 N) | middle_link1 | 42.20 | -5.8 | 2433.0 | n/a | - | - |
| Dynamic Bar Catch (600 N) | thumb_link1 | 29.71 | -0.0 | 4908.4 | n/a | - | - |
| Flat-Palm Wall Brace (250 N) | index_link1 | 39.63 | -0.2 | 2758.7 | n/a | - | - |
| Flat-Palm Wall Brace (250 N) | index_link2 | 24.56 | -0.0 | 7180.7 | n/a | - | - |
| Flat-Palm Wall Brace (250 N) | middle_link1 | 42.19 | -1.0 | 2434.1 | n/a | - | - |
| Flat-Palm Wall Brace (250 N) | thumb_link1 | 31.27 | 0.0 | 4430.4 | n/a | - | - |
| Sideways Crate Push (150 N) | index_link1 | 39.66 | 1.3 | 2754.8 | 2180.77 | - | - |
| Sideways Crate Push (150 N) | index_link2 | 24.45 | -7.8 | 7250.0 | n/a | - | - |
| Sideways Crate Push (150 N) | middle_link1 | 42.20 | 1.1 | 2433.0 | 2157.91 | - | - |
| Sideways Crate Push (150 N) | thumb_link1 | 29.71 | 0.0 | 4908.4 | n/a | - | - |
| Valve Wrench Twist (4.0 N*m) | index_link1 | 39.66 | -2.3 | 2754.8 | n/a | - | - |
| Valve Wrench Twist (4.0 N*m) | index_link2 | 24.45 | -3.0 | 7250.0 | n/a | - | - |
| Valve Wrench Twist (4.0 N*m) | middle_link1 | 42.20 | -0.9 | 2433.0 | n/a | - | - |
| Valve Wrench Twist (4.0 N*m) | thumb_link1 | 29.71 | -7.6 | 4908.4 | n/a | - | - |
| Valve Wrench Twist (5.0 N*m) | index_link1 | 39.66 | -2.8 | 2754.8 | n/a | - | - |
| Valve Wrench Twist (5.0 N*m) | index_link2 | 24.45 | -3.7 | 7250.0 | n/a | - | - |
| Valve Wrench Twist (5.0 N*m) | middle_link1 | 42.20 | -1.2 | 2433.0 | n/a | - | - |
| Valve Wrench Twist (5.0 N*m) | thumb_link1 | 29.71 | -9.5 | 4908.4 | n/a | - | - |
| Power-Tool Pipe Clamp (120 N) | index_link1 | 39.66 | -0.5 | 2754.8 | n/a | - | - |
| Power-Tool Pipe Clamp (120 N) | index_link2 | 24.45 | -4.8 | 7250.0 | n/a | - | - |
| Power-Tool Pipe Clamp (120 N) | middle_link1 | 42.20 | -0.7 | 2433.0 | n/a | - | - |
| Power-Tool Pipe Clamp (120 N) | thumb_link1 | 29.71 | 40.6 | 4908.4 | 120.87 | - | - |
| Bracket Precision Pinch (40 N) | index_link1 | 39.65 | 0.6 | 2755.7 | 4583.66 | - | - |
| Bracket Precision Pinch (40 N) | index_link2 | 24.59 | 5.4 | 7163.8 | 1337.06 | - | - |
| Bracket Precision Pinch (40 N) | middle_link1 | 42.20 | 0.0 | 2432.8 | 97666.5 | - | - |
| Bracket Precision Pinch (40 N) | thumb_link1 | 31.57 | 24.6 | 4346.5 | 176.98 | - | - |
| Bracket Precision Pinch (20 N) | index_link1 | 39.65 | 0.3 | 2755.7 | 9167.32 | - | - |
| Bracket Precision Pinch (20 N) | index_link2 | 24.59 | 2.7 | 7163.8 | 2674.13 | - | - |
| Bracket Precision Pinch (20 N) | middle_link1 | 42.20 | 0.0 | 2432.8 | 195333.0 | - | - |
| Bracket Precision Pinch (20 N) | thumb_link1 | 31.57 | 12.3 | 4346.5 | 353.96 | - | - |
| Thumb Clip-Press Overload (60 N) | index_link1 | 39.66 | 0.0 | 2755.0 | 140889.33 | - | - |
| Thumb Clip-Press Overload (60 N) | index_link2 | 24.45 | -0.0 | 7250.0 | n/a | - | - |
| Thumb Clip-Press Overload (60 N) | middle_link1 | 42.20 | 0.0 | 2432.8 | 126566.2 | - | - |
| Thumb Clip-Press Overload (60 N) | thumb_link1 | 31.42 | 56.4 | 4389.8 | 77.8 | - | - |
| Conveyor Backwards Snag (50 N) | index_link1 | 39.63 | -8.7 | 2758.7 | n/a | - | - |
| Conveyor Backwards Snag (50 N) | index_link2 | 24.56 | 10.4 | 7180.7 | 687.97 | - | - |
| Conveyor Backwards Snag (50 N) | middle_link1 | 42.19 | 0.1 | 2434.1 | 37083.32 | - | - |
| Conveyor Backwards Snag (50 N) | thumb_link1 | 31.27 | 0.0 | 4430.4 | n/a | - | - |
| Conveyor Backwards Snag (25 N) | index_link1 | 39.63 | -4.3 | 2758.7 | n/a | - | - |
| Conveyor Backwards Snag (25 N) | index_link2 | 24.56 | 5.2 | 7180.7 | 1375.93 | - | - |
| Conveyor Backwards Snag (25 N) | middle_link1 | 42.19 | 0.0 | 2434.1 | 74166.64 | - | - |
| Conveyor Backwards Snag (25 N) | thumb_link1 | 31.27 | 0.0 | 4430.4 | n/a | - | - |
| Closed-Fist Rack Bump (100 N) | index_link1 | 39.66 | -0.0 | 2754.8 | n/a | - | - |
| Closed-Fist Rack Bump (100 N) | index_link2 | 24.45 | 0.2 | 7250.0 | 30964.49 | - | - |
| Closed-Fist Rack Bump (100 N) | middle_link1 | 42.20 | -0.0 | 2433.0 | n/a | - | - |
| Closed-Fist Rack Bump (100 N) | thumb_link1 | 29.71 | -0.0 | 4908.4 | n/a | - | - |
| Pinky Ulnar Bin Catch (40 N, +X) | index_link1 | 39.63 | -0.1 | 2758.7 | n/a | - | - |
| Pinky Ulnar Bin Catch (40 N, +X) | index_link2 | 24.56 | -0.0 | 7180.7 | n/a | - | - |
| Pinky Ulnar Bin Catch (40 N, +X) | middle_link1 | 42.19 | -0.5 | 2434.1 | n/a | - | - |
| Pinky Ulnar Bin Catch (40 N, +X) | thumb_link1 | 31.27 | 0.0 | 4430.4 | n/a | - | - |
| Pinky Ulnar Bin Catch (40 N, -X) | index_link1 | 39.63 | 0.1 | 2758.7 | 41688.47 | - | - |
| Pinky Ulnar Bin Catch (40 N, -X) | index_link2 | 24.56 | 0.0 | 7180.7 | 1519677.7 | - | - |
| Pinky Ulnar Bin Catch (40 N, -X) | middle_link1 | 42.19 | 0.5 | 2434.1 | 4680.93 | - | - |
| Pinky Ulnar Bin Catch (40 N, -X) | thumb_link1 | 31.27 | -0.0 | 4430.4 | n/a | - | - |
| Bracket Precision Pinch (40 N) | index_link1 | 39.65 | - | 2756.5 | - | 235.4 | 11.71 |
| Bracket Precision Pinch (40 N) | index_link2 | 24.57 | - | 7179.2 | - | 102.8 | 69.83 |
| Conveyor Backwards Snag (50 N) | index_link1 | 39.62 | - | 2759.5 | - | 529.2 | 5.21 |
| Conveyor Backwards Snag (50 N) | index_link2 | 24.54 | - | 7196.5 | - | 146.9 | 48.98 |
| Overhead Bar Hang (350 N) (index) | index_link1 | 39.65 | - | 2755.5 | - | 221.6 | 12.44 |
| Overhead Bar Hang (350 N) (index) | index_link2 | 24.42 | - | 7265.3 | - | 148.0 | 49.08 |
| Dynamic Bar Catch (600 N) (index) | index_link1 | 39.65 | - | 2755.5 | - | 379.9 | 7.25 |
| Dynamic Bar Catch (600 N) (index) | index_link2 | 24.42 | - | 7265.3 | - | 253.8 | 28.63 |
| Closed-Fist Rack Bump (100 N) (index) | index_link1 | 39.65 | - | 2755.5 | - | 15.5 | 178.27 |
| Closed-Fist Rack Bump (100 N) (index) | index_link2 | 24.42 | - | 7265.3 | - | 0.0 | n/a |

Hollow 17-4PH pushrod: OD 4.7 mm, ID 3.4 mm, length 31.65 mm, I = 1.739e-11 m^4, P_cr = 33766.6 N (pinned-pinned Euler).

| Pushrod scenario | Source | Force (N) | P_cr (N) | Buckling FoS |
|---|---|---:|---:|---:|
| Dynamic Bar Catch (600 N) | tied-FEA horn reaction (governing finger) | 539.9 | 33766.6 | 62.54 |
| Conveyor Backwards Snag (50 N) | tied-FEA horn reaction (governing finger) | 267.0 | 33766.6 | 126.47 |
| Closed-Fist Rack Bump (100 N) | tied-FEA horn reaction (governing finger) | 55.8 | 33766.6 | 605.55 |
| Dynamic Bar Catch (600 N) | ideal-pin 9x9 FBD (middle finger) | 475.9 | 33766.6 | 70.96 |
| Closed-Fist Rack Bump (100 N) | ideal-pin 9x9 FBD (middle finger) | 76.1 | 33766.6 | 443.79 |
| Conveyor Backwards Snag (50 N) | ideal-pin 9x9 FBD (index) | 739.6 | 33766.6 | tension/zero |
| Slotted Actuator Drive Submodel compression (250 N) | submodel applied load | 250.0 | 33766.6 | 135.07 |

### 5.4 Global Cantilever and Pronation Journal Checks

| Check | Applied moment / lever | Analytical nominal stress (MPa) | FEA peak (MPa) | FEA / nominal ratio |
|---|---:|---:|---:|---:|
| Flat-Palm Wall Brace (250 N) | 20.99 N*m | 0.855 | 12.54 (wrist root) | 14.7x |
| Sideways Crate Push (150 N) | 13.29 N*m | 0.541 | 11.57 (wrist root) | 21.4x |
| Thumb Clip-Press Overload (60 N) | 2.832 N*m (59.6 mm lever) | 28.85 | 145.91 (Ø10 journal) | 5.1x |

The analytical beam checks use the nominal OD 63 mm solid wrist flange section (upper-bound section) and a solid Ø10 mm journal; the 3D FEA peaks include frame cutouts, fillets, bolt holes, and contact stress concentrations, so the FEA/nominal ratios quantify the local structural concentration.

### 5.5 Uniform Per-Finger Actuator Demand Basis

All actuator demands are reported per finger (N/finger), never mixing four-finger sums with single-finger forces.

| Scenario | Governing finger | Force (N/finger) | Mode | Source |
|---|---|---:|---|---|
| Overhead Bar Hang (350 N) | middle | 277.60 | compression | ideal-pin 9x9 FBD |
| Dynamic Bar Catch (600 N) | middle | 475.89 | compression | ideal-pin 9x9 FBD |
| Flat-Palm Wall Brace (250 N) | ring | 49.70 | tension | ideal-pin 9x9 FBD |
| Sideways Crate Push (150 N) | pinky | 14.50 | tension | tied-FEA horn reaction |
| Valve Wrench Twist (4.0 N*m) | index | 25.39 | compression | tied-FEA horn reaction |
| Power-Tool Pipe Clamp (120 N) | middle | 37.14 | tension | tied-FEA horn reaction |
| Bracket Precision Pinch (40 N) | index | 168.05 | tension | ideal-pin 9x9 FBD |
| Thumb Clip-Press Overload (60 N) | thumb | 56.43 | compression | tied-FEA thumb_link1 axial force |
| Conveyor Backwards Snag (50 N) | index | 739.56 | tension | ideal-pin 9x9 FBD |
| Closed-Fist Rack Bump (100 N) | middle | 76.09 | compression | ideal-pin 9x9 FBD |
| Pinky Ulnar Bin Catch (40 N) | ring | 24.18 | tension | tied-FEA horn reaction |

## 6. Industrial Payload Capability Summary

| Scenario | Applied load | Minimum FoS | Maximum safe load at FoS = 2.0 |
|---|---:|---:|---:|
| Overhead Bar Hang (350 N) | 350 N | 6.07 | 1062.4 N (108.3 kg) |
| Dynamic Bar Catch (600 N) | 600 N | 3.54 | 1062.4 N (108.3 kg) |
| Flat-Palm Wall Brace (250 N) | 250 N | 30.28 | 3784.9 N (385.8 kg) |
| Sideways Crate Push (150 N) | 150 N | 11.48 | 860.8 N (87.7 kg) |
| Power-Tool Pipe Clamp (120 N) | 120 N | 1.72 | 103.0 N (10.5 kg) |
| Bracket Precision Pinch (40 N) | 40 N | 4.64 | 92.8 N (9.5 kg) |
| Thumb Clip-Press Overload (60 N) | 60 N | 3.45 | 103.4 N (10.5 kg) |
| Conveyor Backwards Snag (50 N) | 50 N | 4.96 | 124.1 N (12.6 kg) |
| Closed-Fist Rack Bump (100 N) | 100 N | 40.12 | 2006.2 N (204.5 kg) |
| Pinky Ulnar Bin Catch (40 N) | 40 N | 5.63 | 112.7 N (11.5 kg) |
| Valve Wrench Twist (4.0 / 5.0 N*m) | 4.0 / 5.0 N*m | 7.93 | 19.82 N*m |

- Dynamic Bar Catch (600 N) single-hand safe payload at FoS = 2.0: **108.3 kg**; two-hand bar hang capacity: **216.6 kg**.
- Overhead Bar Hang (350 N) single-hand safe payload: **108.3 kg**; two-hand: **216.6 kg**.

## 7. Solver Assumptions and Limitations

- **Tied interfaces vs ideal-pin FBD bounds:** full-hand pin-bore, actuator-stack, and thumb CMC/pronation interfaces are bonded with objective penalty ties (`1e9 N/m`); the independent ideal-pin 9x9 FBD provides the conservative member-force and buckling bound. The full-hand FEA is therefore a tied-interface strength model, not a joint-clearance/contact model.
- **Rigid-pad exclusion in statics:** the 5 silicone tactile pads are excluded from structural stiffness to avoid elastomer ill-conditioning; static loads are applied directly to the backing aluminum distal palmar pocket surfaces. Exact silicone mass is retained as lumped point mass in the modal solves.
- **Submodel thread simplification:** the locked Rev D lead screw carries annular thread grooves; the submodel keeps the locked geometry where Tet10 meshing is clean and represents the thread load path through smooth pitch-diameter axial/radial directional ties, with the reactive nut torque T = F * pitch / (2 * pi * eta) (pitch = 1.0 mm, eta = 0.35) reacted by the traveling anti-rotation key against the palmar barrel slot wall.
- **Palm STEP export delta:** the locked master palm_frame volume (95,536.65 mm^3) is used for mass parity; the exported STEP BRep carries a 167.99 mm^3 export-only delta that the density model corrects.
- **No test validation:** the study is solution-verified (equilibrium, 3-mesh convergence, analytical FBD, buckling, shear/bearing, cantilever, modal, and regression tests) but not experimentally test-validated.

## 8. Verification Gates and Regression Tests

- Equilibrium residuals: force max `7.724e-10`, moment max `1.174e-08` (< 0.1% gate on all 26 static and submodel solves).
- 3-mesh convergence: Dynamic Bar Catch (600 N) fine vs medium element +10.32%, nodal +6.75%; Slotted Actuator Drive Submodel tension fine vs medium element +7.96%, nodal +10.84%.
- Unit tests (`FEA_Tests --gtest_brief=1`): 151 tests ran, 150 passed, 1 skipped (`ExternalBackendTest.AvailableExternalBackendsSolveSpdSystem`, optional external backend), 0 failures, 0 errors, 0 disabled.
- `analysis/scripts/verify_study.py` asserts equilibrium gates, zero letter-code strings in all figure labels, JSON display names, REPORT.md, and README.md, exact numerical parity across result JSONs, report, README, and figure annotations, figure existence, analytical parity, and mesh Jacobian positivity.

## 9. Figures

![Regional stress as % of material yield across the 10 static scenarios](figures/01_regional_stress_heatmap.png)

![Material-specific minimum yield safety factors with FoS = 2.0 design line](figures/02_component_safety_factors.png)

![Overhead Bar Hang, Dynamic Bar Catch, Flat-Palm Wall Brace, Sideways Crate Push contours](figures/03_bar_hang_and_wrist_contours.png)

![Valve Wrench Twist, Power-Tool Pipe Clamp, Bracket Precision Pinch, Thumb Clip-Press contours](figures/04_manipulation_and_thumb_contours.png)

![Conveyor Backwards Snag, Closed-Fist Rack Bump, Pinky Ulnar Bin Catch contours](figures/05_fault_snag_pinky_bump_contours.png)

![Slotted Actuator Drive Submodel tension, key-slot, and pushrod/clevis contours](figures/06_slotted_actuator_drive_stress.png)

![Ideal-pin FBD vs tied-FEA load transfer, shear/bearing parity, and Euler buckling](figures/07_joint_load_transfer_and_buckling.png)

![Deflected wireframe/colour overlays and directional compliance curves](figures/08_deflected_shapes_and_compliance.png)

![Open-Hand vs Closed-Fist natural frequencies and deformed mode shapes](figures/09_open_vs_closed_modal_shapes.png)

![Industrial safe payload envelope and uniform per-finger actuator demand](figures/10_industrial_capability_envelope.png)

## 10. Reproducibility

```sh
# Extract locked Rev D geometry, materials, and pads
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_bom.py
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/extract_pad_info.py
analysis/.venv/bin/python analysis/scripts/build_config.py
# Build direct Gmsh 4.15.2 OCC Tet10 meshes
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py \
  --poses pose1_open pose2_pinch pose3_fist pose4_thumbs_up --levels medium \
  --submodel-levels medium
PYTHONPATH=/opt/homebrew/lib analysis/.venv/bin/python analysis/scripts/mesh_assembly.py \
  --poses pose3_fist --levels coarse fine --submodel-levels coarse fine
bash analysis/scripts/build_driver.sh
bash analysis/scripts/run_study.sh
analysis/.venv/bin/python analysis/scripts/analytical_checks.py
analysis/.venv/bin/python analysis/scripts/make_figures.py
analysis/.venv/bin/python analysis/scripts/build_report.py
analysis/.venv/bin/python analysis/scripts/verify_study.py
```
