# Humanoid Dexterous Hand (V2 Rebuild, Three Pose Release)

A right-handed five-finger dexterous hand modeled as a locked 46-body solid in SolidCraft. Four driven fingers with four-bar linkages pair with a palmar-base thumb carried on a fifth compact ball-joint actuator, all mounted to a parametric palm with a wrist flange interface. This project covers the CAD build, three verified pose parameter states, interference and recompute verification, 3D screenshots, and STEP exports for each pose. No 2D engineering drawings were produced for this release.

<p align="center">
  <img src="https://img.shields.io/badge/SolidCraft-3D_CAD-2F6FEB?style=flat-square" />
  <img src="https://img.shields.io/badge/STEP_AP214-Export-EA580C?style=flat-square" />
  <img src="https://img.shields.io/badge/Solid_Bodies-46-1F883D?style=flat-square" />
  <img src="https://img.shields.io/badge/Pose_States-3-8250DF?style=flat-square" />
  <img src="https://img.shields.io/badge/Interference-0_Passes-B70ED7?style=flat-square" />
</p>

---

## Demo

<p align="center">
  <img src="screenshots/hand_pose1_open/hand_pose1_palmar_iso.png" alt="Pose 1 open palmar isometric view of the humanoid hand" width="100%"/>
</p>

<p align="center"><em>Pose 1 open, palmar isometric: wrist flange, palm frame with lower actuator rail, four fingers, and palmar-base thumb</em></p>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/hand_pose1_dorsal_iso.png" alt="Pose 1 open dorsal isometric view" width="100%"/>
      <br/>
      <em>Pose 1 Open, Dorsal Isometric</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/hand_pose1_side_yz.png" alt="Pose 1 open side view" width="100%"/>
      <br/>
      <em>Pose 1 Open, Side View</em>
    </td>
  </tr>
</table>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose2_pinch/hand_pose2_palmar_iso.png" alt="Pose 2 pinch palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 2 Pinch, Palmar Isometric</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose3_grasp/hand_pose3_palmar_iso.png" alt="Pose 3 grasp palmar isometric view" width="100%"/>
      <br/>
      <em>Pose 3 Grasp, Palmar Isometric</em>
    </td>
  </tr>
</table>

---

## Project Summary

The hand is a right-hand assembly in millimeters and degrees with the origin at the wrist flange bottom (Z = 0), +Z distal toward the fingertips, +Y palmar, and +X ulnar. The wrist interface is a flange with a 63 mm outside diameter, a 50 mm bolt circle, 6.5 mm bolt holes, a 16 mm bore, and a 10 mm flange thickness. The palm frame measures 88 mm wide, 28 mm thick, and 96 mm high, and it carries an integral lower actuator rail with clevis ears and flush pins for actuators 1 through 4, plus a thenar relief and a CMC counterbore for the thumb.

The four fingers sit on a 19.5 mm pitch (MCP X positions -29.25, -9.75, +9.75, +29.25 mm with MCP Z heights 92, 96, 93, 86 mm). Each finger is 14 mm wide with base phalanx lengths of 44, 28, and 24 mm scaled per finger (index 0.94, middle 1.00, ring 0.95, pinky 0.78). Motion passes through four-bar linkages (link1 and link2 per finger) with 3 mm pins and 0.25 mm joint clearance, and the linkage bars are 2.2 mm thick and 5.5 mm wide.

The thumb rides on a palmar-base kinematic set: the pad frame sits at d = (-14.7, 14.14, 10.25) mm relative to the CMC center C = (-44, 6, 36) mm with Euler angles (7.33, 12.46, -41.84) deg, a 48 deg pad tilt, and a pad local center at Y 6.55 and Z 12.13 mm. The CMC yoke runs on the palm CMC axis at beta 44.8 deg, and thumb link1 carries a -6.9 mm x offset. Actuator 5 is a compact barrel (6.8 mm diameter, 8 mm long) on a vertical ball-joint post at (-11.25, -9.5, 24) mm; its 4 mm pushrod ends in a ball socket driving the CMC yoke horn ball at (-37.5, 18.92, 33.03) mm, and the barrel stays internal to the lower bay behind a dynamic palm clearance slot.

The design lives in a single master file, `dexterous_hand_master.sc`, saved at pose 1 (open). Poses 2 (pinch) and 3 (grasp) are parameter states of the same master rather than separate variant files (see `variants/README.md`). The verified solid has 46 closed bodies with 0 interferences in each of the three poses, and the SolidCraft timeline recomputes with no errors. The full parameter table, pose evidence, and known deviations are documented in `docs/pose_comparison.md`, with the design rationale in `docs/decisions.md`.

---

## Pose Comparison

| Parameter | Pose 1: hand_pose1_open | Pose 2: hand_pose2_pinch | Pose 3: hand_pose3_grasp |
|-----------|-------------------------|--------------------------|--------------------------|
| index_curl_deg | 5 | 74.5 | 60 |
| middle_curl_deg | 5 | 20 | 60 |
| ring_curl_deg | 5 | 30 | 60 |
| pinky_curl_deg | 5 | 40 | 60 |
| thumb_opp_deg | 15 | 70 | 65 |
| thumb_curl_deg | 5 | 30 | 50 |
| Thumb to index pad gap | n/a (open) | about 4.0 mm | n/a |
| Thumb and index pad normals | n/a (open) | within about 1 deg | n/a |
| Thumb clearance to index and middle bodies | n/a (open) | n/a | about 6.5 mm |
| Solid bodies | 46 | 46 | 46 |
| Interference overlaps | 0 | 0 | 0 |
| STEP export | exports/hand_pose1_open/hand_pose1_open.step (about 4.26 MB) | exports/hand_pose2_pinch/hand_pose2_pinch.step (about 4.47 MB) | exports/hand_pose3_grasp/hand_pose3_grasp.step (about 4.44 MB) |

---

## Component Gallery

<table>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose1_open/index_linkage_tactile_closeup.png" alt="Closeup of the index four-bar linkage and tactile pad" width="100%"/>
      <br/>
      <em>Index Four-Bar Linkage and Tactile Pad Closeup</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose2_pinch/hand_pose2_side_yz.png" alt="Pose 2 pinch side view" width="100%"/>
      <br/>
      <em>Pose 2 Pinch, Side View</em>
    </td>
  </tr>
</table>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose2_pinch/hand_pose2_dorsal_iso.png" alt="Pose 2 pinch dorsal isometric view" width="100%"/>
      <br/>
      <em>Pose 2 Pinch, Dorsal Isometric</em>
    </td>
    <td width="50%" align="center">
      <img src="screenshots/hand_pose3_grasp/hand_pose3_dorsal_iso.png" alt="Pose 3 grasp dorsal isometric view" width="100%"/>
      <br/>
      <em>Pose 3 Grasp, Dorsal Isometric</em>
    </td>
  </tr>
</table>

<p align="center">
  <img src="screenshots/hand_pose3_grasp/hand_pose3_side_yz.png" alt="Pose 3 grasp side view showing thumb wrap" width="100%"/>
  <br/>
  <em>Pose 3 Grasp, Side View: thumb wraps in front of the curled index and middle fingers</em>
</p>

---

## Materials

Material assignments are the SolidCraft material labels applied to each named body group. No masses are claimed because no density-based mass evaluation was run for this release.

| Material | Assigned Components | Finish |
|----------|---------------------|--------|
| Al 7075-T6 | palm_frame, thumb_proximal, thumb_distal, and the proximal, middle, and distal phalanges of all four fingers | Satin |
| Anodized 7075 Dark Gray | thumb_link1, thumb_cmc_yoke, actuator_5_barrel, the link1 and link2 bars of all four fingers, and the actuator_1 through actuator_4 barrels | Dark gray anodize |
| 17-4PH Steel | thumb_pins, actuator_pins, actuator_5_rod, all finger pins, and the actuator_1 through actuator_4 rods | As modeled |
| Silicone Elastomer | thumb_pad and the tactile pads of all four fingers | As modeled |

---

## Verification

All checks below were run through the SolidCraft MCP inspection tools against the saved master and each pose state.

| Check | Result |
|-------|--------|
| Solid body count (each pose) | 46 closed bodies |
| All bodies closed | Pass |
| Interference scan (SolidCraft inspect.interference) | 0 overlaps in each of the 3 poses |
| Timeline recompute | No errors |
| Pose 1 open parameter set | all finger curls 5 deg, thumb_opp_deg 15, thumb_curl_deg 5 |
| Pose 2 pinch evidence | thumb and index pads face each other, about 4.0 mm pad gap, normals within about 1 deg |
| Pose 3 grasp evidence | thumb wraps in front of curled index and middle, about 6.5 mm clearance to those finger bodies |
| Coordinate frame | mm and deg, Z = 0 wrist flange bottom, +Z distal, +Y palmar, +X ulnar |
| STEP exports | 3 files at about 4.26, 4.47, and 4.44 MB |
| Renders | 1600 x 1200 PNG per pose (palmar, dorsal, side) plus index_linkage_tactile_closeup.png |
| 2D engineering drawings | Not produced for this release |

### Known Deviations

- The V1 style R3 pocket fillets, R4 fingertip domes, and 0.8 mm chamfers were not applied to the rebuilt geometry because of recompute stability risk.
- The palm thenar relief and the dynamic cut pockets remain sharp edged as a direct consequence of the omission above.
- No 2D engineering drawings were produced; the deliverables are the STEP exports, the screenshots, and the parametric master.

---

## Tech Stack

| Tool | Purpose |
|------|---------|
| SolidCraft | Parametric solid modeling, pose parameter states, interference scan, screenshot and STEP export |
| Python 3 with numpy and scipy | Generator scripts for command batches, kinematics studies, and pose search helpers |
| Bash | scripts/rebuild_all.sh to regenerate the JSON command batches |
| STEP AP214 | Neutral solid export for each pose |
| PNG 1600 x 1200 | Portfolio screenshots per pose |

---

## Project Structure

```text
humanoid-hand/
├── AGENTS.md
├── README.md
├── dexterous_hand_master.sc
├── audit/
│   └── verification.json
├── build/
│   ├── build_eval.json
│   └── gt_wing_master_clean_backup.sc   (legacy unrelated backup)
├── docs/
│   ├── decisions.md
│   └── pose_comparison.md
├── exports/
│   ├── hand_pose1_open/hand_pose1_open.step
│   ├── hand_pose2_pinch/hand_pose2_pinch.step
│   └── hand_pose3_grasp/hand_pose3_grasp.step
├── screenshots/
│   ├── hand_pose1_open/   (palmar, dorsal, side, index_linkage_tactile_closeup)
│   ├── hand_pose2_pinch/  (palmar, dorsal, side)
│   └── hand_pose3_grasp/  (palmar, dorsal, side)
├── scripts/
│   ├── rebuild_all.sh
│   ├── params_gen.py, v2_params_gen.py, finger_gen.py, v2_finger_gen.py
│   ├── thumb_gen.py, thumb_params_gen.py, v2_thumb_gen.py, v2_thumb_params_gen.py
│   ├── v2_thumb_build.py, v3_thumb_build.py, v2_act5_build.py, thumb_geom.py
│   └── thumb_study.py, finger_kin.py, palmar_search.py, act5_scan*.py, pose2_search.py, pose3_tune.py
└── variants/
    └── README.md
```

---

## Reproducing the Batches

The generator scripts in `scripts/` write SolidCraft JSON command batches into the SolidCraft session temp folder that is embedded in each script. Applying those batches to `dexterous_hand_master.sc` requires the SolidCraft MCP tools, so running the script below alone does not modify the master design.

| Script | Purpose |
|--------|---------|
| `scripts/rebuild_all.sh` | Runs the no-argument generators and the staged thumb and actuator builders, then validates the JSON outputs |
| `scripts/v2_params_gen.py` | Generates the palm and frame parameter command batch |
| `scripts/v2_finger_gen.py` | Generates the per-finger geometry batches for index, middle, ring, and pinky |
| `scripts/v2_thumb_build.py` | Generates the staged thumb batches (params, yoke, prox, dist, link1, pins, act5) |
| `scripts/v3_thumb_build.py` | Generates the V3 thumb batches including the dynamic clearance stage |
| `scripts/v2_act5_build.py` | Generates the actuator 5 batches (params, horn, act5, carve) |
| `scripts/pose2_search.py`, `scripts/pose3_tune.py` | Analysis helpers used to tune the pinch and grasp parameter sets |

```bash
bash scripts/rebuild_all.sh
python3 -m json.tool audit/verification.json > /dev/null
python3 -m json.tool build/build_eval.json > /dev/null
```

---

## Documentation

| Document | Contents |
|----------|----------|
| `docs/pose_comparison.md` | Pose parameter table, pinch and grasp evidence, materials, verification, and known deviations |
| `docs/decisions.md` | Key V2 decisions: palmar-base thumb kinematics, compact actuator 5 mount, dynamic palm clearance cuts, and the fillet omission |
| `audit/verification.json` | Machine-readable body counts, pose parameters, interference results, and artifact paths |
| `build/build_eval.json` | Compact measured metrics for the saved master and the three poses |
| `variants/README.md` | Explains that the three poses are parameter states in one master, not separate .sc variants |
| `AGENTS.md` | Quick commands, conventions, project map, and status |
| `README.md` | Project overview, demo screenshots, pose comparison, materials, verification, and references |

---

## References

1. Craig, J.J. *Introduction to Robotics: Mechanics and Modeling*. Pearson, 4th Edition, 2018.
2. Siciliano, B., Sciavicco, L., Villani, L., Oriolo, G. *Robotics: Modelling, Planning and Control*. Springer, 2009.

## Repair pass (2026-12-17)

- Bodies: 44 (was 46). Deleted actuator_5_rod, actuator_5_barrel, thumb_cmc_yoke, thumb_link1 and their dependent features (43 features). Added thumb_cmc_housing (14 x 22 cylinder on the radial wall at (-46,-6,74), axis -X), an integrated palm boss (joined, feature 604) and a single-eye clevis yoke with CMC rotor and routed arm (features 605-634).
- Palm: side-window oval cuts (features 6 and 8) suppressed so both side walls are continuous solid columns; the breached rims (0.80 mm at X -36, breakout at X +37 and -40) are gone. Palm volume 77591.84 -> 87539.69 mm3.
- Finishing: R4.5 tip fillets on all five distal phalanges (610-614); 0.8 mm longitudinal chamfers surviving on 8 of 14 phalanges; the others were removed (kernel limit or pose-fragile).
- Verification: 0 interference in all 3 poses, 0 feature errors, thumb-to-palm yoke clearance 0.114 mm, thumb_proximal clearance 3.37 mm (pose 1).
- Known deviations: thumb tip fillet on two long edges only (kernel rejects the full loop); 6 phalanges without chamfer; proud pin flush not performed; render lighting unchanged.
