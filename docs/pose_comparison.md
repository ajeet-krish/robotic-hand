# Pose Comparison

The three releases of the hand are parameter states of the single master `dexterous_hand_master.sc`, saved at pose 1 (open). Poses 2 and 3 were produced by updating the named curl and thumb parameters and letting the dynamic palm clearance cuts re-reference the current pose bodies. Every pose was checked with SolidCraft `inspect.interference` and recompute.

## Pose Parameter Table

| Parameter | Pose 1: hand_pose1_open | Pose 2: hand_pose2_pinch | Pose 3: hand_pose3_grasp |
|-----------|-------------------------|--------------------------|--------------------------|
| index_curl_deg | 5 | 74.5 | 60 |
| middle_curl_deg | 5 | 20 | 60 |
| ring_curl_deg | 5 | 30 | 60 |
| pinky_curl_deg | 5 | 40 | 60 |
| thumb_opp_deg | 15 | 70 | 65 |
| thumb_curl_deg | 5 | 30 | 50 |
| Saved in master | Yes (default state) | No, exported state | No, exported state |

Pose-independent geometry (identical in all three poses):

| Group | Parameters |
|-------|------------|
| Wrist flange | wrist_flange_od 63, wrist_bcd 50, wrist_bolt_d 6.5, wrist_bore_d 16, wrist_flange_t 10 |
| Palm | palm_width 88, palm_thickness 28, palm_height 96 |
| Finger layout | finger_pitch_x 19.5, finger_width 14, MCP X = -29.25, -9.75, +9.75, +29.25, MCP Z = 92, 96, 93, 86 |
| Finger scales | index 0.94, middle 1.00, ring 0.95, pinky 0.78 |
| Phalanx base lengths | prox_len_base 44, mid_len_base 28, dist_len_base 24 |
| Linkages | link_bar_t 2.2, link_bar_w 5.5, pin_d 3, joint_clearance 0.25, thumb link1 x offset -6.9 |
| Thumb kinematics | CMC center C = (-44, 6, 36), d = (-14.7, 14.14, 10.25), Q Euler (7.33, 12.46, -41.84), pad tilt 48 deg, pad local center (Y 6.55, Z 12.13), CMC axis beta 44.8 deg |
| Actuator 5 | barrel dia 6.8 and len 8, post at (-11.25, -9.5, 24), pushrod dia 4, horn ball at (-37.5, 18.92, 33.03) |

## Pinch Evidence (Pose 2)

- index_curl_deg 74.5 with middle 20, ring 30, and pinky 40 folds the index up to the thumb while the other fingers stay partially curled and out of the way.
- thumb_opp_deg 70 and thumb_curl_deg 30 bring the thumb pad around to the index pad.
- The thumb and index pads face each other with about a 4.0 mm pad gap, and their normals align within about 1 deg.
- SolidCraft `inspect.interference` reports 0 overlaps for this pose state.

## Grasp Evidence (Pose 3)

- All four finger curls are 60 deg with thumb_opp_deg 65 and thumb_curl_deg 50, closing the hand into a power grasp.
- The thumb wraps in front of the curled index and middle fingers with about 6.5 mm clearance to those finger bodies.
- SolidCraft `inspect.interference` reports 0 overlaps for this pose state.

## Materials

| Material | Assigned Components | Finish |
|----------|---------------------|--------|
| Al 7075-T6 | palm_frame, thumb_proximal, thumb_distal, and the proximal, middle, and distal phalanges of all four fingers | Satin |
| Anodized 7075 Dark Gray | thumb_link1, thumb_cmc_yoke, actuator_5_barrel, the link1 and link2 bars of all four fingers, and the actuator_1 through actuator_4 barrels | Dark gray anodize |
| 17-4PH Steel | thumb_pins, actuator_pins, actuator_5_rod, all finger pins, and the actuator_1 through actuator_4 rods | As modeled |
| Silicone Elastomer | thumb_pad and the tactile pads of all four fingers | As modeled |

## Verification

| Check | Result |
|-------|--------|
| Solid body count (each pose) | 46 closed bodies |
| All bodies closed | Pass |
| Interference scan (SolidCraft inspect.interference) | 0 overlaps in each of the 3 poses |
| Timeline recompute | No errors |
| Coordinate frame | mm and deg, Z = 0 wrist flange bottom, +Z distal, +Y palmar, +X ulnar |
| Pose 1 open | all finger curls 5 deg, thumb_opp_deg 15, thumb_curl_deg 5 |
| Pose 2 pinch | about 4.0 mm pad gap, pad normals within about 1 deg |
| Pose 3 grasp | about 6.5 mm thumb clearance to index and middle finger bodies |
| STEP exports | exports/hand_pose1_open/hand_pose1_open.step about 4.26 MB, exports/hand_pose2_pinch/hand_pose2_pinch.step about 4.47 MB, exports/hand_pose3_grasp/hand_pose3_grasp.step about 4.44 MB |
| Renders | 1600 x 1200 PNG per pose (palmar, dorsal, side) plus index_linkage_tactile_closeup.png in screenshots/hand_pose1_open/ |
| 2D engineering drawings | Not produced for this release |

## Known Deviations

- The V1 style R3 pocket fillets, R4 fingertip domes, and 0.8 mm chamfers were not applied to the rebuilt geometry because of recompute stability risk.
- The palm thenar relief and the dynamic cut pockets therefore remain sharp edged.
- No 2D engineering drawings were produced. The deliverables are the three STEP exports, the screenshots, and the parametric master.
- `build/gt_wing_master_clean_backup.sc` is a legacy backup from earlier, unrelated work and is not part of this design.

## Repair pass (2026-12-17)

- Bodies: 44 (was 46). Deleted actuator_5_rod, actuator_5_barrel, thumb_cmc_yoke, thumb_link1 and their dependent features (43 features). Added thumb_cmc_housing (14 x 22 cylinder on the radial wall at (-46,-6,74), axis -X), an integrated palm boss (joined, feature 604) and a single-eye clevis yoke with CMC rotor and routed arm (features 605-634).
- Palm: side-window oval cuts (features 6 and 8) suppressed so both side walls are continuous solid columns; the breached rims (0.80 mm at X -36, breakout at X +37 and -40) are gone. Palm volume 77591.84 -> 87539.69 mm3.
- Finishing: R4.5 tip fillets on all five distal phalanges (610-614); 0.8 mm longitudinal chamfers surviving on 8 of 14 phalanges; the others were removed (kernel limit or pose-fragile).
- Verification: 0 interference in all 3 poses, 0 feature errors, thumb-to-palm yoke clearance 0.114 mm, thumb_proximal clearance 3.37 mm (pose 1).
- Known deviations: thumb tip fillet on two long edges only (kernel rejects the full loop); 6 phalanges without chamfer; proud pin flush not performed; render lighting unchanged.
