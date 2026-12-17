# V2 Design Decisions

This note records the key decisions behind the V2 rebuild of `dexterous_hand_master.sc`. The verified outcome is 46 closed bodies with 0 interferences in each of the three poses and a timeline that recomputes with no errors.

## 1. Palmar-Base Thumb Kinematics

The V1 thumb geometry was replaced with a palmar-base kinematic set so that opposition is driven from a single well-defined frame instead of stacked ad hoc transforms.

- The pad frame sits at d = (-14.7, 14.14, 10.25) mm relative to the CMC center C = (-44, 6, 36) mm with Euler angles Q = (7.33, 12.46, -41.84) deg.
- The pad tilt is 48 deg with the pad local center at Y 6.55 and Z 12.13 mm, which is what lets the pad normals meet the index pad within about 1 deg in the pinch pose.
- The CMC yoke runs on the palm CMC axis at beta 44.8 deg, so thumb opposition rotates the whole chain about one consistent axis.
- Thumb link1 carries a -6.9 mm x offset to keep the four-bar plane clear of the thenar bulk.

Consequence: one parameter set (thumb_opp_deg, thumb_curl_deg) drives the thumb through open, pinch, and grasp, and the pinch gap lands at about 4.0 mm without per-pose geometry edits.

## 2. Compact Actuator 5 Ball-Joint Mount

The thumb needed a fifth actuator that fits inside the palm rather than on top of it.

- The actuator 5 barrel is a compact 6.8 mm diameter, 8 mm long cylinder on a vertical ball-joint post at (-11.25, -9.5, 24) mm.
- A 4 mm pushrod ends in a ball socket that drives the CMC yoke horn ball at (-37.5, 18.92, 33.03) mm. The ball joint absorbs the changing line of action as the thumb sweeps through opposition.
- The barrel stays internal to the lower bay, behind a dynamic palm clearance slot, so nothing protrudes from the palmar silhouette.
- Actuators 1 through 4 remain on the integral lower rail with clevis ears and flush pins, unchanged in layout from the V1 architecture.

Consequence: five actuators, all contained within the palm envelope, with the thumb actuation path fully enclosed.

## 3. Dynamic Palm Clearance Cuts

The lower bay and thenar region are crowded in every pose, and a fixed cut would either waste material or collide with the thumb chain in a pose it was not sized for.

- The palm clearance cuts and cut pockets are referenced to the current-pose bodies instead of fixed coordinates, so the cut follows the thumb chain when the pose parameters change.
- Each pose was re-checked with SolidCraft `inspect.interference` after the cuts re-referenced, and each pose reports 0 overlaps.
- The cuts are boolean operations in the timeline, which keeps them stable across pose recomputes.

Consequence: the same palm solid serves all three poses with no pose-specific variants, at the cost of cut edges that move when the pose changes.

## 4. Omission of Fillets and Chamfers

The V1 style finishing features were deliberately left off the rebuilt geometry.

- R3 pocket fillets, R4 fingertip domes, and 0.8 mm chamfers were not applied because adding fillet and chamfer features across 46 bodies raised recompute stability risk on the dynamic cuts.
- The palm thenar relief and the dynamic cut pockets therefore remain sharp edged. This is a known, documented deviation rather than an oversight.
- Finishing features can be revisited as a separate pass once the pose states are frozen, because timeline features can be appended without changing the kinematic parameters.

Consequence: a robust parametric model that recomputes cleanly, traded against cosmetic edge breaks. The trade is recorded in `docs/pose_comparison.md` under known deviations.

## 5. One Master, Three Parameter States

The repository does not carry separate .sc variant files for the three poses.

- Pose 1 (open) is the saved state of `dexterous_hand_master.sc`; poses 2 (pinch) and 3 (grasp) are named parameter states of the same master.
- Pose changes go through the named curl and thumb parameters, and the dynamic cuts follow automatically.
- Each pose still ships its own STEP export under `exports/` and its own renders under `screenshots/`, so downstream consumers see three independent deliverables.

Consequence: no variant drift between pose files, and a single timeline to maintain. See `variants/README.md` for the full explanation.

## 6. Four-Bar Finger Linkages

- Each finger runs link1 and link2 bars at 2.2 mm thickness and 5.5 mm width on 3 mm pins with 0.25 mm joint clearance, so the linkage is manufacturable and free of overconstraint in the model.
- Finger scale factors (index 0.94, middle 1.00, ring 0.95, pinky 0.78) applied to base phalanx lengths of 44, 28, and 24 mm produce a natural size cascade from index to pinky while sharing one linkage definition.
- The index linkage and tactile pad are the documented closeup in `screenshots/hand_pose1_open/index_linkage_tactile_closeup.png`.

Consequence: one parametric finger generator serves all four fingers, with per-finger scale and mirror sign as the only differences.

## 7. Repair pass (2026-12-17)


- Bodies: 44 (was 46). Deleted actuator_5_rod, actuator_5_barrel, thumb_cmc_yoke, thumb_link1 and their dependent features (43 features). Added thumb_cmc_housing (14 x 22 cylinder on the radial wall at (-46,-6,74), axis -X), an integrated palm boss (joined, feature 604) and a single-eye clevis yoke with CMC rotor and routed arm (features 605-634).
- Palm: side-window oval cuts (features 6 and 8) suppressed so both side walls are continuous solid columns; the breached rims (0.80 mm at X -36, breakout at X +37 and -40) are gone. Palm volume 77591.84 -> 87539.69 mm3.
- Finishing: R4.5 tip fillets on all five distal phalanges (610-614); 0.8 mm longitudinal chamfers surviving on 8 of 14 phalanges; the others were removed (kernel limit or pose-fragile).
- Verification: 0 interference in all 3 poses, 0 feature errors, thumb-to-palm yoke clearance 0.114 mm, thumb_proximal clearance 3.37 mm (pose 1).
- Known deviations: thumb tip fillet on two long edges only (kernel rejects the full loop); 6 phalanges without chamfer; proud pin flush not performed; render lighting unchanged.
