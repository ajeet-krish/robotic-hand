# Humanoid Dexterous Hand (SolidCraft CAD)

## Quick Commands

There is no local build system. Model work happens in SolidCraft through the MCP tools.
- Master design: dexterous_hand_master.sc (pose 1 open).
- STEP exports: hand_pose1_open.step, hand_pose2_pinch.step, hand_pose3_grasp.step.
- Renders: 1600x1200 PNG per pose (palmar, dorsal, side) plus index_linkage_tactile_closeup.png.

## Conventions

- Units mm and deg. Right-hand frame: Z=0 wrist flange bottom, +Z distal, +Y palmar, +X ulnar.
- Named parameters live in the model (wrist_flange_od 63, palm_width 88, finger_pitch_x 19.5, pin_d 3, etc.).
- No em dashes or double hyphens in documents.
- Pose parameter sets:
  - Pose 1 open: all finger curls 5 deg, thumb_opp_deg 15, thumb_curl_deg 5.
  - Pose 2 pinch: index_curl_deg 74.5, middle 20, ring 30, pinky 40, thumb_opp_deg 70, thumb_curl_deg 30.
  - Pose 3 grasp: all finger curls 60 deg, thumb_opp_deg 65, thumb_curl_deg 50.

## Project Map

- dexterous_hand_master.sc: SolidCraft master (parametric, pose 1 saved).
- hand_pose*.step, *.png: exported deliverables.
- scripts/: generator and analysis helpers for the V2 rebuild (thumb kinematics, finger kinematics, actuator_5 search, thumb builders).
- backups/: legacy gt_wing backup.

## Design Notes (V2 rebuild)

- Palm: smooth spline frame, wrist flange, lower actuator rail with clevis ears and pedestals, thenar relief, CMC counterbore, dynamic clearance cuts referenced to current-pose bodies.
- Thumb: palmar-base kinematic set (d = (-14.7, 14.14, 10.25), euler (7.33, 12.46, -41.84)), pad tilt 48 deg, pad local center (6.55, 12.13); CMC yoke on axis beta 44.8 deg.
- Actuator 5: compact barrel (dia 6.8, len 8) on a vertical ball-joint post at (-11.25, -9.5, 24) driving a ball horn at (-37.5, 18.92, 33.03); internal to the lower bay with a dynamic palm clearance slot.
- Four-bar linkages: link1 and link2 per finger, thumb link1; link1 x-offset -6.9 mm (thumb).
- Materials: Al 7075-T6 Satin (palm, phalanges), Anodized 7075 Dark Gray (linkages, yokes, barrels), 17-4PH Steel (pins, pushrods), Silicone Elastomer (tactile pads).

## Status

| Phase | Description | Status |
|-------|-------------|--------|
| 1 | Palm frame, actuators 1-4, four fingers with linkages | Complete |
| 2 | V2 thumb rebuild (palmar base), compact actuator_5 with ball-joint mount | Complete |
| 3 | Pose 1/2/3 kinematic tuning, zero interference checks, materials, renders, STEP exports | Complete |

## Deep Docs

- docs/architecture.md, docs/decisions.md (not yet written for this repo).
