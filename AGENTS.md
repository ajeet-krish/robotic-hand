# Humanoid Dexterous Hand (SolidCraft CAD)

## Quick Commands

There is no local build system. Model work happens in SolidCraft through the MCP tools.
- Master design: dexterous_hand_master.sc at repo root (pose 1 open saved).
- Regenerate command batches: `bash scripts/rebuild_all.sh` (applying them still requires the SolidCraft MCP tools).
- STEP exports: exports/hand_pose1_open/, exports/hand_pose2_pinch/, exports/hand_pose3_grasp/.
- Renders: screenshots/<pose>/, 1600x1200 PNG (palmar, dorsal, side) plus index_linkage_tactile_closeup.png.
- JSON checks: `python3 -m json.tool audit/verification.json > /dev/null` and `python3 -m json.tool build/build_eval.json > /dev/null`.

## Conventions

- Units mm and deg. Right-hand frame: Z=0 wrist flange bottom, +Z distal, +Y palmar, +X ulnar.
- Named parameters live in the model (wrist_flange_od 63, palm_width 88, finger_pitch_x 19.5, pin_d 3, etc.).
- No em dashes or double hyphens in documents.
- Pose parameter sets:
  - Pose 1 open: all finger curls 5 deg, thumb_opp_deg 15, thumb_curl_deg 5.
  - Pose 2 pinch: index_curl_deg 74.5, middle 20, ring 30, pinky 40, thumb_opp_deg 70, thumb_curl_deg 30.
  - Pose 3 grasp: all finger curls 60 deg, thumb_opp_deg 65, thumb_curl_deg 50.

## Project Map

- README.md: portfolio overview with Demo screenshots, pose comparison table, materials, and verification.
- dexterous_hand_master.sc: SolidCraft master (parametric, V2 rebuild, pose 1 saved).
- docs/pose_comparison.md: pose parameter table, pinch and grasp evidence, materials, verification, known deviations.
- docs/decisions.md: V2 decisions (palmar-base thumb kinematics, compact actuator 5 mount, dynamic clearance cuts, fillet omission).
- audit/verification.json: machine-readable body counts, pose parameters, interference results, and artifact paths.
- build/build_eval.json: compact measured metrics for the master and the three poses.
- build/gt_wing_master_clean_backup.sc: legacy backup from unrelated earlier work, not part of this design.
- exports/<pose>/: STEP export per pose (about 4.26, 4.47, 4.44 MB).
- screenshots/<pose>/: 1600x1200 renders per pose.
- scripts/: generator and analysis helpers plus rebuild_all.sh (thumb kinematics, finger kinematics, actuator 5 search).
- variants/README.md: the three poses are parameter states in one master, not separate .sc variants.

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

- README.md: project overview, Demo screenshots, pose comparison, materials, verification, references.
- docs/pose_comparison.md: pose parameters, pinch and grasp evidence, materials, verification, deviations.
- docs/decisions.md: key V2 design decisions with rationale and consequences.
- audit/verification.json and build/build_eval.json: machine-readable verification and measured metrics.
- variants/README.md: pose strategy (one master, three parameter states) and the legacy build backup note.

## Repair pass 2026-12-17

- 44 bodies, 0 interference in 3 poses, 0 feature errors.
- Repair details in docs/decisions.md section 7 and audit/repair_progress.json.

## Finite element analysis

Use CrucibleFEA for FEA jobs. The CLI is installed at `~/.local/bin/crucible`.
Read `/Users/ajeet/Projects/crucible-fea/SKILL.md` and
`/Users/ajeet/Projects/crucible-fea/docs/agent-usage.md` before running
simulations. Product repo: https://github.com/ajeet-krish/crucible-fea

Workflow: `capabilities` -> `inspect <mesh>` -> write a schema v1 `job.json`
(SI units only) -> `validate` -> `plan` -> `run` -> `result <run_dir> --summary`
-> `report <run_dir>`. Check `verdict` before relaying any number. Exit code 8
with `verification_failed` means no verified claim; read
`result.json.verification.checks` and apply the remedies.
Do not read solver source or logs to invent job fields; use the schema,
`capabilities` and available physical set names from `inspect`.
