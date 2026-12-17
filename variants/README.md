# Variants

This folder holds a note instead of variant geometry, and that is intentional.

The three releases of the hand (pose 1 open, pose 2 pinch, and pose 3 grasp) are parameter states of the single master `dexterous_hand_master.sc` at the repository root. They are not separate `.sc` variant files.

## Why One Master

- The pose differences live entirely in named parameters: the four finger curls plus `thumb_opp_deg` and `thumb_curl_deg`. Nothing else changes between poses.
- The palm clearance cuts are dynamic and re-reference the current pose bodies, so the same palm solid serves all three poses without pose-specific geometry.
- One timeline means one set of features to maintain, and no risk of variant drift between pose files.

## How the Poses Are Realized

| Pose | State | Where it lives |
|------|-------|----------------|
| Pose 1 open | Saved default state of the master | `dexterous_hand_master.sc` |
| Pose 2 pinch | Parameter state, applied then exported | STEP in `exports/hand_pose2_pinch/`, renders in `screenshots/hand_pose2_pinch/` |
| Pose 3 grasp | Parameter state, applied then exported | STEP in `exports/hand_pose3_grasp/`, renders in `screenshots/hand_pose3_grasp/` |

Each pose still ships an independent STEP export and its own 1600 x 1200 renders, so downstream consumers see three separate deliverables even though there is one source model. The exact parameter values and pose evidence are in `docs/pose_comparison.md`.

## Note on build/

`build/gt_wing_master_clean_backup.sc` is a legacy backup from earlier, unrelated work. It is not part of the humanoid hand design and is not referenced by any pose.
