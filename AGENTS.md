# Humanoid Dexterous Hand (SolidCraft CAD, Rev D)

## Quick Commands

There is no local build system. Model work happens in SolidCraft through the MCP tools or `solidcraft-cli`.
- Locked master: `dexterous_hand_revD.sc` (67 closed bodies, Pose 1 open saved).
- Rebuild Rev D from the locked Rev C base: `bash scripts/revD_build.sh` (needs `solidcraft-cli` and `dexterous_hand_revC.sc`).
- Verify kinematics, interference, and gates: `python3 scripts/revD_verify.py --out audit/revD_kinematics_verification.json`.
- Mass reconciliation: `python3 scripts/revD_mass_reconciliation.py`.
- Drawings: `python3 scripts/revD_drawings_build.py`, then `python3 scripts/revD_drawings_qa.py`.
- Render meshes and stills: `python3 scripts/export_revD_render_meshes.py`, then `blender -b --python render_hand_revD_stills.py -- --verify64`. Check with `python3 scripts/check_revD_stealth_renders.py`.
- Rev D reel: `blender -b --python animation/scripts/render_hand_revD_video.py -- --master` (reads `animation/assets/geo/hand_revD_open.glb`).
- JSON checks: `python3 -m json.tool audit/revD_kinematics_verification.json > /dev/null` and `python3 -m json.tool audit/revD_mass_reconciliation.json > /dev/null`.

## Conventions

- Units mm and deg. Right-hand frame: Z=0 wrist flange bottom, +Z distal, +Y palmar, +X ulnar.
- No em dashes or double hyphens in documents.
- Pose parameter sets (index, middle, ring, pinky curl; thumb q_opp, q_swing, q_pron, q_ip):
  - Pose 1 open: 5 / 5 / 5 / 5, -30 / 5 / -60 / 5.
  - Pose 2 4.0 mm pinch: 60.37926488 / 20 / 30 / 40, 15.061 / -1.3584 / 0 / 1.3584.
  - Pose 3 85 deg fist: 85 / 85 / 85 / 85, 38 / 26 / -165 / 20.
  - Pose 4 thumbs-up: 85 / 85 / 85 / 85, -30 / 0 / -90 / 3.
- Locked files are hashed by `scripts/revD_verify.py` and `scripts/revD_drawings_qa.py`. Do not modify or delete them: `dexterous_hand_revD.sc`, `exports/revD/*`, `drawings/dexterous_hand_revD.*`, `drawings/sheet*_revD.png`, `dexterous_hand_revC.sc`, `exports/revC/*`, `drawings/dexterous_hand_revB*`, `drawings/dexterous_hand_revC*`, `drawings/sheet*_revC.png`, `animation/assets/geo/fea_revC_pinch40_surface.npz`.
- Materials: Al 7075-T6 Satin (palm, phalanges), Anodized 7075 Dark Gray (linkages, yokes, barrels, thumb CMC housing), 17-4PH H900 (pins, hollow pushrods, lead screws, hex jam nuts), Silicone Elastomer (tactile pads).

## Project Map

- `README.md`: Rev D portfolio overview with iteration history, pose gallery, drawings, FEA verification, and key metrics.
- `dexterous_hand_revD.sc`: locked Rev D master (67 bodies, Pose 1 saved).
- `docs/iterations/`: one CAD image per design iteration (Master/V2, Rev C, Rev D).
- `exports/revD/`: four pose STEP exports (`hand_revD_pose1_open.step` to `hand_revD_pose4_thumbs_up.step`) plus `palm_frame_revD.step`.
- `drawings/`: Rev D five-sheet ASME Y14.5-2018 package plus hash-locked Rev B and Rev C archives.
- `analysis/`: CrucibleFEA study (`REPORT.md`, `scripts/`, `figures/`, `results/`, `meshes/`).
- `audit/revD_*.json`: kinematics verification, mass reconciliation, drawings QA.
- `renders/robotic_hand_revD_stealth_red/`: final stealth_red studio render suite with geometry and manifest.
- `screenshots/revD_v2/`: pose and section CAD QA renders.
- `revD/`: Rev D command batches produced and consumed by `scripts/revD_*.py`.
- `build/revD_drawings/`: drawing build intermediates including `eval_pose*.json` read by `scripts/revD_mass_reconciliation.py`.
- `scripts/`: Rev D build, verify, drawing, mass, render export, and render check scripts, plus `studio_base.py` and `revD_grip_solvers.py`.
- `animation/`: Rev D 16.0 s stealth_red reel with 3-wave exploded finale (`out/` mp4s, `scripts/render_hand_revD_video.py`, `scripts/kinematics_revD.py`, `assets/`). `animation/build/` is local scratch and gitignored.
- `render_hand_revD_stills.py`: headless Blender studio still pipeline for `renders/robotic_hand_revD_stealth_red/`.
- `archive/`: gitignored local Rev C FEA sandbox, not part of the Rev D deliverable.

## Locked Rev D Facts

- 67 closed bodies, 487.45 g locked BOM mass: Al 7075-T6 452.64 g, 17-4PH H900 32.22 g, silicone pads 2.59 g.
- Exposed slotted lead-screw micro-actuators (1.0 mm pitch), 4.0 mm parallel pinch, 85 deg inward fist wrap, radial thumbs-up.
- Planar chain: static dorsal-bridge palm chassis, four four-bar linkage fingers, 8-DOF thumb with pan/tilt/pronation swivel and planar IP flexion.
- Validation status: solution verified, not test validated.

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
