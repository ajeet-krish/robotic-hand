#!/usr/bin/env bash
# Run the full multi-pose structural and modal verification matrix.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
BIN="analysis/bin/hand_study"
CFG="analysis/results/study_config.json"
M="analysis/meshes"
R="analysis/results"

run_case() {
  local mesh="$1" pose="$2" case="$3" load="$4" second="$5" out="$6" modes="${7:-}"
  echo "=== RUN $out ($pose $case load=$load second=$second) ==="
  if [ -n "$modes" ]; then
    "$BIN" "$mesh" "$CFG" "$pose" "$case" "$load" "$second" "$out" "$modes" \
      > "${out}.log" 2>&1
  else
    "$BIN" "$mesh" "$CFG" "$pose" "$case" "$load" "$second" "$out" \
      > "${out}.log" 2>&1
  fi
  python3 -c "
import json
d=json.load(open('${out}.json'))
if '${case}'=='modal':
    print('  modes_Hz', [round(x,2) for x in d['frequencies_hz']])
else:
    eq=d['equilibrium']
    print('  force_res %.3e moment_res %.3e maxdisp_mm %.4f peakVM_MPa %.2f' % (
      eq['force_residual'], eq['moment_residual'], d['max_displacement_mm'], d['global_peak_elem_vm_MPa']))
    assert eq['force_residual'] < 1e-3 and eq['moment_residual'] < 1e-3, 'equilibrium gate failed'
"
}

# Case A: Pose 2 pinch nominal and peak
run_case "$M/hand_pose2_pinch_medium.msh" pose2_pinch pinch 20 0 "$R/caseA_pinch20_medium"
run_case "$M/hand_pose2_pinch_medium.msh" pose2_pinch pinch 40 0 "$R/caseA_pinch40_medium"
# Case A convergence
run_case "$M/hand_pose2_pinch_coarse.msh" pose2_pinch pinch 40 0 "$R/conv_caseA_coarse_40N"
run_case "$M/hand_pose2_pinch_fine.msh" pose2_pinch pinch 40 0 "$R/conv_caseA_fine_40N"
cp "$R/caseA_pinch40_medium.json" "$R/conv_caseA_medium_40N.json"
cp "$R/caseA_pinch40_medium_results.bin" "$R/conv_caseA_medium_40N_results.bin"

# Case B: Pose 3 power grasp
run_case "$M/hand_pose3_grasp_medium.msh" pose3_grasp grasp 100 50 "$R/caseB_grasp_medium"

# Case C: Pose 1 lateral impact nominal and overload (+X)
run_case "$M/hand_pose1_open_medium.msh" pose1_open lateral 30 1 "$R/caseC_lateral30_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open lateral 50 1 "$R/caseC_lateral50_medium"
# Case C convergence at 50 N
run_case "$M/hand_pose1_open_coarse.msh" pose1_open lateral 50 1 "$R/conv_caseC_coarse_50N"
run_case "$M/hand_pose1_open_fine.msh" pose1_open lateral 50 1 "$R/conv_caseC_fine_50N"
cp "$R/caseC_lateral50_medium.json" "$R/conv_caseC_medium_50N.json"
cp "$R/caseC_lateral50_medium_results.bin" "$R/conv_caseC_medium_50N_results.bin"

# Case D: Pose 1 modal, first 6 modes
run_case "$M/hand_pose1_open_medium.msh" pose1_open modal 0 0 "$R/caseD_modal_medium" 6

# Case E1: Pose 1 open-palm tray/box carry (50 N -Y) + palm-load sensitivity (20 N on palm, 30 N on fingers)
run_case "$M/hand_pose1_open_medium.msh" pose1_open tray_carry 50 0 "$R/caseE1_tray50_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open tray_carry 50 20 "$R/caseE1_tray50_palm20_medium"

# Case E2: Pose 1 single-finger backwards snag (25 N and 40 N -Y on index tip)
run_case "$M/hand_pose1_open_medium.msh" pose1_open back_snag 25 0 "$R/caseE2_snag25_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open back_snag 40 0 "$R/caseE2_snag40_medium"

# Case F: Pose 3 hook-grip bag/duffel carry (100 N and 150 N +Z equal, plus 150 N weighted 30/35/25/10%)
run_case "$M/hand_pose3_grasp_medium.msh" pose3_grasp bag_hook 100 0 "$R/caseF_bag100_medium"
run_case "$M/hand_pose3_grasp_medium.msh" pose3_grasp bag_hook 150 0 "$R/caseF_bag150_medium"
run_case "$M/hand_pose3_grasp_medium.msh" pose3_grasp bag_hook 150 1 "$R/caseF_bag150_weighted_medium"
# Case F convergence at 150 N
run_case "$M/hand_pose3_grasp_coarse.msh" pose3_grasp bag_hook 150 0 "$R/conv_caseF_coarse_150N"
run_case "$M/hand_pose3_grasp_fine.msh" pose3_grasp bag_hook 150 0 "$R/conv_caseF_fine_150N"
cp "$R/caseF_bag150_medium.json" "$R/conv_caseF_medium_150N.json"
cp "$R/caseF_bag150_medium_results.bin" "$R/conv_caseF_medium_150N_results.bin"

# Case G: Pose 3 jar lid / knob twist (2.0 N*m and 3.5 N*m)
run_case "$M/hand_pose3_grasp_medium.msh" pose3_grasp jar_twist 2.0 0 "$R/caseG_twist20_medium"
run_case "$M/hand_pose3_grasp_medium.msh" pose3_grasp jar_twist 3.5 0 "$R/caseG_twist35_medium"

# Case H1: Pose 1 axial poke (40 N -Z on index tip)
run_case "$M/hand_pose1_open_medium.msh" pose1_open axial_poke 40 0 "$R/caseH1_poke40_medium"

# Case H2: Pose 2 lateral key/card pinch (30 N opposing thumb_pad vs index_middle -X)
run_case "$M/hand_pose2_pinch_medium.msh" pose2_pinch key_pinch 30 0 "$R/caseH2_key30_medium"

echo "ALL CASES COMPLETE"
