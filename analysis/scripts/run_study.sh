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

echo "ALL CASES COMPLETE"
