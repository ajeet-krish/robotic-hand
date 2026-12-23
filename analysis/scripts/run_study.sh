#!/usr/bin/env bash
# Run the complete Rev D CrucibleFEA static, convergence, modal, and submodel matrix.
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
  python3 - "$out" "$case" <<'PY'
import json, sys
out, case = sys.argv[1], sys.argv[2]
d = json.load(open(out + ".json"))
if case == "modal":
    print("  modes_Hz", [round(x, 2) for x in d["frequencies_hz"]])
else:
    eq = d["equilibrium"]
    print("  force_res %.3e moment_res %.3e maxdisp_mm %.4f peakVM_MPa %.2f" % (
        eq["force_residual"], eq["moment_residual"], d["max_displacement_mm"],
        d["global_peak_elem_vm_MPa"]))
    assert eq["force_residual"] < 1e-3 and eq["moment_residual"] < 1e-3, "equilibrium gate failed"
PY
}

# Tier 1: suspension, carrying, bracing
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist bar_hang 350 0 "$R/overhead_bar_hang_350N_weighted_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist bar_hang 350 1 "$R/overhead_bar_hang_350N_uniform_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist bar_hang 600 0 "$R/dynamic_bar_catch_600N_weighted_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist bar_hang 600 1 "$R/dynamic_bar_catch_600N_uniform_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open wall_brace 250 150 "$R/flat_palm_wall_brace_250N_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist crate_push 150 0 "$R/sideways_crate_push_150N_medium"

# Tier 2: manipulation and assembly
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist wrench_twist 4.0 0 "$R/valve_wrench_twist_4Nm_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist wrench_twist 5.0 0 "$R/valve_wrench_twist_5Nm_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist pipe_clamp 120 0 "$R/power_tool_pipe_clamp_120N_medium"
run_case "$M/hand_pose2_pinch_medium.msh" pose2_pinch pinch_normal 40 0 "$R/bracket_precision_pinch_40N_medium"
run_case "$M/hand_pose2_pinch_medium.msh" pose2_pinch pinch_normal 20 0 "$R/bracket_precision_pinch_20N_medium"
run_case "$M/hand_pose4_thumbs_up_medium.msh" pose4_thumbs_up thumb_press 60 0 "$R/thumb_clip_press_overload_60N_medium"

# Tier 3: factory fault, snag, impact abuse
run_case "$M/hand_pose1_open_medium.msh" pose1_open back_snag 50 0 "$R/conveyor_backwards_snag_50N_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open back_snag 25 0 "$R/conveyor_backwards_snag_25N_medium"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist rack_bump 100 0 "$R/closed_fist_rack_bump_100N_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open pinky_catch 40 1 "$R/pinky_ulnar_bin_catch_40N_posX_medium"
run_case "$M/hand_pose1_open_medium.msh" pose1_open pinky_catch 40 -1 "$R/pinky_ulnar_bin_catch_40N_negX_medium"

# 3-mesh convergence on Dynamic Bar Catch (600 N) pose 3
run_case "$M/hand_pose3_fist_coarse.msh" pose3_fist bar_hang 600 0 "$R/conv_bar_catch_coarse_600N"
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist bar_hang 600 0 "$R/conv_bar_catch_medium_600N"
run_case "$M/hand_pose3_fist_fine.msh" pose3_fist bar_hang 600 0 "$R/conv_bar_catch_fine_600N"

# Tier 4: modal, open vs closed fist
run_case "$M/hand_pose1_open_medium.msh" pose1_open modal 0 0 "$R/modal_open_hand_pose1_medium" 6
run_case "$M/hand_pose3_fist_medium.msh" pose3_fist modal 0 0 "$R/modal_closed_fist_pose3_medium" 6

# Tier 4: slotted actuator drive submodel (600 N tension / 250 N compression, 3 meshes)
run_case "$M/actuator_submodel_coarse.msh" pose3_fist submodel 600 1 "$R/slotted_actuator_drive_tension_600N_coarse"
run_case "$M/actuator_submodel_medium.msh" pose3_fist submodel 600 1 "$R/slotted_actuator_drive_tension_600N_medium"
run_case "$M/actuator_submodel_fine.msh" pose3_fist submodel 600 1 "$R/slotted_actuator_drive_tension_600N_fine"
run_case "$M/actuator_submodel_coarse.msh" pose3_fist submodel 250 -1 "$R/slotted_actuator_drive_compression_250N_coarse"
run_case "$M/actuator_submodel_medium.msh" pose3_fist submodel 250 -1 "$R/slotted_actuator_drive_compression_250N_medium"
run_case "$M/actuator_submodel_fine.msh" pose3_fist submodel 250 -1 "$R/slotted_actuator_drive_compression_250N_fine"

echo "ALL REV D CASES COMPLETE"
