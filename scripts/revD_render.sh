#!/usr/bin/env bash
# Render Rev D v2 visual QA images into screenshots/revD_v2/ (1600x1200 PNG).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/screenshots/revD_v2"
mkdir -p "$OUT"
[ -f dexterous_hand_revD.sc ] || { echo "dexterous_hand_revD.sc missing; run scripts/revD_build.sh" >&2; exit 1; }

COMMON=(--no-grid --no-axes --quality fine --width 1600 --height 1200)

render() {
  local out="$1"; local cam="$2"; shift 2
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revD.sc --out "$out" \
    "$@" --camera "$cam" "${COMMON[@]}" >/dev/null
}

# Pose parameter sets (v2)
P1=(--param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg'
    --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg'
    --param 'thumb_q_opp_deg=-10 deg' --param 'thumb_q_swing_deg=5 deg'
    --param 'thumb_q_pron_deg=-60 deg' --param 'thumb_q_ip_deg=5 deg')
P2=(--param 'index_curl_deg=60.37926488 deg' --param 'middle_curl_deg=20 deg'
    --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg'
    --param 'thumb_q_opp_deg=14.82846506 deg' --param 'thumb_q_swing_deg=-0.16242244 deg'
    --param 'thumb_q_pron_deg=0 deg' --param 'thumb_q_ip_deg=0.16242244 deg')
P3=(--param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg'
    --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg'
    --param 'thumb_q_opp_deg=38 deg' --param 'thumb_q_swing_deg=34 deg'
    --param 'thumb_q_pron_deg=-160 deg' --param 'thumb_q_ip_deg=35 deg')
P4=(--param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg'
    --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg'
    --param 'thumb_q_opp_deg=-3 deg' --param 'thumb_q_swing_deg=5 deg'
    --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=5 deg')

# 1. YZ section cutaways through Index (X = -29.25) and Pinky (X = +29.25)
section_case() {
  local fn="$1"; local curl="$2"; local section="$3"; local cam="$4"; local tag
  tag=$(printf "%02d" "$curl")
  render "$OUT/section_${fn}_curl${tag}.png" "$cam" \
    --param "index_curl_deg=${curl} deg" --param "middle_curl_deg=${curl} deg" \
    --param "ring_curl_deg=${curl} deg" --param "pinky_curl_deg=${curl} deg" \
    --param 'thumb_q_opp_deg=-10 deg' --param 'thumb_q_swing_deg=5 deg' \
    --param 'thumb_q_pron_deg=-60 deg' --param 'thumb_q_ip_deg=5 deg' \
    --section "$section"
}

CAM_SI_05='{"target":[-29.25,14,116],"yaw":1.5708,"pitch":0.0,"distance":370,"fov":0.5}'
CAM_SI_45='{"target":[-29.25,26,104],"yaw":1.5708,"pitch":0.0,"distance":315,"fov":0.5}'
CAM_SI_75='{"target":[-29.25,30,86],"yaw":1.5708,"pitch":0.0,"distance":255,"fov":0.5}'
CAM_SI_85='{"target":[-29.25,31,78],"yaw":1.5708,"pitch":0.0,"distance":240,"fov":0.5}'
CAM_SP_05='{"target":[29.25,14,114],"yaw":-1.5708,"pitch":0.0,"distance":370,"fov":0.5}'
CAM_SP_45='{"target":[29.25,26,102],"yaw":-1.5708,"pitch":0.0,"distance":315,"fov":0.5}'
CAM_SP_75='{"target":[29.25,29,84],"yaw":-1.5708,"pitch":0.0,"distance":255,"fov":0.5}'
CAM_SP_85='{"target":[29.25,30,77],"yaw":-1.5708,"pitch":0.0,"distance":240,"fov":0.5}'

section_case index_x-29.25 5 'x=-29.25,flip' "$CAM_SI_05"
section_case index_x-29.25 45 'x=-29.25,flip' "$CAM_SI_45"
section_case index_x-29.25 75 'x=-29.25,flip' "$CAM_SI_75"
section_case index_x-29.25 85 'x=-29.25,flip' "$CAM_SI_85"
section_case pinky_x+29.25 5 'x=29.25' "$CAM_SP_05"
section_case pinky_x+29.25 45 'x=29.25' "$CAM_SP_45"
section_case pinky_x+29.25 75 'x=29.25' "$CAM_SP_75"
section_case pinky_x+29.25 85 'x=29.25' "$CAM_SP_85"

# 2. Pose 1 open hand
CAM_POSE1_PALM='{"target":[-8,20,92],"yaw":2.45,"pitch":0.22,"distance":445,"fov":0.5}'
render "$OUT/pose1_open_palmar_3q.png" "$CAM_POSE1_PALM" "${P1[@]}"

# 3. Pose 2 precision pinch: radial side, palmar 3/4, DIP/PIP macro
CAM_POSE2_SIDE='{"target":[-14,28,88],"yaw":1.5708,"pitch":0.03,"distance":355,"fov":0.5}'
CAM_POSE2_PALM='{"target":[-18,28,88],"yaw":2.59,"pitch":0.22,"distance":365,"fov":0.5}'
render "$OUT/pose2_pinch_radial_side.png" "$CAM_POSE2_SIDE" "${P2[@]}"
render "$OUT/pose2_pinch_palmar_3q.png" "$CAM_POSE2_PALM" "${P2[@]}"
CAM_MACRO='{"target":[-29.25,44,101],"yaw":1.5708,"pitch":0.03,"distance":150,"fov":0.42}'
render "$OUT/pose2_dip_pip_macro_closeup.png" "$CAM_MACRO" "${P2[@]}"

# 4. Pose 3 closed fist: radial side and palmar 3/4
CAM_POSE3_SIDE='{"target":[-6,24,78],"yaw":1.5708,"pitch":0.03,"distance":320,"fov":0.5}'
CAM_POSE3_PALM='{"target":[-5,24,78],"yaw":2.59,"pitch":0.24,"distance":315,"fov":0.5}'
render "$OUT/pose3_fist_radial_side.png" "$CAM_POSE3_SIDE" "${P3[@]}"
render "$OUT/pose3_fist_palmar_3q.png" "$CAM_POSE3_PALM" "${P3[@]}"

# 5. Pose 4 thumbs up: radial side and palmar 3/4
CAM_POSE4_SIDE='{"target":[-14,26,74],"yaw":1.5708,"pitch":0.03,"distance":330,"fov":0.5}'
CAM_POSE4_PALM='{"target":[-18,28,76],"yaw":2.45,"pitch":0.2,"distance":335,"fov":0.5}'
render "$OUT/pose4_thumbs_up_radial_side.png" "$CAM_POSE4_SIDE" "${P4[@]}"
render "$OUT/pose4_thumbs_up_palmar_3q.png" "$CAM_POSE4_PALM" "${P4[@]}"

echo "[render] done: $OUT"
ls -1 "$OUT"
