#!/usr/bin/env bash
# Render Rev D visual QA images into screenshots/revD/ (1600x1200 PNG).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/screenshots/revD"
mkdir -p "$OUT"
[ -f dexterous_hand_revD.sc ] || { echo "dexterous_hand_revD.sc missing; run scripts/revD_build.sh" >&2; exit 1; }

COMMON=(--no-grid --no-axes --quality fine --width 1600 --height 1200)

render() {
  local out="$1"; local cam="$2"; shift 2
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revD.sc --out "$out" \
    "$@" --camera "$cam" "${COMMON[@]}" >/dev/null
}

# 1. YZ section cutaways through Index (X = -29.25) and Pinky (X = +29.25) at 5, 45, 75, 85 deg
section_case() {
  local fn="$1"; local curl="$2"; local section="$3"; local cam="$4"; local tag
  tag=$(printf "%02d" "$curl")
  render "$OUT/section_${fn}_curl${tag}.png" "$cam" \
    --param "index_curl_deg=${curl} deg" --param "middle_curl_deg=${curl} deg" \
    --param "ring_curl_deg=${curl} deg" --param "pinky_curl_deg=${curl} deg" \
    --param 'thumb_opp_deg=64 deg' --param 'thumb_curl_deg=10 deg' \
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

# 2. Pose 3 Humanoid Closed Fist and Pose 2 Precision Pinch: radial side and palmar 3/4
CAM_POSE3_SIDE='{"target":[-6,18,80],"yaw":1.5708,"pitch":0.03,"distance":320,"fov":0.5}'
CAM_POSE3_PALM='{"target":[-5,20,78],"yaw":2.59,"pitch":0.24,"distance":315,"fov":0.5}'
render "$OUT/pose3_fist_radial_side.png" "$CAM_POSE3_SIDE" \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_opp_deg=100 deg' --param 'thumb_curl_deg=20 deg'
render "$OUT/pose3_fist_palmar_3q.png" "$CAM_POSE3_PALM" \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_opp_deg=100 deg' --param 'thumb_curl_deg=20 deg'

CAM_POSE2_SIDE='{"target":[-14,22,90],"yaw":1.5708,"pitch":0.03,"distance":315,"fov":0.5}'
CAM_POSE2_PALM='{"target":[-12,21,91],"yaw":2.59,"pitch":0.22,"distance":315,"fov":0.5}'
render "$OUT/pose2_pinch_radial_side.png" "$CAM_POSE2_SIDE" \
  --param 'index_curl_deg=59.8743 deg' --param 'middle_curl_deg=20 deg' \
  --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg' \
  --param 'thumb_opp_deg=86.669 deg' --param 'thumb_curl_deg=-0.627 deg'
render "$OUT/pose2_pinch_palmar_3q.png" "$CAM_POSE2_PALM" \
  --param 'index_curl_deg=59.8743 deg' --param 'middle_curl_deg=20 deg' \
  --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg' \
  --param 'thumb_opp_deg=86.669 deg' --param 'thumb_curl_deg=-0.627 deg'

# 3. Tight DIP/PIP macro close-up at Pose 2
CAM_MACRO='{"target":[-29.25,44,101],"yaw":1.5708,"pitch":0.03,"distance":150,"fov":0.42}'
render "$OUT/pose2_dip_pip_macro_closeup.png" "$CAM_MACRO" \
  --param 'index_curl_deg=59.8743 deg' --param 'middle_curl_deg=20 deg' \
  --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg' \
  --param 'thumb_opp_deg=86.669 deg' --param 'thumb_curl_deg=-0.627 deg'

echo "[render] done: $OUT"
ls -1 "$OUT"
