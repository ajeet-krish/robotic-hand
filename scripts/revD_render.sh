#!/usr/bin/env bash
# Render Rev D final visual QA images into screenshots/revD_final/ (1600x1200 PNG).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/screenshots/revD_final"
mkdir -p "$OUT"
[ -f dexterous_hand_revD.sc ] || { echo "dexterous_hand_revD.sc missing; run scripts/revD_build.sh" >&2; exit 1; }

COMMON=(--no-grid --no-axes --quality fine --width 1600 --height 1200)

render() {
  local out="$1"; local cam="$2"; shift 2
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revD.sc --out "$out" \
    "$@" --camera "$cam" "${COMMON[@]}" >/dev/null
}

P1=(--param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg'
    --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg'
    --param 'thumb_q_opp_deg=-30 deg' --param 'thumb_q_swing_deg=5 deg'
    --param 'thumb_q_pron_deg=-60 deg' --param 'thumb_q_ip_deg=5 deg')
P2=(--param 'index_curl_deg=55.75 deg' --param 'middle_curl_deg=20 deg'
    --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg'
    --param 'thumb_q_opp_deg=13.66 deg' --param 'thumb_q_swing_deg=12.70 deg'
    --param 'thumb_q_pron_deg=0 deg' --param 'thumb_q_ip_deg=-27.77 deg')
P3=(--param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg'
    --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg'
    --param 'thumb_q_opp_deg=38 deg' --param 'thumb_q_swing_deg=26 deg'
    --param 'thumb_q_pron_deg=-165 deg' --param 'thumb_q_ip_deg=20 deg')
P4=(--param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg'
    --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg'
    --param 'thumb_q_opp_deg=-12 deg' --param 'thumb_q_swing_deg=0 deg'
    --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=15 deg')

# Pose 1 open hand: radially abducted thumb and sculpted fingertips on all five digits
CAM_POSE1='{"target":[-16,24,98],"yaw":2.95,"pitch":0.16,"distance":455,"fov":0.5}'
render "$OUT/pose1_open_palmar_3q.png" "$CAM_POSE1" "${P1[@]}"

# Pose 2 precision pinch: PIP seam, flush pin, sculpted distal domes, centered 4.00 mm gap
CAM_MACRO='{"target":[-29.25,45,100],"yaw":1.5708,"pitch":0.03,"distance":165,"fov":0.42}'
render "$OUT/pose2_dip_pip_macro_closeup.png" "$CAM_MACRO" "${P2[@]}"

# Pose 3 closed fist: tucked inward thumb wrap, clean yoke, rounded fingertips
CAM_POSE3_SIDE='{"target":[-6,24,78],"yaw":1.5708,"pitch":0.03,"distance":320,"fov":0.5}'
CAM_POSE3_PALM='{"target":[-5,25,78],"yaw":2.59,"pitch":0.24,"distance":315,"fov":0.5}'
render "$OUT/pose3_fist_palmar_3q.png" "$CAM_POSE3_PALM" "${P3[@]}"
render "$OUT/pose3_fist_radial_side.png" "$CAM_POSE3_SIDE" "${P3[@]}"

# Pose 4 thumbs-up: clear upright rounded thumb above the 85 deg fist
CAM_POSE4='{"target":[-24,26,82],"yaw":2.45,"pitch":-0.13,"distance":300,"fov":0.5}'
render "$OUT/pose4_thumbs_up_palmar_3q.png" "$CAM_POSE4" "${P4[@]}"

# 85 deg sections through Index and Pinky proving tip-to-barrel clearance and internal telescoping
CAM_SI_85='{"target":[-29.25,31,78],"yaw":1.5708,"pitch":0.0,"distance":240,"fov":0.5}'
CAM_SP_85='{"target":[29.25,30,77],"yaw":-1.5708,"pitch":0.0,"distance":240,"fov":0.5}'
render "$OUT/section_index_x-29.25_curl85.png" "$CAM_SI_85" \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_q_opp_deg=-12 deg' --param 'thumb_q_swing_deg=0 deg' \
  --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=15 deg' \
  --section 'x=-29.25,flip'
render "$OUT/section_pinky_x+29.25_curl85.png" "$CAM_SP_85" \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_q_opp_deg=-12 deg' --param 'thumb_q_swing_deg=0 deg' \
  --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=15 deg' \
  --section 'x=29.25'

echo "[render] done: $OUT"
ls -1 "$OUT"
