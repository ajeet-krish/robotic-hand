#!/usr/bin/env bash
# Render Rev D lock QA images into screenshots/revD_lock/ (1600x1200 PNG).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/screenshots/revD_lock"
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
P2=(--param 'index_curl_deg=60.37926488 deg' --param 'middle_curl_deg=20 deg'
    --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg'
    --param 'thumb_q_opp_deg=15.061 deg' --param 'thumb_q_swing_deg=-1.3584 deg'
    --param 'thumb_q_pron_deg=0 deg' --param 'thumb_q_ip_deg=1.3584 deg')
P3=(--param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg'
    --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg'
    --param 'thumb_q_opp_deg=38 deg' --param 'thumb_q_swing_deg=26 deg'
    --param 'thumb_q_pron_deg=-165 deg' --param 'thumb_q_ip_deg=20 deg')
P4=(--param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg'
    --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg'
    --param 'thumb_q_opp_deg=-30 deg' --param 'thumb_q_swing_deg=0 deg'
    --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=3 deg')

# Pose 2 macro: PIP fork/tongue seam, flush PIP pin, parallel 4.00 mm pinch,
# pinned thumb_link1 upper bore, clean distal pad pocket edge
CAM_MACRO='{"target":[-29.25,45,100],"yaw":1.5708,"pitch":0.03,"distance":165,"fov":0.42}'
render "$OUT/pose2_dip_pip_macro_closeup.png" "$CAM_MACRO" "${P2[@]}"

# Pinky 85 degree section: exposed pushrod above collar, screw/nut margin, tip-to-barrel clearance
CAM_SECTION_PINKY='{"target":[29.25,29,76],"yaw":-1.5708,"pitch":0.0,"distance":220,"fov":0.5}'
render "$OUT/section_pinky_x+29.25_curl85.png" "$CAM_SECTION_PINKY" \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_q_opp_deg=-12 deg' --param 'thumb_q_swing_deg=0 deg' \
  --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=15 deg' \
  --section 'x=29.25'

# Pose 4 thumbs-up: rounded thumb silhouette radially proud of the curled fist
CAM_POSE4='{"target":[-34,27,73],"yaw":1.90,"pitch":-0.22,"distance":245,"fov":0.5}'
render "$OUT/pose4_thumbs_up_palmar_3q.png" "$CAM_POSE4" "${P4[@]}"

# Pose 3 radial side: clean PIP seam, flush PIP pin, inward thumb wrap
CAM_POSE3_SIDE='{"target":[-10,24,78],"yaw":1.5708,"pitch":0.05,"distance":280,"fov":0.5}'
render "$OUT/pose3_fist_radial_side.png" "$CAM_POSE3_SIDE" "${P3[@]}"

echo "[render] done: $OUT"
ls -1 "$OUT"
