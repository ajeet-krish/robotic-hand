#!/usr/bin/env bash
# Render the Rev C exposed lead-screw actuator visual QA set into
# screenshots/revC_actuators/ (1600x1200 PNG).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/screenshots/revC_actuators"
mkdir -p "$OUT"
[ -f dexterous_hand_revC.sc ] || { echo "dexterous_hand_revC.sc missing; run scripts/revC_build.sh" >&2; exit 1; }
command -v solidcraft-cli >/dev/null || { echo "solidcraft-cli not found" >&2; exit 1; }

COMMON=(--no-grid --no-axes --quality fine --width 1600 --height 1200)
# tight palmar 3/4 macro close-up of the four actuators (demo hero angle)
CAM_ACT_PALMAR='{"target":[0,6,58],"yaw":2.72,"pitch":0.20,"distance":235,"fov":0.55}'
CAM_SECTION_INDEX='{"target":[-29.25,12,61],"yaw":1.5708,"pitch":0.0,"distance":172,"fov":0.6}'
CAM_SECTION_PINKY='{"target":[29.25,12,61],"yaw":-1.5708,"pitch":0.0,"distance":172,"fov":0.6}'

render_palmar() {
  local out="$1"; shift
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$out" \
    "$@" --camera "$CAM_ACT_PALMAR" "${COMMON[@]}" >/dev/null
}

# 1. Palmar macro close-ups of the 4 exposed slotted lead-screw actuators
render_palmar "$OUT/palmar_actuators_pose1_open.png" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=5 deg'
render_palmar "$OUT/palmar_actuators_midwave_5_35_65_70.png" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=35 deg' \
  --param 'ring_curl_deg=65 deg' --param 'pinky_curl_deg=70 deg' \
  --param 'thumb_opp_deg=72 deg' --param 'thumb_curl_deg=2 deg'
render_palmar "$OUT/palmar_actuators_pose3_grasp.png" \
  --param 'index_curl_deg=60 deg' --param 'middle_curl_deg=60 deg' \
  --param 'ring_curl_deg=60 deg' --param 'pinky_curl_deg=60 deg' \
  --param 'thumb_opp_deg=45 deg' --param 'thumb_curl_deg=-10 deg'

# 2. YZ cutaways down the Index (x=-29.25) and Pinky (x=+29.25) finger centerlines
echo "[render] section_index_x-29.25_curl05.png"
solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/section_index_x-29.25_curl05.png" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=-10 deg' \
  --section 'x=-29.25,flip' --camera "$CAM_SECTION_INDEX" "${COMMON[@]}" >/dev/null
echo "[render] section_index_x-29.25_curl75.png"
solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/section_index_x-29.25_curl75.png" \
  --param 'index_curl_deg=75 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=-10 deg' \
  --section 'x=-29.25,flip' --camera "$CAM_SECTION_INDEX" "${COMMON[@]}" >/dev/null
echo "[render] section_pinky_x+29.25_curl05.png"
solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/section_pinky_x+29.25_curl05.png" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=-10 deg' \
  --section 'x=29.25' --camera "$CAM_SECTION_PINKY" "${COMMON[@]}" >/dev/null
echo "[render] section_pinky_x+29.25_curl70.png"
solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/section_pinky_x+29.25_curl70.png" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=70 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=-10 deg' \
  --section 'x=29.25' --camera "$CAM_SECTION_PINKY" "${COMMON[@]}" >/dev/null

echo "[render] done: $OUT"
ls -1 "$OUT"
