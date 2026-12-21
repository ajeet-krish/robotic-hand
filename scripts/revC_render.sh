#!/usr/bin/env bash
# Render Rev C visual QA images into revC/renders/ (1600x1200 PNG).
# Uses solidcraft-cli snapshot. Actuator rods (clevis forks) are displayed TiN
# gold in renders to match the product demo video; the CAD materials stay as
# assigned in the model.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/revC/renders"
mkdir -p "$OUT"
[ -f dexterous_hand_revC.sc ] || { echo "dexterous_hand_revC.sc missing; run scripts/revC_build.sh" >&2; exit 1; }

GOLD=(
  --body actuator_1_rod:color=#D4AF37
  --body actuator_2_rod:color=#D4AF37
  --body actuator_3_rod:color=#D4AF37
  --body actuator_4_rod:color=#D4AF37
)
COMMON=(--no-grid --no-axes --quality fine --width 1600 --height 1200)

# Cameras: yaw ~2.55 looks at the palmar (+Y) side (tactile pads, thumb, gold
# clevises); yaw ~0.55 looks at the dorsal (-Y) side (stepped bridge).
CAM_PALMAR_ISO='{"target":[-2,8,95],"yaw":2.59,"pitch":0.24,"distance":520,"fov":0.5}'
CAM_DORSAL_ISO='{"target":[-2,8,95],"yaw":0.55,"pitch":0.24,"distance":480,"fov":0.5}'
CAM_SIDE_YZ='{"target":[-2,10,95],"yaw":1.5708,"pitch":0.06,"distance":500,"fov":0.5}'
CAM_KNUCKLE_PALMAR='{"target":[0,4,90],"yaw":2.55,"pitch":0.28,"distance":230,"fov":0.5}'
CAM_KNUCKLE_DORSAL='{"target":[0,0,91],"yaw":0.55,"pitch":0.30,"distance":240,"fov":0.52}'
CAM_SECTION_INDEX='{"target":[-29.25,12,102],"yaw":1.5708,"pitch":0.0,"distance":285,"fov":0.6}'
CAM_SECTION_PINKY='{"target":[29.25,12,102],"yaw":-1.5708,"pitch":0.0,"distance":285,"fov":0.6}'

render_knuckle() {
  local out="$1"; local cam="$2"; shift 2
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$out" \
    "$@" --camera "$cam" "${GOLD[@]}" "${COMMON[@]}" >/dev/null
}

# 1. Palmar 3/4 knuckle closeups (hero video angle, front side with gold clevises)
render_knuckle "$OUT/knuckle_palmar_closeup_pose1_open.png" "$CAM_KNUCKLE_PALMAR" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=5 deg'
render_knuckle "$OUT/knuckle_palmar_closeup_midwave_5_35_65_70.png" "$CAM_KNUCKLE_PALMAR" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=35 deg' \
  --param 'ring_curl_deg=65 deg' --param 'pinky_curl_deg=70 deg' \
  --param 'thumb_opp_deg=72 deg' --param 'thumb_curl_deg=2 deg'
render_knuckle "$OUT/knuckle_palmar_closeup_pose3_grasp.png" "$CAM_KNUCKLE_PALMAR" \
  --param 'index_curl_deg=60 deg' --param 'middle_curl_deg=60 deg' \
  --param 'ring_curl_deg=60 deg' --param 'pinky_curl_deg=60 deg' \
  --param 'thumb_opp_deg=45 deg' --param 'thumb_curl_deg=-10 deg'

# 2. Updated dorsal knuckle closeups (trimmed outer fins + filled cheek webs)
render_knuckle "$OUT/knuckle_dorsal_closeup_pose1_open.png" "$CAM_KNUCKLE_DORSAL" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=5 deg'
render_knuckle "$OUT/knuckle_dorsal_closeup_midwave_5_35_65_70.png" "$CAM_KNUCKLE_DORSAL" \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=35 deg' \
  --param 'ring_curl_deg=65 deg' --param 'pinky_curl_deg=70 deg' \
  --param 'thumb_opp_deg=72 deg' --param 'thumb_curl_deg=2 deg'
render_knuckle "$OUT/knuckle_dorsal_closeup_pose3_grasp.png" "$CAM_KNUCKLE_DORSAL" \
  --param 'index_curl_deg=60 deg' --param 'middle_curl_deg=60 deg' \
  --param 'ring_curl_deg=60 deg' --param 'pinky_curl_deg=60 deg' \
  --param 'thumb_opp_deg=45 deg' --param 'thumb_curl_deg=-10 deg'

# 3. YZ side sections: index X=-29.25 (5/45/75) and pinky X=+29.25 (5/45/65/75)
render_index_section() {
  local curl="$1"
  local tag
  tag=$(printf "%02d" "$curl")
  local out="$OUT/section_index_x-29.25_curl${tag}.png"
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$out" \
    --param "index_curl_deg=${curl} deg" --param 'middle_curl_deg=5 deg' \
    --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
    --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=-10 deg' \
    --section 'x=-29.25' --camera "$CAM_SECTION_INDEX" \
    "${GOLD[@]}" "${COMMON[@]}" >/dev/null
}
render_pinky_section() {
  local curl="$1"
  local tag
  tag=$(printf "%02d" "$curl")
  local out="$OUT/section_pinky_x+29.25_curl${tag}.png"
  echo "[render] $(basename "$out")"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$out" \
    --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
    --param 'ring_curl_deg=5 deg' --param "pinky_curl_deg=${curl} deg" \
    --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=-10 deg' \
    --section 'x=29.25,flip' --camera "$CAM_SECTION_PINKY" \
    "${GOLD[@]}" "${COMMON[@]}" >/dev/null
}
for c in 5 45 75; do
  render_index_section "$c"
done
for c in 5 45 65 75; do
  render_pinky_section "$c"
done

# 4. Full pose views (Poses 1-4): palmar iso, dorsal iso, YZ side
render_full_pose() {
  local pose="$1"; local a="$2"; local b="$3"; local c="$4"; local d="$5"; local o="$6"; local cu="$7"
  local params=(
    --param "index_curl_deg=${a} deg"
    --param "middle_curl_deg=${b} deg"
    --param "ring_curl_deg=${c} deg"
    --param "pinky_curl_deg=${d} deg"
    --param "thumb_opp_deg=${o} deg"
    --param "thumb_curl_deg=${cu} deg"
  )
  echo "[render] full_${pose}_palmar_iso.png"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/full_${pose}_palmar_iso.png" \
    "${params[@]}" --camera "$CAM_PALMAR_ISO" \
    "${GOLD[@]}" "${COMMON[@]}" >/dev/null
  echo "[render] full_${pose}_dorsal_iso.png"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/full_${pose}_dorsal_iso.png" \
    "${params[@]}" --camera "$CAM_DORSAL_ISO" \
    "${GOLD[@]}" "${COMMON[@]}" >/dev/null
  echo "[render] full_${pose}_side_yz.png"
  solidcraft-cli snapshot --in dexterous_hand_revC.sc --out "$OUT/full_${pose}_side_yz.png" \
    "${params[@]}" --camera "$CAM_SIDE_YZ" \
    "${GOLD[@]}" "${COMMON[@]}" >/dev/null
}
render_full_pose pose1_open 5 5 5 5 80 5
render_full_pose pose2_pinch 72 20 30 40 65 0.4259935485
render_full_pose pose3_grasp 60 60 60 60 45 -10
render_full_pose pose4_thumbs_up 60 60 60 60 80 5

echo "[render] done: $OUT"
ls -1 "$OUT"
