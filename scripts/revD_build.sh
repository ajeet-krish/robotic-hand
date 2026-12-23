#!/usr/bin/env bash
# Build dexterous_hand_revD.sc from the locked Rev C master (v2 cleanup pass)
# and export updated Rev D STEP files.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

command -v solidcraft-cli >/dev/null || { echo "solidcraft-cli not found" >&2; exit 1; }
command -v python3 >/dev/null || { echo "python3 not found" >&2; exit 1; }
[ -f dexterous_hand_revC.sc ] || { echo "locked Rev C master missing" >&2; exit 1; }

mkdir -p revD exports/revD screenshots/revD_final

echo "[revD final] generating command batches"
python3 scripts/revD_v2_prep.py --out revD/revD_v2_prep_commands.json
python3 scripts/revD_actuator_build.py --out revD/revD_v2_actuator_commands.json
python3 scripts/revD_v2_finger_build.py --out revD/revD_v2_finger_commands.json
python3 scripts/revD_v2_thumb_build.py --out revD/revD_v2_thumb_commands.json

STAGE1="$(mktemp "${TMPDIR:-/tmp}/revD2_s1.XXXXXX.sc")"
STAGE2="$(mktemp "${TMPDIR:-/tmp}/revD2_s2.XXXXXX.sc")"
STAGE3="$(mktemp "${TMPDIR:-/tmp}/revD2_s3.XXXXXX.sc")"
STAGE4="$(mktemp "${TMPDIR:-/tmp}/revD2_s4.XXXXXX.sc")"
trap 'rm -f "$STAGE1" "$STAGE2" "$STAGE3" "$STAGE4"' EXIT

echo "[revD final] stage 1: clean base, retained palm/yoke, kinematic parameters"
cp dexterous_hand_revC.sc "${STAGE1}.tmp"
solidcraft-cli run --in "${STAGE1}.tmp" revD/revD_v2_prep_commands.json --save "$STAGE1" --quiet
rm -f "${STAGE1}.tmp"

echo "[revD final] stage 2: shortened exposed slotted lead-screw actuators"
solidcraft-cli run --in "$STAGE1" revD/revD_v2_actuator_commands.json --save "$STAGE2" --quiet

echo "[revD final] stage 3: clean sketched finger phalanges, links, pads, and pins"
solidcraft-cli run --in "$STAGE2" revD/revD_v2_finger_commands.json --save "$STAGE3" --quiet

echo "[revD final] stage 4: thumb swivel lug, pronation collar, and planar IP chain"
solidcraft-cli run --in "$STAGE3" revD/revD_v2_thumb_commands.json --save "$STAGE4" --quiet
cp "$STAGE4" dexterous_hand_revD.sc

echo "[revD final] exporting Pose 1 to Pose 4 STEP files"
solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_q_opp_deg=-30 deg' --param 'thumb_q_swing_deg=5 deg' \
  --param 'thumb_q_pron_deg=-60 deg' --param 'thumb_q_ip_deg=5 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose1_open.step" --quiet

solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=60.37926488 deg' --param 'middle_curl_deg=20 deg' \
  --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg' \
  --param 'thumb_q_opp_deg=15.061 deg' --param 'thumb_q_swing_deg=-1.3584 deg' \
  --param 'thumb_q_pron_deg=0 deg' --param 'thumb_q_ip_deg=1.3584 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose2_pinch.step" --quiet

solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_q_opp_deg=38 deg' --param 'thumb_q_swing_deg=26 deg' \
  --param 'thumb_q_pron_deg=-165 deg' --param 'thumb_q_ip_deg=20 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose3_fist.step" --quiet

solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_q_opp_deg=-30 deg' --param 'thumb_q_swing_deg=0 deg' \
  --param 'thumb_q_pron_deg=-90 deg' --param 'thumb_q_ip_deg=3 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose4_thumbs_up.step" --quiet

solidcraft-cli exec --in dexterous_hand_revD.sc file.export_step \
  "{\"path\":\"$ROOT/exports/revD/palm_frame_revD.step\",\"bodies\":[\"palm_frame\"]}" \
  >/dev/null

echo "[revD final] done: dexterous_hand_revD.sc and exports/revD/*.step"
