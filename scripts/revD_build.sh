#!/usr/bin/env bash
# Build dexterous_hand_revD.sc from the locked Rev C master and export Rev D STEP files.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

command -v solidcraft-cli >/dev/null || { echo "solidcraft-cli not found" >&2; exit 1; }
command -v python3 >/dev/null || { echo "python3 not found" >&2; exit 1; }
[ -f dexterous_hand_revC.sc ] || { echo "locked Rev C master missing" >&2; exit 1; }

mkdir -p revD exports/revD screenshots/revD

echo "[revD] generating command batches"
python3 scripts/revD_kin_build.py --out revD/revD_kin_commands.json
python3 scripts/revD_actuator_build.py --out revD/revD_actuator_commands.json
python3 scripts/revD_thumb_build.py --out revD/revD_thumb_commands.json
python3 scripts/revD_finger_build.py --out revD/revD_finger_commands.json

STAGE1="$(mktemp "${TMPDIR:-/tmp}/revD_s1.XXXXXX.sc")"
STAGE2="$(mktemp "${TMPDIR:-/tmp}/revD_s2.XXXXXX.sc")"
STAGE3="$(mktemp "${TMPDIR:-/tmp}/revD_s3.XXXXXX.sc")"
STAGE4="$(mktemp "${TMPDIR:-/tmp}/revD_s4.XXXXXX.sc")"
trap 'rm -f "$STAGE1" "$STAGE2" "$STAGE3" "$STAGE4"' EXIT

echo "[revD] stage 1: kinematic retune and rounded knuckle clearances"
cp dexterous_hand_revC.sc dexterous_hand_revD.sc
solidcraft-cli run --in dexterous_hand_revD.sc revD/revD_kin_commands.json --save "$STAGE1" --quiet

echo "[revD] stage 2: rebuilt exposed slotted lead-screw actuators for 85 deg stroke"
solidcraft-cli run --in "$STAGE1" revD/revD_actuator_commands.json --save "$STAGE2" --quiet

echo "[revD] stage 3: thumb opposition remap and IP condyle upgrade"
solidcraft-cli run --in "$STAGE2" revD/revD_thumb_commands.json --save "$STAGE3" --quiet

echo "[revD] stage 4: finger condyles, palmar reliefs, and tactile pads"
solidcraft-cli run --in "$STAGE3" revD/revD_finger_commands.json --save "$STAGE4" --quiet
cp "$STAGE4" dexterous_hand_revD.sc

echo "[revD] exporting Pose 1 to Pose 4 STEP files"
solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=5 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose1_open.step" --quiet

solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=59.8743 deg' --param 'middle_curl_deg=20 deg' \
  --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg' \
  --param 'thumb_opp_deg=86.669 deg' --param 'thumb_curl_deg=-0.627 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose2_pinch.step" --quiet

solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_opp_deg=100 deg' --param 'thumb_curl_deg=20 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose3_fist.step" --quiet

solidcraft-cli run --in dexterous_hand_revD.sc \
  --param 'index_curl_deg=85 deg' --param 'middle_curl_deg=85 deg' \
  --param 'ring_curl_deg=85 deg' --param 'pinky_curl_deg=85 deg' \
  --param 'thumb_opp_deg=64 deg' --param 'thumb_curl_deg=10 deg' \
  --out "$ROOT/exports/revD/hand_revD_pose4_thumbs_up.step" --quiet

solidcraft-cli exec --in dexterous_hand_revD.sc file.export_step \
  "{\"path\":\"$ROOT/exports/revD/palm_frame_revD.step\",\"bodies\":[\"palm_frame\"]}" \
  >/dev/null

echo "[revD] done: dexterous_hand_revD.sc and exports/revD/*.step"
