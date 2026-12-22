#!/usr/bin/env bash
# Build the Rev C animation-ready master and STEP exports from the locked Rev B master.
#
# Requires solidcraft-cli on PATH and python3. The locked Rev B files
# (dexterous_hand_master.sc, exports/hand_pose*, drawings/*) are read only.
#
# Stage 1 applies the static palm redesign (revC_palm_build.py).
# Stage 2 replaces the four plain barrel + rod actuators with the exposed
# slotted lead-screw micro-actuators (revC_actuator_build.py).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

command -v solidcraft-cli >/dev/null || { echo "solidcraft-cli not found" >&2; exit 1; }
command -v python3 >/dev/null || { echo "python3 not found" >&2; exit 1; }
[ -f dexterous_hand_master.sc ] || { echo "locked Rev B master missing" >&2; exit 1; }

mkdir -p revC/renders exports/revC screenshots/revC_actuators

PALM_STAGE="$(mktemp "${TMPDIR:-/tmp}/revC_palm_stage.XXXXXX.sc")"

echo "[revC] generating palm command batch"
python3 scripts/revC_palm_build.py --out revC/revC_palm_commands.json

echo "[revC] building static palm stage from locked Rev B master"
solidcraft-cli run --in dexterous_hand_master.sc revC/revC_palm_commands.json \
  --save "$PALM_STAGE" --quiet

echo "[revC] generating actuator command batch"
python3 scripts/revC_actuator_build.py --out revC/revC_actuator_commands.json

echo "[revC] building dexterous_hand_revC.sc with exposed lead-screw actuators"
solidcraft-cli run --in "$PALM_STAGE" revC/revC_actuator_commands.json \
  --save dexterous_hand_revC.sc --quiet
rm -f "$PALM_STAGE"

echo "[revC] exporting STEP files"
solidcraft-cli run --in dexterous_hand_revC.sc \
  --param 'index_curl_deg=5 deg' --param 'middle_curl_deg=5 deg' \
  --param 'ring_curl_deg=5 deg' --param 'pinky_curl_deg=5 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=5 deg' \
  --out "$ROOT/exports/revC/hand_revC_pose1_open.step" --quiet

solidcraft-cli run --in dexterous_hand_revC.sc \
  --param 'index_curl_deg=72 deg' --param 'middle_curl_deg=20 deg' \
  --param 'ring_curl_deg=30 deg' --param 'pinky_curl_deg=40 deg' \
  --param 'thumb_opp_deg=65 deg' --param 'thumb_curl_deg=0.4259935485 deg' \
  --out "$ROOT/exports/revC/hand_revC_pose2_pinch.step" --quiet

solidcraft-cli run --in dexterous_hand_revC.sc \
  --param 'index_curl_deg=60 deg' --param 'middle_curl_deg=60 deg' \
  --param 'ring_curl_deg=60 deg' --param 'pinky_curl_deg=60 deg' \
  --param 'thumb_opp_deg=45 deg' --param 'thumb_curl_deg=-10 deg' \
  --out "$ROOT/exports/revC/hand_revC_pose3_grasp.step" --quiet

solidcraft-cli run --in dexterous_hand_revC.sc \
  --param 'index_curl_deg=60 deg' --param 'middle_curl_deg=60 deg' \
  --param 'ring_curl_deg=60 deg' --param 'pinky_curl_deg=60 deg' \
  --param 'thumb_opp_deg=80 deg' --param 'thumb_curl_deg=5 deg' \
  --out "$ROOT/exports/revC/hand_revC_pose4_thumbs_up.step" --quiet

solidcraft-cli exec --in dexterous_hand_revC.sc file.export_step \
  "{\"path\":\"$ROOT/exports/revC/palm_frame_revC.step\",\"bodies\":[\"palm_frame\"]}" \
  >/dev/null

echo "[revC] done: dexterous_hand_revC.sc and exports/revC/*.step"
