#!/usr/bin/env bash
# Regenerate the SolidCraft JSON command batches for the humanoid hand.
#
# This script only runs the Python generators. Applying the resulting batches
# to dexterous_hand_master.sc requires the SolidCraft MCP tools, so running
# this script alone does not modify the master design.
#
# The generators write into the SolidCraft session temp folder that is
# embedded as the TMP constant in each script. If the active session uses a
# different folder, update that constant first.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

echo "[preflight] checking python3 and dependencies"
command -v python3 >/dev/null || { echo "python3 not found" >&2; exit 1; }
python3 - <<'EOF' || { echo "numpy and scipy are required by the generator scripts" >&2; exit 1; }
import numpy, scipy
EOF

TMP="$(grep -ho '/private/var/folders/[^"]*' scripts/v2_params_gen.py | head -n 1 || true)"
if [ -z "$TMP" ] || [ ! -d "$TMP" ]; then
  echo "SolidCraft temp folder not found: ${TMP:-<none>}" >&2
  echo "Start a SolidCraft session and align the TMP constant in the scripts." >&2
  exit 1
fi
echo "[gen] output folder: $TMP"

run_gen() {
  echo "[gen] python3 $*"
  python3 "$@"
}

# Parameter and geometry batches that take no arguments.
run_gen scripts/v2_params_gen.py
run_gen scripts/v2_thumb_params_gen.py
run_gen scripts/v2_thumb_gen.py

# Per-finger geometry batches for all four finger configurations.
run_gen scripts/v2_finger_gen.py index middle ring pinky

# Staged thumb build batches.
for stage in params yoke prox dist link1 pins act5; do
  run_gen scripts/v2_thumb_build.py "$stage"
done

# V3 thumb batches, including the dynamic clearance stage.
for stage in params yoke prox dist link1 pins dyn all; do
  run_gen scripts/v3_thumb_build.py "$stage"
done

# Actuator 5 batches.
for stage in params horn act5 carve; do
  run_gen scripts/v2_act5_build.py "$stage"
done

echo "[validate] checking generated JSON files"
python3 - "$TMP" <<'EOF'
import json, os, sys
tmp = sys.argv[1]
expected = [
    "v2_params.json",
    "v2_thumb_params.json",
    "v2_thumb_geom.json",
]
expected += [f"v2_finger_{n}.json" for n in ("index", "middle", "ring", "pinky")]
expected += [f"v2_thumb_{s}.json" for s in ("params", "yoke", "prox", "dist", "link1", "pins", "act5")]
expected += [f"v3_thumb_{s}.json" for s in ("params", "yoke", "prox", "dist", "link1", "pins", "dyn", "all")]
expected += [f"v2_act5_{s}.json" for s in ("params", "horn", "act5", "carve")]
missing, bad = [], []
for name in expected:
    path = os.path.join(tmp, name)
    if not os.path.isfile(path):
        missing.append(name)
        continue
    try:
        with open(path) as fh:
            json.load(fh)
    except Exception as exc:
        bad.append(f"{name}: {exc}")
if missing:
    print("missing outputs:", ", ".join(missing))
if bad:
    print("invalid JSON:", "; ".join(bad))
if missing or bad:
    sys.exit(1)
print(f"validated {len(expected)} JSON command batches in {tmp}")
EOF

echo "[done] batches regenerated. Applying them to dexterous_hand_master.sc"
echo "       still requires the SolidCraft MCP tools."
