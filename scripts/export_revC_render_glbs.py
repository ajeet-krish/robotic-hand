#!/usr/bin/env python3
"""Export the extra Rev C pose GLBs needed by the studio render suite.

Reads dexterous_hand_revC.sc with SolidCraft (never saves over it) and writes
exact posed GLBs into renders/robotic_hand/geometry/:
  - hand_revC_midwave_5_35_65_70.glb   [5, 35, 65, 70, thumb 72, thumb curl 2]
  - hand_revC_index45_4bar.glb         [45, 5, 5, 5, thumb 80, thumb curl 5]
  - hand_revC_index75_cutaway.glb      [75, 5, 5, 5, thumb 80, thumb curl -10]

The four verified pose GLBs are read directly from exports/revC/.
"""

import hashlib
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MASTER = ROOT / "dexterous_hand_revC.sc"
OUT_DIR = ROOT / "renders" / "robotic_hand" / "geometry"

POSES = {
    "hand_revC_midwave_5_35_65_70.glb": [
        5.0, 35.0, 65.0, 70.0, 72.0, 2.0,
    ],
    "hand_revC_index45_4bar.glb": [
        45.0, 5.0, 5.0, 5.0, 80.0, 5.0,
    ],
    "hand_revC_index75_cutaway.glb": [
        75.0, 5.0, 5.0, 5.0, 80.0, -10.0,
    ],
}
PARAM_NAMES = [
    "index_curl_deg",
    "middle_curl_deg",
    "ring_curl_deg",
    "pinky_curl_deg",
    "thumb_opp_deg",
    "thumb_curl_deg",
]


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    before = sha256(MASTER)
    cmds = json.load(open(ROOT / "revC" / "revC_actuator_commands.json"))
    with tempfile.TemporaryDirectory() as td:
        export_json = Path(td) / "export.json"
        for fname, params in POSES.items():
            out = OUT_DIR / fname
            if out.exists() and "--force" not in sys.argv:
                print(f"[skip] {out.relative_to(ROOT)} exists")
                continue
            script = {
                "commands": [
                    {
                        "command": "file.export",
                        "params": {
                            "path": str(out),
                            "format": "glb",
                            "quality": "fine",
                        },
                    }
                ]
            }
            export_json.write_text(json.dumps(script))
            args = [
                "solidcraft-cli",
                "run",
                "--in",
                str(MASTER),
                str(export_json),
                "--quiet",
            ]
            for k, v in zip(PARAM_NAMES, params):
                args += ["--param", f"{k}={v} deg"]
            print(f"[export] {out.relative_to(ROOT)} {params}")
            r = subprocess.run(args, capture_output=True, text=True)
            if r.returncode != 0:
                raise SystemExit(f"SolidCraft export failed: {r.stderr[-1200:]}")
            if not out.exists():
                raise SystemExit(f"expected GLB missing: {out}")
            print(f"  wrote {out.stat().st_size / 1e6:.2f} MB")
    after = sha256(MASTER)
    if before != after:
        raise SystemExit("dexterous_hand_revC.sc hash changed during export")
    print(f"CAD master unchanged sha256={after[:16]}...")


if __name__ == "__main__":
    main()
