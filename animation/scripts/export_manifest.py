#!/usr/bin/env python3
"""Build the unique SolidCraft geometry export list for schedule.json.

Geometry states are deduplicated by their six pose parameters, so repeated
states (open appears several times) reuse one exported GLB. Writes
animation/build/export_manifest.json with:
  states: [{index, name, params, file, changes}] unique param states
  schedule_to_state: [state index per schedule key]
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ANIM = ROOT / "animation"
SCHED = ANIM / "assets" / "geo" / "schedule.json"
PARAMS = [
    "index_curl_deg",
    "middle_curl_deg",
    "ring_curl_deg",
    "pinky_curl_deg",
    "thumb_opp_deg",
    "thumb_curl_deg",
]


def build(sched):
    states, by_tuple, mapping = [], {}, []
    for k in sched["keys"]:
        p = [float(x) for x in k["params"]]
        key = tuple(p)
        if key not in by_tuple:
            by_tuple[key] = len(states)
            states.append(
                {
                    "index": len(states),
                    "name": k["name"],
                    "params": k["params"],
                    "file": f"geo_{len(states):02d}_{k['name']}.glb",
                    "changes": {PARAMS[i]: f"{k['params'][i]} deg" for i in range(6)},
                }
            )
        mapping.append(by_tuple[key])
    return states, mapping


if __name__ == "__main__":
    sched = json.loads(SCHED.read_text())
    states, mapping = build(sched)
    dest = ANIM / "build" / "export_manifest.json"
    dest.write_text(
        json.dumps({"states": states, "schedule_to_state": mapping}, indent=1) + "\n"
    )
    print(
        f"{len(states)} unique geometry states for {len(mapping)} schedule keys -> {dest}"
    )
    for s in states:
        print(s["index"], s["file"], s["params"])
