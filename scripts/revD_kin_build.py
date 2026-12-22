#!/usr/bin/env python3
"""Generate the Rev D kinematic retune and clevis slot clearance batch.

Applies to a copy of dexterous_hand_revC.sc. Retunes the four-bar link1
and link2 ear offsets, center-to-center lengths, link sketches, link end
bores, and widens the PIP and DIP clevis slots to 7.0 mm for 0.50 mm
per-side tongue clearance.
"""

import argparse
import json
import os

LINK1 = {
    "index": ((-2.457305, -6.75139), 39.601837),
    "middle": ((-2.45982, -6.7583), 42.149889),
    "ring": ((-2.457746, -6.752601), 40.025697),
    "pinky": ((-2.448746, -6.727875), 32.876755),
}
SCALE = {"index": 0.94, "middle": 1.0, "ring": 0.95, "pinky": 0.78}
LINK2_ED = (-3.079, -4.927)
LINK2_LEN_BASE = 26.04791016
SLOT_W = "7 mm"


def build_commands():
    cmds = []

    def add(cmd, **p):
        cmds.append({"command": cmd, "params": p})

    changes = {}
    for fn, (em, l1) in LINK1.items():
        changes[f"{fn}_em_y"] = f"{em[0]:.6f} mm"
        changes[f"{fn}_em_z"] = f"{em[1]:.6f} mm"
        changes[f"{fn}_link1_len"] = f"{l1:.6f} mm"
    changes["link2_ed_y"] = f"{LINK2_ED[0]} mm"
    changes["link2_ed_z"] = f"{LINK2_ED[1]} mm"
    changes["link2_len_base"] = f"{LINK2_LEN_BASE} mm"
    add("parameters.change", changes=changes)

    for fn, (em, l1) in LINK1.items():
        s = SCALE[fn]
        l2 = LINK2_LEN_BASE * s
        for tag, length in (("Link1", l1), ("Link2", l2)):
            sk = f"{fn.capitalize()}{tag}Profile"
            add("sketch.edit", sketch=sk)
            for pt, x in (("p2", 2.75), ("p3", -2.75), ("a1.center", 0.0)):
                add("sketch.move_point", sketch=sk, point=pt, to=[x, length])
            add("sketch.move_point", sketch=sk, point="p5", to=[0.0, length / 2.0])
            add("sketch.finish")
            bore = f"{fn}_{tag.lower()}_bore_{'E' if tag == 'Link1' else 'E'}"
            if tag == "Link1":
                bore = f"{fn}_link1_bore_E"
            else:
                bore = f"{fn}_link2_bore_E"
            add("timeline.edit", feature=bore, set={"base": ["-2 mm", 0.0, length]})

    # Widen PIP and DIP clevis slots from 6.5 mm to 7.0 mm (0.50 mm side gap)
    for fn in LINK1:
        add("timeline.edit", feature=f"{fn}_proximal_pip_slot", set={"length": SLOT_W})
        add("timeline.edit", feature=f"{fn}_middle_dip_slot", set={"length": SLOT_W})

    return cmds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="revD/revD_kin_commands.json")
    args = ap.parse_args()
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    cmds = build_commands()
    with open(out, "w") as fh:
        json.dump({"commands": cmds}, fh, indent=1)
    print(f"wrote {len(cmds)} commands to {out}")


if __name__ == "__main__":
    main()
