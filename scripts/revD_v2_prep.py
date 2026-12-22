#!/usr/bin/env python3
"""Generate the Rev D v2 preparation batch from the locked Rev C master.

Deletes the old finger and thumb V4 subtrees, retains palm_frame, thumb CMC
housing/yoke and CMC pin, applies the Rev D four-bar kinematic parameters,
adds the new q_opp/q_swing/q_pron/q_ip parameters, and syncs the yoke and CMC
pin opposition to q_opp.
"""

import argparse
import json
import os
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REVC = os.path.join(ROOT, "dexterous_hand_revC.sc")

LINK1 = {
    "index": ((-2.457305, -6.75139), 39.601837),
    "middle": ((-2.45982, -6.7583), 42.149889),
    "ring": ((-2.457746, -6.752601), 40.025697),
    "pinky": ((-2.448746, -6.727875), 32.876755),
}
SCALE = {"index": 0.94, "middle": 1.0, "ring": 0.95, "pinky": 0.78}
LINK2_ED = (-3.079, -4.927)
LINK2_LEN_BASE = 26.04791016


def deletion_ids():
    z = zipfile.ZipFile(REVC)
    doc = json.loads(z.read("document.json"))
    fs = doc["features"]
    keep = {"actuator_pins", "act_pin_tmp2", "act_pin_tmp3", "act_pin_tmp4", "actuator_pins_join"}
    ids = [f["id"] for i, f in enumerate(fs) if i <= 254 and f["name"] not in keep]
    ids += [fs[i]["id"] for i in [324] + list(range(325, 374))]
    for f in fs:
        if f["name"] == "RevC_middle_mid_L2E_clear":
            ids.append(f["id"])
    return ids


def build_commands():
    cmds = []

    def add(cmd, **p):
        cmds.append({"command": cmd, "params": p})

    add("timeline.delete", features=deletion_ids())
    add("timeline.edit", feature="JoinCmcYoke",
        set={"tools": ["cyv_riser_l", "cyv_riser_r", "cyv_eye_l", "cyv_eye_r"]})
    add("timeline.suppress", feature="CmcYokeAnchorBore", suppressed=True)
    add("timeline.suppress", feature="CmcYokeAnchorEar", suppressed=True)

    changes = {}
    for fn, (em, l1) in LINK1.items():
        changes[f"{fn}_em_y"] = f"{em[0]:.6f} mm"
        changes[f"{fn}_em_z"] = f"{em[1]:.6f} mm"
        changes[f"{fn}_link1_len"] = f"{l1:.6f} mm"
    changes["link2_ed_y"] = f"{LINK2_ED[0]} mm"
    changes["link2_ed_z"] = f"{LINK2_ED[1]} mm"
    changes["link2_len_base"] = f"{LINK2_LEN_BASE} mm"
    add("parameters.change", changes=changes)

    add("parameters.add", name="thumb_q_opp_deg", expression="-10 deg", unit="deg",
        comment="Rev D v2 thumb opposition about a1, positive swings across palm")
    add("parameters.add", name="thumb_q_swing_deg", expression="5 deg", unit="deg",
        comment="Rev D v2 thumb swing about a2 at P1")
    add("parameters.add", name="thumb_q_pron_deg", expression="-60 deg", unit="deg",
        comment="Rev D v2 coaxial pronation about thumb long axis")
    add("parameters.add", name="thumb_q_ip_deg", expression="5 deg", unit="deg",
        comment="Rev D v2 thumb IP flexion in the pronated plane")
    add("parameters.add", name="thumb_Lp", expression="40.5 mm", unit="mm",
        comment="Rev D final P1 to thumb IP span")
    add("parameters.add", name="thumb_link_A_y", expression="0 mm", unit="mm")
    add("parameters.add", name="thumb_link_A_z", expression="17.5 mm", unit="mm")
    add("parameters.add", name="thumb_link_Ey0", expression="6.25 mm", unit="mm")
    add("parameters.add", name="thumb_link_Ez0", expression="8 mm", unit="mm")
    add(
        "parameters.add",
        name="thumb_link_Ey",
        expression="thumb_link_Ey0 * cos(thumb_q_ip_deg) + thumb_link_Ez0 * sin(thumb_q_ip_deg)",
        unit="mm",
    )
    add(
        "parameters.add",
        name="thumb_link_Ez",
        expression="thumb_Lp - thumb_link_Ey0 * sin(thumb_q_ip_deg) + thumb_link_Ez0 * cos(thumb_q_ip_deg)",
        unit="mm",
    )
    add(
        "parameters.add",
        name="thumb_link_dy",
        expression="thumb_link_Ey - thumb_link_A_y",
        unit="mm",
    )
    add(
        "parameters.add",
        name="thumb_link_dz",
        expression="thumb_link_Ez - thumb_link_A_z",
        unit="mm",
    )
    add(
        "parameters.add",
        name="thumb_link_len",
        expression="sqrt(thumb_link_dy^2 + thumb_link_dz^2)",
        unit="mm",
    )
    add(
        "parameters.add",
        name="thumb_link_psi",
        expression="atan2(thumb_link_dy, thumb_link_dz)",
        unit="deg",
    )

    add("timeline.edit", feature="CmcYokeOppose", set={"angle": "thumb_q_opp_deg"})
    add("timeline.edit", feature="ThumbPinMCPOppose", set={"angle": "thumb_q_opp_deg"})

    return cmds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="revD/revD_v2_prep_commands.json")
    args = ap.parse_args()
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    cmds = build_commands()
    with open(out, "w") as fh:
        json.dump({"commands": cmds}, fh, indent=1)
    print(f"wrote {len(cmds)} commands to {out}")


if __name__ == "__main__":
    main()
