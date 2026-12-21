#!/usr/bin/env python3
"""Generate the SolidCraft command batch for the Rev C static palm redesign.

The batch is applied to dexterous_hand_master.sc (locked Rev B) to produce
dexterous_hand_revC.sc. It:

- suppresses the pose-dependent PalmClearance_* combines, the old sliver cut,
  the Rev B upper knuckle blocks/bores/clevis slots/link1 reliefs, and three
  pose-fragile features (middle_mid_link2E_clear and the two 0.74 mm proximal
  chamfers).
- shortens actuator_4 barrel to 44 mm (approval 2026-12-21) so the pinky clears
  its actuator above 65 deg curl; the pinky rod length and barrel end follow the
  new pinky_barrel_len parameter.
- steps the palmar front face back to Y = -4 above Z = 72 with an R2.5 cove,
  adds a continuous 10 mm dorsal bridge (Y -14..-4) with stepped deck
  (index 83, middle 87, ring 84, pinky 77, i.e. mcp_z - 9).
- adds discrete MCP cheek pedestals (2.05 mm thick, R4.3 bosses) and link1
  ground anchor ears (1.30 mm thick, R4.5 bosses), static rear-eye pockets,
  side-rail barrel corner trims, the actuator_4 ulnar relief, re-created MCP
  and anchor bores, 3.2 mm link1 arc slots, and R2.0 pedestal root fillets.
- replaces the pose-fragile middle_mid_link2E clearance cut with a pose-stable
  Ø3.3 mm cut entering from the +X face of middle_middle.
- polish pass: extends the deck trim across the full palm width so the outer
  dorsal side-rail tops sit flush with the Index (83 mm, -X) and Pinky (77 mm,
  +X) decks, adds R4.0 blends on both outer upper rail corners, and fills the
  triangular pinhole between the MCP and link1 pin-boss lobes on every
  double-lobed cheek with a solid web (RevC_*_cheek_web).
"""

import argparse
import json
import math
import os

LP0 = 44.0
FING = {
    "index": dict(
        x=-29.25,
        mz=92.0,
        ls=-1,
        link_xoff=-4.85,
        deck=83.0,
        scale=0.94,
        em=(-3.698928, -8.606065),
        L1=38.255129,
        rear=(-27.0, -5.0, 24.0),
    ),
    "middle": dict(
        x=-9.75,
        mz=96.0,
        ls=-1,
        link_xoff=-4.85,
        deck=87.0,
        scale=1.00,
        em=(-4.010047, -8.477065),
        L1=41.007963,
        rear=(-12.0, 5.0, 26.0),
    ),
    "ring": dict(
        x=9.75,
        mz=93.0,
        ls=1,
        link_xoff=4.85,
        deck=84.0,
        scale=0.95,
        em=(-3.753593, -8.584332),
        L1=38.714646,
        rear=(12.0, -5.0, 26.0),
    ),
    "pinky": dict(
        x=29.25,
        mz=86.0,
        ls=1,
        link_xoff=4.85,
        deck=77.0,
        scale=0.78,
        em=(-2.677398, -8.909770),
        L1=30.920061,
        rear=(27.0, 5.0, 24.0),
    ),
}


def psi_of(f, curl):
    s = f["scale"]
    Lp = LP0 * s
    emy, emz = f["em"]
    L1 = f["L1"]
    Py = Lp * math.sin(math.radians(curl))
    Pz = Lp * math.cos(math.radians(curl))
    dy = 7.0 - Py
    dz = -4.0 - Pz
    D = math.hypot(dy, dz)
    r1 = math.hypot(emy, emz)
    chi = math.degrees(math.acos((D * D + r1 * r1 - L1 * L1) / (2 * D * r1)))
    phie = math.degrees(math.atan2(emy, emz))
    thetad = math.degrees(math.atan2(dy, dz))
    gamma = thetad + chi - phie
    Ey = Py + emy * math.cos(math.radians(gamma)) + emz * math.sin(math.radians(gamma))
    Ez = (
        f["mz"]
        + Pz
        - emy * math.sin(math.radians(gamma))
        + emz * math.cos(math.radians(gamma))
    )
    Ay = 7.0
    Az = f["mz"] - 4.0
    return math.degrees(math.atan2(Ey - Ay, Ez - Az))


def build_commands():
    cmds = []

    def add(cmd, **p):
        cmds.append({"command": cmd, "params": p})

    suppress = [
        "PalmClearance_index",
        "PalmClearance_middle",
        "PalmClearance_ring",
        "PalmClearance_pinky",
        "PalmClearanceActuators",
        "PalmArchSliverCleanup",
        "PalmClearanceThumb",
        "Knuckle_index",
        "Knuckle_middle",
        "Knuckle_ring",
        "Knuckle_pinky",
        "JoinKnuckles",
        "index_clevis_slot",
        "middle_clevis_slot",
        "ring_clevis_slot",
        "pinky_clevis_slot",
        "index_mcp_bore",
        "middle_mcp_bore",
        "ring_mcp_bore",
        "pinky_mcp_bore",
        "index_anchor_bore",
        "middle_anchor_bore",
        "ring_anchor_bore",
        "pinky_anchor_bore",
        "index_link1_ear_relief",
        "middle_link1_ear_relief",
        "ring_link1_ear_relief",
        "pinky_link1_ear_relief",
        "middle_mid_link2E_clear",
        "middle_proximal_chamfer0.74",
        "pinky_proximal_chamfer0.74",
    ]
    add("timeline.suppress", features=suppress, suppressed=True)

    add(
        "parameters.add",
        name="pinky_barrel_len",
        expression="44 mm",
        unit="mm",
        comment="Rev C: actuator_4 barrel shortened from 48 mm to clear pinky proximal above 65 deg curl",
    )
    add(
        "parameters.change",
        changes={
            "pinky_rod_len": "pinky_act_len - pinky_barrel_len - barrel_start_offset",
            "pinky_barrel_end_x": "pinky_rear_x + pinky_act_ux * (pinky_barrel_len + barrel_start_offset)",
            "pinky_barrel_end_y": "pinky_rear_y + pinky_act_uy * (pinky_barrel_len + barrel_start_offset)",
            "pinky_barrel_end_z": "pinky_rear_z + pinky_act_uz * (pinky_barrel_len + barrel_start_offset)",
        },
    )
    add(
        "timeline.edit",
        feature="actuator_4_barrel_main",
        set={"height": "pinky_barrel_len"},
    )

    # step-back: vertical step at Z=72 with R2.5 internal cove fillet
    R_FILLET = 2.5
    Cy = -4.0 + R_FILLET
    Cz = 72.0 + R_FILLET
    Dpt = (-4.0, Cz)
    Ept = (-4.0 + R_FILLET, 72.0)
    add("sketch.create", plane="YZ", offset="-60 mm", name="RevC_StepBackSketch")
    add(
        "sketch.line",
        sketch="RevC_StepBackSketch",
        points=[[25.0, 72.0], [25.0, 115.0], [-4.0, 115.0], [-4.0, Cz]],
    )
    add(
        "sketch.arc.center_point",
        sketch="RevC_StepBackSketch",
        center=[Cy, Cz],
        start=[Dpt[0], Dpt[1]],
        end=[Ept[0], Ept[1]],
        clockwise=False,
    )
    add(
        "sketch.line",
        sketch="RevC_StepBackSketch",
        points=[[Ept[0], Ept[1]], [25.0, 72.0]],
    )
    add("sketch.finish")
    add(
        "solid.extrude",
        sketch="RevC_StepBackSketch",
        distance="120 mm",
        operation="cut",
        targets=["palm_frame"],
        name="RevC_StepBackCut",
    )

    def xz(pts):
        return [[x, -z] for x, z in pts]

    bridge = [
        (-39.5, 72.0),
        (-39.5, 83.0),
        (-19.5, 83.0),
        (-19.5, 87.0),
        (0.0, 87.0),
        (0.0, 84.0),
        (19.5, 84.0),
        (19.5, 77.0),
        (39.5, 77.0),
        (39.5, 72.0),
    ]
    add("sketch.create", plane="XZ", offset="-14 mm", name="RevC_BridgeSketch")
    add("sketch.line", sketch="RevC_BridgeSketch", points=xz(bridge), closed=True)
    add("sketch.finish")
    add(
        "solid.extrude",
        sketch="RevC_BridgeSketch",
        distance="10 mm",
        operation="new",
        body_name="RevC_bridge_tmp",
        name="RevC_BridgeBody",
    )
    add(
        "solid.combine",
        target="palm_frame",
        tools=["RevC_bridge_tmp"],
        operation="join",
        keep_tools=False,
        name="RevC_JoinBridge",
    )

    trim = [
        (-52.0, 83.0),
        (-19.5, 83.0),
        (-19.5, 87.0),
        (0.0, 87.0),
        (0.0, 84.0),
        (19.5, 84.0),
        (19.5, 77.0),
        (52.0, 77.0),
        (52.0, 115.0),
        (-52.0, 115.0),
    ]
    add("sketch.create", plane="XZ", offset="-25 mm", name="RevC_DeckTrimSketch")
    add("sketch.line", sketch="RevC_DeckTrimSketch", points=xz(trim), closed=True)
    add("sketch.finish")
    add(
        "solid.extrude",
        sketch="RevC_DeckTrimSketch",
        distance="50 mm",
        operation="cut",
        targets=["palm_frame"],
        name="RevC_DeckTrimCut",
    )

    # static rear-eye clearance pockets
    for fn, f in FING.items():
        rx, ry, rz = f["rear"]
        add(
            "solid.cylinder",
            diameter="9.0 mm",
            height="5.0 mm",
            base=[f"{rx - 2.5:.4f} mm", f"{ry} mm", f"{rz} mm"],
            axis=[1, 0, 0],
            operation="cut",
            targets=["palm_frame"],
            name=f"RevC_{fn}_rear_eye_pocket",
        )

    # upper window corner trims at the side rails (nominal |X| >= 34.3 kept clear)
    add(
        "solid.box",
        length="4.3 mm",
        width="20 mm",
        height="18 mm",
        center=["-32.15 mm", "10 mm", "69 mm"],
        operation="cut",
        targets=["palm_frame"],
        name="RevC_radial_corner_trim",
    )
    add(
        "solid.box",
        length="4.3 mm",
        width="20 mm",
        height="18 mm",
        center=["32.15 mm", "10 mm", "69 mm"],
        operation="cut",
        targets=["palm_frame"],
        name="RevC_ulnar_corner_trim",
    )

    # static ulnar side rail relief for actuator_4 barrel sweep below Z=72
    add(
        "solid.box",
        length="0.30 mm",
        width="10 mm",
        height="7 mm",
        center=["34.45 mm", "5 mm", "68.5 mm"],
        operation="cut",
        targets=["palm_frame"],
        name="RevC_actuator4_ulnar_relief",
    )

    # pose-stable replacement for middle_mid_link2E_clear
    add(
        "solid.cylinder",
        diameter="(pin_bore_d + 0.2 mm)",
        height="9 mm",
        base=["middle_x + 5.75 mm", "middle_L2_E_yw", "middle_L2_E_zw"],
        axis=[-1, 0, 0],
        operation="cut",
        targets=["middle_middle"],
        name="RevC_middle_mid_L2E_clear",
    )

    # pedestals: MCP cheek towers and link1 anchor ears
    R_MCP = 4.3
    R_ANC = 4.5
    for fn, f in FING.items():
        x = f["x"]
        mz = f["mz"]
        ls = f["ls"]
        deck = f["deck"]
        az = mz - 4.0
        parts = []
        for side in (-1, 1):
            if side == -1:
                x_start = x - 7.75
                thick = 2.05
            else:
                x_start = x + 5.70
                thick = 2.05
            xc = x_start + thick / 2.0
            b = f"RevC_{fn}_cheek{side}"
            add(
                "solid.cylinder",
                diameter=f"{2 * R_MCP} mm",
                height=f"{thick} mm",
                base=[f"{x_start:.4f} mm", "0 mm", f"{mz} mm"],
                axis=[1, 0, 0],
                operation="new",
                body_name=f"{b}_boss",
                name=f"{b}_boss",
            )
            add(
                "solid.box",
                length=f"{thick} mm",
                width="6 mm",
                height=f"{mz - 72.0} mm",
                center=[f"{xc:.4f} mm", "-7 mm", f"{(mz + 72.0) / 2:.4f} mm"],
                operation="new",
                body_name=f"{b}_root",
                name=f"{b}_root",
            )
            add(
                "solid.box",
                length=f"{thick} mm",
                width="5 mm",
                height=f"{mz - deck:.4f} mm",
                center=[f"{xc:.4f} mm", "-2.5 mm", f"{(mz + deck) / 2:.4f} mm"],
                operation="new",
                body_name=f"{b}_stem",
                name=f"{b}_stem",
            )
            parts += [f"{b}_boss", f"{b}_root", f"{b}_stem"]
            if side == ls:
                add(
                    "solid.box",
                    length=f"{thick} mm",
                    width="16.5 mm",
                    height=f"{az - deck:.4f} mm",
                    center=[f"{xc:.4f} mm", "3.25 mm", f"{(az + deck) / 2:.4f} mm"],
                    operation="new",
                    body_name=f"{b}_arm",
                    name=f"{b}_arm",
                )
                parts.append(f"{b}_arm")
        if ls < 0:
            ax_start = x - 7.75
        else:
            ax_start = x + 6.45
        athick = 1.30
        ay = 7.0
        add(
            "solid.cylinder",
            diameter=f"{2 * R_ANC} mm",
            height=f"{athick} mm",
            base=[f"{ax_start:.4f} mm", f"{ay} mm", f"{az} mm"],
            axis=[1, 0, 0],
            operation="new",
            body_name=f"RevC_{fn}_anchor_boss",
            name=f"RevC_{fn}_anchor_boss",
        )
        parts.append(f"RevC_{fn}_anchor_boss")
        # solid cheek web closing the triangular gap between the MCP and anchor lobes
        add(
            "solid.box",
            length=f"{athick} mm",
            width="2.4 mm",
            height="1.8 mm",
            center=[f"{ax_start + athick / 2:.4f} mm", "2 mm", f"{az - 0.1:.4f} mm"],
            operation="new",
            body_name=f"RevC_{fn}_cheek_web",
            name=f"RevC_{fn}_cheek_web",
        )
        parts.append(f"RevC_{fn}_cheek_web")
        add(
            "solid.combine",
            target=parts[0],
            tools=parts[1:],
            operation="join",
            keep_tools=False,
            touching="one_body",
            name=f"RevC_{fn}_pedestal_join",
        )
        add(
            "solid.combine",
            target="palm_frame",
            tools=[parts[0]],
            operation="join",
            keep_tools=False,
            name=f"RevC_{fn}_pedestal_attach",
        )
        add(
            "solid.cylinder",
            diameter="pin_bore_d",
            height="18 mm",
            base=[f"{x - 9.0:.4f} mm", "0 mm", f"{mz} mm"],
            axis=[1, 0, 0],
            operation="cut",
            targets=["palm_frame"],
            name=f"RevC_{fn}_mcp_bore",
        )
        add(
            "solid.cylinder",
            diameter="pin_bore_d",
            height="18 mm",
            base=[f"{x - 9.0:.4f} mm", "7 mm", f"{mz - 4.0} mm"],
            axis=[1, 0, 0],
            operation="cut",
            targets=["palm_frame"],
            name=f"RevC_{fn}_anchor_bore",
        )

    # link1 arc slots, 3.2 mm wide, swept capsule plus 0.5 mm clearance
    R_BAR = 2.75
    R_CLR = 0.5
    R = R_BAR + R_CLR
    for fn, f in FING.items():
        x = f["x"]
        mz = f["mz"]
        xoff = f["link_xoff"]
        L = f["L1"]
        Ay = 7.0
        Az = mz - 4.0
        a0 = min(psi_of(f, 0.0), psi_of(f, 90.0)) - 0.05
        a1 = max(psi_of(f, 0.0), psi_of(f, 90.0)) + 0.05

        def u(deg):
            return (math.sin(math.radians(deg)), math.cos(math.radians(deg)))

        def P(base, deg, rad):
            sx, sz = u(deg)
            return [base[0] + rad * sx, base[1] + rad * sz]

        A = (Ay, Az)
        E0 = (Ay + L * u(a0)[0], Az + L * u(a0)[1])
        E1 = (Ay + L * u(a1)[0], Az + L * u(a1)[1])
        P_out0 = P(A, a0, L + R)
        P_out1 = P(A, a1, L + R)
        P_side1 = P(E1, a1 + 90.0, R)
        P_side1_in = P(A, a1 + 90.0, R)
        P_start_in = P(A, a0 - 90.0, R)
        P_side0 = P(E0, a0 - 90.0, R)
        xs = x + xoff - 1.6
        sname = f"RevC_{fn}_link1_slot_sketch"
        add("sketch.create", plane="YZ", offset=f"{xs:.4f} mm", name=sname)
        add(
            "sketch.arc.center_point",
            sketch=sname,
            center=[A[0], A[1]],
            start=P_out0,
            end=P_out1,
            clockwise=True,
        )
        add(
            "sketch.arc.center_point",
            sketch=sname,
            center=[E1[0], E1[1]],
            start=P_out1,
            end=P_side1,
            clockwise=True,
        )
        add("sketch.line", sketch=sname, points=[P_side1, P_side1_in])
        add(
            "sketch.arc.center_point",
            sketch=sname,
            center=[A[0], A[1]],
            start=P_side1_in,
            end=P_start_in,
            clockwise=True,
        )
        add("sketch.line", sketch=sname, points=[P_start_in, P_side0])
        add(
            "sketch.arc.center_point",
            sketch=sname,
            center=[E0[0], E0[1]],
            start=P_side0,
            end=P_out0,
            clockwise=True,
        )
        add("sketch.finish")
        add(
            "solid.extrude",
            sketch=sname,
            distance="3.2 mm",
            operation="cut",
            targets=["palm_frame"],
            name=f"RevC_{fn}_link1_slot",
        )

    # pedestal root blend fillets, R2.0, one edge per feature
    for fn, f in FING.items():
        x = f["x"]
        deck = f["deck"]
        for side in (-1, 1):
            if side == -1:
                xs = x - 7.75
            else:
                xs = x + 5.70
            t = 2.05
            xc = xs + t / 2.0
            for tag, pt in [
                ("backY", [xc, -10.0, deck]),
                ("sideLo", [xs, -7.0, deck]),
                ("sideHi", [xs + t, -7.0, deck]),
                ("frontY", [xc, -4.0, deck]),
            ]:
                add(
                    "solid.fillet",
                    name=f"RevC_{fn}_s{side}_root_{tag}",
                    edges=[pt],
                    radius="2.0 mm",
                )

    # outer dorsal rail upper corner blends, R4.0 (radial -X at Index deck 83, ulnar +X at Pinky deck 77)
    add(
        "solid.fillet",
        name="RevC_outer_corner_radial",
        edges=[[-43.63, -9.0, 83.0]],
        radius="4.0 mm",
    )
    add(
        "solid.fillet",
        name="RevC_outer_corner_ulnar",
        edges=[[44.0, -9.0, 77.0]],
        radius="4.0 mm",
    )

    return cmds


def main():
    ap = argparse.ArgumentParser(
        description="Generate Rev C palm SolidCraft command batch"
    )
    ap.add_argument(
        "--out", default="revC/revC_palm_commands.json", help="output JSON batch path"
    )
    args = ap.parse_args()
    cmds = build_commands()
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump({"commands": cmds}, fh, indent=1)
    print(f"wrote {len(cmds)} commands to {out}")


if __name__ == "__main__":
    main()
