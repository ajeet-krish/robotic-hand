#!/usr/bin/env python3
"""Generate the SolidCraft command batch for the Rev D exposed slotted
lead-screw micro-actuators (actuator_1..actuator_4).

The batch is applied after the Rev C static palm batch (revC_palm_build.py)
and replaces the four plain barrel + rod actuators with one coaxial
stationary sub-group and one translating sub-group per finger:

  stationary: actuator_{k}_housing  (dark motor can / encoder / slotted barrel)
              actuator_{k}_collar   (brass stepped gland collar / wiper)
              actuator_{k}_screw    (steel lead screw, annular thread grooves)
  translating: actuator_{k}_nut        (brass traveling nut + guide key)
              actuator_{k}_slider_rod  (hollow telescoping steel pushrod)
              actuator_{k}_jam_nut     (steel hex jam nut)
              actuator_{k}_clevis      (brass clevis yoke pinned to horn)

Everything is modelled in a canonical actuator frame (Z = actuator axis,
s from the fixed lower anchor pin, +Y = palmar) and then rigidly aligned to
u_act = (P_horn - P_rear) / ||P_horn - P_rear|| by two parametric rotations
(fixed world axes X then Y) and placed by parametric translations. The
translating group gets the additional slide dL = L(curl) - L(5 deg) along
u_act, so the whole stack stays exactly coaxial at every curl angle.
"""

import argparse
import json
import math
import os

FING = {
    "index": dict(k=1, x=-29.25, mz=92.0, rear=(-27.0, -5.0, 24.0), cmax=85),
    "middle": dict(k=2, x=-9.75, mz=96.0, rear=(-12.0, 5.0, 26.0), cmax=85),
    "ring": dict(k=3, x=9.75, mz=93.0, rear=(12.0, -5.0, 26.0), cmax=85),
    "pinky": dict(k=4, x=29.25, mz=86.0, rear=(27.0, 5.0, 24.0), cmax=85),
}

# Stack sizing per finger (mm). s_motor_top / s_barrel_top are derived from
# the locked Rev C kinematics and the exposed-rod gate:
#   s_barrel_top + 2.5 (collar) + 1.5 (min exposed rod) + 2.0 (jam nut)
#   + 6.0 (clevis yoke base) <= L_min  ->  s_barrel_top <= L_min - 12.0
DESIGN = {
    "index": dict(s_motor=16.5, s_barrel=44.55, g_top=1.0, m_top=2.0, m_bot=2.0),
    "middle": dict(s_motor=17.0, s_barrel=45.00, g_top=1.0, m_top=2.0, m_bot=2.0),
    "ring": dict(s_motor=15.5, s_barrel=43.60, g_top=1.0, m_top=2.0, m_bot=2.0),
    "pinky": dict(s_motor=12.0, s_barrel=37.40, g_top=1.0, m_top=2.0, m_bot=2.0),
}

# shared actuator dimensions (mm)
BARREL_OD = 10.0
BARREL_ID = 6.8
SLOT_W = 3.2
SCREW_OD = 3.2
SCREW_GROOVE_ROOT_R = 1.25
SCREW_GROOVE_DEPTH_R = 0.35  # 1.6 - 1.25
SCREW_PITCH = 1.0
NUT_OD = 6.4
NUT_ID = 3.4
ROD_OD = 4.7
ROD_ID = 3.4
COLLAR_BORE = 5.0
COLLAR_H = 2.5
KEY_W = 2.9
KEY_LEN = 4.0
JAM_AF = 6.5
JAM_T = 2.0
YOKE_BASE_BELOW_HORN = 6.0
YOKE_DISC_R = 4.05
YOKE_DISC_H = 1.4
LUG_R = 4.25
LUG_W = 4.6
LUG_BORE = 3.1
BORE_WALL = 1.5  # closed-end wall of the hollow pushrod bore

OLD_FEATURES = ["actuator_1_housing_neck", "actuator_1_housing_cap", "actuator_1_housing_seam", "actuator_1_housing_can", "actuator_1_housing_gearbox", "actuator_1_housing_barrel_outer", "actuator_1_housing_join", "actuator_1_barrel_bore", "actuator_1_slot_sketch", "actuator_1_slot", "actuator_1_collar_flange", "actuator_1_collar_step", "actuator_1_collar_wiper", "actuator_1_collar_join", "actuator_1_collar_bore", "actuator_1_screw_main", "actuator_1_thread_sketch", "actuator_1_thread", "actuator_1_threads", "actuator_1_nut_main", "actuator_1_key_sketch", "actuator_1_key", "actuator_1_nut_bore", "actuator_1_slider_rod_main", "actuator_1_slider_rod_bore", "actuator_1_jam_nut_sketch", "actuator_1_jam_nut", "actuator_1_jam_nut_bore", "actuator_1_clevis_base", "a1_clevis_ear_l_sketch", "actuator_1_clevis_ear_l", "a1_clevis_ear_r_sketch", "actuator_1_clevis_ear_r", "actuator_1_clevis_join", "actuator_1_orient_x", "actuator_1_orient_y", "actuator_1_place_stator", "actuator_1_place_slider", "actuator_1_lug", "actuator_1_join_lug", "actuator_1_anchor_bore", "actuator_1_horn_bore", "actuator_2_housing_neck", "actuator_2_housing_cap", "actuator_2_housing_seam", "actuator_2_housing_can", "actuator_2_housing_gearbox", "actuator_2_housing_barrel_outer", "actuator_2_housing_join", "actuator_2_barrel_bore", "actuator_2_slot_sketch", "actuator_2_slot", "actuator_2_collar_flange", "actuator_2_collar_step", "actuator_2_collar_wiper", "actuator_2_collar_join", "actuator_2_collar_bore", "actuator_2_screw_main", "actuator_2_thread_sketch", "actuator_2_thread", "actuator_2_threads", "actuator_2_nut_main", "actuator_2_key_sketch", "actuator_2_key", "actuator_2_nut_bore", "actuator_2_slider_rod_main", "actuator_2_slider_rod_bore", "actuator_2_jam_nut_sketch", "actuator_2_jam_nut", "actuator_2_jam_nut_bore", "actuator_2_clevis_base", "a2_clevis_ear_l_sketch", "actuator_2_clevis_ear_l", "a2_clevis_ear_r_sketch", "actuator_2_clevis_ear_r", "actuator_2_clevis_join", "actuator_2_orient_x", "actuator_2_orient_y", "actuator_2_place_stator", "actuator_2_place_slider", "actuator_2_lug", "actuator_2_join_lug", "actuator_2_anchor_bore", "actuator_2_horn_bore", "actuator_3_housing_neck", "actuator_3_housing_cap", "actuator_3_housing_seam", "actuator_3_housing_can", "actuator_3_housing_gearbox", "actuator_3_housing_barrel_outer", "actuator_3_housing_join", "actuator_3_barrel_bore", "actuator_3_slot_sketch", "actuator_3_slot", "actuator_3_collar_flange", "actuator_3_collar_step", "actuator_3_collar_wiper", "actuator_3_collar_join", "actuator_3_collar_bore", "actuator_3_screw_main", "actuator_3_thread_sketch", "actuator_3_thread", "actuator_3_threads", "actuator_3_nut_main", "actuator_3_key_sketch", "actuator_3_key", "actuator_3_nut_bore", "actuator_3_slider_rod_main", "actuator_3_slider_rod_bore", "actuator_3_jam_nut_sketch", "actuator_3_jam_nut", "actuator_3_jam_nut_bore", "actuator_3_clevis_base", "a3_clevis_ear_l_sketch", "actuator_3_clevis_ear_l", "a3_clevis_ear_r_sketch", "actuator_3_clevis_ear_r", "actuator_3_clevis_join", "actuator_3_orient_x", "actuator_3_orient_y", "actuator_3_place_stator", "actuator_3_place_slider", "actuator_3_lug", "actuator_3_join_lug", "actuator_3_anchor_bore", "actuator_3_horn_bore", "actuator_4_housing_neck", "actuator_4_housing_cap", "actuator_4_housing_seam", "actuator_4_housing_can", "actuator_4_housing_gearbox", "actuator_4_housing_barrel_outer", "actuator_4_housing_join", "actuator_4_barrel_bore", "actuator_4_slot_sketch", "actuator_4_slot", "actuator_4_collar_flange", "actuator_4_collar_step", "actuator_4_collar_wiper", "actuator_4_collar_join", "actuator_4_collar_bore", "actuator_4_screw_main", "actuator_4_thread_sketch", "actuator_4_thread", "actuator_4_threads", "actuator_4_nut_main", "actuator_4_key_sketch", "actuator_4_key", "actuator_4_nut_bore", "actuator_4_slider_rod_main", "actuator_4_slider_rod_bore", "actuator_4_jam_nut_sketch", "actuator_4_jam_nut", "actuator_4_jam_nut_bore", "actuator_4_clevis_base", "a4_clevis_ear_l_sketch", "actuator_4_clevis_ear_l", "a4_clevis_ear_r_sketch", "actuator_4_clevis_ear_r", "actuator_4_clevis_join", "actuator_4_orient_x", "actuator_4_orient_y", "actuator_4_place_stator", "actuator_4_place_slider", "actuator_4_lug", "actuator_4_join_lug", "actuator_4_anchor_bore", "actuator_4_horn_bore"]  # Rev C actuator block to be replaced in Rev D


def horn(fn, curl):
    f = FING[fn]
    a = math.radians(curl)
    return (
        f["x"],
        11.0 * math.cos(a) + 8.0 * math.sin(a),
        f["mz"] - 11.0 * math.sin(a) + 8.0 * math.cos(a),
    )


def stack(fn):
    f = FING[fn]
    q = DESIGN[fn]
    p5 = horn(fn, 5.0)
    pmax = horn(fn, f["cmax"])
    L5 = math.dist(p5, f["rear"])
    Lmin = math.dist(pmax, f["rear"])
    stroke = L5 - Lmin
    slot_top = q["s_barrel"] - q["g_top"]
    slot_len = stroke + 5.0 + q["m_top"] + q["m_bot"]
    slot_bot = slot_top - slot_len
    nut_top5 = slot_top - q["m_top"]
    nut_bot5 = nut_top5 - 5.0
    rod_top = L5 - YOKE_BASE_BELOW_HORN
    P_len = rod_top - nut_top5
    screw_top = nut_top5 - 1.0
    return dict(
        k=f["k"],
        name=fn,
        x=f["x"],
        mz=f["mz"],
        rear=f["rear"],
        L5=L5,
        Lmin=Lmin,
        stroke=stroke,
        s_motor=q["s_motor"],
        s_barrel=q["s_barrel"],
        g_top=q["g_top"],
        m_top=q["m_top"],
        m_bot=q["m_bot"],
        slot_top=slot_top,
        slot_bot=slot_bot,
        slot_len=slot_len,
        g_bot=slot_bot - q["s_motor"],
        nut_top5=nut_top5,
        nut_bot5=nut_bot5,
        rod_top=rod_top,
        P_len=P_len,
        screw_top=screw_top,
        jam_bot=L5 - 8.0,
        exposed_min=Lmin - 8.0 - (q["s_barrel"] + COLLAR_H),
    )


def fnum(v):
    s = f"{v:.6f}".rstrip("0").rstrip(".")
    return s if s else "0"


def build_commands():
    cmds = []

    def add(cmd, **p):
        cmds.append({"command": cmd, "params": p})

    # - clean old
    add("timeline.delete", features=OLD_FEATURES)

    # Rev D: material and drv_* parameters already exist from Rev C; reuse them
    for fn in FING:
        s = stack(fn)
        add_finger(add, fn, s)

    return cmds


def add_finger(add, fn, s):
    k = s["k"]
    sm = s["s_motor"]
    sb = s["s_barrel"]
    slot_top = s["slot_top"]
    slot_bot = s["slot_bot"]
    nt5 = s["nut_top5"]
    nb5 = s["nut_bot5"]
    rod_top = s["rod_top"]
    P_len = s["P_len"]
    screw_top = s["screw_top"]
    L5 = s["L5"]
    jam_bot = s["jam_bot"]

    B = lambda tag: f"actuator_{k}_{tag}"

    # ============================================================ HOUSING
    # neck from the anchor pin up to the encoder endcap
    add(
        "solid.cylinder",
        name=B("housing_neck"),
        body_name=f"a{k}_hsg_neck_tmp",
        radius=2.2,
        height=6.5,
        base=[0.0, 0.0, 0.0],
        axis=[0, 0, 1],
        operation="new",
    )
    # rear encoder endcap
    add(
        "solid.cylinder",
        name=B("housing_cap"),
        body_name=f"a{k}_hsg_cap_tmp",
        radius=4.90,
        height=2.7,
        base=[0.0, 0.0, 5.5],
        axis=[0, 0, 1],
        operation="new",
    )
    # encoder endcap seam (recessed neck groove)
    add(
        "solid.cylinder",
        name=B("housing_seam"),
        body_name=f"a{k}_hsg_seam_tmp",
        radius=4.55,
        height=0.75,
        base=[0.0, 0.0, 8.0],
        axis=[0, 0, 1],
        operation="new",
    )
    # micro-BLDC motor can
    add(
        "solid.cylinder",
        name=B("housing_can"),
        body_name=B("housing"),
        radius=4.95,
        height=fnum(sm - 0.2 - 8.55),
        base=[0.0, 0.0, 8.55],
        axis=[0, 0, 1],
        operation="new",
    )
    # gearbox step collar
    add(
        "solid.cylinder",
        name=B("housing_gearbox"),
        body_name=f"a{k}_hsg_gearbox_tmp",
        radius=5.10,
        height=2.8,
        base=[0.0, 0.0, sm - 2.8],
        axis=[0, 0, 1],
        operation="new",
    )
    # slotted guide barrel outer tube
    add(
        "solid.cylinder",
        name=B("housing_barrel_outer"),
        body_name=f"a{k}_hsg_barrel_tmp",
        radius=BARREL_OD / 2.0,
        height=fnum(sb - (sm - 0.6)),
        base=[0.0, 0.0, sm - 0.6],
        axis=[0, 0, 1],
        operation="new",
    )
    add(
        "solid.combine",
        name=B("housing_join"),
        target=B("housing"),
        tools=[
            f"a{k}_hsg_neck_tmp",
            f"a{k}_hsg_cap_tmp",
            f"a{k}_hsg_seam_tmp",
            f"a{k}_hsg_gearbox_tmp",
            f"a{k}_hsg_barrel_tmp",
        ],
        operation="join",
        keep_tools=False,
        touching="one_body",
    )
    # barrel chamber bore (ID 6.8) open at the top rim
    add(
        "solid.cylinder",
        name=B("barrel_bore"),
        radius=BARREL_ID / 2.0,
        height=fnum(sb - sm + 1.6),
        base=[0.0, 0.0, sm - 0.6],
        axis=[0, 0, 1],
        operation="cut",
        targets=[B("housing")],
    )
    # palmar (+Y) longitudinal anti-rotation slot with rounded ends
    add(
        "sketch.create",
        plane="XZ",
        offset="2.0 mm",
        name=B("slot_sketch"),
    )
    add(
        "sketch.slot.overall",
        sketch=B("slot_sketch"),
        p0=[0.0, -round(slot_top, 6)],
        p1=[0.0, -round(slot_bot, 6)],
        width=SLOT_W,
    )
    add("sketch.finish")
    add(
        "solid.extrude",
        name=B("slot"),
        sketch=B("slot_sketch"),
        distance="4.2 mm",
        operation="cut",
        targets=[B("housing")],
    )

    # ============================================================ COLLAR
    add(
        "solid.cylinder",
        name=B("collar_flange"),
        body_name=B("collar"),
        radius=5.05,
        height=0.9,
        base=[0.0, 0.0, sb],
        axis=[0, 0, 1],
        operation="new",
    )
    add(
        "solid.cylinder",
        name=B("collar_step"),
        body_name=f"a{k}_collar_step_tmp",
        radius=4.35,
        height=0.7,
        base=[0.0, 0.0, sb + 0.8],
        axis=[0, 0, 1],
        operation="new",
    )
    add(
        "solid.cylinder",
        name=B("collar_wiper"),
        body_name=f"a{k}_collar_wiper_tmp",
        radius=3.75,
        height=1.1,
        base=[0.0, 0.0, sb + 1.4],
        axis=[0, 0, 1],
        operation="new",
    )
    add(
        "solid.combine",
        name=B("collar_join"),
        target=B("collar"),
        tools=[f"a{k}_collar_step_tmp", f"a{k}_collar_wiper_tmp"],
        operation="join",
        keep_tools=False,
        touching="one_body",
    )
    add(
        "solid.cylinder",
        name=B("collar_bore"),
        radius=COLLAR_BORE / 2.0,
        height=2.9,
        base=[0.0, 0.0, sb - 0.2],
        axis=[0, 0, 1],
        operation="cut",
        targets=[B("collar")],
    )

    # ============================================================ SCREW
    add(
        "solid.cylinder",
        name=B("screw_main"),
        body_name=B("screw"),
        radius=SCREW_OD / 2.0,
        height=fnum(screw_top - sm),
        base=[0.0, 0.0, sm],
        axis=[0, 0, 1],
        operation="new",
    )
    z_first = sm + 1.0
    n_grooves = int(math.floor(screw_top - sm - 2.0)) + 1
    # one annular trapezoidal thread groove, revolved about canonical Z
    add(
        "sketch.create",
        plane="YZ",
        name=B("thread_sketch"),
    )
    zc = z_first
    add(
        "sketch.line",
        sketch=B("thread_sketch"),
        points=[
            [SCREW_GROOVE_ROOT_R, zc - 0.14],
            [SCREW_OD / 2.0 + 0.20, zc - 0.36],
            [SCREW_OD / 2.0 + 0.20, zc + 0.36],
            [SCREW_GROOVE_ROOT_R, zc + 0.14],
        ],
        closed=True,
    )
    add("sketch.finish")
    add(
        "solid.revolve",
        name=B("thread"),
        sketch=B("thread_sketch"),
        axis="Z",
        angle="360 deg",
        operation="cut",
        targets=[B("screw")],
    )
    add(
        "solid.pattern.rectangular",
        name=B("threads"),
        features=[B("thread")],
        dir1=[0, 0, 1],
        count1=n_grooves,
        spacing1=f"{fnum(SCREW_PITCH)} mm",
    )

    # ============================================================ NUT + KEY
    add(
        "solid.cylinder",
        name=B("nut_main"),
        body_name=B("nut"),
        radius=NUT_OD / 2.0,
        height=5.0,
        base=[0.0, 0.0, nb5],
        axis=[0, 0, 1],
        operation="new",
    )
    key_z0 = nt5 - 4.5
    add(
        "sketch.create",
        plane="XY",
        offset=f"{fnum(key_z0)} mm",
        name=B("key_sketch"),
    )
    kw = KEY_W / 2.0
    add(
        "sketch.line",
        sketch=B("key_sketch"),
        points=[
            [-kw, 2.4],
            [-kw, 5.2 - 0.38],
            [-kw + 0.38, 5.2],
            [kw - 0.38, 5.2],
            [kw, 5.2 - 0.38],
            [kw, 2.4],
        ],
        closed=True,
    )
    add("sketch.finish")
    add(
        "solid.extrude",
        name=B("key"),
        sketch=B("key_sketch"),
        distance=f"{fnum(KEY_LEN)} mm",
        operation="join",
        targets=[B("nut")],
    )
    add(
        "solid.cylinder",
        name=B("nut_bore"),
        radius=NUT_ID / 2.0,
        height=5.4,
        base=[0.0, 0.0, nb5 - 0.2],
        axis=[0, 0, 1],
        operation="cut",
        targets=[B("nut")],
    )

    # ============================================================ PUSHROD
    add(
        "solid.cylinder",
        name=B("slider_rod_main"),
        body_name=B("slider_rod"),
        radius=ROD_OD / 2.0,
        height=fnum(P_len),
        base=[0.0, 0.0, nt5],
        axis=[0, 0, 1],
        operation="new",
    )
    add(
        "solid.cylinder",
        name=B("slider_rod_bore"),
        radius=ROD_ID / 2.0,
        height=fnum(P_len - BORE_WALL - 0.1),
        base=[0.0, 0.0, nt5 - 0.1],
        axis=[0, 0, 1],
        operation="cut",
        targets=[B("slider_rod")],
    )

    # ============================================================ JAM NUT
    add(
        "sketch.create",
        plane="XY",
        offset=f"{fnum(s['jam_bot'])} mm",
        name=B("jam_nut_sketch"),
    )
    add(
        "sketch.polygon.circumscribed",
        sketch=B("jam_nut_sketch"),
        center=[0.0, 0.0],
        sides=6,
        radius=JAM_AF / 2.0,
        angle=0.0,
    )
    add("sketch.finish")
    add(
        "solid.extrude",
        name=B("jam_nut"),
        sketch=B("jam_nut_sketch"),
        distance=f"{fnum(JAM_T)} mm",
        body_name=B("jam_nut"),
        operation="new",
    )
    add(
        "solid.cylinder",
        name=B("jam_nut_bore"),
        radius=ROD_OD / 2.0 + 0.05,
        height=JAM_T + 0.4,
        base=[0.0, 0.0, jam_bot - 0.2],
        axis=[0, 0, 1],
        operation="cut",
        targets=[B("jam_nut")],
    )

    # ============================================================ CLEVIS
    add(
        "solid.box",
        name=B("clevis_base"),
        body_name=B("clevis"),
        length=6.70,
        width=7.90,
        height=YOKE_DISC_H,
        center=[0.0, 0.0, L5 - YOKE_BASE_BELOW_HORN + YOKE_DISC_H / 2.0],
        operation="new",
    )
    # clevis fork ears: (palmar-perp y, axial z) profile extruded along canonical X
    ear_profile = [
        [-4.15, L5 - 5.2],
        [3.10, L5 - 5.2],
        [3.10, L5 + 2.3],
        [-3.35, L5 + 2.3],
        [-4.15, L5 + 1.05],
    ]
    for side, tag, xoff in ((-1, "l", -3.35), (1, "r", 2.35)):
        add(
            "sketch.create",
            plane="YZ",
            offset=f"{fnum(xoff)} mm",
            name=f"a{k}_clevis_ear_{tag}_sketch",
        )
        add(
            "sketch.line",
            sketch=f"a{k}_clevis_ear_{tag}_sketch",
            points=ear_profile,
            closed=True,
        )
        add("sketch.finish")
        add(
            "solid.extrude",
            name=B(f"clevis_ear_{tag}"),
            sketch=f"a{k}_clevis_ear_{tag}_sketch",
            distance="1.0 mm",
            body_name=f"a{k}_clevis_ear_{tag}_tmp",
            operation="new",
        )
    add(
        "solid.combine",
        name=B("clevis_join"),
        target=B("clevis"),
        tools=[f"a{k}_clevis_ear_l_tmp", f"a{k}_clevis_ear_r_tmp"],
        operation="join",
        keep_tools=False,
        touching="one_body",
    )

    # ============================================================ ALIGN + PLACE
    all_bodies = [
        B("housing"),
        B("collar"),
        B("screw"),
        B("nut"),
        B("slider_rod"),
        B("jam_nut"),
        B("clevis"),
    ]
    stator = [B("housing"), B("collar"), B("screw")]
    slider = [B("nut"), B("slider_rod"), B("jam_nut"), B("clevis")]
    add(
        "solid.move",
        name=f"actuator_{k}_orient_x",
        bodies=all_bodies,
        origin=[0, 0, 0],
        axis=[1, 0, 0],
        angle=f"{fn}_drv_ax",
    )
    add(
        "solid.move",
        name=f"actuator_{k}_orient_y",
        bodies=all_bodies,
        origin=[0, 0, 0],
        axis=[0, 1, 0],
        angle=f"{fn}_drv_ay",
    )
    add(
        "solid.move",
        name=f"actuator_{k}_place_stator",
        bodies=stator,
        translate=[f"{fn}_rear_x", f"{fn}_rear_y", f"{fn}_rear_z"],
    )
    add(
        "solid.move",
        name=f"actuator_{k}_place_slider",
        bodies=slider,
        translate=[
            f"{fn}_rear_x + {fn}_drv_ux * {fn}_drv_dL",
            f"{fn}_rear_y + {fn}_drv_uy * {fn}_drv_dL",
            f"{fn}_rear_z + {fn}_drv_uz * {fn}_drv_dL",
        ],
    )

    # ============================================================ WORLD OPS
    # base clevis lug along world X on the lower palm anchor pin
    add(
        "solid.cylinder",
        name=B("lug"),
        body_name=f"a{k}_lug_tmp",
        radius=LUG_R,
        height=LUG_W,
        base=[f"{fn}_rear_x - {fnum(LUG_W / 2.0)} mm", f"{fn}_rear_y", f"{fn}_rear_z"],
        axis=[1, 0, 0],
        operation="new",
    )
    add(
        "solid.combine",
        name=B("join_lug"),
        target=B("housing"),
        tools=[f"a{k}_lug_tmp"],
        operation="join",
        keep_tools=False,
        touching="one_body",
    )
    add(
        "solid.cylinder",
        name=B("anchor_bore"),
        radius=LUG_BORE / 2.0,
        height=8.0,
        base=[f"{fn}_rear_x - 4 mm", f"{fn}_rear_y", f"{fn}_rear_z"],
        axis=[1, 0, 0],
        operation="cut",
        targets=[B("housing")],
    )
    # clevis pin bore along world X on the moving horn pin
    add(
        "solid.cylinder",
        name=B("horn_bore"),
        radius=LUG_BORE / 2.0,
        height=8.0,
        base=[f"{fn}_x - 4 mm", f"{fn}_horn_y", f"{fn}_horn_z"],
        axis=[1, 0, 0],
        operation="cut",
        targets=[B("clevis")],
    )

    # ============================================================ MATERIALS
    add(
        "material.assign",
        bodies=[B("housing")],
        material="Anodized 7075 Dark Gray",
    )
    add(
        "material.assign",
        bodies=[B("collar"), B("nut"), B("clevis")],
        material="C36000 Brass",
    )
    add(
        "material.assign",
        bodies=[B("screw"), B("slider_rod"), B("jam_nut")],
        material="17-4PH Steel",
    )


def main():
    ap = argparse.ArgumentParser(
        description="Generate Rev C actuator SolidCraft command batch"
    )
    ap.add_argument(
        "--out",
        default="revD/revD_actuator_commands.json",
        help="output JSON batch path",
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
