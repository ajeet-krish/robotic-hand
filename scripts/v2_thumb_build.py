"""V2 thumb + actuator_5 generator for SolidCraft (batch JSON output)."""

import numpy as np, math, json, os, sys

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import thumb_study as ts
from thumb_geom import *
from thumb_study import loop, C, M0, A_AX, V0, W0, U0, Q, LP, LD, ET_Y, ET_Z, L1

TMP = "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"

# ---- design constants ----
BALL_THETA = -60.0
BALL_R = 13.0
BALL_AX = 6.25
BALL_RAD = 2.2
R_ROT = 6.5
R_EAR = 4.2
R_BRIDGE = 2.4
ARM_S = -5.2
BRIDGE_END = -0.8
R_ARM = 1.8
ARM_THETA = 150.0
ARM_AX = 7.0

TAB_R = 1.6
XOFF = -6.0
REAR = (2.0, -3.0, 24.0)  # actuator_5 rear

e_x = np.array([1.0, 0, 0])
pvec = np.array([0.0, math.cos(math.radians(44.8)), -math.sin(math.radians(44.8))])


def u_of(th):
    return math.cos(math.radians(th)) * e_x + math.sin(math.radians(th)) * pvec


Pbr = M0 - 9.1 * U0
B5 = C + BALL_AX * A_AX + BALL_R * u_of(BALL_THETA)
A0 = M0 + 7 * W0 - 4 * U0
q_from = C + ARM_AX * A_AX + R_ROT * u_of(ARM_THETA)
q_to = Pbr + ARM_S * V0


def n(x, k=6):
    return [round(float(v), k) for v in x]


def nn(x):
    return [round(float(v), 9) for v in x]


def cmd_list():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    # ---------------- parameters ----------------
    add("parameters.change", name="thumb_rear_x", expression=f"{REAR[0]} mm")
    add("parameters.change", name="thumb_rear_y", expression=f"{REAR[1]} mm")
    add("parameters.change", name="thumb_rear_z", expression=f"{REAR[2]} mm")
    v5 = B5 - C
    ay, az = A_AX[1], A_AX[2]
    vx, vy, vz = v5
    A_ = ay * vz - az * vy
    dot_ = ay * vy + az * vz
    add(
        "parameters.change",
        name="thumb_horn_x",
        expression=f"thumb_cmc_x + ({vx:.12f}) * cos(thumb_opp_rot) + ({A_:.12f}) * sin(thumb_opp_rot)",
    )
    add(
        "parameters.change",
        name="thumb_horn_y",
        expression=f"thumb_cmc_y + ({vy:.12f}) * cos(thumb_opp_rot) + ({az * vx:.12f}) * sin(thumb_opp_rot) + ({ay * dot_:.12f}) * (1 - cos(thumb_opp_rot))",
    )
    add(
        "parameters.change",
        name="thumb_horn_z",
        expression=f"thumb_cmc_z + ({vz:.12f}) * cos(thumb_opp_rot) + ({-ay * vx:.12f}) * sin(thumb_opp_rot) + ({az * dot_:.12f}) * (1 - cos(thumb_opp_rot))",
    )
    # ub direction rotated by opp (for socket relief): ub = u_of(BALL_THETA)
    ub = u_of(BALL_THETA)
    # express rotation of radial vector vrad = BALL_R*ub with same normalized formula: use unit vector formula
    sp = math.sin(math.radians(BALL_THETA))
    ux, uy, uz = ub
    Au = ay * uz - az * uy
    dotu = ay * uy + az * uz
    add(
        "parameters.change",
        name="thumb_ub_x",
        expression=f"({ux:.12f}) * cos(thumb_opp_rot) + ({Au:.12f}) * sin(thumb_opp_rot)",
    )
    add(
        "parameters.change",
        name="thumb_ub_y",
        expression=f"({uy:.12f}) * cos(thumb_opp_rot) + ({az * ux:.12f}) * sin(thumb_opp_rot) + ({ay * dotu:.12f}) * (1 - cos(thumb_opp_rot))",
    )
    add(
        "parameters.change",
        name="thumb_ub_z",
        expression=f"({uz:.12f}) * cos(thumb_opp_rot) + ({-ay * ux:.12f}) * sin(thumb_opp_rot) + ({az * dotu:.12f}) * (1 - cos(thumb_opp_rot))",
    )
    return out


def yoke_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    add(
        "solid.cylinder",
        diameter=f"{2 * R_ROT} mm",
        height="4 mm",
        base=n(C + 4.25 * A_AX),
        axis=nn(A_AX),
        operation="new",
        body_name="thumb_cmc_yoke",
        name="thumb_yoke_rotor",
    )
    add(
        "solid.cylinder",
        diameter=f"{2 * R_EAR} mm",
        height="2.2 mm",
        base=n(M0 + 3.25 * V0),
        axis=nn(V0),
        operation="new",
        body_name="ty_tmp1",
        name="thumb_yoke_ear_p",
    )
    add(
        "solid.cylinder",
        diameter=f"{2 * R_EAR} mm",
        height="2.2 mm",
        base=n(M0 - 5.45 * V0),
        axis=nn(V0),
        operation="new",
        body_name="ty_tmp2",
        name="thumb_yoke_ear_m",
    )
    add(
        "solid.cylinder",
        diameter=f"{2 * R_BRIDGE} mm",
        height=f"{BRIDGE_END + 5.45:.3f} mm",
        base=n(Pbr - 5.45 * V0),
        axis=nn(V0),
        operation="new",
        body_name="ty_tmp3",
        name="thumb_yoke_bridge",
    )
    L = np.linalg.norm(q_to - q_from)
    add(
        "solid.cylinder",
        diameter=f"{2 * R_ARM} mm",
        height=f"{L:.6f} mm",
        base=n(q_from),
        axis=nn(q_to - q_from),
        operation="new",
        body_name="ty_tmp4",
        name="thumb_yoke_arm",
    )
    ub = u_of(BALL_THETA)
    add(
        "solid.cylinder",
        diameter=f"{2 * TAB_R} mm",
        height=f"{BALL_R - (R_ROT - 0.9):.6f} mm",
        base=n(C + BALL_AX * A_AX + (R_ROT - 0.9) * ub),
        axis=nn(ub),
        operation="new",
        body_name="ty_tmp5",
        name="thumb_yoke_horn_tab",
    )
    add(
        "solid.sphere",
        radius=f"{BALL_RAD} mm",
        center=n(B5, 6),
        operation="new",
        body_name="ty_tmp6",
        name="thumb_yoke_horn_ball",
    )
    add(
        "solid.combine",
        target="thumb_cmc_yoke",
        tools=["ty_tmp1", "ty_tmp2", "ty_tmp3", "ty_tmp4", "ty_tmp5", "ty_tmp6"],
        operation="join",
        name="thumb_cmc_yoke_join",
    )
    add(
        "solid.cylinder",
        diameter="4.4 mm",
        height="5.5 mm",
        base=n(C + 3.5 * A_AX),
        axis=nn(A_AX),
        operation="cut",
        targets=["thumb_cmc_yoke"],
        name="thumb_yoke_cmc_bore",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="6.0 mm",
        base=n(A0 - 5.5 * V0),
        axis=nn(V0),
        operation="cut",
        targets=["thumb_cmc_yoke"],
        name="thumb_yoke_pinA_bore",
    )
    add(
        "solid.move",
        bodies=["thumb_cmc_yoke"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=n(C),
        name="thumb_cmc_yoke_place",
    )
    return out


def proximal_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    add(
        "solid.box",
        length="6 mm",
        width="9 mm",
        height="12 mm",
        center=[0, 0, "2 mm"],
        operation="new",
        body_name="thumb_proximal",
        name="thumb_proximal_tongue",
    )
    add(
        "solid.box",
        length="12.6 mm",
        width="14 mm",
        height="thumb_prox_len - 10 mm",
        center=["1.7 mm", 0, "(thumb_prox_len + 4 mm)/2"],
        operation="new",
        body_name="tp_main",
        name="thumb_proximal_main",
    )
    add(
        "solid.box",
        length="9.6 mm",
        width="14 mm",
        height="7 mm",
        center=["0.2 mm", 0, "thumb_prox_len - 3.5 mm"],
        operation="new",
        body_name="tp_fork",
        name="thumb_proximal_forkblock",
    )
    add(
        "solid.combine",
        target="thumb_proximal",
        tools=["tp_main", "tp_fork"],
        operation="join",
        name="thumb_proximal_join",
    )
    add(
        "solid.box",
        length="6.5 mm",
        width="16 mm",
        height="8 mm",
        center=[0, 0, "thumb_prox_len - 2 mm"],
        operation="cut",
        targets=["thumb_proximal"],
        name="thumb_proximal_distal_slot",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="8 mm",
        base=["-4 mm", 0, 0],
        axis=[1, 0, 0],
        operation="cut",
        targets=["thumb_proximal"],
        name="thumb_proximal_mcp_bore",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="10.2 mm",
        base=["-5 mm", 0, "thumb_prox_len"],
        axis=[1, 0, 0],
        operation="cut",
        targets=["thumb_proximal"],
        name="thumb_proximal_dip_bore",
    )
    add(
        "solid.box",
        length="3 mm",
        width="2 mm",
        height="thumb_prox_len - 11 mm",
        center=[0, "-6.5 mm", "(thumb_prox_len + 7 mm)/2"],
        operation="cut",
        targets=["thumb_proximal"],
        name="thumb_proximal_dorsal_channel",
    )
    add(
        "solid.box",
        length="16 mm",
        width="5 mm",
        height="thumb_prox_len - 24 mm",
        center=[0, 0, "thumb_prox_len/2"],
        operation="cut",
        targets=["thumb_proximal"],
        name="thumb_proximal_side_pocket",
    )
    add(
        "solid.move",
        bodies=["thumb_proximal"],
        axis=[1, 0, 0],
        angle="-thumb_curl_deg",
        origin=[0, 0, 0],
        name="thumb_proximal_flex",
    )
    add(
        "solid.move",
        bodies=["thumb_proximal"],
        axis=nn([0.31387755, -0.157933, -0.93623611]),
        angle="38.038343768 deg",
        origin=[0, 0, 0],
        translate=["thumb_mcp_open_x", "thumb_mcp_open_y", "thumb_mcp_open_z"],
        name="thumb_proximal_qbase",
    )
    add(
        "solid.move",
        bodies=["thumb_proximal"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=n(C),
        name="thumb_proximal_cmc",
    )
    return out


# use exact Q axis/angle
def q_axis_angle():
    M = Q
    tr = np.trace(M)
    ang = math.degrees(math.acos((tr - 1) / 2))
    ax = np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]]) / (
        2 * math.sin(math.radians(ang))
    )
    return ax, ang


QAX, QANG = q_axis_angle()


def distal_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    add(
        "solid.box",
        length="6 mm",
        width="9 mm",
        height="12 mm",
        center=[0, 0, "2 mm"],
        operation="new",
        body_name="thumb_distal",
        name="thumb_distal_tongue",
    )
    add(
        "solid.box",
        length="15 mm",
        width="12 mm",
        height="20 mm",
        center=[0, 0, "16 mm"],
        operation="new",
        body_name="td_main",
        name="thumb_distal_main",
    )
    add(
        "solid.box",
        length="3.65 mm",
        width="5.5 mm",
        height="16 mm",
        center=["-2.825 mm", "-2.75 mm", "-6 mm"],
        operation="new",
        body_name="td_lobe",
        name="thumb_distal_link1_lobe",
    )
    add(
        "solid.combine",
        target="thumb_distal",
        tools=["td_main", "td_lobe"],
        operation="join",
        name="thumb_distal_join",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="16 mm",
        base=["-8 mm", 0, 0],
        axis=[1, 0, 0],
        operation="cut",
        targets=["thumb_distal"],
        name="thumb_distal_dip_bore",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="16 mm",
        base=["-8 mm", "thumb_et_y", "thumb_et_z"],
        axis=[1, 0, 0],
        operation="cut",
        targets=["thumb_distal"],
        name="thumb_distal_link1_bore",
    )
    add(
        "solid.box",
        length="3 mm",
        width="2 mm",
        height="17 mm",
        center=[0, "-5.5 mm", "14.5 mm"],
        operation="cut",
        targets=["thumb_distal"],
        name="thumb_distal_dorsal_channel",
    )
    # tilted cradle cutter: box 13.2 x 6 x 16.2 at local center (0, 0.75, 0), rotated +63 about X, moved to (0, 4.3, 21.6)
    add(
        "solid.box",
        length="13.2 mm",
        width="6 mm",
        height="16.2 mm",
        center=[0, "0.75 mm", 0],
        operation="new",
        body_name="td_cradle_cut",
        name="thumb_cradle_cutter",
    )
    add(
        "solid.move",
        bodies=["td_cradle_cut"],
        axis=[1, 0, 0],
        angle="-thumb_pad_tilt",
        origin=[0, 0, 0],
        translate=[0, "thumb_pad_yp", "thumb_pad_zp"],
        name="thumb_cradle_cutter_place",
    )
    add(
        "solid.combine",
        target="thumb_distal",
        tools=["td_cradle_cut"],
        operation="cut",
        name="thumb_distal_tilted_cradle",
    )
    add(
        "solid.box",
        length="12.8 mm",
        width="4.5 mm",
        height="15.8 mm",
        center=[0, 0, 0],
        operation="new",
        body_name="thumb_pad",
        name="thumb_pad_body",
    )
    add(
        "solid.move",
        bodies=["thumb_pad"],
        axis=[1, 0, 0],
        angle="-thumb_pad_tilt",
        origin=[0, 0, 0],
        translate=[0, "thumb_pad_yp", "thumb_pad_zp"],
        name="thumb_pad_tilt",
    )
    add(
        "solid.move",
        bodies=["thumb_distal"],
        axis=[1, 0, 0],
        angle="-thumb_delta",
        origin=[0, 0, 0],
        name="thumb_distal_flex",
    )
    add(
        "solid.move",
        bodies=["thumb_distal"],
        axis=nn(QAX),
        angle=f"{QANG:.9f} deg",
        origin=[0, 0, 0],
        translate=["thumb_dist_tx", "thumb_dist_ty", "thumb_dist_tz"],
        name="thumb_distal_qbase",
    )
    add(
        "solid.move",
        bodies=["thumb_distal"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=n(C),
        name="thumb_distal_cmc",
    )
    add(
        "solid.move",
        bodies=["thumb_pad"],
        axis=[1, 0, 0],
        angle="-thumb_delta",
        origin=[0, 0, 0],
        name="thumb_pad_flex",
    )
    add(
        "solid.move",
        bodies=["thumb_pad"],
        axis=nn(QAX),
        angle=f"{QANG:.9f} deg",
        origin=[0, 0, 0],
        translate=["thumb_dist_tx", "thumb_dist_ty", "thumb_dist_tz"],
        name="thumb_pad_qbase",
    )
    add(
        "solid.move",
        bodies=["thumb_pad"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=n(C),
        name="thumb_pad_cmc",
    )
    return out


def link1_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    add("sketch.create", plane="YZ", offset="-link_bar_t/2", name="ThumbLink1Profile")
    add("sketch.slot.center_to_center", p0=[0, 0], p1=[0, L1], width="link_bar_w")
    add("sketch.finish")
    add(
        "solid.extrude",
        distance="link_bar_t",
        operation="new",
        body_name="thumb_link1",
        name="thumb_link1_body",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="4 mm",
        base=["-2 mm", 0, 0],
        axis=[1, 0, 0],
        operation="cut",
        targets=["thumb_link1"],
        name="thumb_link1_bore_A",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="4 mm",
        base=["-2 mm", 0, L1],
        axis=[1, 0, 0],
        operation="cut",
        targets=["thumb_link1"],
        name="thumb_link1_bore_E",
    )
    add(
        "solid.move",
        bodies=["thumb_link1"],
        axis=[1, 0, 0],
        angle="-thumb_L1_psi",
        origin=[0, 0, 0],
        translate=["thumb_link1_xoff", "7 mm", "-4 mm"],
        name="thumb_link1_construct",
    )
    add(
        "solid.move",
        bodies=["thumb_link1"],
        axis=nn(QAX),
        angle=f"{QANG:.9f} deg",
        origin=[0, 0, 0],
        translate=["thumb_mcp_open_x", "thumb_mcp_open_y", "thumb_mcp_open_z"],
        name="thumb_link1_qbase",
    )
    add(
        "solid.move",
        bodies=["thumb_link1"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=n(C),
        name="thumb_link1_cmc",
    )
    return out


def pin_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    # pins in construction/flexed frames then qbase & cmc
    defs = [
        ("thumb_pin_tmp1", ["-5.55 mm", 0, 0], "11.1 mm", "thumb_pin_mcp"),
        (
            "thumb_pin_tmp2",
            ["-4.8 mm", "thumb_Py", "thumb_Pz"],
            "10.0 mm",
            "thumb_pin_dip",
        ),
        ("thumb_pin_tmp3", ["-8.1 mm", "7 mm", "-4 mm"], "7.4 mm", "thumb_pin_A"),
        (
            "thumb_pin_tmp4",
            ["-8.1 mm", "thumb_E_y", "thumb_E_z"],
            "6.8 mm",
            "thumb_pin_E",
        ),
    ]
    for body, base, h, name in defs:
        add(
            "solid.cylinder",
            diameter="pin_d",
            height=h,
            base=base,
            axis=[1, 0, 0],
            operation="new",
            body_name=body,
            name=name,
        )
        add(
            "solid.move",
            bodies=[body],
            axis=nn(QAX),
            angle=f"{QANG:.9f} deg",
            origin=[0, 0, 0],
            translate=["thumb_mcp_open_x", "thumb_mcp_open_y", "thumb_mcp_open_z"],
            name=name + "_qbase",
        )
        add(
            "solid.move",
            bodies=[body],
            axis=nn(A_AX),
            angle="thumb_opp_rot",
            origin=n(C),
            name=name + "_cmc",
        )
    # CMC pin: head + shaft on the axis (invariant under opp)
    add(
        "solid.cylinder",
        diameter="6.4 mm",
        height="1.6 mm",
        base=n(C - 5.8 * A_AX),
        axis=nn(A_AX),
        operation="new",
        body_name="thumb_pin_cmc_head",
        name="thumb_pin_cmc_head",
    )
    add(
        "solid.cylinder",
        diameter="4.0 mm",
        height="12.9 mm",
        base=n(C - 4.4 * A_AX),
        axis=nn(A_AX),
        operation="new",
        body_name="thumb_pin_cmc_shaft",
        name="thumb_pin_cmc_shaft",
    )
    add(
        "solid.combine",
        target="thumb_pin_cmc_head",
        tools=["thumb_pin_cmc_shaft"],
        operation="join",
        name="thumb_pin_cmc_join",
    )
    add(
        "solid.combine",
        target="thumb_pin_tmp1",
        tools=[
            "thumb_pin_tmp2",
            "thumb_pin_tmp3",
            "thumb_pin_tmp4",
            "thumb_pin_cmc_head",
        ],
        operation="join",
        touching="one_body",
        name="thumb_pins_join",
    )
    add("body.rename", body="thumb_pin_tmp1", name="thumb_pins")
    return out


def act5_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    rx, ry, rz = REAR
    # barrel main starts at rear + offset along u
    add(
        "solid.cylinder",
        diameter="thumb_actuator_barrel_d",
        height="thumb_actuator_barrel_len",
        base=[
            "thumb_rear_x + thumb_act_ux * thumb_actuator_offset",
            "thumb_rear_y + thumb_act_uy * thumb_actuator_offset",
            "thumb_rear_z + thumb_act_uz * thumb_actuator_offset",
        ],
        axis=["thumb_act_ux", "thumb_act_uy", "thumb_act_uz"],
        operation="new",
        body_name="actuator_5_barrel",
        name="actuator_5_barrel_main",
    )
    add(
        "solid.cylinder",
        diameter="8 mm",
        height="5 mm",
        base=[f"{rx - 2.5} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="new",
        body_name="a5_eye_tmp",
        name="actuator_5_rear_eye",
    )
    add(
        "solid.cylinder",
        diameter="5 mm",
        height="thumb_actuator_offset + 1 mm",
        base=[f"{rx} mm", f"{ry} mm", f"{rz} mm"],
        axis=["thumb_act_ux", "thumb_act_uy", "thumb_act_uz"],
        operation="new",
        body_name="a5_neck_tmp",
        name="actuator_5_neck",
    )
    add(
        "solid.combine",
        target="actuator_5_barrel",
        tools=["a5_eye_tmp", "a5_neck_tmp"],
        operation="join",
        name="actuator_5_join",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="12 mm",
        base=[f"{rx - 6} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="cut",
        targets=["actuator_5_barrel"],
        name="actuator_5_rear_bore",
    )
    # rod + socket
    add(
        "solid.cylinder",
        diameter="thumb_actuator_rod_d",
        height="thumb_act_rod_len",
        base=[
            "thumb_act_barrel_end_x",
            "thumb_act_barrel_end_y",
            "thumb_act_barrel_end_z",
        ],
        axis=["thumb_act_ux", "thumb_act_uy", "thumb_act_uz"],
        operation="new",
        body_name="actuator_5_rod",
        name="actuator_5_rod_main",
    )
    add(
        "solid.sphere",
        radius="3.2 mm",
        center=["thumb_horn_x", "thumb_horn_y", "thumb_horn_z"],
        operation="new",
        body_name="a5_sock_tmp",
        name="actuator_5_socket",
    )
    add(
        "solid.combine",
        target="actuator_5_rod",
        tools=["a5_sock_tmp"],
        operation="join",
        name="actuator_5_join_socket",
    )
    add(
        "solid.sphere",
        radius="2.3 mm",
        center=["thumb_horn_x", "thumb_horn_y", "thumb_horn_z"],
        operation="cut",
        targets=["actuator_5_rod"],
        name="actuator_5_socket_cavity",
    )
    add(
        "solid.cylinder",
        diameter="4 mm",
        height="5.0 mm",
        base=["thumb_horn_x", "thumb_horn_y", "thumb_horn_z"],
        axis=["-thumb_ub_x", "-thumb_ub_y", "-thumb_ub_z"],
        operation="cut",
        targets=["actuator_5_rod"],
        name="actuator_5_socket_relief",
    )
    # rail ears for act5 on palm
    add(
        "solid.cylinder",
        diameter="9 mm",
        height="2 mm",
        base=[f"{rx - 4.75} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="new",
        body_name="a5_ear_l",
        name="actuator_5_rail_ear_l",
    )
    add(
        "solid.cylinder",
        diameter="9 mm",
        height="2 mm",
        base=[f"{rx + 2.75} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="new",
        body_name="a5_ear_r",
        name="actuator_5_rail_ear_r",
    )
    add(
        "solid.combine",
        target="palm_frame",
        tools=["a5_ear_l", "a5_ear_r"],
        operation="join",
        name="palm_act5_rail_ears",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="11 mm",
        base=[f"{rx - 5.5} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="cut",
        targets=["palm_frame"],
        name="palm_act5_rail_bore",
    )
    # pin -> actuator_pins
    add(
        "solid.cylinder",
        diameter="pin_d",
        height="9.5 mm",
        base=[f"{rx - 4.75} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="new",
        body_name="a5_pin_tmp",
        name="actuator_5_rail_pin",
    )
    add(
        "solid.combine",
        target="actuator_pins",
        tools=["a5_pin_tmp"],
        operation="join",
        touching="one_body",
        name="actuator_pins_join5",
    )
    return out


if __name__ == "__main__":
    stage = sys.argv[1]
    fn = {
        "params": cmd_list,
        "yoke": yoke_cmds,
        "prox": proximal_cmds,
        "dist": distal_cmds,
        "link1": link1_cmds,
        "pins": pin_cmds,
        "act5": act5_cmds,
    }[stage]
    cmds = fn()
    path = os.path.join(TMP, f"v2_thumb_{stage}.json")
    json.dump({"commands": cmds}, open(path, "w"), indent=1)
    print(stage, len(cmds), path)
    if stage == "yoke":
        print(
            "B5",
            n(B5),
            "A0",
            n(A0),
            "Pbr",
            n(Pbr),
            "q_from",
            n(q_from),
            "q_to",
            n(q_to),
            "QAX",
            QAX,
            "QANG",
            QANG,
        )
