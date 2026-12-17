"""V3 thumb builder: palmar-base thumb (D=(-14.7,14.14,10.25), euler(7.33,12.46,-41.84), pad tilt 48 deg, pad center (6.55,12.13))."""

import numpy as np, math, json, os, sys

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import thumb_study as ts
from thumb_geom import unit, axis_angle, Rx, Ry, Rz

TMP = "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
C = ts.C
A_AX = ts.A_AX
M0 = ts.M0
Q = ts.Q
V0 = ts.V0
W0 = ts.W0
U0 = ts.U0
L1 = ts.L1
PAD_TILT = -48.0
PAD_YP = 6.55
PAD_ZP = 12.13


def nn(v):
    return [round(float(x), 9) for x in v]


tr = np.trace(Q)
QANG = math.degrees(math.acos((tr - 1) / 2))
QAX = np.array([Q[2, 1] - Q[1, 2], Q[0, 2] - Q[2, 0], Q[1, 0] - Q[0, 1]]) / (
    2 * math.sin(math.radians(QANG))
)
# square-base direction u(theta) perpendicular to CMC axis a
e_x = np.array([1.0, 0, 0])
pvec = np.array([0.0, math.cos(math.radians(44.8)), -math.sin(math.radians(44.8))])


def u_th(th):
    return math.cos(math.radians(th)) * e_x + math.sin(math.radians(th)) * pvec


BALL_TH = 60.0
BALL_R = 13.0
BALL_AX = 7.0
BALL_RAD = 2.2
UB = u_th(BALL_TH)
B5 = C + BALL_AX * A_AX + BALL_R * UB
Pbr = M0 - 9.1 * U0
ARM_TH = 90.0
ARM_AX = 7.8
ARM_S = 5.0
ARM_R = 2.0
q_from = C + ARM_AX * A_AX + 6.5 * u_th(ARM_TH)
q_to = Pbr + ARM_S * V0


def params_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    add("parameters.change", name="thumb_base_dx", expression=f"{ts.D_BASE[0]} mm")
    add("parameters.change", name="thumb_base_dy", expression=f"{ts.D_BASE[1]} mm")
    add("parameters.change", name="thumb_base_dz", expression=f"{ts.D_BASE[2]} mm")
    add("parameters.change", name="thumb_q_axis_x", expression=f"{QAX[0]:.12f}")
    add("parameters.change", name="thumb_q_axis_y", expression=f"{QAX[1]:.12f}")
    add("parameters.change", name="thumb_q_axis_z", expression=f"{QAX[2]:.12f}")
    add("parameters.change", name="thumb_q_angle", expression=f"{QANG:.12f} deg")
    add("parameters.change", name="thumb_pad_tilt", expression=f"{PAD_TILT} deg")
    add("parameters.change", name="thumb_pad_yp", expression=f"{PAD_YP} mm")
    add("parameters.change", name="thumb_pad_zp", expression=f"{PAD_ZP} mm")
    add("parameters.change", name="thumb_link1_xoff", expression="-6.9 mm")
    add(
        "parameters.change",
        name="thumb_dist_tx",
        expression=f"thumb_mcp_open_x + ({Q[0, 1]:.12f}) * thumb_Py + ({Q[0, 2]:.12f}) * thumb_Pz",
    )
    add(
        "parameters.change",
        name="thumb_dist_ty",
        expression=f"thumb_mcp_open_y + ({Q[1, 1]:.12f}) * thumb_Py + ({Q[1, 2]:.12f}) * thumb_Pz",
    )
    add(
        "parameters.change",
        name="thumb_dist_tz",
        expression=f"thumb_mcp_open_z + ({Q[2, 1]:.12f}) * thumb_Py + ({Q[2, 2]:.12f}) * thumb_Pz",
    )
    return out


def yoke_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    add(
        "solid.cylinder",
        diameter="13 mm",
        height="4 mm",
        base=nn(C + 4.25 * A_AX),
        axis=nn(A_AX),
        operation="new",
        body_name="thumb_cmc_yoke",
        name="thumb_yoke_rotor",
    )
    add(
        "solid.cylinder",
        diameter="8.4 mm",
        height="2.2 mm",
        base=nn(M0 + 3.25 * V0),
        axis=nn(V0),
        operation="new",
        body_name="ty_e1",
        name="thumb_yoke_ear_p",
    )
    add(
        "solid.cylinder",
        diameter="8.4 mm",
        height="2.2 mm",
        base=nn(M0 - 5.45 * V0),
        axis=nn(V0),
        operation="new",
        body_name="ty_e2",
        name="thumb_yoke_ear_m",
    )
    add(
        "solid.cylinder",
        diameter="4.8 mm",
        height="10.9 mm",
        base=nn(Pbr - 5.45 * V0),
        axis=nn(V0),
        operation="new",
        body_name="ty_bridge",
        name="thumb_yoke_bridge",
    )
    add(
        "solid.cylinder",
        diameter="2.8 mm",
        height="7.4 mm",
        base=nn(M0 - 4.8 * V0 - 11.0 * U0),
        axis=nn(U0),
        operation="new",
        body_name="ty_w1",
        name="thumb_yoke_web_m4",
    )
    add(
        "solid.cylinder",
        diameter="2.8 mm",
        height="7.4 mm",
        base=nn(M0 + 4.8 * V0 - 11.0 * U0),
        axis=nn(U0),
        operation="new",
        body_name="ty_w2",
        name="thumb_yoke_web_p4",
    )
    ab = M0 + Q @ np.array([-4.6, 7.0, -4.0])
    add(
        "solid.cylinder",
        diameter="4.4 mm",
        height="3.4 mm",
        base=nn(ab),
        axis=nn(V0),
        operation="new",
        body_name="ty_ab",
        name="thumb_yoke_A_boss",
    )
    as_ = M0 + Q @ np.array([-4.55, 5.5 * 0.868, 5.5 * (-0.496)])
    add(
        "solid.cylinder",
        diameter="2.6 mm",
        height="1.3 mm",
        base=nn(as_),
        axis=nn(V0),
        operation="new",
        body_name="ty_as",
        name="thumb_yoke_A_strut",
    )
    add(
        "solid.cylinder",
        diameter="4 mm",
        height=f"{np.linalg.norm(q_to - q_from):.6f} mm",
        base=nn(q_from),
        axis=nn(q_to - q_from),
        operation="new",
        body_name="ty_arm",
        name="thumb_yoke_arm",
    )
    add(
        "solid.cylinder",
        diameter="3.2 mm",
        height=f"{BALL_R - 5.6:.6f} mm",
        base=nn(C + BALL_AX * A_AX + 5.6 * UB),
        axis=nn(UB),
        operation="new",
        body_name="ty_tab",
        name="thumb_yoke_horn_tab",
    )
    add(
        "solid.sphere",
        radius=f"{BALL_RAD} mm",
        center=nn(B5),
        operation="new",
        body_name="ty_ball",
        name="thumb_yoke_horn_ball",
    )
    add(
        "solid.combine",
        target="thumb_cmc_yoke",
        tools=[
            "ty_e1",
            "ty_e2",
            "ty_bridge",
            "ty_w1",
            "ty_w2",
            "ty_ab",
            "ty_as",
            "ty_arm",
            "ty_tab",
            "ty_ball",
        ],
        operation="join",
        name="thumb_cmc_yoke_join",
    )
    add(
        "solid.cylinder",
        diameter="4.4 mm",
        height="5.5 mm",
        base=nn(C + 3.5 * A_AX),
        axis=nn(A_AX),
        operation="cut",
        targets=["thumb_cmc_yoke"],
        name="thumb_yoke_cmc_bore",
    )
    pab = M0 + Q @ np.array([-4.75, 7.0, -4.0])
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="3.7 mm",
        base=nn(pab),
        axis=nn(V0),
        operation="cut",
        targets=["thumb_cmc_yoke"],
        name="thumb_yoke_pinA_bore",
    )
    add(
        "solid.cylinder",
        diameter="pin_bore_d",
        height="11.4 mm",
        base=nn(M0 - 5.7 * V0),
        axis=nn(V0),
        operation="cut",
        targets=["thumb_cmc_yoke"],
        name="thumb_yoke_mcp_bore",
    )
    add(
        "solid.move",
        bodies=["thumb_cmc_yoke"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=nn(C),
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
        body_name="tp_main_t",
        name="thumb_proximal_main",
    )
    add(
        "solid.box",
        length="9.6 mm",
        width="14 mm",
        height="7 mm",
        center=["0.2 mm", 0, "thumb_prox_len - 3.5 mm"],
        operation="new",
        body_name="tp_fork_t",
        name="thumb_proximal_forkblock",
    )
    add(
        "solid.combine",
        target="thumb_proximal",
        tools=["tp_main_t", "tp_fork_t"],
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
    # lobe pocket cutter (in local frame, before flex moves)
    eta = "(thumb_delta - thumb_curl_deg)"
    yex = f"-2.75 mm * cos({eta}) - 6 mm * sin({eta})"
    zex = f"thumb_prox_len + 2.75 mm * sin({eta}) - 6 mm * cos({eta})"
    add(
        "solid.box",
        length="4.4 mm",
        width="6.2 mm",
        height="16.8 mm",
        center=[0, 0, 0],
        operation="new",
        body_name="tp_pk",
        name="thumb_prox_lobe_pocket_cut",
    )
    add(
        "solid.move",
        bodies=["tp_pk"],
        axis=[1, 0, 0],
        angle=f"-{eta}",
        origin=[0, 0, 0],
        translate=["-3.65 mm", yex, zex],
        name="thumb_prox_lobe_pocket_place",
    )
    add(
        "solid.combine",
        target="thumb_proximal",
        tools=["tp_pk"],
        operation="cut",
        name="thumb_prox_lobe_pocket",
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
        axis=nn(QAX),
        angle=f"{QANG:.9f} deg",
        origin=[0, 0, 0],
        translate=["thumb_mcp_open_x", "thumb_mcp_open_y", "thumb_mcp_open_z"],
        name="thumb_proximal_qbase",
    )
    add(
        "solid.move",
        bodies=["thumb_proximal"],
        axis=nn(A_AX),
        angle="thumb_opp_rot",
        origin=nn(C),
        name="thumb_proximal_cmc",
    )
    return out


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
        body_name="td_main_t",
        name="thumb_distal_main",
    )
    add(
        "solid.box",
        length="3.65 mm",
        width="5.5 mm",
        height="16 mm",
        center=["-3.65 mm", "-2.75 mm", "-6 mm"],
        operation="new",
        body_name="td_lobe_t",
        name="thumb_distal_link1_lobe",
    )
    add(
        "solid.combine",
        target="thumb_distal",
        tools=["td_main_t", "td_lobe_t"],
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
        origin=nn(C),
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
        origin=nn(C),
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
        origin=nn(C),
        name="thumb_link1_cmc",
    )
    return out


def pins_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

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
            origin=nn(C),
            name=name + "_cmc",
        )
    add(
        "solid.cylinder",
        diameter="6.4 mm",
        height="1.9 mm",
        base=nn(C - 6.0 * A_AX),
        axis=nn(A_AX),
        operation="new",
        body_name="thumb_pin_cmc_head",
        name="thumb_pin_cmc_head",
    )
    add(
        "solid.cylinder",
        diameter="4.0 mm",
        height="12.8 mm",
        base=nn(C - 4.3 * A_AX),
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


def dyn_cmds():
    out = []
    for f in ["index", "middle", "ring", "pinky"]:
        out.append(
            {
                "command": "solid.combine",
                "params": {
                    "target": "palm_frame",
                    "tools": [
                        f"{f}_proximal",
                        f"{f}_middle",
                        f"{f}_distal",
                        f"{f}_pad",
                        f"{f}_link1",
                        f"{f}_link2",
                        f"{f}_pins",
                    ],
                    "operation": "cut",
                    "keep_tools": True,
                    "name": f"palm_{f}_dyn_clearance",
                },
            }
        )
    out.append(
        {
            "command": "solid.combine",
            "params": {
                "target": "palm_frame",
                "tools": [
                    "thumb_proximal",
                    "thumb_distal",
                    "thumb_pad",
                    "thumb_link1",
                    "thumb_pins",
                    "thumb_cmc_yoke",
                ],
                "operation": "cut",
                "keep_tools": True,
                "name": "palm_thumb_dyn_clearance",
            },
        }
    )
    return out


if __name__ == "__main__":
    stage = sys.argv[1]
    fn = {
        "params": params_cmds,
        "yoke": yoke_cmds,
        "prox": proximal_cmds,
        "dist": distal_cmds,
        "link1": link1_cmds,
        "pins": pins_cmds,
        "dyn": dyn_cmds,
        "all": lambda: (
            params_cmds()
            + yoke_cmds()
            + proximal_cmds()
            + distal_cmds()
            + link1_cmds()
            + pins_cmds()
        ),
    }[stage]
    cmds = fn()
    path = os.path.join(TMP, f"v3_thumb_{stage}.json")
    json.dump({"commands": cmds}, open(path, "w"), indent=1)
    print(stage, len(cmds), path)
    print("QAX", nn(QAX), "QANG", round(QANG, 6), "M0", nn(M0), "B5", nn(B5))
