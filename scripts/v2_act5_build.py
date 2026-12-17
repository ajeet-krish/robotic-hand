"""V2 actuator_5 builder (compact barrel + long pushrod, ball-joint rear post, ball horn on yoke)."""

import numpy as np, math, json, os, sys

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
from thumb_study import C, A_AX, M0
from thumb_geom import unit, axis_angle

TMP = "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
BETA = 44.8
e_x = np.array([1.0, 0, 0])
pvec = np.array([0.0, math.cos(math.radians(BETA)), -math.sin(math.radians(BETA))])


def u_of(th):
    return math.cos(math.radians(th)) * e_x + math.sin(math.radians(th)) * pvec


BALL_THETA = 60.0
BALL_R = 13.0
BALL_AX = 7.0
BALL_RAD = 2.2
B5 = C + BALL_AX * A_AX + BALL_R * u_of(BALL_THETA)
UB = u_of(BALL_THETA)
REAR = (-11.25, -9.5, 24.0)
BOFF = 2.5
BLEN = 8.0
BRAD = 3.4
RRAD = 2.0


def nn(x):
    return [round(float(v), 9) for v in x]


def params_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    v5 = B5 - C
    ay, az = A_AX[1], A_AX[2]
    vx, vy, vz = v5
    A_ = ay * vz - az * vy
    dot_ = ay * vy + az * vz
    add("parameters.change", name="thumb_rear_x", expression=f"{REAR[0]} mm")
    add("parameters.change", name="thumb_rear_y", expression=f"{REAR[1]} mm")
    add("parameters.change", name="thumb_rear_z", expression=f"{REAR[2]} mm")
    add("parameters.change", name="thumb_actuator_barrel_len", expression=f"{BLEN} mm")
    add("parameters.change", name="thumb_actuator_barrel_d", expression=f"{BRAD} mm")
    add("parameters.change", name="thumb_actuator_rod_d", expression=f"{RRAD * 2} mm")
    add("parameters.change", name="thumb_actuator_offset", expression=f"{BOFF} mm")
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
    ux, uy, uz = UB
    Au = ay * uz - az * uy
    dotu = ay * uy + az * uz
    # thumb_ub_* already exist -> change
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


def horn_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    base = C + BALL_AX * A_AX + 5.6 * UB
    add(
        "timeline.redefine",
        feature=401,
        command="solid.cylinder",
        params={
            "diameter": "3.2 mm",
            "height": f"{BALL_R - 5.6:.6f} mm",
            "base": nn(base),
            "axis": nn(UB),
            "operation": "new",
            "body_name": "ty_tmp5",
            "name": "thumb_yoke_horn_tab",
        },
    )
    add(
        "timeline.redefine",
        feature=402,
        command="solid.sphere",
        params={
            "radius": f"{BALL_RAD} mm",
            "center": nn(B5),
            "operation": "new",
            "body_name": "ty_tmp6",
            "name": "thumb_yoke_horn_ball",
        },
    )
    return out


def act5_cmds():
    out = []

    def add(cmd, **p):
        out.append({"command": cmd, "params": p})

    rx, ry, rz = REAR
    # barrel main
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
    # rear eye (short) with socket cavity
    add(
        "solid.cylinder",
        diameter="7.6 mm",
        height="4 mm",
        base=[f"{rx - 2.0} mm", f"{ry} mm", f"{rz} mm"],
        axis=[1, 0, 0],
        operation="new",
        body_name="a5_eye_tmp",
        name="actuator_5_rear_eye",
    )
    add(
        "solid.sphere",
        radius="2.5 mm",
        center=[f"{rx} mm", f"{ry} mm", f"{rz} mm"],
        operation="cut",
        targets=["a5_eye_tmp"],
        name="actuator_5_rear_socket",
    )
    add(
        "solid.combine",
        target="actuator_5_barrel",
        tools=["a5_eye_tmp"],
        operation="join",
        name="actuator_5_join_eye",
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
        radius="3.0 mm",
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
        diameter="4.0 mm",
        height="5.0 mm",
        base=["thumb_horn_x", "thumb_horn_y", "thumb_horn_z"],
        axis=["-thumb_ub_x", "-thumb_ub_y", "-thumb_ub_z"],
        operation="cut",
        targets=["actuator_5_rod"],
        name="actuator_5_socket_relief",
    )
    # rear post + ball joint ball anchored to palm floor
    add(
        "solid.cylinder",
        diameter="3.6 mm",
        height="4.0 mm",
        base=[f"{rx} mm", f"{ry} mm", "19.0 mm"],
        axis=[0, 0, 1],
        operation="new",
        body_name="palm_a5_post",
        name="palm_act5_post",
    )
    add(
        "solid.sphere",
        radius="2.4 mm",
        center=[f"{rx} mm", f"{ry} mm", f"{rz} mm"],
        operation="new",
        body_name="palm_a5_ball",
        name="palm_act5_ball",
    )
    add(
        "solid.combine",
        target="palm_frame",
        tools=["palm_a5_post", "palm_a5_ball"],
        operation="join",
        name="palm_act5_mount",
    )
    return out


def carve_cmds():
    return [
        {
            "command": "solid.combine",
            "params": {
                "target": "palm_frame",
                "tools": ["actuator_5_rod", "actuator_5_barrel"],
                "operation": "cut",
                "keep_tools": True,
                "name": "palm_act5_clearance",
            },
        }
    ]


if __name__ == "__main__":
    stage = sys.argv[1]
    fn = {
        "params": params_cmds,
        "horn": horn_cmds,
        "act5": act5_cmds,
        "carve": carve_cmds,
    }[stage]
    cmds = fn()
    path = os.path.join(TMP, f"v2_act5_{stage}.json")
    json.dump({"commands": cmds}, open(path, "w"), indent=1)
    print(stage, len(cmds), path, "B5", nn(B5), "UB", nn(UB))
