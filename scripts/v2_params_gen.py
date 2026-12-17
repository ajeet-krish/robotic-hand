import json, math, os, sys

TMP = "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0"
cmds = []

def p(name, expr, unit=None):
    params = {"name": name, "expression": expr}
    if unit is not None:
        params["unit"] = unit
    cmds.append({"command": "parameters.add", "params": params})

# Base parameters from the brief
base = [
    ("wrist_flange_od", "63 mm", "mm"),
    ("wrist_bcd", "50 mm", "mm"),
    ("wrist_bolt_d", "6.5 mm", "mm"),
    ("wrist_bore_d", "16 mm", "mm"),
    ("wrist_flange_t", "10 mm", "mm"),
    ("palm_width", "88 mm", "mm"),
    ("palm_thickness", "28 mm", "mm"),
    ("palm_height", "96 mm", "mm"),
    ("finger_pitch_x", "19.5 mm", "mm"),
    ("finger_width", "14 mm", "mm"),
    ("link_bar_t", "2.2 mm", "mm"),
    ("link_bar_w", "5.5 mm", "mm"),
    ("pin_d", "3 mm", "mm"),
    ("joint_clearance", "0.25 mm", "mm"),
    ("prox_len_base", "44 mm", "mm"),
    ("mid_len_base", "28 mm", "mm"),
    ("dist_len_base", "24 mm", "mm"),
    ("index_curl_deg", "5 deg", "deg"),
    ("middle_curl_deg", "5 deg", "deg"),
    ("ring_curl_deg", "5 deg", "deg"),
    ("pinky_curl_deg", "5 deg", "deg"),
    ("thumb_opp_deg", "15 deg", "deg"),
    ("thumb_curl_deg", "5 deg", "deg"),
]
for row in base:
    p(*row)

# Derived shared parameters
p("pin_bore_d", "pin_d + 0.1 mm", "mm")
p("finger_scale_index", "0.94", "")
p("finger_scale_middle", "1.00", "")
p("finger_scale_ring", "0.95", "")
p("finger_scale_pinky", "0.78", "")
p("index_x", "-1.5 * finger_pitch_x", "mm")
p("middle_x", "-0.5 * finger_pitch_x", "mm")
p("ring_x", "0.5 * finger_pitch_x", "mm")
p("pinky_x", "1.5 * finger_pitch_x", "mm")
p("index_mcp_z", "92 mm", "mm")
p("middle_mcp_z", "96 mm", "mm")
p("ring_mcp_z", "93 mm", "mm")
p("pinky_mcp_z", "86 mm", "mm")

# Four-bar constants
p("palm_anchor_y", "7 mm", "mm")
p("palm_anchor_z", "-4 mm", "mm")
p("link_rail_offset", "4.30 mm", "mm")
p("link1_x_offset", "link_rail_offset + joint_clearance + link_bar_t/2", "mm")
p("link2_x_offset", "-link1_x_offset", "mm")

# Link1 constants per finger (Y,Z relative to PIP, absolute link length)
link1 = {
    "index":  (-3.698928, -8.606065, 38.255129),
    "middle": (-4.010047, -8.477065, 41.007963),
    "ring":   (-3.753593, -8.584332, 38.714646),
    "pinky":  (-2.677398, -8.909770, 30.920061),
}
for f, (ey, ez, l1) in link1.items():
    p(f"{f}_em_y", f"{ey} mm", "mm")
    p(f"{f}_em_z", f"{ez} mm", "mm")
    p(f"{f}_link1_len", f"{l1} mm", "mm")

# Link2 base constants (scale 1)
p("link2_B_y", "3.920845 mm", "mm")
p("link2_B_z", "-1.91331836 mm", "mm")
p("link2_ed_y", "-3.00633844 mm", "mm")
p("link2_ed_z", "-4.81187022 mm", "mm")
p("link2_len_base", "26.03728776 mm", "mm")

# Actuator and drive horn base parameters
p("drive_horn_y", "11 mm", "mm")
p("drive_horn_z", "8 mm", "mm")
p("drive_fork_y", "8 mm", "mm")
p("drive_fork_z", "12 mm", "mm")
p("actuator_barrel_d", "11 mm", "mm")
p("actuator_barrel_len", "48 mm", "mm")
p("actuator_rod_d", "4.5 mm", "mm")

rear = {
    "index":  (-27.0, -5.0, 27.0),
    "middle": (-12.0, 5.0, 29.0),
    "ring":   (12.0, -5.0, 29.0),
    "pinky":  (27.0, 5.0, 27.0),
}
for f, (rx, ry, rz) in rear.items():
    p(f"{f}_rear_x", f"{rx} mm", "mm")
    p(f"{f}_rear_y", f"{ry} mm", "mm")
    p(f"{f}_rear_z", f"{rz} mm", "mm")

# Per-finger kinematic derived parameters
finger_meta = {
    "index":  ("index_curl_deg", "finger_scale_index", "index_x", "index_mcp_z"),
    "middle": ("middle_curl_deg", "finger_scale_middle", "middle_x", "middle_mcp_z"),
    "ring":   ("ring_curl_deg", "finger_scale_ring", "ring_x", "ring_mcp_z"),
    "pinky":  ("pinky_curl_deg", "finger_scale_pinky", "pinky_x", "pinky_mcp_z"),
}

def add_finger(f, curl, scale, x, mz):
    # lengths and core joint positions
    p(f"{f}_Lp", f"prox_len_base * {scale}", "mm")
    p(f"{f}_Lm", f"mid_len_base * {scale}", "mm")
    p(f"{f}_Ld", f"dist_len_base * {scale}", "mm")
    p(f"{f}_Py", f"{f}_Lp * sin({curl})", "mm")
    p(f"{f}_Pz", f"{f}_Lp * cos({curl})", "mm")
    p(f"{f}_PIP_y", f"{f}_Py", "mm")
    p(f"{f}_PIP_z", f"{mz} + {f}_Pz", "mm")
    # link1 loop closure
    p(f"{f}_dy", f"palm_anchor_y - {f}_Py", "mm")
    p(f"{f}_dz", f"palm_anchor_z - {f}_Pz", "mm")
    p(f"{f}_D", f"sqrt({f}_dy^2 + {f}_dz^2)", "mm")
    p(f"{f}_r1", f"sqrt({f}_em_y^2 + {f}_em_z^2)", "mm")
    p(f"{f}_phie1", f"atan2({f}_em_y, {f}_em_z)", "deg")
    p(f"{f}_chic1", f"({f}_D^2 + {f}_r1^2 - {f}_link1_len^2) / (2 * {f}_D * {f}_r1)", "")
    p(f"{f}_chi1", f"acos({f}_chic1)", "deg")
    p(f"{f}_thetad1", f"atan2({f}_dy, {f}_dz)", "deg")
    p(f"{f}_gamma", f"{f}_thetad1 + {f}_chi1 - {f}_phie1", "deg")
    p(f"{f}_beta", f"{f}_gamma - {curl}", "deg")
    # link2 scaled geometry
    p(f"{f}_B_y", f"link2_B_y * {scale}", "mm")
    p(f"{f}_B_z", f"link2_B_z * {scale}", "mm")
    p(f"{f}_ed_y", f"link2_ed_y * {scale}", "mm")
    p(f"{f}_ed_z", f"link2_ed_z * {scale}", "mm")
    p(f"{f}_link2_len", f"link2_len_base * {scale}", "mm")
    p(f"{f}_r2", f"sqrt({f}_ed_y^2 + {f}_ed_z^2)", "mm")
    p(f"{f}_phie2", f"atan2({f}_ed_y, {f}_ed_z)", "deg")
    p(f"{f}_D2_y", f"{f}_B_y - {f}_Lm * sin({f}_beta)", "mm")
    p(f"{f}_D2_z", f"{f}_B_z - {f}_Lm * cos({f}_beta)", "mm")
    p(f"{f}_D2", f"sqrt({f}_D2_y^2 + {f}_D2_z^2)", "mm")
    p(f"{f}_chic2", f"({f}_D2^2 + {f}_r2^2 - {f}_link2_len^2) / (2 * {f}_D2 * {f}_r2)", "")
    p(f"{f}_chi2", f"acos({f}_chic2)", "deg")
    p(f"{f}_thetad2", f"atan2({f}_D2_y, {f}_D2_z)", "deg")
    p(f"{f}_delta_p", f"{f}_thetad2 + {f}_chi2 - {f}_phie2", "deg")
    p(f"{f}_eta", f"{f}_delta_p - {f}_beta", "deg")
    p(f"{f}_delta", f"{curl} + {f}_delta_p", "deg")
    p(f"{f}_DIP_y", f"{f}_PIP_y + {f}_Lm * sin({f}_gamma)", "mm")
    p(f"{f}_DIP_z", f"{f}_PIP_z + {f}_Lm * cos({f}_gamma)", "mm")
    p(f"{f}_tip_y", f"{f}_DIP_y + {f}_Ld * sin({f}_delta)", "mm")
    p(f"{f}_tip_z", f"{f}_DIP_z + {f}_Ld * cos({f}_delta)", "mm")
    # link1 endpoints in world YZ
    p(f"{f}_L1_A_y", "palm_anchor_y", "mm")
    p(f"{f}_L1_A_z", f"{mz} + palm_anchor_z", "mm")
    p(f"{f}_L1_E_y", f"{f}_PIP_y + {f}_em_y * cos({f}_gamma) + {f}_em_z * sin({f}_gamma)", "mm")
    p(f"{f}_L1_E_z", f"{f}_PIP_z - {f}_em_y * sin({f}_gamma) + {f}_em_z * cos({f}_gamma)", "mm")
    p(f"{f}_L1_psi", f"atan2({f}_L1_E_y - {f}_L1_A_y, {f}_L1_E_z - {f}_L1_A_z)", "deg")
    # link2 endpoints in world YZ
    p(f"{f}_L2_B_yw", f"{f}_PIP_y + {f}_B_y * cos({curl}) + {f}_B_z * sin({curl})", "mm")
    p(f"{f}_L2_B_zw", f"{f}_PIP_z - {f}_B_y * sin({curl}) + {f}_B_z * cos({curl})", "mm")
    p(f"{f}_L2_E_yw", f"{f}_DIP_y + {f}_ed_y * cos({f}_delta) + {f}_ed_z * sin({f}_delta)", "mm")
    p(f"{f}_L2_E_zw", f"{f}_DIP_z - {f}_ed_y * sin({f}_delta) + {f}_ed_z * cos({f}_delta)", "mm")
    p(f"{f}_L2_psi", f"atan2({f}_L2_E_yw - {f}_L2_B_yw, {f}_L2_E_zw - {f}_L2_B_zw)", "deg")
    # drive horn world
    p(f"{f}_horn_y", f"drive_horn_y * cos({curl}) + drive_horn_z * sin({curl})", "mm")
    p(f"{f}_horn_z", f"{mz} - drive_horn_y * sin({curl}) + drive_horn_z * cos({curl})", "mm")
    p(f"{f}_fork_y", f"drive_fork_y * cos({curl}) + drive_fork_z * sin({curl})", "mm")
    p(f"{f}_fork_z", f"{mz} - drive_fork_y * sin({curl}) + drive_fork_z * cos({curl})", "mm")
    # actuator geometry
    p(f"{f}_act_dx", f"{x} - {f}_rear_x", "mm")
    p(f"{f}_act_dy", f"{f}_fork_y - {f}_rear_y", "mm")
    p(f"{f}_act_dz", f"{f}_fork_z - {f}_rear_z", "mm")
    p(f"{f}_act_len", f"sqrt({f}_act_dx^2 + {f}_act_dy^2 + {f}_act_dz^2)", "mm")
    p(f"{f}_act_ux", f"{f}_act_dx / {f}_act_len", "")
    p(f"{f}_act_uy", f"{f}_act_dy / {f}_act_len", "")
    p(f"{f}_act_uz", f"{f}_act_dz / {f}_act_len", "")
    p(f"{f}_rod_len", f"{f}_act_len - actuator_barrel_len", "mm")
    p(f"{f}_barrel_end_x", f"{f}_rear_x + {f}_act_ux * actuator_barrel_len", "mm")
    p(f"{f}_barrel_end_y", f"{f}_rear_y + {f}_act_uy * actuator_barrel_len", "mm")
    p(f"{f}_barrel_end_z", f"{f}_rear_z + {f}_act_uz * actuator_barrel_len", "mm")

for f, (curl, scale, x, mz) in finger_meta.items():
    add_finger(f, curl, scale, x, mz)

os.makedirs(TMP, exist_ok=True)
out = os.path.join(TMP, "v2_params.json")
with open(out, "w") as fh:
    json.dump({"commands": cmds}, fh, indent=1)
print(len(cmds), out)
