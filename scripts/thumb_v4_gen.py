"""Generate the V4 thumb rebuild batch (unified planar local frame).

Run: python3 scripts/thumb_v4_gen.py OUT.json
The batch is applied to the existing master with solidcraft-cli run OUT.json --in dexterous_hand_master.sc.
"""

import json
import sys

OUT = sys.argv[1] if len(sys.argv) > 1 else "thumb_v4_batch.json"
C = []


def add(cmd, **p):
    C.append({"command": cmd, "params": p})


# ---------------------------------------------------------------- parameters
add("parameters.add", name="thumb_v4_ear_y", expression="6.25 mm")
add("parameters.add", name="thumb_v4_ear_z", expression="8 mm")
add("parameters.add", name="thumb_v4_pad_cant", expression="-52 deg", unit="deg")
add("parameters.add", name="thumb_v4_link_x", expression="-10.35 mm")
add(
    "parameters.add",
    name="thumb_v4_theta",
    expression="1.75 * thumb_curl_deg",
    unit="deg",
)
add(
    "parameters.add",
    name="thumb_v4_Ey",
    expression="thumb_dip_y + thumb_v4_ear_y * cos(thumb_v4_theta) + thumb_v4_ear_z * sin(thumb_v4_theta)",
)
add(
    "parameters.add",
    name="thumb_v4_Ez",
    expression="thumb_qz + thumb_prox_len * cos(thumb_curl_deg) - thumb_v4_ear_y * sin(thumb_v4_theta) + thumb_v4_ear_z * cos(thumb_v4_theta)",
)
add("parameters.add", name="thumb_v4_l1_dy", expression="thumb_v4_Ey - thumb_L1_Ay")
add(
    "parameters.add",
    name="thumb_v4_l1_dz",
    expression="thumb_v4_Ez - (thumb_qz + thumb_L1_Az)",
)
add(
    "parameters.add",
    name="thumb_v4_l1_len",
    expression="sqrt(thumb_v4_l1_dy^2 + thumb_v4_l1_dz^2)",
)
add(
    "parameters.add",
    name="thumb_v4_l1_psi",
    expression="atan2(thumb_v4_l1_dy, thumb_v4_l1_dz)",
    unit="deg",
)

# ---------------------------------------------------------------- boss seat blend
# Extend CMCMountPad root 2 mm deeper along -boss axis; forward face stays at C.
add(
    "timeline.edit",
    feature=671,
    set={
        "base": [
            "thumb_cmc_px - 8 * thumb_cmc_nx",
            "thumb_cmc_py - 8 * thumb_cmc_ny",
            "thumb_cmc_pz - 8 * thumb_cmc_nz",
        ],
        "height": "8 mm",
    },
)

# ---------------------------------------------------------------- delete old thumb subtree
old_ids = list(range(685, 727)) + list(range(730, 738)) + [743, 748, 749]
add("timeline.delete", features=old_ids)

# ---------------------------------------------------------------- proximal
# Local part frame: X = u_hinge, Y = -u_palmar (dorsal), Z = u_prox from base pin at origin.
add(
    "solid.box",
    length="8 mm",
    width="9 mm",
    height="16.5 mm",
    center=[0, 0, "5.75 mm"],
    operation="new",
    body_name="thumb_proximal",
    name="ThumbV4ProxTongue",
)
add(
    "solid.box",
    length="15 mm",
    width="13 mm",
    height="22 mm",
    center=[0, 0, "21 mm"],
    operation="new",
    body_name="tp_v4_main",
    name="ThumbV4ProxMain",
)
add(
    "solid.cylinder",
    diameter="9 mm",
    height="15 mm",
    base=["-7.5 mm", 0, "34 mm"],
    axis=[1, 0, 0],
    operation="new",
    body_name="tp_v4_forkcyl",
    name="ThumbV4ProxForkCyl",
)
add(
    "solid.combine",
    target="thumb_proximal",
    tools=["tp_v4_main", "tp_v4_forkcyl"],
    operation="join",
    name="ThumbV4JoinProximal",
)
# IP clevis slot: width 7.5 along hinge, back at z=27 (7 mm behind pivot), open distally.
add(
    "solid.box",
    length="7.5 mm",
    width="16 mm",
    height="15 mm",
    center=[0, 0, "34.5 mm"],
    operation="cut",
    targets=["thumb_proximal"],
    name="ThumbV4ProxIPSlot",
)
add(
    "solid.cylinder",
    diameter="pin_bore_d",
    height="16 mm",
    base=["-8 mm", 0, 0],
    axis=[1, 0, 0],
    operation="cut",
    targets=["thumb_proximal"],
    name="ThumbV4ProxCmcBore",
)
add(
    "solid.cylinder",
    diameter="pin_bore_d",
    height="16 mm",
    base=["-8 mm", 0, "34 mm"],
    axis=[1, 0, 0],
    operation="cut",
    targets=["thumb_proximal"],
    name="ThumbV4ProxIPBore",
)
add(
    "solid.move",
    bodies=["thumb_proximal"],
    axis=[1, 0, 0],
    angle="-thumb_curl_deg",
    origin=[0, 0, 0],
    translate=[0, 0, "thumb_qz"],
    name="ThumbV4ProxFlex",
)
add(
    "solid.move",
    bodies=["thumb_proximal"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4ProxWorld",
)
add(
    "solid.move",
    bodies=["thumb_proximal"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4ProxOppose",
)

# ---------------------------------------------------------------- distal
# Local part frame: IP pivot at origin, X = u_hinge, Y = -u_palmar (dorsal), Z = u_prox.
add(
    "solid.box",
    length="7 mm",
    width="11 mm",
    height="10.5 mm",
    center=[0, 0, "2.75 mm"],
    operation="new",
    body_name="thumb_distal",
    name="ThumbV4DistTongue",
)
add(
    "solid.box",
    length="14.5 mm",
    width="12.5 mm",
    height="21 mm",
    center=[0, 0, "15.5 mm"],
    operation="new",
    body_name="td_v4_main",
    name="ThumbV4DistMain",
)
add(
    "solid.cylinder",
    diameter="6 mm",
    height="2.45 mm",
    base=["-9.25 mm", "6.25 mm", "8 mm"],
    axis=[1, 0, 0],
    operation="new",
    body_name="td_v4_ear",
    name="ThumbV4DistEar",
)
add(
    "solid.combine",
    target="thumb_distal",
    tools=["td_v4_main", "td_v4_ear"],
    operation="join",
    name="ThumbV4JoinDistal",
)
add(
    "solid.cylinder",
    diameter="pin_bore_d",
    height="5 mm",
    base=["-10.5 mm", "6.25 mm", "8 mm"],
    axis=[1, 0, 0],
    operation="cut",
    targets=["thumb_distal"],
    name="ThumbV4DistEarBore",
)
add(
    "solid.cylinder",
    diameter="pin_bore_d",
    height="16 mm",
    base=["-8 mm", 0, 0],
    axis=[1, 0, 0],
    operation="cut",
    targets=["thumb_distal"],
    name="ThumbV4DistIPBore",
)
add(
    "solid.fillet",
    body="thumb_distal",
    radius="4.5 mm",
    edges=[
        [0, 6.25, 26],
        [0, -6.25, 26],
        [-7.25, 0, 26],
        [7.25, 0, 26],
    ],
    name="ThumbV4DistTipR4p5",
)
# Recessed palmar pocket canted about u_prox by thumb_v4_pad_cant.
add(
    "solid.box",
    length="14 mm",
    width="12 mm",
    height="11.5 mm",
    center=[0, "-9.75 mm", "15.5 mm"],
    operation="new",
    body_name="td_v4_pocket_cut",
    name="ThumbV4DistPalmarPocketCutter",
)
add(
    "solid.move",
    bodies=["td_v4_pocket_cut"],
    axis=[0, 0, 1],
    angle="thumb_v4_pad_cant",
    origin=[0, 0, 0],
    translate=[0, 0, 0],
    name="ThumbV4DistPalmarPocketCant",
)
add(
    "solid.combine",
    target="thumb_distal",
    tools=["td_v4_pocket_cut"],
    operation="cut",
    name="ThumbV4DistPalmarPocket",
)
add(
    "solid.move",
    bodies=["thumb_distal"],
    axis=[1, 0, 0],
    angle="-thumb_v4_theta",
    origin=[0, 0, 0],
    translate=[0, "thumb_dip_y", "thumb_dip_z + thumb_qz"],
    name="ThumbV4DistFlex",
)
add(
    "solid.move",
    bodies=["thumb_distal"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4DistWorld",
)
add(
    "solid.move",
    bodies=["thumb_distal"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4DistOppose",
)

# ---------------------------------------------------------------- pad
add(
    "solid.box",
    length="13.7 mm",
    width="3.8 mm",
    height="11.2 mm",
    center=[0, "-5.65 mm", "15.5 mm"],
    operation="new",
    body_name="thumb_pad",
    name="ThumbV4PadBody",
)
add(
    "solid.move",
    bodies=["thumb_pad"],
    axis=[0, 0, 1],
    angle="thumb_v4_pad_cant",
    origin=[0, 0, 0],
    translate=[0, 0, 0],
    name="ThumbV4PadCant",
)
add(
    "solid.move",
    bodies=["thumb_pad"],
    axis=[1, 0, 0],
    angle="-thumb_v4_theta",
    origin=[0, 0, 0],
    translate=[0, "thumb_dip_y", "thumb_dip_z + thumb_qz"],
    name="ThumbV4PadFlex",
)
add(
    "solid.move",
    bodies=["thumb_pad"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4PadWorld",
)
add(
    "solid.move",
    bodies=["thumb_pad"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4PadOppose",
)

# ---------------------------------------------------------------- link1
add(
    "solid.box",
    length="link_bar_t",
    width="link_bar_w",
    height="thumb_v4_l1_len",
    center=[0, 0, "thumb_v4_l1_len/2"],
    operation="new",
    body_name="thumb_link1",
    name="ThumbV4Link1Body",
)
add(
    "solid.cylinder",
    diameter="link_bar_w",
    height="link_bar_t",
    base=["-link_bar_t/2", 0, 0],
    axis=[1, 0, 0],
    operation="new",
    body_name="tl1_v4_end_a",
    name="ThumbV4Link1EndA",
)
add(
    "solid.cylinder",
    diameter="link_bar_w",
    height="link_bar_t",
    base=["-link_bar_t/2", 0, "thumb_v4_l1_len"],
    axis=[1, 0, 0],
    operation="new",
    body_name="tl1_v4_end_e",
    name="ThumbV4Link1EndE",
)
add(
    "solid.combine",
    target="thumb_link1",
    tools=["tl1_v4_end_a", "tl1_v4_end_e"],
    operation="join",
    name="ThumbV4Link1Join",
)
add(
    "solid.cylinder",
    diameter="pin_bore_d",
    height="4 mm",
    base=["-2 mm", 0, 0],
    axis=[1, 0, 0],
    operation="cut",
    targets=["thumb_link1"],
    name="ThumbV4Link1BoreA",
)
add(
    "solid.cylinder",
    diameter="pin_bore_d",
    height="4 mm",
    base=["-2 mm", 0, "thumb_v4_l1_len"],
    axis=[1, 0, 0],
    operation="cut",
    targets=["thumb_link1"],
    name="ThumbV4Link1BoreE",
)
add(
    "solid.move",
    bodies=["thumb_link1"],
    axis=[1, 0, 0],
    angle="-thumb_v4_l1_psi",
    origin=[0, 0, 0],
    translate=["thumb_v4_link_x", "thumb_L1_Ay", "thumb_L1_Az + thumb_qz"],
    name="ThumbV4Link1Place",
)
add(
    "solid.move",
    bodies=["thumb_link1"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4Link1World",
)
add(
    "solid.move",
    bodies=["thumb_link1"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4Link1Oppose",
)

# ---------------------------------------------------------------- pins
# CMC pin (existing thumb_pins body kept from features 727-729).
# IP pin in proximal part frame, flush with fork cheeks at x = +/-7.5.
add(
    "solid.cylinder",
    diameter="pin_d",
    height="15 mm",
    base=["-7.5 mm", 0, "34 mm"],
    axis=[1, 0, 0],
    operation="new",
    body_name="tp_v4_ip_pin",
    name="ThumbV4PinIP",
)
add(
    "solid.move",
    bodies=["tp_v4_ip_pin"],
    axis=[1, 0, 0],
    angle="-thumb_curl_deg",
    origin=[0, 0, 0],
    translate=[0, 0, "thumb_qz"],
    name="ThumbV4PinIPFlex",
)
add(
    "solid.move",
    bodies=["tp_v4_ip_pin"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4PinIPWorld",
)
add(
    "solid.move",
    bodies=["tp_v4_ip_pin"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4PinIPOppose",
)
# Anchor pin (yoke side), flush with link outer face x=-11.45 and ear inner face x=-6.8.
add(
    "solid.cylinder",
    diameter="pin_d",
    height="4.65 mm",
    base=["-11.45 mm", "-4 mm", "21 mm"],
    axis=[1, 0, 0],
    operation="new",
    body_name="tp_v4_anchor_pin",
    name="ThumbV4PinAnchor",
)
add(
    "solid.move",
    bodies=["tp_v4_anchor_pin"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4PinAnchorWorld",
)
add(
    "solid.move",
    bodies=["tp_v4_anchor_pin"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4PinAnchorOppose",
)
# Distal ear pin in distal part frame, flush with link outer face and ear inner face.
add(
    "solid.cylinder",
    diameter="pin_d",
    height="4.65 mm",
    base=["-11.45 mm", "6.25 mm", "8 mm"],
    axis=[1, 0, 0],
    operation="new",
    body_name="tp_v4_ear_pin",
    name="ThumbV4PinEar",
)
add(
    "solid.move",
    bodies=["tp_v4_ear_pin"],
    axis=[1, 0, 0],
    angle="-thumb_v4_theta",
    origin=[0, 0, 0],
    translate=[0, "thumb_dip_y", "thumb_dip_z + thumb_qz"],
    name="ThumbV4PinEarFlex",
)
add(
    "solid.move",
    bodies=["tp_v4_ear_pin"],
    axis=[-0.500194945742, -0.825835736735, -0.260385007606],
    angle="thumb_R_angle",
    origin=[0, 0, 0],
    translate=["-44", "4", "36"],
    name="ThumbV4PinEarWorld",
)
add(
    "solid.move",
    bodies=["tp_v4_ear_pin"],
    axis=[-0.6710100716628343, 0.573576436351046, 0.46984631039295416],
    angle="15 deg - thumb_opp_deg",
    origin=["-44", 4, 36],
    translate=[0, 0, 0],
    name="ThumbV4PinEarOppose",
)
add(
    "solid.combine",
    target="thumb_pins",
    tools=["tp_v4_ip_pin", "tp_v4_anchor_pin", "tp_v4_ear_pin"],
    operation="join",
    name="JoinThumbPins",
)

# ---------------------------------------------------------------- dynamic palm clearance
add(
    "solid.combine",
    target="palm_frame",
    tools=[
        "thumb_proximal",
        "thumb_distal",
        "thumb_pad",
        "thumb_link1",
        "thumb_pins",
        "thumb_cmc_yoke",
        "thumb_cmc_housing",
    ],
    operation="cut",
    keep_tools=True,
    name="PalmClearanceThumb",
)

with open(OUT, "w") as fh:
    json.dump({"commands": C}, fh, indent=1)
print(f"wrote {len(C)} commands to {OUT}")
