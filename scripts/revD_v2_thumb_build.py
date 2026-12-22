#!/usr/bin/env python3
"""Generate the Rev D v2 thumb swivel/pronation stack batch."""

import argparse
import json
import math
import os

P0 = [-44.0, 14.0, 27.029711272137785]
P1 = [-44.0, 39.75, 27.029711272137785]
LP = 36.0
WH_T = 6.5
YH_T = 5.2
SLOT_T = 3.5
TONGUE_T = 3.0
R_IP = 3.6
R_EAR_T = 3.45
R_LINK_T = 3.45
LINK_T = 2.2
LINK_W = 6.9
X_LINK_OFF = -9.5
ARM_X0, ARM_X1 = -8.4, -6.3
DIST_HALF = 7.2
YH_D = 5.5
L_DIST_T = 30.0
PAD_CY = 4.29193157
PAD_CZ = 21.63398


class Builder:
    def __init__(self):
        self.cmds = []
        self.uid = 0

    def add(self, cmd, **p):
        self.cmds.append({"command": cmd, "params": p})

    def uname(self, tag):
        self.uid += 1
        return f"RevDv2_{tag}_{self.uid}"

    def move(self, bodies, axis, angle, origin, translate, tag):
        self.add("solid.move", name=self.uname(tag), bodies=list(bodies), origin=origin,
                 axis=axis, angle=angle, translate=translate)

    def rotate_x_chain(self, bodies, tag, prefix_chain="", pronate=True, flex=False, translate_ip=False):
        if flex:
            self.move(bodies, [1, 0, 0], "-thumb_q_ip_deg", [0, 0, 0], [0, 0, 0], tag + "_flex")
        if translate_ip:
            self.move(bodies, [1, 0, 0], "0 deg", [0, 0, 0], [0, 0, "thumb_Lp"], tag + "_atip")
        if pronate:
            self.move(bodies, [0, 0, 1], "thumb_q_pron_deg", [0, 0, 0], [0, 0, 0], tag + "_pron")
        self.move(bodies, [1, 0, 0], "-thumb_q_swing_deg", [0, 0, 0], [0, 0, 0], tag + "_swing")
        self.move(bodies, [1, 0, 0], "0 deg", [0, 0, 0], P1, tag + "_p1")
        self.move(bodies, [0, 1, 0], "thumb_q_opp_deg", P0, [0, 0, 0], tag + "_opp")

    def extrude_circle_yz(self, body_name, cy, cz, r, x0, x1, tag):
        sk = self.uname(tag + "_sk")
        self.add("sketch.create", plane="YZ", offset=f"{x0:.6f} mm", name=sk)
        self.add("sketch.circle.center", sketch=sk, center=[cy, cz], radius=r)
        self.add("sketch.finish")
        self.add("solid.extrude", name=self.uname(tag + "_ex"), sketch=sk,
                 distance=f"{x1 - x0:.6f} mm", operation="new", body_name=body_name)

    def extrude_poly_yz(self, body_name, pts, x0, x1, tag):
        sk = self.uname(tag + "_sk")
        self.add("sketch.create", plane="YZ", offset=f"{x0:.6f} mm", name=sk)
        self.add("sketch.line", sketch=sk, points=[[y, z] for y, z in pts], closed=True)
        self.add("sketch.finish")
        self.add("solid.extrude", name=self.uname(tag + "_ex"), sketch=sk,
                 distance=f"{x1 - x0:.6f} mm", operation="new", body_name=body_name)

    def new_piece(self, target, state, tag):
        if not state["created"]:
            state["created"] = True
            return target
        return self.uname(tag + "_t")

    def bone_yz(self, target, state, tag, x0, x1, zh, dr, z_far, R, Y, angle_deg=45.0):
        pieces = []
        b = self.new_piece(target, state, tag + "_boss")
        self.extrude_circle_yz(b, 0.0, zh, R, x0, x1, tag + "_boss")
        if b != target:
            pieces.append(b)
        ang = math.radians(angle_deg)
        Ty = R * math.cos(ang)
        Tz = zh - dr * R * math.sin(ang)
        S = Y - R / math.cos(ang)
        zroot = zh + dr * S
        pal = [(Ty, Tz), (Y, zroot), (Y, z_far), (-0.5, z_far), (-0.5, Tz)]
        dor = [(-Ty, Tz), (-Y, zroot), (-Y, z_far), (0.5, z_far), (0.5, Tz)]
        for pts, tg in ((pal, "pal"), (dor, "dor")):
            b = self.new_piece(target, state, tag + "_" + tg)
            self.extrude_poly_yz(b, pts, x0, x1, tag + "_" + tg)
            if b != target:
                pieces.append(b)
        return pieces

    def join(self, target, pieces, tag):
        if pieces:
            self.add("solid.combine", name=self.uname(tag + "_join"), target=target,
                     tools=pieces, operation="join", keep_tools=False)

    def cut_x(self, target, cy, cz, x0, x1, tag, r="pin_bore_d / 2"):
        self.add("solid.cylinder", name=self.uname(tag), radius=r, height=f"{x1 - x0:.6f} mm",
                 base=[f"{x0:.6f} mm", f"{cy:.6f} mm", f"{cz:.6f} mm"], axis=[1, 0, 0],
                 operation="cut", targets=[target])


def build_commands():
    B = Builder()

    # ================================================= SWIVEL LUG + JOURNAL
    lug = "thumb_swivel_lug"
    B.add("solid.cylinder", name=B.uname("thumb_lug_boss"), radius="4.0 mm", height="8 mm",
          base=["-4 mm", "0 mm", "0 mm"], axis=[1, 0, 0], operation="new", body_name=lug)
    B.add("solid.box", name=B.uname("thumb_lug_neck"), length="8.0 mm", width="4.0 mm",
          height="1.2 mm", center=[0, 0, "4.0 mm"], operation="new", body_name=B.uname("thumb_lug_neck_body"))
    neck_body = B.cmds[-1]["params"]["body_name"]
    B.add("solid.cylinder", name=B.uname("thumb_lug_journal"), radius="5.0 mm", height="8.3 mm",
          base=["0 mm", "0 mm", "4.2 mm"], axis=[0, 0, 1], operation="new",
          body_name=B.uname("thumb_lug_journal_body"))
    journal_body = B.cmds[-1]["params"]["body_name"]
    B.add("solid.combine", name=B.uname("thumb_lug_join"), target=lug, tools=[neck_body, journal_body],
          operation="join", keep_tools=False)
    B.add("solid.cylinder", name=B.uname("thumb_lug_bore"), radius="pin_bore_d / 2", height="8.4 mm",
          base=["-4.2 mm", "0 mm", "0 mm"], axis=[1, 0, 0], operation="cut", targets=[lug])
    B.rotate_x_chain([lug], "thumb_lug", pronate=False)

    # ================================================= PRONATION COLLAR
    collar = "thumb_pron_collar"
    B.add("solid.cylinder", name=B.uname("thumb_collar_low"), radius="7.0 mm", height="2.0 mm",
          base=["0 mm", "0 mm", "6.8 mm"], axis=[0, 0, 1], operation="new", body_name=collar)
    B.add("solid.cylinder", name=B.uname("thumb_collar_up"), radius="6.5 mm", height="4.0 mm",
          base=["0 mm", "0 mm", "8.8 mm"], axis=[0, 0, 1], operation="new",
          body_name=B.uname("thumb_collar_up_body"))
    up_body = B.cmds[-1]["params"]["body_name"]
    B.add("solid.combine", name=B.uname("thumb_collar_join"), target=collar, tools=[up_body],
          operation="join", keep_tools=False)
    B.add("solid.cylinder", name=B.uname("thumb_collar_bore"), radius="5.05 mm", height="6.4 mm",
          base=["0 mm", "0 mm", "6.6 mm"], axis=[0, 0, 1], operation="cut", targets=[collar])
    B.rotate_x_chain([collar], "thumb_collar", pronate=True)

    # ================================================= THUMB PROXIMAL
    prox = "thumb_proximal"
    state = {"created": False}
    pieces = []
    z_fork = LP - 6.0
    # full-width shaft rectangle from root to fork root
    b = B.new_piece(prox, state, "thumb_prox_srect")
    B.extrude_poly_yz(b, [(-YH_T, 15.0), (YH_T, 15.0), (YH_T, z_fork), (-YH_T, z_fork)], -WH_T, WH_T, "thumb_prox_srect")
    if b != prox:
        pieces.append(b)
    # fork cheeks: override bone_yz by adding cheek-only profiles
    for bi, (x0, x1) in enumerate(((-WH_T, -SLOT_T), (SLOT_T, WH_T))):
        pieces += B.bone_yz(prox, state, f"thumb_prox_cheek{bi}", x0, x1, LP, -1, z_fork - 0.5, R_IP, YH_T, 45.0)
    # root flange disk on collar top
    B.add("solid.cylinder", name=B.uname("thumb_prox_flange"), radius="6.5 mm", height="2.5 mm",
          base=["0 mm", "0 mm", "12.9 mm"], axis=[0, 0, 1], operation="new",
          body_name=B.uname("thumb_prox_flange_b"))
    flange_b = B.cmds[-1]["params"]["body_name"]
    pieces.append(flange_b)
    # link1 anchor ear arm on -X side
    b = B.new_piece(prox, state, "thumb_prox_earm")
    B.extrude_circle_yz(b, 0.0, 17.5, R_EAR_T, ARM_X0, ARM_X1, "thumb_prox_earm")
    if b != prox:
        pieces.append(b)
    B.join(prox, pieces, "thumb_prox")
    # remove duplicate solid shaft (above bone_yz created fork boss profile; replace? check shape)
    B.cut_x(prox, 0.0, LP, -WH_T - 0.7, WH_T + 0.7, "thumb_prox_ip_bore")
    B.cut_x(prox, 0.0, 17.5, -10.6, ARM_X1, "thumb_prox_a_bore")
    B.rotate_x_chain([prox], "thumb_prox", pronate=True)

    # ================================================= THUMB DISTAL
    dist = "thumb_distal"
    state = {"created": False}
    pieces = []
    pieces += B.bone_yz(dist, state, "thumb_dist_tongue", -TONGUE_T, TONGUE_T, 0.0, 1, 5.7, R_IP, YH_D, 45.0)
    b = B.new_piece(dist, state, "thumb_dist_shaft")
    B.extrude_poly_yz(b, [(-YH_D, 5.5), (YH_D, 5.5), (YH_D, L_DIST_T), (-YH_D, L_DIST_T)], -DIST_HALF, DIST_HALF, "thumb_dist_shaft")
    if b != dist:
        pieces.append(b)
    b = B.new_piece(dist, state, "thumb_dist_earm")
    B.extrude_circle_yz(b, 6.25, 8.0, R_EAR_T, -8.4, -6.9, "thumb_dist_earm")
    if b != dist:
        pieces.append(b)
    B.join(dist, pieces, "thumb_dist")
    # pad pocket
    pocket_floor = PAD_CY - 1.65
    pocket_top = 6.0
    pocket_width = pocket_top - pocket_floor
    pocket_center_y = 0.5 * (pocket_top + pocket_floor)
    B.add("solid.box", name=B.uname("thumb_pad_pocket"), length="13.8 mm", width=f"{pocket_width:.6f} mm",
          height="11.4 mm", center=[0, f"{pocket_center_y:.6f} mm", f"{PAD_CZ:.6f} mm"], operation="cut", targets=[dist])
    B.cut_x(dist, 0.0, 0.0, -7.4, 7.4, "thumb_dist_ip_bore")
    B.cut_x(dist, 6.25, 8.0, -8.5, -6.7, "thumb_dist_e_bore")
    B.rotate_x_chain([dist], "thumb_dist", pronate=True, flex=True, translate_ip=True)

    # ================================================= THUMB PAD
    pad = "thumb_pad"
    B.add("solid.box", name=B.uname("thumb_pad_box"), length="13.6 mm", width="3.3 mm",
          height="11.2 mm", center=[0, f"{PAD_CY:.6f} mm", f"{PAD_CZ:.6f} mm"], operation="new", body_name=pad)
    B.add("solid.fillet", name=B.uname("thumb_pad_bevel"), body=pad,
          edges=[[0.0, PAD_CY + 1.65, PAD_CZ - 5.6]], radius="1.5 mm")
    B.rotate_x_chain([pad], "thumb_pad", pronate=True, flex=True, translate_ip=True)

    # ================================================= THUMB LINK1
    link = "thumb_link1"
    B.add("solid.box", name=B.uname("thumb_link_bar"), length=f"{LINK_T} mm", width=f"{LINK_W} mm",
          height="thumb_link_len", center=[0, 0, "thumb_link_len / 2"], operation="new", body_name=link)
    for ztag, zexpr in (("a", "0 mm"), ("b", "thumb_link_len")):
        B.add("solid.cylinder", name=B.uname("thumb_link_end_" + ztag), radius=f"{R_LINK_T} mm",
              height=f"{LINK_T} mm", base=[f"{-LINK_T / 2} mm", "0 mm", zexpr], axis=[1, 0, 0],
              operation="new", body_name=B.uname("thumb_link_endb_" + ztag))
        ebody = B.cmds[-1]["params"]["body_name"]
        B.add("solid.combine", name=B.uname("thumb_link_join_" + ztag), target=link,
              tools=[ebody], operation="join", keep_tools=False)
    B.add("solid.cylinder", name=B.uname("thumb_link_bore_a"), radius="pin_bore_d / 2", height="4 mm",
          base=["-2 mm", "0 mm", "0 mm"], axis=[1, 0, 0], operation="cut", targets=[link])
    B.add("solid.cylinder", name=B.uname("thumb_link_bore_b"), radius="pin_bore_d / 2", height="4 mm",
          base=["-2 mm", "0 mm", "thumb_link_len"], axis=[1, 0, 0], operation="cut", targets=[link])
    B.move([link], [1, 0, 0], "-thumb_link_psi", [0, 0, 0],
           [f"{X_LINK_OFF} mm", "thumb_link_A_y", "thumb_link_A_z"], "thumb_link_place")
    B.rotate_x_chain([link], "thumb_link_after", pronate=True)

    # ================================================= THUMB PINS
    pin_specs = [
        ("ip", -6.5, 13.0, "0 mm", "thumb_Lp"),
        ("a", -10.6, 4.3, "thumb_link_A_y", "thumb_link_A_z"),
        ("e", -10.6, 3.8, "thumb_link_Ey", "thumb_link_Ez"),
    ]
    pin_bodies = []
    for tag, x0, h, yexpr, zexpr in pin_specs:
        b = B.uname("thumb_pin_" + tag)
        B.add("solid.cylinder", name=B.uname("thumb_pin_make_" + tag), radius="pin_d / 2",
              height=f"{h:.4f} mm", base=[f"{x0:.4f} mm", yexpr, zexpr], axis=[1, 0, 0],
              operation="new", body_name=b)
        B.rotate_x_chain([b], "thumb_pin_" + tag, pronate=True)
        pin_bodies.append(b)
    B.add("solid.combine", name=B.uname("thumb_pins_join"), target="thumb_pins",
          tools=pin_bodies, operation="join", keep_tools=False)

    # ================================================= MATERIALS
    B.add("material.assign", bodies=[lug, prox, dist], material="Al 7075-T6 Satin")
    B.add("material.assign", bodies=[collar, link], material="Anodized 7075 Dark Gray")
    B.add("material.assign", bodies=[pad], material="Silicone Elastomer")
    B.add("material.assign", bodies=["thumb_pins"], material="17-4PH Steel")
    B.add("material.assign", bodies=["thumb_cmc_housing", "thumb_cmc_yoke"], material="Al 7075-T6 Satin")

    return B.cmds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="revD/revD_v2_thumb_commands.json")
    args = ap.parse_args()
    cmds = build_commands()
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump({"commands": cmds}, fh, indent=1)
    print(f"wrote {len(cmds)} commands to {out}")


if __name__ == "__main__":
    main()
