#!/usr/bin/env python3
"""Generate the Rev D v2 clean sketched finger subassembly batch."""

import argparse
import json
import math
import os

FINGERS = ["index", "middle", "ring", "pinky"]
SCALE = {"index": 0.94, "middle": 1.0, "ring": 0.95, "pinky": 0.78}
MCP_Z = {"index": 92.0, "middle": 96.0, "ring": 93.0, "pinky": 86.0}
SIDE1 = {"index": -1, "middle": -1, "ring": 1, "pinky": 1}
LINK1 = {
    "index": ((-2.457305, -6.75139), 39.601837),
    "middle": ((-2.45982, -6.7583), 42.149889),
    "ring": ((-2.457746, -6.752601), 40.025697),
    "pinky": ((-2.448746, -6.727875), 32.876755),
}
ED_BASE = (-3.079, -4.927)
B_BASE = (3.920845, -1.91331836)

WH = 5.1
PIP_FORK_HALF = 7.0
SLOT_HALF = 3.25
TONGUE_HALF = 3.0
Y_HALF = 5.5
R_HINGE = 3.6
FLANK_DEG = 45.0
R_TIP = {"index": 6.4, "middle": 6.5, "ring": 6.4, "pinky": 6.0}
R_LATERAL = 5.0
DOME_BASE_Z = 5.5
BODY_FILLET_R = 1.6
PAD_PROUD = 1.5
PAD_THICK = 4.5
PAD_TIP_MARGIN = 2.2
PAD_FILLET_R = 1.5
T_LINK_W = 2.2
T_LINK_W_W = 6.9
R_EAR = 3.45
X_OFF_LINK1 = 8.9
X_OFF_LINK2 = 8.2
LINK2_OUTER = 9.3
MID_HALF = PIP_FORK_HALF
Z_BODY_START = 8.5
ARM1_X0, ARM1_X1 = 7.05, 7.75
ARM_STRUT_X0, ARM_STRUT_X1 = 6.70, 7.10
ARM_STRUT_Y0, ARM_STRUT_Y1 = -5.2, -3.3
ARM_STRUT_Z0, ARM_STRUT_Z1 = -4.8, 10.5
ARM2_X0, ARM2_X1 = 5.6, 6.95
BEAR_X0, BEAR_X1 = 3.3, 6.95
PIN_BORE_R = "pin_bore_d / 2"
PIN_D = 3.0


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

    def extrude_circle(self, body_name, cy, cz, r, x0, x1, tag):
        sk = self.uname(tag + "_sk")
        self.add("sketch.create", plane="YZ", offset=f"{x0:.6f} mm", name=sk)
        self.add("sketch.circle.center", sketch=sk, center=[cy, cz], radius=r)
        self.add("sketch.finish")
        self.add("solid.extrude", name=self.uname(tag + "_ex"), sketch=sk,
                 distance=f"{x1 - x0:.6f} mm", operation="new", body_name=body_name)

    def extrude_poly(self, body_name, pts, x0, x1, tag):
        sk = self.uname(tag + "_sk")
        self.add("sketch.create", plane="YZ", offset=f"{x0:.6f} mm", name=sk)
        self.add("sketch.line", sketch=sk, points=[[y, z] for y, z in pts], closed=True)
        self.add("sketch.finish")
        self.add("solid.extrude", name=self.uname(tag + "_ex"), sketch=sk,
                 distance=f"{x1 - x0:.6f} mm", operation="new", body_name=body_name)

    def join_body(self, target, pieces, tag):
        for i, piece in enumerate(pieces):
            self.add("solid.combine", name=self.uname(f"{tag}_join{i}"), target=target, tools=[piece],
                     operation="join", keep_tools=False)

    def new_piece(self, target_body, state, tag):
        if not state["created"]:
            state["created"] = True
            return target_body
        return self.uname(tag + "_t")

    def bone_pieces(self, target, state, tag, x0, x1, zh, dr, z_far):
        pieces = []
        def circle(body, tag2):
            self.extrude_circle(body, 0.0, zh, R_HINGE, x0, x1, tag2)
            return body
        b = self.new_piece(target, state, tag + "_boss")
        circle(b, tag + "_boss")
        if b != target:
            pieces.append(b)
        Ty = R_HINGE * math.cos(math.radians(FLANK_DEG))
        Tz = zh - dr * R_HINGE * math.sin(math.radians(FLANK_DEG))
        S = Y_HALF - R_HINGE / math.cos(math.radians(FLANK_DEG))
        zroot = zh + dr * S
        pal = [(Ty, Tz), (Y_HALF, zroot), (Y_HALF, z_far), (-0.5, z_far), (-0.5, Tz)]
        dor = [(-Ty, Tz), (-Y_HALF, zroot), (-Y_HALF, z_far), (0.5, z_far), (0.5, Tz)]
        for pts, tg in ((pal, "pal"), (dor, "dor")):
            b = self.new_piece(target, state, tag + "_" + tg)
            self.extrude_poly(b, pts, x0, x1, tag + "_" + tg)
            if b != target:
                pieces.append(b)
        return pieces

    def rect_piece(self, target, state, y0, y1, z0, z1, x0, x1, tag):
        b = self.new_piece(target, state, tag)
        pts = [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]
        self.extrude_poly(b, pts, x0, x1, tag)
        return [] if b == target else [b]

    def circle_piece(self, target, state, cy, cz, r, x0, x1, tag):
        b = self.new_piece(target, state, tag)
        self.extrude_circle(b, cy, cz, r, x0, x1, tag)
        return [] if b == target else [b]

    def hull_two_circles(self, target, state, c1, r1, c2, r2, x0, x1, tag):
        # External tangent hull polygon plus two end circles.
        dx, dz = c2[0] - c1[0], c2[1] - c1[1]
        d = math.hypot(dx, dz)
        ux, uz = dx / d, dz / d
        gamma = math.acos(max(-1.0, min(1.0, (r1 - r2) / d)))
        pts = []
        for sgn in (1.0, -1.0):
            ang = sgn * gamma
            ex = ux * math.cos(ang) - uz * math.sin(ang)
            ez = ux * math.sin(ang) + uz * math.cos(ang)
            pts.append((sgn, (c1[0] + r1 * ex, c1[1] + r1 * ez), (c2[0] + r2 * ex, c2[1] + r2 * ez)))
        pos = next(item for item in pts if item[0] > 0)
        neg = next(item for item in pts if item[0] < 0)
        poly = [pos[1], pos[2], neg[2], neg[1]]
        pieces = []
        b = self.new_piece(target, state, tag + "_hull")
        self.extrude_poly(b, poly, x0, x1, tag + "_hull")
        if b != target:
            pieces.append(b)
        pieces += self.circle_piece(target, state, c1[0], c1[1], r1, x0, x1, tag + "_c1")
        pieces += self.circle_piece(target, state, c2[0], c2[1], r2, x0, x1, tag + "_c2")
        return pieces

    def cut_cyl_x(self, target, cy, cz, x0, x1, tag, r=PIN_BORE_R):
        self.add("solid.cylinder", name=self.uname(tag), radius=r, height=f"{x1 - x0:.6f} mm",
                 base=[f"{x0:.6f} mm", f"{cy:.6f} mm", f"{cz:.6f} mm"], axis=[1, 0, 0],
                 operation="cut", targets=[target])


def _solve_dorsal_angle(Y, R, yc, zc, z0):
    def residual(a):
        return yc - R * math.cos(a) + math.tan(a) * (z0 - (zc + R * math.sin(a))) + Y
    lo, hi = math.radians(-45.0), math.radians(20.0)
    flo, fhi = residual(lo), residual(hi)
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        fm = residual(mid)
        if (flo <= 0.0) == (fm <= 0.0):
            lo, flo = mid, fm
        else:
            hi = mid
    return 0.5 * (lo + hi)


def build_distal_shaft(B, tag, body, Ld, half_width, R, r_lat, fillet_r):
    Y = Y_HALF
    z0 = DOME_BASE_Z
    zc = Ld - R
    yc = Y - R
    alpha = _solve_dorsal_angle(Y, R, yc, zc, z0)
    yt = yc - R * math.cos(alpha)
    zt = zc + R * math.sin(alpha)
    # smooth side profile extruded across the phalanx width
    sk = B.uname(tag + "_side_sk")
    B.add("sketch.create", plane="YZ", offset=f"{-half_width:.6f} mm", name=sk)
    B.add("sketch.line", sketch=sk, points=[[-Y, z0], [Y, z0], [Y, zc]])
    B.add("sketch.line", sketch=sk, points=[[yt, zt], [-Y, z0]])
    B.add("sketch.arc.center_point", sketch=sk, center=[yc, zc], start=[Y, zc], end=[yt, zt], clockwise=False)
    B.add("sketch.finish")
    B.add("solid.extrude", name=B.uname(tag + "_side_ex"), sketch=sk,
          distance=f"{2.0 * half_width:.6f} mm", operation="new", body_name=body)
    # transverse plan clip with rounded lateral tip corners
    zcp = Ld - r_lat
    cx = half_width - r_lat
    sk2 = B.uname(tag + "_plan_sk")
    B.add("sketch.create", plane="XZ", offset="-40 mm", name=sk2)
    B.add("sketch.line", sketch=sk2, points=[[-half_width, -5.0], [half_width, -5.0], [half_width, -zcp]])
    B.add("sketch.arc.center_point", sketch=sk2, center=[cx, -zcp], start=[half_width, -zcp],
          end=[cx, -Ld], clockwise=True)
    B.add("sketch.line", sketch=sk2, points=[[cx, -Ld], [-cx, -Ld]])
    B.add("sketch.arc.center_point", sketch=sk2, center=[-cx, -zcp], start=[-cx, -Ld],
          end=[-half_width, -zcp], clockwise=True)
    B.add("sketch.line", sketch=sk2, points=[[-half_width, -zcp], [-half_width, -5.0]])
    B.add("sketch.finish")
    clip = B.uname(tag + "_plan_clip")
    B.add("solid.extrude", name=B.uname(tag + "_plan_ex"), sketch=sk2,
          distance="80 mm", operation="new", body_name=clip)
    B.add("solid.combine", name=B.uname(tag + "_plan_cut"), target=body, tools=[clip],
          operation="intersect", keep_tools=False)
    # continuous edge fillets along dorsal crown and lateral ridges
    theta_plan = math.asin(max(-1.0, min(1.0, (zcp - zc) / R)))
    theta_side_pal = 0.5 * theta_plan
    th_t = math.atan2(zt - zc, yt - yc)
    if th_t < 0:
        th_t += 2.0 * math.pi
    th_dor_plan = math.pi - theta_plan
    if th_t < th_dor_plan:
        th_t += 2.0 * math.pi
    theta_side_dor = 0.5 * (th_dor_plan + th_t)
    px = half_width
    picks = []
    picks.append([-px, 0.5 * (-Y + yt), 0.5 * (z0 + zt)])
    picks.append([px, 0.5 * (-Y + yt), 0.5 * (z0 + zt)])
    for sg in (-1.0, 1.0):
        picks.append([sg * px, yc + R * math.cos(theta_side_pal), zc + R * math.sin(theta_side_pal)])
        picks.append([sg * px, yc + R * math.cos(theta_side_dor), zc + R * math.sin(theta_side_dor)])
    zm = 0.5 * (zcp + Ld)
    sy = math.sqrt(max(0.0, R * R - (zm - zc) ** 2))
    sx = cx + math.sqrt(max(0.0, r_lat * r_lat - (zm - zcp) ** 2))
    yp, yd = yc + sy, yc - sy
    picks.append([-sx, yp, zm])
    picks.append([-sx, yd, zm])
    picks.append([sx, yd, zm])
    picks.append([sx, yp, zm])
    B.add("solid.fillet", name=B.uname(tag + "_dome_fillet"), body=body,
          edges=picks, radius=f"{fillet_r:.4f} mm")
    return {"yc": yc, "zc": zc, "alpha_deg": math.degrees(alpha), "yt": yt, "zt": zt}


def build_pad_pocket(B, tag, body, pad_name, Ld, R, yc, zc, pad_half, pad_thick,
                     proud, Hpad, margin, fillet_r, prox_clear=0.10, relief=0.0):
    Y = Y_HALF
    z_end = Ld - margin
    z_start = z_end - Hpad
    zcp = z_end - pad_half
    floor = Y + proud - pad_thick
    clr = 0.10
    # machined pocket: plan footprint expanded around the pad; proximal wall
    # can be closed up to remove the exposed rim sliver at the pad upper edge
    rp = pad_half + clr
    skp = B.uname(tag + "_pocket_sk")
    B.add("sketch.create", plane="XZ", offset=f"{floor:.6f} mm", name=skp)
    B.add("sketch.line", sketch=skp,
          points=[[-rp, -(z_start - prox_clear)], [rp, -(z_start - prox_clear)], [rp, -zcp]])
    B.add("sketch.arc.center_point", sketch=skp, center=[0.0, -zcp], start=[rp, -zcp],
          end=[-rp, -zcp], clockwise=True)
    B.add("sketch.line", sketch=skp, points=[[-rp, -zcp], [-rp, -(z_start - prox_clear)]])
    B.add("sketch.finish")
    pocket = B.uname(tag + "_pocket_tool")
    B.add("solid.extrude", name=B.uname(tag + "_pocket_ex"), sketch=skp,
          distance="12 mm", operation="new", body_name=pocket)
    B.add("solid.combine", name=B.uname(tag + "_pocket_cut"), target=body, tools=[pocket],
          operation="cut", keep_tools=False)
    if relief > 0.0:
        # shallow machined relief at the proximal pocket edge removes the body rim sliver
        rd = 1.2
        y_top = Y + 4.0
        y_bot = Y - rd
        B.add("solid.box", name=B.uname(tag + "_pocket_relief"), length="24 mm",
              width=f"{y_top - y_bot:.6f} mm",
              height=f"{relief + 0.05:.6f} mm",
              center=[0.0, 0.5 * (y_top + y_bot), z_start - 0.5 * relief + 0.025],
              operation="cut", targets=[body])
    # conformal silicone pad side profile
    y_end = yc + proud + math.sqrt(max(0.0, R * R - (z_end - zc) ** 2))
    sk = B.uname(tag + "_pad_side_sk")
    B.add("sketch.create", plane="YZ", offset=f"{-(pad_half + 1.0):.6f} mm", name=sk)
    B.add("sketch.line", sketch=sk,
          points=[[floor, z_start], [Y + proud, z_start], [Y + proud, zc]])
    B.add("sketch.arc.center_point", sketch=sk, center=[yc + proud, zc],
          start=[Y + proud, zc], end=[y_end, z_end], clockwise=False)
    B.add("sketch.line", sketch=sk, points=[[y_end, z_end], [floor, z_end], [floor, z_start]])
    B.add("sketch.finish")
    B.add("solid.extrude", name=B.uname(tag + "_pad_side_ex"), sketch=sk,
          distance=f"{2.0 * (pad_half + 1.0):.6f} mm", operation="new", body_name=pad_name)
    # plan clip with rounded distal end
    sk2 = B.uname(tag + "_pad_plan_sk")
    B.add("sketch.create", plane="XZ", offset="-20 mm", name=sk2)
    B.add("sketch.line", sketch=sk2, points=[[-pad_half, -z_start], [pad_half, -z_start], [pad_half, -zcp]])
    B.add("sketch.arc.center_point", sketch=sk2, center=[0.0, -zcp], start=[pad_half, -zcp],
          end=[-pad_half, -zcp], clockwise=True)
    B.add("sketch.line", sketch=sk2, points=[[-pad_half, -zcp], [-pad_half, -z_start]])
    B.add("sketch.finish")
    clip = B.uname(tag + "_pad_plan_clip")
    B.add("solid.extrude", name=B.uname(tag + "_pad_plan_ex"), sketch=sk2,
          distance="40 mm", operation="new", body_name=clip)
    B.add("solid.combine", name=B.uname(tag + "_pad_plan_cut"), target=pad_name, tools=[clip],
          operation="intersect", keep_tools=False)
    # soft 1.5 mm perimeter radius on the exposed pad face
    z_arc = zcp + pad_half * math.sqrt(0.5)
    x_arc = pad_half * math.sqrt(0.5)
    y_arc = (Y + proud) if z_arc <= zc else yc + proud + math.sqrt(max(0.0, R * R - (z_arc - zc) ** 2))
    z_side = 0.5 * (z_start + zc)
    picks = [
        [0.0, Y + proud, z_start],
        [-pad_half, Y + proud, z_side],
        [pad_half, Y + proud, z_side],
        [x_arc, y_arc, z_arc],
    ]
    B.add("solid.fillet", name=B.uname(tag + "_pad_fillet"), body=pad_name,
          edges=picks, radius=f"{fillet_r:.4f} mm")
    return {"z_start": z_start, "z_end": z_end, "floor": floor, "y_end": y_end}


def x_expr(fn, off):
    if off >= 0:
        return f"{fn}_x + {off:.4f} mm"
    return f"{fn}_x - {abs(off):.4f} mm"


def build_finger(B, fn, body_lists):
    s = SCALE[fn]
    Lp, Lm, Ld = 44.0 * s, 28.0 * s, 24.0 * s
    mcp_z = MCP_Z[fn]
    s1 = SIDE1[fn]
    s2 = -s1
    em_y, em_z = LINK1[fn][0]
    ed_y, ed_z = ED_BASE[0] * s, ED_BASE[1] * s
    By, Bz = B_BASE[0] * s, B_BASE[1] * s
    Bz_local = Lp + Bz

    def band(side, a, b):
        lo, hi = side * a, side * b
        return (min(lo, hi), max(lo, hi))

    def add_body(name, kind):
        body_lists[kind].append(name)

    # ====================================================== PROXIMAL
    body = f"{fn}_proximal"
    state = {"created": False}
    pieces = []
    z_fork = Lp - 7.0
    pieces += B.bone_pieces(body, state, fn + "_prox_mcp", -WH, WH, 0.0, 1, z_fork)
    for bi, (x0, x1) in enumerate((band(1, SLOT_HALF, PIP_FORK_HALF), band(-1, SLOT_HALF, PIP_FORK_HALF))):
        pieces += B.bone_pieces(body, state, f"{fn}_prox_pip_{bi}", x0, x1, Lp, -1, z_fork - 0.5)
    # link2 B ear boss on side2, recessed 0.04 mm inside the 14 mm fork face
    bx0, bx1 = band(s2, WH - 0.4, PIP_FORK_HALF - 0.04)
    bo0, bo1 = band(s2, BEAR_X0, BEAR_X1)
    pieces += B.circle_piece(body, state, By, Bz_local, R_EAR, bx0, bx1, fn + "_prox_bear")
    # horn lug on palmar side (local X +-2)
    pieces += B.circle_piece(body, state, 11.0, 8.0, 3.4, -2.0, 2.0, fn + "_horn_boss")
    pieces += B.rect_piece(body, state, 4.0, 9.5, 5.5, 10.5, -2.0, 2.0, fn + "_horn_web")
    B.join_body(body, pieces, fn + "_prox_join")
    B.cut_cyl_x(body, 0.0, 0.0, -WH - 1.0, WH + 1.0, fn + "_prox_mcp_bore")
    B.cut_cyl_x(body, 0.0, Lp, -PIP_FORK_HALF - 1.0, PIP_FORK_HALF + 1.0, fn + "_prox_pip_bore")
    B.cut_cyl_x(body, By, Bz_local, bo0 - 0.2, bo1 + 0.2, fn + "_prox_b_bore")
    B.cut_cyl_x(body, 11.0, 8.0, -2.5, 2.5, fn + "_prox_horn_bore")
    B.move([body], [1, 0, 0], f"-{fn}_curl_deg", [0, 0, 0],
           [f"{fn}_x", "0 mm", f"{fn}_mcp_z"], fn + "_prox_place")
    add_body(body, "phalanges")

    # ====================================================== MIDDLE
    body = f"{fn}_middle"
    state = {"created": False}
    pieces = []
    z_wide_start = Z_BODY_START
    z_fork_m = Lm - 6.0
    # recessed 6.00 mm central PIP tongue
    pieces += B.bone_pieces(body, state, fn + "_mid_pip", -TONGUE_HALF, TONGUE_HALF, 0.0, 1, z_wide_start + 0.2)
    # full 14.00 mm middle body width, stepped back out distal to the PIP fork sweep envelope
    z_full_end = Lm - 10.0
    pieces += B.rect_piece(body, state, -Y_HALF, Y_HALF, z_wide_start, z_full_end,
                           -MID_HALF, MID_HALF, fn + "_mid_shaft")
    # narrowed DIP shank preserves the existing 10.2 mm DIP fork and link2 ear clearances
    pieces += B.rect_piece(body, state, -Y_HALF, Y_HALF, z_full_end - 0.5, z_fork_m,
                           -WH, WH, fn + "_mid_shank")
    for bi, (x0, x1) in enumerate((band(1, SLOT_HALF, WH), band(-1, SLOT_HALF, WH))):
        pieces += B.bone_pieces(body, state, f"{fn}_mid_dip_{bi}", x0, x1, Lm, -1, z_fork_m - 0.5)
    # link1 ear boss and clean dorsal strut on side1, clear of the PIP pin projection
    ax0, ax1 = band(s1, ARM1_X0, ARM1_X1)
    pieces += B.circle_piece(body, state, em_y, em_z, R_EAR, ax0, ax1, fn + "_mid_earboss")
    pieces += B.rect_piece(body, state, ARM_STRUT_Y0, ARM_STRUT_Y1, ARM_STRUT_Z0,
                           min(ARM_STRUT_Z1, z_fork_m), ax0, ax1, fn + "_mid_earstrut")
    sx0, sx1 = band(s1, ARM_STRUT_X0, ARM_STRUT_X1)
    pieces += B.rect_piece(body, state, ARM_STRUT_Y0, ARM_STRUT_Y1, z_wide_start,
                           min(ARM_STRUT_Z1, z_fork_m), sx0, sx1, fn + "_mid_earbridge")
    B.join_body(body, pieces, fn + "_mid_join")
    B.cut_cyl_x(body, 0.0, 0.0, -WH - 1.0, WH + 1.0, fn + "_mid_pip_bore")
    B.cut_cyl_x(body, 0.0, Lm, -WH - 1.0, WH + 1.0, fn + "_mid_dip_bore")
    B.cut_cyl_x(body, em_y, em_z, ax0 - 0.3, ax1 + 0.3, fn + "_mid_ebore")
    B.move([body], [1, 0, 0], f"-{fn}_gamma", [0, 0, 0],
           [f"{fn}_x", f"{fn}_PIP_y", f"{fn}_PIP_z"], fn + "_mid_place")
    add_body(body, "phalanges")

    # ====================================================== DISTAL
    body = f"{fn}_distal"
    state = {"created": False}
    R_tip = R_TIP[fn]
    dome = build_distal_shaft(B, fn + "_dist_dome", body, Ld, WH, R_tip, R_LATERAL, BODY_FILLET_R)
    state["created"] = True
    pieces = []
    pieces += B.bone_pieces(body, state, fn + "_dist_dip", -TONGUE_HALF, TONGUE_HALF, 0.0, 1, 5.7)
    # link2 E ear arm on side2
    ax0, ax1 = band(s2, ARM2_X0, ARM2_X1)
    c_ear_d = (ed_y, ed_z)
    pieces += B.hull_two_circles(body, state, c_ear_d, R_EAR, (0.0, 9.5), 2.2, ax0, ax1, fn + "_dist_earm")
    tx0, tx1 = band(s2, 4.7, ARM2_X1)
    pieces += B.rect_piece(body, state, -4.0, 4.0, 5.5, 8.0, tx0, tx1, fn + "_dist_etab")
    B.join_body(body, pieces, fn + "_dist_join")
    # conformal pad pocket and silicone pad
    Hpad = 12.2 * (s / 0.94)
    pad = f"{fn}_pad"
    build_pad_pocket(B, fn + "_dist_pad", body, pad, Ld, R_tip, dome["yc"], dome["zc"],
                     WH, PAD_THICK, PAD_PROUD, Hpad, PAD_TIP_MARGIN, PAD_FILLET_R,
                     prox_clear=0.01 if fn in ("index", "middle", "ring") else 0.10,
                     relief=1.2 if fn in ("index", "middle", "ring") else 0.0)
    B.cut_cyl_x(body, 0.0, 0.0, -WH - 1.0, WH + 1.0, fn + "_dist_dip_bore")
    B.cut_cyl_x(body, ed_y, ed_z, ax0 - 0.3, ax1 + 0.3, fn + "_dist_ebore")
    B.move([body], [1, 0, 0], f"-{fn}_delta", [0, 0, 0],
           [f"{fn}_x", f"{fn}_DIP_y", f"{fn}_DIP_z"], fn + "_dist_place")
    add_body(body, "phalanges")
    # ====================================================== PAD
    B.move([pad], [1, 0, 0], f"-{fn}_delta", [0, 0, 0],
           [f"{fn}_x", f"{fn}_DIP_y", f"{fn}_DIP_z"], fn + "_pad_place")
    add_body(pad, "pads")

    # ====================================================== LINKS
    link_specs = (
        ("link1", LINK1[fn][1], f"{fn}_L1_psi", s1 * X_OFF_LINK1, "links"),
        ("link2", 26.04791016 * s, f"{fn}_L2_psi", s2 * X_OFF_LINK2, "links"),
    )
    for idx, (tag, link_len, psi_name, xoff, lbody_kind) in enumerate(link_specs):
        lbody = f"{fn}_{tag}"
        sk = B.uname(fn + "_" + tag + "_sk")
        B.add("sketch.create", plane="YZ", offset=f"{-T_LINK_W / 2.0:.6f} mm", name=sk)
        B.add("sketch.slot.center_to_center", sketch=sk, p0=[0.0, 0.0], p1=[0.0, link_len], width=T_LINK_W_W)
        B.add("sketch.finish")
        B.add("solid.extrude", name=B.uname(fn + "_" + tag + "_body"), sketch=sk,
              distance=f"{T_LINK_W:.4f} mm", operation="new", body_name=lbody)
        B.add("solid.cylinder", name=B.uname(fn + "_" + tag + "_bore0"), radius=PIN_BORE_R, height="4 mm",
              base=["-2 mm", "0 mm", "0 mm"], axis=[1, 0, 0], operation="cut", targets=[lbody])
        B.add("solid.cylinder", name=B.uname(fn + "_" + tag + "_bore1"), radius=PIN_BORE_R, height="4 mm",
              base=["-2 mm", "0 mm", f"{link_len:.6f} mm"], axis=[1, 0, 0], operation="cut", targets=[lbody])
        if tag == "link1":
            trans = [x_expr(fn, xoff), f"{fn}_L1_A_y", f"{fn}_L1_A_z"]
        else:
            trans = [x_expr(fn, xoff), f"{fn}_L2_B_yw", f"{fn}_L2_B_zw"]
        B.move([lbody], [1, 0, 0], f"-{psi_name}", [0, 0, 0], trans, fn + "_" + tag + "_place")
        add_body(lbody, "links")

    # ====================================================== PINS
    pin_group = f"{fn}_pins"
    pin_defs = []
    # name, local_x0, length, y_expr, z_expr
    pin_defs.append((fn + "_pin_mcp", -7.75, 15.5, "0 mm", f"{fn}_mcp_z"))
    pin_defs.append((fn + "_pin_pip", -PIP_FORK_HALF, 2 * PIP_FORK_HALF, f"{fn}_PIP_y", f"{fn}_PIP_z"))
    pin_defs.append((fn + "_pin_dip", -WH, 2 * WH, f"{fn}_DIP_y", f"{fn}_DIP_z"))
    if s1 > 0:
        pin_defs.append((fn + "_pin_l1a", 5.7, 4.3, f"{fn}_L1_A_y", f"{fn}_L1_A_z"))
        pin_defs.append((fn + "_pin_l1e", ARM1_X0, 10.0 - ARM1_X0, f"{fn}_L1_E_y", f"{fn}_L1_E_z"))
    else:
        pin_defs.append((fn + "_pin_l1a", -10.0, 4.3, f"{fn}_L1_A_y", f"{fn}_L1_A_z"))
        pin_defs.append((fn + "_pin_l1e", -10.0, 10.0 - ARM1_X0, f"{fn}_L1_E_y", f"{fn}_L1_E_z"))
    if s2 > 0:
        pin_defs.append((fn + "_pin_l2b", BEAR_X0, LINK2_OUTER - BEAR_X0, f"{fn}_L2_B_yw", f"{fn}_L2_B_zw"))
        pin_defs.append((fn + "_pin_l2e", ARM2_X0, LINK2_OUTER - ARM2_X0, f"{fn}_L2_E_yw", f"{fn}_L2_E_zw"))
    else:
        pin_defs.append((fn + "_pin_l2b", -LINK2_OUTER, LINK2_OUTER - BEAR_X0, f"{fn}_L2_B_yw", f"{fn}_L2_B_zw"))
        pin_defs.append((fn + "_pin_l2e", -LINK2_OUTER, LINK2_OUTER - ARM2_X0, f"{fn}_L2_E_yw", f"{fn}_L2_E_zw"))
    hx0, hlen = {"index": (-3.45, 7.03), "middle": (-3.555, 6.985), "ring": (-3.455, 7.04), "pinky": (-3.59, 7.035)}[fn]
    pin_defs.append((fn + "_pin_horn", hx0, hlen, f"{fn}_horn_y", f"{fn}_horn_z"))

    tools = []
    for i, (pname, lx0, length, yexpr, zexpr) in enumerate(pin_defs):
        bname = pin_group if i == 0 else B.uname(fn + "_pintmp")
        B.add("solid.cylinder", name=B.uname(pname), radius=f"({PIN_D} mm) / 2", height=f"{length:.4f} mm",
              base=[x_expr(fn, lx0), yexpr, zexpr], axis=[1, 0, 0], operation="new", body_name=bname)
        if i > 0:
            tools.append(bname)
    B.add("solid.combine", name=B.uname(fn + "_pins_join"), target=pin_group, tools=tools,
          operation="join", keep_tools=False)
    add_body(pin_group, "pins")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="revD/revD_v2_finger_commands.json")
    args = ap.parse_args()
    B = Builder()
    body_lists = {"phalanges": [], "pads": [], "links": [], "pins": []}
    for fn in FINGERS:
        build_finger(B, fn, body_lists)
    B.add("material.assign", bodies=body_lists["phalanges"], material="Al 7075-T6 Satin")
    B.add("material.assign", bodies=body_lists["links"], material="Anodized 7075 Dark Gray")
    B.add("material.assign", bodies=body_lists["pins"], material="17-4PH Steel")
    B.add("material.assign", bodies=body_lists["pads"], material="Silicone Elastomer")
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump({"commands": B.cmds}, fh, indent=1)
    print(f"wrote {len(B.cmds)} commands to {out}")


if __name__ == "__main__":
    main()
