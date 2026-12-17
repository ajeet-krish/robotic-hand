import numpy as np, math, sys

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
from thumb_geom import *

# ---------------- thumb kinematics ----------------
BETA = 44.8
A_AX = np.array([0.0, math.sin(math.radians(BETA)), math.cos(math.radians(BETA))])
C = np.array([-44.0, 6.0, 36.0])
D_BASE = np.array([-14.7, 14.14, 10.25])
M0 = C + D_BASE
Q = Rz(-41.84) @ Ry(12.46) @ Rx(7.33)
V0 = Q @ np.array([1.0, 0, 0])
W0 = Q @ np.array([0.0, 1, 0])
U0 = Q @ np.array([0.0, 0, 1.0])
LP = 34.0
LD = 26.0
ET_Y = -2.89613337
ET_Z = -11.69572352
L1 = 28.0701730403
A_LOC = np.array([7.0, -4.0])  # fixed anchor in the MCP frame (y,z)


def loop(opp, curl):
    Py = LP * math.sin(math.radians(curl))
    Pz = LP * math.cos(math.radians(curl))
    dy = 7 - Py
    dz = -4 - Pz
    D = math.hypot(dy, dz)
    r1 = math.hypot(ET_Y, ET_Z)
    chic = (D * D + r1 * r1 - L1 * L1) / (2 * D * r1)
    chi = math.degrees(math.acos(chic))
    phie = math.degrees(math.atan2(ET_Y, ET_Z))
    thetad = math.degrees(math.atan2(dy, dz))
    delta = thetad + chi - phie
    er_y = ET_Y * math.cos(math.radians(delta)) + ET_Z * math.sin(math.radians(delta))
    er_z = -ET_Y * math.sin(math.radians(delta)) + ET_Z * math.cos(math.radians(delta))
    E_y = Py + er_y
    E_z = Pz + er_z
    psi = math.degrees(math.atan2(E_y - 7, E_z + 4))
    return dict(
        Py=Py, Pz=Pz, delta=delta, E_y=E_y, E_z=E_z, psi=psi, opp_rot=opp - 15.0
    )


def tf_world(p, k, opp, curl):
    """local (proximal) point -> world"""
    pr = Rx(-curl) @ np.asarray(p, float)
    q = Q @ pr + M0
    return rot_about(q, A_AX, k["opp_rot"], C)


def tf_prox_frame(p, opp, curl):
    return tf_world(p, loop(opp, curl), opp, curl)


def tf_distal(p, opp, curl):
    k = loop(opp, curl)
    R = Rx(-k["delta"]) @ np.asarray(p, float)
    q = Q @ (R + np.array([0, k["Py"], k["Pz"]])) + M0
    return rot_about(q, A_AX, k["opp_rot"], C)


def tf_link1(p, opp, curl, xoff):
    k = loop(opp, curl)
    R = Rx(-k["psi"]) @ np.asarray(p, float)
    q = Q @ (R + np.array([xoff, 7.0, -4.0])) + M0
    return rot_about(q, A_AX, k["opp_rot"], C)


def tf_yoke_open(p, opp, curl):
    return rot_about(p, A_AX, opp - 15.0, C)


# ---------------- CSG ----------------
class CSG:
    def __init__(self):
        self.ops = []  # list of ('u'|'s', Prim)

    def add(self, p, sub=False):
        self.ops.append(("s" if sub else "u", p))
        return self

    def sdf(self, P):
        d = np.full(len(P), 1e9)
        pos_sub = []
        for kind, prim in self.ops:
            v = prim.sdf(P)
            if kind == "u":
                d = np.minimum(d, v)
            else:
                d = np.maximum(d, -v)
        return d

    def sample(self, n=500):
        pts = []
        for kind, prim in self.ops:
            if kind == "u":
                pts.append(
                    prim.sample(
                        max(80, n // max(1, sum(1 for k, _ in self.ops if k == "u")))
                    )
                )
        P = np.vstack(pts)
        d = self.sdf(P)
        # keep points near the surface (remove buried by cutters)
        return P[(d > -0.35) & (d < 0.6)]


def placed(prim_list, fn):
    out = []
    for p in prim_list:
        if isinstance(p, Sphere):
            out.append(Sphere(fn(p.c), p.r))
        elif isinstance(p, Cyl):
            b = fn(p.b)
            a = fn(p.b + p.a) - b
            out.append(Cyl(b, a, p.r, p.h))
        elif isinstance(p, Box):
            c = fn(p.c)
            R = np.stack([fn(p.c + p.R[:, i]) - c for i in range(3)], axis=1)
            out.append(Box(c, p.hs * 2, R))
    return out


# ---------------- part builders (constructed at nominal open frame, then transformed) ----------------
def yoke_parts(
    ball_r=2.2,
    r_rot=6.5,
    r_ear=4.2,
    bridge_end=-0.8,
    r_bridge=2.4,
    r_arm=2.6,
    ball_theta=-110.0,
    ball_R=12.0,
    ball_ax=6.25,
    arm_from=(140.0, 2.75),
    arm_to_s=-5.4,
):
    """returns list of prims in design frame (open pose unrotated)."""
    Pbr = M0 - 6.5 * U0
    prims = []
    prims.append(Cyl(C + 4.25 * A_AX, A_AX, r_rot, 4.0))
    prims.append(Cyl(M0 + 3.25 * V0, V0, r_ear, 2.2))
    prims.append(Cyl(M0 - 5.45 * V0, V0, r_ear, 2.2))
    s0 = -5.45
    prims.append(Cyl(Pbr + s0 * V0, V0, r_bridge, bridge_end - s0))
    # arm: from rotor rim point to bridge point at arm_to_s
    # rotor rim point: along radial direction theta at axial arm_from[1]
    th = math.radians(arm_from[0])
    rvec = A_AX
    e_x = np.array([1.0, 0, 0])
    pvec = np.array([0.0, math.cos(math.radians(BETA)), -math.sin(math.radians(BETA))])
    u = math.cos(th) * e_x + math.sin(th) * pvec
    q_from = C + (4.25 + arm_from[1]) * A_AX + r_rot * u
    q_to = Pbr + arm_to_s * V0
    L = np.linalg.norm(q_to - q_from)
    prims.append(Cyl(q_from, q_to - q_from, r_arm, L))
    # horn
    u_b = (
        math.cos(math.radians(ball_theta)) * e_x
        + math.sin(math.radians(ball_theta)) * pvec
    )
    ball_c = C + ball_ax * A_AX + ball_R * u_b
    tab_r0 = r_rot - 0.9
    prims.append(
        Cyl(
            C + ball_ax * A_AX + tab_r0 * u_b,
            u_b,
            1.6,
            ball_R - tab_r0,
        )
    )
    prims.append(Sphere(ball_c, ball_r))
    return prims, ball_c


def proximal_parts():
    g = CSG()
    L = LP
    g.add(Box([0, 0, 2], [6, 9, 12]))
    g.add(Box([1.7, 0, (L + 4) / 2], [12.6, 14, L - 10]))
    g.add(Box([0.2, 0, L - 3.5], [9.6, 14, 7]))
    g.add(Box([0, 0, L - 2], [6.5, 16, 8]), sub=True)  # distal slot
    g.add(Cyl([-4, 0, 0], [1, 0, 0], 1.55, 8), sub=True)  # mcp bore
    g.add(Cyl([-6.5, 0, L], [1, 0, 0], 1.55, 12.5), sub=True)
    g.add(Box([0, -6.5, (L + 7) / 2], [3, 2, L - 11]), sub=True)
    g.add(Box([0, 0, L / 2], [16, 5, L - 24]), sub=True)
    return g


def distal_parts():
    g = CSG()
    g.add(Box([0, 0, 2], [6, 9, 12]))
    g.add(Box([0, 0, 16], [15, 12, 20]))
    g.add(Box([-2.825, -2.75, -6], [3.65, 5.5, 16]))
    g.add(Cyl([-8, 0, 0], [1, 0, 0], 1.55, 16), sub=True)
    g.add(Cyl([-8, ET_Y, ET_Z], [1, 0, 0], 1.55, 16), sub=True)
    g.add(Box([0, -5.5, 14.5], [3, 2, 17]), sub=True)
    return g


def link1_parts(xoff):
    g = CSG()
    g.add(Box([xoff, 7, -4], [2.2, 0, 0]))  # placeholder replaced below
    g.ops = []
    # approximated with capsule: two spheres + cylinder along local Z; easier: construct via sample points of extruded slot
    return None


if __name__ == "__main__":
    opp, curl = 15.0, 5.0
    k = loop(opp, curl)
    print("loop", k)
    yprims, ball = yoke_parts()
    # palm clearance of yoke parts
    for i, pr in enumerate(yprims):
        d = palm_min_dist(placed([pr], lambda p: tf_yoke_open(p, opp, curl)))
        print("yoke part", i, type(pr).__name__, "palm dist", round(d, 2))
    print("ball", ball)


# ---------------- extended study ----------------
def link1_csg(xoff=0.0):
    g = CSG()
    g.add(Box([0, 0, L1 / 2], [2.2, 5.5, L1]))
    g.add(Cyl([-1.1, 0, 0], [1, 0, 0], 2.75, 2.2))
    g.add(Cyl([-1.1, 0, L1], [1, 0, 0], 2.75, 2.2))
    g.add(Cyl([-2, 0, 0], [1, 0, 0], 1.55, 4), sub=True)
    g.add(Cyl([-2, 0, L1], [1, 0, 0], 1.55, 4), sub=True)
    return g

def transform_csg(g, fn):
    out = CSG()
    for kind, pr in g.ops:
        if isinstance(pr, Sphere):
            np_ = Sphere(fn(pr.c), pr.r)
        elif isinstance(pr, Cyl):
            b = fn(pr.b)
            a = fn(pr.b + pr.a) - b
            np_ = Cyl(b, a, pr.r, pr.h)
        else:
            c = fn(pr.c)
            R = np.stack([fn(pr.c + pr.R[:, i]) - c for i in range(3)], axis=1)
            # keep only rotation part (fn may include translation only + rotation, orthonormal scaled 1)
            np_ = Box(c, pr.hs * 2, R)
        out.ops.append((kind, np_))
    return out


def to_csg(csg, fn):
    out = CSG()
    for kind, pr in csg.ops:
        if isinstance(pr, Sphere):
            np_ = Sphere(fn(pr.c), pr.r)
        elif isinstance(pr, Cyl):
            b = fn(pr.b)
            a = fn(pr.b + pr.a) - b
            np_ = Cyl(b, a, pr.r, pr.h)
        else:
            c = fn(pr.c)
            R = np.stack([fn(pr.c + pr.R[:, i]) - c for i in range(3)], axis=1)
            np_ = Box(c, pr.hs * 2, R)
        out.ops.append((kind, np_))
    return out


def full_check(
    opp,
    curl,
    xoff=-6.0,
    ball_r=2.2,
    r_rot=6.5,
    r_ear=4.2,
    bridge_end=-0.8,
    r_bridge=2.4,
    r_arm=2.6,
    ball_theta=-110.0,
    ball_R=12.0,
    ball_ax=6.25,
    arm_from=180.0,
    verbose=False,
):
    k = loop(opp, curl)
    yprims, ball = yoke_parts(
        ball_r=ball_r,
        r_rot=r_rot,
        r_ear=r_ear,
        bridge_end=bridge_end,
        r_bridge=r_bridge,
        r_arm=r_arm,
        ball_theta=ball_theta,
        ball_R=ball_R,
        ball_ax=ball_ax,
        arm_from=(arm_from, 0.0),
    )
    ycsg = CSG()
    for p in yprims:
        ycsg.add(p)
    parts = {}
    parts["yoke"] = to_csg(ycsg, lambda x: tf_yoke_open(x, opp, curl))
    parts["prox"] = to_csg(proximal_parts(), lambda x: tf_world(x, k, opp, curl))
    parts["dist"] = to_csg(distal_parts(), lambda x: tf_distal(x, opp, curl))
    parts["link1"] = to_csg(link1_csg(xoff), lambda x: tf_link1(x, opp, curl, xoff))
    res = {"ball": ball}
    res["palm"] = {n: round(palm_min_dist([v]), 2) for n, v in parts.items()}
    names = list(parts.keys())
    pair = {}
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            pair[names[i] + "/" + names[j]] = round(
                min_dist(parts[names[i]], parts[names[j]], 700, 700), 2
            )
    res["pair"] = pair
    return res


if __name__ == "__main__":
    for opp, curl in [(15, 5), (55, 45), (45, 60)]:
        r = full_check(opp, curl)
        print("POSE", opp, curl, "ball", np.round(r["ball"], 1))
        print("  palm", r["palm"])
        print("  pair", r["pair"])
