import sys, math, json, time

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import numpy as np
from thumb_geom import *
from thumb_study import *
from thumb_geom import _poly_contains, PALM_OUTER
from scipy.spatial import cKDTree

t0 = time.time()
beta = 44.8
e_x = np.array([1.0, 0, 0])
pvec = np.array([0.0, math.cos(math.radians(beta)), -math.sin(math.radians(beta))])


def u_of(th):
    return math.cos(math.radians(th)) * e_x + math.sin(math.radians(th)) * pvec


# 2D contour margin grid
gx = np.arange(-56, 16, 1.0)
gy = np.arange(-16, 17, 1.0)
gz = np.arange(18, 60, 1.0)
X, Z = np.meshgrid(gx, gz, indexing="ij")
P2 = np.stack([X.ravel(), Z.ravel()], 1)
poly = np.asarray(PALM_OUTER)
x1 = poly[:, 0]
z1 = poly[:, 1]
x2 = np.roll(x1, -1)
z2 = np.roll(z1, -1)
best = np.full(len(P2), 1e9)
for i in range(len(poly)):
    dx = x2[i] - x1[i]
    dz = z2[i] - z1[i]
    L2 = dx * dx + dz * dz + 1e-12
    t = np.clip(((P2[:, 0] - x1[i]) * dx + (P2[:, 1] - z1[i]) * dz) / L2, 0, 1)
    best = np.minimum(
        best, np.hypot(P2[:, 0] - (x1[i] + t * dx), P2[:, 1] - (z1[i] + t * dz))
    )
ins2 = _poly_contains(PALM_OUTER, P2)
sd2 = np.where(ins2, -best, best).reshape(len(gx), len(gz))
print("margin grid", sd2.shape, "t", round(time.time() - t0, 1))


def barrel_contour_ok(P, margin=1.5):
    ix = np.round(P[:, 0] - gx[0]).astype(int)
    iz = np.round(P[:, 2] - gz[0]).astype(int)
    ok = (ix >= 0) & (ix < len(gx)) & (iz >= 0) & (iz < len(gz))
    o = np.zeros(len(P), bool)
    o[ok] = sd2[ix[ok], iz[ok]] <= -margin
    return o


curls = [5, 13, 21, 29, 37, 45, 53, 61]
CP = np.vstack(
    [
        to_csg(proximal_parts(), lambda x, c=c: tf_world(x, loop(15, c), 15, c)).sample(
            500
        )
        for c in curls
    ]
)
CD = np.vstack(
    [
        to_csg(distal_parts(), lambda x, c=c: tf_distal(x, 15, c)).sample(400)
        for c in curls
    ]
)
CL = np.vstack(
    [
        to_csg(link1_csg(), lambda x, c=c: tf_link1(x, 15, c, -6.9)).sample(400)
        for c in curls
    ]
)
tP = cKDTree(CP)
tD = cKDTree(CD)
tL = cKDTree(CL)
i = np.arange(70) + 0.5
phi = np.arccos(1 - 2 * i / 70)
thp = math.pi * (1 + 5**0.5) * i
sph = 2.2 * np.stack(
    [np.cos(thp) * np.sin(phi), np.sin(thp) * np.sin(phi), np.cos(phi)], 1
)
Rmats = [axis_angle(A_AX, opp - 15) for opp in [15, 25, 35, 45, 55, 65, 72]]


def ball_ok(B, th):
    if tP.query(B)[0] < 2.6 or tD.query(B)[0] < 2.6 or tL.query(B)[0] < 2.6:
        return False
    ub = u_of(th)
    tab = Cyl(C + 6.25 * A_AX + 5.6 * ub, ub, 1.6, 12.0 - 5.6)
    Pt = tab.sample(500)
    if (
        tP.query(Pt)[0].min() < 1.9
        or tD.query(Pt)[0].min() < 1.9
        or tL.query(Pt)[0].min() < 1.9
    ):
        return False
    for R in Rmats:
        P = (R @ ((B - C) + sph).T).T + C
        if palm_sdf_approx(P).min() < 0.45:
            return False
        Pt2 = (R @ (Pt - C).T).T + C
        if palm_sdf_approx(Pt2).min() < 0.35:
            return False
    return True


balls = []
for th in range(-180, 181, 10):
    for Rr in [8, 9.5, 11, 12, 12.5, 13, 14]:
        for ax in [4.5, 5.5, 6.5, 7.5, 8.5]:
            B = C + ax * A_AX + Rr * u_of(th)
            if ball_ok(B, th):
                balls.append((th, Rr, ax, B))
print("balls", len(balls), "t", round(time.time() - t0, 1))
meta = [
    (-27, -5, 24, -29.25, 92),
    (-12, 5, 26, -9.75, 96),
    (12, -5, 26, 9.75, 93),
    (27, 5, 24, 29.25, 86),
]
obs = []
for rx, ry, rz, x, mz in meta:
    fy = 8 * math.cos(math.radians(5)) + 12 * math.sin(math.radians(5))
    fz = mz - 8 * math.sin(math.radians(5)) + 12 * math.cos(math.radians(5))
    dd = np.array([x - rx, fy - ry, fz - rz])
    L = np.linalg.norm(dd)
    u = dd / L
    obs.append(Cyl(np.array([rx, ry, rz]) + 4.5 * u, u, 5.5, 48.0))
    obs.append(Cyl(np.array([rx - 2.5, ry, rz]), [1, 0, 0], 4.0, 5.0))
    obs.append(Cyl(np.array([rx, ry, rz]) + 4.5 * u, u, 2.5, 4.5))
    obs.append(Cyl(np.array([rx - 4.75, ry, rz]), [1, 0, 0], 4.5, 2.0))
    obs.append(Cyl(np.array([rx + 2.75, ry, rz]), [1, 0, 0], 4.5, 2.0))
BL = 12.0
BOFF = 3.5
BR = 4.6
RR = 2.0
sols = []
rears = [
    (rx, ry, rz)
    for rx in np.arange(-22, 23, 2.0)
    for ry in np.arange(-11, 12, 1.5)
    for rz in (21.5, 23.0, 24.5, 26.0)
]
for th, Rr, ax, B in balls:
    for rx, ry, rz in rears:
        r0 = np.array([rx, ry, rz], float)
        v = B - r0
        L = np.linalg.norm(v)
        if L < BL + BOFF + 8 or L > 55:
            continue
        u = v / L
        st = r0 + BOFF * u
        en = st + BL * u
        barrel = Cyl(st, u, BR, BL)
        Pb = barrel.sample(300)
        if (np.abs(Pb[:, 1]) > 12.8).any():
            continue
        if not barrel_contour_ok(Pb).all():
            continue
        ok = True
        for pr in obs:
            if pr.sdf(Pb).min() < 0.5:
                ok = False
                break
        if not ok:
            continue
        rod = Cyl(en, u, RR, L - BOFF - BL)
        Pr = rod.sample(600)
        Pr = Pr[np.linalg.norm(Pr - B, axis=1) > 4.3]
        for pr in obs:
            if pr.sdf(Pr).min() < 0.5:
                ok = False
                break
        if not ok:
            continue
        # rod interior fraction: how much of rod is inside palm contour (needs carving) vs outside
        sols.append(
            (
                round(float(L), 1),
                th,
                Rr,
                ax,
                [float(rx), float(ry), float(rz)],
                B.round(1).tolist(),
            )
        )
print("solutions", len(sols), "t", round(time.time() - t0, 1))
sols.sort()
json.dump(
    sols[:400],
    open(
        "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0/act5_scan3.json",
        "w",
    ),
)
for s in sols[:30]:
    print(s)
