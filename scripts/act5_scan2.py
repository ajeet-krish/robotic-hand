import sys, math, json, time

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import numpy as np
from thumb_geom import *
from thumb_study import *
from thumb_geom import _poly_contains, PALM_OUTER

t0 = time.time()
beta = 44.8
e_x = np.array([1.0, 0, 0])
pvec = np.array([0.0, math.cos(math.radians(beta)), -math.sin(math.radians(beta))])


def u_of(th):
    return math.cos(math.radians(th)) * e_x + math.sin(math.radians(th)) * pvec


gx = np.arange(-56, 16, 1.0)
gy = np.arange(-16, 17, 1.0)
gz = np.arange(18, 60, 1.0)
X, Y, Z = np.meshgrid(gx, gy, gz, indexing="ij")
G = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
d = palm_sdf_approx(G)
free = (d >= 0.4).reshape(X.shape)
inside2 = _poly_contains(PALM_OUTER, G[:, [0, 2]]).reshape(len(gx), len(gy), len(gz))[
    :, 0, :
]
print("grid", X.shape, "t", round(time.time() - t0, 1))


def free_pts(P):
    ix = np.round(P[:, 0] - gx[0]).astype(int)
    iy = np.round(P[:, 1] - gy[0]).astype(int)
    iz = np.round(P[:, 2] - gz[0]).astype(int)
    ok = (
        (ix >= 0)
        & (ix < len(gx))
        & (iy >= 0)
        & (iy < len(gy))
        & (iz >= 0)
        & (iz < len(gz))
    )
    out = np.zeros(len(P), bool)
    out[ok] = free[ix[ok], iy[ok], iz[ok]]
    return out


def contour_pts(P):
    ix = np.round(P[:, 0] - gx[0]).astype(int)
    iz = np.round(P[:, 2] - gz[0]).astype(int)
    ok = (ix >= 0) & (ix < len(gx)) & (iz >= 0) & (iz < len(gz))
    out = np.zeros(len(P), bool)
    out[ok] = inside2[ix[ok], iz[ok]]
    return out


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
print("clouds", round(time.time() - t0, 1))
i = np.arange(80) + 0.5
phi = np.arccos(1 - 2 * i / 80)
thp = math.pi * (1 + 5**0.5) * i
sph = 2.2 * np.stack(
    [np.cos(thp) * np.sin(phi), np.sin(thp) * np.sin(phi), np.cos(phi)], 1
)
Rmats = [axis_angle(A_AX, opp - 15) for opp in [15, 25, 35, 45, 55, 65, 72]]


def ball_ok(B, th):
    if np.linalg.norm(CP - B, axis=1).min() < 2.2 + 0.4:
        return False
    if np.linalg.norm(CD - B, axis=1).min() < 2.2 + 0.4:
        return False
    if np.linalg.norm(CL - B, axis=1).min() < 2.2 + 0.4:
        return False
    ub = u_of(th)
    tab = Cyl(C + 6.25 * A_AX + 5.6 * ub, ub, 1.6, 12.0 - 5.6)
    Pt = tab.sample(600)
    # tab vs clouds
    if np.linalg.norm(CP - Pt[:, None, :], axis=2).min() < 1.6:
        pass
    for R in Rmats:
        P = (R @ ((B - C) + sph).T).T + C
        if palm_sdf_approx(P).min() < 0.45:
            return False
        Pt2 = (R @ (Pt - C).T).T + C
        if palm_sdf_approx(Pt2).min() < 0.35:
            return False
    # tab vs clouds approximate: sample distance
    from scipy.spatial import cKDTree

    if cKDTree(CP).query(Pt)[0].min() < 1.6 + 0.3:
        return False
    if cKDTree(CD).query(Pt)[0].min() < 1.6 + 0.3:
        return False
    if cKDTree(CL).query(Pt)[0].min() < 1.6 + 0.3:
        return False
    return True


balls = []
for th in range(-180, 181, 10):
    for Rr in [8, 9.5, 11, 12.5, 14]:
        for ax in [4.5, 5.5, 6.5, 7.5, 8.5]:
            B = C + ax * A_AX + Rr * u_of(th)
            if ball_ok(B, th):
                balls.append((th, Rr, ax, B))
print("balls", len(balls), "t", round(time.time() - t0, 1))
# actuator obstacles for actuators 1..4 (barrels, rear eyes, rods)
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
BL = 14.0
BOFF = 4.0
BR = 5.0
RR = 2.25
sols = []
rears = [
    (rx, ry, rz)
    for rx in np.arange(-22, 23, 2.0)
    for ry in np.arange(-11, 12, 1.5)
    for rz in (21.5, 23.0, 24.5, 26.0)
]
print("rears", len(rears))
for th, Rr, ax, B in balls:
    for rx, ry, rz in rears:
        r0 = np.array([rx, ry, rz], float)
        v = B - r0
        L = np.linalg.norm(v)
        if L < BL + BOFF + 10 or L > 52:
            continue
        u = v / L
        st = r0 + BOFF * u
        en = st + BL * u
        barrel = Cyl(st, u, BR, BL)
        Pb = barrel.sample(400)
        if (np.abs(Pb[:, 1]) > 14.0).any():
            continue
        if not free_pts(Pb).all():
            continue
        if not contour_pts(Pb).all():
            continue
        ok = True
        for pr in obs:
            if pr.sdf(Pb).min() < 0.4:
                ok = False
                break
        if not ok:
            continue
        rod = Cyl(en, u, RR, L - BOFF - BL)
        Pr = rod.sample(700)
        Pr = Pr[np.linalg.norm(Pr - B, axis=1) > 4.3]
        if not free_pts(Pr).all():
            continue
        for pr in obs:
            if pr.sdf(Pr).min() < 0.4:
                ok = False
                break
        if not ok:
            continue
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
    sols[:300],
    open(
        "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0/act5_scan2.json",
        "w",
    ),
)
for s in sols[:25]:
    print(s)
