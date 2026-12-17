import sys, math, json, time

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import numpy as np
from thumb_geom import *
from thumb_study import *
from thumb_geom import _poly_contains, BAY_PTS, PALM_OUTER

t0 = time.time()
beta = 44.8
e_x = np.array([1.0, 0, 0])
pvec = np.array([0.0, math.cos(math.radians(beta)), -math.sin(math.radians(beta))])


def u_of(th):
    return math.cos(math.radians(th)) * e_x + math.sin(math.radians(th)) * pvec


# palm voxel grid
gx = np.arange(-56, 12, 1.0)
gy = np.arange(-16, 17, 1.0)
gz = np.arange(18, 62, 1.0)
X, Y, Z = np.meshgrid(gx, gy, gz, indexing="ij")
G = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
d = palm_sdf_approx(G)
free = (d >= 0.35).reshape(X.shape)
print("grid", X.shape, "t", round(time.time() - t0, 1))


def is_free(P):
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


inside2d = _poly_contains(PALM_OUTER, G[:, [0, 2]]).reshape(X.shape)


def in_contour(P):
    ix = np.round(P[:, 0] - gx[0]).astype(int)
    iz = np.round(P[:, 2] - gz[0]).astype(int)
    ok = (ix >= 0) & (ix < len(gx)) & (iz >= 0) & (iz < len(gz))
    out = np.zeros(len(P), bool)
    out[ok] = inside2d[ix[ok], 0, iz[ok]]
    return out


# ball candidates
curls = [5, 15, 25, 35, 45, 55, 65]
CP = np.vstack(
    [
        to_csg(proximal_parts(), lambda x, c=c: tf_world(x, loop(15, c), 15, c)).sample(
            250
        )
        for c in curls
    ]
)
CD = np.vstack(
    [
        to_csg(distal_parts(), lambda x, c=c: tf_distal(x, 15, c)).sample(200)
        for c in [5, 25, 45, 65]
    ]
)
CL = np.vstack(
    [
        to_csg(link1_csg(), lambda x, c=c: tf_link1(x, 15, c, -6.9)).sample(200)
        for c in [5, 25, 45, 65]
    ]
)
i = np.arange(50) + 0.5
phi = np.arccos(1 - 2 * i / 50)
thp = math.pi * (1 + 5**0.5) * i
sph = 2.2 * np.stack(
    [np.cos(thp) * np.sin(phi), np.sin(thp) * np.sin(phi), np.cos(phi)], 1
)
Rmats = [axis_angle(A_AX, opp - 15) for opp in [15, 30, 45, 60, 70]]


def ball_ok(B):
    if np.linalg.norm(CP - B, axis=1).min() < 2.7:
        return False
    if np.linalg.norm(CD - B, axis=1).min() < 2.7:
        return False
    if np.linalg.norm(CL - B, axis=1).min() < 2.7:
        return False
    for R in Rmats:
        P = (R @ ((B - C) + sph).T).T + C
        if palm_sdf_approx(P).min() < 0.4:
            return False
    return True


balls = []
for th in range(-180, 181, 10):
    for Rr in [8, 9.5, 11, 12.5, 14]:
        for ax in [4.5, 5.5, 6.5, 7.5, 8.5]:
            B = C + ax * A_AX + Rr * u_of(th)
            if ball_ok(B):
                balls.append((th, Rr, ax, B))
print("balls", len(balls), "t", round(time.time() - t0, 1))
act = []
meta = [
    (-27, -5, 24, -29.25, 92),
    (-12, 5, 26, -9.75, 96),
    (12, -5, 26, 9.75, 93),
    (27, 5, 24, 29.25, 86),
]
for rx, ry, rz, x, mz in meta:
    fy = 8 * math.cos(math.radians(5)) + 12 * math.sin(math.radians(5))
    fz = mz - 8 * math.sin(math.radians(5)) + 12 * math.cos(math.radians(5))
    dd = np.array([x - rx, fy - ry, fz - rz])
    L = np.linalg.norm(dd)
    u = dd / L
    act.append(Cyl(np.array([rx, ry, rz]) + 4.5 * u, u, 5.5, 48))


def cyc_pts(base, axis, r, h, n=90):
    ax = unit(axis)
    e1 = unit(np.cross(ax, [1, 0, 0]) if abs(ax[0]) < 0.8 else np.cross(ax, [0, 1, 0]))
    e2 = np.cross(ax, e1)
    pts = []
    for uu in np.linspace(0, h, 5):
        th = np.linspace(0, 2 * math.pi, 18, endpoint=False)
        pts.append(
            base + uu * ax + r * (np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2)
        )
    for uu in (0.0, h):
        th = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        for rr in (r * 0.5, r):
            pts.append(
                base
                + uu * ax
                + rr * (np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2)
            )
    return np.vstack(pts)


sols = []
BL = 14.0; BOFF = 4.0; BR = 5.0; RR = 2.25
def cyc2(base, axis, r, h, n=18):
    ax = unit(axis); e1 = unit(np.cross(ax, [1, 0, 0]) if abs(ax[0]) < 0.8 else np.cross(ax, [0, 1, 0])); e2 = np.cross(ax, e1)
    pts = []
    for uu in np.linspace(0, h, 5):
        th = np.linspace(0, 2 * math.pi, n, endpoint=False)
        pts.append(base + uu * ax + r * (np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2))
    return np.vstack(pts)
for th, Rr, ax, B in balls:
    for rx in np.arange(-20, 21, 2.0):
        for ry in np.arange(-10, 11, 2.0):
            for rz in [21.5, 23.5, 25.5]:
                r0 = np.array([rx, ry, rz], float)
                v = B - r0
                L = np.linalg.norm(v)
                if L < 24 or L > 50:
                    continue
                u = v / L
                st = r0 + 4.5 * u
                en = st + 18 * u
                Pb = cyc2(st, u, BR, BL)
                if (np.abs(Pb[:, 1]) > 14.2).any():
                    continue
                if not is_free(Pb).all():
                    continue
                if not in_contour(Pb).all():
                    continue
                ok = True
                for pr in act:
                    if pr.sdf(Pb).min() < 0.4:
                        ok = False
                        break
                if not ok:
                    continue
                Pr = cyc2(en, u, RR, L - BOFF - BL)
                Pr = Pr[np.linalg.norm(Pr - B, axis=1) > 4.3]
                if not is_free(Pr).all():
                    continue
                for pr in act:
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
    sols[:200],
    open(
        "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0/act5_scan.json",
        "w",
    ),
)
for s in sols[:25]:
    print(s)
