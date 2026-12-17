import numpy as np, math
from scipy.interpolate import CubicSpline


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def Rx(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def axis_angle(axis, deg):
    a = unit(axis)
    t = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * (K @ K)


def rot_about(p, axis, deg, origin):
    R = axis_angle(axis, deg)
    return origin + R @ (np.asarray(p, float) - origin)


def rot_vec(v, axis, deg):
    return axis_angle(axis, deg) @ np.asarray(v, float)


# ---------------- SDF primitives ----------------
class Prim:
    def sdf(self, P):
        raise NotImplementedError

    def sample(self, n=600):
        raise NotImplementedError

    def bbox(self):
        pts = self.sample(400)
        return pts.min(0), pts.max(0)


class Sphere(Prim):
    def __init__(self, c, r):
        self.c = np.asarray(c, float)
        self.r = float(r)

    def sdf(self, P):
        return np.linalg.norm(P - self.c, axis=1) - self.r

    def sample(self, n=600):
        i = np.arange(n) + 0.5
        phi = np.arccos(1 - 2 * i / n)
        theta = math.pi * (1 + 5**0.5) * i
        return self.c + self.r * np.stack(
            [np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], 1
        )


class Cyl(Prim):
    def __init__(self, base, axis, r, h):
        self.b = np.asarray(base, float)
        self.a = unit(axis)
        self.r = float(r)
        self.h = float(h)
        self.e1 = unit(
            np.cross(self.a, [1, 0, 0])
            if abs(self.a[0]) < 0.8
            else np.cross(self.a, [0, 1, 0])
        )
        self.e2 = np.cross(self.a, self.e1)

    def sdf(self, P):
        d = P - self.b
        u = d @ self.a
        rad = np.linalg.norm(d - np.outer(u, self.a), axis=1)
        dr = rad - self.r
        dz = np.maximum(-u, u - self.h)
        outside = np.sqrt(np.maximum(dr, 0) ** 2 + np.maximum(dz, 0) ** 2)
        inside = np.minimum(np.maximum(dr, dz), 0)
        return outside + inside

    def sample(self, n=600):
        pts = []
        ns = 24
        na = max(5, min(60, int(math.ceil(self.h / 2.0)) + 1))
        th = np.linspace(0, 2 * math.pi, ns, endpoint=False)
        for u in np.linspace(0, self.h, na):
            pts.append(self.b + u * self.a + self.r * (np.cos(th)[:, None] * self.e1 + np.sin(th)[:, None] * self.e2))
        for u in (0.0, self.h):
            for r1 in (0.5 * self.r, 0.85 * self.r):
                pts.append(self.b + u * self.a + r1 * (np.cos(th)[:, None] * self.e1 + np.sin(th)[:, None] * self.e2))
        return np.vstack(pts)

class Box(Prim):
    def __init__(self, center, size, R=None):
        self.c = np.asarray(center, float)
        self.hs = np.asarray(size, float) / 2.0
        self.R = np.eye(3) if R is None else R  # columns = local axes

    def sdf(self, P):
        L = (P - self.c) @ self.R
        q = np.abs(L) - self.hs
        outside = np.linalg.norm(np.maximum(q, 0), axis=1)
        inside = np.minimum(np.max(q, axis=1), 0)
        return outside + inside

    def sample(self, n=600):
        pts = []
        k = max(10, int(round((n / 6) ** 0.5)))
        for ax in range(3):
            o1, o2 = [i for i in range(3) if i != ax]
            g1 = np.linspace(-1, 1, k)
            g2 = np.linspace(-1, 1, k)
            G1, G2 = np.meshgrid(g1, g2)
            for s in (-1, 1):
                L = np.zeros((k * k, 3))
                L[:, ax] = s
                L[:, o1] = G1.ravel()
                L[:, o2] = G2.ravel()
                pts.append(self.c + (L * self.hs) @ self.R.T)
        return np.vstack(pts)


def min_dist(A, B, na=500, nb=500):
    PA = A.sample(na)
    PB = B.sample(nb)
    d1 = B.sdf(PA)
    d2 = A.sdf(PB)
    return float(min(d1.min(), d2.min()))


# ---------------- palm occupancy ----------------
SPLINE_PTS = [
    (-24, 10),
    (-32, 22),
    (-38, 36),
    (-42, 52),
    (-44, 68),
    (-44, 82),
    (-36, 89),
    (-24, 94),
    (-12, 96),
    (0, 96),
    (12, 96),
    (24, 93.5),
    (36, 88.5),
    (44, 82),
    (44, 68),
    (43.5, 54),
    (39.5, 42),
    (34, 31),
    (24, 10),
]
_t = np.linspace(0, 1, len(SPLINE_PTS))
_csx = CubicSpline(_t, [p[0] for p in SPLINE_PTS])
_csz = CubicSpline(_t, [p[1] for p in SPLINE_PTS])
_tt = np.linspace(0, 1, 400)
PALM_OUTER = list(
    zip(_csx(_tt), _csz(_tt))
)  # (x,z) closed by bottom line from (24,10) to (-24,10)
BAY_PTS = [
    (-26, 32),
    (26, 32),
    (30, 44),
    (30, 64),
    (24, 78),
    (0, 82),
    (-24, 78),
    (-30, 64),
    (-30, 44),
]
WALL_Z = [(39, 45), (65, 73)]


def _poly_contains(poly, pts):
    # vectorized even-odd
    x = pts[:, 0]
    z = pts[:, 1]
    inside = np.zeros(len(pts), bool)
    poly = np.asarray(poly)
    x1 = poly[:, 0]
    z1 = poly[:, 1]
    x2 = np.roll(x1, -1)
    z2 = np.roll(z1, -1)
    for i in range(len(poly)):
        cond = ((z1[i] > z) != (z2[i] > z)) & (
            x < (x2[i] - x1[i]) * (z - z1[i]) / (z2[i] - z1[i] + 1e-12) + x1[i]
        )
        inside ^= cond
    return inside


def palm_sdf_approx(P):
    """Approximate signed distance to palm solid (positive outside)."""
    P = np.asarray(P, float)
    # 2D distance to outer contour polygon
    poly = np.asarray(PALM_OUTER)
    # ensure orientation: append bottom line points (contour open between last (24,10) and first (-24,10))
    px = P[:, 0]
    pz = P[:, 2]
    inside2d = _poly_contains(PALM_OUTER, P[:, [0, 2]])
    # distance to contour segments (2D)
    x1 = poly[:, 0]
    z1 = poly[:, 1]
    x2 = np.roll(x1, -1)
    z2 = np.roll(z1, -1)
    # include closing bottom segment (last->first is line from (24,10) to (-24,10)) handled by roll
    best = np.full(len(P), 1e9)
    for i in range(len(poly)):
        dx = x2[i] - x1[i]
        dz = z2[i] - z1[i]
        L2 = dx * dx + dz * dz + 1e-12
        t = np.clip(((px - x1[i]) * dx + (pz - z1[i]) * dz) / L2, 0, 1)
        qx = x1[i] + t * dx
        qz = z1[i] + t * dz
        best = np.minimum(best, np.hypot(px - qx, pz - qz))
    d2d = np.where(inside2d, -best, best)
    # extrude y in [-14, 14]
    dy = np.maximum(-14 - P[:, 1], P[:, 1] - 14)
    d = np.where(
        (dy > 0) | (d2d > 0),
        np.sqrt(np.maximum(dy, 0) ** 2 + np.maximum(d2d, 0) ** 2),
        np.maximum(dy, d2d),
    )
    # subtract central bay (|y|<=15, bay poly in x,z)
    in_bay = (_poly_contains(BAY_PTS, P[:, [0, 2]])) & (np.abs(P[:, 1]) <= 15)
    d = np.where(in_bay, np.maximum(d, 1.0), d)
    # subtract lower bay box x +-31, y +-15, z 20..38.2
    in_lb = (
        (np.abs(P[:, 0]) <= 31)
        & (np.abs(P[:, 1]) <= 15)
        & (P[:, 2] >= 20)
        & (P[:, 2] <= 38.2)
    )
    d = np.where(in_lb, np.maximum(d, 1.0), d)
    # subtract left/right window slots: x in [-55,-18] or [18,58], slot profile in y,z
    in_x = ((P[:, 0] >= -55) & (P[:, 0] <= -18)) | ((P[:, 0] >= 18) & (P[:, 0] <= 58))
    yy = P[:, 1]
    zz = P[:, 2]
    in_win = np.zeros(len(P), bool)
    for z0, z1_ in WALL_Z:
        # stadium: |y|<=7 and z in [z0, z1_]; round caps radius 7 centered (0,z0),(0,z1_)
        rect = (np.abs(yy) <= 7) & (zz >= z0) & (zz <= z1_)
        cap0 = (yy**2 + (zz - z0) ** 2) <= 49
        cap1 = (yy**2 + (zz - z1_) ** 2) <= 49
        in_win |= rect | cap0 | cap1
    # note: actual slot: vertical straight edges at y=+-7 between z0 and z1 with cap centers at z0,z1 -> union rect + disks
    d = np.where(in_x & in_win, np.maximum(d, 1.0), d)
    # subtract CMC counterbore for yoke rotor: cyl along a at C+4.1a..9.8a r 7.2
    beta = 44.8
    a = np.array([0., math.sin(math.radians(beta)), math.cos(math.radians(beta))])
    Cc = np.array([-44., 6., 36.])
    cb = Cyl(Cc + 2.6 * a, a, 7.2, 7.8)
    d = np.where(cb.sdf(P) < 0, np.maximum(d, 1.0), d)
    # subtract thenar relief for thumb sweep: x -52..-26, y 5.5..16, z 43..77
    rel = Box(np.array([-38.75, 10.5, 61.4]), np.array([28.5, 11.0, 49.2]))
    d = np.where(rel.sdf(P) < 0, np.maximum(d, 1.0), d)
    return d


def palm_prims():
    beta = 44.8
    a = np.array([0.0, math.sin(math.radians(beta)), math.cos(math.radians(beta))])
    C = np.array([-44.0, 6.0, 36.0])
    return [Cyl(C - 4 * a, a, 5.5, 8.0), Box(np.array([-37.0, 4.0, 34.5]), np.array([6.0, 10.0, 8.0]))]  # Cyl: CMC boss; Box: PalmBossWeb


def palm_min_dist(prims):
    pts = np.vstack([p.sample(500) for p in prims])
    d = palm_sdf_approx(pts)
    boss = palm_prims()
    for b in boss:
        d = np.minimum(d, b.sdf(pts))
    return float(d.min())


def bodies_min_dist(A_list, B_list, n=350):
    best = 1e9
    for A in A_list:
        PA = A.sample(n)
        for B in B_list:
            best = min(best, float(B.sdf(PA).min()))
    for B in B_list:
        PB = B.sample(n)
        for A in A_list:
            best = min(best, float(A.sdf(PB).min()))
    return best
