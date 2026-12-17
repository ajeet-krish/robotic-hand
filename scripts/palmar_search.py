import sys, math, json, time

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import numpy as np
from scipy.spatial import cKDTree
import thumb_geom as tg
from thumb_geom import *
import thumb_study as ts
import finger_kin as fk

t0 = time.time()
C = ts.C
A_AX = ts.A_AX
Q_V1 = np.array(
    [
        [0.644826834915, 0.750831466823, 0.143005109704],
        [-0.681885259220, 0.649639688700, -0.336155868794],
        [-0.345298198999, 0.119249248612, 0.930886013685],
    ]
)
D_V1 = np.array([-13.95, 13.53, 10.36])


def euler_from_Q(Q):
    b = math.degrees(math.asin(-Q[2, 0]))
    a = math.degrees(math.atan2(Q[2, 1], Q[2, 2]))
    g = math.degrees(math.atan2(Q[1, 0], Q[0, 0]))
    return a, b, g


from pose3_tune import finger_csg

meta = {
    "index": (-27, -5, 24, -29.25, 92),
    "middle": (-12, 5, 26, -9.75, 96),
    "ring": (12, -5, 26, 9.75, 93),
    "pinky": (27, 5, 24, 29.25, 86),
}


def obstacles(curls):
    obs = []
    for f, (rx, ry, rz, x, mz) in meta.items():
        c = curls[f]
        fy = 8 * math.cos(math.radians(c)) + 12 * math.sin(math.radians(c))
        fz = mz - 8 * math.sin(math.radians(c)) + 12 * math.cos(math.radians(c))
        dd = np.array([x - rx, fy - ry, fz - rz])
        L = np.linalg.norm(dd)
        u = dd / L
        obs.append(Cyl(np.array([rx, ry, rz]) + 4.5 * u, u, 5.5, 48.0))
        obs.append(Cyl(np.array([rx - 2.5, ry, rz]), [1, 0, 0], 4.0, 5.0))
        obs.append(Cyl(np.array([rx, ry, rz]) + 4.5 * u, u, 2.5, 4.5))
        obs.append(Cyl(np.array([rx - 4.75, ry, rz]), [1, 0, 0], 4.5, 2.0))
        obs.append(Cyl(np.array([rx + 2.75, ry, rz]), [1, 0, 0], 4.5, 2.0))
    return obs


pinch_curls = {"index": 74.5, "middle": 20.0, "ring": 30.0, "pinky": 40.0}
grasp_curls = {"index": 60.0, "middle": 60.0, "ring": 60.0, "pinky": 60.0}
open_curls = {"index": 5.0, "middle": 5.0, "ring": 5.0, "pinky": 5.0}
obs_p = obstacles(pinch_curls)
obs_g = obstacles(grasp_curls)
ftree = {}
for pose_name, curls in [
    ("pinch", pinch_curls),
    ("grasp", grasp_curls),
    ("open", open_curls),
]:
    for f in curls:
        ftree[(pose_name, f)] = cKDTree(finger_csg(f, curls[f]).sample(700))
print("prep", round(time.time() - t0, 1))
fp = fk.finger_pose("index", 74.5)
ic_pad3 = np.array([-29.25, fp["pad_c"][1], fp["pad_c"][2]])
ic_n3 = np.array([0.0, fp["pad_n"][1], fp["pad_n"][2]])


def thumb_pad(opp, curl, tilt, py, pz):
    k = ts.loop(opp, curl)
    Rcmc = axis_angle(ts.A_AX, opp - 15)
    Rtot = Rcmc @ ts.Q @ Rx(-k["delta"])
    pc = ts.tf_distal([0, py, pz], opp, curl)
    pn = Rtot @ Rx(tilt) @ np.array([0, 1.0, 0])
    return pc, pn, k


def thumb_clouds(opp, curl):
    k = ts.loop(opp, curl)
    g1 = ts.to_csg(ts.proximal_parts(), lambda x: ts.tf_world(x, k, opp, curl))
    g2 = ts.to_csg(ts.distal_parts(), lambda x: ts.tf_distal(x, opp, curl))
    return g1.sample(300), g2.sample(300)


def evaluate(D, euler, tilt, py, pz, verbose=False):
    al, be, ga = euler
    Q = Rz(ga) @ Ry(be) @ Rx(al)
    if np.linalg.det(Q) < 0.5:
        return None
    ts.Q = Q
    ts.D_BASE = np.array(D, float)
    ts.M0 = ts.C + ts.D_BASE
    best = None
    for opp in range(10, 80, 5):
        for curl in range(10, 61, 5):
            pc, pn, k = thumb_pad(opp, curl, tilt, py, pz)
            ndot = float(np.dot(pn, -ic_n3))
            d = ic_pad3 - pc
            gap = float(np.linalg.norm(d)) - 4.5
            perp = float(np.linalg.norm(d - np.dot(d, pn) * pn))
            cost = (1 - ndot) * 30 + abs(gap - 4.0) + perp * 0.5
            if best is None or cost < best[0]:
                best = (cost, opp, curl, ndot, gap, perp, pc, pn)
    if best is None:
        return None
    cost, opp2, curl2, ndot2, gap2, perp2, pc2, pn2 = best
    if verbose:
        print(
            "  pinch best",
            round(cost, 2),
            opp2,
            curl2,
            round(ndot2, 3),
            round(gap2, 2),
            round(perp2, 2),
        )
    if ndot2 < math.cos(math.radians(8)) or gap2 < 1.5 or gap2 > 7 or perp2 > 3.0:
        return None
    # refine pinch on finer grid near best
    for opp in np.arange(opp2 - 4, opp2 + 4.5, 1.0):
        for curl in np.arange(curl2 - 4, curl2 + 4.5, 1.0):
            pc, pn, k = thumb_pad(opp, curl, tilt, py, pz)
            ndot = float(np.dot(pn, -ic_n3))
            d = ic_pad3 - pc
            gap = float(np.linalg.norm(d)) - 4.5
            perp = float(np.linalg.norm(d - np.dot(d, pn) * pn))
            c2 = (1 - ndot) * 30 + abs(gap - 4.0) + perp * 0.5
            if c2 < cost:
                cost, opp2, curl2, ndot2, gap2, perp2, pc2, pn2 = (
                    c2,
                    opp,
                    curl,
                    ndot,
                    gap,
                    perp,
                    pc,
                    pn,
                )
    if ndot2 < math.cos(math.radians(8)) or gap2 < 1.5 or gap2 > 7 or perp2 > 3.0:
        return None
    P1, P2 = thumb_clouds(opp2, curl2)
    d_obs = min(
        min(pr.sdf(P1).min() for pr in obs_p), min(pr.sdf(P2).min() for pr in obs_p)
    )
    if verbose:
        print("  pinch obs", round(float(d_obs), 2))
    if float(d_obs) < 0.3:
        return None
    d_f = min(
        min(
            float(ftree[("pinch", f)].query(P1)[0].min()),
            float(ftree[("pinch", f)].query(P2)[0].min()),
        )
        for f in pinch_curls
    )
    if verbose:
        print("  pinch finger", round(float(d_f), 2))
    if d_f < 0.1:
        return None
    # grasp
    gbest = None
    for opp in range(20, 85, 5):
        for curl in range(5, 61, 5):
            pc, pn, k = thumb_pad(opp, curl, tilt, py, pz)
            if pc[1] < 45:
                continue
            g1 = ts.to_csg(ts.proximal_parts(), lambda x: ts.tf_world(x, k, opp, curl))
            g2 = ts.to_csg(ts.distal_parts(), lambda x: ts.tf_distal(x, opp, curl))
            P1g, P2g = g1.sample(150), g2.sample(150)
            do = min(
                min(pr.sdf(P1g).min() for pr in obs_g),
                min(pr.sdf(P2g).min() for pr in obs_g),
            )
            if float(do) < 0.3:
                continue
            dc = min(
                min(
                    float(ftree[("grasp", f)].query(P1g)[0].min()),
                    float(ftree[("grasp", f)].query(P2g)[0].min()),
                )
                for f in ("index", "middle")
            )
            if dc < 4.0 or dc > 9.0:
                continue
            if pc[1] < 50:
                continue
            score = abs(dc - 5.0) + abs(pc[1] - 60) * 0.05
            if gbest is None or score < gbest[0]:
                gbest = (score, opp, curl, dc, pc, pn)
    if verbose:
        print("  grasp", gbest[1:4] if gbest else None)
    if gbest is None:
        return None
    pco, pno, ko = thumb_pad(15, 5, tilt, py, pz)
    if pco[0] > -35 or pco[2] < 82:
        return None
    P1o, P2o = thumb_clouds(15, 5)
    d_fo = min(
        min(
            float(ftree[("open", f)].query(P1o)[0].min()),
            float(ftree[("open", f)].query(P2o)[0].min()),
        )
        for f in open_curls
    )
    if d_fo < 1.0:
        return None
    d_oo = min(
        min(pr.sdf(P1o).min() for pr in obstacles(open_curls)),
        min(pr.sdf(P2o).min() for pr in obstacles(open_curls)),
    )
    return dict(
        cost=round(cost, 2),
        opp2=round(float(opp2), 1),
        curl2=round(float(curl2), 1),
        ndot=round(ndot2, 3),
        gap=round(gap2, 2),
        perp=round(perp2, 2),
        dob=round(float(d_obs), 2),
        df=round(float(d_f), 1),
        opp3=gbest[1],
        curl3=gbest[2],
        dc=round(float(gbest[3]), 1),
        pad3=np.round(gbest[4], 1).tolist(),
        openpad=np.round(pco, 1).tolist(),
        dfo=round(float(d_fo), 1),
        doo=round(float(d_oo), 1),
        tilt=round(float(tilt), 1),
        py=round(float(py), 2),
        pz=round(float(pz), 2),
    )


if __name__ == "__main__":
    rng = np.random.default_rng(11)
    a0, b0, g0 = euler_from_Q(Q_V1)
    print("V1 euler", a0, b0, g0)
    sols = []

    def try_one(D, eu, tilt, py, pz):
        r = None
        try:
            r = evaluate(D, eu, tilt, py, pz)
        except Exception as ex:
            return None
        if r is not None:
            r["D"] = np.round(D, 2).tolist()
            r["euler"] = np.round(eu, 1).tolist()
            sols.append(r)
            print("SOL", len(sols), r, flush=True)
        return r

    # also try a few structured seeds: V1 tilt 0 etc.
    try_one(D_V1, [a0, b0, g0], 0.0, 5.25, 15.0)
    for it in range(160):
        D = np.array(D_V1) + rng.normal(0, [2.2, 2.2, 1.6])
        eu = [a0 + rng.normal(0, 10), b0 + rng.normal(0, 6), g0 + rng.normal(0, 10)]
        tilt = rng.choice(
            [0.0, rng.normal(0, 20), rng.normal(60, 15), rng.normal(-60, 15)]
        )
        py = rng.uniform(3.5, 6.5)
        pz = rng.uniform(12.0, 22.5)
        try_one(D, eu, tilt, py, pz)
    print("n sols", len(sols), "t", round(time.time() - t0, 1))
    json.dump(
        sols,
        open(
            "/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/solidcraft-mcp-81048-1d0561e0/palmar_sols.json",
            "w",
        ),
    )
