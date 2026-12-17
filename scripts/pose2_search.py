import sys, math, json

sys.path.insert(0, "/Users/ajeet/Projects/CAD/humanoid-hand/scripts")
import numpy as np
from thumb_geom import *
from thumb_study import *
import finger_kin as fk
from scipy.spatial import cKDTree


# --- thumb pad world center & normal ---
def thumb_state(opp, curl):
    k = loop(opp, curl)
    Rcmc = axis_angle(A_AX, opp - 15)
    Rtot = Rcmc @ Q @ Rx(-k["delta"])
    padc = tf_distal([0, 4.3, 21.6], opp, curl)
    padn = Rtot @ Rx(63) @ np.array([0, 1.0, 0])
    return padc, padn, k


# palm clear check for thumb parts
curls = [5, 15, 25, 35, 45, 55, 65]


def thumb_clear(opp, curl):
    k = loop(opp, curl)
    g1 = to_csg(proximal_parts(), lambda x: tf_world(x, k, opp, curl))
    g2 = to_csg(distal_parts(), lambda x: tf_distal(x, opp, curl))
    return palm_min_dist([g1]), palm_min_dist([g2]), g1, g2


def act1_barrel(index_curl, rear=(-27, -5, 24), mz=92.0):
    fy = 8 * math.cos(math.radians(index_curl)) + 12 * math.sin(
        math.radians(index_curl)
    )
    fz = (
        mz
        - 8 * math.sin(math.radians(index_curl))
        + 12 * math.cos(math.radians(index_curl))
    )
    x = -29.25
    d = np.array([x - rear[0], fy - rear[1], fz - rear[2]])
    L = np.linalg.norm(d)
    u = d / L
    return Cyl(np.array(rear, float) + 4.5 * u, u, 5.5, 48.0)


def finger_body(name, curl):
    # quick sample cloud of index proximal/middle/distal for collision checks
    import pose2_search as _self

    return None


if __name__ == "__main__":
    best = []
    for ic in [50, 55, 60, 65, 70, 74.5]:
        fp = fk.finger_pose("index", ic)
        ic_pad = fp["pad_c"]
        ic_n = fp["pad_n"]  # (0, y, z) in finger frame; normal (0, ny, nz)
        ic_n3 = np.array([0.0, ic_n[1], ic_n[2]])
        ic_pad3 = np.array([-29.25, ic_pad[1], ic_pad[2]])
        bar = act1_barrel(ic)
        for opp in range(20, 75, 5):
            for curl in range(15, 65, 5):
                pc, pn, k = thumb_state(opp, curl)
                ndot = float(np.dot(pn, -ic_n3))
                if ndot < math.cos(math.radians(10)):
                    continue
                d = ic_pad3 - pc
                dist = np.linalg.norm(d)
                perp = float(np.linalg.norm(d - np.dot(d, pn) * pn))
                gap = dist - 4.5
                if gap < 2.5 or gap > 5.5:
                    continue
                if perp > 2.5:
                    continue
                c1, c2, g1, g2 = thumb_clear(opp, curl)
                if min(c1, c2) < 0.3:
                    continue
                d_act = min(
                    float(bar.sdf(g1.sample(400)).min()),
                    float(bar.sdf(g2.sample(300)).min()),
                )
                best.append(
                    (
                        round(gap, 2),
                        round(perp, 2),
                        round(ndot, 3),
                        ic,
                        opp,
                        curl,
                        round(c1, 1),
                        round(c2, 1),
                        round(d_act, 2),
                        np.round(pc, 1).tolist(),
                    )
                )
    best.sort(key=lambda r: abs(r[0] - 4.0) + r[1] + (1 - r[2]) * 10)
    for b in best[:25]:
        print(b)
    print("total", len(best))
