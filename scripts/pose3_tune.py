import sys; sys.path.insert(0,'scripts')
import numpy as np
from thumb_study import *
import finger_kin as fk
from thumb_geom import *

def finger_csg(name, curl):
    f = fk.FINGERS[name]; s = f['scale']; x = f['x']
    p = fk.finger_pose(name, curl)
    Lp, Lm, Ld = fk.LP0*s, fk.LM0*s, fk.LD0*s
    g = CSG()
    def tfp(pr, R, t):
        if isinstance(pr, Box):
            c = pr.c; Rm = R @ pr.R
            return Box(c @ R.T + t, pr.hs*2, Rm) if False else _tfbox(pr, R, t)
        if isinstance(pr, Cyl):
            return Cyl(pr.b @ R.T + t, R @ pr.a, pr.r, pr.h)
        if isinstance(pr, Sphere):
            return Sphere(pr.c @ R.T + t, pr.r)
    def _tfbox(pr, R, t):
        c = R @ pr.c + t; Rm = R @ pr.R
        return Box(c, pr.hs*2, Rm)
    # proximal
    Rp = Rx(-curl); tp = np.array([x, 0.0, f['mz']])
    prox = [Box([0,0,2.5],[6,8,13]), Box([0,0,(Lp+5)/2],[9.5,13,Lp-11]), Box([0,0,Lp-4.5],[10,13,9])]
    for b in prox: g.add(_tfbox(b, Rp, tp))
    # middle
    Rm = Rx(-p['gamma']); tm = np.array([x, p['PIP'][1], p['PIP'][2]])
    mid = [Box([0,0,2],[6,9,12]), Box([0,0,(Lm+7)/2],[11.4,11.5,Lm-7])]
    for b in mid: g.add(_tfbox(b, Rm, tm))
    # distal
    Rd = Rx(-p['delta']); td = np.array([x, p['DIP'][1], p['DIP'][2]])
    dist = [Box([0,0,2],[6,8.5,12]), Box([0,0,(Ld+1.5)/2],[12.5,11,Ld-1.5]), Box([0,4.75,Ld-10],[10.8,4.5,13.8])]
    for b in dist: g.add(_tfbox(b, Rd, td))
    return g

def thumb_csgs(opp, curl, xoff=-6.0):
    k = loop(opp, curl)
    yprims, ball = yoke_parts(ball_r=2.2, r_rot=6.5, r_ear=4.2, bridge_end=-0.8, r_bridge=2.4, r_arm=2.0)
    ycsg = CSG()
    for p in yprims: ycsg.add(p)
    return {
      'yoke': to_csg(ycsg, lambda x: tf_yoke_open(x, opp, curl)),
      'prox': to_csg(proximal_parts(), lambda x: tf_world(x, k, opp, curl)),
      'dist': to_csg(distal_parts(), lambda x: tf_distal(x, opp, curl)),
      'link1': to_csg(link1_csg(xoff), lambda x: tf_link1(x, opp, curl, xoff)),
    }

if __name__ == '__main__':
    fing = {'index': finger_csg('index', 60), 'middle': finger_csg('middle', 60)}
    for curl in [30, 36, 42, 48]:
        for opp in [45, 55, 65, 75, 85]:
            th = thumb_csgs(opp, curl)
            dmin = min(min_dist(th[n], fing[f], 500, 500) for n in ('prox','dist') for f in ('index','middle'))
            pad = tf_distal([0,4.3,21.6], opp, curl)
            k = loop(opp, curl)
            pc = palm_min_dist([th['prox']]), palm_min_dist([th['dist']])
            print(f'curl {curl} opp {opp}: pad {pad.round(1)} finger clear {dmin:.1f} palm {pc[0]:.1f},{pc[1]:.1f}')
