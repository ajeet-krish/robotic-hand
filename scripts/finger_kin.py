import numpy as np, math


def Rx(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


FINGERS = {
    "index": dict(
        x=-29.25, mz=92.0, scale=0.94, em=(-3.698928, -8.606065), L1=38.255129
    ),
    "middle": dict(
        x=-9.75, mz=96.0, scale=1.00, em=(-4.010047, -8.477065), L1=41.007963
    ),
    "ring": dict(x=9.75, mz=93.0, scale=0.95, em=(-3.753593, -8.584332), L1=38.714646),
    "pinky": dict(
        x=29.25, mz=86.0, scale=0.78, em=(-2.677398, -8.909770), L1=30.920061
    ),
}
LP0, LM0, LD0 = 44.0, 28.0, 24.0
L2B_Y, L2B_Z = 3.920845, -1.91331836
ED_Y, ED_Z = -3.00633844, -4.81187022
L2LEN = 26.03728776
PSI = 0.0


def finger_pose(name, curl):
    f = FINGERS[name]
    s = f["scale"]
    Lp, Lm, Ld = LP0 * s, LM0 * s, LD0 * s
    emy, emz = f["em"]
    L1 = f["L1"]
    Py = Lp * math.sin(math.radians(curl))
    Pz = Lp * math.cos(math.radians(curl))
    dy = 7.0 - Py
    dz = -4.0 - Pz
    D = math.hypot(dy, dz)
    r1 = math.hypot(emy, emz)
    chi = math.degrees(math.acos((D * D + r1 * r1 - L1 * L1) / (2 * D * r1)))
    phie = math.degrees(math.atan2(emy, emz))
    thetad = math.degrees(math.atan2(dy, dz))
    gamma = thetad + chi - phie
    beta = gamma - curl
    By, Bz = L2B_Y * s, L2B_Z * s
    edy, edz = ED_Y * s, ED_Z * s
    l2 = L2LEN * s
    D2y = By - Lm * math.sin(math.radians(beta))
    D2z = Bz - Lm * math.cos(math.radians(beta))
    D2 = math.hypot(D2y, D2z)
    r2 = math.hypot(edy, edz)
    chi2 = math.degrees(math.acos((D2 * D2 + r2 * r2 - l2 * l2) / (2 * D2 * r2)))
    phie2 = math.degrees(math.atan2(edy, edz))
    thetad2 = math.degrees(math.atan2(D2y, D2z))
    delta_p = thetad2 + chi2 - phie2
    eta = delta_p - beta
    delta = curl + delta_p
    PIP = np.array([0.0, Py, f["mz"] + Pz])
    DIP = PIP + np.array(
        [0.0, Lm * math.sin(math.radians(gamma)), Lm * math.cos(math.radians(gamma))]
    )

    # distal local point p -> world (y,z): DIP + R_x(-delta) @ p
    def dist_world(p):
        return DIP + Rx(-delta) @ np.asarray(p, float)

    pad_c = dist_world([0, 4.75, Ld - 10.0])
    pad_n = Rx(-delta) @ np.array([0, 1.0, 0.0])
    tip = dist_world([0, 0, Ld])
    return dict(
        curl=curl,
        gamma=gamma,
        delta=delta,
        eta=eta,
        beta=beta,
        PIP=PIP,
        DIP=DIP,
        pad_c=pad_c,
        pad_n=pad_n,
        tip=tip,
        x=f["x"],
    )


if __name__ == "__main__":
    for name in FINGERS:
        for c in [5, 20, 30, 40, 60, 74.5]:
            p = finger_pose(name, c)
            print(
                name,
                c,
                "gamma %.1f delta %.1f" % (p["gamma"], p["delta"]),
                "pad",
                np.round(p["pad_c"], 1),
                "n",
                np.round(p["pad_n"], 2),
                "tip",
                np.round(p["tip"], 1),
            )
