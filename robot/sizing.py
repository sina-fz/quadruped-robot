"""Sweep the lift-off pose and robot scale; report the worst static joint load as a share of the motor's stall-continuous rating."""
import sys, math, itertools
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from params import Params, JOINT_ACTUATOR

JN = ("hip_roll", "hip_pitch", "knee", "sh_pitch", "sh_roll", "elbow", "wrist")


def evaluate(a):
    scale, pitch, hip, gap = a
    from planner import Planner
    p = Params().scaled(scale)
    try:
        P = Planner(p, hip_h=0.56 * scale, lift_pitch=pitch, lift_hip=hip * scale, gap=gap, lead=0.040 * scale)
        worst, col = {j: 0.0 for j in JN}, set()
        for f, two in ((P.gather, False), (P.rise, True)):
            for s in np.linspace(0, 1, 9):
                pi, q = f(s)
                t, _ = P.static_torque(pi, q, two)
                for j in JN:
                    worst[j] = max(worst[j], abs(t[j]))
                col |= P.bad_contacts()
        zs = P.d.body("shoulder_L").xpos[2]
        return a, worst, max(worst[j] / JOINT_ACTUATOR[j].cont_stall for j in JN), sorted(col), zs, P.rx_lift
    except ValueError:
        return a, None, 9, None, 0, 0


if __name__ == "__main__":
    scales = [float(x) for x in sys.argv[1:]] or [1.0]
    grid = list(itertools.product(scales, (15, 20, 25, 30, 35, 40), (0.26, 0.30, 0.34, 0.38), (0.23, 0.26)))
    with ProcessPoolExecutor(5) as ex:
        res = list(ex.map(evaluate, grid, chunksize=4))
    ok = [r for r in res if r[1]]
    print(f"{len(ok)}/{len(res)} poses geometrically reachable, {sum(not r[3] for r in ok)} of those collision-free")
    for sc in scales:
        print(f"-- scale {sc}")
        for a, w, r, col, zs, rx in sorted((r for r in ok if r[0][0] == sc), key=lambda r: (len(r[3]) > 0, r[2]))[:6]:
            print(f"pitch {a[1]} hip {a[2] * sc:.2f} gap {a[3]:.2f} rx {rx:+.2f} | shoulder {zs:.2f} m | load/stall-rating {r:.2f} | " +
                  " ".join(f"{j}:{w[j]:.0f}" for j in JN), col or "clear")
