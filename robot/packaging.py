"""Clearance between simplified part envelopes through the full stand-up, including pairs the physics model ignores.

Moving assemblies need 3 mm; parts on the same body may touch but not overlap. Pairs in MATED are skipped here."""
import math
import numpy as np
import mujoco
from planner import Planner

# Pairs that are physically bolted or bearing-mounted to each other, so contact is intended.
MATED = [("hip_roll_motor", "hip_bracket"), ("hip_bracket", "hip_pitch_motor"), ("hip_pitch_motor", "thigh_link"),
         ("knee_motor", "shank_link"), ("knee_motor", "knee_output_plate"), ("elbow_motor", "elbow_output_plate"), ("knee_motor", "thigh_link"), ("rear_hub_motor", "rear_wheel"),
         ("shank_link", "rear_wheel"), ("sh_pitch_motor", "shoulder_bracket"), ("shoulder_bracket", "sh_roll_motor"),
         ("sh_roll_motor", "arm_yaw_motor"), ("arm_yaw_motor", "upper_link"), ("elbow_motor", "fore_link"),
         ("elbow_motor", "upper_link"), ("wrist_motor", "hand_adapter"), ("front_hub_motor", "front_wheel"),
         ("wrist_motor", "front_hub_motor"), ("fore_link", "wrist_motor"), ("wrist_motor", "front_wheel"), ("hand_adapter", "hand")]
# Parts that sit inside a hollow part, or share a sleeve. cad/build_cad.py checks these on the real solids.
MATED += [("shell", x) for x in ("spine_frame", "battery_13s", "compute_power_can", "wiring")] + \
         [("spine_frame", x) for x in ("battery_13s", "compute_power_can")] + \
         [("wrist_housing", x) for x in ("wrist_motor", "front_hub_motor", "fore_link", "hand_adapter", "front_wheel")]
MATED = {frozenset(x) for x in MATED}


def run(P=None, n=13, need=0.003, verbose=True):
    P = P or Planner()
    m, d = P.m, P.d
    geoms = [g for g in range(m.ngeom) if m.geom(g).name != "floor"]
    names = {g: m.geom(g).name for g in geoms}
    part = lambda g: names[g].split(":")[1].removesuffix("_L").removesuffix("_R")
    side = lambda g: "R" if ("_R" in names[g]) else ("L" if "_L" in names[g] else "")
    pairs = [(a, b) for i, a in enumerate(geoms) for b in geoms[i + 1:]
             if side(a) != "R"
             and not (frozenset((part(a), part(b))) in MATED and side(a) in ("", side(b)) or part(a) == part(b) == "")]
    worst = {}
    poses = [("gather", s, *P.gather(s)) for s in np.linspace(0, 1, n)] + [("rise", s, *P.rise(s)) for s in np.linspace(0, 1, n)]
    pitch, q = P.rise(1.0)
    poses += [("hand_out", s, pitch, {**q, "wrist": math.pi * (1 - s)}) for s in np.linspace(0, 1, n)]
    ft = np.zeros(6)
    for ph, s, pi, q in poses:
        P.set_pose(pi, q)
        for a, b in pairs:
            dist = mujoco.mj_geomDistance(m, d, a, b, 0.05, ft)
            k = (names[a], names[b])
            if dist < worst.get(k, (9,))[0]:
                worst[k] = (dist, ph, round(float(s), 2))
    body = lambda n: n.split(":")[0]
    bad = sorted((v, k) for k, v in worst.items() if v[0] < (-2e-4 if body(k[0]) == body(k[1]) else need))
    if verbose:
        print(f"{len(pairs)} pairs x {len(poses)} poses, {len(bad)} below {need * 1000:.0f} mm clearance")
        for v, k in bad:
            print(f"  {v[0] * 1000:7.1f} mm  {k[0]}  <->  {k[1]}  at {v[1]} {v[2]}")
    return bad


if __name__ == "__main__":
    run()
