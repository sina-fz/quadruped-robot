"""Clearance between simplified part envelopes through the full stand-up, including pairs the physics model ignores.

Moving assemblies need 3 mm; parts on the same body may touch but not overlap. Pairs in MATED are skipped here."""
import math, sys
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


# ---- the covers in skin.py ---------------------------------------------------------------------------------------
# Pairs that are bolted together or turn on the same shaft.
COVER_MATED = [("hub_motor", "tyre"), ("hub_motor", "hub"), ("hub_motor", "rear_wheel"), ("hub_motor", "front_wheel"), ("wrist_motor", "tyre"),
               ("knee_motor", "knee_plate"), ("knee_motor", "shank_link"), ("knee_motor", "knee_output_plate"), ("elbow_motor", "fore_link"),
               ("elbow_motor", "elbow_output_plate"), ("hip_roll_motor", "hip_block"), ("hip_motor", "thigh_link"), ("wrist_block", "hand_adapter"),
               ("wrist_block", "hand_mount"), ("wrist_housing", "hand_mount"), ("wrist_motor", "hand_mount"), ("yaw_motor", "upper_link"), ("shoulder_cap", "yaw_motor")]


def _pieces(cover):
    """Cut a curved cover into small convex blocks, because MuJoCo measures distances between convex shapes only."""
    v, ax = cover.v, int(np.argmax(np.ptp(cover.v, axis=0)))
    if cover.name == "fore_cover":
        k, g = 46, 1
        ring = v.reshape(-1, 2 * k, 3)
        rows = np.r_[0, np.arange(6, len(ring) - 6, 4), len(ring) - 1]
        for a, b in zip(rows[:-1], rows[1:]):
            for j in range(0, k - 1, g):
                idx = list(range(j, min(j + g, k - 1) + 1))
                yield ring[a:b + 1][:, idx + [2 * k - 1 - i for i in idx]].reshape(-1, 3)
        return
    if np.ptp(v, axis=0).max() < .09:
        yield v
        return
    lv = np.unique(np.round(v[:, ax], 6))
    cut = np.unique([lv[np.abs(lv - x).argmin()] for x in np.linspace(lv[0], lv[-1], 15)])
    cut = cut[np.concatenate([[True], np.diff(cut) > .002])]
    cut[-1] = lv[-1]
    for a, b in zip(cut[:-1], cut[1:]):
        yield v[(v[:, ax] >= a - 1e-5) & (v[:, ax] <= b + 1e-5)]


def run_covers(n=17, need=0.003, need_joint=0.001, verbose=True):
    """Clearance of every cover to every part on another body. need: parts that pass each other; need_joint: neighbours on a joint."""
    from mjcf import build_xml
    from skin import covers
    P = Planner()
    C, spec = covers(P.p), mujoco.MjSpec.from_string(build_xml(P.p))
    for body, cs in C.items():
        sx = "" if body == "trunk" else "_L"                          # the right side is the mirror image
        for c in cs:
            if c.name in ("palm", "fingers", "fingertips", "knuckles", "eyes"):       # inside the hand box or flush with the head
                continue
            for i, q in enumerate(_pieces(c)):
                name = f"{body}{sx}:{c.name}#{i}"
                spec.add_mesh(name=name, uservert=q.ravel(), inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX)
                spec.body(body + sx).add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, mass=0, contype=0, conaffinity=0)
    m = spec.compile(); d = mujoco.MjData(m)
    nm = [m.geom(g).name for g in range(m.ngeom)]
    bd = [m.body(m.geom_bodyid[g]).name for g in range(m.ngeom)]
    pt = [x.split(":")[-1].split("#")[0] for x in nm]
    dad = {m.body(b).name: m.body(m.body_parentid[b]).name for b in range(m.nbody)}
    mated = lambda a, b: any((x in a and y in b) or (x in b and y in a) for x, y in COVER_MATED)
    G = np.array([g for g in range(m.ngeom) if bd[g] != "world"])
    U = sorted(set(pt)); ok = np.array([[not mated(a, b) for b in U] for a in U])
    pi_ix, cov, right, bid = np.array([U.index(x) for x in pt]), np.array(["#" in x for x in nm]), np.array([x.endswith("_R") for x in bd]), m.geom_bodyid
    a, b = (G[x] for x in np.triu_indices(len(G), 1))
    ij = np.stack([a, b], 1)[(bid[a] != bid[b]) & ~right[a] & (cov[a] | cov[b]) & ok[pi_ix[a], pi_ix[b]]]
    pi, q = P.rise(1.0)
    S = np.linspace(0, 1, n)
    poses = [("gather", s, *P.gather(s)) for s in S] + [("rise", s, *P.rise(s)) for s in S] + [("hand_out", s, pi, {**q, "wrist": math.pi * (1 - s)}) for s in S]
    worst, ft = {}, np.zeros(6)
    for ph, s, pi_, q_ in poses:
        P.set_pose(pi_, q_); d.qpos[:] = P.d.qpos; mujoco.mj_kinematics(m, d)
        left = np.array([g for g in G if "#" in nm[g] and bd[g] != "trunk"])
        assert (d.geom_xpos[left, 1] > 0).all(), "a left cover crossed the middle, so left-right pairs need checking too"
        near = np.linalg.norm(d.geom_xpos[ij[:, 0]] - d.geom_xpos[ij[:, 1]], axis=1) - m.geom_rbound[ij[:, 0]] - m.geom_rbound[ij[:, 1]] < .02
        for a, b in ij[near]:
            r = mujoco.mj_geomDistance(m, d, int(a), int(b), .02, ft)
            k = (bd[a] + ":" + pt[a], bd[b] + ":" + pt[b])
            if r < worst.get(k, (9,))[0]:
                worst[k] = (r, ph, round(float(s), 2))
    joint = lambda k: (lambda a, b: dad[a] == b or dad[b] == a)(*(x.split(":")[0] for x in k))
    bad = sorted((v, k) for k, v in worst.items() if v[0] < (need_joint if joint(k) else need))
    if verbose:
        free = min((v, k) for k, v in worst.items() if not joint(k))
        print(f"covers: {len(ij)} pairs x {len(poses)} poses, {len(bad)} too close. Tightest passing pair: {free[0][0] * 1000:.1f} mm, {free[1][0]} <-> {free[1][1]} at {free[0][1]} {free[0][2]}")
        for v, k in bad:
            print(f"  {v[0] * 1000:7.1f} mm  {k[0]}  <->  {k[1]}  at {v[1]} {v[2]}{'  (joint)' if joint(k) else ''}")
    return bad


if __name__ == "__main__":
    if "covers" in sys.argv:
        run_covers()
    else:
        run()
