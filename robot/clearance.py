"""Do moving parts keep clear of each other?

run():        every pair of parts on different bodies through the full stand-up. 3 mm, or 1.5 mm between neighbours on one joint.
run_ranges(): every joint through its whole range, one at a time, against the parts around it. This is what makes the joint limits real.
run_fingers(): the opening thumb and the fingers against the rest of the robot.
run_covers(): the same for the covers in skin.py.
Parts bolted together on one body are checked by connected.py instead."""
import math, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco
from params import JOINT_RANGE, MOUNTS, Params, SECOND_BEARING
from planner import Planner
from screws import parts_of
from shapes import inside, reach

# Contact that is meant: a motor and what it turns, a pin and its bearing, and a wheel that spins around its own motor.
MATED = {frozenset(x) for x in
         [(m.motor.removesuffix("_L"), m.turns) for m in MOUNTS.values()] + [(a, b.removesuffix("_L")) for a, b in SECOND_BEARING.values()] +
         [("hip_journal", "hip_front_plate"), ("hip_journal", "hip_boss"), ("hip_journal", "hip_block"), ("hinge_pin", "cheek_boss"), ("hinge_pin", "cheek_end"), ("hinge_pin", "cable_cap")] +     # around the bearings
         [("hinge_disc", "wrist_housing"), ("hip_roll_motor", "hip_lug"), ("hip_pitch_motor", "thigh_link")] +       # turns inside the sleeve; and beside a housing that is 2.5 or 3.5 mm lower than its turning face
         [(f"{w}_{a}", f"{w}_{b}") for w in ("rear", "front") for a in ("hub_motor", "hub_ring", "hub_plug") for b in ("wheel", "web", "web_rim")]}       # inside the hollow wheel: in_wheel() checks those


def _pairs(P):
    m = P.m
    geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] and ":servo_" not in m.geom(g).name and "hand_board" not in m.geom(g).name]      # those sit inside the hand
    names = {g: m.geom(g).name for g in geoms}
    part = lambda g: names[g].split(":")[1].removesuffix(".cap").removesuffix("_L").removesuffix("_R")
    body = lambda g: m.geom_bodyid[g]
    side = lambda g: "R" if ("_R" in names[g]) else ("L" if "_L" in names[g] else "")
    return names, [(a, b) for i, a in enumerate(geoms) for b in geoms[i + 1:] if side(a) != "R" and body(a) != body(b)
                   and not (frozenset((part(a), part(b))) in MATED and side(a) in ("", side(b)))]


def in_wheel(need=0.003):
    """The wheel turns around its motor, bracket and plug. MuJoCo sees the wheel as solid, so here is that gap on its own."""
    B, off = parts_of(Params())
    bad = []
    for w, held, child in (("rear", "shank", "rwheel"), ("front", "fore", "fwheel")):
        spin = [q for q in B[child]]
        for q in B[held]:
            if not q.name.startswith(f"{w}_hub_"):
                continue
            P = np.array([[x, y, z] for x in np.linspace(-1, 1, 41) for y in np.linspace(-1, 1, 41) for z in np.linspace(-1, 1, 41)]) * reach(q) + q.pos
            P = P[inside(q, P)] - off[child]
            r = np.hypot(P[:, 0], P[:, 2])
            for t in spin:
                beside = np.abs(P[:, 1] - t.pos[1]) < t.size[1] / 2 + need
                gap = float(t.bore / 2 - r[beside].max()) if beside.any() else 1.0
                if t.name.endswith("_web"):                                # the web bolts to the turning face, so only what sticks out sideways counts
                    gap = 1.0 if q.name.endswith("motor") else float(t.pos[1] - t.size[1] / 2 - P[:, 1].max())
                if gap < need:
                    bad.append((gap, q.name, t.name))
    print("inside the wheels:", "clear" if not bad else bad)
    return bad


def run(P=None, n=13, need=0.003, need_joint=0.0015, verbose=True):
    P = P or Planner()
    m, d = P.m, P.d
    names, pairs = _pairs(P)
    worst = {}
    poses = [("gather", s, *P.gather(s)) for s in np.linspace(0, 1, n)] + [("rise", s, *P.rise(s)) for s in np.linspace(0, 1, n)]
    pitch, q = P.rise(1.0)
    poses += [("hand_out", s, pitch, {**q, "wrist": math.pi * (1 - s)}) for s in np.linspace(0, 1, n)]
    ft = np.zeros(6)
    for ph, s, pi, q in poses:
        P.set_pose(pi, q)
        for a, b in pairs:
            dist = mujoco.mj_geomDistance(m, d, a, b, 0.05, ft)
            if dist < worst.get((a, b), (9,))[0]:
                worst[a, b] = (dist, ph, round(float(s), 2))
    near = lambda a, b: m.geom_bodyid[a] in (m.body_parentid[m.geom_bodyid[b]],) or m.geom_bodyid[b] == m.body_parentid[m.geom_bodyid[a]]
    bad = sorted((v, names[k[0]], names[k[1]]) for k, v in worst.items() if v[0] < (need_joint if near(*k) else need) - 1e-6)
    if verbose:
        v, k = min((v, k) for k, v in worst.items() if not near(*k))
        print(f"stand-up: {len(pairs)} pairs x {len(poses)} poses, {len(bad)} too close. Tightest: {v[0] * 1000:.1f} mm, {names[k[0]]} <-> {names[k[1]]} at {v[1]} {v[2]}")
        for v, a, b in bad:
            print(f"  {v[0] * 1000:7.1f} mm  {a}  <->  {b}  at {v[1]} {v[2]}")
    return bad + in_wheel()


def run_ranges(P=None, step=5.0, need=0.0015, verbose=True):
    """Each joint alone through its whole range, from three starting shapes. Only parts within two joints of it count:
    an arm can always reach the robot's own body, and the software has to avoid that."""
    P = P or Planner()
    m, d = P.m, P.d
    names, pairs = _pairs(P)
    dad = m.body_parentid
    up = P.rise(1.0)
    starts = {"straight": (0.0, {}), "driving": P.gather(0), "standing": up}
    ft, bad = np.zeros(6), []
    for j, (lo, hi) in JOINT_RANGE.items():
        jb = m.joint(j + "_L").bodyid[0]
        below = {b for b in range(m.nbody) if b == jb or dad[b] == jb}                                  # what this joint moves
        above = {dad[jb], dad[dad[jb]]} - {0}
        mine = [(a, b) for a, b in pairs if {m.geom_bodyid[a], m.geom_bodyid[b]} & below and {m.geom_bodyid[a], m.geom_bodyid[b]} & above]
        worst = {}
        for st, (pitch, q) in starts.items():
            for ang in np.arange(lo, hi + 0.1, step):
                P.set_pose(pitch, {**{k: 0.0 for k in JOINT_RANGE}, **q, j: math.radians(ang)})
                for a, b in mine:
                    r = mujoco.mj_geomDistance(m, d, a, b, 0.02, ft)
                    if r < need - 1e-6:
                        w = worst.setdefault((names[a], names[b]), [r, ang, ang, st])
                        w[:3] = min(w[0], r), min(w[1], ang), max(w[2], ang)
        bad += [(j, *k, *v) for k, v in worst.items()]
        if verbose:
            print(f"  {j:10s} {lo:5.0f} .. {hi:4.0f} deg, {len(mine):4d} pairs: {'clear' if not worst else ''}")
            for k, v in sorted(worst.items(), key=lambda x: x[1][0]):
                print(f"      {v[0] * 1000:6.1f} mm  {k[0]}  <->  {k[1]}  between {v[1]:.0f} and {v[2]:.0f} deg ({v[3]})")
    print(f"joint ranges: {len(bad)} pairs too close")
    return bad


def run_fingers(need=0.003, verbose=True):
    """The thumb swings out of the hand's envelope once the hand is out. Does it, or a finger, reach any other part of the robot?"""
    from mjcf import load
    from skin import pose_fingers
    P = Planner(); m = load(look=True, scene=False); d = mujoco.MjData(m); ft = np.zeros(6); worst = (9,)
    pitch, q = P.rise(1.0); P.set_pose(pitch, {**q, "wrist": 0.0})
    mine = [g for g in range(m.ngeom) if m.geom(g).name.endswith("_L:skin_finger")]
    rest = [g for g in range(m.ngeom) if m.geom_group[g] == 3 and m.geom_bodyid[g] and not m.body(m.geom_bodyid[g]).name.startswith("hand")]
    for x in np.linspace(0, 2, 21):
        pose_fingers(m, P.p, x); d.qpos[:] = P.d.qpos; mujoco.mj_forward(m, d)
        for a in mine:
            for b in rest:
                if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] < .05:
                    r = mujoco.mj_geomDistance(m, d, a, b, .05, ft)
                    worst = min(worst, (r, m.geom(a).name.split(":")[0], m.geom(b).name, round(float(x), 1)))
    ok = worst[0] >= need
    if verbose:
        print("fingers:", f"{'clear' if ok else 'TOO CLOSE'}, nearest {worst[0] * 1000:.0f} mm: {worst[1]} <-> {worst[2]} (0 folded, 1 open, 2 closed: at {worst[3]})" if worst[0] < 9 else "more than 50 mm from everything")
    return [] if ok else [worst]


# ---- the covers in skin.py ---------------------------------------------------------------------------------------
# Pairs that are bolted together or turn on the same shaft.
COVER_MATED = [("hub_plug", "tyre"), ("hub_plug", "hub"), ("hip_motor", "thigh_hub"), ("hub_motor", "tyre"), ("hub_motor", "hub"), ("hub_motor", "rear_w"), ("hub_motor", "front_w"), ("hub_ring", "tyre"),
               ("knee_motor", "knee_output_plate"), ("elbow_motor", "elbow_output_plate"), ("hip_motor", "thigh_link"), ("hip_roll_motor", "hip_"),
               ("yaw_motor", "yaw_plate"), ("shoulder_cap", "yaw_motor")]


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
    if cover.name == "screws":
        from skin import washer
        yield from v.reshape(-1, len(washer("x", (0, 0, 0), 1, .5, 1, k=12)[0]), 3)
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


def _some_covers(job):
    """One share of the poses, so that several processes can work at the same time."""
    n, share, of = job
    from mjcf import build_xml
    from skin import covers
    P = Planner()
    C, spec = covers(P.p), mujoco.MjSpec.from_string(build_xml(P.p))
    for body, cs in C.items():
        sx = "" if body == "trunk" else "_L"                          # the right side is the mirror image
        for c in cs:
            if body == "hand" and c.name != "screws" or c.name in ("eyes", "metalwork"):       # inside the hand box, flush with the head, or checked by run()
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
    stand = len(poses)
    p0, q0 = P.gather(0)
    poses += [(j, a, p0, {**q0, j: math.radians(a)}) for j, (lo, hi) in JOINT_RANGE.items() if j != "wrist" for a in np.linspace(lo, hi, 9)]
    far = lambda b: {b, dad[b], dad.get(dad[b])}
    close = np.array([bd[b] in far(bd[a]) or bd[a] in far(bd[b]) for a, b in ij])         # full ranges: only parts within two joints of each other
    worst, ft = {}, np.zeros(6)
    for i, (ph, s, pi_, q_) in list(enumerate(poses))[share::of]:
        P.set_pose(pi_, q_); d.qpos[:] = P.d.qpos; mujoco.mj_kinematics(m, d)
        left = np.array([g for g in G if "#" in nm[g] and bd[g] != "trunk"])
        assert i >= stand or (d.geom_xpos[left, 1] > 0).all(), "a left cover crossed the middle, so left-right pairs need checking too"
        near = np.linalg.norm(d.geom_xpos[ij[:, 0]] - d.geom_xpos[ij[:, 1]], axis=1) - m.geom_rbound[ij[:, 0]] - m.geom_rbound[ij[:, 1]] < .02
        for a, b in ij[near & (close if i >= stand else True)]:
            r = mujoco.mj_geomDistance(m, d, int(a), int(b), .02, ft)
            k = (bd[a] + ":" + pt[a], bd[b] + ":" + pt[b])
            if r < worst.get(k, (9,))[0]:
                worst[k] = (r, ph, round(float(s), 2))
    return worst, dad, len(ij), len(poses)


def run_covers(n=17, need=0.003, need_joint=0.001, verbose=True, procs=4):
    """Clearance of every cover and screw head to every part on another body, through the stand-up and through every joint's range.
    need: parts that pass each other; need_joint: neighbours on a joint."""
    with ProcessPoolExecutor(procs) as ex:
        res = list(ex.map(_some_covers, [(n, i, procs) for i in range(procs)]))
    worst, (_, dad, pairs, poses) = {}, res[0]
    for w, *_ in res:
        for k, v in w.items():
            worst[k] = min(v, worst.get(k, (9,)))
    joint = lambda k: (lambda a, b: dad[a] == b or dad[b] == a)(*(x.split(":")[0] for x in k))
    bad = sorted((v, k) for k, v in worst.items() if v[0] < (need_joint if joint(k) else need))
    if verbose:
        free = min((v, k) for k, v in worst.items() if not joint(k))
        print(f"covers: {pairs} pairs x {poses} poses, {len(bad)} too close. Tightest passing pair: {free[0][0] * 1000:.1f} mm, {free[1][0]} <-> {free[1][1]} at {free[0][1]} {free[0][2]}")
        for v, k in bad:
            print(f"  {v[0] * 1000:7.1f} mm  {k[0]}  <->  {k[1]}  at {v[1]} {v[2]}{'  (joint)' if joint(k) else ''}")
    return bad


if __name__ == "__main__":
    if "covers" in sys.argv:
        sys.exit(1 if run_covers() else 0)
    sys.exit(1 if (run_ranges() if "ranges" in sys.argv else run_fingers() if "fingers" in sys.argv else run()) else 0)
