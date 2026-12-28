"""Are the screws, tubes and brackets strong enough? Hand calculations on the largest forces seen in simulation.

python robot/strength.py loads    measure the forces in every joint over several hard runs  -> results/loads.json
python robot/strength.py          use them                                                   -> results/strength.json

Every screw is taken at its real place (screws.py), with the load from the worst direction. This finds parts that are clearly too weak. It is not a stress analysis: no stress concentrations, no weld fatigue, no drops.
"""
import json, math, pathlib, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from params import Params, bodies, GROOVE, MOUNTS, SECOND_BEARING
from screws import motor_screws, plate_screws

OUT = pathlib.Path(__file__).parent.parent / "results"
CASES = {"nominal": {}, "6.5 kg extra": dict(extra_mass=6.5), "1 kg per hand": dict(payload=1.0), "shove 30": dict(push=30),
         "shove -20": dict(push=-20), "side shove 5": dict(push_side=5), "noise, 15 ms": dict(noise=True, delay_ms=15)}
AREA = {.003: 5.03e-6, .004: 8.78e-6, .005: 14.2e-6}     # m^2, tensile stress area of a screw
SCREW = 640e6              # Pa, yield of a class 8.8 screw
THREAD = 100e6             # Pa, shear strength of aluminium threads (assumed for the motors, RobStride does not say)
HAND_THREAD = 30e6         # Pa, the hand is printed plastic
PLAIN, WELDED = 240e6, 110e6                              # Pa, yield of 6061-T6, and next to a weld
GOAL = 2.0                 # 1.5 for bearings, on the static load in their data sheet
G5 = 5 * 9.81              # m/s^2, a hard bump, for parts that no joint carries
# Joints between two brackets: which joints' loads go through them. A second name means that joint's force at its second bearing.
CARRIES = {"front_plate + yoke_back": ("sh_pitch", "sh_pitch other side"), "shoulder_plate_L + shoulder_yoke": ("sh_pitch",),
           "hip_block_L + hip_front_plate": ("hip_roll bearing",), "knee_spacer + shank_link": ("knee",), "elbow_spacer + fore_link": ("elbow",),
           "tray_side + fore_link": ("wrist bearing",), "hand_plate + hand": ("wrist",), "hand_shelf + hand_plate": ("wrist",),
           "rear_web_rim + rear_wheel": ("rear_wheel",), "front_web_rim + front_wheel": ("front_wheel",)}


def loads(name):
    """Largest force and moment each joint carries: radial N, axial N, bending N.m, torque N.m, at the joint's centre."""
    import mujoco
    from mission import Mission, Case
    M = Mission(Case(name, **CASES[name])); top = {}

    def cb(m, d, t, ph):
        mujoco.mj_rnePostConstraint(m, d)
        for b in range(2, m.nbody):
            j = m.body_jntadr[b]; a = d.xaxis[j]; f = d.cfrc_int[b][3:]
            tq = d.cfrc_int[b][:3] - np.cross(d.xanchor[j] - d.subtree_com[m.body_rootid[b]], f)      # MuJoCo gives it about the centre of mass
            v = (np.linalg.norm(f - (f @ a) * a), abs(f @ a), np.linalg.norm(tq - (tq @ a) * a), abs(tq @ a))
            k = m.joint(j).name[:-2]
            top[k] = [max(x, float(y)) for x, y in zip(top.get(k, (0,) * 4), v)]
    M.run(cb, fps=250)
    return name, bool(M.fell), top


def pattern(name, S, sources):
    """A group of screws. sources: (point, joint axis, R, A, B, T), the force and moment at that point. We do not know which way they point,
    so every direction is tried and the worst one counts, for every screw at its real place."""
    X = np.array([s.at for s in S]); c = X.mean(0); r = X - c
    k = int(np.abs(S[0].head).argmax()); i, j = [x for x in range(3) if x != k]
    J = r[:, [i, j]].T @ r[:, [i, j]]
    pull = shear = 0
    for P, axis, R, A, B, T in sources:
        a = np.eye(3)["xyz".index(axis)]; u = np.roll(a, 1); v = np.cross(a, u)
        t = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ring = np.outer(np.cos(t), u) + np.outer(np.sin(t), v)
        F = np.array([R * f + sa * A * a for f in ring for _ in ring for sa in (1, -1) for _ in (1, -1)])
        M = np.array([B * m + st * T * a for _ in ring for m in ring for _ in (1, -1) for st in (1, -1)]) + np.cross(np.asarray(P) - c, F)
        n = np.eye(3)[k]
        g = np.linalg.pinv(J, rcond=1e-9) @ np.stack([np.cross(M, n)[:, i], np.cross(M, n)[:, j]])         # pull grows evenly away from the centre
        pull = pull + np.abs(F[:, k])[:, None] / len(S) + np.abs(g.T @ r[:, [i, j]].T)
        Fs = F.copy(); Fs[:, k] = 0
        shear = shear + np.linalg.norm(Fs[:, None] / len(S) + np.cross(M[:, k][:, None, None] * n, r[None]) / (r ** 2).sum(), axis=2)
        if len(sources) > 1:                                            # two arms at once: add the worst of each
            pull, shear = pull.max(0)[None], shear.max(0)[None]
    s = S[0]; ar = AREA[s.thread]
    stress = np.hypot(pull / ar, math.sqrt(3) * shear / ar).max()
    strip = math.pi * s.thread * 0.5 * min(x.grip for x in S) * (HAND_THREAD if s.into == "hand" else THREAD)
    return dict(part=name, what=f"{len(S)} x M{s.thread * 1000:.0f}x{s.length * 1000:.0f}", load=f"{shear.max():.0f} N across, {pull.max():.0f} N pull per screw",
                safety=float(min(SCREW / stress, strip / max(pull.max(), 1))))


def weld(name, r, t, R, B, T):
    """A round weld of radius r and throat t."""
    Z = math.pi * r * r * t
    s = math.hypot(B / Z, math.sqrt(3) * (T / (2 * Z) + R / (math.pi * r * t)))
    return dict(part=name + " weld", what=f"round, {2000 * r:.0f} mm, {t * 1000:g} mm deep", load=f"{s / 1e6:.0f} MPa", safety=WELDED / s)


def section(name, M, V, b, h, wall=0.0, limit=PLAIN, why="", flat=False):
    """A straight bar b x h. The whole moment is put on its weaker direction, unless flat: then it bends in the plane of the plate."""
    if wall:
        I = lambda x, y: (x * y ** 3 - (x - 2 * wall) * (y - 2 * wall) ** 3) / 12
        Z = min(I(b, h) / (h / 2), I(h, b) / (b / 2)); area = 2 * wall * (b + h - 2 * wall)
    else:
        Z = (max if flat else min)(b * h ** 2, h * b ** 2) / 6; area = b * h
    s = math.hypot(M / Z, math.sqrt(3) * V / area)
    return dict(part=name, what=f"{b * 1000:.0f} x {h * 1000:.0f} mm" + (f", {wall * 1000:g} mm wall" if wall else " solid"), load=f"{M:.0f} N.m{why}, {s / 1e6:.0f} MPa", safety=limit / s)


def check(p=None, verbose=True):
    p = p or Params()
    L = json.loads((OUT / "loads.json").read_text())["worst"]
    trunk, rear, front = bodies(p)
    P = {q.name: q for v in (trunk, *(x[4] for x in {**rear, **front}.values())) for q in v}
    rows, bearing, off = [], [], {k: np.array(v[3]) for k, v in {**rear, **front}.items()}
    axis = {j: {**rear, **front}[mt.child][2] for j, mt in MOUNTS.items()}
    tot = lambda j: math.hypot(L[j][2], max(L[j][3], p.peak(j) if not j.endswith("wheel") else L[j][3]))     # a joint motor may always push with its full torque
    groups = {}
    for s in motor_screws(p) + plate_screws(p):
        if not (s.into.endswith("_R") or s.through.endswith("_R")):
            groups.setdefault((s.joint, s.end), []).append(s)
    span = {"hip_roll": P["hip_journal"].pos[0] - P["hip_flange"].pos[0], "wrist": 0.06}       # motor to second bearing
    where = lambda j, body: off[MOUNTS[j].child] if body == MOUNTS[j].body else np.zeros(3)       # the joint's centre in that body's frame

    def source(j, body):
        j, _, how = j.partition(" ")
        R, A, B, T = L[j]
        if how == "bearing":                                             # only a sideways force, at the bearing
            b = next(q for q in P.values() if q.name == SECOND_BEARING[j][1])
            return b.pos, axis[j], R + B / span[j], 0, 0, 0
        c = where(j, body) * ([1, -1, 1] if how else [1, 1, 1])
        return c, axis[j], R, A, B * (0.5 if j in SECOND_BEARING and body != "hand" else 1), T if j.endswith("wheel") else max(T, p.peak(j))
    for (j, end), S in groups.items():
        if end:
            rows.append(pattern(f"{j}: {p.act[j].name} {'turning face' if end == 'out' else 'housing'}", S, [source(j, S[0].body)]))
        elif j in CARRIES:
            rows.append(pattern(j, S, [source(x, S[0].body) for x in CARRIES[j]]))
    rows.append(pattern("neck + yoke_front", groups["neck + yoke_front", ""], [(P["sensor_head"].pos, "x", 0.5 * G5, 0.5 * G5, 0, 0)]))
    rows.append(pattern("hatch_lip_L + spine_side_L", groups["hatch_lip_L + spine_side_L", ""], [(P["battery_13s"].pos, "z", 0, 3.8 / 2 * G5, 0, 0)]))      # as if the straps were loose
    rows.append(pattern("hand_box + fore_link", groups["hand_box + fore_link", ""], [(P["hand_box"].pos, "y", P["hand_box"].mass * 4 * G5, P["hand_box"].mass * 4 * G5, 0, 0)]))      # 20 g, because it sits next to a wheel
    bearing = [(j, p.act[j].name, *L[j][:3]) for j in MOUNTS]
    side = lambda j: math.hypot(L[j][0], L[j][1])
    tube = lambda n, j, limit=WELDED, arm=0.0: section(n, tot(j) + side(j) * arm, side(j), P[n].size[0], P[n].size[1], P[n].wall, limit)
    rows += [tube("thigh_link", "hip_pitch"), tube("shank_link", "knee"), tube("upper_link", "arm_yaw"), tube("fore_link", "elbow")]
    q = P["shoulder_arm"]; rows.append(section("shoulder_arm", tot("sh_pitch"), side("sh_pitch"), q.size[0], q.size[2], q.wall, WELDED))
    J = lambda j: (math.hypot(*L[j][:2]), L[j][2], max(L[j][3], 0 if j.endswith("wheel") else p.peak(j)))
    rows += [weld("thigh_hub", .025, .0025, *J("hip_pitch")), weld("knee_ring", .055, .0025, *J("knee")), weld("rear_hub_ring", .025, .002, *J("rear_wheel")),
             weld("front_hub_ring", .025, .002, *J("front_wheel")), weld("yaw_ring", .040, .002, *J("arm_yaw")), weld("yaw_plate", .022, .0025, *J("arm_yaw")),
             weld("shoulder_flange", .021, .003, *J("sh_pitch"))]
    # Thin places: a plate bends easily about its thin side, so only the part of the load that bends it that way counts there.
    q = P["knee_output_plate"]; rows.append(section("knee_output_plate", L["knee"][2] + side("knee") * 0.02, side("knee"), q.size[0], q.size[1] - GROOVE, 0, PLAIN, " across the plate"))
    rows.append(section("knee_output_plate, in its plane", max(p.peak("knee"), L["knee"][3]), side("knee"), q.size[1] - GROOVE, q.size[0] - 0.011, 0, PLAIN, flat=True))       # less two screw holes
    q = P["elbow_output_plate"]; rows.append(section("elbow_output_plate", L["elbow"][2] + side("elbow") * 0.02, side("elbow"), q.size[0], q.size[1] - GROOVE, 0, PLAIN, " across the plate"))
    q = P["arm_plate"]; rows.append(section("arm_plate", L["sh_roll"][2], side("sh_roll"), q.size[1], q.size[0] - GROOVE, 0, PLAIN, " across the plate"))
    q = P["roll_ring"]; rows.append(section("roll_ring at the tab", L["sh_roll"][2], side("sh_roll"), 0.055, q.size[1], 0, PLAIN, " across the plate"))
    q = P["shoulder_tab"]; rows.append(section("shoulder_tab", L["sh_roll"][2], side("sh_roll"), q.size[2], q.size[0], 0, WELDED, " across the plate"))
    q = P["elbow_tab"]; rows.append(section("elbow_tab", L["elbow"][2], side("elbow"), q.size[0], q.size[1], 0, WELDED, " across the plate"))
    q = P["hip_ring"]; rows.append(section("hip_ring at the lug", L["hip_pitch"][2], side("hip_pitch"), 0.045, q.size[1], 0, PLAIN, " across the plate"))
    q = P["hip_flange"]; rows.append(section("hip_flange", L["hip_roll"][2] / 2, side("hip_roll"), q.size[2], q.size[0] - GROOVE, 0, PLAIN, " (half goes to the front bearing)"))
    q = P["wrist_wall"]; rows.append(section("wrist_wall", L["front_wheel"][2] + side("front_wheel") * 0.02, side("front_wheel"), q.size[0], q.size[1], 0, WELDED, " across the plate"))
    q = P["hinge_arm"]; rows.append(section("hinge_arm, at the cable opening", tot("wrist"), side("wrist"), q.size[2] - 0.007, q.size[0], 0, PLAIN))       # what is left above and below the 7 mm opening
    q = P["cheek_end"]; rows.append(section("cheek_end, in its plane", side("wrist") / 2 * 0.06, side("wrist") / 2, q.size[1], q.size[0] - 0.012, 0, PLAIN, flat=True))
    # Second bearings: the moment becomes a pair of forces, one at the motor and one at the bearing.
    f = L["hip_roll"][2] / span["hip_roll"] + L["hip_roll"][0]; rows.append(dict(part="hip bearing 6202", what="15 x 35 x 11 mm", load=f"{f:.0f} N", safety=3750 / f, need=1.5))
    s = 32 * f * 0.006 / (math.pi * (.015 ** 3 - .008 ** 4 / .015)); rows.append(dict(part="hip_journal", what="15 mm pin, 8 mm bore", load=f"{s / 1e6:.0f} MPa", safety=PLAIN / s))
    f = L["wrist"][0] + L["wrist"][2] / 0.06; rows.append(dict(part="hand hinge bearing 6701", what="12 x 18 x 4 mm", load=f"{f:.0f} N", safety=500 / f, need=1.5))
    # Can the hand hold the 1 kg that the arm is tested with? The maker measured about 10 N at each fingertip. Squeezed from two sides, friction 0.5.
    grip = 4 * 10 * 2 * 0.5; rows.append(dict(part="grip of the hand, for a moment", what="4 fingers, 10 N each", load="1 kg held up by friction", safety=grip / 9.81))
    rows.append(dict(part="grip of the hand, all day", what="same, finger motors at 1/4", load="1 kg held up by friction", safety=grip / 4 / 9.81, need=1.0))      # rated 1.5 of 6 kg.cm
    rows.sort(key=lambda r: r["safety"])
    bad = [r for r in rows if r["safety"] < r.get("need", GOAL)]
    if verbose:
        for r in rows:
            print(f"  {r['safety']:6.1f}  {r['part']:36s} {r['what']:26s} {r['load']}")
        print("What the motors' own bearings must carry (RobStride gives no limit, so ask them):")
        for j, n, R, A, B in sorted(bearing, key=lambda x: -x[4]):
            print(f"  {j:12s} {n}  {R:4.0f} N sideways, {A:4.0f} N along the shaft, {B:4.0f} N.m tilting" + ("  (shared with a second bearing)" if j in ("hip_roll", "wrist") else ""))
    print(f"strength: {len(rows)} checks, {len(bad)} below the goal (safety factor {GOAL:g}, bearings 1.5 on their static rating, a grip all day 1). Weakest: {rows[0]['part']} at {rows[0]['safety']:.1f}")
    (OUT / "strength.json").write_text(json.dumps(dict(rows=rows, motor_bearings=bearing), indent=1))
    return bad


if __name__ == "__main__":
    if "loads" in sys.argv:
        with ProcessPoolExecutor(7) as ex:
            R = list(ex.map(loads, CASES))
        worst = {k: [max(r[2][k][i] for r in R) for i in range(4)] for k in R[0][2]}
        OUT.mkdir(exist_ok=True)
        (OUT / "loads.json").write_text(json.dumps(dict(worst=worst, cases={n: t for n, _, t in R}), indent=1))
        print("fell:", [n for n, f, _ in R if f] or "none")
        for k, v in worst.items():
            print(f"  {k:12s}" + "".join(f"{x:8.1f}" for x in v))
    else:
        sys.exit(1 if check() else 0)
