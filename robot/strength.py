"""Are the screws, tubes and brackets strong enough? Hand calculations on the largest forces seen in simulation.

python robot/strength.py loads    measure the forces in every joint over several hard runs  -> results/loads.json
python robot/strength.py          use them                                                   -> results/strength.json

This finds parts that are clearly too weak. It is not a stress analysis: no stress concentrations, no weld fatigue, no drops.
"""
import json, math, pathlib, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from params import Params, bodies, MOUNTS, MOTOR_FACES, SECOND_BEARING

OUT = pathlib.Path(__file__).parent.parent / "results"
CASES = {"nominal": {}, "6.5 kg extra": dict(extra_mass=6.5), "1 kg per hand": dict(payload=1.0), "shove 30": dict(push=30),
         "shove -20": dict(push=-20), "side shove 5": dict(push_side=5), "noise, 15 ms": dict(noise=True, delay_ms=15)}
AREA = {.003: 5.03e-6, .004: 8.78e-6, .005: 14.2e-6}     # m^2, tensile stress area of a screw
SCREW = 640e6              # Pa, yield of a class 8.8 screw
THREAD = 100e6             # Pa, shear strength of cast aluminium threads in the motor (assumed, RobStride does not say)
DEEP = {("RS00", "out"): .005, ("RS00", "back"): .004, ("RS03", "out"): .006, ("RS03", "back"): .008, ("RS04", "out"): .0065, ("RS04", "back"): .006,
        ("RS06", "out"): .006, ("RS06", "back"): .008}   # m, usable thread
PLAIN, WELDED = 240e6, 110e6                              # Pa, yield of 6061-T6, and next to a weld
GOAL = 2.0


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


def screws(name, face, act, end, R, A, B, T):
    """Screws on a circle. All the torque and side force as shear, the bending as pull on the furthest screw."""
    f, L = face, DEEP[act.name, end]
    shear = T / (f.n * f.circle / 2) + R / f.n
    pull = 4 * B / (f.n * f.circle) + A / f.n
    a = AREA[f.screw]
    stress = math.hypot(pull / a, math.sqrt(3) * shear / a)
    strip = math.pi * f.screw * 0.5 * L * THREAD
    return dict(part=name, what=f"{f.n} x M{f.screw * 1000:.0f} on {f.circle * 1000:.0f} mm", load=f"{shear:.0f} N across, {pull:.0f} N pull per screw",
                safety=min(SCREW / stress, strip / max(pull, 1)))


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
    rows, bearing = [], []
    tot = lambda j: math.hypot(L[j][2], max(L[j][3], p.act[j].peak if not j.endswith("wheel") else L[j][3]))     # a joint motor may always push with its full torque
    for j, mt in MOUNTS.items():
        a, (R, A, B, T) = p.act[j], L[j]
        T = max(T, a.peak)
        F = MOTOR_FACES[a.name]
        half = 0.5 if j in SECOND_BEARING else 1.0           # the second bearing takes about half of the bending off the turning face
        for end in ("out", "back"):
            rows.append(screws(f"{j}: {a.name} {'turning face' if end == 'out' else 'housing'}", F[end], a, end, R, A, B * half, T))
        bearing.append((j, a.name, R, A, B))
    side = lambda j: math.hypot(L[j][0], L[j][1])
    tube = lambda n, j, limit=WELDED, arm=0.0: section(n, tot(j) + side(j) * arm, side(j), P[n].size[0], P[n].size[1], P[n].wall, limit)
    rows += [tube("thigh_link", "hip_pitch"), tube("shank_link", "knee"), tube("upper_link", "arm_yaw"), tube("fore_link", "elbow")]
    q = P["shoulder_arm"]; rows.append(section("shoulder_arm", tot("sh_pitch"), side("sh_pitch"), q.size[0], q.size[2], q.wall, WELDED))
    # Thin places: a plate bends easily about its thin side, so only the part of the load that bends it that way counts there.
    q = P["knee_output_plate"]; rows.append(section("knee_output_plate", L["knee"][2] + side("knee") * 0.02, side("knee"), q.size[0], q.size[1], 0, PLAIN, " across the plate"))
    rows.append(section("knee_output_plate, in its plane", max(p.act["knee"].peak, L["knee"][3]), side("knee"), q.size[1], q.size[0] - 0.011, 0, PLAIN, flat=True))       # less two screw holes
    q = P["elbow_output_plate"]; rows.append(section("elbow_output_plate", L["elbow"][2] + side("elbow") * 0.02, side("elbow"), q.size[0], q.size[1], 0, PLAIN, " across the plate"))
    q = P["arm_plate"]; rows.append(section("arm_plate", L["sh_roll"][2], side("sh_roll"), q.size[1], q.size[0], 0, PLAIN, " across the plate"))
    q = P["roll_ring"]; rows.append(section("roll_ring at the tab", L["sh_roll"][2], side("sh_roll"), 0.055, q.size[1], 0, PLAIN, " across the plate"))
    q = P["shoulder_tab"]; rows.append(section("shoulder_tab", L["sh_roll"][2], side("sh_roll"), q.size[2], q.size[0], 0, WELDED, " across the plate"))
    q = P["elbow_tab"]; rows.append(section("elbow_tab", L["elbow"][2], side("elbow"), q.size[0], q.size[1], 0, WELDED, " across the plate"))
    q = P["hip_ring"]; rows.append(section("hip_ring at the lug", L["hip_pitch"][2], side("hip_pitch"), 0.045, q.size[1], 0, PLAIN, " across the plate"))
    q = P["hip_flange"]; rows.append(section("hip_flange", L["hip_roll"][2] / 2, side("hip_roll"), q.size[2], q.size[0], 0, PLAIN, " (half goes to the front bearing)"))
    q = P["wrist_wall"]; rows.append(section("wrist_wall", L["front_wheel"][2] + side("front_wheel") * 0.02, side("front_wheel"), q.size[0], q.size[1], 0, WELDED, " across the plate"))
    q = P["hinge_arm"]; rows.append(section("hinge_arm", tot("wrist"), side("wrist"), q.size[0], q.size[2], 0, PLAIN))
    q = P["cheek_end"]; rows.append(section("cheek_end, in its plane", side("wrist") / 2 * 0.06, side("wrist") / 2, q.size[1], q.size[0] - 0.012, 0, PLAIN, flat=True))
    # Second bearings: the moment becomes a pair of forces, one at the motor and one at the bearing.
    span = P["hip_journal"].pos[0] - P["hip_flange"].pos[0]
    f = L["hip_roll"][2] / span + L["hip_roll"][0]; rows.append(dict(part="hip bearing 6202", what="15 x 35 x 11 mm", load=f"{f:.0f} N", safety=3750 / f))
    s = 32 * f * 0.006 / (math.pi * (.015 ** 3 - .008 ** 4 / .015)); rows.append(dict(part="hip_journal", what="15 mm pin, 8 mm bore", load=f"{s / 1e6:.0f} MPa", safety=PLAIN / s))
    f = L["wrist"][0] + L["wrist"][2] / 0.06; rows.append(dict(part="hand hinge bearing 6701", what="12 x 18 x 4 mm", load=f"{f:.0f} N", safety=500 / f))
    rows.sort(key=lambda r: r["safety"])
    bad = [r for r in rows if r["safety"] < GOAL]
    if verbose:
        for r in rows:
            print(f"  {r['safety']:6.1f}  {r['part']:36s} {r['what']:26s} {r['load']}")
        print("What the motors' own bearings must carry (RobStride gives no limit, so ask them):")
        for j, n, R, A, B in sorted(bearing, key=lambda x: -x[4]):
            print(f"  {j:12s} {n}  {R:4.0f} N sideways, {A:4.0f} N along the shaft, {B:4.0f} N.m tilting" + ("  (shared with a second bearing)" if j in ("hip_roll", "wrist") else ""))
    print(f"strength: {len(rows)} checks, {len(bad)} below a safety factor of {GOAL:g}. Weakest: {rows[0]['part']} at {rows[0]['safety']:.1f}")
    (OUT / "strength.json").write_text(json.dumps(dict(rows=rows, motor_bearings=bearing), indent=1))
    return bad


if __name__ == "__main__":
    if "loads" in sys.argv:
        with ProcessPoolExecutor(5) as ex:
            R = list(ex.map(loads, CASES))
        worst = {k: [max(r[2][k][i] for r in R) for i in range(4)] for k in R[0][2]}
        OUT.mkdir(exist_ok=True)
        (OUT / "loads.json").write_text(json.dumps(dict(worst=worst, cases={n: t for n, _, t in R}), indent=1))
        print("fell:", [n for n, f, _ in R if f] or "none")
        for k, v in worst.items():
            print(f"  {k:12s}" + "".join(f"{x:8.1f}" for x in v))
    else:
        sys.exit(1 if check() else 0)
