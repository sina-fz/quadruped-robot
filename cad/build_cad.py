"""STEP files of the whole robot, built from robot/params.py and robot/screws.py.

Every bracket has its real holes: screw holes with room for the head and the key, tapped holes at tapping size, bearing seats, and the
openings around the motors and their plugs. Shapes that are machined or
welded into one part (ONE_PIECE in params.py) come out as one solid. Motors are simple shapes with their true outside sizes;
take the detailed ones from RobStride. Edges are left sharp and weight-saving pockets are not drawn.

python cad/build_cad.py parts                    one STEP file per part          -> cad/step/parts
python cad/build_cad.py screws                   does every screw fit in its hole, head included?
python cad/build_cad.py drive|crouch|stand       the assembled robot in one pose -> cad/step
"""
import json, math, pathlib, sys
from build123d import Align, Axis, Box, Color, Compound, Cone, Cylinder, Location, Plane, Pos, Rot, Vector, export_step, mirror

ROOT = pathlib.Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "robot"))
from assembly import KEY                                                # noqa: E402
from params import BOARDS, Params, hand_parts, piece_of                                    # noqa: E402
from screws import HEAD, motor_screws, parts_of, plate_screws                 # noqa: E402
from skin import FINGERS                                               # noqa: E402

OUT = ROOT / "cad" / "step"; OUT.mkdir(parents=True, exist_ok=True)
MM = 1000.0
TURN = {"x": Rot(0, 90, 0), "y": Rot(90, 0, 0), "z": Rot(0, 0, 0)}
CLEAR = 0.4             # mm, added to a screw's diameter for the hole it passes through


def color(n):
    if "wheel" in n and "motor" not in n: return Color(0.08, 0.08, 0.09)
    if "plug" in n: return Color(0.9, 0.75, 0.1)
    if "motor" in n: return Color(0.15, 0.17, 0.21)
    if n == "hand": return Color(0.35, 0.38, 0.44, 0.35)                 # see-through, so the motors inside show
    if n.startswith("servo_"): return Color(0.95, 0.85, 0.15)
    if "stop" in n: return Color(0.85, 0.08, 0.06)
    if n == "hand_cable": return Color(0.08, 0.08, 0.09)
    if n in BOARDS or n in ("hand_board", "hand_box", "imu"): return Color(0.12, 0.55, 0.32)
    if any(k in n for k in ("battery", "wiring", "sensor")): return Color(0.2, 0.45, 0.75)
    return Color(0.80, 0.82, 0.86)


def label(q):
    """What a shape is called in the CAD. Bought things that come apart, like the boards and the hand's motors, keep their own name."""
    return q.name if q.kind == "servo" or q.name in BOARDS else piece_of(q.name)


def at(v):
    return Pos(*(x * MM for x in v))


def rod(axis, d, l):
    return TURN[axis] * Cylinder(d * MM / 2, l * MM)


def tilted(q):
    """Where a small motor of the hand sits, in the hand's frame."""
    return Location(Plane(origin=Vector(*(v * MM for v in q.pos)), x_dir=Vector(*q.rot[:3]), z_dir=Vector(*q.rot[6:])))


def hand(q, p):
    """The bought hand, drawn with simple shapes at its real size: a palm with room for its seven motors and its board, four fingers and a folded thumb."""
    X = lambda u: Vector(*((a - b) * MM for a, b in zip((p.hand_fx - u[0] / MM, p.hand_flange_y + u[1] / MM, -p.hand_adapter - u[2] / MM), q.pos)))      # maker's frame -> this part
    s = None
    for (x0, x1), (y0, y1), (z0, z1) in (((-46.5, 47), (-26.5, 25), (0, 70)), ((-42, 46), (-17, 21.5), (69, 107))):
        c = X(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)); v = Pos(c.X, c.Y, c.Z) * Box(x1 - x0, y1 - y0, z1 - z0)
        s = v if s is None else s + v
    for pts, r in FINGERS.values():
        for i in range(len(pts) - 1):
            a, b = X(pts[i]), X(pts[i + 1]); d = (b - a).normalized()
            s += Location(Plane(origin=(a + b) / 2, z_dir=d)) * Cylinder(r[i] * MM, (b - a).length + .5 * r[i] * MM)
    back = Pos(*(-v * MM for v in q.pos))
    for m in hand_parts(p):
        s -= back * ((tilted(m) if m.rot else at(m.pos)) * Box(*(v * MM + .4 for v in m.size)))
    c = X((0, 0, 4)); return s - Pos(c.X, c.Y, c.Z) * Cylinder(6, 8.2)              # the base is open here: the wires go in


def shape(q, p):
    """One part around its own centre, before the holes it shares with others."""
    if q.name == "hand":
        return hand(q, p)
    if q.shape == "box":
        s = Box(*(v * MM for v in q.size))
        if q.wall:
            s -= Box(*(v * MM if "xyz"[i] == q.along else (v - 2 * q.wall) * MM for i, v in enumerate(q.size)))
        flat = min(range(3), key=lambda i: q.size[i])
        for u, v, d in q.holes:
            i, j = [c for c in range(3) if c != flat]
            e = [0.0] * 3; e[i], e[j] = u, v
            s -= at(e) * rod("xyz"[flat], d, q.size[flat] * 1.2)
        return s
    if q.cap:                                        # motor: wide body, narrower rear cover
        d, long, end = q.cap
        e = [0.0] * 3; k = "xyz".index(q.axis)
        e[k] = -end * long / 2
        s = at(e) * rod(q.axis, q.size[0], q.size[1] - long)
        e[k] = end * (q.size[1] - long) / 2
        return s + at(e) * rod(q.axis, d, long)
    s = rod(q.axis, q.size[0], q.size[1])
    return s - rod(q.axis, q.bore, q.size[1] * 1.2) if q.bore else s


def flat_head(s, more=0.0):
    """The cone of a flat screw head, level with the surface: twice the thread wide, 90 degrees."""
    k, t = int(abs(s.head).argmax()), s.thread
    turn = {0: Rot(0, 90 * s.head[0], 0), 1: Rot(-90 * s.head[1], 0, 0), 2: Rot(0 if s.head[2] > 0 else 180, 0, 0)}[k]
    return at(s.at + s.head * (s.seat - t / 4)) * turn * Cone((t / 2 + more) * MM, (t + more) * MM, t / 2 * MM)


def solids(p=None):
    """body -> [(name, solid in the body's frame)], left side and trunk."""
    p = p or Params()
    B, _ = parts_of(p)
    holes = {}
    for s in motor_screws(p) + plate_screws(p):
        k, t = "xyz"[int(abs(s.head).argmax())], s.thread

        def hole(part, d, a, b):                      # from a to b along the screw, 0 = where the two parts meet
            holes.setdefault((s.body, piece_of(part)), []).append(at(s.at + s.head * (a + b) / 2) * rod(k, d, b - a))
        hole(s.through, t + CLEAR / MM, -.0002, s.seat + .0002)
        hole(s.through, HEAD * t + .0005, s.seat, s.seat + s.length + KEY)
        if s.cone:
            holes[s.body, piece_of(s.through)].append(flat_head(s, .00015))
        if s.end == "" and s.into != "hand":
            hole(s.into, t * (1.6 if s.nut else 0.84), -s.grip - .0015, .0002)
    out = {}
    for body, parts in B.items():
        done = {}
        for q in parts:
            s = (tilted(q) if q.rot else at(q.pos)) * shape(q, p)
            for axis, c, *size in q.cuts:
                if axis == "box":
                    s -= at(c) * Box(*(v * MM for v in size[0]))
                else:
                    d, l, keep = size
                    s -= at(c) * (rod(axis, d, l) - rod(axis, keep, l * 1.1) if keep else rod(axis, d, l))
            done.setdefault(label(q), []).append(s)
        res = []
        for name, ss in done.items():
            s = ss[0]
            for x in ss[1:]:
                s += x
            for h in holes.get((body, name), ()):
                s -= h
            res.append((name, s))
        out[body] = res
    return out


def volume(s):
    return 0.0 if s is None else sum(x.volume for x in s) if isinstance(s, (list, tuple)) else s.volume


def frame(b):
    """Pose of a body as a build123d location."""
    r, t = b["rot"], b["pos"]
    return Location(Plane(origin=Vector(*(v * MM for v in t)), x_dir=Vector(r[0], r[3], r[6]), z_dir=Vector(r[2], r[5], r[8])))


if __name__ == "__main__":
    what = sys.argv[1]
    S = solids()
    if what == "parts":
        d = OUT / "parts"; d.mkdir(exist_ok=True)
        for f in d.glob("*.step"):
            f.unlink()
        loose, n = [], 0
        for body, parts in S.items():
            for name, s in parts:
                if name.endswith("_R") or "_plug" in name:
                    continue
                k = len(s.solids())
                if k != 1:
                    loose.append((name, k))
                s.label = name; s.color = color(name)
                export_step(s, str(d / f"{name}.step")); n += 1
        print(f"parts: {n} files, " + ("every one is a single solid" if not loose else f"NOT one solid: {loose}"))
        sys.exit(1 if loose else 0)
    if what == "screws":
        bad, n = [], 0
        for s in motor_screws() + plate_screws():
            k, t = "xyz"[int(abs(s.head).argmax())], s.thread
            part = lambda d, a, b: at(s.at + s.head * (a + b) / 2) * rod(k, d, b - a)
            shaft, head, tip = part(t, .0002, s.seat - (t / 2 if s.cone else 0)), flat_head(s, -.0001) if s.cone else part(1.7 * t, s.seat + .0003, s.seat + 1.0 * t), part(.8 * t, -s.grip, -.0002)
            seat = part(1.6 * t, s.seat - .0006, s.seat - .0001)                       # there must be metal under the head
            for name, q in S[s.body]:
                own, into = name == piece_of(s.through), name == piece_of(s.into)
                if name == "hand" or name.startswith("servo_") or "motor" in name or "_plug" in name and not own:
                    continue
                v = volume(head & q) + volume(shaft & q) + (volume(tip & q) if into else 0)
                if v > 1:
                    bad.append(f"{s.joint} {s.end}: {v:.0f} mm3 of {name} in the way at {(s.at * MM).round(1)}")
                if own and not s.cone and volume(seat & q) < .55 * volume(seat) - volume(part(t + CLEAR / MM, s.seat - .0006, s.seat - .0001)) * .55:
                    bad.append(f"{s.joint} {s.end}: hardly any metal under the head at {(s.at * MM).round(1)}")
            n += 1
        print(f"screws: {n} checked in the real solids, " + ("all of them fit" if not bad else f"{len(bad)} problems"))
        for b in bad:
            print("   ", b)
        sys.exit(1 if bad else 0)
    poses = json.loads((ROOT / "results" / "poses.json").read_text())[what]
    placed = []
    for body, parts in S.items():
        for side in ("",) if body == "trunk" else ("_L", "_R"):
            F = frame(poses[body + side])
            for name, s in parts:
                q = F * (mirror(s, Plane.XZ) if side == "_R" else s)
                q.label = f"{body}{side}__{name}"; q.color = color(name)
                placed.append((body + side, name, q))
    asm = Compound(label=f"robot_{what}", children=[q for *_, q in placed])
    export_step(asm, str(OUT / f"robot_{what}.step"))
    clash, n = [], 0
    box = [q.bounding_box() for *_, q in placed]
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            if placed[i][0].endswith("_R") and placed[j][0].endswith("_R"):
                continue                                                         # the mirror image of pairs already checked
            if any(tuple(box[i].max)[k] <= tuple(box[j].min)[k] + .05 or tuple(box[j].max)[k] <= tuple(box[i].min)[k] + .05 for k in range(3)):
                continue
            if placed[i][0] == placed[j][0] and placed[i][1].replace("_motor", "_plug") == placed[j][1].replace("_motor", "_plug"):
                continue                                                         # a plug goes into its motor
            n += 1
            v = volume(placed[i][2] & placed[j][2])
            if v > 5:
                clash.append((round(v), placed[i][2].label, placed[j][2].label))
    b = asm.bounding_box()
    print(f"{what}: {len(placed)} parts, L {b.size.X:.0f} x W {b.size.Y:.0f} x H {b.size.Z:.0f} mm. {n} neighbouring pairs compared as real solids, {len(clash)} cut into each other")
    for c in sorted(clash, reverse=True):
        print("   ", *c, "mm3")
    sys.exit(1 if clash else 0)
