"""Where every screw is, and how long. The checks, the picture, the CAD and the parts list all use this one list."""
import math
from dataclasses import dataclass
import numpy as np
from params import Params, bodies, on_motor, piece_of, MOUNTS, MOTOR_FACES, SCREWED
from shapes import inside, reach

LENGTHS = [.006, .008, .010, .012, .014, .016, .018, .020, .025, .030, .035, .040, .045, .050]      # m, what shops sell
HEAD = 1.75             # head diameter in threads (socket cap 1.7 to 1.8, countersunk slightly more)
SUNK_MOTOR = ("sh_pitch", "wrist", "knee")      # rear motor screws with another part right on top of them (or, at the knee, the folded hand passing 5 mm away), so their heads are sunk


@dataclass
class Screw:
    joint: str          # joint name, or "part + part"
    end: str            # "back" = housing of a motor, "out" = its turning face, "" = between two brackets
    body: str           # body whose frame `at` is in
    through: str        # part the screw passes through
    into: str           # part with the thread
    thread: float       # m
    at: np.ndarray      # on the plane where the two parts meet
    head: np.ndarray    # unit vector towards the screw head
    sunk: bool = False
    nut: bool = False
    cone: bool = False  # flat countersunk head, level with the surface (sunk in a thin plate); its length includes the head
    seat: float = 0.0   # m, from `at` to the underside of the head; for a flat head, to the surface
    length: float = 0.0
    grip: float = 0.0   # m of thread in use


def parts_of(p):
    trunk, rear, front = bodies(p)
    B = {"trunk": trunk, **{k: v[4] for k, v in {**rear, **front}.items()}}
    off = {"trunk": np.zeros(3), **{k: np.array(v[3]) for k, v in {**rear, **front}.items()}}
    return B, off


def right(x):
    return x[:-1] + "R" if x.endswith("_L") else x


def around(X, head, r, n=8):
    """n points on a circle around each point of X, square to `head`."""
    k = int(np.abs(head).argmax()); i, j = [c for c in range(3) if c != k]
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    R = np.zeros((n, 3)); R[:, i], R[:, j] = r * np.cos(t), r * np.sin(t)
    return (np.asarray(X)[:, None] + R).reshape(-1, 3)


def solid_run(shapes, at, head, r, longest=.045, step=.00025):
    """How far the metal reaches along a screw, starting where the two parts meet."""
    s = np.arange(step / 2, longest, step)
    X = around(at + np.outer(s, head), head, r)
    ok = np.zeros(len(X), bool)
    for q in shapes:
        ok |= inside(q, X)
    ok = ok.reshape(len(s), -1).all(1)
    return float(len(s) if ok.all() else ok.argmin()) * step


def _finish(s, B, deep=None, skip=0.0):
    """Head seat, a length you can buy, and the grip that gives."""
    mates = lambda n: [q for q in B if piece_of(q.name) == piece_of(n)]
    s.seat = solid_run(mates(s.through), s.at, s.head, .8 * s.thread)
    if s.sunk and s.seat < .0045:
        s.cone = True
    elif s.sunk:
        s.seat -= s.thread                                              # a round pocket as deep as the head is high
    if deep is None:
        deep = 2.5 * s.thread if s.nut else min(solid_run(mates(s.into), s.at, -s.head, .8 * s.thread), 3 * s.thread) if s.into != "hand" else .006
    fits = [l for l in LENGTHS if l <= s.seat + skip + deep + 1e-6]
    s.length = fits[-1] if fits else LENGTHS[0]
    s.grip = min(s.length - s.seat - skip, deep)
    return s


def motor_screws(p=None):
    p = p or Params()
    B, off = parts_of(p)
    res = []
    for j, mt in MOUNTS.items():
        mo = next(q for q in B[mt.body] if q.name == mt.motor)
        face = MOTOR_FACES[p.act[j].name]
        e = np.zeros(3); e["xyz".index(mo.axis)] = mt.sign
        for x, (end, turn, behind) in enumerate((("back", mt.turn, face["plane"]), ("out", mt.spin, 0.0))):
            f = face[end]
            for a in f.angles or [360 / f.n * i for i in range(f.n)]:
                at = np.array(on_motor(mo, mt.sign, a + turn, f.circle / 2, behind))
                if end == "out":
                    s = Screw(j, end, mt.child, mt.turns, mo.name, f.screw, at - off[mt.child], e)
                    res.append(_finish(s, B[mt.child], face["deep"][x], face["skip"][x]))
                    continue
                s = _finish(Screw(j, end, mt.body, mt.held, mo.name, f.screw, at, -e, j in SUNK_MOTOR), B[mt.body], face["deep"][x], face["skip"][x])
                res.append(s)
                if mo.name.endswith("_L"):
                    res.append(_mirror(s))
    return res


def _mirror(s):
    m = np.array([1, -1, 1])
    return Screw(s.joint, s.end, s.body, right(s.through), right(s.into), s.thread, s.at * m, s.head * m, s.sunk, s.nut, s.cone, s.seat, s.length, s.grip)


def plate_screws(p=None):
    """Screws between two brackets: at given places, on a circle, or in rows over the patch where they meet."""
    B, _ = parts_of(p or Params())
    res = []
    for (a, b), f in SCREWED.items():
        body = next(k for k, v in B.items() if a in {q.name for q in v})
        A, C = (next(q for q in B[body] if q.name == x) for x in (a, b))
        lo = np.maximum(np.array(A.pos) - reach(A), np.array(C.pos) - reach(C)); hi = np.minimum(np.array(A.pos) + reach(A), np.array(C.pos) + reach(C))
        k = int(np.argmin(hi - lo)); i, h = [c for c in range(3) if c != k]
        mid = (lo + hi) / 2
        e = np.zeros(3); e[k] = np.sign(A.pos[k] - C.pos[k])
        ring = lambda r: [(mid[i] + r * math.cos(t), mid[h] + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, f.n, endpoint=False) + math.pi / f.n]
        if f.at:
            uv = f.at
        elif f.circle:
            uv = ring(f.circle / 2)
        elif "cyl" in (A.shape, C.shape):
            uv = ring((min(q.size[0] for q in (A, C) if q.shape == "cyl") + max(q.bore for q in (A, C))) / 4)
        else:
            w = (hi - lo) / 2 - 1.6 * f.thread
            L, S = (i, h) if w[i] >= w[h] else (h, i)
            uv = [(x, y) if L == i else (y, x) for x in mid[L] + np.linspace(-w[L], w[L], f.n // 2) for y in (mid[S] - w[S], mid[S] + w[S])]
        for u, v in uv:
            at = mid.copy(); at[i], at[h] = u, v
            s = _finish(Screw(f"{a} + {b}", "", body, a, b, f.thread, at, e, f.sunk, f.nut), B[body])
            res.append(s)
            if a.endswith("_L"):
                res.append(_mirror(s))
    return res


if __name__ == "__main__":
    seen = {}
    for s in motor_screws() + plate_screws():
        seen.setdefault((s.joint, s.end, s.thread, s.length, round(s.seat, 5), round(s.grip, 5)), []).append(s)
    for (j, end, t, l, seat, g), v in seen.items():
        print(f"{j:34s}{end:5s}{len(v):3d} x M{t * 1000:.0f}x{l * 1000:<3.0f}{'flat head, ' if v[0].cone else ''} head {seat * 1000:5.1f} mm from the joint, {g * 1000:4.1f} mm of thread in use ({g / t:.1f} x diameter)")
