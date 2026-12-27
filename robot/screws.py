"""Where every screw is. The attachment check, the picture, the CAD and the parts list all use this one list."""
import math
from dataclasses import dataclass
import numpy as np
from params import Params, bodies, on_motor, MOUNTS, MOTOR_FACES, SCREWED


@dataclass
class Screw:
    joint: str          # joint name, or "part + part"
    body: str           # body whose frame `at` is in
    through: str        # part the screw passes through
    into: str           # part with the thread
    thread: float       # m
    at: np.ndarray      # on the plane where the two parts meet
    head: np.ndarray    # unit vector towards the screw head
    end: str = ""       # "out" = turning face of a motor, "back" = its housing


def reach(q):
    """Half size of a part along x, y, z."""
    if q.shape == "box":
        return np.array(q.size) / 2
    return np.array([q.size[1] / 2 if c == q.axis else q.size[0] / 2 for c in "xyz"])


def parts_of(p):
    trunk, rear, front = bodies(p)
    B = {"trunk": trunk, **{k: v[4] for k, v in {**rear, **front}.items()}}
    off = {"trunk": np.zeros(3), **{k: np.array(v[3]) for k, v in {**rear, **front}.items()}}
    return B, off


def motor_screws(p=None):
    p = p or Params()
    B, off = parts_of(p)
    res = []
    for j, mt in MOUNTS.items():
        mo = next(q for q in B[mt.body] if q.name == mt.motor)
        face = MOTOR_FACES[p.act[j].name]
        e = np.zeros(3); e["xyz".index(mo.axis)] = mt.sign
        for end, turn, behind in (("back", mt.turn, face["plane"]), ("out", 0, 0.0)):
            f = face[end]
            for a in f.angles or [360 / f.n * i for i in range(f.n)]:
                at = np.array(on_motor(mo, mt.sign, a + turn, f.circle / 2, behind))
                if end == "out":
                    res.append(Screw(j, mt.child, mt.turns, mo.name, f.screw, at - off[mt.child], e, end))
                    continue
                res.append(Screw(j, mt.body, mt.held, mo.name, f.screw, at, -e, end))
                if mo.name.endswith("_L"):                             # the right side is the mirror image
                    m = np.array([1, -1, 1]); right = lambda x: x[:-1] + "R" if x.endswith("_L") else x
                    res.append(Screw(j, mt.body, right(mt.held), right(mo.name), f.screw, at * m, -e * m, end))
    return res


def plate_screws(p=None):
    """Screws between two brackets: in rows over the patch where they meet, or on a circle if both are round."""
    B, _ = parts_of(p or Params())
    res = []
    for (a, b), (n, thread, *circle) in SCREWED.items():
        body = next(k for k, v in B.items() if a in {q.name for q in v})
        A, C = (next(q for q in B[body] if q.name == x) for x in (a, b))
        lo = np.maximum(np.array(A.pos) - reach(A), np.array(C.pos) - reach(C)); hi = np.minimum(np.array(A.pos) + reach(A), np.array(C.pos) + reach(C))
        k = int(np.argmin(hi - lo)); i, h = [c for c in range(3) if c != k]
        mid = (lo + hi) / 2
        e = np.zeros(3); e[k] = np.sign(A.pos[k] - C.pos[k])
        if not e.any():                                                    # one tube around another: half of the screws on each side
            for x in np.linspace(lo[0] + .02, hi[0] - .02, n // 2):
                res += [Screw(f"{a} + {b}", body, b, a, thread, np.array([x, y, mid[2]]), np.array([0, np.sign(y), 0])) for y in (A.pos[1] - reach(A)[1], A.pos[1] + reach(A)[1])]
            continue
        if circle:
            uv = [(circle[0] / 2 * math.cos(t), circle[0] / 2 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False) + math.pi / n]
        elif "cyl" in (A.shape, C.shape):
            R = min(q.size[0] for q in (A, C) if q.shape == "cyl") / 2; r = max(q.bore for q in (A, C)) / 2
            rad = (R + r) / 2 if r else R - 2 * thread
            uv = [(rad * math.cos(t), rad * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False) + math.pi / n]
        else:
            w = (hi - lo) / 2 - 1.6 * thread
            w = np.minimum(w, .5)
            L, S = (i, h) if w[i] >= w[h] else (h, i)
            uv = [(x, y) if L == i else (y, x) for x in np.linspace(-w[L], w[L], n // 2) for y in (-w[S], w[S])]
        for u, v in uv:
            at = mid.copy(); at[i] += u; at[h] += v
            res.append(Screw(f"{a} + {b}", body, a, b, thread, at, e))
    return res
