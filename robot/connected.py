"""Is every part really attached to something? This check fails if a part floats.

1. Every body must hold together: its parts are cut or welded as one, screwed, pressed or strapped to each other, as listed
   in params.py, and each of those joints has a real contact area with room for its screws. Touching by chance does not count.
2. Every motor must be bolted at both ends: all its screw holes must land in the metal of the part that holds it,
   and in the metal of the part that it turns.
3. Joints with a second bearing: the pin must pass through the plate on the other side.
Parts of one body are never tilted relative to each other, so this can be done with simple points and boxes.
"""
import math, sys
from dataclasses import replace
import numpy as np
from params import Params, MOUNTS, ONE_PIECE, PRESSED, SCREWED, SECOND_BEARING, STRAPPED
from screws import motor_screws, parts_of, reach

TOUCH = 0.0002          # m, parts closer than this count as touching
PADS = 0.0020           # m, batteries and boards sit on foam pads
WELD = 60e-6            # m^2, smallest contact between shapes that are one part
OVERLAP = 60e-9         # m^3


def inside(q, X, grow=0.0):
    """Which points X are in the material of part q (made `grow` thicker on every side)."""
    D = X - np.array(q.pos)
    if q.shape == "box":
        h = np.array(q.size) / 2
        ok = (np.abs(D) <= h + grow).all(1)
        if q.wall:
            cross = [i for i in range(3) if "xyz"[i] != q.along]
            ok &= ~(np.abs(D[:, cross]) < h[cross] - q.wall - grow).all(1)
        flat = int(np.argmin(q.size))
        for u, v, dia in q.holes:
            i, j = [c for c in range(3) if c != flat]
            ok &= np.hypot(D[:, i] - u, D[:, j] - v) >= dia / 2 - grow
        return ok & ~cut_away(q, X, grow)
    k = "xyz".index(q.axis)
    r = np.linalg.norm(np.delete(D, k, 1), axis=1)
    return (np.abs(D[:, k]) <= q.size[1] / 2 + grow) & (r <= q.size[0] / 2 + grow) & (r >= q.bore / 2 - grow) & ~cut_away(q, X, grow)


def cut_away(q, X, grow):
    gone = np.zeros(len(X), bool)
    for axis, at, dia, long in q.cuts:
        k = "xyz".index(axis); D = X - np.array(at)
        gone |= (np.abs(D[:, k]) < long / 2 - grow) & (np.linalg.norm(np.delete(D, k, 1), axis=1) < dia / 2 - grow)
    return gone


def pieces(q):
    """A tube as four plates and a motor as body + rear cover, so that thin contacts are easy to find."""
    if q.shape == "box" and q.wall:
        res = []
        for i in [i for i in range(3) if "xyz"[i] != q.along]:
            for sgn in (1, -1):
                sz, at = list(q.size), list(q.pos)
                at[i] += sgn * (sz[i] - q.wall) / 2; sz[i] = q.wall
                res.append(replace(q, size=tuple(sz), pos=tuple(at), wall=0.0))
        return res
    if q.cap:
        dia, long, end = q.cap
        k = "xyz".index(q.axis)
        a, b = list(q.pos), list(q.pos)
        a[k] -= end * long / 2; b[k] += end * (q.size[1] - long) / 2
        return [replace(q, size=(q.size[0], q.size[1] - long), pos=tuple(a), cap=()), replace(q, size=(dia, long), pos=tuple(b), cap=())]
    return [q]


def meet(a, b, grow):
    r = np.array([_meet(x, y, grow) for x in pieces(a) for y in pieces(b)])
    return r[:, 0].max(), r[:, 1].sum()


def _meet(a, b, grow, step=0.001):
    """(contact area, overlap volume) of two parts of one body."""
    lo = np.maximum(np.array(a.pos) - reach(a), np.array(b.pos) - reach(b)) - grow
    hi = np.minimum(np.array(a.pos) + reach(a), np.array(b.pos) + reach(b)) + grow
    if (hi <= lo).any():
        return 0.0, 0.0
    n = np.maximum(np.ceil((hi - lo) / step).astype(int), 5)          # thin gaps get at least 5 layers
    n = np.minimum(n, 90)
    ax = [lo[i] + (np.arange(n[i]) + 0.5) * (hi[i] - lo[i]) / n[i] for i in range(3)]
    X = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
    d = (hi - lo) / n
    both = (inside(a, X, grow) & inside(b, X, grow)).reshape(n)
    area = max(both.any(i).sum() * d[(i + 1) % 3] * d[(i + 2) % 3] for i in range(3))
    deep = (inside(a, X, -TOUCH) & inside(b, X, -TOUCH)).sum() * d.prod()
    return float(area), float(deep)


def in_metal(q, S):
    """How many screws have metal around them: the hole itself plus one screw diameter from its centre."""
    X, out, d = np.array([s.at for s in S]), S[0].head, S[0].thread
    k = int(np.abs(out).argmax()); i, j = [a for a in range(3) if a != k]
    good = np.ones(len(X), bool)
    for t in np.linspace(0, 2 * math.pi, 12, endpoint=False):
        Y = X + out * 0.0006
        Y[:, i] += d * math.cos(t); Y[:, j] += d * math.sin(t)
        good &= inside(q, Y)
    flush = inside(q, X + out * 0.0004).all() and not inside(q, X - out * 0.0004).any()       # the part starts exactly at the motor's face
    return int(good.sum()), flush


def run(p=None, verbose=True):
    p = p or Params()
    B, off = parts_of(p)
    bad, bolted, groups = [], {}, {}
    for s in motor_screws(p):
        groups.setdefault((s.joint, s.into, s.through), []).append(s)
    row = {}
    for (j, motor, part), S in groups.items():
        q = next(q for q in B[S[0].body] if q.name == part)
        n, flush = in_metal(q, S)
        if n < len(S) or not flush:
            bad.append(f"{j}: {motor} {'turning face' if S[0].end == 'out' else 'housing'} -> {part}: {n}/{len(S)} screws in metal{'' if flush else ', faces do not meet'}")
        if S[0].end == "back":
            bolted.setdefault(S[0].body, set()).add(frozenset((motor, part)))
        if not motor.endswith("_R"):
            row.setdefault(j, []).append(f"{part} ({n}/{len(S)} x M{S[0].thread * 1000:.0f})")
    if verbose:
        for j, r in row.items():
            print(f"  {j:12s} {p.act[j].name}  held by {r[0]:36s} turns {r[1]}")
    for j, (pin, bearing) in SECOND_BEARING.items():
        mt = MOUNTS[j]
        a = next(q for q in B[mt.child] if q.name == pin); b = next(q for q in B[mt.body] if q.name == bearing)
        k = "xyz".index(a.axis)
        c = np.array(a.pos) + off[mt.child]
        through = min(c[k] + a.size[1] / 2, b.pos[k] + b.size[1] / 2) - max(c[k] - a.size[1] / 2, b.pos[k] - b.size[1] / 2)
        off_axis = np.linalg.norm(np.delete(c - np.array(b.pos), k))
        if through < 0.8 * b.size[1] or off_axis > 1e-6 or abs(a.size[0] - b.bore) > 1e-6:
            bad.append(f"{j}: {pin} is not held by {bearing} ({through * 1000:.1f} of {b.size[1] * 1000:.1f} mm, {off_axis * 1000:.1f} mm off its axis)")
        if verbose:
            print(f"  {j:12s} second bearing: {pin} runs {through * 1000:.1f} mm deep in {bearing}, {b.bore * 1000:.0f} x {b.size[0] * 1000:.0f} x {b.size[1] * 1000:.0f} mm")
    pads, pressed = ({frozenset(x) for x in v} for v in (STRAPPED, PRESSED))
    screwed = {frozenset(k): v for k, v in SCREWED.items()}
    known = {q.name for v in B.values() for q in v}
    bad += [f"params.py names a part that does not exist: {n}" for v in (*ONE_PIECE.values(), *SCREWED, *PRESSED, *STRAPPED) for n in v if n not in known]
    for body, parts in B.items():
        parts = [q for q in parts if q.name != "extra_mass"]
        near = {q.name: {q.name} for q in parts}
        for i, a in enumerate(parts):
            for b in parts[i + 1:]:
                ab = frozenset((a.name, b.name))
                soft, solid = ab in pads, any(a.name in x and b.name in x for x in ONE_PIECE.values())
                area, deep = meet(a, b, (PADS if soft else TOUCH) / 2)
                if deep > OVERLAP and not solid:
                    bad.append(f"{body}: {a.name} and {b.name} overlap by {deep * 1e9:.0f} mm3")
                n, thread, *_ = screwed.get(ab, (0, 0))
                need = n * (2.2 * thread) ** 2                          # each screw head needs a patch about 2.2 threads wide
                if n and area < need:
                    bad.append(f"{body}: {a.name} and {b.name} meet over {area * 1e6:.0f} mm2, too little for {n} x M{thread * 1000:.0f}")
                fit = ab in pressed and abs(a.bore - b.size[0]) < 1e-6 and np.allclose(np.delete(a.pos, "xyz".index(a.axis)), np.delete(b.pos, "xyz".index(b.axis)))
                if n and area >= need or solid and area > WELD or soft and area > WELD or fit or ab in bolted.get(body, ()):
                    near[a.name].add(b.name); near[b.name].add(a.name)
        seen, todo = set(), [parts[0].name]
        while todo:
            x = todo.pop()
            if x not in seen:
                seen.add(x); todo += near[x]
        loose = [q.name for q in parts if q.name not in seen]
        if loose:
            bad.append(f"{body}: not attached to {parts[0].name}: {', '.join(loose)}")
        if verbose:
            print(f"  {body:9s} {len(parts):2d} parts, {'one piece' if not loose else 'LOOSE: ' + ', '.join(loose)}")
    print("connected:", "every part is attached and every motor is bolted at both ends" if not bad else f"{len(bad)} problems")
    for b in bad:
        print("   ", b)
    return bad


if __name__ == "__main__":
    sys.exit(1 if run() else 0)
