"""Is every part really attached to something? This check fails if a part floats.

1. Every body must hold together: its parts are cut or welded as one, screwed, pressed or strapped to each other, as listed
   in params.py, and each of those joints has a real contact area. Touching by chance does not count.
2. Every motor must be bolted at both ends: all its screw holes must land in the metal of the part that holds it,
   and in the metal of the part that it turns.
3. Every screw must have metal around it, and at least one diameter of thread in use, or all that the motor has.
4. Joints with a second bearing: the pin must sit in the bearing, on its axis, and fit its hole.
5. The finger motors and their board must sit inside the palm.
6. Nothing on the turning side may touch the motor's still ring, and nothing may stand where a motor's plug goes.
"""
import sys
import numpy as np
from params import Params, MOTOR_FACES, MOUNTS, ONE_PIECE, PRESSED, SCREWED, SECOND_BEARING, STRAPPED, hand_parts, piece_of
from screws import around, motor_screws, parts_of, plate_screws, right
from shapes import inside, pieces, reach

TOUCH = 0.0002          # m, parts closer than this count as touching
PADS = 0.0020           # m, batteries and boards sit on foam pads
WELD = 60e-6            # m^2, smallest contact between shapes that are one part
OVERLAP = 60e-9         # m^3


def meet(a, b, grow):
    r = np.array([_meet(x, y, grow) for x in pieces(a) for y in pieces(b)])
    return r[:, 0].max(), r[:, 1].sum()


def _meet(a, b, grow, step=0.001):
    """(contact area, overlap volume) of two parts of one body."""
    lo = np.maximum(np.array(a.pos) - reach(a), np.array(b.pos) - reach(b)) - grow
    hi = np.minimum(np.array(a.pos) + reach(a), np.array(b.pos) + reach(b)) + grow
    if (hi <= lo).any():
        return 0.0, 0.0
    n = np.minimum(np.maximum(np.ceil((hi - lo) / step).astype(int), 5), 90)          # thin gaps get at least 5 layers
    ax = [lo[i] + (np.arange(n[i]) + 0.5) * (hi[i] - lo[i]) / n[i] for i in range(3)]
    X = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
    d = (hi - lo) / n
    both = (inside(a, X, grow) & inside(b, X, grow)).reshape(n)
    area = max(both.any(i).sum() * d[(i + 1) % 3] * d[(i + 2) % 3] for i in range(3))
    deep = (inside(a, X, -TOUCH) & inside(b, X, -TOUCH)).sum() * d.prod()
    return float(area), float(deep)


def in_metal(shapes, s, out, edge, deep=.0006):
    """Is there metal around one screw, `edge` diameters from its centre?"""
    X = around([s.at + out * deep], out, edge * s.thread, 12)
    return np.any([inside(q, X) for q in shapes], 0).all()


def in_palm(p, need=0.001):
    """Do the seven finger motors and the circuit board sit inside the palm? Every corner must be at least 1 mm under its surface."""
    from itertools import product
    from scipy.spatial import ConvexHull
    from skin import covers
    side = ConvexHull(next(c for c in covers(p)["hand"] if c.name == "palm").v).equations
    bad, least = [], 9.0
    for q in hand_parts(p):
        R = np.array(q.rot).reshape(3, 3) if q.rot else np.eye(3)
        C = np.array([np.array(s) * np.array(q.size) / 2 for s in product((-1, 1), repeat=3)]) @ R + q.pos
        deep = -float((side[:, :3] @ C.T + side[:, 3:]).max()); least = min(least, deep)
        if deep < need:
            bad.append(f"hand: {q.name} comes within {deep * 1000:.1f} mm of the palm's surface")
    return bad, least


def run(p=None, verbose=True):
    p = p or Params()
    B, off = parts_of(p)
    bad, bolted, groups = [], {}, {}
    piece = lambda body, name: [q for q in B[body] if piece_of(q.name) == piece_of(name)]
    for s in motor_screws(p) + plate_screws(p):
        groups.setdefault((s.joint, s.end, s.into, s.through), []).append(s)
    row = {}
    for (j, end, into, through), S in groups.items():
        s = S[0]
        q = next(q for q in B[s.body] if q.name == through)
        n = sum(in_metal(piece(s.body, through), x, x.head, 1.0) for x in S)
        label = f"{j}: {into} -> {through}"
        if n < len(S):
            bad.append(f"{label}: only {n} of {len(S)} screws have metal around them")
        if not end and into != "hand" and not s.nut and sum(in_metal(piece(s.body, into), x, -x.head, 0.8) for x in S) < len(S):
            bad.append(f"{label}: threads run out of the metal")
        offered = MOTOR_FACES[p.act[j].name]["deep"][end == "out"] if end else 1.0
        if min(x.grip for x in S) < 0.99 * min(s.thread, offered):
            bad.append(f"{label}: only {min(x.grip for x in S) * 1000:.1f} mm of thread in use")
        if end:
            X = np.array([x.at for x in S])
            if not inside(q, X + s.head * .0004 + 0).any() or inside(q, X - s.head * .0004).any():
                bad.append(f"{label}: faces do not meet")
            if end == "back":
                bolted.setdefault(s.body, set()).add(frozenset((into, through)))
            if not into.endswith("_R"):
                row.setdefault(j, []).append(f"{piece_of(through)} ({n}/{len(S)} x M{s.thread * 1000:.0f}x{s.length * 1000:.0f})")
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
    for j, mt in MOUNTS.items():
        ring = MOTOR_FACES[p.act[j].name]["still"]
        mo = next(q for q in B[mt.body] if q.name == mt.motor)
        k = "xyz".index(mo.axis); e = np.zeros(3); e[k] = mt.sign
        if ring:
            c = np.array(mo.pos) + e * mo.size[1] / 2 - off[mt.child]
            X = np.concatenate([around([c + e * h], e, r / 2, 90) for r in np.linspace(*ring, 5) for h in (.0002, .0007)])
            bad += [f"{j}: {q.name} rubs on the still ring of the motor" for q in B[mt.child] if inside(q, X).any()]
    pads, pressed = ({frozenset(x) for x in v} for v in (STRAPPED, PRESSED))
    screwed = {frozenset(f(x) for x in k): v for k, v in SCREWED.items() for f in ((lambda x: x), right)}
    known = {q.name for v in B.values() for q in v}
    bad += [f"params.py names a part that does not exist: {n}" for v in (*ONE_PIECE.values(), *screwed, *PRESSED, *STRAPPED) for n in v if n not in known]
    for body, parts in B.items():
        parts = [q for q in parts if q.name != "extra_mass"]
        near = {q.name: {q.name} for q in parts}
        for i, a in enumerate(parts):
            for b in parts[i + 1:]:
                ab = frozenset((a.name, b.name))
                soft, solid = ab in pads, piece_of(a.name) == piece_of(b.name)
                area, deep = meet(a, b, (PADS if soft else TOUCH) / 2)
                if a.name == b.name.replace("_plug", "_motor"):
                    near[a.name].add(b.name); near[b.name].add(a.name)
                    continue
                if deep > OVERLAP and not solid:
                    bad.append(f"{body}: {a.name} and {b.name} overlap by {deep * 1e9:.0f} mm3")
                f = screwed.get(ab)
                need = f.n * (2 * f.thread) ** 2 if f else 0            # each screw needs a patch about 2 threads wide
                if f and area < need:
                    bad.append(f"{body}: {a.name} and {b.name} meet over {area * 1e6:.0f} mm2, too little for {f.n} x M{f.thread * 1000:.0f}")
                fit = ab in pressed and abs(a.bore - b.size[0]) < 1e-6 and np.allclose(np.delete(a.pos, "xyz".index(a.axis)), np.delete(b.pos, "xyz".index(b.axis)))
                if f and area >= need or solid and area > WELD or soft and area > WELD or fit or ab in bolted.get(body, ()):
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
            n = len({piece_of(q.name) for q in parts if q.kind != "plug"})
            print(f"  {body:9s} {n:2d} parts, {'all attached' if not loose else 'LOOSE: ' + ', '.join(loose)}")
    b, least = in_palm(p); bad += b
    if verbose:
        print(f"  the palm  {len(hand_parts(p))} parts inside: 7 finger motors and their board, at least {least * 1000:.1f} mm under the surface")
    print("connected:", "every part is attached and every motor is bolted at both ends" if not bad else f"{len(bad)} problems")
    for b in bad:
        print("   ", b)
    return bad


if __name__ == "__main__":
    sys.exit(1 if run() else 0)
