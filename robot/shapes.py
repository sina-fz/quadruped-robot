"""Simple questions about parts, answered with points: is this point in the metal? Used by the checks and by screws.py.

Only the small motors in the hand are tilted (rot); everything else is a box or cylinder along x, y or z."""
from dataclasses import replace
import numpy as np


def reach(q):
    """Half size of a part along x, y, z."""
    if q.rot:
        return np.abs(np.array(q.rot).reshape(3, 3)).T @ np.array(q.size) / 2
    if q.shape == "box":
        return np.array(q.size) / 2
    return np.array([q.size[1] / 2 if c == q.axis else q.size[0] / 2 for c in "xyz"])


def cut_away(q, X, grow):
    gone = np.zeros(len(X), bool)
    for axis, at, *size in q.cuts:                                    # a drilled hole (keep: the core that stays, for a groove) or a milled box
        D = X - np.array(at)
        if axis == "box":
            gone |= (np.abs(D) < np.array(size[0]) / 2 - grow).all(1)
            continue
        dia, long, keep = size
        k = "xyz".index(axis); r = np.linalg.norm(np.delete(D, k, 1), axis=1)
        gone |= (np.abs(D[:, k]) < long / 2 - grow) & (r < dia / 2 - grow) & (r >= keep / 2 + (grow if keep else 0))
    return gone


def inside(q, X, grow=0.0):
    """Which points X are in the material of part q (made `grow` thicker on every side)."""
    D = X - np.array(q.pos)
    if q.rot:
        D = D @ np.array(q.rot).reshape(3, 3).T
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
    ok = (np.abs(D[:, k]) <= q.size[1] / 2 + grow) & (r <= q.size[0] / 2 + grow) & (r >= q.bore / 2 - grow)
    if q.cap:                                                         # a motor: behind its screw plane only the narrower cover is left
        dia, long, end = q.cap
        ok &= (r <= dia / 2 + grow) | (D[:, k] * end <= q.size[1] / 2 - long + grow)
    return ok & ~cut_away(q, X, grow)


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


def shift(q, d):
    """The same part somewhere else."""
    d = np.asarray(d, float)
    return replace(q, pos=tuple(np.array(q.pos) + d), cuts=tuple((a, tuple(np.array(c) + d), *size) for a, c, *size in q.cuts))
