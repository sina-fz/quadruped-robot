"""The look of the robot: smooth covers, tyres, a head and fingers, all made from the numbers in params.py.
The bare metal is not decoration: metalwork() draws the brackets, bearings and screws exactly as params.py and screws.py list them.

The physics does not use these shapes. It keeps using the simple boxes and cylinders from params.py, which are hidden when
the covers are shown. Each cover is a loft: rounded cross-sections stacked along a limb, like slices of bread.
Covers are written for the LEFT side; the right side is the mirror image.
"""
import math, struct
from dataclasses import dataclass
import numpy as np
from scipy.interpolate import PchipInterpolator
from params import HAND_BOARD, SERVO, Params, hand_parts
from screws import motor_screws, parts_of, plate_screws

DENSITY = 1150.0      # kg/m^3, printed nylon with carbon fibre
MATERIALS = {         # name: (rgba, extra attributes)
    "white": (".90 .91 .92 1", 'specular=".5" shininess=".6" roughness=".38" metallic="0"'),
    "dark": (".075 .08 .09 1", 'specular=".4" shininess=".4" roughness=".5" metallic=".2"'),
    "metal": (".34 .36 .39 1", 'specular=".6" shininess=".6" roughness=".42" metallic=".6"'),
    "alu": (".60 .62 .65 1", 'specular=".5" shininess=".5" roughness=".40" metallic=".5"'),
    "rubber": (".035 .035 .038 1", 'specular=".1" shininess=".1" roughness=".9" metallic="0"'),
    "visor": (".015 .017 .022 1", 'specular=".9" shininess=".95" roughness=".12" metallic="0"'),
    "accent": (".96 .40 .07 1", 'specular=".4" shininess=".5" roughness=".45" metallic="0"'),
    "glow": (".55 .93 1 1", 'emission="1" roughness=".5" metallic="0"'),
    "servo": (".80 .13 .13 1", 'specular=".4" shininess=".4" roughness=".5" metallic="0"'),
    "board": (".06 .42 .24 1", 'specular=".3" shininess=".3" roughness=".6" metallic="0"'),
    "smoke": (".24 .27 .32 .52", 'specular=".6" shininess=".7" roughness=".25" metallic="0"'),
    "ghost": (".70 .76 .84 .13", 'specular=".2" shininess=".3" roughness=".6" metallic="0"'),              # the covers and brackets in the see-through view
}


# Joints of each finger in the maker's jointed model, mm, from the base to the tip, and how thick each piece is, m. The thumb is folded across the palm.
FINGERS = {
    "index": (((-30.6, -3.0, 105.4), (-32.8, -3.6, 148.4), (-34.0, -4.4, 170.3), (-34.8, -5.0, 190.6)), (.0088, .0080, .0070)),
    "middle": (((-7.5, -2.0, 106.0), (-7.5, -2.6, 149.0), (-7.5, -3.4, 171.0), (-7.5, -4.0, 190.9)), (.0084, .0078, .0070)),
    "ring": (((15.6, -3.0, 105.4), (17.8, -3.6, 148.4), (19.0, -4.4, 170.3), (19.8, -5.0, 190.6)), (.0088, .0080, .0070)),
    "little": (((38.8, -5.0, 92.4), (42.8, -6.4, 135.2), (45.2, -7.2, 157.0), (46.2, -8.0, 176.0)), (.0086, .0078, .0068)),
    "thumb": (((-30.0, -14.0, 25.4), (-47.9, -11.0, 28.5), (-54.8, -15.5, 63.4), (-27.2, -24.0, 66.0), (-9.5, -25.5, 50.0)), (.0095, .0090, .0085, .0078)),
}

# The thumb of the same model when it is open, and when the hand is closed around something. Fingers: how far each joint then curls, degrees.
THUMB = {"open": ((-28.1, -14.5, 25.4), (-39.2, -31.6, 25.3), (-50.9, -62.2, 40.0), (-58.2, -87.2, 54.9), (-66.4, -114.3, 70.7)),
         "closed": ((-28.1, -14.5, 25.4), (-29.4, -34.5, 21.8), (-17.3, -63.5, 39.4), (-1.4, -74.2, 62.4), (16.9, -70.2, 88.8))}
CURL = (70, 65, 40)


@dataclass
class Cover:
    name: str
    mat: str
    v: np.ndarray
    f: np.ndarray
    weigh: float = 0.0       # share of the surface that would be real printed plastic, used when Params.cover_wall > 0

    def area(self):
        a, b, c = (self.v[self.f[:, i]] for i in range(3))
        return float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)

    def stl(self):
        a, b, c = (self.v[self.f[:, i]].astype("<f4") for i in range(3))
        rec = np.zeros(len(self.f), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        rec["v"] = np.stack([a, b, c], 1)
        return b"\0" * 80 + struct.pack("<I", len(self.f)) + rec.tobytes()


# ---- shape helpers ------------------------------------------------------------------------------------------------
def _grid(P, close_u=True, ends=True):
    """Triangles for a grid of points P[ring, around]. ends: close the first and last ring with a fan."""
    n, k = P.shape[:2]
    v = P.reshape(-1, 3)
    f = []
    for i in range(n - 1):
        for j in range(k if close_u else k - 1):
            a, b = i * k + j, i * k + (j + 1) % k
            f += [(a, b, b + k), (a, b + k, a + k)]
    if ends:
        c0, c1 = len(v), len(v) + 1
        v = np.vstack([v, P[0].mean(0), P[-1].mean(0)])
        for j in range(k):
            f += [(c0, (j + 1) % k, j), (c1, (n - 1) * k + j, (n - 1) * k + (j + 1) % k)]
    v, f = np.asarray(v, float), np.asarray(f, int)
    vol = np.einsum("ij,ij->", v[f[:, 0]], np.cross(v[f[:, 1]], v[f[:, 2]]))
    return v, (f if vol > 0 else f[:, ::-1])


def loft(axis, stations, caps=(0.012, 0.012), n=3.0, k=44, rings=22):
    """Stack rounded rectangles along an axis. stations: (position, centre1, centre2, half1, half2)."""
    S = np.array(stations, float)
    S = S[np.argsort(S[:, 0])]
    f = PchipInterpolator(S[:, 0], S[:, 1:])
    s0, s1 = S[0, 0], S[-1, 0]
    q = 1 - np.sin(np.linspace(0, math.pi / 2, 7))          # rounded ends
    lo = [(s0 + caps[0] * x, math.sqrt(max(0, 1 - x * x))) for x in q[:-1]]
    hi = [(s1 - caps[1] * x, math.sqrt(max(0, 1 - x * x))) for x in q[:-1]][::-1]
    mid = [(s, 1.0) for s in np.linspace(s0 + caps[0], s1 - caps[1], rings)]
    th = np.linspace(0, 2 * math.pi, k, endpoint=False)
    c, s = np.cos(th), np.sin(th)
    ux, uy = np.sign(c) * np.abs(c) ** (2 / n), np.sign(s) * np.abs(s) ** (2 / n)
    P = []
    for pos, scale in [(p, max(z, 0.05)) for p, z in lo] + mid + [(p, max(z, 0.05)) for p, z in hi]:
        c1, c2, a, b = f(np.clip(pos, s0, s1))
        r1 = max(a - min(caps) * (1 - scale) * 1.4, 0.2 * a) if scale < 1 else a       # keep flat ends on wide shapes
        r2 = max(b - min(caps) * (1 - scale) * 1.4, 0.2 * b) if scale < 1 else b
        P.append(np.stack([np.full(k, pos), c1 + r1 * ux, c2 + r2 * uy], 1))
    shrink = lambda R, k_: R.mean(0) + (R - R.mean(0)) * k_                # extra rings keep the flat ends looking flat
    P = [shrink(P[0], .3), shrink(P[0], .93)] + P + [shrink(P[-1], .93), shrink(P[-1], .3)]
    P = np.array(P)
    order = {"x": (0, 1, 2), "y": (1, 0, 2), "z": (1, 2, 0)}[axis]       # y: (centre x, centre z); z: (centre x, centre y)
    return _grid(P[:, :, order])


def lathe(axis, centre, profile, k=56, bumps=None):
    """Spin a profile of (radius, position along the axis) around an axis. bumps(angle, radius, pos) -> radius change."""
    th = np.linspace(0, 2 * math.pi, k, endpoint=False)
    P = []
    for r, h in profile:
        rr = r + (np.array([bumps(t, r, h) for t in th]) if bumps else 0)
        P.append(np.stack([rr * np.cos(th), rr * np.sin(th), np.full(k, h)], 1))
    order = {"x": (2, 0, 1), "y": (0, 2, 1), "z": (0, 1, 2)}[axis]
    v, f = _grid(np.array(P)[:, :, order])
    return v + np.array(centre), f


def drum(axis, centre, r, half, bevel=0.005, **kw):
    t = np.linspace(0, math.pi / 2, 5)
    side = [(r - bevel + bevel * math.sin(a), -half + bevel - bevel * math.cos(a)) for a in t]
    return lathe(axis, centre, [(r * 0.2, -half)] + side + [(x, -h) for x, h in side[::-1]] + [(r * 0.2, half)], **kw)


def ball(centre, radii, n=2.6, scale=1.0, patch=None, thick=0.0, k=44):
    """A rounded box. patch = (sweep0, sweep1, half_width) in degrees keeps only a band running from +x round to -z."""
    def pt(d, s):
        r = np.array(radii) * s
        return np.array(centre) + d * (np.abs(d / r) ** n).sum(-1, keepdims=True) ** (-1 / n)
    if patch is None:
        u = np.linspace(0.02, math.pi - 0.02, k // 2)[:, None]
        w = np.linspace(0, 2 * math.pi, k, endpoint=False)[None]
        d = np.stack([np.cos(u) * np.ones_like(w), np.sin(u) * np.cos(w), np.sin(u) * np.sin(w)], -1)
        return _grid(pt(d, scale))
    a0, a1, hw = np.radians(patch)
    t = np.linspace(0, 2 * math.pi, k, endpoint=False)
    sq = lambda x, e=0.45: np.sign(x) * np.abs(x) ** e
    rings = []
    for m, s in [(m, scale + thick) for m in np.linspace(0.02, 0.97, 14)] + [(1.0, scale + thick * 0.6), (1.0, 0.94), (0.5, 0.94), (0.02, 0.94)]:
        ph = (a0 + a1) / 2 + m * (a1 - a0) / 2 * sq(np.cos(t))
        be = m * hw * sq(np.sin(t))
        rings.append(pt(np.stack([np.cos(be) * np.cos(ph), np.sin(be), -np.cos(be) * np.sin(ph)], -1), s))
    return _grid(np.array(rings))


def rod(a, b, r0, r1=None, k=18):
    """A tapered finger segment with round ends."""
    a, b = np.array(a, float), np.array(b, float)
    r1 = r1 or r0
    L = np.linalg.norm(b - a); w = (b - a) / L
    u = np.cross(w, [1, 0, 0] if abs(w[0]) < 0.9 else [0, 1, 0]); u /= np.linalg.norm(u); q = np.cross(w, u)
    t = np.linspace(0.08, math.pi / 2, 5)
    prof = [(r0 * math.sin(x), -r0 * math.cos(x)) for x in t] + [(r1 * math.sin(x), L + r1 * math.cos(x)) for x in t[::-1]]
    th = np.linspace(0, 2 * math.pi, k, endpoint=False)
    P = np.array([[a + h * w + r * (math.cos(x) * u + math.sin(x) * q) for x in th] for r, h in prof])
    return _grid(P)


def sleeve(stations, slot, n=3.2, k=46, rings=26, ends=0.012):
    """The forearm: a curved shell around a slot that is open at the front (+x), like a pocketknife handle.
    stations: (z, back x, front x, outer y, inner y). slot: (back x, y on the arm side, y on the body side)."""
    S = np.array(sorted(stations), float)
    f = PchipInterpolator(S[:, 0], S[:, 1:])
    sx, sy1, sy0 = slot
    z0, z1 = S[0, 0], S[-1, 0]
    steps = [(k - 5) // 3] * 3
    steps[1] += k - 5 - sum(steps)
    cnt = [steps[0], 1, 1, steps[1], 1, 1, steps[2]]                      # same corner, same point number: inside, outside, every height

    def walk(p_):
        return np.vstack([p_[:1]] + [p_[q] + (p_[q + 1] - p_[q]) * np.arange(1, c_ + 1)[:, None] / c_ for q, c_ in enumerate(cnt)])
    out_dir = np.repeat([(0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1)], [cnt[0], 3, cnt[3] - 1, 3, cnt[6]], axis=0).astype(float)
    tt = np.linspace(0, 1, 7) ** 1.6
    zs = np.concatenate([z0 + ends * tt[:-1], np.linspace(z0 + ends, z1 - ends, rings), (z1 - ends * tt[:-1])[::-1]])
    P = []
    for z in zs:
        xb, xf, yo, yi = f(z)
        cx, cy, a, b = (xb + xf) / 2, (yo + yi) / 2, (xf - xb) / 2, (yo - yi) / 2
        t0 = math.asin(np.sign(sy1 - cy) * min(1, abs((sy1 - cy) / b)) ** (n / 2))
        knots = [t0] + [q * math.pi / 4 + e_ for q in (3, 5) for e_ in (-.05, 0, .05)] + [2 * math.pi - 0.62]
        t = walk(np.array(knots)[:, None])[:, 0]
        c, s = np.cos(t), np.sin(t)
        O = np.stack([cx + a * np.sign(c) * np.abs(c) ** (2 / n), cy + b * np.sign(s) * np.abs(s) ** (2 / n)], 1)
        lip = t > 1.5 * math.pi                                         # keep the front lip flat, out of the hand's way
        O[lip, 1] = np.minimum(O[lip, 1], sy0 - .0022)
        path = np.array([(O[0, 0] - .003, sy1), (sx + .003, sy1), (sx + .0009, sy1 - .0009), (sx, sy1 - .003), (sx, sy0 + .003), (sx + .0009, sy0 + .0009), (sx + .003, sy0), (O[-1, 0], sy0)])
        I = walk(path)
        w_ = .0022                                                      # the shell never cuts into the slot: at least 2.2 mm of wall
        cut = (O[:, 0] > sx - w_) & (O[:, 1] > sy0 - w_) & (O[:, 1] < sy1) & (np.arange(k) > cnt[0])
        O[cut] = I[cut] + w_ * out_dir[cut]
        e = min(1.0, min(z - z0, z1 - z) / ends)                       # rounded rims
        O = I + (O - I) * (0.35 + 0.65 * math.sqrt(max(0, 1 - (1 - e) ** 2)))
        P.append(np.column_stack([np.vstack([O, I[::-1]]), np.full(2 * k, z)]))
    P = np.array(P)
    v, f_ = _grid(P, ends=False)
    m, cap = 2 * k, []
    for r in (0, len(zs) - 1):
        for j in range(k - 1):
            q = [r * m + x for x in (j, j + 1, m - 2 - j, m - 1 - j)]
            cap += [(q[0], q[1], q[2]), (q[0], q[2], q[3])] if r else [(q[0], q[2], q[1]), (q[0], q[3], q[2])]
    cap = np.array(cap)
    if np.einsum("ij,ij->", v[f_[:, 0]], np.cross(v[f_[:, 1]], v[f_[:, 2]])) < 0:
        f_, cap = f_[:, ::-1], cap[:, ::-1]
    return v, np.vstack([f_, cap])


def merge(*parts):
    v, f, o = [], [], 0
    for a, b in parts:
        v.append(a); f.append(b + o); o += len(a)
    return np.vstack(v), np.vstack(f)


def washer(axis, centre, r_out, r_in, half, bevel=0.001, k=56):
    """A ring with a hole, or a disc if r_in is 0."""
    prof = [(r_in, -half), (r_out - bevel, -half), (r_out, -half + bevel), (r_out, half - bevel), (r_out - bevel, half), (r_in, half)]
    if not r_in:
        return lathe(axis, centre, [(r_out * .1, -half)] + prof[1:-1] + [(r_out * .1, half)], k=k)
    th = np.linspace(0, 2 * math.pi, k, endpoint=False)
    P = np.array([np.stack([r * np.cos(th), r * np.sin(th), np.full(k, h)], 1) for r, h in prof + prof[:1]])
    v, f = _grid(P[:, :, {"x": (2, 0, 1), "y": (0, 2, 1), "z": (0, 1, 2)}[axis]], ends=False)
    return v + np.array(centre), f


def brick(size, pos):
    """A metal block with slightly broken edges."""
    a, b, c_ = np.array(size) / 2
    e = min(0.0012, 0.25 * min(size))
    n = int(np.argmin(size))                                # stack the outline along the thin direction
    u, w = [i for i in range(3) if i != n]
    h, U, W = (a, b, c_)[n], (a, b, c_)[u], (a, b, c_)[w]
    r = min(0.005, 0.3 * min(U, W))
    t = np.concatenate([np.linspace(q, q + math.pi / 2, 5) for q in np.arange(4) * math.pi / 2])
    cx, cy = np.repeat([1, -1, -1, 1], 5), np.repeat([1, 1, -1, -1], 5)
    P = np.zeros((4, 20, 3))
    for i, (z, g) in enumerate(((-h, e), (-h + e, 0), (h - e, 0), (h, e))):
        P[i, :, n] = z
        P[i, :, u] = cx * (U - r) + (r - g) * np.cos(t); P[i, :, w] = cy * (W - r) + (r - g) * np.sin(t)
    v, f = _grid(P)
    return v + np.array(pos), f


# ---- the robot ----------------------------------------------------------------------------------------------------
INSIDE = ("front_plate", "neck", "head_back", "shoulder_yoke", "yoke_back", "yoke_front", "rear_web", "rear_web_rim", "front_web", "front_web_rim",
          *(f"shell_{h}_{x}" for h in ("back", "front") for x in ("plate", "L", "R")))      # covered from every side


def metalwork(p):
    """body -> brackets, bearings and screw heads, straight from the parts list."""
    B, _ = parts_of(p)
    M, S = {k: [] for k in B}, {k: [] for k in B}
    for body, parts in B.items():
        for q in parts:
            if q.kind == "structure" and q.name not in INSIDE:
                M[body].append(brick(q.size, q.pos) if q.shape == "box" else washer(q.axis, q.pos, q.size[0] / 2, q.bore / 2, q.size[1] / 2))
    for s in motor_screws(p) + plate_screws(p):
        q = next(x for x in B[s.body] if x.name == s.through)
        if q.name in INSIDE or q.wall:                      # heads inside a tube cannot be seen
            continue
        k = int(np.abs(s.head).argmax())
        at = s.at.copy(); at[k] += s.head[k] * (s.seat + (-.2 if s.cone else .5) * s.thread)          # a socket head is as high as the screw is thick
        S[s.body].append(washer("xyz"[k], at, .85 * s.thread, .35 * s.thread, (.28 if s.cone else .5) * s.thread, bevel=.0003, k=12))
    return {b: ([Cover("metalwork", "alu", *merge(*M[b]))] if M[b] else []) + ([Cover("screws", "dark", *merge(*S[b]))] if S[b] else []) for b in B}


def _wheel(p, y_out):
    """Tyre with tread, plus a slotted hub. y_out: +1 if the outside face points away from the body."""
    R, w = p.wheel_r, p.wheel_w / 2

    def tread(t, r, h):
        if r < R - 0.004:
            return 0.0
        lug = (t * 30 / (2 * math.pi) + (0.25 if h > 0 else 0) + abs(h) * 14) % 1
        return -0.0035 if lug < 0.24 or abs(h) < 0.0016 else 0.0
    prof = [(0.060, -w + .004), (0.064, -w), (R - .012, -w), (R - .004, -w + .003), (R, -w + .008), (R, -.004), (R, -.001), (R, .001),
            (R, .004), (R, w - .008), (R - .004, w - .003), (R - .012, w), (0.064, w), (0.060, w - .004)]
    tyre = lathe("y", (0, 0, 0), prof, k=240, bumps=tread)
    h = w * y_out
    s = lambda d: h + d * y_out
    hub = lathe("y", (0, 0, 0), [(.010, s(-.012)), (.060, s(-.012)), (.0625, s(-.004)), (.0625, s(.0005)), (.058, s(.003)), (.020, s(.0055)), (.004, s(.006))])
    ring = lathe("y", (0, 0, 0), [(.0585, s(-.003)), (.0660, s(-.003)), (.0660, s(.0012)), (.0640, s(.0022)), (.0600, s(.0022)), (.0585, s(-.001))])
    slots = []
    for i in range(20):
        a = 2 * math.pi * i / 20
        q = lambda r, d: (r * math.cos(a), s(d), r * math.sin(a))
        slots.append(rod(q(.030, .0036), q(.051, .0024), .0021, k=8))
    return [Cover("tyre", "rubber", *tyre), Cover("hub", "dark", *hub), Cover("hub_ring", "accent", *ring), Cover("hub_ribs", "metal", *merge(*slots))]


def _hand(p):
    """The Aero Hand Open at its real size: outline, finger joints and the folded thumb follow the maker's CAD and jointed model, drawn with simple
    shapes of our own. The palm is drawn see-through on purpose, so you can see the seven motors and the cables that pull the fingers."""
    at = lambda u: np.array([p.hand_fx - u[0] / 1000, p.hand_flange_y + u[1] / 1000, -p.hand_adapter - u[2] / 1000])      # maker's frame: across, back of the hand, up to the fingertips
    out = []
    for z, x0, x1, y0, y1 in ((0, -40.5, 39.5, -26.9, 25.8), (20, -46.3, 44.4, -26.9, 25.6), (40, -46.9, 46.5, -26.1, 25), (60, -45.5, 47.3, -23.1, 23.5), (80, -43.4, 47.6, -19.6, 22.6), (95, -40.5, 41.9, -14.1, 21.1), (107, -38, 24, -8, 14)):
        c = at(((x0 + x1) / 2, (y0 + y1) / 2, z))
        out.append((c[2], c[0], c[1], (x1 - x0) / 2000, (y1 - y0) / 2000))
    palm = loft("z", out, caps=(.006, .003), n=8, rings=14)
    # Motors, board and cables.
    parts = {q.name: q for q in hand_parts(p)}
    box, spools, cables = [], [], []
    for n, q in parts.items():
        if n == "hand_board":
            continue
        R = np.array(q.rot).reshape(3, 3)
        put = lambda size, c: (brick(size, (0, 0, 0))[0] @ R + np.array(q.pos) + np.array(c) @ R, brick(size, (0, 0, 0))[1])
        box += [put(q.size, (0, 0, 0)), put((q.size[0] - .001, SERVO["ears"], .0016), (0, 0, .0065))]
        a = np.array(q.pos) + np.array((0, SERVO["shaft"], q.size[2] / 2 - .0005)) @ R
        spools.append(rod(a, a + R[2] * .0045, SERVO["spool"] / 2 * .8, k=14))
        parts[n] = a + R[2] * .004
    for n in FINGERS:
        if f"servo_{n}" in parts:
            cables.append(rod(parts[f"servo_{n}"], at(FINGERS[n][0][0]), .0008, k=8))
    for n, u in (("servo_thumb_1", 1), ("servo_thumb_2", 1), ("servo_thumb_swing", 0)):
        cables.append(rod(parts[n], at(FINGERS["thumb"][0][u]), .0008, k=8))
    return [Cover("hand_motors", "servo", *merge(*box)), Cover("spools", "alu", *merge(*spools)),
            Cover("tendons", "accent", *merge(*cables)), Cover("hand_circuit", "board", *brick(HAND_BOARD[1], parts["hand_board"].pos)), Cover("palm", "smoke", *palm)]


def finger_covers():
    """One shape per finger piece, hanging down from its own joint."""
    res = {}
    for n, (pts, r) in FINGERS.items():
        X = np.array(pts) / 1000
        for j in range(len(X) - 1):
            res[f"{n}_{j}"] = Cover(f"{n}_{j}", "accent" if j == len(X) - 2 else "metal", *rod((0, 0, 0), (0, 0, -np.linalg.norm(X[j + 1] - X[j])), r[j], r[j] * .94))
    return res


def finger_pose(p, x):
    """Where every finger piece is, in the hand's frame: piece -> (joint, quaternion). x: 0 = folded away, 1 = open, 2 = closed.
    This is only drawn. The physics keeps the hand as one block, so nothing here grips or pushes."""
    flip = np.array([-1, 1, -1.0]); res = {}
    unit = lambda v: v / np.linalg.norm(v, axis=-1, keepdims=True)
    dirs = lambda pts: unit(np.diff(np.array(pts, float), axis=0)) * flip
    for n, (pts, r) in FINGERS.items():
        X = np.array(pts, float) * flip / 1000; long = np.linalg.norm(np.diff(X, axis=0), axis=1); D = dirs(pts)
        if n == "thumb":
            a, b = (D, dirs(THUMB["open"])) if x < 1 else (dirs(THUMB["open"]), dirs(THUMB["closed"]))
            f = x if x < 1 else x - 1
            D = unit(a * (1 - f) + b * f)
        else:
            t = np.radians(np.cumsum(CURL)) * max(0.0, x - 1); c, s = np.cos(t), np.sin(t)
            D = np.stack([D[:, 0], D[:, 1] * c + D[:, 2] * s, -D[:, 1] * s + D[:, 2] * c], 1)            # turns about the hand's width, towards the palm side
        at = np.array([p.hand_fx, p.hand_flange_y, -p.hand_adapter]) + X[0]
        for j, (d, l) in enumerate(zip(D, long)):
            q = np.array([1 - d[2], d[1], -d[0], 0.0])                                                      # the shortest turn from straight down to d
            res[f"{n}_{j}"] = (at, q / np.linalg.norm(q)); at = at + d * l
    return res


def pose_fingers(m, p, x):
    """Move the drawn fingers of both hands in a model that was loaded with look=True."""
    for n, (at, q) in finger_pose(p, x).items():
        for s, sy in (("L", 1), ("R", -1)):
            b = m.body(f"{n}_{s}").id
            m.body_pos[b] = at * (1, sy, 1); m.body_quat[b] = q * (1, sy, 1, sy)


def covers(p=Params()):
    """body name -> covers in that body's own frame (left side)."""
    a, tl = p.act, p.trunk
    out = {}
    B = {q.name: q for v in parts_of(p)[0].values() for q in v}

    def mot(name, part):
        """A motor as it really is: a wide body with a trim ring, and a narrower cover on the rear."""
        q, k = B[part], "xyz".index(B[part].axis)
        cap, long, end = q.cap or (q.size[0], 0.0, 1)
        half, body = q.size[1] / 2, q.size[1] - long
        at = lambda d: [x + (d if i == k else 0) for i, x in enumerate(q.pos)]
        shapes = [drum(q.axis, at(-end * long / 2), q.size[0] / 2 + .0005, body / 2),
                  lathe(q.axis, at(-end * long / 2), [(q.size[0] * .15, -body / 2 + .002)] + [(q.size[0] / 2 + .0007, h) for h in (-.004, .004)] + [(q.size[0] * .15, body / 2 - .002)])]
        if q.cap:
            shapes.append(drum(q.axis, at(end * (half - long / 2 - .001)), cap / 2 + .0002, long / 2 + .001, bevel=.002))
        return Cover(name, "dark", *merge(*shapes))

    # Body. When the robot stands, +x is up and -z is the chest.
    out["trunk"] = [
        Cover("torso", "white", *loft("x", [(.066, 0, .010, .066, .056), (.11, 0, .010, .070, .061), (tl * .45, 0, .008, .073, .064), (tl * .70, 0, .005, .0755, .067),
                                            (tl - .078, 0, .003, .080, .067), (tl - .055, 0, .003, .097, .067), (tl + .015, 0, .003, .0985, .064), (tl + .050, 0, .005, .0850, .063), (tl + .071, 0, .006, .0720, .059)],
                                      caps=(.006, .011), n=3.4, k=60, rings=40)),
        Cover("chest", "visor", *loft("x", [(.090, 0, -.050, .040, .0085), (tl * .6, 0, -.055, .046, .0105), (tl - .03, 0, -.057, .060, .0100)], caps=(.012, .012), n=3.5, rings=14)),
        Cover("chest_light", "glow", *loft("y", [(-.030, tl - .062, -.0668, .0024, .0014), (.030, tl - .062, -.0668, .0024, .0014)], caps=(.002, .002), rings=4)),
        Cover("spine", "dark", *loft("x", [(.080, 0, .068, .020, .006), (tl * .6, 0, .0695, .026, .006), (tl - .02, 0, .0665, .030, .006)], caps=(.010, .010), rings=12)),
        Cover("tail", "white", *loft("x", [(-.120, 0, .066, .060, .0080), (-.0635, 0, .066, .062, .0080)], caps=(.010, .004), n=3.5, rings=6), 1.0),
        Cover("pelvis", "white", *loft("x", [(-.1325, 0, .004, .1165, .0640), (-.068, 0, .004, .1165, .0645)], caps=(.014, .006), n=6, k=60, rings=12), 1.0),
        Cover("tail_light", "accent", *loft("y", [(-.045, -.1322, .004, .0018, .0035), (.045, -.1322, .004, .0018, .0035)], caps=(.003, .003), rings=4)),
        Cover("neck", "dark", *drum("x", (tl + .062, 0, .013), .034, .020)),
    ]
    c, r = (tl + .113, 0, .014), (.053, .064, .050)
    out["trunk"] += [Cover("head", "white", *ball(c, r, n=3.0), 1.0), Cover("visor", "visor", *ball(c, r, n=3.0, patch=(-32, 118, 50), thick=.022))]
    eye = lambda ph, y: ball(c, r, n=3.0, scale=1.0, patch=(ph - 13, ph + 13, 6.5), thick=.036)[0] + np.array([0, y, 0])
    fe = ball(c, r, n=3.0, patch=(-13, 13, 6.5), thick=.036)[1]
    out["trunk"].append(Cover("eyes", "glow", *merge(*[(eye(ph, y), fe) for ph in (0, 90) for y in (-.019, .019)])))

    # Leg. Everything is outboard of the thigh plate so the upright leg clears the hip motor.
    out["hip"] = [mot("hip_motor", "hip_pitch_motor")]
    T = p.thigh
    out["thigh"] = [
        Cover("thigh_cover", "white", *loft("z", [(-T - .031, 0, .0470, .0330, .0150), (-T, -.006, .0470, .0430, .0160), (-T + .075, -.006, .0440, .0400, .0190), (-T * .5, -.004, .0405, .0450, .0235),
                                                  (-.090, 0, .0430, .0540, .0205), (-.066, 0, .0472, .0575, .0163), (0, 0, .0475, .0600, .0160), (.058, 0, .0475, .0470, .0145)], caps=(.016, .016), n=2.8, k=52, rings=34), 1.0),
        Cover("hip_cap", "dark", *drum("y", (0, .0635, 0), .030, .0022, bevel=.0018)), Cover("hip_ring", "accent", *drum("y", (0, .0628, 0), .034, .0018, bevel=.0012)),
        Cover("knee_cap", "dark", *drum("y", (-.004, .0630, -T), .026, .0022, bevel=.0018)),
        mot("knee_motor_v", "knee_motor")]
    S = p.shank
    out["shank"] = [
        Cover("shank_cover", "white", *loft("z", [(-S - .030, 0, -.004, .026, .0200), (-S + .055, 0, -.005, .0275, .0200), (-S * .5, -.004, -.008, .0360, .0250), (-.110, -.004, -.0085, .0400, .0310),
                                                  (-.0635, 0, -.0070, .0380, .0310)], caps=(.018, .008), n=2.8, rings=26), 1.0),
        mot("hub_motor_v", "rear_hub_motor")]
    out["rwheel"] = _wheel(p, +1)

    # Arm
    ys = p.y_arm - .154
    face = B["arm_plate"].pos[0] - B["arm_plate"].size[0] / 2        # the turning plate starts here, so the fixed cap stops just before it
    out["shoulder"] = [
        Cover("shoulder_cap", "white", *lathe("x", (0, ys, 0), [(.010, -.0385), (.040, -.0375), (.051, -.032), (.0560, -.022), (.0575, -.006), (.0575, .006), (.0570, face - .006), (.0550, face - .003), (.0200, face - .0028)]), 1.0)]
    zy = B["arm_yaw_motor"].pos[2]
    out["shroll"] = [mot("yaw_motor_v", "arm_yaw_motor"),
                     Cover("shoulder_dot", "accent", *drum("x", (face + .0085, 0, .004), .0225, .0012, bevel=.0008))]
    U = p.upper
    out["upper"] = [
        Cover("upper_cover", "white", *loft("z", [(-U + .0575, 0, 0, .0370, .0275), (-U + .090, 0, 0, .0355, .0290), (-.140, 0, 0, .0400, .0360), (zy - a["arm_yaw"].length / 2 - .0015, 0, 0, .0420, .0400)], caps=(.005, .008), n=2.7, rings=18), 1.0),
        mot("elbow_motor_v", "elbow_motor")]

    # Forearm: a pocketknife handle. The hand lies in the slot beside the arm and swings out through the open front edge.
    F = p.fore
    top = -F + p.hand_adapter + p.hand_len                      # top of the folded hand
    back, cheek, side = B["tray_back"], B["tray_cheek"], B["tray_side"]
    slot = (back.pos[0] - back.size[0] / 2, side.pos[1] + side.size[1] / 2, cheek.pos[1] - cheek.size[1] / 2)       # the cover wraps the outside of the metal slot
    out["fore"] = [
        Cover("fore_cover", "white", *sleeve([(-F + .036, slot[0] - .0022, .034, .0240, slot[2] - .0022), (-F + .088, slot[0] - .0022, .046, .0245, slot[2] - .0024),
                                              (-F + .125, slot[0] - .0022, .053, .0400, slot[2] - .0026), (-F + .170, slot[0] - .0022, .050, .0450, slot[2] - .0026),
                                              (-F + .205, slot[0] - .0022, .030, .0400, slot[2] - .0022)], slot), .62),
        Cover("elbow_cap", "white", *loft("z", [(-.075, 0, .0400, .040, .0045), (0, 0, .0400, .050, .0045), (.050, 0, .0400, .034, .0045)], caps=(.01, .02), n=2.4, rings=14), 1.0),
        Cover("elbow_dot", "accent", *drum("y", (0, .0448, 0), .016, .0016, bevel=.001)),
    ]
    out["hand"] = _hand(p)
    out["fwheel"] = _wheel(p, +1)
    for body, extra in metalwork(p).items():
        out[body] = out.get(body, []) + extra
    return out


def cover_mass(p, c):
    """kg of a printed cover. 0 while Params.cover_wall is 0, which means looks only."""
    return c.area() * c.weigh * p.cover_wall * DENSITY


if __name__ == "__main__":
    C = covers()
    tot = 0
    for b, cs in C.items():
        for c in cs:
            lo, hi = c.v.min(0) * 1000, c.v.max(0) * 1000
            m = c.area() * c.weigh * .0015 * DENSITY
            tot += m * (1 if b == "trunk" else 2)
            print(f"{b:9}{c.name:15}{len(c.f):6} tris  x {lo[0]:6.0f} {hi[0]:5.0f}  y {lo[1]:6.0f} {hi[1]:5.0f}  z {lo[2]:6.0f} {hi[2]:5.0f}  {m * 1000:5.0f} g")
    print(f"covers at 1.5 mm wall: about {tot:.2f} kg in total")
