"""The look of the robot: smooth covers, tyres, a head and fingers, all made from the numbers in params.py.

The physics does not use these shapes. It keeps using the simple boxes and cylinders from params.py, which are hidden when
the covers are shown. Each cover is a loft: rounded cross-sections stacked along a limb, like slices of bread.
Covers are written for the LEFT side; the right side is the mirror image.
"""
import math, struct
from dataclasses import dataclass
import numpy as np
from scipy.interpolate import PchipInterpolator
from params import Params

DENSITY = 1150.0      # kg/m^3, printed nylon with carbon fibre
MATERIALS = {         # name: (rgba, extra attributes)
    "white": (".90 .91 .92 1", 'specular=".5" shininess=".6" roughness=".38" metallic="0"'),
    "dark": (".075 .08 .09 1", 'specular=".4" shininess=".4" roughness=".5" metallic=".2"'),
    "metal": (".34 .36 .39 1", 'specular=".6" shininess=".6" roughness=".42" metallic=".6"'),
    "rubber": (".035 .035 .038 1", 'specular=".1" shininess=".1" roughness=".9" metallic="0"'),
    "visor": (".015 .017 .022 1", 'specular=".9" shininess=".95" roughness=".12" metallic="0"'),
    "accent": (".96 .40 .07 1", 'specular=".4" shininess=".5" roughness=".45" metallic="0"'),
    "glow": (".55 .93 1 1", 'emission="1" roughness=".5" metallic="0"'),
}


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


# ---- the robot ----------------------------------------------------------------------------------------------------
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
    """Four fingers and a thumb inside the hand envelope. Palm faces the body, so palms face each other when standing."""
    z0 = -p.hand_adapter
    palm = loft("z", [(z0 - .094, 0, .002, .044, .015), (z0 - .055, 0, .002, .045, .017), (z0 - .010, 0, .001, .034, .017), (z0 + .004, 0, 0, .026, .016)],
                caps=(.010, .008), n=3.2, rings=12)
    seg, tip = [], []
    for i, x in enumerate((-.0345, -.0115, .0115, .0345)):
        L = np.array([(.036, .026, .020), (.040, .029, .021), (.041, .030, .021), (.037, .027, .020)][i])
        L = L * (p.hand_len - .094 - .012) / 0.092
        pt, ang = np.array([x, .002, z0 - .092]), 0.0
        for j, (l, r) in enumerate(zip(L, (.0092, .0086, .0078))):
            ang += (.05, .13, .16)[j]
            nx = pt + l * np.array([0, -math.sin(ang), -math.cos(ang)])
            (tip if j == 2 else seg).append(rod(pt, nx, r, r * .93))
            pt = nx
    a, b, c = np.array([.036, -.004, z0 - .030]), np.array([.0385, -.013, z0 - .066]), np.array([.036, -.0165, z0 - .094])
    seg.append(rod(a, b, .0088)); tip.append(rod(b, c, .0085, .0075))
    return [Cover("palm", "dark", *palm), Cover("fingers", "metal", *merge(*seg)), Cover("fingertips", "accent", *merge(*tip)),
            Cover("knuckles", "accent", *loft("x", [(-.030, -.0135, z0 - .050, .0045, .010), (.030, -.0135, z0 - .050, .0045, .010)], caps=(.004, .004), rings=4))]


def covers(p=Params()):
    """body name -> covers in that body's own frame (left side)."""
    a, tl = p.act, p.trunk
    out = {}
    mot = lambda name, act, c, axis, grow=0.0005: Cover(name, "dark", *merge(
        drum(axis, c, act.dia / 2 + grow, act.length / 2),
        lathe(axis, c, [(act.dia / 2 * .3, -act.length / 2 + .002)] + [(act.dia / 2 + .0012, h) for h in (-.004, .004)] + [(act.dia / 2 * .3, act.length / 2 - .002)])))

    # Body. When the robot stands, +x is up and -z is the chest.
    out["trunk"] = [
        Cover("torso", "white", *loft("x", [(-.004, 0, .010, .064, .050), (.06, 0, .010, .070, .060), (tl * .45, 0, .008, .073, .064), (tl * .70, 0, .005, .080, .068),
                                            (tl - .055, 0, .003, .098, .067), (tl + .015, 0, .003, .0985, .064), (tl + .058, 0, .008, .075, .050)],
                                      caps=(.016, .026), n=3.4, k=60, rings=34)),
        Cover("chest", "visor", *loft("x", [(.075, 0, -.050, .040, .0085), (tl * .6, 0, -.055, .046, .0105), (tl - .03, 0, -.057, .060, .0100)], caps=(.012, .012), n=3.5, rings=14)),
        Cover("chest_light", "glow", *loft("y", [(-.030, tl - .062, -.0668, .0024, .0014), (.030, tl - .062, -.0668, .0024, .0014)], caps=(.002, .002), rings=4)),
        Cover("spine", "dark", *loft("x", [(.055, 0, .068, .020, .006), (tl * .6, 0, .0695, .026, .006), (tl - .02, 0, .0665, .030, .006)], caps=(.010, .010), rings=12)),
        Cover("tail", "white", *loft("x", [(-.120, 0, .064, .060, .0095), (.050, 0, .064, .066, .0095)], caps=(.014, .02), n=3.5, rings=12), 1.0),
        Cover("pelvis", "white", *loft("x", [(-.1325, 0, .004, .1085, .0615), (-.068, 0, .004, .1120, .0625)], caps=(.018, .006), n=3.6, k=60, rings=12), 1.0),
        Cover("tail_light", "accent", *loft("y", [(-.045, -.1322, .004, .0018, .0035), (.045, -.1322, .004, .0018, .0035)], caps=(.003, .003), rings=4)),
        Cover("neck", "dark", *drum("x", (tl + .062, 0, .013), .034, .020)),
    ]
    c, r = (tl + .113, 0, .014), (.053, .064, .050)
    out["trunk"] += [Cover("head", "white", *ball(c, r, n=3.0), 1.0), Cover("visor", "visor", *ball(c, r, n=3.0, patch=(-32, 118, 50), thick=.022))]
    eye = lambda ph, y: ball(c, r, n=3.0, scale=1.0, patch=(ph - 13, ph + 13, 6.5), thick=.036)[0] + np.array([0, y, 0])
    fe = ball(c, r, n=3.0, patch=(-13, 13, 6.5), thick=.036)[1]
    out["trunk"].append(Cover("eyes", "glow", *merge(*[(eye(ph, y), fe) for ph in (0, 90) for y in (-.019, .019)])))

    # Leg. Everything is outboard of the thigh plate so the upright leg clears the hip motor.
    yh = p.y_leg - .055
    out["hip"] = [mot("hip_motor", a["hip_pitch"], (0, yh, 0), "y"),
                  Cover("hip_block", "metal", *loft("x", [(-.066, .004, 0, .022, .038), (-.012, .004, 0, .022, .034)], caps=(.004, .006), rings=6))]
    T = p.thigh
    out["thigh"] = [
        Cover("thigh_cover", "white", *loft("z", [(-T - .042, -.004, .0470, .033, .0150), (-T, -.006, .0470, .0430, .0160), (-T + .075, -.006, .0440, .0400, .0190), (-T * .5, -.004, .0405, .0450, .0235),
                                                  (-.090, 0, .0430, .0540, .0205), (-.066, 0, .0472, .0575, .0163), (0, 0, .0475, .0600, .0160), (.058, 0, .0475, .0470, .0145)], caps=(.016, .016), n=2.8, k=52, rings=34), 1.0),
        Cover("hip_cap", "dark", *drum("y", (0, .0635, 0), .030, .0022, bevel=.0018)), Cover("hip_ring", "accent", *drum("y", (0, .0628, 0), .034, .0018, bevel=.0012)),
        Cover("knee_cap", "dark", *drum("y", (-.004, .0630, -T), .026, .0022, bevel=.0018)),
        mot("knee_motor_v", a["knee"], (0, 0, -T), "y")]
    S = p.shank
    ym = .018 + a["rear_wheel"].length / 2
    out["shank"] = [
        Cover("shank_cover", "white", *loft("z", [(-S - .030, 0, -.004, .026, .0200), (-S + .055, 0, -.005, .0275, .0200), (-S * .5, -.004, -.008, .0360, .0250), (-.110, -.004, -.0085, .0400, .0310),
                                                  (-.0635, 0, -.0070, .0380, .0310)], caps=(.018, .008), n=2.8, rings=26), 1.0),
        Cover("knee_plate", "metal", *loft("z", [(-.092, 0, -.0325, .033, .0045), (0, 0, -.0325, .046, .0045), (.044, 0, -.0325, .030, .0045)], caps=(.01, .02), n=2.4, rings=14)),
        mot("hub_motor_v", a["rear_wheel"], (0, ym, -S), "y", 0)]
    out["rwheel"] = _wheel(p, +1)

    # Arm
    ys = .075
    out["shoulder"] = [
        Cover("shoulder_cap", "white", *lathe("x", (0, ys, 0), [(.010, -.0365), (.040, -.0355), (.051, -.030), (.0565, -.020), (.058, -.006), (.058, .006), (.0565, .020), (.051, .030), (.040, .0355), (.010, .0365)]), 1.0),
        Cover("shoulder_dot", "accent", *drum("x", (.0368, ys, 0), .016, .0018, bevel=.0012)),
        Cover("shoulder_block", "metal", *loft("y", [(-.0275, 0, 0, .024, .034), (.024, 0, 0, .024, .034)], caps=(.004, .004), rings=6))]
    out["shroll"] = [mot("yaw_motor_v", a["arm_yaw"], (0, 0, -.085), "z")]
    U = p.upper
    out["upper"] = [
        Cover("upper_cover", "white", *loft("z", [(-U + .0575, 0, 0, .0370, .0275), (-U + .090, 0, 0, .0355, .0290), (-.135, 0, 0, .0400, .0360), (-.1125, 0, 0, .0420, .0400)], caps=(.005, .008), n=2.7, rings=18), 1.0),
        mot("elbow_motor_v", a["elbow"], (0, 0, -U), "y")]

    # Forearm: a pocketknife handle. The hand lies in the slot beside the arm and swings out through the open front edge.
    F = p.fore
    yh1 = -(a["wrist"].length / 2 + .004 + p.hand_t)             # inner face of the hand
    hx, top = p.hand_w / 2, -F + p.hand_adapter + p.hand_len    # hand half-width, top of the folded hand
    gap = .0030                                                 # air between the hand and the slot
    slot = (-hx - gap, -a["wrist"].length / 2 - .0005, yh1 - gap)
    out["fore"] = [
        Cover("fore_cover", "white", *sleeve([(-F + .036, slot[0] - .0022, .034, .0240, slot[2] - .0022), (-F + .088, slot[0] - .0022, .046, .0245, slot[2] - .0024),
                                              (-F + .125, slot[0] - .0022, .053, .0400, slot[2] - .0026), (-F + .170, slot[0] - .0022, .054, .0460, slot[2] - .0026),
                                              (top + .006, slot[0] - .0022, .047, .0455, slot[2] - .0022)], slot), .62),
        Cover("elbow_cap", "white", *loft("z", [(-.075, 0, .0400, .040, .0045), (0, 0, .0400, .050, .0045), (.050, 0, .0400, .034, .0045)], caps=(.01, .02), n=2.4, rings=14), 1.0),
        Cover("elbow_dot", "accent", *drum("y", (0, .0448, 0), .016, .0016, bevel=.001)),
        Cover("wrist_block", "metal", *loft("z", [(-F - .034, 0, 0, .031, .0255), (-F + .034, 0, 0, .031, .0255)], caps=(.006, .006), n=4, rings=6)),
    ]
    out["hand"] = [Cover("hand_mount", "dark", *loft("z", [(-.024, 0, .004, .024, .0215), (.018, 0, .006, .020, .0205)], caps=(.005, .006), rings=6))] + _hand(p)
    out["hand"][1:] = [Cover(x.name, x.mat, x.v, x.f) for x in out["hand"][1:]]
    out["fwheel"] = _wheel(p, +1)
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
