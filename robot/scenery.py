"""The home around the robot: a living room and a kitchen. Everything drawn here is looks only.

What the physics gets is the same flat floor the tests use, plus one hidden box for each big piece of furniture and each wall,
so the robot bumps into them instead of driving through.
"""
import math
import numpy as np
from skin import Cover, ball

X0, X1, Y0, Y1, H = -4.6, 10.4, -5.0, 4.2, 3.0      # m: the room, and the height of the walls
LOOK = 'contype="0" conaffinity="0" group="1"'

COLOURS = {          # name: (colour, roughness)
    "wall": (".56 .61 .56", .95), "trim": (".80 .79 .75", .8), "oak": (".60 .43 .28", .7), "walnut": (".33 .21 .13", .6),
    "green": (".13 .23 .21", .6), "stone": (".74 .73 .70", .35), "steel": (".50 .52 .54", .35), "black": (".05 .05 .055", .3),
    "brass": (".66 .50 .25", .35), "sofa": (".27 .34 .42", .95), "cream": (".78 .73 .64", .95), "mustard": (".70 .50 .16", .95),
    "rug": (".66 .62 .55", 1), "rug2": (".40 .45 .47", 1), "leaf": (".17 .34 .15", .8), "leaf2": (".27 .43 .20", .8), "pot": (".72 .68 .62", .8),
    "clay": (".60 .33 .23", .8), "blue": (".22 .33 .46", .6), "red": (".55 .16 .12", .5), "grass": (".36 .49 .25", 1), "hedge": (".33 .50 .27", 1), "tree": (".35 .53 .26", 1), "tree2": (".43 .61 .31", 1),
}


# ---- shapes: each returns one line of MuJoCo's XML ------------------------------------------------------------------
def _geom(kind, size, pos, mat, euler=(0, 0, 0)):
    n = lambda v: " ".join(f"{x:.4g}" for x in v)
    return f'<geom type="{kind}" size="{n(size)}" pos="{n(pos)}" euler="{n(euler)}" material="{mat}" {LOOK}/>'


def box(size, pos, mat, rot=0):
    return _geom("box", [s / 2 for s in size], pos, mat, (0, 0, rot))


def cyl(r, h, pos, mat, euler=(0, 0, 0)):
    return _geom("cylinder", (r, h / 2), pos, mat, euler)


def egg(radii, pos, mat, euler=(0, 0, 0)):
    return _geom("ellipsoid", radii, pos, mat, euler)


def solid(size, pos, rot=0):
    """A hidden box that the robot can bump into."""
    s = " ".join(f"{x / 2:.4g}" for x in size); p = " ".join(f"{x:.4g}" for x in pos)
    return f'<geom type="box" size="{s}" pos="{p}" euler="0 0 {rot}" rgba=".5 .5 .55 .35" contype="1" conaffinity="1" group="3"/>'


class Soft:
    """Cushions: one rounded block, stretched to each size."""
    def __init__(self):
        self.sizes = {}

    def __call__(self, size, pos, mat, rot=0, tilt=0):
        name = self.sizes.setdefault(tuple(size), f"soft_{len(self.sizes)}")
        return f'<geom type="mesh" mesh="{name}" pos="{pos[0]:.4g} {pos[1]:.4g} {pos[2]:.4g}" euler="{tilt} 0 {rot}" material="{mat}" {LOOK}/>'

    def assets(self, files):
        if files is not None:
            files["soft.stl"] = Cover("soft", "", *ball((0, 0, 0), (.5, .5, .5), n=5.5, k=40)).stl()
        return "".join(f'<mesh name="{n}" file="soft.stl" scale="{a} {b} {c}"/>' for (a, b, c), n in self.sizes.items())


def planks(files, w=1536, h=1024, boards=8):
    """A picture of oak floorboards, 3 m x 2 m, that repeats across the floor."""
    import imageio.v2 as iio
    rng = np.random.default_rng(3)
    img = np.zeros((h, w, 3)); b = h // boards
    u = np.arange(w) / w * 2 * math.pi
    for i in range(boards):
        shift = int(rng.integers(w)); cuts = [0, int(w * rng.uniform(.42, .58)), w]
        row = np.zeros((b, w, 3))
        for a, c in zip(cuts, cuts[1:]):
            row[:, a:c] = np.array((.70, .585, .455)) * rng.uniform(.88, 1.08) * (1, rng.uniform(.98, 1.02), rng.uniform(.95, 1.05))
            row[:, max(a, 0):a + 2] *= .72
        grain = sum(rng.uniform(.004, .011) * np.sin(rng.integers(1, 5) * u[None] + np.arange(b)[:, None] * rng.uniform(.1, 1.3) + rng.uniform(0, 6)) for _ in range(6))
        row *= 1 + grain[..., None]; row[:2] *= .72
        img[i * b:(i + 1) * b] = np.roll(row, shift, 1)
    if files is not None:
        files["planks.png"] = iio.imwrite("<bytes>", (np.clip(img, 0, 1) * 255).astype(np.uint8), format="png")


# ---- the rooms ------------------------------------------------------------------------------------------------------
def shell():
    """Walls, windows and the garden outside. No ceiling, or it would block the sun."""
    W, D, cx, cy, t = X1 - X0, Y1 - Y0, (X0 + X1) / 2, (Y0 + Y1) / 2, .12
    g = [box((W + 2 * t, t, H), (cx, Y1 + t / 2, H / 2), "wall"), box((W, .02, .10), (cx, Y1 - .01, .05), "trim"),
         box((t, D, H), (X1 + t / 2, cy, H / 2), "wall"), box((.02, D, .10), (X1 - .01, cy, .05), "trim")]
    # Left wall with a wide window
    a, b, lo, hi = -.6, 2.7, .42, 2.45
    x = X0 - t / 2
    g += [box((t, a - Y0, H), (x, (a + Y0) / 2, H / 2), "wall"), box((t, Y1 - b, H), (x, (Y1 + b) / 2, H / 2), "wall"),
          box((t, b - a, lo), (x, (a + b) / 2, lo / 2), "wall"), box((t, b - a, H - hi), (x, (a + b) / 2, (H + hi) / 2), "wall"),
          box((.02, D, .10), (X0 + .01, cy, .05), "trim"), box((.22, b - a + .1, .035), (X0 + .03, (a + b) / 2, lo), "trim")]
    g += [box((.07, .06, hi - lo), (x, y, (lo + hi) / 2), "trim") for y in (a, a + (b - a) / 3, a + 2 * (b - a) / 3, b)]
    g += [box((.07, b - a, .06), (x, (a + b) / 2, z), "trim") for z in (lo + .03, 1.75, hi)]
    # Front: glass doors to the garden, drawn as thin frames only, so they never hide the robot
    n = 6
    g += [box((.05, .06, 2.5), (X0 + W * i / n, Y0, 1.25), "black") for i in range(n + 1)] + [box((W, .06, .05), (cx, Y0, z), "black") for z in (.025, 2.5)]
    # Garden
    far = 22
    g += [box((W + 2 * far, far, .1), (cx, Y0 - far / 2, -.07), "grass"), box((W + 2 * far, far, .1), (cx, Y1 + far / 2, -.07), "grass"),
          box((far, D, .1), (X0 - far / 2, cy, -.07), "grass"), box((far, D, .1), (X1 + far / 2, cy, -.07), "grass"),
          box((1.0, 34, 1.5), (X0 - 8, cy, .7), "hedge"), box((40, 1.0, 1.5), (cx, Y0 - 9, .7), "hedge")]
    for tx, ty, s in ((X0 - 5.5, 3.2, 1.0), (X0 - 6.5, .2, 1.25), (1, Y0 - 7, 1.2), (7.5, Y0 - 6, 1.0)):
        g.append(cyl(.09 * s, 1.8 * s, (tx, ty, .85 * s), "walnut"))
        for i, (u, v, w, r) in enumerate(((0, 0, 2.7, .78), (.55, -.3, 2.25, .62), (-.55, .25, 2.3, .64), (.15, .6, 2.2, .58), (.1, -.35, 3.05, .55))):
            g.append(egg((r * s, r * s, r * .88 * s), (tx + u * s, ty + v * s, w * s), ("tree", "tree2")[i % 2]))
    g += [solid((W, .3, H), (cx, Y1 + .15, H / 2)), solid((W, .3, H), (cx, Y0 - .15, H / 2)),
          solid((.3, D, H), (X0 - .15, cy, H / 2)), solid((.3, D, H), (X1 + .15, cy, H / 2))]
    return g


def plant(x, y, s=1.0, mat="pot", z=0.0, seed=0, n=12):
    rng = np.random.default_rng(seed)
    g = [cyl(.15 * s, .28 * s, (x, y, z + .14 * s), mat), cyl(.135 * s, .01, (x, y, z + .282 * s), "walnut")]
    for i in range(n):
        yaw, lean = 137.5 * i + rng.uniform(-15, 15), rng.uniform(14, 55)
        L, r, a = s * rng.uniform(.24, .42), math.radians(lean), math.radians(yaw)
        c = L * .85
        # euler is applied about x, then y, then z of the leaf: lean it over, then point it around the stem
        g.append(f'<geom type="ellipsoid" size="{.055 * s:.4g} {.010 * s:.4g} {L / 1.5:.4g}" pos="{x + c * math.sin(r) * math.cos(a):.4g} {y + c * math.sin(r) * math.sin(a):.4g} '
                 f'{z + .30 * s + c * math.cos(r):.4g}" zaxis="{math.sin(r) * math.cos(a):.4g} {math.sin(r) * math.sin(a):.4g} {math.cos(r):.4g}" material="{("leaf", "leaf2")[i % 2]}" {LOOK}/>')
    return g


def living(soft):
    g = [box((3.0, 2.1, .003), (-2.35, 1.95, .0015), "rug"), box((2.76, 1.86, .0035), (-2.35, 1.95, .00175), "rug2"), box((2.68, 1.78, .004), (-2.35, 1.95, .002), "rug")]
    # Sofa against the back wall
    x, y = -2.35, 3.62
    g += [soft((2.30, .90, .30), (x, y, .25), "sofa"), soft((2.30, .28, .62), (x, y + .36, .52), "sofa")]
    g += [soft((.24, .92, .56), (x + s * 1.13, y, .36), "sofa") for s in (-1, 1)]
    g += [soft((1.00, .66, .18), (x + s * .505, y - .10, .45), "sofa") for s in (-1, 1)]
    g += [soft((.44, .16, .42), (x - .78, y + .12, .70), "mustard", 8, -14), soft((.44, .16, .42), (x + .74, y + .12, .70), "cream", -10, -14), soft((.40, .15, .36), (x + .40, y + .08, .67), "mustard", 6, -16)]
    g += [cyl(.025, .10, (x + a * 1.0, y + b * .34, .05), "walnut") for a in (-1, 1) for b in (-1, 1)]
    # Coffee table, books, a cup
    tx, ty = -2.3, 2.05
    g += [cyl(.46, .035, (tx, ty, .40), "oak")] + [cyl(.02, .38, (tx + .28 * math.cos(a), ty + .28 * math.sin(a), .19), "walnut") for a in (.5, 2.6, 4.7)]
    g += [box((.26, .19, .03), (tx - .12, ty + .06, .433), "blue", 14), box((.23, .17, .025), (tx - .12, ty + .06, .460), "cream", -6), cyl(.036, .08, (tx + .2, ty - .1, .458), "clay")]
    # Armchair by the window
    ax, ay, r = -3.75, 1.35, 62
    c, s = math.cos(math.radians(r)), math.sin(math.radians(r))
    at = lambda u, v, z: (ax + u * c - v * s, ay + u * s + v * c, z)
    g += [soft((.70, .70, .24), at(0, 0, .30), "cream", r), soft((.70, .20, .62), at(0, .32, .56), "cream", r)] + [soft((.15, .70, .42), at(k * .36, 0, .38), "cream", r) for k in (-1, 1)]
    g += [cyl(.018, .18, at(a * .26, b * .26, .09), "walnut") for a in (-1, 1) for b in (-1, 1)]
    # Floor lamp, pictures, plants
    g += [cyl(.14, .02, (-3.95, 3.72, .01), "black"), cyl(.012, 1.5, (-3.95, 3.72, .76), "black"), cyl(.19, .26, (-3.95, 3.72, 1.62), "cream")]
    for px, pz, w, h, m in ((-3.0, 1.68, .62, .80, "blue"), (-2.22, 1.78, .46, .60, "clay"), (-1.60, 1.70, .52, .72, "mustard")):
        g += [box((w, .03, h), (px, Y1 - .015, pz), "walnut"), box((w - .05, .034, h - .05), (px, Y1 - .017, pz), "cream"),
              egg((w * .22, .003, w * .22), (px - .03, Y1 - .035, pz + .06), m), box((w * .5, .004, .05), (px, Y1 - .035, pz - h * .22), "green")]
    g += plant(-.62, 3.72, 1.5, "clay", seed=1, n=13) + plant(-4.2, -1.15, 1.35, "pot", seed=2, n=10)
    # Low shelf with books on the left wall
    g += [box((.36, 1.7, .04), (X0 + .20, -2.6, z), "oak") for z in (.12, .42, .72)] + [box((.36, .04, .64), (X0 + .20, yy, .42), "oak") for yy in (-3.45, -2.6, -1.75)]
    rng = np.random.default_rng(5)
    for z in (.14, .44):
        yy = -3.38
        while yy < -1.95:
            w, h = rng.uniform(.06, .11), rng.uniform(.17, .24)
            if abs(yy + 2.6) > .07:
                g.append(box((.17, w, h), (X0 + .22, yy, z + h / 2), str(rng.choice(["blue", "red", "cream", "green", "mustard", "clay"]))))
            yy += w + (.004 if rng.random() < .85 else .22)
    g += [solid((2.5, 1.0, .85), (x, y + .03, .43)), solid((.80, .80, .42), (tx, ty, .21)), solid((.85, .85, .85), (ax, ay, .43), r), solid((.4, 1.7, .74), (X0 + .2, -2.6, .37)),
          solid((.42, .42, .5), (-.62, 3.72, .25))]
    return g


def kitchen():
    top, d = .90, .62                                    # m, worktop height and depth
    a, b, yb = .30, 3.90, Y1 - .31
    g = [box((b - a, d - .06, top - .13), ((a + b) / 2, yb + .03, .10 + (top - .13) / 2), "green"), box((b - a, d - .12, .10), ((a + b) / 2, yb + .05, .05), "black"),
         box((b - a + .02, d + .02, .035), ((a + b) / 2, yb, top - .017), "stone"), box((b - a, .015, .56), ((a + b) / 2, Y1 - .008, top + .28), "trim")]
    front = yb - d / 2 + .055
    for i in range(6):                                   # doors, a drawer above each, brass handles; the fifth is the oven
        x = a + .30 + i * .60
        if i == 4:
            g += [box((.592, .02, .76), (x, front, .49), "black"), cyl(.010, .46, (x, front - .035, .78), "steel", (0, 90, 0))] + [cyl(.016, .02, (x + k * .09, front - .018, .845), "steel", (90, 0, 0)) for k in (-2, -1, 1, 2)]
            continue
        g += [box((.592, .02, .562), (x, front, .388), "green"), box((.592, .02, .185), (x, front, .768), "green"),
              cyl(.007, .16, (x, front - .025, .768), "brass", (0, 90, 0)), cyl(.007, .16, (x + (.24 if i % 2 == 0 else -.24), front - .025, .56), "brass")]
    hob = a + .30 + 4 * .60
    g += [box((.58, .50, .008), (hob, yb, top + .004), "black"), box((.60, .42, .10), (hob, Y1 - .21, 1.66), "steel"), box((.26, .26, 1.24), (hob, Y1 - .13, 2.33), "steel")]
    g += [cyl(.10, .11, (hob - .13, yb + .08, top + .065), "steel"), cyl(.105, .012, (hob - .13, yb + .08, top + .126), "black"), cyl(.014, .03, (hob - .13, yb + .08, top + .145), "walnut")]
    # Sink and tap
    sx = a + .90
    g += [box((.52, .38, .006), (sx, yb - .02, top + .002), "steel"), box((.46, .32, .008), (sx, yb - .02, top + .002), "black"), cyl(.014, .30, (sx, yb + .22, top + .15), "brass"),
          cyl(.011, .17, (sx, yb + .14, top + .30), "brass", (90, 0, 0)), cyl(.011, .05, (sx, yb + .06, top + .28), "brass")]
    # Two shelves with crockery
    rng = np.random.default_rng(8)
    for z in (1.52, 1.90):
        g.append(box((1.9, .24, .035), (1.30, Y1 - .12, z), "oak"))
        x = .48
        while x < 2.15:
            k = rng.integers(4); m = str(rng.choice(["cream", "stone", "clay", "blue", "pot"]))
            if k == 0:
                g += [cyl(.040, .085, (x + q * .1, Y1 - .13, z + .060), m) for q in (0, 1)]; x += .24
            elif k == 1:
                g += [cyl(.085, .013, (x + .04, Y1 - .13, z + .025 + .017 * q), m) for q in range(4)]; x += .25
            elif k == 2:
                h = rng.uniform(.13, .20); g += [cyl(.05, h, (x, Y1 - .13, z + .018 + h / 2), m), cyl(.052, .02, (x, Y1 - .13, z + .028 + h), "oak")]; x += .17
            else:
                g += [egg((.075, .075, .07), (x + .03, Y1 - .13, z + .080), m), cyl(.03, .07, (x + .03, Y1 - .13, z + .165), m)]; x += .22
    # On the worktop
    g += [box((.26, .02, .36), (.62, Y1 - .05, top + .18), "oak"), box((.20, .018, .28), (.80, Y1 - .07, top + .14), "walnut"), cyl(.055, .15, (1.98, Y1 - .16, top + .075), "clay")]
    g += [cyl(.006, .28, (1.98 + dx, Y1 - .16 + dy, top + .20), m, (e, f, 0)) for dx, dy, e, f, m in ((.01, .01, 6, 8, "oak"), (-.02, 0, -5, -9, "walnut"), (0, -.02, 9, 2, "oak"))]
    # Fridge and a tall cupboard
    g += [box((.74, .66, 1.96), (4.30, Y1 - .33, .98), "steel"), box((.73, .012, 1.19), (4.30, Y1 - .664, 1.35), "steel"), box((.73, .012, .70), (4.30, Y1 - .664, .385), "steel"),
          cyl(.011, .60, (4.00, Y1 - .70, 1.25), "black"), cyl(.011, .40, (4.00, Y1 - .70, .48), "black"), box((.70, .64, 2.3), (5.05, Y1 - .32, 1.15), "green"),
          box((.342, .02, 2.18), (4.876, Y1 - .645, 1.20), "green"), box((.342, .02, 2.18), (5.224, Y1 - .645, 1.20), "green"), cyl(.007, .30, (5.01, Y1 - .67, 1.15), "brass"), cyl(.007, .30, (5.09, Y1 - .67, 1.15), "brass")]
    # Island, two stools and two lamps hanging from a beam
    ix, iy = 2.25, 2.35
    g += [box((1.90, .70, .80), (ix, iy + .05, .47), "green"), box((1.84, .62, .08), (ix, iy + .05, .04), "black"), box((2.10, .95, .045), (ix, iy, top - .005), "oak")]
    g += [box((.60, .012, .66), (ix + k * .625, iy - .305, .48), "green") for k in (-1, 0, 1)]
    for x in (ix - .45, ix + .45):
        g += [cyl(.17, .045, (x, 1.80, .66), "oak"), cyl(.15, .012, (x, 1.80, .24), "black")] + [cyl(.012, .66, (x + .11 * math.cos(t), 1.80 + .11 * math.sin(t), .33), "black") for t in (.8, 2.4, 3.9, 5.5)]
        g += [cyl(.004, .55, (x, iy, 2.58), "black"), cyl(.028, .06, (x, iy, 2.31), "brass"), egg((.16, .16, .10), (x, iy, 2.22), "black"), egg((.075, .075, .06), (x, iy, 2.145), "bulb")]
    g += [box((3.2, .12, .16), (ix, iy, 2.92), "oak")]
    g += [cyl(.13, .05, (ix + .30, iy + .05, top + .045), "stone")] + [egg((.042, .042, .040), (ix + .30 + .062 * math.cos(q), iy + .05 + .062 * math.sin(q), top + .090), ("red", "leaf2")[int(q) % 2]) for q in (0, 1.3, 2.6, 3.9, 5.1)]
    g += plant(ix - .55, iy + .10, .62, "pot", top + .02, seed=6, n=11) + [cyl(.038, .09, (ix - .02, iy - .15, top + .063), "blue")]
    g += [solid((b - a, d, top), ((a + b) / 2, yb, top / 2)), solid((1.5, .70, 2.2), (4.67, Y1 - .35, 1.1)), solid((2.10, .95, .92), (ix, iy, .46))]
    g += [solid((.34, .34, .70), (x, 1.80, .35)) for x in (ix - .45, ix + .45)]
    return g


def dining():
    x, y = 8.2, 2.3
    g = [box((1.7, .9, .04), (x, y, .74), "oak")] + [box((.06, .06, .72), (x + a * .76, y + b * .37, .36), "oak") for a in (-1, 1) for b in (-1, 1)]
    for a, b in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
        cx, cy = x + a * .42, y + b * .62
        g += [box((.42, .42, .035), (cx, cy, .45), "walnut"), box((.42, .03, .50), (cx, cy + b * .20, .70), "walnut")] + [box((.03, .38, .43), (cx + q * .19, cy, .215), "walnut") for q in (-1, 1)]
    g += [cyl(.075, .20, (x, y, .86), "clay"), box((1.5, .03, 1.0), (x, Y1 - .015, 1.75), "walnut"), box((1.42, .034, .92), (x, Y1 - .017, 1.75), "cream"), egg((.26, .003, .26), (x - .25, Y1 - .036, 1.82), "clay"), egg((.18, .003, .18), (x + .28, Y1 - .036, 1.68), "blue"),
          box((.05, .95, 2.1), (X1 - .02, -1.0, 1.05), "oak"), cyl(.03, .02, (X1 - .06, -1.36, 1.02), "brass", (0, 90, 0))]
    return g + plant(9.8, 3.6, 1.5, "clay", seed=9, n=10) + [solid((1.9, 1.75, .95), (x, y, .475))]


def home(files=None):
    """Returns (visual settings, assets, world) as MJCF text. Pictures and meshes are added to files."""
    soft = Soft()
    g = ['<light name="sun" mode="trackcom" directional="true" pos="2 -.4 5" dir="-.55 .12 -1" diffuse="1.5 1.47 1.41" specular=".5 .5 .5" castshadow="true"/>',
         '<light name="fill" directional="true" pos="0 -4 3" dir=".35 .9 -.35" diffuse=".28 .29 .30" specular="0 0 0" castshadow="false"/>',
         f'<geom name="floor" type="plane" size="{(X1 - X0) / 2} {(Y1 - Y0) / 2} .1" pos="{(X0 + X1) / 2} {(Y0 + Y1) / 2} 0" material="planks" contype="1" conaffinity="1"/>']
    g += shell() + living(soft) + kitchen() + dining()
    planks(files)
    assets = f'''
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".45 .66 .90" rgb2=".86 .93 .98" width="64" height="256"/>
    <texture name="planks" type="2d" file="planks.png"/>
    <material name="planks" texture="planks" texrepeat="{(X1 - X0) / 3:.4g} {(Y1 - Y0) / 2:.4g}" specular="0" shininess="0" roughness=".9" metallic="0" reflectance="0"/>
    <material name="bulb" rgba="1 .93 .78 1" emission="1" roughness=".5" metallic="0"/>
    ''' + "".join(f'<material name="{k}" rgba="{c} 1" roughness="{r}" metallic="0" specular="{.5 * (1 - r):.2g}"/>' for k, (c, r) in COLOURS.items()) + soft.assets(files)
    # "extent" tells MuJoCo how big the interesting part is. Leave it out and the shadows get smeared over the whole room.
    visual = '''<statistic extent="3" center="0 0 .4"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight ambient=".4 .4 .4" diffuse=".3 .3 .3" specular="0 0 0"/><quality shadowsize="4096"/></visual>'''
    return visual, assets, "\n    ".join(g)
