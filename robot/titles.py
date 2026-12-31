"""The words and drawings on top of the film pictures. film.py uses this."""
import math
from functools import lru_cache
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import film as f
from film import S, fade
from joints import KIND, TURN
from live import PART
from mjcf import MOTOR_RGBA, XRAY_RGBA
from params import JOINT_ACTUATOR, MOUNTS
from render import spot, write_on

INK, SOFT, DARK = (255, 255, 255), (196, 204, 216), (18, 22, 30)
RGB = lambda s: tuple(int(255 * float(v)) for v in s.split()[:3])
ROLES = dict(roll="tilts sideways (roll)", pitch="swings forward and back (pitch)", yaw="twists (yaw)")
cap = lambda s: s[0].upper() + s[1:]


@lru_cache
def font(size, bold=False):
    return ImageFont.truetype("segoeuib.ttf" if bold else "segoeui.ttf", size)


class Layer:
    """A clear sheet to draw on, laid over the picture at the end."""
    def __init__(self, w, h):
        self.im = Image.new("RGBA", (w, h)); self.d = ImageDraw.Draw(self.im); self.w, self.h = w, h

    def text(self, x, y, s, size, a=1, col=INK, bold=False, anchor="la"):
        self.d.text((x, y), s, (*col, int(255 * a)), font(size, bold), anchor=anchor)

    def box(self, x0, y0, x1, y1, a=1, col=DARK, r=16, solid=.80):
        self.d.rounded_rectangle([x0, y0, x1, y1], r, (*col, int(255 * a * solid)))

    def caption(self, a, big, small="", x=60, y=None, bar=None):
        """The line of text at the bottom left."""
        if a <= 0:
            return
        y = y or self.h - 190; w = max(self.d.textlength(big, font(48, True)), self.d.textlength(small, font(32)))
        self.box(x, y, x + w + 64, y + (130 if small else 88), a)
        if bar:
            self.d.rounded_rectangle([x + 14, y + 18, x + 22, y + (112 if small else 70)], 4, (*bar, int(255 * a)))
        self.text(x + 36, y + 12, big, 48, a, bold=True); self.text(x + 36, y + 76, small, 32, a, SOFT)

    def on(self, im):
        return np.asarray(Image.alpha_composite(Image.fromarray(im).convert("RGBA"), self.im).convert("RGB"))


def labels(t, d):
    """Three rounds of motor labels: legs, arms, power."""
    at = lambda n: d.geom(n).xpos.copy()
    out = []
    for j, mt in MOUNTS.items():
        a = JOINT_ACTUATOR[j]; arm = f.JOINTS.index(j) > 3
        b, n = ("trunk", mt.motor[:-1] + "R") if mt.body == "trunk" else (f"{mt.body}_R", mt.motor)
        out.append((arm, (at(f"{b}:xray_{n}"), f"{cap(PART[j])}\nRobStride {a.name}, {a.peak:g} N·m", MOTOR_RGBA[a.name])))
    y, g, k = XRAY_RGBA["servo"], XRAY_RGBA["electronics"], ".45 .48 .54"
    legs = [x for arm, x in out if not arm]; arms = [x for arm, x in out if arm] + [(at("hand_R:xray_servo_ring"), "Fingers\n7 small motors in the palm", y)]
    power = [(at("trunk:xray_battery_13s"), "Battery\n48 V, 10 Ah", k), (at("trunk:xray_computer"), "Computer\nJetson Orin Nano + power boards", g), (at("fore_R:xray_hand_box"), "Hand power box\n48 V down to 6 V", g)]
    return ((f.LAB, f.LAB + 3.1, "4 motors in each leg", legs), (f.LAB + 3.3, f.LAB + 7.2, "6 in each arm, and 7 small ones per hand", arms), (f.LAB + 7.4, f.LAB + 9.9, "Battery and computers", power))


def ahead(d):
    """Which way the robot faces: a quarter turn from its left side."""
    y = d.body("trunk").xmat.reshape(3, 3)[:, 1]
    return np.array([y[1], -y[0], 0])


def arrow(L, c, X, way, a, text, part=1, at=(0, 0)):
    p, q = (np.array(spot(c, X - way * k, L.w // part, L.h // part)) + at for k in (.75, .16)); u = (q - p) / np.linalg.norm(q - p); n = np.array([-u[1], u[0]])
    red = (232, 62, 48, int(255 * a)); L.d.line([tuple(p), tuple(q - 30 * u)], red, 18); L.d.polygon([tuple(q), tuple(q - 46 * u + 30 * n), tuple(q - 46 * u - 30 * n)], red)
    w = L.d.textlength(text, font(34, True)); m = (p + q) / 2; L.box(m[0] - w / 2 - 18, m[1] - 92, m[0] + w / 2 + 18, m[1] - 34, a); L.text(m[0], m[1] - 64, text, 34, a, bold=True, anchor="mm")


def write(im, t, c, d, F):
    h, w = im.shape[:2]; L = Layer(w, h); B = f.BACK
    # motor labels
    for a, b, title, what in labels(t, d) if f.LAB <= t < f.DEMO else ():
        k = fade(t, a, b, .35)
        if k > 0:
            xs = [spot(c, x[0], w, h)[0] for x in what]; mid = sorted(xs)[len(xs) // 2] if len(xs) > 3 else w / 2
            pic = write_on(im, c, "", [(*x, "left" if q < mid else "right") for x, q in zip(what, xs)], "", 30)
            im = (im + k * (np.asarray(pic).astype(np.float32) - im)).astype(np.uint8); L.caption(k, title, y=56)
    # opening
    a = fade(t, .3, 3.3, .5)
    if a > 0:
        L.box(60, h - 270, 1010, h - 70, a); L.text(100, h - 252, "Four wheels, two legs, two hands", 56, a, bold=True); L.text(100, h - 168, "One robot that changes between them by itself.", 34, a, SOFT); L.text(100, h - 122, "v0 design, physics simulation in MuJoCo", 30, a, SOFT)
    L.caption(fade(t, 3.6, 7.4), "On four wheels", "1.5 m/s, 36 kg")
    L.caption(fade(t, 8.2, 9.9), "What is inside", y=56)
    # joints
    if f.DEMO + .8 < t < B - .2:
        a = fade(t, f.DEMO + .8, B - .7, .5); u = (t - f.DEMO - 2) / f.ONE; done = min(max(int(math.floor(u)), -1), 10)
        x = w - 560; L.box(x, 60, w - 60, 850, a); L.text(x + 34, 76, "Degrees of freedom", 40, a, bold=True); L.text(x + 34, 130, "one joint = one way to move", 28, a, SOFT); y = 184
        for i, j in enumerate(f.JOINTS):
            if i in (0, 4):
                n = min(max(done + (u < 10) - (0 if i == 0 else 4), 0), 4 if i == 0 else 6) if u >= 0 else 0
                L.text(x + 34, y, "Leg" if i == 0 else "Arm", 32, a, bold=True); L.text(w - 94, y, str(n), 36, a, bold=True, anchor="ra"); y += 48
            now = i == done and u < 10; col = RGB(TURN[KIND[j]][1])
            if now:
                L.box(x + 18, y - 1, w - 78, y + 45, a, col, 10, 1)
            L.text(x + 40, y, cap(PART[j]), 31, a, INK if i <= done else (112, 120, 134), bold=now); y += 50
            if i == 3:
                y += 14
        if 0 <= u < 10:
            j = f.JOINTS[done]; m = JOINT_ACTUATOR[j]; k = min(S((u % 1) / .12), S((1 - u % 1) / .12))
            L.caption(k, cap(PART[j]), f"{'spins (pitch)' if 'wheel' in j else ROLES[KIND[j]]}  ·  RobStride {m.name}, {m.peak:g} N·m", y=56, bar=RGB(TURN[KIND[j]][1]))
        s = t - f.SUM
        if s > 0:
            L.caption(fade(t, f.SUM, B - .7, .4), "2 legs × 4  +  2 arms × 6  =  20 joints, 20 motors", "plus 6 for the whole body moving freely = 26 degrees of freedom" if s > 1.3 else "", y=56)
        L.text(60, h - 74, "joints moved one at a time, no physics here", 28, a, (70, 78, 92))
    # standing up
    s = t - B
    for a, b, small in ((0, 2.5, "1. rolls the back wheels in, under its weight"), (2.5, 3.3, "2. rocks back onto them"), (3.3, 6.3, "3. pushes itself up"), (6.3, 7.6, "6.3 seconds, real time, no jump")):
        if a <= s < b:
            L.caption(fade(s, .2, 7.6, .3), "Standing up", small)
    L.caption(fade(s, 7.6, 11.3, .3), "The hands fold out of the forearms", "they ride next to the front wheels until it stands")
    L.caption(fade(s, 11.7, 16.0), "7 small motors in each palm", "six pull thin cables, like tendons, one swings the thumb. Animated: gripping is not simulated yet")
    L.caption(fade(s, 16.9, 23.0), "Balancing on two wheels", "driving and turning while it stands")
    # shoves
    for at, sign in ((31.71, 1), (35.51, -1)):
        k = fade(f.sim_time(t), at - .35, at + .55, .15) if s > 0 and t < f.G0 else 0
        if k > 0:
            arrow(L, c, d.body("shoulder_L").xpos.copy(), sign * ahead(d), k, "300 N")
    L.caption(fade(s, 24.3, 31.4), "Shoves", "300 N for a tenth of a second, from behind and from the front")
    # and back
    L.caption(fade(t, f.D0 + .1, f.D1, .3), "Back down", "shown at 2× speed")
    if t > f.END - .2:
        a = S((t - f.END + .2) / .7); im = (im * (1 - .62 * a)).astype(np.uint8)
        L.text(140, 150, "Transforming robot, v0", 76, a, bold=True)
        for i, (big, small) in enumerate((("36 kg, 1.26 m", "standing (0.66 m on four wheels)"), ("20 motors", "one per joint, + 7 small ones per hand"), ("6.3 s", "to stand up, without a jump"), ("386 screws", "placed, and the loads on the parts checked"))):
            k = S((t - f.END - .3 - .25 * i) / .5); L.text(140, 310 + 128 * i, big, 50, k, bold=True); L.text(560, 322 + 128 * i, small, 34, k, SOFT)
        L.text(140, 880, "Simulation and CAD so far. Not built yet.", 38, S((t - f.END - 1.6) / .5), (255, 214, 120), True)
    elif not f.LAB <= t < f.DEMO:
        L.text(w - 40, 24, "simulation" if t < f.DEMO or t > B else "", 28, .75, anchor="ra")
    return L.on(im)


def tests(im, s, push):
    im = np.clip(im, 0, 255).astype(np.uint8); h, w = im.shape[:2]; L = Layer(w, h)
    L.d.rectangle([w // 2 - 4, 0, w // 2 + 4, h], (*DARK, 255)); L.d.rectangle([0, h // 2 - 4, w, h // 2 + 4], (*DARK, 255))
    for i, (big, small) in enumerate((("Slippery floor", "less than half the normal grip"), ("14 kg extra in the body", ""), ("1.5 kg extra in each hand", ""), ("Harder shove, from the front", "400 N for a tenth of a second"))):
        x, y = (i % 2) * w // 2 + 28, (i // 2) * (h // 2 + 30) + 24; tw = max(L.d.textlength(big, font(36, True)), L.d.textlength(small, font(26)))
        L.box(x, y, x + tw + 44, y + (98 if small else 62)); L.text(x + 22, y + 6, big, 36, bold=True); L.text(x + 22, y + 54, small, 26, 1, SOFT)
    k = fade(s, 6.8 - .35, 6.8 + .55, .15); c, X, way, at = push
    if k > 0:
        arrow(L, c, X, -way, k, "400 N", 2, at)
    a = fade(s, .2, 8.9, .3); text = "Same controller, and it is not told what changed"; tw = L.d.textlength(text, font(34, True))
    L.box(w / 2 - tw / 2 - 30, h / 2 - 38, w / 2 + tw / 2 + 30, h / 2 + 38, a, solid=1); L.text(w / 2, h / 2, text, 34, a, bold=True, anchor="mm")
    return L.on(im)
