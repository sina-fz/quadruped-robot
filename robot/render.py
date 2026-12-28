"""Render the normal mission to results/mission.mp4 plus stills. Also writes results/poses.json for the CAD build."""
import json, math, pathlib, sys
import numpy as np
import mujoco
import imageio.v2 as iio
from mission import Mission, Case
from planner import Planner, smooth

OUT = pathlib.Path(__file__).parent.parent / "results"; OUT.mkdir(exist_ok=True)


class Studio:
    """Off-screen pictures from the same renderer as the MuJoCo Studio window. Drawn at double size, then shrunk, for smooth edges."""
    def __init__(self, m, w, h):
        from mujoco import mjrf
        from mujoco.rendering.filament import renderer
        from mujoco.studio import ux
        from mujoco.studio.native_viewer_cc import BatchedModelScene
        self.m, self.w, self.h, self.View, self.ux = m, 2 * w, 2 * h, renderer.View, ux
        self.ctx = mjrf.Context(mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL))
        self.r = renderer.Renderer(self.ctx)
        self.scene = BatchedModelScene(self.ctx, self.r.scene("scn"), m, draw_labels=False)
        self.buf = np.zeros((self.h, self.w, 3), np.uint8); self.r.target("out", self.buf)
        self.opt, self.pert = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.warm = False

    def __call__(self, d, cam):
        for _ in range(1 if self.warm else 3):
            self.scene.sync(self.w, self.h, self.m, d, self.pert, cam, self.opt, [], None)
            # post_processing=False: it turns the picture black on Intel laptop graphics
            self.r.render([self.View("scn", "out", camera=self.ux.view_camera(self.m, d, cam, self.w / self.h), headlight=True,
                                     headlight_color=tuple(self.m.vis.headlight.diffuse), headlight_intensity=self.scene.get_headlight_intensity(), post_processing=False)])
        self.warm = True
        a = self.buf.astype(np.uint16)
        return ((a[::2, ::2] + a[1::2, ::2] + a[::2, 1::2] + a[1::2, 1::2] + 2) // 4).astype(np.uint8)


def camera(m, d, az=128, dist=2.25, z=0.60, el=-9):
    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
    p = d.body("trunk").xpos
    c.lookat[:] = (p[0], p[1], z); c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def video(w=1280, h=720, fps=24):
    M = Mission(Case(), look=True); R = Studio(M.m, w, h)
    vw = iio.get_writer(OUT / "mission.mp4", fps=fps, codec="libx264", quality=7, macro_block_size=4)
    stills = {"1_drive": 3.0, "2_gather": 8.4, "3_tip": 9.25, "4_rise": 10.9, "5_stand": 12.2, "6_hands": 14.3, "8_see_through": 16.1}
    (OUT / "web").mkdir(exist_ok=True)
    def cb(m, d, t, ph):
        c = camera(m, d); a = smooth((t - 14.4) / .7) - smooth((t - 17.4) / .7)            # a close look at the left hand while its fingers move, with see-through covers
        c.lookat[:] = (1 - a) * c.lookat + a * d.body("hand_L").xpos; c.distance += a * (.80 - c.distance); c.azimuth += 22 * a; c.elevation += 11 * a
        R.opt.geomgroup[2], R.opt.geomgroup[4] = (0, 1) if 15.0 < t < 17.5 else (1, 0)
        im = R(d, c); vw.append_data(im)
        for k, ts in list(stills.items()):
            if t >= ts:
                iio.imwrite(OUT / "web" / f"{k}.jpg", im[:, 140:1140]); stills.pop(k)
    M.run(cb, fps=fps); vw.close()
    print("video ok, fell:", M.fell, "contacts:", M.bad)


# ---- pictures with labels ---------------------------------------------------------------------------------------------
def spot(cam, X, w, h, fovy=45):
    """Where a point in space lands in the picture, in pixels."""
    a, e = math.radians(cam.azimuth), math.radians(cam.elevation)
    f = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]); r = np.array([math.sin(a), -math.cos(a), 0]); u = np.cross(r, f)
    v = np.asarray(X) - (np.array(cam.lookat) - cam.distance * f); k = h / 2 / math.tan(math.radians(fovy / 2)) / (v @ f)
    return w / 2 + (v @ r) * k, h / 2 - (v @ u) * k


def write_on(im, cam, title, labels, foot="", size=20):
    """labels: (point in space, text, colour, "left" or "right"). Texts are spread down the two sides, with a line to the thing they name."""
    from PIL import Image, ImageDraw, ImageFont
    pic = Image.fromarray(im); d = ImageDraw.Draw(pic); w, h = pic.size
    font = lambda s, bold=False: ImageFont.truetype("segoeuib.ttf" if bold else "segoeui.ttf", s)
    d.text((30, 22), title, (25, 30, 38), font(34, True))
    d.text((30, h - 46), foot, (70, 76, 86), font(18))
    for side in ("left", "right"):
        L = sorted(((spot(cam, X, w, h), t, c) for X, t, c, s in labels if s == side), key=lambda z: z[0][1])
        gap = 2 * size + 22; ys = [max(100, xy[1] - size) for xy, *_ in L]
        for i in range(1, len(ys)):
            ys[i] = max(ys[i], ys[i - 1] + gap)
        over = ys[-1] + gap - (h - 60) if ys else 0
        for i in range(len(ys) - 1, -1, -1):
            ys[i] = min(ys[i], h - 60 - gap * (len(ys) - i)) if over > 0 else ys[i]
        for (xy, text, c), y in zip(L, ys):
            head, _, rest = text.partition("\n"); col = tuple(int(255 * float(v)) for v in c.split()[:3])
            wide = max(d.textlength(head, font(size, True)), d.textlength(rest, font(size - 3)))
            x = 30 if side == "left" else w - 48 - wide
            edge = (x + wide + 26, y + size) if side == "left" else (x - 8, y + size)
            d.line([edge, xy], (40, 46, 56), 2); d.ellipse([xy[0] - 5, xy[1] - 5, xy[0] + 5, xy[1] + 5], (255, 255, 255), (40, 46, 56), 2)
            d.rounded_rectangle([x - 8, y - 5, x + wide + 26, y + 2 * size + 9], 7, (255, 255, 255), (205, 210, 218))
            d.rounded_rectangle([x, y + 3, x + 9, y + 2 * size + 1], 3, col)
            d.text((x + 17, y - 3), head, (25, 30, 38), font(size, True)); d.text((x + 17, y + size + 1), rest, (80, 86, 96), font(size - 3))
    return pic


def pictures(w=1500, h=1100):
    """Where the motors are: the whole robot and the hand, with see-through covers and a label on each motor."""
    from live import PART
    from mjcf import MOTOR_RGBA, XRAY_RGBA, load
    from params import JOINT_ACTUATOR, MOUNTS
    P = Planner(); m = load(look=True, scene=False); d = mujoco.MjData(m); R = Studio(m, w, h); up = P.rise(1.0)
    R.opt.geomgroup[2], R.opt.geomgroup[4] = 0, 1
    at = lambda n: d.geom(n).xpos
    show = lambda q: (P.set_pose(up[0], {**up[1], **q}), d.qpos.__setitem__(slice(None), P.d.qpos), mujoco.mj_forward(m, d))
    yellow, green, grey = XRAY_RGBA["servo"], XRAY_RGBA["electronics"], ".45 .48 .54"

    show(dict(wrist=0.0)); c = camera(m, d, az=205, dist=2.0, z=.60, el=-6); labels = []
    for j, mt in MOUNTS.items():
        a = JOINT_ACTUATOR[j]; arm = j in ("sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist", "front_wheel"); s = "LR"[not arm]          # arms on one side of the picture, legs on the other
        b, n = ("trunk", mt.motor[:-1] + s) if mt.body == "trunk" else (f"{mt.body}_{s}", mt.motor)
        labels.append((at(f"{b}:xray_{n}"), f"{PART[j][0].upper() + PART[j][1:]}\nRobStride {a.name}, {a.peak:g} N.m, ${a.price_usd:g}", MOTOR_RGBA[a.name], "right" if arm else "left"))
    labels += [(at("hand_L:xray_servo_ring"), "Fingers\n7 small servos in the palm, about $30 each", yellow, "right"), (at("trunk:xray_battery_13s"), "Battery\n48 V, 10 Ah", grey, "left"),
               (at("trunk:xray_computer"), "Computer and power boards\nJetson Orin Nano, main switch, fuses", green, "left"), (at("fore_L:xray_hand_box"), "Hand power box\n48 to 6 V, controller", green, "right")]
    write_on(R(d, c), c, "Where every motor is", labels, "Both sides are the same: 20 big motors, and 14 small ones in the two hands.", 19).save(OUT / "web" / "motors.jpg", quality=90)

    arm = {m.body("upper_L").id}                                         # only the left arm in this one, with everything that hangs on it
    for b in range(m.nbody):
        if m.body_parentid[b] in arm:
            arm.add(b)
    for g in range(m.ngeom):
        if m.geom_bodyid[g] not in arm:
            m.geom_group[g] = 5
    R = Studio(m, w, h); R.opt.geomgroup[2], R.opt.geomgroup[4] = 0, 1
    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:] = (at("hand_L:xray_servo_ring") + at("fore_L:xray_wrist_motor")) / 2; c.distance, c.azimuth, c.elevation = .55, 150, 2
    say = dict(index="Index finger", middle="Middle finger", ring="Ring finger", little="Little finger", thumb_1="Thumb bending, 1 of 2", thumb_2="Thumb bending, 2 of 2", thumb_swing="Thumb, swings across")
    side = dict(index="right", middle="right", ring="left", little="left", thumb_1="right", thumb_2="right", thumb_swing="left")
    labels = [(at(f"hand_L:xray_servo_{n}"), t + "\nFeetech HLS3606M, 0.59 N.m, $30", yellow, side[n]) for n, t in say.items()]
    labels += [(at("upper_L:xray_elbow_motor"), "Elbow\nRobStride RS03", MOTOR_RGBA["RS03"], "left"), (at("fore_L:xray_wrist_motor"), "Hand hinge\nRobStride RS00: swings the hand out", MOTOR_RGBA["RS00"], "left"), (at("fore_L:xray_front_hub_motor"), "Wheel\nRobStride RS06, inside the wheel", MOTOR_RGBA["RS06"], "right"),
               (at("fore_L:xray_hand_box"), "Hand power box\n48 to 6 V, controller", green, "left"), (at("fore_L:xray_hand_cable_6"), "Cable\npower and data, through the hollow hinge pin", ".08 .08 .09", "left")]
    write_on(R(d, c), c, "The motors that move the hand", labels, "Six motors wind up thin cables that curl the fingers and thumb, like tendons, and springs open them again. The seventh swings the thumb across.", 19).save(OUT / "web" / "hand_motors.jpg", quality=90)
    print("pictures written")


def poses():
    """Where every body is in three poses. cad/build_cad.py puts the parts from params.py there."""
    P = Planner(); m, d = P.m, P.d; out = {}
    up = P.rise(1.0)
    for name, (pitch, q) in {"drive": P.gather(0), "crouch": P.gather(1), "stand": (up[0], {**up[1], "wrist": 0.0})}.items():
        P.set_pose(pitch, q)
        out[name] = {m.body(b).name: dict(pos=d.xpos[b].tolist(), rot=d.xmat[b].tolist()) for b in range(1, m.nbody)}
    (OUT / "poses.json").write_text(json.dumps(out))
    print("poses written", {k: len(v) for k, v in out.items()})


if __name__ == "__main__":
    {"video": video, "poses": poses, "pictures": pictures}[sys.argv[1]]()
