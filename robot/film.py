"""The film for showing people: driving, see-through with every motor, every joint, standing up, hands, tests. About 100 seconds.

    python robot/film.py record main        run the physics once and save it (also: slippery, heavy, hands, shoved)
    python robot/film.py still 12.5 30      single pictures at these film times, to check the framing
    python robot/film.py part 0 3           render part 0 of 3 (run the parts side by side)
    python robot/film.py join               put the parts together: results/film.mp4 and a smaller one to send
"""
import math, pathlib, subprocess, sys
import mujoco
import numpy as np
from live import Live

OUT = pathlib.Path(__file__).parent.parent / "results"; TMP = OUT / "film"; TMP.mkdir(parents=True, exist_ok=True)
FPS = 30

# ---- 1. physics: who presses which button when --------------------------------------------------------------------------
# main: (time, what to do). Times count from the last marker, and "up" / "down" wait until the robot really stands / is back on four wheels.
START = (-3.0, -0.4)          # where the lap begins in the room
# It steers gently on four wheels: above about 0.3 rad/s the floor drags the front limbs back until the hands touch the thighs.
MAIN = [(0.4, dict(go=1.5)), (1.4, dict(turn=-.3)), (2.9, dict(turn=.3)), (5.2, dict(turn=0)), (5.4, dict(go=0)), (7.6, "mark parked"),
        (0.0, "stand"), (0.0, "wait balance"), (1.2, dict(want_hands=True)), (3.0, "mark hands"),
        (1.6, dict(want_fist=True)), (3.2, dict(want_fist=False)), (4.8, dict(want_fist=True)), (6.4, dict(want_fist=False)), (7.6, "mark upright"),
        (0.0, dict(go=.6)), (2.0, dict(go=0)), (2.6, dict(turn=1.0)), (2.6 + math.pi, dict(turn=0)), (6.6, "mark shove"),
        (0.6, ("push", 30)), (4.4, ("push", -30)), (8.2, "mark down"),
        (0.0, dict(want_hands=False)), (0.0, "sit"), (0.0, "wait drive"), (0.6, dict(go=1.2)), (3.6, "end")]
UP = [(0.8, "stand"), (0.0, "wait balance"), (0.6, dict(want_hands=True)), (4.5, "end")]
RUNS = dict(main=(MAIN, {}), slippery=(UP, dict(friction=.35)), heavy=(UP, dict(backpack=14)), hands=(UP, dict(payload=1.5)),
            shoved=([(0.8, "stand"), (0.0, "wait balance"), (0.5, ("push", -40)), (5.1, "end")], {}))


def record(name):
    plan, world = RUNS[name]; L = Live(look=False); m, d = L.m, L.d
    if name == "main":
        d.qpos[:2] = START
    if world:
        L.world(**world)
    rows, marks, bad, i, zero, nxt = [], {}, {}, 0, 0.0, 0.0
    while True:
        t = L.k * m.opt.timestep
        while i < len(plan):
            at, do = plan[i]
            if isinstance(do, str) and do.startswith("wait"):
                if L.mode != do[5:] or t - L.t0 > .01 and L.t0 < zero:
                    break
                marks[do[5:]] = zero = t
            elif t - zero < at:
                break
            elif isinstance(do, dict):
                vars(L).update(do)
            elif do in ("stand", "sit"):
                L.stand(do == "stand"); marks[do] = zero = t
            elif do == "end":
                marks["end"] = t
            elif do[0] == "push":
                L.push(do[1]); marks[f"push {do[1]}"] = t
            else:
                marks[do[5:]] = zero = t
            i += 1
        if i == len(plan) or L.fell:
            break
        L.tick()
        if L.k % 10 == 0:
            for ct in d.contact[:d.ncon]:
                a, b = (m.body(m.geom_bodyid[g]).name for g in (ct.geom1, ct.geom2))
                if ("world" in (a, b) and "wheel" not in a + b) or ("world" not in (a, b) and ct.dist < 0):
                    bad.setdefault((a, b), round(t, 2))
        if t >= nxt:
            rows.append(np.r_[t, L.grip, d.qpos]); nxt += 1 / FPS
    R = np.array(rows); np.savez(TMP / f"{name}.npz", rows=R, marks=np.array(list(marks.items()), dtype=object))
    print(name, "FELL" if L.fell else "ok", "bad contacts:", bad or "none", "| x %.1f..%.1f y %.1f..%.1f" % (R[:, 2].min(), R[:, 2].max(), R[:, 3].min(), R[:, 3].max()))
    for k, v in marks.items():
        r = R[min(np.searchsorted(R[:, 0], v), len(R) - 1)]; print("  %-10s %6.2f s  at %.2f %.2f  heading %.0f deg" % (k, v, r[2], r[3], math.degrees(2 * math.atan2(r[8], r[5]))))



# ---- 2. what is on screen when (film seconds) ---------------------------------------------------------------------------
S = lambda x: (lambda u: u * u * (3 - 2 * u))(min(max(x, 0.0), 1.0))                   # soft step, 0 to 1
fade = lambda t, a, b, d=.4: S((t - a) / d) * S((b - t) / d)                            # on from a to b
PARK, LAB, DEMO, ONE, SUM, BACK = 7.6, 10.0, 20.0, 1.6, 38.2, 42.6                      # parked; labels; joint demo; seconds per joint; adding up; back in the room
G0 = BACK + (39.3 - PARK); D0 = G0 + 9.0; D1 = D0 + (48.67 - 39.3) / 2; END = D1 + 3.6; LAST = END + 5.5
JOINTS = ("hip_roll", "hip_pitch", "knee", "rear_wheel", "sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist", "front_wheel")
SWING = dict(hip_roll=(24, 0), hip_pitch=(15, -50), knee=(0, -85), rear_wheel=360, sh_pitch=(65, -12), sh_roll=(60, 0), arm_yaw=(65, -65), elbow=(85, 0), wrist=(150, 0), front_wheel=360)


def sim_time(t):
    """Which moment of the main run the film shows."""
    if t < BACK:
        return min(t, PARK)
    if t < G0:
        return t - BACK + PARK
    return 39.3 + 2 * (t - D0) if t < D1 else min(48.67 + t - D1, 52.2)                 # getting down is shown at double speed


# time, where to look (0 body, 1 left hand, seen from the inside so its wheel is not in the way), height of that point, distance, azimuth, elevation. Azimuth 128: from its front right.
CAM = [(0, 0, .45, 3.6, 152, -9), (5.5, 0, .45, 2.9, 128, -9), (7.6, 0, .42, 2.6, 128, -10), (9.6, 0, .35, 1.8, 122, -13), (BACK, 0, .35, 1.8, 122, -13), (BACK + 2.2, 0, .55, 2.5, 128, -8),
       (BACK + 5.8, 0, .62, 2.4, 134, -7), (BACK + 7.5, .5, .90, 1.45, 146, -3), (BACK + 9.0, .5, .90, 1.40, 147, -3), (BACK + 10.6, 1, 0, .80, 150, 2), (BACK + 15.2, 1, 0, .72, 158, 4),
       (BACK + 18.2, 0, .62, 2.6, 128, -7), (BACK + 20.0, 0, .62, 2.7, 118, -7),
       (BACK + 23.0, 0, .62, 2.7, 72, -7), (G0, 0, .62, 2.7, 78, -7), (D0, 0, .55, 2.7, 62, -8), (LAST, 0, .45, 3.0, 50, -9)]


def look_from(t):
    k = next((i for i in range(len(CAM) - 1) if t < CAM[i + 1][0]), len(CAM) - 2); a, b = CAM[k], CAM[k + 1]; u = S((t - a[0]) / (b[0] - a[0]))
    return [x + u * (y - x) for x, y in zip(a[1:], b[1:])]


class Film:
    def __init__(self, w=1920, h=1080):
        from params import Params
        self.w, self.h, self.p, self.sets = w, h, Params(), {}
        self.runs = {n: np.load(TMP / f"{n}.npz", allow_pickle=True)["rows"] for n in RUNS}
        R = self.runs["main"]; k = np.exp(-.5 * (np.arange(-30, 31) / 12) ** 2); k /= k.sum()
        self.path = np.stack([np.convolve(np.pad(R[:, c], 30, "edge"), k, "valid") for c in (2, 3)], 1)              # the camera follows a smoothed path, so it does not shake with the robot

    def set(self, name):
        """A place to film, made when it is first needed: the furnished room, the plain one with the joint planes, or a quarter-size room for the tests."""
        if name not in self.sets:
            from render import Studio
            if name == "plain":
                from joints import model
                m = model("R")
            else:
                from mjcf import load
                m = load(look=True)
            q = 2 if name == "small" else 1
            self.sets[name] = (m, mujoco.MjData(m), Studio(m, self.w // q, self.h // q), [None])
        return self.sets[name]

    def shot(self, name, qpos, grip, cam, see):
        """One picture. see: 0 normal, 1 see-through, in between a mix."""
        from skin import pose_fingers
        m, d, R, had = self.set(name)
        if had[0] != grip:
            pose_fingers(m, self.p, grip); had[0] = grip
        d.qpos[:] = qpos; mujoco.mj_forward(m, d)
        c = cam(m, d); ims = []
        for on, w in ((0, 1 - see), (1, see)):
            if w > 0:
                R.opt.geomgroup[2], R.opt.geomgroup[4] = 1 - on, on
                ims.append(w * R(d, c).astype(np.float32))
        return sum(ims), c, d

    def cam(self, t, xy):
        hand, z, dist, az, el = look_from(t)
        def f(m, d):
            c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
            xy2 = np.array(xy) - 1.35 * S((t - END + .8) / 1.8) * np.array([math.sin(math.radians(az)), -math.cos(math.radians(az))])      # room for the words at the end
            c.lookat[:] = (1 - hand) * np.array([*xy2, z]) + hand * d.body("hand_L").xpos; c.distance, c.azimuth, c.elevation = dist, az, el
            return c
        return f

    # ---- the joint demo: no physics, the body hangs in the air ----
    def demo(self, t):
        """qpos and the joint that is moving now."""
        m, d, *_ = self.set("plain"); park = self.runs["main"][int(PARK * FPS)][2:]
        hang = S((t - DEMO - .6) / 1.3) * (1 - S((t - SUM - 1.6) / 1.8))                 # from the parked pose to all joints at zero, and back
        q = np.array(park); q[:2] = 0; base = np.array([0, 0, .85, 1, 0, 0, 0.0]); q[:7] = (1 - hang) * np.r_[0, 0, park[2], 1, 0, 0, 0] + hang * base
        now = None; u = (t - DEMO - 2.0) / ONE
        if 0 <= u < 10:
            now = JOINTS[int(u)]; u %= 1
        for j in JOINTS:
            for s in "LR":
                a = m.joint(f"{j}_{s}").qposadr[0]; full = round(q[a] / (2 * math.pi)) * 2 * math.pi if "wheel" in j else 0.0
                q[a] = (1 - hang) * q[a] + hang * full
                if j == now and s == "R":
                    A = SWING[j]
                    q[a] += math.radians(A * S(u)) if "wheel" in j else math.radians(A[0] * max(math.sin(2 * math.pi * S(u)), 0) - abs(A[1]) * max(-math.sin(2 * math.pi * S(u)), 0)) if 0 not in A else math.radians(sum(A) * math.sin(math.pi * u) ** 2)
        return q, now

    def picture(self, t):
        import titles as T
        if G0 <= t < D0:                                                              # four tests side by side
            out = np.zeros((self.h, self.w, 3), np.float32); push = None
            for i, n in enumerate(("slippery", "heavy", "hands", "shoved")):
                R = self.runs[n]; r = R[min(int((t - G0 + .8) * FPS), len(R) - 1)]
                def f(m, d):
                    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE; c.lookat[:] = (-.42 - .5 * S((t - G0 - 6.8) / .9) * (n == "shoved"), -.22, .62); c.distance, c.azimuth, c.elevation = 2.5, 118, -8
                    return c
                im, c, d = self.shot("small", r[2:], r[1], f, 0); y, x = (i // 2) * self.h // 2, (i % 2) * self.w // 2
                out[y:y + self.h // 2, x:x + self.w // 2] = im
                if n == "shoved":
                    push = c, d.body("shoulder_L").xpos.copy(), T.ahead(d), (x, y)
            return T.tests(out, t - G0, push)
        im = None
        if t < DEMO + 1 or t >= BACK - .7:                                            # the room
            ts = sim_time(t); R = self.runs["main"]; i = min(int(round(ts * FPS)), len(R) - 1); r = R[i]
            see = S((t - 8.4) / 1.2) if t < BACK - .7 else fade(t, BACK + 11.6, BACK + 14.8, .6)
            im, c, d = self.shot("room", r[2:], r[1], self.cam(t, self.path[i]), see)
        mix = S((t - DEMO) / 1) * (1 - S((t - BACK + .7) / .7))
        if mix > 0:                                                                   # the plain background
            q, now = self.demo(t); m = self.set("plain")[0]
            for j in JOINTS:
                for part, alpha in (("disc", .35), ("pin", 1)):
                    m.geom_rgba[m.geom(f"{part}:{j}").id, 3] = alpha if j == now else 0
            hang = S((t - DEMO - .6) / 1.3) * (1 - S((t - SUM - 1.6) / 1.8)); f = self.cam(t, (0, 0))
            def g(m, d):
                c = f(m, d); c.lookat[:] += np.array([.40, .28, .19]) * hang; c.distance += .35 * hang                   # to the side and further back while the legs hang
                return c
            im2, c, d = self.shot("plain", q, 0.0, g, 1.0)
            im = im2 if im is None else (1 - mix) * im + mix * im2
        return T.write(np.clip(im, 0, 255).astype(np.uint8), t, c, d, self)


CLIP = 90                                                                             # frames in one clip: a small change only needs a few clips again
CLIPS = -(-int(LAST * FPS) // CLIP)


def part(i, n):
    """Render every n-th clip that is not there yet."""
    import imageio.v2 as iio
    F = Film()
    for k in range(i, CLIPS, n):
        if (TMP / f"clip_{k:02d}.mp4").exists():
            continue
        v = iio.get_writer(TMP / f"making_{k:02d}.mp4", fps=FPS, codec="libx264", quality=None, macro_block_size=4, output_params=["-crf", "17", "-preset", "medium"])
        for f in range(k * CLIP, min((k + 1) * CLIP, int(LAST * FPS))):
            v.append_data(F.picture(f / FPS))
        v.close(); (TMP / f"making_{k:02d}.mp4").replace(TMP / f"clip_{k:02d}.mp4"); print("clip", k, "of", CLIPS, flush=True)


def join(mb=17.5):
    """film_full.mp4 is the best quality. film.mp4 is made to fit in one chat message (Discord: 20 MB)."""
    import imageio_ffmpeg
    go = lambda *a: subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", *map(str, a)], check=True, cwd=TMP)
    (TMP / "list.txt").write_text("".join(f"file 'clip_{k:02d}.mp4'\n" for k in range(CLIPS)))
    go("-f", "concat", "-i", "list.txt", "-c", "copy", "-movflags", "+faststart", OUT / "film_full.mp4")
    rate = ["-c:v", "libx264", "-preset", "slow", "-b:v", int(mb * 8e6 / LAST), "-pix_fmt", "yuv420p"]
    go("-i", OUT / "film_full.mp4", *rate, "-pass", 1, "-f", "null", "-")
    go("-i", OUT / "film_full.mp4", *rate, "-pass", 2, "-movflags", "+faststart", OUT / "film.mp4")
    print({p: round((OUT / p).stat().st_size / 1e6, 1) for p in ("film_full.mp4", "film.mp4")}, "MB")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    what, *a = sys.argv[1:]
    if what == "record":
        record(a[0])
    elif what == "still":
        import imageio.v2 as iio
        F = Film()
        for t in map(float, a):
            iio.imwrite(TMP / f"still_{t:05.1f}.jpg", F.picture(t), quality=88)
    elif what == "part":
        part(int(a[0]), int(a[1]))
    elif what == "join":
        join()
