"""The robot under your control instead of a fixed timetable. Same controller and physics as mission.py; play.py is the window."""
import math
import mujoco
from mission import Mission, Case, DUR, T_SPREAD
from planner import smooth

NAMES = dict(settle="on four wheels", drive="on four wheels", gather="rolling the back wheels in", engage="rocking back", rise="standing up", balance="balancing on two wheels",
             lower="getting down", ungather="spreading the wheels", end="on four wheels")
PART = dict(hip_roll="hip, sideways", hip_pitch="hip", knee="knee", rear_wheel="back wheel", sh_pitch="shoulder", sh_roll="shoulder, sideways",
            arm_yaw="upper-arm twist", elbow="elbow", wrist="hand hinge", front_wheel="front wheel")
MAX_SPEED, MAX_UP = 1.5, 0.6         # m/s on four wheels, m/s standing
MAX_TURN, MAX_TURN_UP = 0.6, 1.0     # rad/s. On four wheels it steers by skidding, so keep it gentle


class Live(Mission):
    def __init__(self, look=True, **kw):
        super().__init__(Case(push=0, **kw), look=look)
        self.m0 = [x.copy() for x in (self.m.body_mass, self.m.geom_friction)]
        self.reset()

    # ---- what the buttons do ----
    def reset(self):
        self.start()
        self.front_steer, self.windup = 1.0, 0.4
        self.mode, self.t0, self.fell = "drive", 0.0, False
        self.want_up = self.want_hands = self.want_fist = False
        self.grip = 0.0                          # the drawn fingers: 0 folded, 1 open, 2 closed
        self.go = self.turn = 0.0                # wanted speed and turn rate
        self.vr = self.wr = self.h = 0.0         # the same, smoothed; h: how far the hands are out, 0 to 1
        self.push_end, self.push_f = -1.0, (0, 0)

    def stand(self, up):
        self.want_up = up

    def push(self, impulse, side=False):
        """A 0.1 s shove at the shoulders, N.s. Positive is from behind, or from the robot's right if side."""
        self.push_end, self.push_f = self.k * self.m.opt.timestep + 0.1, (0, impulse / 0.1) if side else (impulse / 0.1, 0)

    def world(self, friction=0.8, backpack=0.0, payload=0.0):
        """Change the real robot and floor. The controller is not told."""
        m = self.m
        m.body_mass[:] = self.m0[0]; m.body_mass[m.body("trunk").id] += backpack
        for s in "LR":
            m.body_mass[m.body(f"hand_{s}").id] += payload
        for g in ("floor", "rwheel_L:rear_wheel", "rwheel_R:rear_wheel", "fwheel_L:front_wheel", "fwheel_R:front_wheel"):
            m.geom_friction[m.geom(g).id, 0] = friction
        mujoco.mj_setConst(m, mujoco.MjData(m))

    # ---- what the controller asks for ----
    def schedule(self, t):
        slow = abs(self.vr) < 0.02 and abs(self.wr) < 0.02 and self.k > 0 and abs(self.v) < 0.06
        since = t - self.t0
        nxt = None
        if self.mode == "drive" and self.want_up and slow:
            nxt = "gather"
        elif self.mode in ("gather", "engage", "rise") and since >= dict(gather=DUR[2], engage=DUR[3], rise=DUR[4])[self.mode]:
            nxt = dict(gather="engage", engage="rise", rise="balance")[self.mode]
        elif self.mode == "balance" and not self.want_up and slow and self.h == 0 and since > 1.0:
            nxt = "lower"; self.press = self.hover = False; self.landed = None
        elif self.mode == "lower" and self.landed is not None and t - self.landed >= T_SPREAD:
            nxt = "drive"; self.landed = None; self.press = self.hover = False
        if nxt:
            self.mode, self.t0, since = nxt, t, 0.0
        return self.mode, since, since / dict(gather=DUR[2], engage=DUR[3], rise=DUR[4]).get(self.mode, 1.0)

    def speed(self, ph, u):
        dt = self.dt
        ok = ph == "drive" and not self.want_up or ph == "balance" and self.want_up
        top, spin = (MAX_SPEED, MAX_TURN) if ph == "drive" else (MAX_UP, MAX_TURN_UP)
        go, turn = (min(max(self.go, -top), top), min(max(self.turn, -spin), spin)) if ok else (0.0, 0.0)
        a = (1.0 if ph == "drive" else 0.5) * dt
        self.vr += min(max(go - self.vr, -a), a)
        self.wr += min(max(turn - self.wr, -2 * dt), 2 * dt)
        psi = self.e["psi"]
        self.psi0 = psi + min(max(math.remainder(self.psi0 + self.wr * dt - psi, 2 * math.pi), -self.windup), self.windup)      # do not wind up if the wheels stick
        return self.vr

    def hand(self, since):
        out = self.want_hands and self.want_up
        self.grip += min(max((2.0 if self.want_fist else 1.0) * (out and self.h == 1) - self.grip, -self.dt), self.dt)      # fingers move only when the hand is out,
        if self.grip > 0:                                                                                                     # and the hand goes in only with the thumb folded
            return 0.0
        self.h = min(max(self.h + (1 if out else -1) * self.dt / 1.2, 0.0), 1.0)
        return math.pi * (1 - smooth(self.h))

    def fingers(self, t):
        return self.grip

    def shove(self, t):
        if t >= self.push_end:
            return None
        c, s = math.cos(self.e["psi"]), math.sin(self.e["psi"])
        fx, fy = self.push_f
        return (c * fx - s * fy, s * fx + c * fy, 0)

    def tick(self):
        if not self.fell:
            self.step()
            self.fell = bool(self.has_fallen() or self.d.body("trunk").xpos[2] < 0.2)
        else:                                   # motors off, joints only resist a little
            self.d.ctrl[:] = [-0.5 * w for w in self.d.qvel[self.va]]
            self.d.xfrc_applied[self.m.body("trunk").id] = self.drag
            mujoco.mj_step(self.m, self.d)

    def phase(self):
        return "fallen: press Reset" if self.fell else NAMES[self.ph]
