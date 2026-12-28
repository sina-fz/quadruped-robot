"""Closed-loop physics test of the whole idea: drive on four wheels, stand up, balance on two, fold the hands out,
take a shove, and return to four wheels.

What is real here: free-floating base, floor contact and friction, self-collision, motor torque limited by the
measured torque-speed curves, rotor inertia, joint friction. The controller only uses the IMU, joint encoders and
its own nominal model; it is never told about added mass, payload, low friction or the push.
What is not: no RL policy, no gear backlash, rigid links, flat floor.
"""
import bisect, math, sys, time
from dataclasses import dataclass, replace
import numpy as np
import mujoco
from scipy.linalg import solve_continuous_are
from params import Params, RPM, JOINT_ACTUATOR, TORQUE_LIMIT
from planner import Planner, smooth
from skin import pose_fingers

def full_speed():
    """On battery, Windows parks background programs on the slow cores. Ask it not to do that to this one."""
    if sys.platform != "win32":
        return
    import ctypes
    from ctypes import wintypes as w
    k = ctypes.WinDLL("kernel32"); k.GetCurrentProcess.restype = w.HANDLE
    k.SetProcessInformation.argtypes = [w.HANDLE, ctypes.c_int, ctypes.c_void_p, w.DWORD]
    k.SetProcessInformation(k.GetCurrentProcess(), 4, (w.ULONG * 3)(1, 1, 0), 12)      # ProcessPowerThrottling, off


full_speed()

# ---- PASS CRITERIA. Fixed before the first run; change them only with a written reason. ----
CRITERIA = dict(
    drive_speed=1.4,        # m/s reached on four wheels (commanded 1.5)
    drive_pitch=6.0,        # deg, max trunk pitch while driving
    upright_pitch=80.0,     # deg, trunk pitch reached standing
    shoulder_h=1.03,        # m, shoulder height standing
    balance_tilt=4.0,       # deg, max CoM tilt in the quiet part of the 10 s balance
    balance_drift=0.30,     # m
    push_drift=1.0,         # m, max travel after the shove
    peak_frac=1.0,          # joint torque never needs more than the motor's measured curve (saturated time < 1 %)
    rms_frac=1.0,           # RMS torque / stall-continuous rating, every joint
)
PH = ("settle", "drive", "gather", "engage", "rise", "balance", "lower", "end")
DUR = (1.0, 5.0, 2.5, 0.8, 3.0, 10.0, 5.6, 3.2)
T_LOWER, T_HOVER, T_SPREAD = 3.0, 1.2, 2.5   # s: descend; hover and re-learn the balance point; roll the wheels apart
LOADED = 0.75                      # share of the landing lean reached before four-wheel control takes over
LEG = ("hip_roll", "hip_pitch", "knee", "sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist")
KP = dict(hip_roll=400, hip_pitch=600, knee=600, sh_pitch=300, sh_roll=400, arm_yaw=300, elbow=300, wrist=30)
KD = dict(hip_roll=12, hip_pitch=15, knee=15, sh_pitch=9, sh_roll=10, arm_yaw=5, elbow=8, wrist=0.8)


@dataclass(frozen=True)
class Case:
    name: str = "nominal"
    extra_mass: float = 0.0     # kg bolted to the trunk, unknown to the controller
    payload: float = 0.0        # kg in each hand, unknown to the controller
    friction: float = 0.8
    push: float = 12.0          # N.s, horizontal shove at the shoulders; positive is from behind
    push_side: float = 0.0      # N.s, the same from the side
    imu_bias_deg: float = 0.0
    noise: bool = False
    delay_ms: int = 4           # sensor -> computer -> motor, on top of the two waiting times below; electronics.py adds it up
    leg_ms: int = 2             # the computer reads the sensors and commands the legs this often: 500 times a second
    arm_ms: int = 4             # the arms have more motors on one CAN bus, so theirs is slower
    seed: int = 0
    supply_w: float = 0.0       # W, battery limit; 0 = unlimited
    volts: float = 48.0         # the motors' curves were measured at 48 V; with less, they cannot turn as fast


class Mission:
    def __init__(self, case=Case(), p=Params(), look=False):
        self.case, self.p, self.look = case, p, look
        self.P = Planner(p)                                      # nominal model = what the controller believes
        self.nm, self.nd = self.P.m, mujoco.MjData(self.P.m)
        from mjcf import load
        self.m = load(replace(p, extra_mass=case.extra_mass, payload=case.payload), friction=case.friction, look=look)
        self.d = mujoco.MjData(self.m)
        self.names = [f"{j}_{s}" for s in "LR" for j in JOINT_ACTUATOR]
        self.kind = [n[:-2] for n in self.names]
        self.qa = np.array([self.P.qadr[n] for n in self.names])
        self.va = np.array([self.P.vadr[n] for n in self.names])
        self.acts = [JOINT_ACTUATOR[k] for k in self.kind]
        self.iw = {k: np.array([i for i, x in enumerate(self.kind) if x == k]) for k in set(self.kind)}
        self.kp = np.array([KP.get(k, 0) for k in self.kind], float)
        self.kd = np.array([KD.get(k, 0) for k in self.kind], float)
        self.tn = [(np.array([w for _, w in a.tn][::-1]) * RPM, np.array([t for t, _ in a.tn][::-1])) for a in self.acts]
        self.curves = [(np.array([i for i, a in enumerate(self.acts) if a is x]), self.tn[self.acts.index(x)]) for x in dict.fromkeys(self.acts)]
        self.peak = np.array([min(a.peak, TORQUE_LIMIT.get(k, 1e9)) for a, k in zip(self.acts, self.kind)], float)
        self.stall = np.array([a.cont_stall for a in self.acts], float)
        self.kt = np.array([a.kt for a in self.acts]); self.rl = np.array([a.r_line for a in self.acts])
        self.arm = np.array([k in ("sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist", "front_wheel") for k in self.kind])
        self.T = [float(x) for x in np.concatenate([[0], np.cumsum(DUR)])]
        self.rng = np.random.default_rng(case.seed)
        self._tables()

    # ---- offline tables: references, feed-forward torque, LQR gains -----------------------------
    def _tables(self, n=41):
        self.sg = np.linspace(0, 1, n)
        self.tab = {}
        for name, f, two in (("gather", self.P.gather, False), ("rise", self.P.rise, True)):
            Q, F, L = [], [], []
            for s in self.sg:
                pitch, q = f(s)
                ff, _ = self.P.static_torque(pitch, q, two)
                Q.append([q.get(k, 0.0) for k in self.kind])
                F.append([ff.get(k, 0.0) for k in self.kind])
                if two:
                    L.append(self._lqr(self.P.d))
            self.tab[name] = (np.array(Q), np.array(F), np.array(L) if L else None)

    def _lqr(self, d):
        """Wheeled inverted pendulum about the rear axle. State: [int x, x, v, tilt, tilt rate]; input: total wheel torque."""
        m, r, g = self.nm, self.p.wheel_r, 9.81
        wl = m.body("rwheel_L").id
        mw = m.body_mass[wl]
        axle = d.body("rwheel_L").xpos[[0, 2]]
        M = sum(m.body_mass) - 2 * mw
        com = (d.subtree_com[1][[0, 2]] * (M + 2 * mw) - 2 * mw * axle) / M
        l = com[1] - axle[1]
        I = 0.0
        for b in range(1, m.nbody):
            if "rwheel" in m.body(b).name:
                continue
            R = d.ximat[b].reshape(3, 3)
            I += (R @ np.diag(m.body_inertia[b]) @ R.T)[1, 1] + m.body_mass[b] * np.sum((d.xipos[b][[0, 2]] - com) ** 2)
        Iw = m.body_inertia[wl][:].max() + JOINT_ACTUATOR["rear_wheel"].inertia
        me = 2 * mw + 2 * Iw / r ** 2
        E = np.array([[me + M, M * l], [M * l, I + M * l * l]])
        Ei = np.linalg.inv(E)
        A = np.zeros((5, 5)); B = np.zeros((5, 1))
        A[0, 1] = A[1, 2] = A[3, 4] = 1
        acc_a, acc_u = Ei @ np.array([0, M * g * l]), Ei @ np.array([1 / r, -1.0])
        A[2, 3], A[4, 3] = acc_a; B[2, 0], B[4, 0] = acc_u
        Q, Rr = np.diag([4.0, 30.0, 20.0, 400.0, 20.0]), np.array([[0.06]])
        S = solve_continuous_are(A, B, Q, Rr)
        return (np.linalg.inv(Rr) @ B.T @ S)[0]

    def _look(self, name, s):
        Q, F, L = self.tab[name]
        x = min(max(float(s), 0.0), 1.0) * (len(self.sg) - 1); i = min(int(x), len(self.sg) - 2); f = x - i
        mix = lambda A: A[i] * (1 - f) + A[i + 1] * f
        return mix(Q), mix(F), (mix(L) if L is not None else None)

    def _true_tilt(self):
        """CoM tilt from the simulator's ground truth. Used for scoring only, never by the controller."""
        m, d = self.m, self.d
        a = [d.body(f"rwheel_{s}") for s in "LR"]; mw = m.body_mass[a[0].id]; Mt = m.body_subtreemass[1]
        rel = (d.subtree_com[1] - (a[0].xpos + a[1].xpos) / 2) * Mt / (Mt - 2 * mw)
        R = d.body("trunk").xmat.reshape(3, 3); psi = math.atan2(-R[0, 1], R[1, 1])
        return math.atan2(rel[0] * math.cos(psi) + rel[1] * math.sin(psi), rel[2])

    def _shift(self, a):
        """a = 1: leaning on the front wheels. a = 0: balanced on the rear axle, same joint angles."""
        (_, F1, _), (Q0, F0, K) = self._look("gather", 1), self._look("rise", 0)
        return Q0, F0 + (F1 - F0) * min(a, 1), K, self.P.tip * a

    # ---- state estimate from IMU + encoders + the nominal model ------------------------------------
    def _estimate(self, q, w, R, gyro):
        d, m = self.nd, self.nm
        psi = math.atan2(-R[0, 1], R[1, 1]); f = np.array([math.cos(psi), math.sin(psi), 0])
        d.qpos[:3] = 0
        mujoco.mju_mat2Quat(d.qpos[3:7], R.flatten())
        d.qvel[:3] = 0; d.qvel[3:6] = gyro
        d.qpos[self.qa], d.qvel[self.va] = q, w
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_comVel(m, d); mujoco.mj_subtreeVel(m, d)
        ax = [d.body(f"rwheel_{s}") for s in "LR"]
        mw = m.body_mass[ax[0].id]; M = m.body_subtreemass[1] - 2 * mw
        axle = (ax[0].xpos + ax[1].xpos) / 2
        jac = np.zeros((3, m.nv)); va = np.zeros(3)
        for a in ax:
            mujoco.mj_jacBody(m, d, jac, None, a.id); va += jac @ d.qvel / 2
        com = (d.subtree_com[1] * (M + 2 * mw) - 2 * mw * axle) / M
        vc = (d.subtree_linvel[1] * (M + 2 * mw) - 2 * mw * va) / M
        rel, vr = com - axle, vc - va
        dx, dz = rel @ f, rel[2]
        tilt = math.atan2(dx, dz)
        rate = ((vr @ f) * dz - dx * vr[2]) / (dx * dx + dz * dz)
        pitch = math.atan2(R[2, 0], R[:, 0] @ f)
        prate = -(R @ gyro) @ np.array([-math.sin(psi), math.cos(psi), 0])
        front_h = (d.body("fwheel_L").xpos[2] + d.body("fwheel_R").xpos[2]) / 2 - axle[2]
        return dict(front_h=front_h, psi=psi, tilt=tilt, rate=rate, pitch=pitch, prate=prate, yawrate=(R @ gyro)[2])

    # ---- one control step ----------------------------------------------------------------------------
    # The four small methods below say WHAT to do and when. play.py replaces them with buttons and sliders.
    def schedule(self, t):
        """The test's timetable: phase name, seconds since it began, share of it done."""
        i = min(bisect.bisect_right(self.T, t) - 1, len(PH) - 1)
        return PH[i], t - self.T[i], (t - self.T[i]) / DUR[i]

    def speed(self, ph, u):
        """Wanted forward speed, m/s."""
        return 1.5 * float(np.clip(min(u * DUR[1] / 1.5, (0.85 - u) * DUR[1] / 1.5), 0, 1)) if ph == "drive" else 0.0

    def hand(self, since):
        """Wrist angle while standing: fold the hands out, then stow them again."""
        return math.pi * (1 - smooth(since / 1.2) + smooth((since - 8.6) / 1.2))

    def fingers(self, t):
        """What the drawn fingers do in the video: 0 folded, 1 open, 2 closed. A finger motor needs about a second for the whole way."""
        s = t - self.T[5]
        return float(np.interp(s, (1.3, 2.3, 3.0, 4.0, 4.6, 5.6, 7.4, 8.4), (0, 1, 1, 2, 2, 1, 1, 0)))

    def shove(self, t):
        """Force on the shoulders in the world frame, N."""
        push_t = self.T[5] + 6.0
        c = self.case
        return (c.push / 0.1, c.push_side / 0.1, 0) if (c.push or c.push_side) and push_t <= t < push_t + 0.1 else None

    def start(self):
        """Put the robot in its driving stance and clear the controller's memory."""
        m, d = self.m, self.d
        pitch, q0 = self.P.gather(0)
        self.P.set_pose(pitch, q0)
        mujoco.mj_resetData(m, d)
        d.qpos[:] = self.P.d.qpos; d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        self.front_steer = 0.0
        self.dt = m.opt.timestep * self.case.leg_ms           # seconds between two decisions of the computer
        self.drawn = None; self.k = 0; self.buf = []; self.cmd = None; self.ref_x = None; self.xi = 0.0; self.landed = None; self.off = 0.0
        self.press = self.hover = False; self.qw0 = None; self.psi0 = 0.0; self.odo = self.v = 0.0; self.two = False; self.drag = np.zeros(6)
        self.e, self.out, self.ph = dict(psi=0.0, tilt=0.0), np.zeros(len(self.names)), "settle"

    def step(self):
        """One time step (1 ms) of the real robot: the motors' own fast loops, and every leg_ms a new command from the computer."""
        m, d, c = self.m, self.d, self.case
        n, t = len(self.names), self.k * m.opt.timestep
        if self.k % c.leg_ms == 0:
            new = self.think(t)
            if self.k % c.arm_ms and self.buf:                # not the arms' turn: they keep their last command
                new = tuple(np.where(self.arm, old, x) for old, x in zip(self.cmd, new))
            self.cmd = new
        self.buf.append(self.cmd); qd, fd, td = self.buf.pop(0) if len(self.buf) > c.delay_ms else self.buf[0]
        # The computer sends (target angle, feed-forward, wheel torque) over CAN: that path waits and is delayed. The stiffness and
        # damping loop runs inside each motor's own driver (RobStride/MIT mode), so it uses fresh encoder values.
        q, w = d.qpos[self.qa].copy(), d.qvel[self.va].copy()
        if c.noise:
            q += self.rng.normal(0, 3e-4, n); w += self.rng.normal(0, 0.03, n)
        tau = td + fd + self.kp * (qd - q) - self.kd * w * (self.kp > 0)
        self.drive(tau)
        if self.look and self.k % 10 == 0:
            x = self.fingers(t)
            if x != self.drawn:
                pose_fingers(m, self.p, x); self.drawn = x
        f = self.shove(t)
        tb = m.body("trunk").id
        d.xfrc_applied[tb] = self.drag                        # zero in the tests; the mouse in play.py
        if f is not None:
            arm = d.xmat[tb].reshape(3, 3) @ np.array([self.p.trunk / 2, 0, 0])
            d.xfrc_applied[tb][:3] += f; d.xfrc_applied[tb][3:] += np.cross(arm, f)
        mujoco.mj_step(m, d)
        self.k += 1; self.t = t

    def drive(self, tau):
        """What the motors really give when asked for tau."""
        d, c = self.d, self.case
        wv = d.qvel[self.va].copy()
        lim = self.peak.copy()                                # a motor gives less torque the faster it already turns
        for ix, tn in self.curves:
            lim[ix] = np.minimum(np.interp(np.abs(wv[ix]) * 48 / c.volts, *tn), self.peak[ix])
        lim = np.where(tau * wv > 0, lim, self.peak)
        out = np.minimum(np.maximum(tau, -lim), lim)
        if c.supply_w:                                        # pessimistic battery limit: every motor is cut back together
            pw = np.sum(np.maximum(out * wv, 0)) + 1.5 * np.sum((out / self.kt) ** 2 * self.rl)
            out = out * min(1.0, c.supply_w / max(pw, 1e-9))
        self.sat, self.out, self.w = np.abs(tau) > lim + 1e-9, out, wv
        d.ctrl[:] = out

    def think(self, t):
        """The computer's turn: read the sensors and decide what every motor should do."""
        m, d, c = self.m, self.d, self.case
        r, n, dt = self.p.wheel_r, len(self.names), self.dt
        rw, fw = self.iw["rear_wheel"], self.iw["front_wheel"]
        hp, kn, sp, el = (self.iw[k] for k in ("hip_pitch", "knee", "sh_pitch", "elbow"))
        tb = m.body("trunk").id; bias = math.radians(c.imu_bias_deg)
        # sensors
        q, w = d.qpos[self.qa].copy(), d.qvel[self.va].copy()
        R = d.xmat[tb].reshape(3, 3).copy(); gy = d.qvel[3:6].copy()
        if bias:
            R = R @ np.array([[math.cos(bias), 0, -math.sin(bias)], [0, 1, 0], [math.sin(bias), 0, math.cos(bias)]])
        if c.noise:
            q += self.rng.normal(0, 3e-4, n); w += self.rng.normal(0, 0.03, n); gy += self.rng.normal(0, 0.01, 3)
        e = self._estimate(q, w, R, gy)
        # rear-wheel odometry (rolling forward is negative about the joint axis)
        mean = lambda x: float(x[0] + x[1]) / 2               # left and right
        ang = e["pitch"] + mean(q[hp] + q[kn] + q[rw]); rt = e["prate"] + mean(w[hp] + w[kn] + w[rw])
        self.qw0 = ang if self.qw0 is None else self.qw0
        odo, v = -r * (ang - self.qw0), -r * rt
        vf = -r * (e["prate"] + mean(w[sp] + w[el] + w[fw]))
        # phase
        ph, since, u = self.schedule(t)
        if ph == "lower" and self.landed is None and self.press and e["tilt"] - self.off > LOADED * self.P.tip:
            self.landed = t; self.ref_x = odo + 0.10 * v            # sensed by encoders + IMU: front wheels loaded, hand over
        if self.landed is not None:
            u = (t - self.landed) / T_SPREAD
            ph = "ungather" if u < 1 else "end"
        vref = self.speed(ph, u); tilt_ref = 0.0
        if ph in ("settle", "drive", "end"):
            qr, ff, K = self._look("gather", 0)
        elif ph in ("gather", "ungather"):
            qr, ff, K = self._look("gather", smooth(u) if ph == "gather" else smooth(1 - u))
        elif ph == "engage":                                  # joints locked: rock back until balanced
            qr, ff, K, tilt_ref = self._shift(1 - smooth(u))
        else:
            s = dict(rise=smooth(u), balance=1.0).get(ph)
            if ph == "lower":
                s = smooth(1 - since / T_LOWER)
                self.hover = T_LOWER < since < T_LOWER + T_HOVER
            if ph == "lower" and since > T_LOWER + T_HOVER:   # joints locked: lean forward until the front wheels land
                if not self.press:
                    self.press, self.ref_x, self.xi = True, odo, 0.0
                self.ref_x = odo
                tilt_ref = self._shift(1.2 * smooth((since - T_LOWER - T_HOVER) / 0.6))[3]
            qr, ff, K = self._look("rise", s)
        if ph == "balance":
            qr = qr.copy(); qr[self.iw["wrist"]] = self.hand(since)
        two = ph in ("engage", "rise", "balance", "lower")
        if self.ref_x is None or ph in ("settle",):
            self.ref_x = odo
        self.ref_x += vref * dt
        tau = np.zeros(n)                                     # wheel torques, filled in below
        yaw = 25 * math.remainder(self.psi0 - e["psi"], 2 * math.pi) - 4 * e["yawrate"]
        if two:
            self.xi = min(max(self.xi + (odo - self.ref_x) * dt, -0.5), 0.5)
            if (ph == "balance" or self.hover) and abs(v) < 0.05 and abs(e["rate"]) < 0.08:             # learn the true balance point (IMU bias, unknown mass)
                self.off = min(max(self.off + (e["tilt"] - self.off) * dt / (0.4 if self.hover else 1.0), -0.10), 0.10)
            st = np.array([self.xi, odo - self.ref_x, v - vref, e["tilt"] - self.off - tilt_ref, e["rate"]])
            U = -float(K @ st)
            for s_, idx in zip((-1, 1), rw):
                tau[idx] = -(U / 2 + s_ * yaw)
            tau[fw] = -0.3 * w[fw]
        else:
            self.xi = 0.0
            F = 220 * (self.ref_x - odo) + 60 * (vref - v)
            for s_, idx in zip((-1, 1), rw):
                tau[idx] = -(F * r + s_ * yaw * 0.5) if ph != "drive" else -(F * r / 2 + s_ * yaw * 0.5)
            tau[fw] = -(60 * (vref - vf) * r / 2) if ph in ("drive", "settle", "end") else -0.1 * w[fw]
            if self.front_steer and ph == "drive":            # used in play.py; the tests only drive straight
                tau[fw] -= np.array([-1, 1]) * yaw * self.front_steer
        self.ph, self.e, self.v, self.odo, self.two = ph, e, v, odo, two
        return qr, ff, tau

    def has_fallen(self):
        return self.two and (abs(self.e["tilt"]) > 0.7 or self.d.qpos[2] < 0.15)

    # ---- run ---------------------------------------------------------------------------------------
    def run(self, frame_cb=None, fps=30, until=None):
        m, d = self.m, self.d
        self.start()
        n = len(self.names); dt = m.opt.timestep; steps = steps_done = int((until or self.T[-1]) / dt)
        log = {k: [] for k in ("t", "x", "y", "tilt", "pitch", "shoulder", "speed", "power", "psi")}
        TAU = np.zeros((steps, n)); SAT = np.zeros((steps, n), bool); W = np.zeros((steps, n)); bad = {}
        fell = None; tb = m.body("trunk").id; next_f = 0.0
        for k in range(steps):
            self.step()
            t, e, out = self.t, self.e, self.out
            SAT[k] = self.sat; TAU[k] = out; W[k] = self.w
            if k % 10 == 0:
                for ct in d.contact[:d.ncon]:
                    a, b = (m.body(m.geom_bodyid[g]).name for g in (ct.geom1, ct.geom2))
                    if ("world" in (a, b) and "wheel" not in a + b) or ("world" not in (a, b) and ct.dist < 0):
                        bad.setdefault((a, b), round(t, 2))
                log["t"].append(t); log["x"].append(d.qpos[0]); log["y"].append(d.qpos[1]); log["tilt"].append(math.degrees(self._true_tilt()))
                Rt = d.xmat[tb].reshape(3, 3); log["pitch"].append(math.degrees(math.atan2(Rt[2, 0], math.hypot(Rt[0, 0], Rt[1, 0]))))
                log["shoulder"].append(d.body("shoulder_L").xpos[2]); log["speed"].append(self.v); log["psi"].append(math.degrees(e["psi"]))
                I2 = (out / self.kt) ** 2
                log["power"].append(float(np.sum(np.maximum(out * W[k], 0)) + 1.5 * np.sum(I2 * self.rl)))
                if self.has_fallen():
                    fell = round(t, 2); steps_done = k + 1; break
            if frame_cb and t >= next_f:
                frame_cb(m, d, t, self.ph); next_f += 1 / fps
        self.log = {k: np.array(v) for k, v in log.items()}
        self.TAU, self.SAT, self.W, self.bad, self.fell = TAU[:steps_done], SAT[:steps_done], W[:steps_done], bad, fell
        return self

    # ---- score ---------------------------------------------------------------------------------------
    def score(self):
        L, T, C = self.log, self.T, CRITERIA
        seg = lambda a, b: (L["t"] >= a) & (L["t"] < b)
        out = {}
        dr = seg(T[1], T[2]); out["drive_speed"] = (L["speed"][dr].max(), ">", C["drive_speed"])
        out["drive_pitch"] = (np.abs(L["pitch"][dr]).max(), "<", C["drive_pitch"])
        if self.fell is None:
            q = seg(T[5] + 2, T[5] + 6); a = seg(T[5] + 6, T[6]); b = seg(T[5], T[6])
            out["upright_pitch"] = (L["pitch"][b].min() if self.case.push == 0 else np.median(L["pitch"][q]), ">", C["upright_pitch"])
            out["shoulder_h"] = (np.median(L["shoulder"][q]), ">", C["shoulder_h"])
            out["balance_tilt"] = (np.abs(L["tilt"][q]).max(), "<", C["balance_tilt"])
            out["balance_drift"] = (np.ptp(L["x"][q]), "<", C["balance_drift"])
            out["push_drift"] = (np.abs(L["x"][a] - L["x"][q][-1]).max(), "<", C["push_drift"])
            out["back_on_4_pitch"] = (abs(L["pitch"][-1]), "<", 3.0)
            out["sat_time_%"] = (100 * self.SAT.any(1).mean(), "<", 1.0)
            out["rms_frac"] = (max(self.rms().values()), "<", C["rms_frac"])
        out["not_fallen"] = (0 if self.fell is None else self.fell, "<", 1e-9)
        out["bad_contacts"] = (len(self.bad), "<", 1)
        return {k: (float(v), op, lim, bool(v > lim if op == ">" else v < lim)) for k, (v, op, lim) in out.items()}

    def rms(self):
        r = np.sqrt((self.TAU ** 2).mean(0)) / self.stall
        return {k: float(max(r[i] for i in ix)) for k, ix in self.iw.items()}

    def peaks(self):
        a = np.abs(self.TAU).max(0)
        return {k: float(max(a[i] for i in ix)) for k, ix in self.iw.items()}


if __name__ == "__main__":
    t0 = time.time(); M = Mission(); t1 = time.time(); M.run()
    print(f"setup {t1 - t0:.1f}s, run {time.time() - t1:.1f}s, fell: {M.fell}, bad contacts: {M.bad}")
    for k, (v, op, lim, ok) in M.score().items():
        print(f"  {'PASS' if ok else 'FAIL'}  {k:16} {v:8.3f}  (needs {op} {lim})")
    print("peak N.m", {k: round(v, 1) for k, v in M.peaks().items()})
    print("rms/stall", {k: round(v, 2) for k, v in M.rms().items()})
