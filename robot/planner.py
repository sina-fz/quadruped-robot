"""Quasi-static stand-up planner.

Gather: all four wheels stay on the floor while the trunk pitches up and the rear axle
        rolls in under the centre of mass (CoM). No jump is needed.
Tip:    joints locked, the whole robot rocks back about the rear axle until the CoM is over it. The front wheels
        end up a few cm in the air. Landing is the same motion in reverse, so gravity makes it stable.
Rise:   the legs extend with the CoM held over the axle at every instant.
"""
import math
import numpy as np
import mujoco
from scipy.optimize import brentq
from params import Params
from mjcf import load

J = ("hip_pitch", "knee", "sh_pitch", "elbow", "wrist")


def smooth(s):
    s = min(max(float(s), 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def ik2(dx, dz, l1, l2, bend):
    """World angles (0 = down, + = forward) of two links reaching (dx, dz). bend=+1 puts the middle joint forward."""
    d = math.hypot(dx, dz)
    if d > l1 + l2 - 1e-6:
        raise ValueError(f"unreachable {d:.3f} > {l1 + l2:.3f}")
    base = math.atan2(dx, -dz)
    a = math.acos((l1 * l1 + d * d - l2 * l2) / (2 * l1 * d)) * bend
    a1 = base + a
    ex, ez = l1 * math.sin(a1), -l1 * math.cos(a1)
    return a1, math.atan2(dx - ex, -(dz - ez))


class Planner:
    def __init__(self, p=Params(), hip_h=0.56, lift_pitch=30, lift_hip=0.34, gap=0.26,
                 up_leg=0.587, up_pitch=88, rx0=0.0, fx0=0.0, lead=0.040, **kw):
        self.p, self.m = p, load(p, **kw)
        self.d = mujoco.MjData(self.m)
        self.qadr = {self.m.joint(i).name: self.m.jnt_qposadr[i] for i in range(self.m.njnt)}
        self.vadr = {self.m.joint(i).name: self.m.jnt_dofadr[i] for i in range(self.m.njnt)}
        self.cfg = dict(hip_h=hip_h, lift_pitch=math.radians(lift_pitch), lift_hip=lift_hip, gap=gap,
                        up_leg=up_leg * (p.thigh + p.shank) / 0.6, lead=lead, up_pitch=math.radians(up_pitch), rx0=rx0, fx0=fx0)
        self._solve_lift()

    # --- pose helpers -------------------------------------------------------
    def set_pose(self, pitch, q, z=None, x=0.0):
        d = self.d
        d.qpos[:] = 0
        d.qpos[:3] = (x, 0, 1.0)
        d.qpos[3:7] = (math.cos(pitch / 2), 0, -math.sin(pitch / 2), 0)
        for j, v in q.items():
            for s in "LR":
                d.qpos[self.qadr[f"{j}_{s}"]] = v
        mujoco.mj_kinematics(self.m, d)
        ra = d.body("rwheel_L").xpos
        d.qpos[2] += self.p.wheel_r - ra[2]
        d.qpos[0] += x - ra[0]                 # rear axle at x
        mujoco.mj_forward(self.m, d)
        return d

    def com_minus_axle(self):
        d = self.d
        return d.subtree_com[1][0] - d.body("rwheel_L").xpos[0]

    def four_wheel(self, pitch, hip_h, rx, fx, wrist=math.pi):
        """All wheels on the floor. rx, fx: axle x relative to its own hip/shoulder."""
        p = self.p
        th, sh = ik2(rx, p.wheel_r - hip_h, p.thigh, p.shank, +1)
        zs = hip_h + p.trunk * math.sin(pitch)
        ua, fa = ik2(fx, p.wheel_r - zs, p.upper, p.fore, -1)
        return dict(hip_pitch=th - pitch, knee=sh - th, sh_pitch=ua - pitch, elbow=fa - ua, wrist=wrist)

    # --- key poses ----------------------------------------------------------
    def _solve_lift(self):
        c, p = self.cfg, self.p

        def err(rx):
            fx = rx + c["gap"] - p.trunk * math.cos(c["lift_pitch"])
            self.set_pose(c["lift_pitch"], self.four_wheel(c["lift_pitch"], c["lift_hip"], rx, fx))
            return self.com_minus_axle() - c["lead"]  # margin against tipping back while all four wheels are down
        grid = np.linspace(-0.25, 0.5, 60)
        vals = []
        for g in grid:
            try:
                vals.append(err(g))
            except ValueError:
                vals.append(np.nan)
        for i in range(len(grid) - 1):
            if vals[i] * vals[i + 1] < 0:
                self.rx_lift = brentq(err, grid[i], grid[i + 1])
                break
        else:
            raise ValueError("no pose puts the CoM over the rear axle with the front wheels down")
        self.fx_lift = self.rx_lift + c["gap"] - p.trunk * math.cos(c["lift_pitch"])
        self.q_lift = q = self.four_wheel(c["lift_pitch"], c["lift_hip"], self.rx_lift, self.fx_lift)
        # Same joint angles, rocked back about the rear axle until balanced: this is where the rise starts.
        self.set_pose(c["lift_pitch"], q)

        def off_balance(a):
            self.set_pose(c["lift_pitch"] + a, q)
            return self.com_minus_axle()
        self.tip = brentq(off_balance, 0.0, 0.5)
        off_balance(self.tip)
        self.hip_tip = self.d.body("hip_L").xpos[2]
        self.front_clear = self.d.body("fwheel_L").xpos[2] - p.wheel_r

    def gather(self, s):
        """s: 0 = driving stance, 1 = ready to lift."""
        c = self.cfg
        s = float(s)
        pitch = c["lift_pitch"] * s
        hip = c["hip_h"] + (c["lift_hip"] - c["hip_h"]) * s
        rx0, fx0 = c["rx0"], c["fx0"]              # driving stance: tall, to unload the elbows
        return pitch, self.four_wheel(pitch, hip, rx0 + (self.rx_lift - rx0) * s, fx0 + (self.fx_lift - fx0) * s)

    def rise(self, s, wrist=None, arm=None):
        """s: 0 = lift pose, 1 = upright. Hip angle solved so that the CoM stays over the axle."""
        c, l, p = self.cfg, self.q_lift, self.p
        roll = math.radians(10) * min(1.0, float(s) / 0.15)      # elbows open first, so the hands clear the thighs
        s = max(0.0, (float(s) - 0.15) / 0.85)
        arm = arm or (math.radians(-78), math.radians(55))
        p0 = c["lift_pitch"] + self.tip
        pitch = p0 + (c["up_pitch"] - p0) * s
        hip = self.hip_tip + (c["up_leg"] + p.wheel_r - self.hip_tip) * s
        q = dict(sh_roll=roll, sh_pitch=l["sh_pitch"] + (arm[0] - l["sh_pitch"]) * s,
                 elbow=l["elbow"] + (arm[1] - l["elbow"]) * s, wrist=math.pi if wrist is None else wrist)

        def err(rx):
            th, sh = ik2(rx, p.wheel_r - hip, p.thigh, p.shank, +1)
            q["hip_pitch"], q["knee"] = th - pitch, sh - th
            self.set_pose(pitch, q)
            return self.com_minus_axle()
        lim = 0.999 * math.sqrt((p.thigh + p.shank) ** 2 - (hip - p.wheel_r) ** 2)
        err(brentq(err, -lim, lim))
        return pitch, dict(q)

    # --- statics ------------------------------------------------------------
    def static_torque(self, pitch, q, two_wheels):
        """Joint torque per side that holds the pose. Floor forces are vertical."""
        d, m = self.set_pose(pitch, q), self.m
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        W = 9.81 * sum(m.body_mass)
        com, ra, fa = d.subtree_com[1][0], d.body("rwheel_L").xpos[0], d.body("fwheel_L").xpos[0]
        nf = 0.0 if two_wheels else W * (com - ra) / (fa - ra)
        tau = d.qfrc_bias.copy()
        jac = np.zeros((3, m.nv))
        for s in "LR":
            for b, n in (("rwheel", W - nf), ("fwheel", nf)):
                pt = d.body(f"{b}_{s}").xpos.copy()
                pt[2] = 0
                mujoco.mj_jac(m, d, jac, None, pt, m.body(f"{b}_{s}").id)
                tau -= jac[2] * n / 2
        return {j: tau[self.vadr[f"{j}_L"]] for j in ("hip_roll", "sh_roll", "arm_yaw") + J}, nf

    def bad_contacts(self):
        """Self-collisions in the current pose, as body-name pairs."""
        d, m, out = self.d, self.m, set()
        for c in d.contact[:d.ncon]:
            a, b = (m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2))
            if "world" in (a, b):
                w = a if b == "world" else b
                if "wheel" not in w:
                    out.add(("floor", w))
            elif c.dist < 0:
                out.add(tuple(sorted((a, b))))
        return out


if __name__ == "__main__":
    P = Planner()
    print("mass %.1f kg | rear axle rolls %.3f m forward of the hip | tips back %.1f deg | front wheels then %.0f mm up"
          % (sum(P.m.body_mass), P.rx_lift, math.degrees(P.tip), P.front_clear * 1000))
    hdr = ("hip_roll", "hip_pitch", "knee", "sh_pitch", "sh_roll", "elbow", "wrist")
    print("phase  s   pitch  hipZ  shZ |" + "".join(f"{h:>10}" for h in hdr) + "  front_N  collisions")
    for phase, two in ((P.gather, False), (P.rise, True)):
        for s in np.linspace(0, 1, 6):
            pitch, q = phase(s)
            tau, nf = P.static_torque(pitch, q, two)
            z = P.d.body("hip_L").xpos[2], P.d.body("shoulder_L").xpos[2]
            print(f"{phase.__name__:6}{s:.1f} {math.degrees(pitch):6.1f} {z[0]:.2f} {z[1]:.2f} |" +
                  "".join(f"{tau[h]:10.1f}" for h in hdr) + f" {nf:8.0f}  {sorted(P.bad_contacts())}")
