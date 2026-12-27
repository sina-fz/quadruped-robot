"""Single source of truth for the robot.

The MuJoCo model, the CAD envelopes and the bill of materials are all generated
from this file, so masses and dimensions cannot drift apart.

Frame (every joint at 0): trunk horizontal, x = forward in 4-wheel mode, y = left,
z = up, all four limbs hanging straight down. Standing up is a +90 deg nose-up
pitch, so the belly becomes the chest and the front limbs become arms.
Units: m, kg, N.m, rad unless a name says otherwise.
"""
from dataclasses import dataclass, field, replace

RPM = 0.10471975511965977


@dataclass(frozen=True)
class Actuator:
    name: str
    mass: float
    dia: float
    length: float
    peak: float            # N.m
    cont_rotating: float   # N.m, manufacturer rated torque (moving, on a heat sink)
    cont_stall: float      # N.m, manufacturer continuous torque when NOT moving
    inertia: float         # kg.m^2 at the output
    tn: tuple              # measured 48 V curve: ((N.m, rpm), ...)
    kt: float              # N.m per Arms at the output
    r_line: float          # ohm, line resistance
    price_usd: float
    source: str


# RobStride spec sheet dated 2026-12-08 (github.com/RobStride/Product_Information).
# Prices: Seeed Studio, read 2026-12-26, excluding tax and shipping.
_RS = "RobStride spec sheet 2026-12-08"
RS00 = Actuator("RS00", 0.310, 0.057, 0.0521, 14, 5, 3.6, 0.001,
                ((0, 320), (5, 270), (8, 225), (12, 150), (14, 100)), 1.48, 1.5, 125, _RS)
RS03 = Actuator("RS03", 0.928, 0.106, 0.0566, 60, 21, 13, 0.02,
                ((0, 195), (10, 188), (20, 187), (30, 178), (50, 145), (60, 120)), 2.36, 0.39, 225, _RS)
RS04 = Actuator("RS04", 1.510, 0.120, 0.056, 120, 35, 28.5, 0.04,
                ((0, 200), (10, 190), (40, 184), (60, 160), (80, 148), (120, 95)), 2.10, 0.16, 255, _RS)
RS06 = Actuator("RS06", 0.615, 0.088, 0.0505, 36, 11, 8, 0.012,
                ((0, 480), (5, 430), (11, 426), (20, 390), (30, 320), (36, 280)), 1.10, 0.23, 210, _RS)

JOINT_ACTUATOR = {
    "hip_roll": RS03, "hip_pitch": RS04, "knee": RS04, "rear_wheel": RS06,
    "sh_pitch": RS03, "sh_roll": RS03, "arm_yaw": RS06, "elbow": RS03,
    "wrist": RS00, "front_wheel": RS06,
}
# Degrees.
JOINT_RANGE = {
    "hip_roll": (-25, 25), "hip_pitch": (-115, 75), "knee": (-150, 5),
    "sh_pitch": (-140, 100), "sh_roll": (-20, 100), "arm_yaw": (-90, 90),
    "elbow": (-5, 145), "wrist": (-10, 190),
}


@dataclass(frozen=True)
class Params:
    trunk: float = 0.42        # hip axis to shoulder axis
    thigh: float = 0.30
    shank: float = 0.30        # knee axis to wheel axle
    upper: float = 0.27
    fore: float = 0.28         # elbow axis to wheel axle
    wheel_r: float = 0.090
    wheel_w: float = 0.045
    y_leg: float = 0.110       # rear leg plane
    y_arm: float = 0.229       # front limb plane (wider, so arms pass outside the knees)
    trunk_w: float = 0.144
    trunk_h: float = 0.13
    battery_x: float = 0.10    # battery centre, measured from the hip axis
    hand_len: float = 0.198    # Aero Hand Open envelope: 198 x 95 x 53.5 mm
    hand_w: float = 0.095
    hand_t: float = 0.0535
    hand_adapter: float = 0.020
    payload: float = 0.0       # kg held in EACH hand
    extra_mass: float = 0.0    # kg of unplanned trunk mass (robustness test)
    cover_wall: float = 0.0    # m, wall of the printed covers in skin.py. 0 = looks only, no weight
    act: dict = field(default_factory=lambda: dict(JOINT_ACTUATOR))

    def scaled(self, s):
        """Scale link lengths only (motors do not shrink)."""
        k = {n: getattr(self, n) * s for n in ("trunk", "thigh", "shank", "upper", "fore", "battery_x")}
        return replace(self, **k)


@dataclass(frozen=True)
class Part:
    name: str
    shape: str      # "box" (full sizes x,y,z) or "cyl" (diameter, length)
    size: tuple
    pos: tuple      # centre in the body frame
    mass: float
    axis: str = "z"  # cylinder axis
    kind: str = "structure"  # structure | actuator | electronics | wheel | hand
    collide: bool = True


def _motor(name, act, pos, axis, collide=True):
    return Part(name, "cyl", (act.dia, act.length), pos, act.mass, axis, "actuator", collide)


def bodies(p: Params):
    """Body tree: name -> (parent, joint kind, joint axis, offset from parent, parts).

    Limb bodies are defined for the LEFT side (+y); the generators mirror them.
    """
    a = p.act
    tl = p.trunk
    trunk = [
        # Hollow box: battery and electronics sit inside it. It stops short of the shoulder motors.
        Part("spine_frame", "box", (tl - 0.077, p.trunk_w - 0.004, 0.09), (0.012 + (tl - 0.077) / 2, 0, 0.01), 1.70),
        Part("shoulder_yoke", "box", (0.12, 0.086, 0.09), (tl - 0.004, 0, 0.01), 0.40),   # between the shoulder motors
        Part("rear_cage", "box", (0.19, 0.14, 0.008), (-0.040, 0, 0.066), 0.50),
        Part("shell", "box", (tl - 0.13, p.trunk_w, p.trunk_h), (tl / 2, 0, 0.01), 0.60),
        Part("battery_13s", "box", (0.17, 0.13, 0.075), (p.battery_x, 0, 0.01), 2.90, kind="electronics", collide=False),
        Part("compute_power_can", "box", (0.12, 0.13, 0.06), (tl - 0.145, 0, 0.01), 0.90, kind="electronics", collide=False),
        Part("wiring", "box", (tl * 0.65, 0.12, 0.014), (tl / 2, 0, 0.0635), 0.80, kind="electronics", collide=False),
        Part("sensor_head", "box", (0.10, 0.12, 0.09), (tl + 0.11, 0, 0.02), 0.40, kind="electronics"),
    ]
    if p.extra_mass:
        trunk.append(Part("extra_mass", "box", (0.1, 0.1, 0.05), (tl / 2, 0, 0.01), p.extra_mass, collide=False))
    for s, sy in (("L", 1), ("R", -1)):
        trunk.append(_motor(f"hip_roll_motor_{s}", a["hip_roll"], (-0.095, sy * 0.055, 0.0), "x", False))
        trunk.append(_motor(f"sh_pitch_motor_{s}", a["sh_pitch"], (tl, sy * 0.072, 0.0), "y", False))

    zr = p.wheel_r
    fw = p.wheel_w
    # The rear hub motor sits outboard of the shank, inside the wheel.
    y_wr = 0.018 + a["rear_wheel"].length / 2
    # The front hub motor sits outboard of the wrist motor, inside the wheel, on the same axis.
    y_wf = a["wrist"].length / 2 + a["front_wheel"].length / 2
    y_hand = -(a["wrist"].length / 2 + 0.004 + p.hand_t / 2)

    rear = {
        "hip": ("trunk", "hip_roll", "x", (0, 0.055, 0), [
            Part("hip_bracket", "box", (0.055, 0.045, 0.08), (-0.0385, 0.004, 0), 0.25, collide=False),
            _motor("hip_pitch_motor", a["hip_pitch"], (0, p.y_leg - 0.055, 0), "y", False)]),
        "thigh": ("hip", "hip_pitch", "y", (0, p.y_leg - 0.055, 0), [
            # Single-sided plate outboard of both motors, so the upright thigh clears the hip-roll motor.
            Part("thigh_link", "box", (0.060, 0.026, p.thigh + 0.06), (0, 0.042, -p.thigh / 2), 0.45),
            _motor("knee_motor", a["knee"], (0, 0, -p.thigh), "y")]),
        "shank": ("thigh", "knee", "y", (0, 0, -p.thigh), [
            Part("knee_output_plate", "box", (0.070, 0.008, 0.130), (0, -0.0325, -0.030), 0.08),   # bolts to the motor output, inboard
            Part("shank_link", "box", (0.050, 0.036, p.shank - 0.031), (0, 0, -0.061 - (p.shank - 0.031) / 2), 0.27),
            _motor("rear_hub_motor", a["rear_wheel"], (0, y_wr, -p.shank), "y", False)]),
        "rwheel": ("shank", "rear_wheel", "y", (0, y_wr, -p.shank), [
            Part("rear_wheel", "cyl", (2 * zr, fw), (0, 0, 0), 0.45, "y", "wheel")]),
    }
    front = {
        "shoulder": ("trunk", "sh_pitch", "y", (tl, p.y_arm - 0.075, 0), [
            Part("shoulder_bracket", "box", (0.05, 0.045, 0.07), (0, -0.003, 0), 0.20, collide=False),
            _motor("sh_roll_motor", a["sh_roll"], (0, 0.075, 0), "x", False)]),
        "shroll": ("shoulder", "sh_roll", "x", (0, 0.075, 0), [
            _motor("arm_yaw_motor", a["arm_yaw"], (0, 0, -0.085), "z")]),
        "upper": ("shroll", "arm_yaw", "z", (0, 0, 0), [
            Part("upper_link", "box", (0.052, 0.044, p.upper - 0.165), (0, 0, -0.112 - (p.upper - 0.165) / 2), 0.30),
            _motor("elbow_motor", a["elbow"], (0, 0, -p.upper), "y")]),
        "fore": ("upper", "elbow", "y", (0, 0, -p.upper), [
            Part("elbow_output_plate", "box", (0.060, 0.008, 0.115), (0, 0.0325, -0.027), 0.06),
            Part("fore_link", "box", (0.045, 0.036, p.fore - 0.089), (0, 0, -0.054 - (p.fore - 0.089) / 2), 0.14),
            # Sleeve around the wrist motor. The hub motor bolts to its outboard face, so wheel load goes
            # wheel -> hub motor bearing -> sleeve -> forearm and never through the wrist motor.
            Part("wrist_housing", "box", (0.070, a["wrist"].length, 0.070), (0, 0, -p.fore), 0.10),
            _motor("wrist_motor", a["wrist"], (0, 0, -p.fore), "y", False),
            _motor("front_hub_motor", a["front_wheel"], (0, y_wf, -p.fore), "y", False)]),
        "hand": ("fore", "wrist", "y", (0, y_hand, -p.fore), [
            Part("hand_adapter", "box", (0.05, 0.045, 0.04), (0, 0.0078, 0), 0.08, collide=False),   # reaches the wrist motor
            Part("hand", "box", (p.hand_w, p.hand_t, p.hand_len),
                 (0, 0, -p.hand_adapter - p.hand_len / 2), 0.39 + p.payload, kind="hand")]),
        "fwheel": ("fore", "front_wheel", "y", (0, y_wf, -p.fore), [
            Part("front_wheel", "cyl", (2 * zr, fw), (0, 0, 0), 0.45, "y", "wheel")]),
    }
    return trunk, rear, front


def total_mass(p: Params):
    trunk, rear, front = bodies(p)
    limb = sum(x.mass for d in (rear, front) for b in d.values() for x in b[4])
    return sum(x.mass for x in trunk) + 2 * limb


if __name__ == "__main__":
    p = Params()
    print(f"total mass {total_mass(p):.2f} kg")
    n = {}
    for j, a in p.act.items():
        n[a.name] = n.get(a.name, 0) + 2
    price = sum(k * {x.name: x for x in p.act.values()}[m].price_usd for m, k in n.items())
    print("actuators", n, f"${price:.0f}")
