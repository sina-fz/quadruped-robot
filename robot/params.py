"""Single source of truth for the robot.

The MuJoCo model, the CAD envelopes and the bill of materials are all generated
from this file, so masses and dimensions cannot drift apart.

Frame (every joint at 0): trunk horizontal, x = forward in 4-wheel mode, y = left,
z = up, all four limbs hanging straight down. Standing up is a +90 deg nose-up
pitch, so the belly becomes the chest and the front limbs become arms.
Units: m, kg, N.m, rad unless a name says otherwise.
"""
import math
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
RS04 = Actuator("RS04", 1.510, 0.120, 0.0527, 120, 35, 28.5, 0.04,
                ((0, 200), (10, 190), (40, 184), (60, 160), (80, 148), (120, 95)), 2.10, 0.16, 255, _RS)
RS06 = Actuator("RS06", 0.615, 0.088, 0.0505, 36, 11, 8, 0.012,
                ((0, 480), (5, 430), (11, 426), (20, 390), (30, 320), (36, 280)), 1.10, 0.23, 210, _RS)

JOINT_ACTUATOR = {
    "hip_roll": RS03, "hip_pitch": RS04, "knee": RS04, "rear_wheel": RS06,
    "sh_pitch": RS03, "sh_roll": RS03, "arm_yaw": RS06, "elbow": RS03,
    "wrist": RS00, "front_wheel": RS06,
}
# N.m, set inside the motor, where it can be lower than what the motor could do. The hand is printed plastic: at full torque
# the hinge motor could tear its screws out (strength.py). The robot itself never needs more than about 5.
TORQUE_LIMIT = {"wrist": 8.0}
# Degrees.
JOINT_RANGE = {
    "hip_roll": (-25, 25), "hip_pitch": (-115, 75), "knee": (-145, 5),
    "sh_pitch": (-140, 100), "sh_roll": (-20, 100), "arm_yaw": (-90, 90),
    "elbow": (-5, 115), "wrist": (-10, 181),        # 181: the folded hand rests on the back wall of its slot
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
    y_arm: float = 0.2385      # front limb plane (wider, so arms pass outside the knees)
    trunk_w: float = 0.117     # narrow, so the hip motors have room to swing sideways
    trunk_h: float = 0.13
    battery_x: float = 0.10    # battery centre, measured from the hip axis
    # Aero Hand Open, measured on the maker's CAD and jointed model with the thumb folded across the palm. The palm alone is 95 x 53.5 mm.
    hand_len: float = 0.198
    hand_w: float = 0.118
    hand_t: float = 0.061
    hand_x: float = -0.0113    # centre of that box, from the hinge axis: shifted towards the open side of the slot
    hand_fx: float = -0.0169   # centre of the hand's mounting flange (4 x M3 on 38 mm)
    hand_flange_y: float = -0.0561
    hand_adapter: float = 0.025   # hinge axis to the hand's mounting face
    payload: float = 0.0       # kg held in EACH hand
    extra_mass: float = 0.0    # kg of unplanned trunk mass (robustness test)
    cover_wall: float = 0.0    # m, wall of the printed covers in skin.py. 0 = looks only, no weight
    act: dict = field(default_factory=lambda: dict(JOINT_ACTUATOR))

    def peak(self, joint):
        """The most torque a joint may use."""
        return min(self.act[joint].peak, TORQUE_LIMIT.get(joint, 1e9))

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
    bore: float = 0.0   # hole through a cylinder. The physics ignores it; the CAD and the mass do not
    wall: float = 0.0   # wall of a rectangular tube; 0 = solid
    along: str = "z"    # which way the tube runs
    holes: tuple = ()   # round holes through a plate: (how far off-centre on its two other axes, diameter)
    cuts: tuple = ()    # what is cut out of it: (axis, centre, diameter, length, diameter of the core that stays) or ("box", centre, sizes)
    cap: tuple = ()     # motors: (diameter of the rear cover, its length, which end it is on)


ALU, STEEL = 2700.0, 7800.0      # kg/m^3


def metal(name, shape, size, pos, axis="z", bore=0.0, wall=0.0, fill=1.0, collide=True, along="z", extra=0.0, rho=ALU, holes=()):
    """A structural part whose mass is its volume x density. fill: share left after lightening pockets.
    along: which way a tube runs. extra: end plugs and welds, kg."""
    if shape == "box":
        v = math.prod(size)
        if wall:
            v -= math.prod(s if "xyz"[i] == along else s - 2 * wall for i, s in enumerate(size))
        v -= sum(math.pi / 4 * h[-1] ** 2 * min(size) for h in holes)
    else:
        v = math.pi / 4 * (size[0] ** 2 - bore ** 2) * size[1]
    return Part(name, shape, tuple(size), tuple(pos), v * rho * fill + extra, axis, "structure", collide, bore, wall, along, holes)


def _motor(name, act, pos, axis, collide=True, sign=1):
    """sign: which way the turning face points along the axis."""
    f = MOTOR_FACES[act.name]
    return Part(name, "cyl", (act.dia, act.length), pos, act.mass, axis, "actuator", collide,
                cap=(f["cap"], act.length - f["plane"], -sign) if f["cap"] else ())


# ---- how each motor is bolted on ------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Face:
    """Screw pattern, measured in RobStride's STEP files and manuals (see docs/build.md)."""
    n: int
    screw: float        # m, thread diameter
    circle: float       # m, bolt circle
    angles: tuple = ()  # degrees; empty = evenly spaced


# out: the turning face. back: the free threaded holes on the rear of the housing. plane: turning face to the rear mounting surface.
# cap: the round cover that sticks out behind that surface, so a flat plate cannot reach the holes and needs a ring.
# deep: usable thread (back, out), starting this far below the surface: (back, out).
#        RS04 front: the maker's drawing says 6.5 mm, the 3D model 3.5. The short one is used here, so the screws fit either way.
# bumps: what else stands up from that surface, so the bracket needs a pocket there: (angles, radius, pocket diameter, pocket depth).
#        On the RS03 and RS06 these are the heads of the motor's own screws, on the RS04 the plug.
# still: a raised ring of the housing, level with the turning face, that does NOT turn: (inner, outer diameter). What bolts to the turning
#        face gets a groove there, or it would rub.
# pins: steel pins that stand out of the turning face and carry the torque with the screws: (angles, distance from the shaft, diameter, height).
# plug: power and data come out here: (angles, distance from the shaft, behind the turning face, width, height). There are two, for a chain.
GROOVE = 0.001          # m, depth of that groove
PLUG = 0.017            # m, room for a plug whose wires bend right behind it
MOTOR_FACES = {
    "RS00": dict(out=Face(6, .003, .027), back=Face(4, .003, .038, (45, 135, 225, 315)), plane=.0521, cap=0.0, deep=(.004, .005), skip=(0, 0), bumps=(), still=(), plug=((0, 180), .0285, .0405, .017, .008)),
    "RS03": dict(out=Face(6, .004, .03036), back=Face(4, .004, .098, (22.5, 157.5, 202.5, 337.5)), plane=.0420, cap=.0803, deep=(.008, .006), skip=(.0025, 0),
                 bumps=((67.5, 112.5, 247.5, 292.5), .049, .0080, .0043), still=(.059, .070), plug=((0, 180), .0383, .0522, .029, .0080)),
    "RS04": dict(out=Face(9, .005, .036, (15, 45, 75, 135, 165, 195, 255, 285, 315)), back=Face(10, .004, .106, tuple(15 + 36 * i for i in range(10))), plane=.0395, cap=.0950, deep=(.006, .0035), skip=(0, 0),
                 bumps=((-75,), .053, .0245, .0135), still=(.060, .1205), pins=((105, 225, 345), .01793, .006, .00325),
                 plug=((-75,), .060, .0460, .018, .010)),
    "RS06": dict(out=Face(6, .004, .024), back=Face(4, .003, .082, (67.5, 112.5, 247.5, 292.5)), plane=.0345, cap=.0702, deep=(.008, .006), skip=(.002, 0),
                 bumps=((22.5, 157.5, 202.5, 337.5), .041, .0066, .0033), still=(.048, .052), plug=((90, 270), .0331, .0417, .018, .009)),
}


def on_motor(motor, sign, angle, radius, behind):
    """A point on a motor, in the frame of the body it is bolted to: angle in the motor's own frame, distance behind its turning face."""
    k = "xyz".index(motor.axis)
    i, h = [c for c in range(3) if c != k]
    hand = sign if motor.axis == "y" else -sign        # looking at the back of the motor, angles run the other way
    X = list(motor.pos)
    X[k] += sign * (motor.size[1] / 2 - behind)
    X[i] += radius * math.cos(math.radians(angle)); X[h] += hand * radius * math.sin(math.radians(angle))
    return X


@dataclass(frozen=True)
class Mount:
    """One joint. The motor's housing is bolted to `held`, and its turning face to `turns`."""
    body: str           # body the housing belongs to
    motor: str
    held: str           # part the rear screws go through
    child: str          # body that turns
    turns: str          # part bolted to the turning face
    sign: int           # which way the turning face points along the motor's axis
    turn: float = 0.0   # degrees the motor's housing is rotated about its shaft
    spin: float = 0.0   # degrees the shaft is rotated when the turning part is screwed on
    wire: int = 0       # which of the motor's plugs is used


MOUNTS = {
    "hip_roll": Mount("trunk", "hip_roll_motor_L", "rear_bulkhead", "hip", "hip_flange", 1),
    "hip_pitch": Mount("hip", "hip_pitch_motor", "hip_ring", "thigh", "thigh_hub", 1, 3, 3),
    "knee": Mount("thigh", "knee_motor", "knee_ring", "shank", "knee_output_plate", -1, 6, 6),
    "rear_wheel": Mount("shank", "rear_hub_motor", "rear_hub_ring", "rwheel", "rear_web", 1, 90),
    "sh_pitch": Mount("trunk", "sh_pitch_motor_L", "shoulder_ring_L", "shoulder", "shoulder_flange", 1, 0, 30, 1),
    "sh_roll": Mount("shoulder", "sh_roll_motor", "roll_ring", "shroll", "arm_plate", 1),
    "arm_yaw": Mount("shroll", "arm_yaw_motor", "yaw_ring", "upper", "yaw_plate", -1),
    "elbow": Mount("upper", "elbow_motor", "elbow_ring", "fore", "elbow_output_plate", 1, 90, wire=1),
    "wrist": Mount("fore", "wrist_motor", "wrist_wall", "hand", "hinge_disc", -1, 0, 30),
    "front_wheel": Mount("fore", "front_hub_motor", "front_hub_ring", "fwheel", "front_web", 1, 90),
}

# Shapes that are machined or welded into one part. The real part count is this list plus the parts not named here.
ONE_PIECE = {
    "frame": ("rear_bulkhead", "rear_cage", "keel_top", "keel_web", "keel", "hip_front_plate", "spine_top", "spine_side_L", "spine_side_R", "front_plate"),
    "hatch": ("hatch_plate", "hatch_lip_L", "hatch_lip_R"),
    "shell_back": ("shell_back_plate", "shell_back_L", "shell_back_R"), "shell_front": ("shell_front_plate", "shell_front_L", "shell_front_R"),
    "yoke": ("shoulder_yoke", "yoke_back", "yoke_front"), "head": ("neck", "head_back", "sensor_head"),
    "shoulder_mount_L": ("shoulder_plate_L", "shoulder_ring_L"), "shoulder_mount_R": ("shoulder_plate_R", "shoulder_ring_R"),
    "bearing_block_L": ("hip_block_L", "hip_boss_L"), "bearing_block_R": ("hip_block_R", "hip_boss_R"),
    "hip_bracket": ("hip_flange", "hip_lug", "hip_ring", "hip_pin", "hip_journal"),
    "thigh_tube": ("thigh_link", "thigh_hub", "knee_plate", "knee_ring"),
    "knee_arm": ("knee_output_plate", "knee_spacer"),
    "shank_tube": ("shank_link", "shank_head", "rear_hub_ring"),
    "shoulder_bracket": ("shoulder_flange", "shoulder_arm", "shoulder_tab", "roll_ring"),
    "arm_bracket": ("arm_plate", "arm_shelf", "yaw_ring"),
    "upper_arm": ("yaw_plate", "upper_link", "elbow_tab", "elbow_ring"),
    "elbow_arm": ("elbow_output_plate", "elbow_spacer"),
    "forearm": ("fore_link", "fore_head", "wrist_housing", "wrist_wall", "front_hub_ring"),
    "hand_slot": ("tray_side", "tray_back", "tray_cheek", "cheek_end", "cheek_boss"),
    "hand_hinge": ("hinge_disc", "hinge_arm", "hinge_rib_1", "hinge_rib_2", "hinge_pin", "hand_shelf"),
    "rear_hub": ("rear_web", "rear_web_rim"), "front_hub": ("front_web", "front_web_rim"),
}


def piece_of(name):
    """The real part that a shape belongs to."""
    return next((k for k, v in ONE_PIECE.items() if name in v), name)


@dataclass(frozen=True)
class Fix:
    """Screws that hold two brackets together."""
    n: int
    thread: float           # m
    circle: float = 0.0     # m, if they sit on a circle
    at: tuple = ()          # exact places in the plane where the parts meet; empty = spread out in rows
    sunk: bool = False      # the head is countersunk, because something else sits on top of it
    nut: bool = False       # thin sheet: threads into a rivet nut


# (part the screw passes through, part it threads into). A pair that ends in _L exists on the right side too. Motor screws are in MOTOR_FACES.
SCREWED = {
    ("front_plate", "yoke_back"): Fix(8, .005), ("shoulder_plate_L", "shoulder_yoke"): Fix(4, .005), ("neck", "yoke_front"): Fix(4, .004, .034),
    ("hip_block_L", "hip_front_plate"): Fix(4, .005, at=((.019, -.018), (.019, .018), (.031, -.018), (.031, .018))),
    ("hatch_lip_L", "spine_side_L"): Fix(8, .003, at=tuple((.020 + .0455 * i, -.0295) for i in range(8)), sunk=True),
    ("shell_back_L", "spine_side_L"): Fix(4, .003), ("shell_front_L", "hatch_lip_L"): Fix(4, .003, at=tuple((.100 + .070 * i, -.0205) for i in range(4)), nut=True),
    ("knee_spacer", "shank_link"): Fix(4, .005), ("elbow_spacer", "fore_link"): Fix(4, .005),
    ("tray_side", "fore_link"): Fix(6, .003, nut=True), ("hand_plate", "hand"): Fix(4, .003, .038, sunk=True),
    ("hand_shelf", "hand_plate"): Fix(4, .004, at=((-.037, -.074), (-.037, -.0395), (-.0145, -.074), (-.0145, -.0395))),
    ("rear_web_rim", "rear_wheel"): Fix(8, .004), ("front_web_rim", "front_wheel"): Fix(8, .004),
}
PRESSED = (("hip_boss_L", "hip_bearing_L"), ("hip_boss_R", "hip_bearing_R"), ("cheek_boss", "hinge_bearing"))
STRAPPED = (("spine_side_L", "battery_13s"), ("spine_side_L", "compute_power_can"), ("spine_top", "wiring"))      # on foam pads
# Joints whose load would bend the motor too much: a pin on the turning part runs in a second bearing on the other side.
SECOND_BEARING = {"hip_roll": ("hip_journal", "hip_bearing_L"), "wrist": ("hinge_pin", "hinge_bearing")}


def bodies(p: Params):
    """Body tree: name -> (parent, joint kind, joint axis, offset from parent, parts).

    Limb bodies are defined for the LEFT side (+y); the generators mirror them. Parts of one body are bolted together,
    so they must touch. robot/connected.py checks that, and that every motor is really bolted on at both ends.
    """
    a = p.act
    F = {j: MOTOR_FACES[x.name] for j, x in a.items()}
    half = {j: x.length / 2 for j, x in a.items()}
    rear = lambda j: half[j] - F[j]["plane"]           # rear mounting surface, measured from the motor's centre towards the turning face
    tl = p.trunk

    # ---- body
    x_hr, y_hr = -0.095, 0.055                         # hip roll motor
    x_face, x_back = x_hr + half["hip_roll"], x_hr + rear("hip_roll")
    y_sp = 0.072                                       # shoulder pitch motor
    top = 0.055                                        # top of the spine frame
    ys, sl, sx = 0.055, tl - 0.085, 0.012 + (tl - 0.085) / 2      # spine: half width, length, centre
    LR = (("L", 1), ("R", -1))

    def shell(n, z_plate, z0, z1, y):
        """One half of the printed shell: a flat plate and two sides."""
        kw = dict(rho=1250.0, fill=1.6)
        return [metal(f"shell_{n}_plate", "box", (tl - 0.13, 2 * y + 0.003, 0.0015), (tl / 2, 0, z_plate + 0.0002), **kw),
                *(metal(f"shell_{n}_{s}", "box", (tl - 0.13, 0.0015, z1 - z0), (tl / 2, sy * (y + 0.00075), (z0 + z1) / 2), **kw) for s, sy in LR)]

    trunk = [
        # Battery and electronics sit in an aluminium channel. A hatch on the belly closes it: 16 screws and both can come out.
        metal("spine_top", "box", (sl, 2 * ys, 0.004), (sx, 0, top - 0.002), fill=0.85),
        *(metal(f"spine_side_{s}", "box", (sl, 0.004, 0.086), (sx, sy * (ys - 0.002), 0.008), fill=0.85) for s, sy in LR),
        metal("front_plate", "box", (0.008, 2 * ys, 0.09), (tl - 0.069, 0, 0.01), fill=0.8),                    # closes the end; the shoulders screw to it
        metal("hatch_plate", "box", (sl, 2 * ys + 0.004, 0.002), (sx, 0, -0.036)),
        *(metal(f"hatch_lip_{s}", "box", (sl, 0.002, 0.022), (sx, sy * (ys + 0.001), -0.026)) for s, sy in LR),
        # Shoulder block: a short tube between the two shoulder motors.
        metal("shoulder_yoke", "box", (0.121, 0.086, 0.100), (tl - 0.0045, 0, 0.005), wall=0.006, along="x", fill=0.6),
        metal("yoke_back", "box", (0.010, 0.086, 0.100), (tl - 0.060, 0, 0.005), fill=0.6),
        metal("yoke_front", "box", (0.006, 0.086, 0.100), (tl + 0.053, 0, 0.005), fill=0.5),
        # Hips. The two roll motors bolt to the bulkhead. The keel and the top plates carry that load into the spine.
        metal("rear_bulkhead", "box", (0.006, 0.216, 0.103), (x_back - 0.003, 0, 0.0035), fill=0.9,
              holes=((y_hr, -0.0035, 0.0809), (-y_hr, -0.0035, 0.0809))),                                             # for the motors' rear covers
        metal("rear_cage", "box", (-0.0655 - x_back + 0.006, 0.200, 0.006), ((x_back - 0.006 - 0.0655) / 2, 0, top + 0.003), fill=0.8),
        metal("keel_top", "box", (0.1205, 0.090, 0.006), (-0.0050, 0, top + 0.003), fill=0.8),               # narrow, so the hips can roll
        metal("keel_web", "box", (-0.050 - x_back, 0.003, 0.100), ((x_back - 0.050) / 2, 0, 0.005), collide=False),        # passes between the motors
        metal("keel", "box", (0.0522, 0.020, 0.100), (-0.0239, 0, 0.005), wall=0.003, along="z"),            # ends early: the hip motors need the room to go in
        metal("hip_front_plate", "box", (0.010, 0.104, 0.090), (0.007, 0, 0.010), fill=0.8),
        # The front hip bearings sit in blocks of their own. Without that, the hip could never be put in: it is longer than the gap it lives in.
        *(metal(f"hip_block_{s}", "box", (0.012, 0.043, 0.051), (-0.004, sy * 0.0335, 0), collide=False) for s, sy in LR),
        *(metal(f"hip_boss_{s}", "cyl", (0.051, 0.012), (-0.004, sy * y_hr, 0), "x", bore=0.035, collide=False) for s, sy in LR),
        *(metal(f"hip_bearing_{s}", "cyl", (0.035, 0.011), (-0.004, sy * y_hr, 0), "x", bore=0.015, collide=False, rho=STEEL, fill=0.7) for s, sy in LR),   # 6202
        # Printed shell in two halves, because a closed one would not go over the shoulders. fill 1.6 stands for its ribs.
        *shell("back", 0.074, -0.014, 0.0735, ys), *shell("front", -0.0545, -0.054, -0.015, ys + 0.002),
        Part("battery_13s", "box", (0.172, 0.100, 0.078), (p.battery_x, 0, 0.01), 2.90, kind="electronics", collide=False),
        Part("compute_power_can", "box", (0.123, 0.100, 0.075), (tl - 0.1435, 0, 0.01), 0.90, kind="electronics", collide=False),
        Part("wiring", "box", (tl * 0.65, 0.10, 0.014), (tl / 2, 0, 0.0635), 0.80, kind="electronics", collide=False),
        # The head is a box that is open at the front until the visor goes on. Its four screws go in through that opening.
        metal("neck", "cyl", (0.050, 0.004), (tl + 0.058, 0, 0.013), "x", bore=0.018, collide=False),
        metal("head_back", "box", (0.003, 0.114, 0.084), (tl + 0.0615, 0, 0.02), fill=0.6, collide=False),
        Part("sensor_head", "box", (0.10, 0.12, 0.09), (tl + 0.11, 0, 0.02), 0.36, kind="electronics", wall=0.003, along="x"),
    ]
    if p.extra_mass:
        trunk.append(Part("extra_mass", "box", (0.1, 0.1, 0.05), (tl / 2, 0, 0.01), p.extra_mass, collide=False))
    ring = lambda name, j, pos, axis, h, fill=0.6, od=None: metal(
        name, "cyl", (od or {"RS03": .110, "RS04": .118, "RS06": .092}[a[j].name], h), pos, axis, bore=F[j]["cap"] + 0.0006, fill=fill, collide=False)
    y_sb = y_sp + rear("sh_pitch")

    def wheel(n):
        """Tyre and rim around the motor, and the web that carries them: it bolts to the turning face, outside the motor."""
        h = half[f"{n}_wheel"]
        web = [metal(f"{n}_web", "cyl", (0.152, 0.005), (0, h + 0.0025, 0), "y", fill=0.33, collide=False),
               metal(f"{n}_web_rim", "cyl", (0.152, h - p.wheel_w / 2), (0, (h + p.wheel_w / 2) / 2, 0), "y", bore=0.128, collide=False)]
        return [Part(f"{n}_wheel", "cyl", (2 * p.wheel_r, p.wheel_w), (0, 0, 0), 0.45 - sum(x.mass for x in web), "y", "wheel", bore=0.128)] + web

    for s, sy in (("L", 1), ("R", -1)):
        trunk.append(_motor(f"hip_roll_motor_{s}", a["hip_roll"], (x_hr, sy * y_hr, 0.0), "x", False))
        trunk.append(_motor(f"sh_pitch_motor_{s}", a["sh_pitch"], (tl, sy * y_sp, 0.0), "y", False, sy))
        trunk.append(metal(f"shoulder_plate_{s}", "box", (0.116, 0.006, 0.100), (tl, sy * 0.046, 0.005), fill=0.6, collide=False))     # its corners reach past the motor, to the screws
        trunk.append(ring(f"shoulder_ring_{s}", "sh_pitch", (tl, sy * (0.043 + y_sb) / 2, 0.0), "y", y_sb - 0.043, 0.5))

    # ---- back leg. Origin of each body is its joint axis.
    y_hp = p.y_leg - y_hr                              # hip pitch motor, from the roll axis
    y_hb = y_hp + rear("hip_pitch")
    y_wr = 0.018 + half["rear_wheel"]                  # the wheel motor sits outboard of the shank, inside the wheel
    zr, fw = p.wheel_r, p.wheel_w
    y_kb = -rear("knee")                               # the knee motor's turning face points inboard
    S = p.shank
    rear_leg = {
        "hip": ("trunk", "hip_roll", "x", (0, y_hr, 0), [
            # One machined L. A flange on the roll motor, a ring behind the pitch motor, and a front pin in a second bearing.
            metal("hip_flange", "box", (0.008, 0.0625, 0.064), (x_face + 0.004, y_hb - 0.0625 / 2, 0), collide=False),
            metal("hip_lug", "box", (0.012, 0.018, 0.064), (x_face + 0.006, y_hb - 0.009, 0), fill=0.8, collide=False),
            ring("hip_ring", "hip_pitch", (0, y_hb - 0.00625, 0), "y", 0.0125, 1.0),
            metal("hip_pin", "cyl", (0.022, 0.0472), (x_face + 0.008 + 0.0472 / 2, 0, 0), "x", bore=0.012, collide=False),
            metal("hip_journal", "cyl", (0.015, 0.0120), (x_face + 0.0552 + 0.0120 / 2, 0, 0), "x", bore=0.008, collide=False),
            _motor("hip_pitch_motor", a["hip_pitch"], (0, y_hp, 0), "y", False)]),
        "thigh": ("hip", "hip_pitch", "y", (0, y_hp, 0), [
            # Single-sided tube outboard of both motors, so the upright thigh clears the hip-roll motor.
            replace(metal("thigh_link", "box", (0.060, 0.026, p.thigh + 0.06), (0, half["hip_pitch"] + GROOVE + 0.013, -p.thigh / 2), wall=0.0025, extra=0.02),
                    cuts=(("y", (0, half["hip_pitch"] + 0.0257, 0), 0.050, 0.0045, 0),)),                       # opening for the nine hip screws
            metal("thigh_hub", "cyl", (0.060, 0.0125), (0, half["hip_pitch"] + 0.00625, 0), "y", fill=0.9, collide=False),
            metal("knee_plate", "cyl", (0.118, 0.006), (0, half["knee"] + 0.003, -p.thigh), "y", bore=0.030, fill=0.7, collide=False),        # backs the whole ring
            ring("knee_ring", "knee", (0, (y_kb + half["knee"]) / 2, -p.thigh), "y", half["knee"] - y_kb),
            _motor("knee_motor", a["knee"], (0, 0, -p.thigh), "y", sign=-1)]),
        "shank": ("thigh", "knee", "y", (0, 0, -p.thigh), [
            metal("knee_output_plate", "box", (0.060, 0.0085, 0.137), (0, -half["knee"] - 0.00425, -0.0385), fill=0.85),
            metal("knee_spacer", "box", (0.050, half["knee"] - 0.018, 0.044), (0, -(half["knee"] + 0.018) / 2, -0.085), fill=0.7),                # joins the plate to the tube
            metal("shank_link", "box", (0.050, 0.036, S - 0.018), (0, 0, -0.063 - (S - 0.018) / 2), wall=0.002, extra=0.02),
            metal("shank_head", "box", (0.046, 0.012, 0.044), (0, -0.010, -0.085), collide=False),                # block inside the tube, for the threads
            ring("rear_hub_ring", "rear_wheel", (0, (0.018 + y_wr + rear("rear_wheel")) / 2, -S), "y", y_wr + rear("rear_wheel") - 0.018),
            _motor("rear_hub_motor", a["rear_wheel"], (0, y_wr, -S), "y", False)]),
        "rwheel": ("shank", "rear_wheel", "y", (0, y_wr, -S), [
            *wheel("rear")]),
    }

    # ---- front limb: leg while driving, arm while standing
    y_ro = p.y_arm - 0.154                             # roll motor, from the shoulder body's origin (which is 154 mm out)
    y_fl = y_sp + half["sh_pitch"] - 0.154             # turning face of the pitch motor
    x_ro, x_rb = half["sh_roll"], rear("sh_roll")
    z_yt = -0.0657                                     # top of the yaw motor, under the roll motor
    z_yaw = z_yt - half["arm_yaw"]
    z_yo = z_yaw - half["arm_yaw"]                     # turning face of the yaw motor
    U, L = p.upper, p.fore
    y_eb = rear("elbow")
    w = half["wrist"]
    wall = 0.005                                       # the wrist motor and the wheel motor bolt to the two sides of this wall
    y_wf = w + wall + half["front_wheel"]
    arm_in, arm_out = y_fl + 0.006, y_ro - 0.057       # shoulder tube: from the flange to just short of the roll motor
    hf, hb = p.hand_flange_y, -w - 0.004               # hb: outer face of the hand, which passes 4 mm from the motor
    y_hc = hb - p.hand_t / 2                           # centre of the hand
    y_ch = hb - p.hand_t - 0.003                       # inside of the cheek plate
    arm = -y_ch - 0.003 - w - 0.006                    # hinge arm, from the disc to 3 mm short of the cheek
    x_tray = -(p.hand_x + p.hand_w / 2) - 0.0035       # back wall of the slot, forearm frame
    t = 0.002                                          # the slot is one bent sheet
    z_t0, z_t1 = -L + 0.040, -0.080                    # the slot, from just above the wrist to below the elbow motor
    zc, zl = (z_t0 + z_t1) / 2, z_t1 - z_t0
    front = {
        "shoulder": ("trunk", "sh_pitch", "y", (tl, 0.154, 0), [
            metal("shoulder_flange", "box", (0.056, 0.006, 0.056), (0, y_fl + 0.003, 0), collide=False),
            metal("shoulder_arm", "box", (0.042, arm_out - arm_in, 0.060), (0, (arm_in + arm_out) / 2, 0), wall=0.003, along="y"),
            metal("shoulder_tab", "box", (0.012, 0.025, 0.060), (x_rb - 0.006, arm_out + 0.0025, 0), collide=False),   # joins the tube to the ring
            ring("roll_ring", "sh_roll", (x_rb - 0.004, y_ro, 0), "x", 0.008, 1.0),
            _motor("sh_roll_motor", a["sh_roll"], (0, y_ro, 0), "x", False)]),
        "shroll": ("shoulder", "sh_roll", "x", (0, y_ro, 0), [
            metal("arm_plate", "box", (0.008, 0.044, 0.022 - z_yt), (x_ro + 0.004, 0, (0.022 + z_yt) / 2)),
            metal("arm_shelf", "cyl", (0.088, 0.006), (0, 0, z_yt + 0.003), "z", fill=0.8, collide=False),
            ring("yaw_ring", "arm_yaw", (0, 0, (z_yt + z_yaw - rear("arm_yaw")) / 2), "z", z_yt - z_yaw + rear("arm_yaw")),
            _motor("arm_yaw_motor", a["arm_yaw"], (0, 0, z_yaw), "z", sign=-1)]),
        "upper": ("shroll", "arm_yaw", "z", (0, 0, 0), [
            metal("yaw_plate", "box", (0.052, 0.044, 0.006), (0, 0, z_yo - 0.003)),
            metal("upper_link", "box", (0.052, 0.044, U - 0.059 + z_yo), (0, 0, (z_yo - 0.006 - U + 0.053) / 2), wall=0.0025, extra=0.02),
            ring("elbow_ring", "elbow", (0, y_eb - 0.004, -U), "y", 0.008, 1.0),
            metal("elbow_tab", "box", (0.052, 0.008, 0.026), (0, y_eb - 0.004, -U + 0.055), collide=False),            # joins the tube to the ring
            _motor("elbow_motor", a["elbow"], (0, 0, -U), "y")]),
        "fore": ("upper", "elbow", "y", (0, 0, -U), [
            metal("elbow_output_plate", "box", (0.050, 0.008, 0.111), (0, half["elbow"] + 0.004, -0.035), fill=0.85),
            metal("elbow_spacer", "box", (0.045, half["elbow"] - 0.018, 0.034), (0, (half["elbow"] + 0.018) / 2, -0.0735), fill=0.7),
            metal("fore_link", "box", (0.045, 0.036, L - 0.0813), (0, 0, -0.0585 - (L - 0.0813) / 2), wall=0.002, extra=0.01),   # cut round at the wrist and welded to the sleeve
            metal("fore_head", "box", (0.041, 0.012, 0.034), (0, 0.010, -0.0735), collide=False),                 # block inside the tube, for the threads
            # Wrist. The hinge motor sits in a sleeve and bolts to the wall from the wheel side; then the wheel motor goes on
            # over those screws. Wheel load goes wheel -> its motor -> ring -> wall -> forearm, never through the hinge motor.
            metal("wrist_housing", "cyl", (0.064, 2 * w), (0, 0, -L), "y", bore=a["wrist"].dia + 0.0004, fill=0.9),
            metal("wrist_wall", "box", (0.050, wall, 0.094), (0, w + wall / 2, -L)),
            ring("front_hub_ring", "front_wheel", (0, (w + wall + y_wf + rear("front_wheel")) / 2, -L), "y", half["front_wheel"] + rear("front_wheel")),
            _motor("wrist_motor", a["wrist"], (0, 0, -L), "y", False, -1),
            _motor("front_hub_motor", a["front_wheel"], (0, y_wf, -L), "y", False),
            # The slot: one bent aluminium sheet, bolted to the forearm. Its inner side is the cheek that holds the far end of the hinge.
            metal("tray_side", "box", (0.0225 - x_tray, t, zl), ((0.0225 + x_tray) / 2, -0.018 - t / 2, zc), fill=0.6, collide=False),
            metal("tray_back", "box", (t, -0.018 - y_ch + t, zl), (x_tray - t / 2, (-0.018 + y_ch - t) / 2, zc), fill=0.6),
            metal("tray_cheek", "box", (0.022 - x_tray, t, zl), ((0.022 + x_tray) / 2, y_ch - t / 2, zc), fill=0.6),
            metal("cheek_end", "box", (0.036, t, 0.058), (0, y_ch - t / 2, -L + 0.0110), fill=0.85),
            metal("cheek_boss", "cyl", (0.028, 0.005), (0, y_ch - 0.0025, -L), "y", bore=0.018, collide=False),
            metal("hinge_bearing", "cyl", (0.018, 0.004), (0, y_ch - t - 0.0005, -L), "y", bore=0.012, collide=False, rho=STEEL, fill=0.7)]),   # 6701
        "hand": ("fore", "wrist", "y", (0, 0, -L), [
            # The hinge bracket: disc on the motor, arm across, pin in the cheek bearing, and a shelf the hand bolts to.
            metal("hinge_disc", "cyl", (0.041, 0.006), (0, -w - 0.003, 0), "y", collide=False),
            # The arm is one block with a channel under it: the channel lets a screwdriver reach the sixth disc screw.
            metal("hinge_arm", "box", (0.016, arm, 0.021), (0, y_ch + 0.003 + arm / 2, 0), collide=False),
            *(metal(f"hinge_rib_{i}", "box", (0.0045, arm, 0.0065), (x, y_ch + 0.003 + arm / 2, -0.01375), collide=False) for i, x in ((1, -0.00575), (2, 0.00575))),
            metal("hinge_pin", "cyl", (0.012, 0.0075), (0, y_ch + 0.003 - 0.00375, 0), "y", bore=0.007, collide=False),   # hollow, for the hand's cable
            metal("hand_shelf", "box", (0.052, 0.050, 0.004), (p.hand_fx, hf, -p.hand_adapter + 0.006), fill=0.8, collide=False),
            metal("hand_plate", "box", (0.052, 0.050, 0.004), (p.hand_fx, hf, -p.hand_adapter + 0.002), fill=0.8, collide=False),       # screwed to the hand first
            Part("hand", "box", (p.hand_w, p.hand_t, p.hand_len), (p.hand_x, y_hc, -p.hand_adapter - p.hand_len / 2), 0.39 + p.payload, kind="hand")]),
        "fwheel": ("fore", "front_wheel", "y", (0, y_wf, -L), [
            *wheel("front")]),
    }
    tree = {"trunk": trunk, **{k: v[4] for k, v in {**rear_leg, **front}.items()}}
    done = make_room({k: one_piece(v) for k, v in tree.items()}, {k: v[3] for k, v in {**rear_leg, **front}.items()}, p)
    return done["trunk"], {k: (*v[:4], done[k]) for k, v in rear_leg.items()}, {k: (*v[:4], done[k]) for k, v in front.items()}


def make_room(tree, off, p):
    """Cut room into the brackets for everything that stands up from a motor: screw heads, the still ring, the plug. Adds the plugs."""
    cut = {}

    def take(names, c):
        for n in names:
            cut.setdefault(n, []).append(c)
            if mt.motor.endswith("_L") and n in home[mt.body]:           # the right side is the mirror image
                cut.setdefault(n[:-2] + "_R" if n.endswith("_L") else n, []).append((c[0], (c[1][0], -c[1][1], c[1][2]), *c[2:]))
    home = {k: {q.name for q in v} for k, v in tree.items()}
    group = lambda n: next((v for v in ONE_PIECE.values() if n in v), (n,))
    plugs = {k: [] for k in tree}
    for j, mt in MOUNTS.items():
        f = MOTOR_FACES[p.act[j].name]
        mo = next(q for q in tree[mt.body] if q.name == mt.motor)
        k = "xyz".index(mo.axis)
        if f["bumps"]:
            angles, r, dia, deep = f["bumps"]
            for a in angles:
                take(group(mt.held), (mo.axis, tuple(on_motor(mo, mt.sign, a + mt.turn, r, f["plane"] + deep / 2 - 0.0005)), dia, deep + 0.001, 0))
        if f["still"]:
            c = minus(on_motor(mo, mt.sign, 0, 0, 0), off[mt.child])
            take(group(mt.turns), (mo.axis, c, f["still"][1] + 0.0015, 2 * GROOVE, f["still"][0] - 0.010))
        if f.get("pins"):
            angles, r, dia, high = f["pins"]
            for a in angles:
                take(group(mt.turns), (mo.axis, minus(on_motor(mo, mt.sign, a + mt.spin, r, 0), off[mt.child]), dia, 2 * high + 0.001, 0))
        angles, r, behind, wide, high = f["plug"]
        a = angles[mt.wire] + mt.turn
        at = on_motor(mo, mt.sign, a, r + PLUG / 2, behind)
        name = mt.motor.replace("_motor", "_plug")
        if a % 90:                                                    # RS04: a cable at an angle
            q = Part(name, "cyl", (wide, high), tuple(at), 0.0, mo.axis, "plug", False)
        else:
            out = next(i for i in range(3) if i != k and abs(at[i] - mo.pos[i]) > 1e-6)
            size = [wide + 0.0] * 3
            size[k], size[out] = high, PLUG
            q = Part(name, "box", tuple(size), tuple(at), 0.0, kind="plug", collide=False)
            size = [s + 0.001 for s in size]; size[out] = PLUG + 0.030                 # from inside the motor's skin to the outside
            take(group(mt.held), ("box", tuple(on_motor(mo, mt.sign, a, r + 0.021, behind)), tuple(size)))
        plugs[mt.body].append(q)
        if name.endswith("_L"):
            plugs[mt.body].append(replace(q, name=name[:-2] + "_R", pos=(q.pos[0], -q.pos[1], q.pos[2])))
    return {k: [replace(q, cuts=q.cuts + tuple(cut.get(q.name, ()))) for q in v] + plugs[k] for k, v in tree.items()}


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b))


def one_piece(parts):
    """Shapes cut or welded into one part share their bores: the ring's bore also goes through the tab that overlaps it."""
    res = []
    for q in parts:
        mates = next((v for v in ONE_PIECE.values() if q.name in v), ())
        res.append(replace(q, cuts=q.cuts + tuple((x.axis, x.pos, x.bore, x.size[1], 0) for x in parts if x.name in mates and x.bore and x.name != q.name)))
    return res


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
