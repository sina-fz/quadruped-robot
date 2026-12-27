"""Generate the MuJoCo model from params.py. Free-floating base, no welds or mocap."""
import math
from dataclasses import replace
import mujoco
from params import Params, bodies, JOINT_RANGE
from skin import covers, cover_mass, MATERIALS
from scenery import home

AX = {"x": (1, 0, 0), "y": (0, -1, 0), "z": (0, 0, 1)}  # pitch axis is -y: positive swings a hanging limb forward
RGBA = {"plug": ".9 .75 .1 1", "structure": ".82 .84 .87 1", "actuator": ".16 .18 .22 1", "electronics": ".20 .45 .75 1",
        "wheel": ".10 .10 .11 1", "hand": ".95 .55 .15 1"}
HIDE = ' group="3"'       # viewers do not draw group 3 unless you ask for it (press 3 or tick it)
LIMB = ("hip", "thigh", "shank", "rwheel", "shoulder", "shroll", "upper", "fore", "hand", "fwheel")


def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


def _geom(part, sy, body, hide=False):
    x, y, z = part.pos
    col = 'contype="1" conaffinity="1"' if part.collide else 'contype="0" conaffinity="0"'
    if part.shape == "box":
        shape = f'type="box" size="{_f([s / 2 for s in part.size])}"'
    else:
        e = {"x": "0 90 0", "y": "90 0 0", "z": "0 0 0"}[part.axis]
        shape = f'type="cylinder" size="{part.size[0] / 2:.6g} {part.size[1] / 2:.6g}" euler="{e}"'
    fr = ' class="tire"' if part.kind == "wheel" else ""
    if part.cap:                               # a motor: the wide body, and behind it the narrower rear cover
        dia, long, end = part.cap
        k, (d0, h) = "xyz".index(part.axis), part.size
        va, vb = d0 ** 2 * (h - long), dia ** 2 * long
        a, b = [list(part.pos) for _ in "ab"]
        a[k] -= end * long / 2; b[k] += end * (h - long) / 2
        return "".join(_geom(replace(part, name=n, size=(q, l), pos=tuple(at), mass=part.mass * v / (va + vb), cap=()), sy, body, hide)
                       for n, q, l, at, v in ((part.name, d0, h - long, a, va), (part.name + ".cap", dia, long, b, vb)))
    return (f'<geom name="{body}:{part.name}"{fr} {shape} pos="{_f((x, sy * y, z))}" '
            f'mass="{part.mass:.6g}" rgba="{RGBA[part.kind]}" {col}{HIDE if hide else ""}/>')


def build_xml(p=Params(), friction=0.8, scene=True, timestep=0.001, look=False, files=None):
    """look: draw the smooth covers and a home around the robot. The simple shapes that the physics uses are then hidden, not removed."""
    trunk, rear, front = bodies(p)
    out = []
    C = covers(p) if look or p.cover_wall else {}
    meshes = []

    def dress(body, sy, name):
        res = []
        for c in C.get(body, []):
            mesh = f"{body}_{c.name}" + ("" if sy > 0 else "_R")
            meshes.append(f'<mesh name="{mesh}" file="{body}_{c.name}.stl" inertia="shell"' + ('' if sy > 0 else ' scale="1 -1 1"') + "/>")
            if files is not None:
                files[f"{body}_{c.name}.stl"] = c.stl()
            res.append(f'<geom name="{name}:skin_{c.name}" type="mesh" mesh="{mesh}" material="{c.mat}" mass="{cover_mass(p, c):.6g}" contype="0" conaffinity="0" group="2"/>')
        return res

    def emit(tree, name, s, sy, depth):
        parent, joint, axis, off, parts = tree[name]
        pad = "  " * depth
        ax = list(AX[axis])
        if sy < 0 and axis in "xz":           # mirror roll and yaw so equal commands are symmetric
            ax = [-v for v in ax]
        act = p.act[joint]
        rng = "" if joint.endswith("wheel") else \
            f' limited="true" range="{JOINT_RANGE[joint][0]} {JOINT_RANGE[joint][1]}"'
        out.append(f'{pad}<body name="{name}_{s}" pos="{_f((off[0], sy * off[1], off[2]))}">')
        out.append(f'{pad}  <joint name="{joint}_{s}" axis="{_f(ax)}" armature="{act.inertia}" '
                   f'damping="0.05" frictionloss="{0.012 * act.peak:.3g}"{rng}/>')
        for part in parts:
            out.append(f"{pad}  " + _geom(part, sy, f"{name}_{s}", look))
        out.extend(f"{pad}  " + g for g in dress(name, sy, f"{name}_{s}"))
        for child, v in tree.items():
            if v[0] == name:
                emit(tree, child, s, sy, depth + 1)
        out.append(f"{pad}</body>")

    skin0 = dress("trunk", 1, "trunk")
    for s, sy in (("L", 1), ("R", -1)):
        emit(rear, "hip", s, sy, 3)
        emit(front, "shoulder", s, sy, 3)
    # Neighbouring housings that are bolted together overlap as simple envelopes. Every other pair collides.
    excl = []
    for s in "LR":
        for a, b in (("trunk", f"thigh_{s}"), ("trunk", f"shroll_{s}"), (f"shoulder_{s}", f"upper_{s}"),
                     (f"thigh_{s}", f"rwheel_{s}"), (f"upper_{s}", f"fwheel_{s}"), (f"hand_{s}", f"fwheel_{s}")):
            excl.append(f'    <exclude body1="{a}" body2="{b}"/>')
    acts = [f'    <motor name="{j}_{s}" joint="{j}_{s}" ctrllimited="true" ctrlrange="{-p.peak(j)} {p.peak(j)}"/>'
            for s in "LR" for j in p.act]
    world = ""
    if scene:
        world = ('<light mode="trackcom" directional="true" pos="-1 -1.5 4" dir=".3 .45 -1" diffuse=".75 .75 .75" specular=".1 .1 .1"/>'
                 '<geom name="floor" type="plane" size="20 20 .1" material="grid" contype="1" conaffinity="1"/>')
    extra = ""
    sky = '<texture name="sky" type="skybox" builtin="gradient" rgb1=".85 .9 .95" rgb2=".6 .7 .8" width="64" height="256"/>'
    visual = '<visual><global offwidth="1280" offheight="720"/><headlight ambient=".4 .4 .4"/><quality shadowsize="2048"/></visual>'
    if look:
        visual, extra, world = home(files); sky = ""          # the home brings its own sky
    extra += "".join(f'<material name="{k}" rgba="{c}" {a}/>' for k, (c, a) in MATERIALS.items()) if C else ""
    return f"""<mujoco model="quadruped_humanoid_v0">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  {visual}
  <default>
    <geom friction="{friction} .01 .001" condim="3" solref=".008 1"/>
    <default class="tire"><geom friction="{friction} .005 .0005" priority="1"/></default>
  </default>
  <asset>
    {sky}
    <texture name="grid" type="2d" builtin="checker" rgb1=".92 .93 .94" rgb2=".84 .85 .87" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="40 40" reflectance="0"/>
    {extra}
    {chr(10).join("    " + x for x in meshes).strip()}
  </asset>
  <worldbody>
    {world}
    <body name="trunk" pos="0 0 0.45">
      <freejoint name="root"/>
      <site name="imu" pos="{p.trunk / 2} 0 0"/>
      {chr(10).join("      " + x for x in [_geom(t, 1, "trunk", look) for t in trunk] + skin0).strip()}
{chr(10).join(out)}
    </body>
  </worldbody>
  <contact>
{chr(10).join(excl)}
  </contact>
  <actuator>
{chr(10).join(acts)}
  </actuator>
  <sensor><framequat objtype="site" objname="imu"/><gyro site="imu"/><accelerometer site="imu"/></sensor>
</mujoco>
"""


def load(p=Params(), **kw):
    files = {}
    xml = build_xml(p, files=files, **kw)
    return mujoco.MjModel.from_xml_string(xml, files)


if __name__ == "__main__":
    import pathlib
    out = pathlib.Path(__file__).parent / "model" / "robot.xml"
    out.parent.mkdir(exist_ok=True)
    out.write_text(build_xml(), encoding="utf8")
    m = load()
    print("wrote", out, "| dof", m.nv - 6, "| mass %.2f kg" % sum(m.body_mass))
