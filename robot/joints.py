"""Move one joint at a time with sliders, and see the flat plane it moves in. No physics: the robot hangs in the air, so nothing falls.

    python robot/joints.py
"""
import math, time
import mujoco
import numpy as np
from mujoco.studio import app as studio_app, launch_passive, messages, plugin, viewer_protocol
from mujoco.studio.dear_imgui import dear_imgui as ui
from live import PART
from mjcf import AX, MOTOR_RGBA, build_xml
from params import JOINT_ACTUATOR, JOINT_RANGE, Params
from planner import Planner
from play import App, GFX

GROUPS = (("Leg", ("hip_roll", "hip_pitch", "knee", "rear_wheel")), ("Arm", ("sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist", "front_wheel")))
KIND = dict(hip_roll="roll", hip_pitch="pitch", knee="pitch", rear_wheel="pitch", sh_pitch="pitch", sh_roll="roll", arm_yaw="yaw", elbow="pitch", wrist="pitch", front_wheel="pitch")
P = Planner()
TURN = dict(roll=("x", ".85 .20 .20"), pitch=("y", ".20 .65 .25"), yaw=("z", ".20 .40 .90"))          # same colours as the arrows in the corner of the window
POINTS = ("forward-back\n(it acts as a roll)", "left-right\n(it acts as a pitch)", "up-down\n(it acts as a yaw)")
WHOLE = (("forward", "cm", 50), ("left", "cm", 50), ("up", "cm", 50), ("roll", "deg", 60), ("pitch", "deg", 60), ("yaw", "deg", 60))
SIZE = dict(hip_roll=.30, hip_pitch=.34, knee=.30, sh_pitch=.31, sh_roll=.27, arm_yaw=.14, elbow=.28, wrist=.22)
POSES = {"All zero": (0.0, {}), "Driving": P.gather(0), "Standing": P.rise(1.0)}


def model(side="L"):
    """The robot, plus a disc and a pin for every joint of one side. The disc sits on the part before the joint, so it goes where that part goes."""
    files = {}
    spec = mujoco.MjSpec.from_string(build_xml(Params(), files=files, look=True, scene=False), assets=files)
    for j in JOINT_ACTUATOR:
        b = spec.joint(f"{j}_{side}").parent
        ax, rgb = TURN[KIND[j]]
        axis = np.array(AX[ax], float); r = SIZE.get(j, .12)
        q = np.zeros(4); mujoco.mju_quatZ2Vec(q, axis)
        for part, kind, size, alpha in (("disc", mujoco.mjtGeom.mjGEOM_CYLINDER, [r, .001, 0], .30), ("pin", mujoco.mjtGeom.mjGEOM_CYLINDER, [.005, max(.17, r * .6), 0], 1)):
            b.parent.add_geom(name=f"{part}:{j}", type=kind, size=size, pos=b.pos, quat=q, rgba=[*map(float, rgb.split()), alpha], mass=0, contype=0, conaffinity=0, group=0)
    return spec.compile()


class Hold(plugin.SimPlugin):
    """Puts every joint where its slider is. The body itself stays still."""
    def __init__(self, m, d, S):
        self.m, self.d, self.S = m, d, S

    @messages.handler(priority=messages.Priority.INTERNAL)
    def _on_step(self, event: messages.StepEvent) -> None:
        d, S = self.d, self.S
        d.qvel[:] = 0
        x, y, z, *turn = S["whole"]
        q = np.array([math.cos(S["lean"] / 2), 0, -math.sin(S["lean"] / 2), 0])
        for deg, ax in zip(turn, "xyz"):
            one, new = np.zeros(4), np.zeros(4)
            mujoco.mju_axisAngle2Quat(one, np.array(AX[ax], float), math.radians(deg)); mujoco.mju_mulQuat(new, one, q); q = new
        d.qpos[:3] = (x / 100, y / 100, S["high"] + z / 100); d.qpos[3:7] = q
        if S["both"]:
            S["right"].update(S["deg"])
        for s, side in (("L", S["deg"]), ("R", S["right"])):
            for j, deg in side.items():
                d.joint(f"{j}_{s}").qpos[0] = math.radians(deg)
        mujoco.mj_forward(self.m, d)
        now = d.joint(S["show"][0] + "_L")
        S["pin"], S["hold"] = now.xaxis.copy(), abs(float(now.qfrc_bias[0]))           # hold: what the motor must give so that this limb does not drop
        time.sleep(0.005)


class Panel(plugin.ViewerPlugin):
    def __init__(self, S):
        self.S, self.ready, self.planes, self.drawn, self.see = S, False, True, None, False

    def pose(self, name):
        lean, q = POSES[name]
        self.S.update(lean=lean, high=1.0 if lean > 1 else 0.85, whole=[0.0] * 6)
        for side in ("deg", "right"):
            self.S[side].update({j: math.degrees(q.get(j, 0.0)) for j in JOINT_ACTUATOR})

    @messages.handler
    def _on_gui(self, _: messages.BuildGuiEvent) -> None:
        v = self.viewer
        if v.model is None or v.model.nbody < 5:
            return
        if not self.ready:
            f = list(v.render_flags.flags); f[int(mujoco.mjtRndFlag.mjRND_POST_PROCESSING)] = 0
            v.render_flags.flags = f                       # post-processing turns the picture black on Intel laptop graphics
            c = v.camera; c.type = mujoco.mjtCamera.mjCAMERA_FREE
            c.lookat[:] = (0.1, 0, 0.75); c.distance, c.azimuth, c.elevation = 2.4, -128, -10          # from the front left, because the planes are drawn on the left side
            self.ready = True
        now = tuple(self.S["show"]) if self.planes else ()
        if now != self.drawn:                              # show the planes of the last two joints that were moved
            self.drawn = now
            for j in JOINT_ACTUATOR:
                for part, alpha in (("disc", .30), ("pin", 1)):
                    v.model.geom_rgba[v.model.geom(f"{part}:{j}").id, 3] = alpha if j in now else 0
        self.submit_hosted_gui("Joints", self.build, shape_hint=plugin.GuiShapeHint.TALL)

    def build(self) -> None:
        S, wide = self.S, ui.GetContentRegionAvail().x
        ui.PushItemWidth(wide * 0.5)
        ui.SeparatorText("Start from")
        for i, name in enumerate(POSES):
            if i:
                ui.SameLine()
            if ui.Button(name, ui.Vec2((wide - 16) / 3, 30)):
                self.pose(name)
        ui.SeparatorText("Whole body, loose in the air: 6 ways")
        for i, (name, unit, most) in enumerate(WHOLE):
            _, S["whole"][i] = ui.SliderFloat(name, S["whole"][i], -most, most, f"%.0f {unit}")
        for title, joints in GROUPS:
            ui.SeparatorText(f"{title}: {len(joints)} joints, 1 way each")
            for j in joints:
                lo, hi = JOINT_RANGE.get(j, (-180, 180))
                moved, S["deg"][j] = ui.SliderFloat(PART[j], S["deg"][j], lo, hi, "%.0f deg")
                if moved and j != S["show"][0]:
                    S["show"] = [j, S["show"][0]]
        j = S["show"][0]; a = JOINT_ACTUATOR[j]
        ui.SeparatorText("The joint you moved last")
        ui.TextUnformatted(f"name in the file: {j}_L" + (f" and {j}_R" if S["both"] else ""))
        ui.TextUnformatted(f"named {KIND[j]}, for how it turns at All zero")
        k = int(np.abs(S["pin"]).argmax())
        ui.TextUnformatted("right now the pin points " + (POINTS[k] if abs(S["pin"][k]) > .85 else "in between\n(a mix)"))
        ui.TextUnformatted("range: {} to {} degrees".format(*JOINT_RANGE[j]) if j in JOINT_RANGE else "range: no limit, it spins")
        ui.TextColored(ui.Vec4(*map(float, MOTOR_RGBA[a.name].split())), f"motor: RobStride {a.name}")
        part = S["hold"] / a.cont_stall
        ui.TextColored(ui.Vec4(*((.80, .15, .10, 1) if part > 1 else (.15, .50, .20, 1))), f"holding the limb up here takes {S['hold']:.1f} N.m,\n{100 * part:.0f} % of what this motor can hold all day")
        ui.SeparatorText("Look")
        _, self.planes = ui.Checkbox("show the planes it moves in", self.planes)
        _, S["both"] = ui.Checkbox("move both sides", S["both"])
        c, self.see = ui.Checkbox("see through: show the motors", self.see)
        if c:
            for g in (2, 4):
                self.viewer.vis_options.geomgroup[g] = int((g == 4) == self.see)
        ui.PopItemWidth()


def main(extra=()):
    m = model(); d = mujoco.MjData(m)
    S = dict(deg={j: 0.0 for j in JOINT_ACTUATOR}, right={j: 0.0 for j in JOINT_ACTUATOR}, both=False, lean=0.0, high=0.85, whole=[0.0] * 6, show=["hip_pitch"], pin=np.array([0, -1.0, 0]), hold=0.0)
    panel = Panel(S); panel.pose("All zero")
    conf = studio_app.Config(show_options=False, show_inspector=False)
    launch_passive.run(viewer_protocol.ViewerConfig(title="Joints", width=1450, height=940, gfx=GFX), model=m, data=d, plugins=[App(conf), panel, Hold(m, d, S), *extra])


if __name__ == "__main__":
    main()
