"""Move one joint at a time with sliders. No physics: the robot hangs in the air, so nothing falls.

    python robot/joints.py
"""
import math, time
import mujoco
from mujoco.studio import app as studio_app, launch_passive, messages, plugin, viewer_protocol
from mujoco.studio.dear_imgui import dear_imgui as ui
from live import PART
from mjcf import MOTOR_RGBA, load
from params import JOINT_ACTUATOR, JOINT_RANGE, Params
from planner import Planner
from play import App, GFX

GROUPS = (("Leg", ("hip_roll", "hip_pitch", "knee", "rear_wheel")), ("Arm", ("sh_pitch", "sh_roll", "arm_yaw", "elbow", "wrist", "front_wheel")))
KIND = dict(hip_roll="roll", hip_pitch="pitch", knee="pitch", rear_wheel="pitch", sh_pitch="pitch", sh_roll="roll", arm_yaw="yaw", elbow="pitch", wrist="pitch", front_wheel="pitch")
P = Planner()
POSES = {"All zero": (0.0, {}), "Driving": P.gather(0), "Standing": P.rise(1.0)}


class Hold(plugin.SimPlugin):
    """Puts every joint where its slider is. The body itself stays still."""
    def __init__(self, m, d, S):
        self.m, self.d, self.S = m, d, S

    @messages.handler(priority=messages.Priority.INTERNAL)
    def _on_step(self, event: messages.StepEvent) -> None:
        d, S = self.d, self.S
        d.qvel[:] = 0
        d.qpos[:7] = (0, 0, S["high"], math.cos(S["lean"] / 2), 0, -math.sin(S["lean"] / 2), 0)
        for j, deg in S["deg"].items():
            for s in ("L", "R") if S["both"] else ("L",):
                d.joint(f"{j}_{s}").qpos[0] = math.radians(deg)
        mujoco.mj_forward(self.m, d)
        time.sleep(0.005)


class Panel(plugin.ViewerPlugin):
    def __init__(self, S):
        self.S, self.ready, self.last, self.see = S, False, "hip_pitch", False

    def pose(self, name):
        lean, q = POSES[name]
        self.S.update(lean=lean, high=1.0 if lean > 1 else 0.85)
        self.S["deg"].update({j: math.degrees(q.get(j, 0.0)) for j in JOINT_ACTUATOR})

    @messages.handler
    def _on_gui(self, _: messages.BuildGuiEvent) -> None:
        v = self.viewer
        if v.model is None or v.model.nbody < 5:
            return
        if not self.ready:
            f = list(v.render_flags.flags); f[int(mujoco.mjtRndFlag.mjRND_POST_PROCESSING)] = 0
            v.render_flags.flags = f                       # post-processing turns the picture black on Intel laptop graphics
            c = v.camera; c.type = mujoco.mjtCamera.mjCAMERA_FREE
            c.lookat[:] = (0.1, 0, 0.75); c.distance, c.azimuth, c.elevation = 2.4, 128, -10
            self.ready = True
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
        for title, joints in GROUPS:
            ui.SeparatorText(f"{title}: {len(joints)} joints")
            for j in joints:
                lo, hi = JOINT_RANGE.get(j, (-180, 180))
                moved, S["deg"][j] = ui.SliderFloat(PART[j], S["deg"][j], lo, hi, "%.0f deg")
                if moved:
                    self.last = j
        j = self.last; a = JOINT_ACTUATOR[j]
        ui.SeparatorText("The joint you moved last")
        ui.TextUnformatted(f"name in the file: {j}_L" + (f" and {j}_R" if S["both"] else ""))
        ui.TextUnformatted(f"kind: {KIND[j]}")
        ui.TextUnformatted("range: {} to {} degrees".format(*JOINT_RANGE[j]) if j in JOINT_RANGE else "range: no limit, it spins")
        ui.TextColored(ui.Vec4(*map(float, MOTOR_RGBA[a.name].split())), f"motor: RobStride {a.name}")
        ui.SeparatorText("Look")
        _, S["both"] = ui.Checkbox("move both sides", S["both"])
        c, self.see = ui.Checkbox("see through: show the motors", self.see)
        if c:
            for g in (2, 4):
                self.viewer.vis_options.geomgroup[g] = int((g == 4) == self.see)
        ui.PopItemWidth()


def main(extra=()):
    m = load(Params(), look=True, scene=False); d = mujoco.MjData(m)
    S = dict(deg={j: 0.0 for j in JOINT_ACTUATOR}, both=True, lean=0.0, high=0.85)
    panel = Panel(S); panel.pose("Standing")
    conf = studio_app.Config(show_options=False, show_inspector=False)
    launch_passive.run(viewer_protocol.ViewerConfig(title="Joints", width=1400, height=860, gfx=GFX), model=m, data=d, plugins=[App(conf), panel, Hold(m, d, S), *extra])


if __name__ == "__main__":
    main()
