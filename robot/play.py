"""Drive the robot yourself in MuJoCo's own viewer.

    python robot/play.py

Arrow keys drive and steer. Everything else is in the panel on the right. To pull on the robot, double-click a part,
then hold Ctrl and drag with the right mouse button. The left button twists it.
"""
import sys, time
import mujoco
from mujoco.studio import app as studio_app, launch_passive, messages, plugin, viewer_protocol
from mujoco.studio.dear_imgui import dear_imgui as ui
from mjcf import MOTOR_RGBA, XRAY_RGBA
from live import Live, PART, MAX_SPEED, MAX_UP, MAX_TURN, MAX_TURN_UP
from skin import pose_fingers


class Shared:
    """What the panel and the physics loop tell each other."""
    def __init__(self):
        self.todo, self.pause, self.rate, self.p, self.grip = [], False, 1.0, None, None
        self.info = dict(phase="starting", speed=0.0, lean=0.0, height=0.0, part="", load=0.0, real=1.0, up=False, hands=False, fist=False, fell=False)


class Physics(plugin.SimPlugin):
    """Steps the robot in real time."""
    def __init__(self, robot, shared):
        self.L, self.S = robot, shared
        self.last, self.debt, self.t_info, self.k_info = None, 0.0, 0.0, 0

    @messages.handler(priority=messages.Priority.INTERNAL)
    def _on_step(self, event: messages.StepEvent) -> None:
        L, S, now = self.L, self.S, time.perf_counter()
        while S.todo:
            S.todo.pop(0)(L)
        gap = min(now - (self.last or now), 0.05); self.last = now
        if not S.pause:
            self.debt = min(self.debt + gap * S.rate, 0.05)
            tb = L.m.body("trunk").id
            L.drag = L.d.xfrc_applied[tb].copy()          # the mouse
            while self.debt >= 0.001:
                L.tick(); self.debt -= 0.001
            S.p, S.grip = L.p, L.grip
            L.d.xfrc_applied[tb] = L.drag
        if now - self.t_info > 0.1:
            load = {k: max(abs(L.out[i]) / L.stall[i] for i in ix) for k, ix in L.iw.items()}
            top = max(load, key=load.get)
            S.info = dict(phase=L.phase(), speed=L.v, lean=57.3 * (L.e["tilt"] - L.off) if L.two else 0.0, height=float(max(L.d.geom_xpos[:, 2][L.shown])),
                          part=PART[top], load=load[top], real=(L.k - self.k_info) * 0.001 / (now - self.t_info), up=L.want_up, hands=L.want_hands, fist=L.want_fist, fell=L.fell)
            self.t_info, self.k_info = now, L.k
        time.sleep(0.001)


class Panel(plugin.ViewerPlugin):
    """The buttons."""
    def __init__(self, shared):
        self.S, self.ready, self.view, self.grip = shared, False, 2, None       # view: which group of shapes is drawn
        self.shove, self.world, self.go, self.turn, self.keys = 20.0, dict(friction=0.8, backpack=0.0, payload=0.0), 0.0, 0.0, False

    def do(self, f):
        self.S.todo.append(f)

    def setup(self):
        v = self.viewer
        f = list(v.render_flags.flags); f[int(mujoco.mjtRndFlag.mjRND_POST_PROCESSING)] = 0
        v.render_flags.flags = f                       # post-processing turns the picture black on Intel laptop graphics
        c = v.camera
        c.type, c.trackbodyid = mujoco.mjtCamera.mjCAMERA_TRACKING, v.model.body("trunk").id
        c.distance, c.azimuth, c.elevation = 2.3, 128, -10
        self.ready = True

    @messages.handler
    def _on_gui(self, _: messages.BuildGuiEvent) -> None:
        if self.viewer.model is None or self.viewer.model.nbody < 5:
            return
        if not self.ready:
            self.setup()
        if self.S.grip != self.grip:                   # the window draws from its own copy of the model, so its fingers have to be moved too
            self.grip = self.S.grip; pose_fingers(self.viewer.model, self.S.p, self.grip)
        self.drive_keys()
        self.submit_hosted_gui("Robot", self.build, shape_hint=plugin.GuiShapeHint.TALL)

    def drive_keys(self):
        d = lambda k: 1.0 if ui.IsKeyDown(k) else 0.0
        up = self.S.info["up"]
        a, b = d(ui.Key.UpArrow) - d(ui.Key.DownArrow), d(ui.Key.LeftArrow) - d(ui.Key.RightArrow)
        if a or b or self.keys:                    # only while a key is held, so the sliders still work
            self.go, self.turn = a * (MAX_UP if up else 1.0), b * (MAX_TURN_UP if up else MAX_TURN)
            self.keys = bool(a or b)
            self.send_drive()

    def send_drive(self):
        g, t = self.go, self.turn
        self.do(lambda L: (setattr(L, "go", g), setattr(L, "turn", t)))

    def button(self, text, f, n=1):
        gap = 8.0
        if ui.Button(text, ui.Vec2((ui.GetContentRegionAvail().x if n == 1 else (self.width - gap * (n - 1)) / n), 34)):
            self.do(f)

    def build(self) -> None:
        S, I = self.S, self.S.info
        self.width = ui.GetContentRegionAvail().x
        ui.PushItemWidth(self.width * 0.55)
        ui.SeparatorText("Now")
        ui.TextUnformatted(I["phase"])
        ui.TextUnformatted(f"speed {I['speed']:+.2f} m/s    lean {I['lean']:+.1f} deg")
        ui.TextUnformatted(f"top of head {I['height']:.2f} m")
        ui.TextUnformatted(f"hardest-working motor: {I['part']}")
        ui.ProgressBar(min(I["load"], 1.0), ui.Vec2(self.width, 18), f"{100 * I['load']:.0f} % of what it can hold")
        ui.SeparatorText("Transform")
        self.button("Get down" if I["up"] else "Stand up", lambda L: L.stand(not L.want_up))
        ui.BeginDisabled(not I["up"])
        self.button("Hands in" if I["hands"] else "Hands out", lambda L: (setattr(L, "want_hands", not L.want_hands), setattr(L, "want_fist", False)), 2); ui.SameLine()
        ui.BeginDisabled(not I["hands"])
        self.button("Open fingers" if I["fist"] else "Close fingers", lambda L: setattr(L, "want_fist", not L.want_fist), 2)
        ui.EndDisabled()
        ui.EndDisabled()
        ui.SeparatorText("Drive (or arrow keys)")
        a, self.go = ui.SliderFloat("speed, m/s", self.go, -MAX_SPEED, MAX_SPEED, "%.1f")
        b, self.turn = ui.SliderFloat("turn", self.turn, -MAX_TURN_UP, MAX_TURN_UP, "%.1f")
        if a or b:
            self.send_drive()
        if ui.Button("Stop", ui.Vec2(self.width, 30)):
            self.go = self.turn = 0.0; self.send_drive()
        ui.SeparatorText("Shove it")
        _, self.shove = ui.SliderFloat("strength, N.s", self.shove, 2, 60, "%.0f")
        p = self.shove
        self.button("from behind", lambda L: L.push(p), 3); ui.SameLine()
        self.button("from front", lambda L: L.push(-p), 3); ui.SameLine()
        self.button("from side", lambda L: L.push(p, True), 3)
        ui.TextUnformatted("Or pull it: double-click a part,\nthen Ctrl + right mouse drag")
        ui.SeparatorText("Change the world")
        ch = False
        for key, text, lo, hi, fmt in (("friction", "floor grip", 0.1, 1.2, "%.2f"), ("backpack", "backpack, kg", 0, 25, "%.0f"), ("payload", "in each hand, kg", 0, 5, "%.1f")):
            c, self.world[key] = ui.SliderFloat(text, self.world[key], lo, hi, fmt)
            ch |= c
        if ch:
            w = dict(self.world); self.do(lambda L: L.world(**w))
        ui.SeparatorText("Look")
        for text, group in (("see through: show the motors", 4), ("show what the physics sees", 3)):
            c, on = ui.Checkbox(text, self.view == group)
            if c:
                self.view = group if on else 2
                for g in (2, 3, 4):
                    self.viewer.vis_options.geomgroup[g] = int(g == self.view)
        if self.view == 4:
            for name, text in (("RS04", "RS04: hips and knees"), ("RS03", "RS03: hips sideways, shoulders, elbows"), ("RS06", "RS06: wheels, upper-arm twist"), ("RS00", "RS00: hand hinges"), ("", "small servos: fingers, 7 in each palm")):
                ui.TextColored(ui.Vec4(*map(float, (MOTOR_RGBA[name] if name else XRAY_RGBA["servo"]).split())), text)
        c, slow = ui.Checkbox("slow motion", S.rate < 1)
        if c:
            S.rate = 0.25 if slow else 1.0
        _, S.pause = ui.Checkbox("pause", S.pause)
        self.button("Reset", lambda L: (L.reset(), L.world(**self.world)))
        if not S.pause and I["real"] < 0.85 * S.rate:
            ui.TextWrapped(f"Running at {100 * I['real']:.0f} % of real speed. Plug the laptop in or close other apps.")
        ui.PopItemWidth()


class App(studio_app.App):
    """MuJoCo Studio without its own keyboard shortcuts, so the arrow keys belong to the robot."""
    def handle_keyboard_events(self) -> None:
        pass


# "headless" sounds wrong, but the window does show. The normal mode crashes in mujoco 4.2.0 ("Target not found").
GFX = "opengl_headless"


def main(gfx=GFX, size=(1500, 900), extra=()):
    print("Loading the robot...")
    robot, shared = Live(), Shared()
    robot.shown = [g for g in range(robot.m.ngeom) if ":skin_" in robot.m.geom(g).name]
    conf = studio_app.Config(show_options=False, show_inspector=False)
    launch_passive.run(viewer_protocol.ViewerConfig(title="Transforming robot", width=size[0], height=size[1], gfx=gfx),
                       model=robot.m, data=robot.d, plugins=[App(conf), Panel(shared), Physics(robot, shared), *extra])


if __name__ == "__main__":
    main()
