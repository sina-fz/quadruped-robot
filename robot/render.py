"""Render the normal mission to results/mission.mp4 plus stills. Also writes results/poses.json for the CAD build."""
import json, math, pathlib, sys
import numpy as np
import mujoco
import imageio.v2 as iio
from mission import Mission, Case
from planner import Planner

OUT = pathlib.Path(__file__).parent.parent / "results"; OUT.mkdir(exist_ok=True)


class Studio:
    """Off-screen pictures from the same renderer as the MuJoCo Studio window. Drawn at double size, then shrunk, for smooth edges."""
    def __init__(self, m, w, h):
        from mujoco import mjrf
        from mujoco.rendering.filament import renderer
        from mujoco.studio import ux
        from mujoco.studio.native_viewer_cc import BatchedModelScene
        self.m, self.w, self.h, self.View, self.ux = m, 2 * w, 2 * h, renderer.View, ux
        self.ctx = mjrf.Context(mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL))
        self.r = renderer.Renderer(self.ctx)
        self.scene = BatchedModelScene(self.ctx, self.r.scene("scn"), m, draw_labels=False)
        self.buf = np.zeros((self.h, self.w, 3), np.uint8); self.r.target("out", self.buf)
        self.opt, self.pert = mujoco.MjvOption(), mujoco.MjvPerturb()
        self.warm = False

    def __call__(self, d, cam):
        for _ in range(1 if self.warm else 3):
            self.scene.sync(self.w, self.h, self.m, d, self.pert, cam, self.opt, [], None)
            # post_processing=False: it turns the picture black on Intel laptop graphics
            self.r.render([self.View("scn", "out", camera=self.ux.view_camera(self.m, d, cam, self.w / self.h), headlight=True,
                                     headlight_color=tuple(self.m.vis.headlight.diffuse), headlight_intensity=self.scene.get_headlight_intensity(), post_processing=False)])
        self.warm = True
        a = self.buf.astype(np.uint16)
        return ((a[::2, ::2] + a[1::2, ::2] + a[::2, 1::2] + a[1::2, 1::2] + 2) // 4).astype(np.uint8)


def camera(m, d, az=128, dist=2.25, z=0.60, el=-9):
    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
    p = d.body("trunk").xpos
    c.lookat[:] = (p[0], p[1], z); c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def video(w=1280, h=720, fps=24):
    M = Mission(Case(), look=True); R = Studio(M.m, w, h)
    vw = iio.get_writer(OUT / "mission.mp4", fps=fps, codec="libx264", quality=7, macro_block_size=4)
    stills = {"1_drive": 3.0, "2_gather": 8.4, "3_tip": 9.25, "4_rise": 10.9, "5_stand": 12.2, "6_hands": 15.0}
    (OUT / "web").mkdir(exist_ok=True)
    def cb(m, d, t, ph):
        im = R(d, camera(m, d)); vw.append_data(im)
        for k, ts in list(stills.items()):
            if t >= ts:
                iio.imwrite(OUT / "web" / f"{k}.jpg", im[:, 140:1140]); stills.pop(k)
    M.run(cb, fps=fps); vw.close()
    print("video ok, fell:", M.fell, "contacts:", M.bad)


def poses():
    P = Planner(); m, d = P.m, P.d; out = {}
    up = P.rise(1.0)
    for name, (pitch, q) in {"drive": P.gather(0), "crouch": P.gather(1), "stand": (up[0], {**up[1], "wrist": 0.0})}.items():
        P.set_pose(pitch, q); g = []
        for i in range(m.ngeom):
            n = m.geom(i).name
            if n == "floor":
                continue
            quat = np.zeros(4); mujoco.mju_mat2Quat(quat, d.geom_xmat[i])
            box = m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX
            s = m.geom_size[i]
            g.append(dict(name=n, shape="box" if box else "cyl", size=(2 * s).tolist() if box else [2 * s[0], 2 * s[1]],
                          pos=d.geom_xpos[i].tolist(), quat=quat.tolist(), mass=float(m.body_mass[m.geom_bodyid[i]])))
        out[name] = g
    (OUT / "poses.json").write_text(json.dumps(out))
    print("poses written", {k: len(v) for k, v in out.items()})


if __name__ == "__main__":
    {"video": video, "poses": poses}[sys.argv[1]]()
