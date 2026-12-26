"""Render the nominal mission to results/mission.mp4 plus stills. Also writes results/poses.json for the CAD build."""
import json, math, pathlib, sys
import numpy as np
import mujoco
import imageio.v2 as iio
from mission import Mission, Case
from planner import Planner

OUT = pathlib.Path(__file__).parent.parent / "results"; OUT.mkdir(exist_ok=True)


def camera(m, d, az=128, dist=2.05, z=0.58, el=-9):
    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
    p = d.body("trunk").xpos
    c.lookat[:] = (p[0], p[1], z); c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def video(w=960, h=540, fps=24):
    M = Mission(Case()); R = mujoco.Renderer(M.m, h, w)
    vw = iio.get_writer(OUT / "mission.mp4", fps=fps, codec="libx264", quality=6, macro_block_size=4)
    stills = {"1_drive": 3.0, "2_gather": 8.4, "3_tip": 9.25, "4_rise": 10.9, "5_stand": 12.2, "6_hands": 15.0}
    def cb(m, d, t, ph):
        R.update_scene(d, camera(m, d)); im = R.render(); vw.append_data(im)
        for k, ts in list(stills.items()):
            if t >= ts:
                iio.imwrite(OUT / f"still_{k}.png", im); stills.pop(k)
    M.run(cb, fps=fps); vw.close()
    print("video frames ok, fell:", M.fell, "contacts:", M.bad)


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
