"""The realistic version of the film, drawn by Blender from a show recorded in the simulation.

    1. python media/realistic.py record
    2. blender -b -P media/realistic_scene.py -- render      (over an hour; run it again to carry on)
    3. python media/realistic.py finish                      media/show-realistic.mp4
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
import robot as B  # noqa: E402  first: it picks the graphics chip

import cv2  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import build_scene  # noqa: E402
import course as C  # noqa: E402
import show  # noqa: E402
import window  # noqa: E402

SEED, FPS = 1, 30
OUT = os.path.join(os.path.dirname(HERE), "sim", "out", "realistic")


def record():
    """Where every part and the camera are, in every picture of the film."""
    s = show.Show(SEED)
    m, d = s.r.m, s.r.d
    eye, owed = window.Director(m), 0.0
    seen = [g for g in range(m.ngeom) if m.geom_group[g] < 2 and m.geom_matid[g] >= 0 and m.geom_type[g] not in (mujoco.mjtGeom.mjGEOM_PLANE, mujoco.mjtGeom.mjGEOM_HFIELD)]
    moving = [g for g in seen if m.geom_bodyid[g] > 0]
    still = [g for g in seen if m.geom_bodyid[g] == 0]
    pose, cam, cut, text = [], [], [], []

    def where(gs):
        out = np.zeros((len(gs), 7))
        for k, g in enumerate(gs):
            out[k, :3] = d.geom_xpos[g]
            mujoco.mju_mat2Quat(out[k, 3:], d.geom_xmat[g])
        return out

    while not s.done:
        owed += window.slow(s) / FPS
        while owed >= B.DT:
            s.step()
            owed -= B.DT
        if s.r.crashed:
            sys.exit("It crashed, so there is no film.")
        before = eye.shot
        eye.aim(s, 1 / FPS)
        c = eye.art.scene.camera[0]
        now = where(moving)
        if pose:                                    # the same turn can be written two ways: keep to one
            now[:, 3:] *= np.where((now[:, 3:] * pose[-1][:, 3:]).sum(1) < 0, -1, 1)[:, None]
        pose.append(now)
        cam.append(np.concatenate([c.pos, c.forward, c.up]))
        cut.append(eye.shot != before)
        text.append(window.words(s))
    os.makedirs(OUT, exist_ok=True)
    look = lambda gs: dict(kind=m.geom_type[gs], size=m.geom_size[gs], paint=[m.material(m.geom_matid[g]).name for g in gs], body=[m.body(m.geom_bodyid[g]).name for g in gs])
    np.savez_compressed(os.path.join(OUT, "show.npz"), pose=pose, cam=cam, cut=cut, text=text, still=where(still), fovy=m.vis.global_.fovy, fps=FPS,
                        x=C.X, y=C.Y, a=C.A, slope=C.SLOPE, inner=build_scene.INNER, outer=build_scene.OUTER,
                        **{"m_" + k: v for k, v in look(moving).items()}, **{"s_" + k: v for k, v in look(still).items()})
    print(len(pose), "pictures to draw,", len(moving), "moving parts,", len(still), "still ones")


def finish():
    text = np.load(os.path.join(OUT, "show.npz"))["text"]
    missing = [i for i in range(len(text)) if not os.path.exists(os.path.join(OUT, f"{i + 1:04d}.jpg"))]
    if missing:
        sys.exit(f"{len(missing)} of {len(text)} pictures are not drawn yet.")
    out = imageio.get_writer(os.path.join(HERE, "show-realistic.mp4"), fps=FPS, quality=6.5, macro_block_size=8)
    for i, (big, small) in enumerate(text):
        img = cv2.imread(os.path.join(OUT, f"{i + 1:04d}.jpg"))
        window.write(img, str(big), str(small))
        out.append_data(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    out.close()
    print(f"{len(text) / FPS:.0f} seconds")


if __name__ == "__main__":
    {"record": record, "finish": finish}[sys.argv[1]]()
