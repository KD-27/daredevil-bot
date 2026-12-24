"""Films one whole show, and makes the short loops for the README.

    python media/film.py        media/show.mp4, and flip.webp, wall.webp and ramp.webp
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
import robot as B  # noqa: E402  first: it picks the graphics chip

import cv2  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
from PIL import Image  # noqa: E402

import show  # noqa: E402
import window  # noqa: E402

SEED, FPS = 1, 30
loops = {"ramp": [], "flip": [], "wall": []}


def main():
    s = show.Show(SEED)
    eye, owed, n = window.Director(s.r.m), 0.0, 0
    out = imageio.get_writer(os.path.join(HERE, "show.mp4"), fps=FPS, quality=8, macro_block_size=8)
    while not s.done:
        owed += window.slow(s) / FPS
        while owed >= B.DT:
            s.step()
            owed -= B.DT
        if s.r.crashed:
            sys.exit("It crashed, so there is no film.")
        img = cv2.cvtColor(eye.picture(s, 1 / FPS), cv2.COLOR_BGR2RGB)
        out.append_data(img)
        n += 1
        part = "ramp" if s.title == "One-leg ramp" else "flip" if s.title == "Backflip" else "wall" if eye.shot == "wall" else None
        if part and n % 2 == 0:
            loops[part].append(Image.fromarray(cv2.resize(img, (800, 450), interpolation=cv2.INTER_AREA)))
    out.close()
    for name, pics in loops.items():
        pics[0].save(os.path.join(HERE, name + ".webp"), save_all=True, append_images=pics[1:], duration=2000 // FPS, loop=0, quality=70)
    print(f"{n / FPS:.0f} seconds filmed")


if __name__ == "__main__":
    main()
