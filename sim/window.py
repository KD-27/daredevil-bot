"""Draws the show: a moving camera, slow motion for the flip, and the names of the tricks.

    R new show, C change the camera, Q quit
"""
import math
import time

import robot as B  # first: it picks the graphics chip

import cv2
import mujoco
import numpy as np

import build_scene
import course as C

NAME = "Daredevil"
SIZE = 1280, 720
SLOW = 0.3
RAMP_MID = build_scene.RAMP["x"] + build_scene.RAMP["up"]
ON = np.flatnonzero(C.SLOPE > 0.1)
CENTRE = np.array([C.X[ON].mean(), C.Y[ON].mean(), 1.3])         # inside the banked bend


class Director:
    """Decides where the camera is."""

    def __init__(self, model):
        self.art = mujoco.Renderer(model, SIZE[1], SIZE[0])
        self.art.scene.flags[mujoco.mjtRndFlag.mjRND_HAZE] = True
        self.look = mujoco.MjvOption()
        self.look.geomgroup[:] = [1, 1, 0, 0, 0, 0]
        self.cam = mujoco.MjvCamera()
        self.shot, self.at, self.chase = None, None, False

    def choose(self, s):
        """The shot for this moment: name, distance, direction and height of the camera (degrees)."""
        r, t = s.r, s.r.t
        x, h = r.place[0], math.degrees(r.heading)
        if self.chase:
            return "chase", 2.4, h + 12, -14
        if s.scene in ("start", "tricks", "end"):
            return s.scene, 2.1, (h if s.scene == "end" else 0) + 205 - 7 * (t % 60), -9
        if s.scene == "ramp":
            if x < RAMP_MID + .3:
                return "ramp front", 2.0, 148, -7
            return "ramp behind", 1.9, -28, -9
        if s.scene == "step":
            return "step", 2.9, 72, -8
        if s.scene == "flip":
            return "flip", 3.1, 100, -5
        if s.at >= ON[0] - 40 and s.at <= ON[-1]:
            return "wall", None, None, None                     # from inside the bend
        if s.at > ON[0] - 330 and s.at < ON[0]:
            return "run-up", 2.6, h + 160, -10
        return "chase fast", 2.3, h + 14, -11

    def aim(self, s, dt):
        """Point the camera."""
        r = s.r
        name, far, az, el = self.choose(s)
        spot = np.array([*r.wheels[:2], .32 + .75 * (r.place[2] - .41)])
        if name == "wall":
            d = spot - CENTRE
            far, az, el = float(np.linalg.norm(d)) * .8, math.degrees(math.atan2(d[1], d[0])), -12
        new = np.array([far, az, el])
        if name != self.shot:                                   # a cut
            self.shot, self.at, self.view = name, spot, new
        else:
            f, g = 1 - math.exp(-dt * 14), 1 - math.exp(-dt * 3.5)
            self.at = self.at + f * (spot - self.at)
            new[1] = self.view[1] + (new[1] - self.view[1] + 180) % 360 - 180
            self.view = self.view + g * (new - self.view)
        self.cam.lookat[:] = self.at
        self.cam.distance, self.cam.azimuth, self.cam.elevation = self.view
        r.d.light_xpos[0] = r.place + [-3.5, -3, 10]            # keep the sharp shadow near the robot
        self.art.update_scene(r.d, self.cam, self.look)

    def picture(self, s, dt):
        self.aim(s, dt)
        img = cv2.cvtColor(self.art.render(), cv2.COLOR_RGB2BGR)
        write(img, *words(s))
        return img


def words(s):
    """The big and the small line of text for this moment."""
    r, small = s.r, ""
    if s.scene == "curves":
        small = f"{math.hypot(*r.d.qvel[:2]) * 3.6:.0f} km/h   lean {abs(math.degrees(r.bank)):.0f} deg"
    if slow(s) < 1:
        small = "slow motion"
    return "Crashed!" if r.crashed else s.title, small


def write(img, big, small):
    for text, y, size, thick in ((big, 80, 1.6, 2), (small, 120, .8, 1)):
        for colour, off in (((25, 25, 25), 2), ((255, 255, 255), 0)):
            cv2.putText(img, text, (40 + off, y + off), cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def slow(s):
    """Time runs slower while it is upside down."""
    return SLOW if s.title == "Backflip" and s.r.flying else 1.0


def run(seed=None, seconds=None, fps=30):
    import show
    seed = int(time.time()) % 10000 if seed is None else seed
    s = show.Show(seed)
    eye = Director(s.r.m)
    cv2.imshow(NAME, eye.picture(s, 1))
    cv2.waitKey(1)
    begun = due = time.perf_counter()
    owed, over, late, drawn = 0.0, None, 0, 0
    while seconds is None or time.perf_counter() - begun < seconds:
        owed += slow(s) / fps
        while owed >= B.DT:
            s.step()
            owed -= B.DT
        cv2.imshow(NAME, eye.picture(s, 1 / fps))
        drawn += 1
        if drawn % (fps * 15) == 0:
            print(f"{drawn} pictures in {time.perf_counter() - begun:.1f} s, {late} late, show {seed}: {s.title or s.scene}", flush=True)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            print("Closed with the keyboard.")
            break
        if cv2.getWindowProperty(NAME, cv2.WND_PROP_VISIBLE) < 1:
            print("The window was closed.")
            break
        if key == ord("c"):
            eye.chase = not eye.chase
        if (s.done or s.r.crashed) and over is None:
            over = time.perf_counter()
        if key == ord("r") or (over and time.perf_counter() - over > 2.5):
            seed += 1
            s, over, eye.shot = show.Show(seed, s.r), None, None
        due += 1 / fps
        wait = due - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        else:
            late, due = late + 1, time.perf_counter()
    print(f"{drawn} pictures in {time.perf_counter() - begun:.1f} s, {late} of them late")
    cv2.destroyAllWindows()
