"""Writes the robot and its track as a MuJoCo scene."""
import math
import os
import sys
from functools import lru_cache

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import numpy as np  # noqa: E402

import course as C  # noqa: E402
import design as D  # noqa: E402

RAMP = dict(x=7.0, up=1.3, top=0.9, h=0.20)            # one-leg ramp, under the right wheel
STEP = dict(x=14.0, length=3.2, h=0.45)                # the high step


INNER, OUTER, GRID = .42, .75, .03                     # the wall reaches this far to each side of the line


@lru_cache(None)
def berm():
    """The banked wall as a grid of heights: heights, highest, centre x and y, half sizes."""
    on = np.flatnonzero(C.SLOPE > 0)
    x0, x1, y0, y1 = (f(v[on]) + s * 1.2 for v in (C.X, C.Y) for f, s in ((np.min, -1), (np.max, 1)))
    nx, ny = round((x1 - x0) / GRID) + 1, round((y1 - y0) / GRID) + 1
    gx, gy = np.linspace(x0, x1, nx), np.linspace(y0, y1, ny)
    near = np.arange(on[0] - 300, min(on[-1] + 300, len(C.X)), 2)
    H = np.zeros((ny, nx))
    for r, y in enumerate(gy):
        i = near[np.argmin((gx[:, None] - C.X[near]) ** 2 + (y - C.Y[near]) ** 2, axis=1)]
        out = np.sin(C.A[i]) * (gx - C.X[i]) - np.cos(C.A[i]) * (y - C.Y[i])       # to the right of the line
        along = np.cos(C.A[i]) * (gx - C.X[i]) + np.sin(C.A[i]) * (y - C.Y[i])
        slope = np.interp(i + along / C.DS, np.arange(len(C.SLOPE)), C.SLOPE)       # smooth, without steps
        H[r] = np.where((out > -INNER) & (out < OUTER), np.tan(slope) * (out + INNER), 0)
    return H, float(H.max()), (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2


def leg(n, s):
    y, r = s * D.TRACK / 2, D.WHEEL_R
    M, L = D.MASS, D.LINK
    spokes = "".join(f'<geom class="look" type="box" size=".012 .024 {r * .8:.3f}" euler="0 {a} 0" material="orange"/>' for a in (0, 60, 120))
    return f"""
      <body name="{n}_thigh" pos="0 {y - s * .055:.4f} 0">
        <joint name="{n}_hip" axis="0 1 0" range="-138 138" damping=".08" armature=".02"/>
        <geom class="look" type="cylinder" size=".042 .026" euler="90 0 0" material="dark"/>
        <geom class="look" type="capsule" size=".021" fromto="0 0 0 0 0 {-L}" material="white"/>
        <geom type="capsule" size=".02" fromto="0 0 -.03 0 0 {-L + .03}" mass="{M['thigh']}" class="hit" rgba="0 0 0 0"/>
        <body name="{n}_shin" pos="0 {s * .02:.3f} {-L}">
          <joint name="{n}_knee" axis="0 1 0" range="-158 -7" damping=".08" armature=".02"/>
          <geom class="look" type="cylinder" size=".032 .026" euler="90 0 0" material="orange"/>
          <geom class="look" type="capsule" size=".016" fromto="0 0 0 0 0 {-L}" material="dark"/>
          <geom type="capsule" size=".016" fromto="0 0 -.03 0 0 {-L + .03}" mass="{M['shin']}" contype="0" conaffinity="0" rgba="0 0 0 0"/>
          <body name="{n}_wheel" pos="0 {s * .035:.3f} {-L}">
            <joint name="{n}_roll" axis="0 1 0" damping=".003" armature=".002" limited="false"/>
            <geom name="{n}_tyre" type="ellipsoid" size="{r} {D.WHEEL_W * .75:.4f} {r}" class="tyre" mass="{M['wheel']}" rgba="0 0 0 0"/>
            <geom class="look" type="cylinder" size="{r * .985:.4f} {D.WHEEL_W / 2}" euler="90 0 0" material="tyre"/>
            <geom class="look" type="cylinder" size="{r * .74:.4f} {D.WHEEL_W / 2 + .001}" euler="90 0 0" material="hub"/>
            {spokes}
          </body>
        </body>
      </body>"""


def slab(name, x0, z0, x1, z1, y, w, mat, thick=.04):
    """A flat board whose top edge runs from (x0, z0) to (x1, z1)."""
    a, l = math.atan2(z1 - z0, x1 - x0), math.hypot(x1 - x0, z1 - z0)
    x, z = (x0 + x1) / 2 + math.sin(a) * thick / 2, (z0 + z1) / 2 - math.cos(a) * thick / 2
    return f'<geom name="{name}" type="box" size="{l / 2:.4f} {w / 2:.3f} {thick / 2}" pos="{x:.4f} {y:.3f} {z:.4f}" euler="0 {-math.degrees(a):.4f} 0" material="{mat}" class="ground"/>'


def track():
    R, S, y = RAMP, STEP, -D.TRACK / 2
    a, b, c, d = R["x"], R["x"] + R["up"], R["x"] + R["up"] + R["top"], R["x"] + 2 * R["up"] + R["top"]
    H, top, bx, by, rx, ry = berm()
    kerbs = [f'<geom name="berm" type="hfield" hfield="berm" pos="{bx:.4f} {by:.4f} -.004" material="berm" class="ground"/>']
    begin = round((C.OFF + 2.0 - C.START) / C.DS)
    for n, i in enumerate(range(begin, len(C.X), 18)):
        if C.SLOPE[i] > 0:
            continue      # red and white kerbs, only painted on
        for side in (-1, 1):
            x, y0 = C.X[i] - side * .62 * math.sin(C.A[i]), C.Y[i] + side * .62 * math.cos(C.A[i])
            kerbs.append(f'<geom class="look" type="box" size=".17 .045 .004" pos="{x:.3f} {y0:.3f} .004" euler="0 0 {math.degrees(C.A[i]):.2f}" material="{"kerb" if n % 2 else "white"}"/>')
    return "\n    ".join(kerbs + [
        slab("up", a, 0, b, R["h"], y, .26, "ramp"), slab("over", b, R["h"], c, R["h"], y, .26, "ramp"), slab("down", c, R["h"], d, 0, y, .26, "ramp"),
        f'<geom name="step" type="box" size="{S["length"] / 2} 1.1 {S["h"] / 2}" pos="{S["x"] + S["length"] / 2} 0 {S["h"] / 2}" material="step" class="ground"/>'])


def xml():
    b = D.BODY
    H, top, _, _, rx, ry = berm()
    act = "".join(f'<motor name="{n}_{j}" joint="{n}_{j}" ctrlrange="{-t} {t}" ctrllimited="true"/>'
                  for n in "LR" for j, t in (("hip", D.HIP), ("knee", D.KNEE), ("roll", D.WHEEL)))
    return f"""<mujoco model="daredevil">
  <option timestep=".001" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <size memory="20M"/>
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/><map znear=".01" zfar="60"/>
    <headlight ambient=".32 .32 .36" diffuse=".25 .25 .25" specular="0 0 0"/><rgba haze=".72 .80 .90 1"/></visual>
  <default>
    <default class="look"><geom contype="0" conaffinity="0" mass="0" group="1"/></default>
    <default class="hit"><geom contype="2" conaffinity="1" friction=".5" group="3"/></default>
    <default class="tyre"><geom contype="2" conaffinity="1" friction="1.1 .005 .0001" solref=".008 1" group="3"/></default>
    <default class="ground"><geom contype="1" conaffinity="2" friction="1.1 .005 .0001"/></default>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".45 .62 .82" rgb2=".86 .91 .96" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".30 .33 .37" rgb2=".34 .37 .41" mark="edge" markrgb=".42 .46 .5" width="512" height="512"/>
    <hfield name="berm" nrow="{H.shape[0]}" ncol="{H.shape[1]}" size="{rx:.4f} {ry:.4f} {top:.5f} .1"/>
    <texture name="earth" type="2d" builtin="checker" rgb1=".78 .42 .20" rgb2=".86 .50 .25" width="256" height="256"/>
    <material name="berm" texture="earth" texrepeat="1 1" texuniform="true"/>
    <material name="floor" texture="grid" texrepeat="1 1" texuniform="true" reflectance=".08"/>
    <material name="white" rgba=".92 .93 .95 1" specular=".6" shininess=".6"/><material name="dark" rgba=".13 .14 .17 1" specular=".5"/>
    <material name="orange" rgba="1 .42 .08 1" specular=".5"/><material name="tyre" rgba=".06 .06 .07 1"/><material name="hub" rgba=".25 .27 .31 1"/>
    <material name="kerb" rgba=".86 .13 .12 1"/><material name="ramp" rgba=".98 .74 .12 1"/><material name="step" rgba=".20 .48 .78 1"/><material name="glow" rgba=".2 .95 1 1" emission="1"/>
  </asset>
  <worldbody>
    <light pos="0 0 12" dir=".35 .3 -1" directional="true" diffuse=".85 .82 .76" castshadow="true"/>
    <geom name="floor" type="plane" size="0 0 1" material="floor" class="ground"/>
    {track()}
    <body name="body" pos="0 0 {D.LEG + D.WHEEL_R}">
      <freejoint name="free"/>
      <geom name="shell" type="box" size="{b[0] / 2} {b[1] / 2} {b[2] / 2}" pos="0 0 {D.BODY_UP}" mass="{D.MASS['body']}" class="hit" rgba="0 0 0 0"/>
      <geom class="look" type="box" size="{b[0] / 2 - .02} {b[1] / 2} {b[2] / 2 - .015}" pos="0 0 {D.BODY_UP}" material="white"/>
      <geom class="look" type="box" size="{b[0] / 2 - .05} {b[1] / 2 - .03} .02" pos="-.01 0 {D.BODY_UP + b[2] / 2 - .005}" material="orange"/>
      <geom class="look" type="box" size=".02 {b[1] / 2 - .015} .032" pos="{b[0] / 2 - .022} 0 {D.BODY_UP + .015}" material="dark"/>
      <geom class="look" type="box" size=".004 .02 .009" pos="{b[0] / 2} .045 {D.BODY_UP + .02}" material="glow"/>
      <geom class="look" type="box" size=".004 .02 .009" pos="{b[0] / 2} -.045 {D.BODY_UP + .02}" material="glow"/>
      {leg("L", 1)}{leg("R", -1)}
    </body>
  </worldbody>
  <actuator>{act}</actuator>
</mujoco>"""
