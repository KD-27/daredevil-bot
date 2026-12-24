"""The robot's reflexes: balance, leg springs, lean, jumps and flips.

Each leg is treated as one springy stick from hip to axle, with a length and an
angle. The knee sets the length, the hip swings the stick, the wheel drives.
Nothing moves the robot except its six motors, within the limits in design.py.
"""
import math
import os
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("SHIM_MCCOMPAT", "0x800000001")    # draw with the NVIDIA chip on laptops with two

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import build_scene  # noqa: E402
import design as D  # noqa: E402

LEVEL, STEADY = 600.0, 110.0        # how firmly it holds its bank, and how much it damps wobble
G, DT, EVERY = 9.81, 0.002, 2       # control step (s), and physics steps in it
M = D.MASS
TOTAL = M["body"] + 2 * (M["thigh"] + M["shin"] + M["wheel"])
SPRUNG = TOTAL - 2 * M["wheel"] - M["shin"]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def lqr(l):
    """Best balance gains for a leg of length l. State: x, lean of the leg, tilt of the body, and their speeds.
    Inputs: wheel torque, hip torque (both sides together)."""
    r, mw, ml, mb, c = D.WHEEL_R, 2 * M["wheel"], 2 * (M["thigh"] + M["shin"]), M["body"], D.BODY_UP
    iw = 2 * (0.5 * M["wheel"] * r * r + .002)
    il = ml * (l * l / 12 + .004)
    ib = mb * (D.BODY[0] ** 2 + D.BODY[2] ** 2) / 12
    a = .55 * l                                         # leg's own centre above the axle
    J = np.array([[mw + ml + mb + iw / r ** 2, ml * a + mb * l, mb * c],
                  [ml * a + mb * l, ml * a * a + il + mb * l * l, mb * l * c],
                  [mb * c, mb * l * c, mb * c * c + ib]])
    K = np.diag([0, G * (ml * a + mb * l), G * mb * c])
    U = np.array([[1 / r, 0], [-1, 1], [0, -1]])
    Ji = np.linalg.inv(J)
    A, B = np.zeros((6, 6)), np.zeros((6, 2))
    A[:3, 3:], A[3:, :3], B[3:] = np.eye(3), Ji @ K, Ji @ U
    n = 60
    E = np.zeros((8, 8)); E[:6, :6], E[:6, 6:] = A, B
    X = np.eye(8) + E * DT + E @ E * DT ** 2 / 2 + E @ E @ E * DT ** 3 / 6
    Ad, Bd = X[:6, :6], X[:6, 6:]
    Q, R = np.diag([60, 40, 260, 25, 4, 6.0]) * DT, np.diag([.12, .05]) * DT
    P = Q.copy()
    for _ in range(4000):
        F = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        P = Q + Ad.T @ P @ (Ad - Bd @ F)
    return F


LENGTHS = np.linspace(D.LEG_MIN, D.LEG_MAX, 7)
GAINS_ = [lqr(l).tolist() for l in LENGTHS]


class Robot:
    def __init__(self, xml=None):
        self.m = mujoco.MjModel.from_xml_string(xml or build_scene.xml())
        if self.m.nhfield:
            self.m.hfield_data[:] = build_scene.berm()[0].ravel() / build_scene.berm()[1]
        self.d = mujoco.MjData(self.m)
        self.body = self.m.body("body").id
        self.jq = np.array([[self.m.joint(f"{n}_{j}").qposadr[0] for j in ("hip", "knee", "roll")] for n in "LR"])
        self.jv = self.jq - 1
        self.jq_, self.jv_, self._f = self.jq.tolist(), self.jv.tolist(), np.zeros(6)
        self.tyre = [self.m.geom(f"{n}_tyre").id for n in "LR"]
        self.hits = {self.m.geom("shell").id} | {g for g in range(self.m.ngeom)
                                                  if self.m.geom_contype[g] == 2 and g not in self.tyre}
        self.stand()

    def stand(self, x=0.0, y=0.0, z=0.0, yaw=0.0, v=0.0, leg=D.LEG):
        d = self.d
        mujoco.mj_resetData(self.m, d)
        d.qpos[:7] = [x, y, z + leg + D.WHEEL_R, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        d.qvel[:2] = v * math.cos(yaw), v * math.sin(yaw)
        k = -2 * math.acos(leg / (2 * D.LINK))
        for i in (0, 1):
            d.qpos[self.jq[i]] = [-k / 2, k, 0]
            d.qvel[self.jv[i, 2]] = v / D.WHEEL_R
        self.leg, self.v, self.a, self.yaw, self.turn, self.roll, self.roll_v = leg, v, 0.0, yaw, 0.0, 0.0, 0.0
        self.slip, self.mode, self.crashed = 0.0, None, False
        self.air, self.turned = 0.0, 0.0
        self.stiff, self.soft, self.kick, self.touch = 900.0, 75.0, 0.0, None
        self.peak = [0.0] * 3
        mujoco.mj_forward(self.m, d)
        self.sense()

    # --- feeling ---------------------------------------------------------------
    # plain numbers, not arrays: this runs 500 times a second and has to leave time for drawing
    def sense(self):
        d = self.d
        R = d.xmat[self.body].tolist()
        qv = d.qvel.tolist()
        w = qv[3:6]                             # body rates, in the body's own frame
        flip = 1 if R[8] > 0 else -1
        self.heading = math.atan2(flip * R[3], flip * R[0])
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.tilt = math.atan2(c * R[2] + s * R[5], R[8])               # leaning forwards
        self.bank = math.asin(max(-1, min(1, R[7])))                    # left side up
        self.turn_v = R[6] * w[0] + R[7] * w[1] + R[8] * w[2]
        # turning while banked also shows up in the other two rates: take it out
        self.tilt_v, self.bank_v = w[1] - self.turn_v * R[7], w[0] - self.turn_v * R[6]
        q = d.qpos.tolist()
        self.l, self.lv, self.swing, self.swing_v, self.half, spin = [], [], [], [], [], 0.0
        for a, b in zip(self.jq_, self.jv_):
            half = q[a[1]] / 2
            self.half.append(half)
            self.l.append(2 * D.LINK * math.cos(half))
            self.lv.append(-D.LINK * math.sin(half) * qv[b[1]])
            self.swing.append(q[a[0]] + half)                           # leg against body
            self.swing_v.append(qv[b[0]] + qv[b[1]] / 2)
            spin += (qv[b[0]] + qv[b[1]] + qv[b[2]]) / 2
        self.lm, self.lmv = sum(self.l) / 2, sum(self.lv) / 2
        self.lean, self.lean_v = self.tilt + sum(self.swing) / 2, self.tilt_v + sum(self.swing_v) / 2
        self.speed = D.WHEEL_R * (spin + w[1])                          # from the wheels turning
        self.load = [0.0, 0.0]
        if d.ncon:
            for i, pair in enumerate(d.contact.geom.tolist()):
                for g in pair:
                    if g in self.tyre:
                        mujoco.mj_contactForce(self.m, d, i, self._f)
                        self.load[self.tyre.index(g)] += float(self._f[0])
                    elif g in self.hits:
                        self.crashed = True
        self.weight = self.load[0] + self.load[1]
        self.air = 0.0 if self.weight > 8 else self.air + DT
        self.turned += self.tilt_v * DT         # somersault angle so far

    @property
    def place(self):
        return self.d.qpos[:3]

    @property
    def wheels(self):
        """The point midway between the two wheels."""
        return (self.d.geom_xpos[self.tyre[0]] + self.d.geom_xpos[self.tyre[1]]) / 2

    @property
    def flying(self):
        return self.air > 0.012

    # --- muscles -----------------------------------------------------------------
    def pull(self, push, hip, wheel):
        """push: force along each leg. hip: swings each leg. wheel: drives it."""
        out = []
        for p, h, w, half in zip(push, hip, wheel, self.half):
            for n, (t, top) in enumerate(((h, D.HIP), (-p * D.LINK * math.sin(half) + (h + w) / 2, D.KNEE), (w, D.WHEEL))):
                t = max(-top, min(top, t))
                self.peak[n] = max(self.peak[n], abs(t))
                out.append(t)
        self.d.ctrl[:] = out

    def ride(self, push=None):
        """Balance, drive, steer and lean. Orders: v, a, yaw, turn, leg, roll."""
        l = max(D.LEG_MIN, min(D.LEG_MAX, self.lm))
        f = (l - D.LEG_MIN) / (LENGTHS[1] - LENGTHS[0])
        i = min(int(f), len(LENGTHS) - 2)
        f -= i
        self.slip = max(-.25, min(.25, self.slip + DT * (self.speed - self.v)))
        lean = math.atan(self.a / G) * .9       # to speed up, first lean into it
        x = (self.slip, self.lean - lean, self.tilt, self.speed - self.v, self.lean_v, self.tilt_v)
        wheel, hip = (-sum(((1 - f) * a + f * b) * c for a, b, c in zip(A, B, x)) for A, B in zip(GAINS_[i], GAINS_[i + 1]))
        wheel += TOTAL * self.a * D.WHEEL_R
        hip -= self.kick                        # the body gets the opposite of what the legs get
        # springs: together they hold the height, against each other they hold the bank
        up = SPRUNG * G / 2 / max(.6, math.cos(self.lean) * math.cos(self.bank))
        lift = up + (self.stiff * (self.leg - self.lm) - self.soft * self.lmv if push is None else push)
        # leaning moves weight to the low wheel, and a turn throws it to the outer one
        shift = SPRUNG * (l + D.BODY_UP + D.WHEEL_R) * (G * math.sin(self.bank) + self.speed * self.turn_v * math.cos(self.bank)) / D.TRACK
        side = LEVEL * (self.roll - self.bank) + STEADY * (self.roll_v - self.bank_v) - shift
        side = max(-.92 * lift, min(.92 * lift, side))          # never lift a wheel by accident
        steer = 9 * wrap(self.yaw - self.heading) + 2.2 * (self.turn - self.turn_v)
        split = -60 * (self.swing[0] - self.swing[1]) - 4 * (self.swing_v[0] - self.swing_v[1])
        self.pull((max(0, lift + side), max(0, lift - side)), (hip / 2 + split, hip / 2 - split), (wheel / 2 - steer, wheel / 2 + steer))

    def tuck(self, leg, lean, level=None, quick=1.0):
        """In the air: hold the legs at this length and lean. The wheels act as a gyro to correct the tilt."""
        push = [700 * quick * (leg - a) - 30 * b for a, b in zip(self.l, self.lv)]
        hip = [55 * (lean - self.turned - a) - 3.5 * b for a, b in zip(self.swing, self.swing_v)]
        wheel = 0.0 if level is None else 9 * (self.turned - level) + 1.6 * self.tilt_v
        self.pull(push, hip, (wheel, wheel))

    def step(self):
        for _ in range(EVERY):
            mujoco.mj_step(self.m, self.d)
        self.sense()

    @property
    def t(self):
        return self.d.time
