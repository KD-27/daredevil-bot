"""Compares the physics with calculations done by hand. Exit code 1 if one fails.

    python sim/checks.py
"""
import math
import sys

import robot as B  # first: it sets the paths
import mujoco
import numpy as np

import course as C
import design as D
import show

bad = 0


def check(name, got, want, off, unit=""):
    global bad
    ok = abs(got - want) <= off
    bad += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {got:.3f} {unit}, expected {want:.3f} within {off:g}")


def whole(m, d):
    """Speed of the centre of mass, and spin about it, of the entire robot."""
    mujoco.mj_subtreeVel(m, d)
    b = m.body("body").id
    return d.subtree_linvel[b].copy(), d.subtree_angmom[b].copy()


def main():
    r = B.Robot()
    m, d = r.m, r.d
    for _ in range(5000):
        r.ride()
        r.step()
    f = np.zeros(6)
    push = 0.0
    for i in range(d.ncon):
        mujoco.mj_contactForce(m, d, i, f)
        push += f[0]
    check("Standing still, the floor carries its weight", push, B.TOTAL * B.G, 1, "N")
    check("Standing still for 10 s, distance rolled", math.hypot(*r.place[:2]), 0, .3, "m")

    # one whole show, watched from outside
    s = show.Show(0, r)
    m, d = r.m, r.d
    flights, now, pushed, lean, over = [], None, 0.0, [], np.zeros(3)
    limit = np.tile([D.HIP, D.KNEE, D.WHEEL], 2)
    while not s.done and not r.crashed:
        s.step()
        if s.title != "Balancing":
            pushed = max(pushed, float(np.abs(d.xfrc_applied).max() + np.abs(d.qfrc_applied).max()))
        over = max(float(over if np.isscalar(over) else 0), float((np.abs(d.actuator_force) - limit).max()))
        if d.ncon == 0:
            v, spin = whole(m, d)
            now = now or [s.title, r.t, v, spin, r.t, v, spin]
            now[4:] = [r.t, v, spin]
        elif now:
            flights.append(now)
            now = None
        i = min(s.at, len(C.X) - 1)
        if s.scene == "curves" and abs(C.K[i]) > .2 and abs(C.K[max(0, i - 60)] - C.K[i]) < .005 and abs(C.K[min(i + 20, len(C.K) - 1)] - C.K[i]) < .005:
            v = math.hypot(*d.qvel[:2])
            lean.append(math.degrees(abs(r.bank)) - math.degrees(math.atan(v * abs(r.turn_v) / B.G)))
    check("The show finished without a crash", float(not r.crashed), 1, 0)
    check("Outside force on the robot after the two shoves", pushed, 0, 0, "N")
    check("Most any motor went over its limit", max(0.0, over), 0, 1e-9, "Nm")
    long = [q for q in flights if q[4] - q[1] > .2]
    for name in ("Hop", "Up the step", "Backflip"):
        title, t0, v0, l0, t1, v1, l1 = max((q for q in long if q[0] == name), key=lambda q: q[4] - q[1])
        check(f"{name}: fall speed gained per second in the air", (v0[2] - v1[2]) / (t1 - t0), B.G, .1, "m/s2")   # 1%: rounding, which shrinks with the time step
        if name == "Backflip":
            check("Backflip: turning effort in the air, end against start", l1[1] / l0[1], 1, .02)
    check("Steady bends: lean against the lean that balances the turn", float(np.mean(lean)), 0, 3, "degrees")
    print("all passed" if not bad else f"{bad} failed")
    sys.exit(bad > 0)


if __name__ == "__main__":
    main()
