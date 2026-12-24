"""Makes the show harder until the robot falls. The robot is not told about any of it.

    python sim/stress.py
"""
from concurrent.futures import ProcessPoolExecutor

import robot as B  # first: it sets the paths
import numpy as np

import show

TESTS = [("Nothing changed", {})]
TESTS += [(f"{p}% heavier body", dict(mass=1 + p / 100)) for p in (5, 10, 20)]
TESTS += [(f"Tyre grip {g}", dict(grip=g)) for g in (.9, .8, .7)]
TESTS += [(f"Motors {p}% weaker", dict(motor=1 - p / 100)) for p in (10, 20, 30)]
TESTS += [(f"Tilt sense off by about {a} degrees", dict(noise=np.radians(a))) for a in (.2, .5, 1.0)]


def one(job):
    seed, change = job
    r = B.Robot()
    m = r.m
    m.body_mass[r.body] *= change.get("mass", 1)
    m.body_inertia[r.body] *= change.get("mass", 1)
    if "grip" in change:
        m.geom_friction[m.geom_contype > 0, 0] = np.minimum(m.geom_friction[m.geom_contype > 0, 0], change["grip"])
    if "motor" in change:
        m.actuator_ctrlrange[:] *= change["motor"]
    s = show.Show(seed, r)
    if "noise" in change:
        rng, sense = np.random.default_rng(seed + 100), r.sense

        def noisy():
            sense()
            a, b = rng.normal(0, change["noise"], 2)
            r.tilt, r.lean, r.bank = r.tilt + a, r.lean + a, r.bank + b
        r.sense = noisy
    while not s.done and not r.crashed and r.t < 75:
        s.step()
    return "" if s.done and not r.crashed else s.title or s.scene


if __name__ == "__main__":
    with ProcessPoolExecutor(4) as pool:
        out = pool.map(one, [(seed, c) for _, c in TESTS for seed in range(3)])
        for name, _ in TESTS:
            falls = [f for f in (next(out) for _ in range(3)) if f]
            print(f"{name}: {3 - len(falls)} of 3 finished" + (f", fell at: {', '.join(falls)}" if falls else ""), flush=True)
