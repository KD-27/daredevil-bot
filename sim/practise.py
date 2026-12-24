"""The robot practises: try many versions of a jump, keep the best, try again near those.

    python sim/practise.py step | front | back      prints the best numbers it found
"""
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import build_scene
import moves as V
import robot as B

EDGE = build_scene.STEP["x"] + build_scene.STEP["length"]
# what to vary: lowest, highest
RANGE = {
    "step": dict(push=(200, 420), low=(.16, .22), nose=(-.12, .12), tuck=(.15, .19), reach=(-.25, .25), land=(.24, .38), early=(.3, 1.1), v=(1.4, 2.6)),
    "front": dict(push=(180, 420), low=(.16, .24), nose=(-.1, .5), gather=(0, .22), kick=(-20, 40), tuck=(.15, .19), open_at=(.3, 2.2), reach=(-.35, .35), land=(.26, .40), early=(-.05, .5), v=(.4, 2.2)),
}
RANGE["back"] = dict(RANGE["front"], nose=(-.5, .1), kick=(-40, 20))
_robot = None


def attempt(job):
    """One try. Lower is better; under 10 means it landed and stayed up."""
    global _robot
    kind, p, wobble = job
    p = dict(p)
    r = _robot = _robot or B.Robot()
    rng = np.random.default_rng(wobble)
    v, early = p.pop("v"), p.pop("early")
    late = rng.normal(0, .015) if wobble else 0
    if kind == "step":
        r.stand(x=12.2, v=v)
        line, turns = 14 - early, 0
    else:
        r.stand(x=EDGE - early - v * .6 - .15, z=build_scene.STEP["h"], v=v)
        line, turns = EDGE - early, 1 if kind == "front" else -1
    if wobble:
        r.d.qvel[4] += rng.normal(0, .15)
    if not V.play(r, V.ride(r, until=lambda: r.place[0] > line - v * .35 + late, seconds=3)):
        return 100.0
    r.peak = [0.0] * 3
    ok = V.play(r, V.jump(r, turns=turns, **p))
    if r.touch is None:
        return 90 - min(20, 3 * abs(r.turned)) if turns else 90.0
    t = r.touch
    bad = abs(t["tilt"]) / 8 + abs(t["spin"]) / 3
    on = r.place[0] > 14.05 and r.place[2] > .6 if kind == "step" else r.place[0] > EDGE + .1
    if not ok or not on:
        return 40 + min(bad, 20) - 5 * ok
    low = r.place[0]
    ok = V.play(r, V.ride(r, .8, v=1.0 if kind == "step" else 1.5))
    far = max(0, r.place[0] - 16.2) * 5 if kind == "step" else 0
    return (0 if ok else 30) + bad + far + .02 * max(0, r.peak[1] - 50) + abs(r.speed - (1.0 if kind == "step" else 1.5))


def practise(kind, seconds=55, crowd=64, keep=9, seed=0):
    names, lo, hi = list(RANGE[kind]), *np.array(list(RANGE[kind].values())).T
    rng, mean, spread = np.random.default_rng(seed), (lo + hi) / 2, (hi - lo) / 2.6
    best, tries, t0 = (1e9, None), 0, time.time()
    with ProcessPoolExecutor(5) as pool:
        while time.time() - t0 < seconds:
            X = np.clip(rng.normal(mean, spread, (crowd, len(names))), lo, hi)
            if best[1] is not None:
                X[0] = best[1]
            s = np.array(list(pool.map(attempt, [(kind, dict(zip(names, map(float, x))), 0) for x in X], chunksize=4)))
            order, tries = s.argsort(), tries + crowd
            if s[order[0]] < best[0]:
                best = (s[order[0]], X[order[0]].copy())
            top = X[order[:keep]]
            mean, spread = .25 * mean + .75 * top.mean(0), np.maximum(.3 * spread + .7 * top.std(0), (hi - lo) * .012)
            print(f"{tries:5d} tries  best {best[0]:6.2f}  this round {np.median(s):6.1f}  landed {np.mean(s < 10):.0%}", flush=True)
        for name, x in (("best single", best[1]), ("middle of the best", mean)):
            p = {n: round(float(v), 4) for n, v in zip(names, x)}
            s = list(pool.map(attempt, [(kind, p, w) for w in range(1, 25)], chunksize=2))
            print(f"{name}: with random wobbles it lands {sum(v < 10 for v in s)} of 24\n   {p}", flush=True)


if __name__ == "__main__":
    practise(sys.argv[1], *(float(a) for a in sys.argv[2:3]))
