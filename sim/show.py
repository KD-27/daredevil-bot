"""The whole show, start to finish. Nobody steers: the robot does it all.

    python sim/show.py              watch it (a new show starts when one ends)
    python sim/show.py --try 12     run 12 different shows without drawing, and count the crashes
"""
import argparse
import math

import numpy as np

import build_scene
import course as C
import moves as V
import robot as B

DT = B.DT
STEP = dict(push=390.5, low=.1627, nose=-.008, tuck=.1658, reach=-.0356, land=.2509)       # from practise.py
BACK = dict(push=403.5, low=.1878, nose=-.4778, gather=.0733, kick=-32.08, tuck=.166, open_at=.5253, reach=-.0907, land=.3342)
STEP_V, STEP_EARLY, BACK_V, BACK_EARLY = 1.704, .8446, 1.637, .3479
LOW, LEAD, QUICK = .275, .0, 6.0                     # in the bends: leg length, s to lean ahead of a bend, rad/s
EDGE = build_scene.STEP["x"] + build_scene.STEP["length"]


class Show:
    def __init__(self, seed=0, robot=None):
        self.r, self.rng = robot or B.Robot(), np.random.default_rng(seed)
        self.r.stand(leg=.16)
        self.at, self.title, self.scene, self.done = 0, "", "start", False
        self.script = self.play()

    def step(self):
        """One control step. When the script is over, just keep balancing."""
        try:
            next(self.script)
        except StopIteration:
            self.done = True
            self.r.v = self.r.a = 0.0
            self.r.ride()
        self.r.step()

    # --- following the line ------------------------------------------------------
    def follow(self, until, v=None, pull=C.GAS):
        """Follow the line at speed v, or as fast as the bends allow. Leans into every bend."""
        r = self.r
        while not until():
            p = r.wheels
            near = slice(self.at, self.at + 60)
            self.at += int(np.argmin((C.X[near] - p[0]) ** 2 + (C.Y[near] - p[1]) ** 2))
            i = min(self.at, len(C.X) - 1)
            off = -math.sin(C.A[i]) * (p[0] - C.X[i]) + math.cos(C.A[i]) * (p[1] - C.Y[i])
            ahead = min(i + int(r.v * LEAD / C.DS), len(C.X) - 1)
            want = C.V[min(i + 5, len(C.X) - 1)] if v is None else v
            r.a += max(-60 * DT, min(60 * DT, max(-C.BRAKE - .6, min(pull, (want - r.v) / .12)) - r.a))
            r.v = max(0.0, r.v + r.a * DT)
            r.turn = C.K[i] * r.v
            r.yaw = C.A[i] - math.atan2(1.6 * off, r.v + .8)
            real = (r.v / C.V[ahead]) ** 2              # less lean if it is slower than planned
            r.roll_v = max(-QUICK, min(QUICK, (C.LEAN[ahead] * min(1.2, real) - r.roll) / .02))
            r.roll += r.roll_v * DT
            if v is None:
                r.leg += max(-.3 * DT, min(.3 * DT, LOW - r.leg))
            r.ride()
            yield
        r.roll_v = 0.0

    # --- showing off ----------------------------------------------------------------
    def spin(self, way, turns, rate):
        """Spin on the spot, ending up facing the way it started."""
        r, home, speed = self.r, round(self.r.yaw / (2 * math.pi)) * 2 * math.pi, 0.0
        goal = home + way * turns * 2 * math.pi
        while abs(goal - r.yaw) > 2e-3:
            speed = min(speed + 14 * DT, rate, math.sqrt(2 * 14 * abs(goal - r.yaw)) + .02)
            yield from self._turning(way * speed)
        r.turn, r.yaw = 0.0, home
        yield from V.ride(r, .35, v=0)

    def _turning(self, turn):
        r = self.r
        r.turn = turn
        r.yaw += turn * DT
        r.a = max(-1.5, min(1.5, -2 * r.v))
        r.v += r.a * DT
        r.ride()
        yield

    def wave(self, seconds, what):
        """Bob up and down, sway from side to side, or rock back and forth."""
        r, t0 = self.r, self.r.t
        while r.t < t0 + seconds:
            t, soft = r.t - t0, min(1, (r.t - t0) / .4, (t0 + seconds - r.t) / .4)
            r.leg, r.roll, w = B.D.LEG, 0.0, 0.0
            if what in ("bob", "dance"):
                r.leg = .30 + .06 * soft * math.sin(2 * math.pi * 1.25 * t)
            if what in ("sway", "dance"):
                r.roll = (.13 if what == "dance" else .20) * soft * math.sin(2 * math.pi * .625 * t)
            if what == "rock":
                w = 1.1 * soft * math.sin(2 * math.pi * .8 * t)
            r.a = max(-6.0, min(6.0, (w - r.v) / .06))
            r.v += r.a * DT
            r.ride()
            yield
        r.leg, r.roll = B.D.LEG, 0.0
        yield from V.ride(r, .3, v=0)

    def say(self, title, scene):
        self.title, self.scene = title, scene

    # --- the running order ---------------------------------------------------------
    def play(self):
        r, rng = self.r, self.rng
        self.say("", "start")
        yield from V.ride(r, .8)
        yield from V.ride(r, .8, leg=B.D.LEG)
        self.say("Balancing", "start")
        for push in ((55, 0), (-35, 45)):                   # two shoves
            r.d.xfrc_applied[r.body, :2] = push
            yield from V.ride(r, .18, v=0)
            r.d.xfrc_applied[r.body, :2] = 0
            yield from V.ride(r, 1.1, v=0)
        way = float(rng.choice([-1, 1]))
        tricks = [("Dance", lambda: self.wave(3.2, "dance")), ("Sway", lambda: self.wave(3.2, "sway")),
                  ("Bounce", lambda: self.wave(2.0, "bob")), ("Rock", lambda: self.wave(2.5, "rock")),
                  ("Spin", lambda: self.spin(way, 2, 6)), ("Hop", lambda: V.jump(r, push=240, crouch=.3, kick=6.0))]
        pick = [int(i) for i in rng.permutation(4)[:2]] + [4, 5]
        for i in rng.permutation(pick):
            self.say(tricks[i][0], "tricks")
            yield from tricks[i][1]()
            yield from V.ride(r, .25, v=0)
        # the line starts wherever it is now
        self.at = int(np.argmin((C.X - r.place[0]) ** 2 + (C.Y - r.place[1]) ** 2))
        self.say("", "ramp")
        yield from self.follow(lambda: r.place[0] > build_scene.RAMP["x"] - 1.0, v=2.2, pull=2)
        self.say("One-leg ramp", "ramp")
        end = build_scene.RAMP["x"] + 2 * build_scene.RAMP["up"] + build_scene.RAMP["top"]
        yield from self.follow(lambda: r.place[0] > end + .3, v=2.2, pull=2)
        yield from self.follow(lambda: r.place[0] > 14 - STEP_EARLY - STEP_V * .35, v=STEP_V, pull=2)
        self.say("Up the step", "step")
        r.roll = r.turn = 0.0
        yield from V.jump(r, **STEP)
        yield from self.follow(lambda: r.v < .03 or r.place[0] > EDGE - 1.2, v=0, pull=2)
        self.say("", "flip")
        yield from V.ride(r, .5, v=0)
        # back up for a run at the edge
        yield from V.ride(r, v=-.7, pull=1.5, until=lambda: r.place[0] < 14.75)
        yield from V.ride(r, .8, v=0, pull=2)
        self.at = int(np.argmin((C.X - r.place[0]) ** 2 + (C.Y - r.place[1]) ** 2))
        yield from self.follow(lambda: r.place[0] > EDGE - BACK_EARLY - BACK_V * .35, v=BACK_V, pull=2)
        self.say("Backflip", "flip")
        r.roll = r.turn = 0.0
        yield from V.jump(r, turns=-1, **BACK)
        self.say("Full speed", "curves")
        yield from self.follow(lambda: self.at >= len(C.X) - 12)
        self.say("", "end")
        r.roll = r.turn = 0.0
        yield from V.ride(r, 1.0, v=0, pull=3)
        yield from V.ride(r, .7, leg=.17)                   # a bow
        yield from V.ride(r, 1.2, leg=B.D.LEG)


def trial(seed):
    s = Show(seed)
    top = dict(speed=0.0, lean=0.0, ramp=0.0)
    order, last = [], ""
    while not s.done and s.r.t < 75:
        s.step()
        if s.title != last:
            last = s.title
            order.append(f"{last}@{s.r.t:.0f}") if last else None
        top["speed"] = max(top["speed"], s.r.d.qvel[:2] @ [math.cos(s.r.heading), math.sin(s.r.heading)])
        if s.scene == "curves" and not s.r.flying:
            top["lean"] = max(top["lean"], abs(math.degrees(s.r.bank)))
        if s.title == "One-leg ramp":
            top["ramp"] = max(top["ramp"], abs(math.degrees(s.r.bank)))
        if s.r.crashed:
            return seed, f"CRASHED at {s.r.t:.1f} s in '{s.title or s.scene}' x {s.r.place[0]:.1f} y {s.r.place[1]:.1f}", top, order
    return seed, f"finished in {s.r.t:.0f} s" if s.done else "ran out of time", top, order


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--try", dest="tries", type=int)
    a.add_argument("--seed", type=int)
    a = a.parse_args()
    if a.tries:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(4) as pool:
            crashes = 0
            for seed, end, top, order in pool.map(trial, range(a.tries)):
                crashes += not end.startswith("finished")
                print(seed, end, {k: round(float(v), 1) for k, v in top.items()}, " ".join(order) if "CRASH" in end or seed == 0 else "", flush=True)
        print(f"{a.tries - crashes} of {a.tries} finished")
        raise SystemExit(crashes > 0)
    else:
        import window
        window.run(a.seed)
