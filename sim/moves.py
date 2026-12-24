"""What the robot can do. Each move is a generator: one `yield` is one control step (2 ms)."""
import math

import robot as B

DT = B.DT


def ease(a, b, f):
    f = min(1, max(0, f))
    return a + (b - a) * f * f * (3 - 2 * f)


def ride(r, seconds=None, v=None, pull=2.0, leg=None, until=None):
    """Drive on, changing speed gently."""
    t0, l0 = r.t, r.leg
    while (seconds is None or r.t < t0 + seconds) and not (until and until()):
        want = r.v if v is None else v
        r.a = max(-pull, min(pull, (want - r.v) / .15))
        r.v += r.a * DT
        if leg is not None:
            r.leg = ease(l0, leg, (r.t - t0) / .35)
        r.ride()
        yield


def jump(r, push=200.0, low=.19, crouch=.35, nose=0.0, kick=0.0, tuck=.18, turns=0, open_at=.8, land=.36, reach=0.0, gather=.0):
    """Crouch, spring, fold the legs, land.
    nose: lean when it springs. kick: hip torque that starts the somersault. turns: +1 forward, -1 backward.
    open_at: rad left to turn when the legs unfold. reach: lean of the legs at landing."""
    r.a = 0
    yield from ride(r, crouch, leg=low)
    a0, t0 = r.a, r.t
    while r.t < t0 + gather:                    # lean into the flip before springing
        r.a = nose * B.G
        r.v += r.a * DT
        r.ride()
        yield
    r.turned, t0 = r.tilt, r.t
    while r.lm < .405 and r.t < t0 + .35 and not (r.flying and r.t > t0 + .05):
        r.a = nose * B.G
        r.v += r.a * DT
        r.kick = kick
        r.ride(push=push)
        yield
    r.kick, r.a = 0.0, a0
    goal, t0, opened = 2 * math.pi * turns, r.t, turns == 0
    sign = 1 if turns >= 0 else -1
    while r.t < t0 + .05 or r.weight < 8:
        if r.t > t0 + 2 or r.crashed:
            return
        left = sign * (goal - r.turned)
        falling = r.d.qvel[2] < .2
        if turns and left < open_at:
            opened = True
        if turns and not opened:
            r.tuck(tuck, r.turned, quick=1.4)                       # a tight ball spins fastest
        elif turns:
            r.tuck(land, goal + reach, level=goal)
        else:
            r.tuck(land if falling else tuck, reach, level=0.0)
        yield
    # touchdown: carry on at the speed it has, soak up the fall, then stand up
    r.touch = dict(tilt=math.degrees(r.turned - goal), spin=r.tilt_v, drop=-float(r.d.qvel[2]), air=r.t - t0)
    r.turned, r.slip, r.leg = r.tilt, 0.0, .27
    c, s = math.cos(r.heading), math.sin(r.heading)
    r.v = float(c * r.d.qvel[0] + s * r.d.qvel[1])
    r.stiff, r.soft = 900.0, 150.0
    yield from ride(r, .45, leg=.27)
    r.stiff, r.soft = 900.0, 75.0
    yield from ride(r, .3, leg=B.D.LEG)


def play(r, move):
    """Run a move to its end, or until the robot crashes."""
    for _ in move:
        r.step()
        if r.crashed:
            return False
    return True
