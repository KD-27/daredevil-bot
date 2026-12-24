"""The line the robot follows: straight over the obstacles, then fast curves."""
import math

import numpy as np

DS = 0.02
FAST, SIDE, GAS, BRAKE = 5.0, 5.4, 3.6, 3.2         # m/s, and m/s2 sideways, speeding up, braking
# after the step: (length, radius) with + for left; bends are eased in and out
CURVES = [(5.0, 0), (8.0, 3.6), (9.5, -3.6), (9.5, 3.6), (9.0, 0), (12.5, 3.8), (12.0, 0), (8.0, -3.6), (5.5, 0)]
BERM, WALL, WALL_SIDE, WALL_FAST = 5, math.radians(38), 9.5, 6.0    # which bend is banked, how steeply, and m/s2 sideways on it
HIGH = 0.36                                         # height of the robot's weight in the bends
UP, DOWN, DOWN_AT = 4.5, 7.0, .6                     # m over which the wall rises and flattens; how far through at the end of the bend
EASE = 201                                          # points over which a bend is eased in
START, OFF = -3.0, 18.2                             # x where the line starts; where the curves start


def build():
    k = [0.0] * round((OFF - START) / DS)
    for l, r in CURVES:
        k += [1 / r if r else 0.0] * round(l / DS)
    first = round((OFF - START) / DS) + sum(round(l / DS) for l, _ in CURVES[:BERM])
    last = first + round(CURVES[BERM][0] / DS)
    side = np.full(len(k), SIDE)
    side[first - EASE // 2:last + EASE // 2] = WALL_SIDE
    k = np.convolve(k, np.hanning(EASE) / np.hanning(EASE).sum(), "same")
    a = np.concatenate([[0], np.cumsum(k[:-1]) * DS])
    x = START + np.concatenate([[0], np.cumsum(np.cos(a[:-1])) * DS])
    y = np.concatenate([[0], np.cumsum(np.sin(a[:-1])) * DS])
    fast = np.full(len(k), FAST)
    fast[first - round(8 / DS):last + round(4 / DS)] = WALL_FAST
    v = np.minimum(fast, np.sqrt(side / np.maximum(np.abs(k), 1e-6)))
    hold = round(1.6 / DS)                          # no dash for speed in the short gap between two bends
    v = np.array([v[max(0, i - hold):i + 1].min() if k[i:i + 2 * hold].any() else v[i] for i in range(len(v))])
    v[-1] = 0.3
    for i in range(len(v) - 2, -1, -1):             # brake in time for each bend
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * BRAKE * DS))
    # The line above is for the robot's weight. In a bend it leans in, so the wheels run outside that
    # line, and swing out just before the bend: that is countersteering, as on a motorbike.
    v = np.convolve(np.pad(v, 15, "edge"), np.ones(31) / 31, "valid")
    lean = np.arctan(v ** 2 * k / 9.81)
    wx, wy = x + HIGH * np.sin(lean) * np.sin(a), y - HIGH * np.sin(lean) * np.cos(a)
    # the wall rises along with the lean, and flattens more slowly so the ground does not drop away
    n = np.arange(len(k))
    rise = np.clip(np.minimum((n - first) * DS / UP + .6, (last - n) * DS / DOWN + DOWN_AT), 0, 1)
    wall = WALL * rise ** 2 * (3 - 2 * rise)
    dx, dy = np.gradient(wx), np.gradient(wy)
    ds = np.hypot(dx, dy)
    wa = np.unwrap(np.arctan2(dy, dx))
    return wx, wy, wa, np.gradient(wa) / ds, v * ds / DS, -lean, wall


X, Y, A, K, V, LEAN, SLOPE = build()
