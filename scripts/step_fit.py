"""A step response read as a dead time plus a first-order lag (#171).

The spec's actuator model (brakes.dead_time, brakes.time_constant, powertrain.motor_time_constant)
is a dead time followed by a first-order lag. A response y(t) to a step at t0 from y0 toward y1
is read through its 10 % and 63.2 % crossings, each interpolated linearly between frames. For
that model the 63.2 % crossing is dead + tau after the step and the 10 % one is
dead + tau ln(1 / 0.9), so

    tau = (t63 - t10) / ln(0.9 / 0.368)        dead = t63 - t0 - tau

The raw crossings are kept as well (139's rule, rl-pi-analysis.md, reads dead time as t10 - t0
and the time constant as t63 - t10). Pure: no simulator, no numpy.
"""
import math
from dataclasses import asdict, dataclass

TEN, SIXTY_THREE = 0.10, 1.0 - math.exp(-1.0)
SPREAD = math.log((1.0 - TEN) / (1.0 - SIXTY_THREE))   # ln(0.9 / 0.368): t63 - t10 = tau x this
STILL = 0.02    # before the step the response may move by at most this share of the step


@dataclass
class Fit:
    dead: float     # s, the model's dead time
    tau: float      # s, the model's time constant
    y0: float       # the level before the step
    y1: float       # the level it steps toward
    t10: float      # s, the 10 % crossing (absolute)
    t63: float      # s, the 63.2 % crossing (absolute)

    def as_dict(self):
        return asdict(self)


def _crossing(ts, ys, t0, level, y0, y1):
    """The first time at or after t0 the response passes `level` (a share of the way)."""
    target = y0 + level * (y1 - y0)
    sign = 1.0 if y1 > y0 else -1.0
    prev = None
    for t, y in zip(ts, ys):
        if t < t0:
            continue
        if sign * (y - target) >= 0.0:
            if prev is None or prev[1] == y:
                return t
            (ta, ya) = prev
            return ta + (target - ya) / (y - ya) * (t - ta)
        prev = (t, y)
    return None


def fit(ts, ys, t0, y0=None, y1=None):
    """The Fit of a response (times `ts`, values `ys`) to a step at `t0`. `y0` defaults to the
    last value at or before t0, `y1` to the last value of the record."""
    ts, ys = list(ts), list(ys)
    if len(ts) != len(ys) or len(ts) < 3:
        raise ValueError("a step response needs at least 3 samples, times and values alike")
    before = [y for t, y in zip(ts, ys) if t <= t0]
    if not before:
        raise ValueError(f"no sample at or before the step at {t0} s")
    y0 = before[-1] if y0 is None else y0
    y1 = ys[-1] if y1 is None else y1
    step = y1 - y0
    if step == 0.0:
        raise ValueError("the response's levels before and after the step are equal")
    moved = max(abs(y - before[0]) for y in before)
    if moved > STILL * abs(step):
        raise ValueError(f"the response moves {moved:.4g} before the step at {t0} s "
                         f"(more than {STILL:.0%} of the step, {abs(step):.4g})")
    t10 = _crossing(ts, ys, t0, TEN, y0, y1)
    t63 = _crossing(ts, ys, t0, SIXTY_THREE, y0, y1)
    if t10 is None or t63 is None:
        raise ValueError(f"the response never reaches 63.2 % of its step ({y0:.4g} to {y1:.4g})")
    tau = (t63 - t10) / SPREAD
    return Fit(dead=t63 - t0 - tau, tau=tau, y0=y0, y1=y1, t10=t10, t63=t63)
