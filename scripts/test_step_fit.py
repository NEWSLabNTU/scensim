"""#171: the step-response fit every simulator's step test shares (scripts/step_fit.py).

A response y(t) to a step at t0 from y0 toward y1 is read as a dead time plus a first-order lag,
the spec's model (brakes.dead_time, brakes.time_constant, powertrain.motor_time_constant). The
10 % and 63.2 % crossings, interpolated between frames, give it: for that model t63 - t10 =
tau ln(0.9 / 0.368), so tau = (t63 - t10) / 0.8946 and dead = t63 - t0 - tau. The raw crossings
are kept too (139's rule reads them directly). On synthetic responses with known lags, sampled
at a simulator's frame, it recovers them within a frame; a response that never reaches 63.2 %
or that moves before its step is refused by name."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_fit as F  # noqa: E402

DT = 0.05


def response(dead, tau, t0=1.0, y0=0.0, y1=-3.0, end=6.0, dt=DT):
    """A sampled dead-time plus first-order response: (times, values)."""
    ts = [k * dt for k in range(int(round(end / dt)) + 1)]
    ys = []
    for t in ts:
        s = t - t0 - dead
        ys.append(y0 if s <= 0 else y1 + (y0 - y1) * math.exp(-s / tau))
    return ts, ys


@pytest.mark.parametrize("dead,tau", [(0.08, 0.06), (0.0, 0.2), (0.3, 0.5), (0.15, 0.04)])
def test_known_lags_come_back_within_a_frame(dead, tau):
    ts, ys = response(dead, tau)
    f = F.fit(ts, ys, t0=1.0)
    assert f.dead == pytest.approx(dead, abs=DT)
    assert f.tau == pytest.approx(tau, abs=DT)
    assert f.t10 == pytest.approx(1.0 + dead + tau * math.log(1 / 0.9), abs=DT)
    assert f.y0 == pytest.approx(0.0) and f.y1 == pytest.approx(-3.0, abs=1e-3)


def test_a_rising_step_fits_as_a_falling_one():
    ts, ys = response(0.1, 0.2, y0=5.0, y1=6.5)
    f = F.fit(ts, ys, t0=1.0)
    assert f.y1 == pytest.approx(6.5, abs=1e-3)
    assert f.dead == pytest.approx(0.1, abs=DT) and f.tau == pytest.approx(0.2, abs=DT)


def test_the_crossings_are_interpolated_between_frames():
    ts, ys = response(0.08, 0.06)
    f = F.fit(ts, ys, t0=1.0)
    # interpolated, not the nearest frame: within half a frame even when tau is about a frame
    # (0.06 s at 0.05 s frames: off by ~0.021 s); finer samples (substeps) do better
    assert abs(f.dead - 0.08) < DT / 2 and abs(f.tau - 0.06) < DT / 2
    ts, ys = response(0.08, 0.06, dt=DT / 16)
    f = F.fit(ts, ys, t0=1.0)
    assert abs(f.dead - 0.08) < 0.002 and abs(f.tau - 0.06) < 0.002


def test_given_levels_override_the_read_ones():
    ts, ys = response(0.1, 0.2, end=1.4)     # cut before it settles
    f = F.fit(ts, ys, t0=1.0, y0=0.0, y1=-3.0)
    assert f.y1 == -3.0


def test_a_response_that_never_reaches_63_percent_is_refused():
    ts, ys = response(0.1, 2.0, end=1.5)
    with pytest.raises(ValueError, match="63"):
        F.fit(ts, ys, t0=1.0, y0=0.0, y1=-3.0)


def test_a_response_moving_before_its_step_is_refused():
    ts, ys = response(0.0, 0.1, t0=0.5)
    with pytest.raises(ValueError, match="before the step"):
        F.fit(ts, ys, t0=1.0)


def test_the_record_names_its_numbers():
    ts, ys = response(0.08, 0.06)
    d = F.fit(ts, ys, t0=1.0).as_dict()
    assert set(d) == {"dead", "tau", "y0", "y1", "t10", "t63"}
