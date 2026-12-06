"""#171 C1-C7: carla_step_response's drive measures, on synthetic traces (no CARLA).

A trace row is (t, speed, yaw_rate, x, y, accel_along), one per 0.05 s frame, as Rig.run
returns it. C needs: the stop from a speed at full brake (distance, time, peak deceleration),
the time to a speed at full throttle, and the top speed on the flat."""
import math
import sys
import types
from pathlib import Path

import pytest

sys.modules.setdefault("carla", types.ModuleType("carla"))   # the pure helpers need no CARLA
sys.path.insert(0, str(Path(__file__).resolve().parent))
import carla_step_response as S  # noqa: E402

DT = 0.05


def launch_trace(a0=3.0, drag=0.01, seconds=60.0):
    """dv/dt = a0 - drag v^2 from rest along +x: top speed sqrt(a0 / drag)."""
    rows, t, v, x = [], 0.0, 0.0, 0.0
    while t < seconds - 1e-9:
        a = a0 - drag * v * v
        v += a * DT
        x += v * DT
        t += DT
        rows.append((round(t, 3), v, 0.0, x, 0.0, a))
    return rows


def stop_trace(v0=27.78, decel=9.0, ramp=0.2):
    """Full brake from v0 along +x: deceleration ramps linearly to `decel` over `ramp` s."""
    rows, t, v, x = [], 0.0, v0, 0.0
    while v > 0.0:
        a = -decel * min(1.0, t / ramp) if ramp > 0 else -decel
        v = max(0.0, v + a * DT)
        x += v * DT
        t += DT
        rows.append((round(t, 3), v, 0.0, x, 0.0, a))
    rows += [(round(t + DT * k, 3), 0.0, 0.0, x, 0.0, 0.0) for k in range(1, 5)]
    return rows


def test_time_to_interpolates_between_frames():
    tr = [(0.05, 1.0, 0, 0, 0, 0), (0.10, 2.0, 0, 0, 0, 0), (0.15, 3.0, 0, 0, 0, 0)]
    assert S.time_to(tr, 2.5) == pytest.approx(0.125)
    assert S.time_to(tr, 0.5) == pytest.approx(0.05)
    assert S.time_to(tr, 4.0) is None


def test_time_to_on_a_launch():
    tr = launch_trace(a0=2.0, drag=0.0)
    assert S.time_to(tr, 10.0) == pytest.approx(5.0, abs=DT)


def test_top_speed_settled():
    tr = launch_trace(a0=3.0, drag=0.01, seconds=60.0)   # top sqrt(300) = 17.32 m/s
    top = S.top_speed(tr)
    assert top["settled"] is True
    assert top["v_max"] == pytest.approx(math.sqrt(300.0), abs=0.05)
    assert abs(top["accel_tail"]) < 0.05


def test_top_speed_not_settled_extrapolates_and_says_so():
    tr = launch_trace(a0=3.0, drag=0.002, seconds=20.0)  # top 38.7 m/s, reaches ~33 in 20 s
    top = S.top_speed(tr)
    assert top["settled"] is False
    assert top["v_max"] < 36.0
    assert top["v_extrapolated"] == pytest.approx(math.sqrt(1500.0), rel=0.05)


def test_stop_metrics():
    tr = stop_trace(v0=27.78, decel=9.0, ramp=0.2)
    m = S.stop_metrics(tr, (0.0, 0.0), 27.78)
    # v0^2 / 2a plus the ramp's ~v0 ramp / 2
    assert m["stop_distance"] == pytest.approx(27.78 ** 2 / 18 + 27.78 * 0.1, rel=0.03)
    assert m["peak_decel"] == pytest.approx(9.0, abs=0.2)
    assert m["stop_time"] == pytest.approx(27.78 / 9.0 + 0.1, abs=2 * DT)
    assert m["mean_decel"] == pytest.approx(27.78 / m["stop_time"], rel=1e-6)


def test_pursuit_steer_signs():
    # CARLA is left-handed: +y is to the car's right, and +steer turns right.
    assert S.pursuit_steer(0.0, (0.0, 0.0), (10.0, 0.0), 2.9, 70.0) == pytest.approx(0.0)
    assert S.pursuit_steer(0.0, (0.0, 0.0), (10.0, 1.0), 2.9, 70.0) > 0.0
    assert S.pursuit_steer(0.0, (0.0, 0.0), (10.0, -1.0), 2.9, 70.0) < 0.0
    assert S.pursuit_steer(90.0, (0.0, 0.0), (-1.0, 10.0), 2.9, 70.0) > 0.0   # heading +y
    assert -1.0 <= S.pursuit_steer(0.0, (0.0, 0.0), (0.0, 10.0), 2.9, 30.0) <= 1.0


def test_drive_args_in_kmh_and_mph():
    a = S.parse_args(["--out", "x.json", "--stop-from", "100", "--stop-from", "60mph",
                      "--launch-to", "100", "--launch-to", "35mph", "--top-speed"])
    assert a.stop_from == pytest.approx([100 / 3.6, 60 * 0.44704])
    assert a.launch_to == pytest.approx([100 / 3.6, 35 * 0.44704])
    assert a.top_speed is True
