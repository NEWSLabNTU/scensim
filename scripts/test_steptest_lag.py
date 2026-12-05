"""#171: aib.steptest's `steps` record read as Isaac's effective lag (scripts/steptest_lag.py).

steps.csv has a row per 0.05 s frame: t, the frame's acceleration a, the request cmd_a. The
throttle step (+1.5 m/s^2) and the brake step (-3.0) each start where cmd_a first takes that
value after a hold; the response a is fitted from the last frames of the hold (step_fit)."""
import csv
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import steptest_lag as L  # noqa: E402

DT = 0.05


def write_steps(path, dead=0.13, tau=0.06, hold_noise=0.0):
    """A steps.csv like aib.steptest's: holds, +1.5 from t 8 s, a hold, -3.0 from t 14 s."""
    rows = []
    for k in range(int(17.0 / DT)):
        t = round((k + 1) * DT, 3)
        if t <= 8.0:
            cmd, target, t0 = 0.0, 0.0, None
        elif t <= 10.0:
            cmd, target, t0 = 1.5, 1.5, 8.0
        elif t <= 14.0:
            cmd, target, t0 = 0.0, 0.0, 10.0
        else:
            cmd, target, t0 = -3.0, -3.0, 14.0
        if t0 is None or t0 == 10.0:
            a = hold_noise * math.sin(7 * t)
        else:
            s = t - t0 - dead
            a = 0.0 if s <= 0 else target * (1 - math.exp(-s / tau))
        rows.append({"t": t, "v": 10.0, "a": a, "cmd_a": cmd, "brake_sum": 0.0,
                     "motor_torque": 0.0})
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return path


def test_both_steps_come_back(tmp_path):
    write_steps(tmp_path / "steps.csv", dead=0.13, tau=0.06)
    out = L.read(tmp_path)
    assert set(out) == {"throttle", "brake"}
    for name in out:
        assert out[name]["dead"] == pytest.approx(0.13, abs=DT)
        assert out[name]["tau"] == pytest.approx(0.06, abs=DT)
    assert out["brake"]["request"] == -3.0 and out["throttle"]["request"] == 1.5
    assert out["brake"]["t0"] == pytest.approx(14.0)


def test_a_hold_that_wanders_a_little_still_fits(tmp_path):
    write_steps(tmp_path / "steps.csv", hold_noise=0.02)
    assert L.read(tmp_path)["brake"]["dead"] == pytest.approx(0.13, abs=DT)


def test_no_steps_record_is_refused_by_name(tmp_path):
    with pytest.raises(SystemExit, match="steps.csv"):
        L.read(tmp_path)
