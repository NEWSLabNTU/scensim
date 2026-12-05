#!/usr/bin/env python3
"""aib.steptest's `steps` record read as an Isaac body's effective lag (#171).

    scripts/steptest_lag.py <steptest out dir> [--json out.json]

aib.steptest's `steps` test drives an acceleration request through sim_vehicle_ecu (so the spec's
lags apply, with Isaac's frame on top): +1.5 m/s^2 at 8 s and -3.0 m/s^2 at 14 s, each from a
speed hold. Each step starts at the last frame before cmd_a first takes its value; the frame
acceleration `a` is fitted from the last frames of the hold to 1.5 s after (scripts/step_fit.py),
its levels the means of the hold's last frames and of the window's last frames.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_fit  # noqa: E402

STEPS = {"throttle": 1.5, "brake": -3.0}
BEFORE, AFTER, LEVEL = 5, 1.5, 5   # hold frames kept, seconds after the step, frames per level


def read(directory):
    """{step name: fit dict + request + t0} from `directory`/steps.csv."""
    path = Path(directory) / "steps.csv"
    if not path.is_file():
        raise SystemExit(f"{path}: no steps.csv (run aib.steptest with --only steps)")
    rows = [{k: float(v) for k, v in r.items() if v not in ("", None)}
            for r in csv.DictReader(open(path))]
    out = {}
    for name, request in STEPS.items():
        i = next((k for k, r in enumerate(rows) if r["cmd_a"] == request
                  and k > 0 and rows[k - 1]["cmd_a"] != request), None)
        if i is None:
            raise SystemExit(f"{path}: no step to {request} m/s^2 in cmd_a")
        t0 = rows[i - 1]["t"]
        window = [r for r in rows[max(0, i - BEFORE):] if r["t"] <= t0 + AFTER]
        y0 = sum(r["a"] for r in window[:BEFORE]) / BEFORE
        y1 = sum(r["a"] for r in window[-LEVEL:]) / LEVEL
        f = step_fit.fit([r["t"] for r in window], [r["a"] for r in window], t0=t0, y0=y0, y1=y1)
        out[name] = {**{k: round(v, 4) for k, v in f.as_dict().items()},
                     "request": request, "t0": t0}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("directory")
    ap.add_argument("--json")
    a = ap.parse_args()
    out = read(a.directory)
    text = json.dumps(out, indent=1)
    if a.json:
        Path(a.json).write_text(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
