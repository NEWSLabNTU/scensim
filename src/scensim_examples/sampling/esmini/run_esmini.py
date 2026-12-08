"""Run scensim sample records in esmini, one esmini run per record (Tutorial 12, 092 E1c).

    python3 run_esmini.py samples.jsonl -o rows.jsonl [--esmini PATH] [--work DIR]

This is the user's side of the boundary: it imports nothing from scensim. It reads each
record's `values` and `scenario`, plays the scenario in esmini with those values, reads
esmini's CSV log and writes one row per record, `{record, outcome}`, which
`scensim-sample coverage` and `search next` read.

- A record's values reach esmini as OpenSCENARIO's own deterministic ParameterValueDistribution
  with one set (`--param_dist`), naming the scenario file unchanged, so the record's scenario
  sha256 is the file esmini played. A record whose scenario has changed is an error row.
- The score is the closest bumper-to-bumper gap between `ego` and `lead`, in m, over the run.
  0 or less is a contact, which is a failure.
- The ego's emergency brake is a storyboard condition on esmini's true positions: a scripted
  stand-in fed the truth, not a pilot. Every row therefore carries the debug mark
  `aeb_storyboard_truth`. Coverage and search still read the rows, under their debug banner, and
  no claim tool cites them (scensim issues 234 and 259).

esmini: the binary from its release (v3.12.2: esmini-bin_Linux.zip), named by --esmini or by
the environment variable ESMINI_BIN.
"""
import argparse
import csv
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path
from xml.sax.saxutils import quoteattr

MARK = "aeb_storyboard_truth"
STEP = 0.05          # s, esmini's fixed timestep
TIMEOUT = 120        # s, one record's run


def distribution_xml(record, scenario_file):
    """One record as a one-set deterministic ParameterValueDistribution for `scenario_file`.
    repr() keeps every float's digits, so esmini gets the record's values exactly."""
    sets = "".join(f"          <ParameterAssignment parameterRef={quoteattr(k)} "
                   f"value={quoteattr(repr(v))}/>\n" for k, v in record["values"].items())
    return ('<?xml version="1.0" encoding="UTF-8"?>\n<OpenSCENARIO>\n'
            '  <FileHeader revMajor="1" revMinor="3" date="2026-12-08T00:00:00" '
            f'author="run_esmini" description={quoteattr("record " + record["id"])}/>\n'
            '  <ParameterValueDistribution>\n'
            f'    <ScenarioFile filepath={quoteattr(str(scenario_file))}/>\n'
            '    <Deterministic><DeterministicMultiParameterDistribution>'
            '<ValueSetDistribution>\n        <ParameterValueSet>\n' + sets +
            '        </ParameterValueSet>\n'
            '    </ValueSetDistribution></DeterministicMultiParameterDistribution>'
            '</Deterministic>\n  </ParameterValueDistribution>\n</OpenSCENARIO>\n')


def closest_gap(csv_path, ego="ego", lead="lead"):
    """(gap, t): the smallest bumper-to-bumper gap in esmini's CSV log and its time. Each row
    holds every entity's block: name, id, speed, wheel angle, wheel rotation, the box's
    centre (x, y, z) and size (length, width, height), then the world position (x, ...). The
    road is straight along x, so the gap is the lead's rear minus the ego's front along x."""
    best = None
    with open(csv_path, newline="") as f:
        for row in csv.reader(f):
            cells = [c.strip() for c in row]
            if not cells or not cells[0].isdigit():
                continue                                   # esmini's header lines
            e, ld = cells[cells.index(ego, 2):], cells[cells.index(lead, 2):]
            front = float(e[11]) + float(e[5]) + float(e[8]) / 2
            rear = float(ld[11]) + float(ld[5]) - float(ld[8]) / 2
            gap = rear - front
            if best is None or gap < best[0]:
                best = (gap, float(cells[1]))
    if best is None:
        raise ValueError(f"{csv_path}: no frames")
    return best


def row(record, gap):
    return {"record": record, "outcome": {"score": gap, "failed": gap <= 0, "error": False,
                                          "debug": [MARK]}}


def error_row(record, why):
    return {"record": record, "outcome": {"score": None, "failed": False, "error": True,
                                          "debug": [MARK], "why": why}}


def scenario_problem(record, scenario_dir):
    """Why the record's scenario cannot be played as drawn, or None."""
    path = Path(scenario_dir) / record["scenario"]["path"]
    if not path.is_file():
        return f"{path}: not found"
    got = hashlib.sha256(path.read_bytes()).hexdigest()
    if got != record["scenario"]["sha256"]:
        return f"{path} has changed since the record was drawn: sha256 {got}"
    return None


def run_record(record, scenario_dir, work, esmini):
    """Play one record in esmini; its row."""
    why = scenario_problem(record, scenario_dir)
    if why:
        return error_row(record, why)
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    scenario = (Path(scenario_dir) / record["scenario"]["path"]).resolve()
    dist = work / "record.xosc"
    dist.write_text(distribution_xml(record, scenario))
    cmd = [str(esmini), "--osc", str(scenario), "--param_dist", str(dist),
           "--param_permutation", "0", "--headless", "--fixed_timestep", str(STEP),
           "--csv_logger", str(work / "log.csv"), "--logfile_path", str(work / "esmini.txt"),
           "--disable_stdout", "--seed", str(record["seeds"]["world"])]
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=TIMEOUT)
    except (OSError, subprocess.TimeoutExpired) as e:
        return error_row(record, f"esmini did not run: {e}")
    logs = sorted(work.glob("log*.csv"))          # esmini names it log_1_of_1.csv
    if p.returncode != 0 or not logs:
        return error_row(record, f"esmini exited {p.returncode}, logs {[x.name for x in logs]}")
    try:
        gap, _ = closest_gap(logs[0])
    except ValueError as e:
        return error_row(record, str(e))
    return row(record, gap)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("records", help="the sample records (JSONL), beside their scenario")
    ap.add_argument("-o", "--out", required=True, help="the rows (JSONL)")
    ap.add_argument("--esmini", default=os.environ.get("ESMINI_BIN"),
                    help="esmini's binary (default: $ESMINI_BIN)")
    ap.add_argument("--work", default="esmini_runs", help="one directory per record (default: "
                    "esmini_runs)")
    a = ap.parse_args(argv)
    if not a.esmini:
        sys.exit("no esmini: give --esmini or set ESMINI_BIN")
    records = [json.loads(x) for x in Path(a.records).read_text().splitlines() if x.strip()]
    here = Path(a.records).resolve().parent
    rows = [run_record(r, here, Path(a.work) / r["id"][:16], a.esmini) for r in records]
    Path(a.out).write_text("".join(json.dumps(x) + "\n" for x in rows))
    failed = sum(x["outcome"]["failed"] for x in rows)
    errors = sum(x["outcome"]["error"] for x in rows)
    print(f"{len(rows)} records, {failed} failed, {errors} errors, to {a.out} "
          f"(debug: {MARK}, the ego's brake reads esmini's truth)")


if __name__ == "__main__":
    main()
