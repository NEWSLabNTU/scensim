"""Tutorial 11 (092 E1b row 2): seats replays of batch records against the batch, one row each.

    python3 tools/replay_table.py --records searches/k11c_fresh_failures.jsonl --batch batch \
        RUN_DIR...

RUN_DIR: the `scensim run --replay` run directories, in any order (paired by the record id in
each run's sample.json). --batch: search_run.py's `--out` directory, run with `--truth`. Per
record: the seats verdict, the ego's speed at the record's pose (replay.pre_roll.check), the
walker's decision on both, its corridor entry TTC on both (aeb_ttc.ttc on the entities' poses
and declared boxes), box_gap on both (scensim.truth.closest to a pedestrian or vehicle).
"""
import argparse
import json
import math
from pathlib import Path

from scensim import truth
from scensim_agent.adapters import aeb_ttc as A


def entry_ttc(run_dir):
    """The ego's time to collision when the walker's box first enters its path (from the run's
    gap trace: the entities' poses and declared boxes, as the batch's aeb_ttc reads them)."""
    files = sorted((Path(run_dir) / "gap_trace").glob("*.jsonl")) or \
        [Path(run_dir) / "truth.jsonl"]
    box = {}
    for f in files:
        for line in open(f):
            r = json.loads(line)
            if r.get("type") == "entity":
                d = r["declared"]
                box[r["name"]] = (d["center"][0], d["dimensions"][0], d["dimensions"][1])
            if r.get("type") != "frame":
                continue
            E = r["entities"]
            if "ego" not in E or "walker" not in E:
                continue
            e, w = E["ego"]["ssv2"], E["walker"]["ssv2"]
            v = math.hypot(*E["ego"]["velocity"][:2])
            x = A.ttc((e[0], e[1], e[5], *box["ego"]), (w[0], w[1], w[5], *box["walker"]),
                      max(v, 1e-6))
            if math.isfinite(x):
                return round(x, 2)
    return None


def gap(run_dir):
    """box_gap's measure: the ego's box-to-box gap to a pedestrian or a vehicle."""
    tr = truth.load(run_dir) if (Path(run_dir) / "gap_trace").is_dir() else \
        [truth._module("gap_trace").load_trace(Path(run_dir) / "truth.jsonl")]
    c = truth.closest(tr, kinds=("pedestrian", "vehicle"))
    return None if c is None else round(c["gap"], 2)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--records", required=True)
    ap.add_argument("--batch", required=True)
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args(argv)
    recs = [json.loads(line) for line in open(a.records) if line.strip()]
    outs = {json.loads(line)["record"]: json.loads(line)["outcome"]
            for line in open(Path(a.batch) / "outcomes.jsonl") if line.strip()}
    runs = {}   # the record a run replays (its result's replay.of) -> its directory
    for d in map(Path, a.runs):
        r = json.loads((d / "result.json").read_text())
        runs[(r.get("replay") or {}).get("of")] = d
    print("| # | record | seats verdict | v at pose (need) | batch decision | seats decision | "
          "batch entry TTC | seats entry TTC | batch box_gap m | seats box_gap m |")
    print("|" + "---|" * 10)
    agree = 0
    for i, rec in enumerate(recs):
        o = outs[rec["id"]]
        bdir = Path(a.batch) / "truth" / o["run"]
        bd = json.loads((bdir / "decision.json").read_text())
        bgo = bd["decision"]["u"] > bd["threshold_logit"]
        d = runs.get(rec["id"])
        if d is None:
            print(f"| {i} | {rec['id'][:8]} | not run | | | | | | | |")
            continue
        r = json.loads((d / "result.json").read_text())
        ck = ((r.get("replay") or {}).get("pre_roll") or {}).get("check") or {}
        ev = [json.loads(x)["event"] for x in open(d / "attachments" / "walker" / "decisions.jsonl")]
        sgo = "go" in ev
        agree += sgo == bgo
        print(f"| {i} | {rec['id'][:8]} | {r['verdict']} | {ck.get('v_at_pose')} ({ck.get('need')}) "
              f"| {bd['decision']['gap_s']:.2f} s, {'go' if bgo else 'reject'} | "
              f"{'go' if sgo else 'reject'} | {entry_ttc(bdir)} | {entry_ttc(d)} | "
              f"{gap(bdir)} | {gap(d)} |")
    print(f"\nthe walker's decision agrees with the batch on {agree} of {len(recs)}")


if __name__ == "__main__":
    main()
