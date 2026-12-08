"""Tutorial 11 (092 E1b row 2): seats replays of batch records against the batch, one row each.

    python3 tools/replay_table.py --records searches/k11c_fresh_failures.jsonl --batch batch \
        RUN_DIR...

RUN_DIR: the `scensim run --replay` run directories, in any order (paired by the record id in
each run's sample.json). --batch: the batch's `--out` directory (`scensim search run
<records> --on batch --out DIR --truth`). Per
record: the seats verdict; the ego's speed at the record's pose (a pre-roll's check, or the
start frame's when the ego started there, scensim issue 204) against the record's; how far its
pose moved before the start, horizontally; the walker's decision on both; its corridor entry on
both, s from the scenario's start and the ego's TTC then (aeb_ttc.ttc on the entities' poses
and declared boxes); box_gap on both (scensim.truth.closest to a pedestrian or vehicle).
"""
import argparse
import json
import math
from pathlib import Path

from scensim import truth
from scensim_agent.adapters import aeb_ttc as A


def frames(run_dir):
    """The declared boxes and the frames of a run's gap trace (a batch slot's truth.jsonl)."""
    files = sorted((Path(run_dir) / "gap_trace").glob("*.jsonl")) or \
        [Path(run_dir) / "truth.jsonl"]
    box, out = {}, []
    for f in files:
        for line in open(f):
            r = json.loads(line)
            if r.get("type") == "entity":
                d = r["declared"]
                box[r["name"]] = (d["center"][0], d["dimensions"][0], d["dimensions"][1])
            elif r.get("type") == "frame":
                out.append(r)
    return box, out


def start_index(fr):
    """The scenario's start: the first frame with SSv2's NPC logic started (a seats run steps
    before it; scensim issue 204), else the first frame (the batch starts at its first)."""
    return next((i for i, r in enumerate(fr) if r.get("npc_logic_started")), 0)


def entry(run_dir):
    """When the walker's box first enters the ego's path, s from the scenario's start, and the
    ego's time to collision then (as the batch's aeb_ttc reads them); None if it never does. The
    time matters where the TTC is 0 on both sides (the walker steps in with the ego upon it)."""
    box, fr = frames(run_dir)
    t0 = fr[start_index(fr)]["sim_time"] if fr else 0.0
    for r in fr:
        E = r["entities"]
        if "ego" not in E or "walker" not in E:
            continue
        e, w = E["ego"]["ssv2"], E["walker"]["ssv2"]
        v = math.hypot(*E["ego"]["velocity"][:2])
        x = A.ttc((e[0], e[1], e[5], *box["ego"]), (w[0], w[1], w[5], *box["walker"]),
                  max(v, 1e-6))
        if math.isfinite(x):
            return round(r["sim_time"] - t0, 3), round(x, 2)
    return None


def start_speed(run_dir):
    """The ego's speed on the start frame, m/s: at the record's pose when no pre-roll moved it."""
    _, fr = frames(run_dir)
    if not fr:
        return None
    v = fr[start_index(fr)]["entities"].get("ego", {}).get("velocity")
    return None if v is None else round(math.sqrt(sum(c * c for c in v)), 3)


def pre_start_hold(run_dir):
    """How far the ego's pose moved before the start, horizontally, m: the farthest any
    pre-start pose after the spawn's first frame lies from the last (a car settling on its
    suspension moves in z only). None without pre-start frames."""
    _, fr = frames(run_dir)
    poses = [r["entities"]["ego"]["sim_pose"][:2] for r in fr[1:start_index(fr)]
             if "ego" in r["entities"]]
    if not poses:
        return None
    return round(max(math.dist(p, poses[-1]) for p in poses), 4)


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
    print("| # | record | seats verdict | v at pose (need) | pre-start hold m | batch decision | "
          "seats decision | batch entry t s, TTC s | seats entry t s, TTC s | batch box_gap m | "
          "seats box_gap m |")
    print("|" + "---|" * 11)
    agree = 0
    for i, rec in enumerate(recs):
        o = outs[rec["id"]]
        bdir = Path(a.batch) / "truth" / o["run"]
        bd = json.loads((bdir / "decision.json").read_text())
        bgo = bd["decision"]["u"] > bd["threshold_logit"]
        d = runs.get(rec["id"])
        if d is None:
            print(f"| {i} | {rec['id'][:8]} | not run | | | | | | | | |")
            continue
        r = json.loads((d / "result.json").read_text())
        ck = ((r.get("replay") or {}).get("pre_roll") or {}).get("check") or {}
        ev = [json.loads(x)["event"] for x in open(d / "attachments" / "walker" / "decisions.jsonl")]
        sgo = "go" in ev
        agree += sgo == bgo
        if ck:   # a pre-roll's own check
            at_pose = f"{ck.get('v_at_pose')} ({ck.get('need')})"
        else:    # started at the record's pose (scensim issue 204): its start frame
            at_pose = f"{start_speed(d)} ({rec['values'].get('ego_speed')})"
        print(f"| {i} | {rec['id'][:8]} | {r['verdict']} | {at_pose} | {pre_start_hold(d)} "
              f"| {bd['decision']['gap_s']:.2f} s, {'go' if bgo else 'reject'} | "
              f"{'go' if sgo else 'reject'} | {entry(bdir)} | {entry(d)} | "
              f"{gap(bdir)} | {gap(d)} |")
    print(f"\nthe walker's decision agrees with the batch on {agree} of {len(recs)}")


if __name__ == "__main__":
    main()
