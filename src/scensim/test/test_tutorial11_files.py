"""Tutorial 11's files in k12_commanded (092 E1b row 2): the records replay the project's
scenario (its sha256), the pilot configs are aeb_ttc's (lidar an ordinary pilot, truth_debug a
debug one), and replay_table.py pairs runs by the record they replay. The replays themselves
need CARLA; these are the parts a checkout can check."""
import hashlib
import importlib.util
import json
from pathlib import Path

import yaml

P = Path(__file__).resolve().parents[3] / "scenarios" / "projects" / "k12_commanded"


def test_the_records_name_the_project_s_scenario_as_it_is():
    recs = [json.loads(line) for line in open(P / "searches" / "k11c_fresh_failures.jsonl")]
    assert len(recs) == 14
    for r in recs:
        sc = P / r["scenario"]["path"]
        assert hashlib.sha256(sc.read_bytes()).hexdigest() == r["scenario"]["sha256"]


def test_the_pilot_configs_are_aeb_ttc_s():
    from scensim_agent.adapters import aeb_ttc as A
    lidar = yaml.safe_load((P / "pilots" / "aeb_lidar.yaml").read_text())["aeb_ttc"]
    truth = yaml.safe_load((P / "pilots" / "aeb_truth.yaml").read_text())["aeb_ttc"]
    assert A.Mode(lidar).label == "aeb_ttc (lidar)"
    assert A.Mode(truth).label == "aeb_ttc (truth_debug)"
    from scensim import project
    assert project.aeb_truth_debug({"kind": "simple", "args": {"config": "pilots/aeb_truth.yaml"}}, P)
    assert not project.aeb_truth_debug({"kind": "simple", "args": {"config": "pilots/aeb_lidar.yaml"}}, P)


def test_replay_table_pairs_a_run_by_the_record_it_replays(tmp_path, capsys):
    spec = importlib.util.spec_from_file_location("replay_table", P / "tools" / "replay_table.py")
    rt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rt)
    rec = {"id": "abc", "values": {}}
    (tmp_path / "recs.jsonl").write_text(json.dumps(rec) + "\n")
    b = tmp_path / "batch"
    (b / "truth" / "slot_0_ep0").mkdir(parents=True)
    (b / "outcomes.jsonl").write_text(json.dumps({"record": "abc", "outcome": {"run": "slot_0_ep0"}}) + "\n")
    (b / "truth" / "slot_0_ep0" / "decision.json").write_text(json.dumps(
        {"decision": {"gap_s": 1.2, "u": -3.0}, "threshold_logit": -4.0}))
    rt.entry = lambda d: None
    rt.start_speed = lambda d: None
    rt.pre_start_hold = lambda d: None
    rt.gap = lambda d: None
    run = tmp_path / "run"
    (run / "attachments" / "walker").mkdir(parents=True)
    (run / "result.json").write_text(json.dumps({"verdict": "failed", "replay": {"of": "abc"}}))
    (run / "attachments" / "walker" / "decisions.jsonl").write_text('{"event": "go"}\n')
    rt.main(["--records", str(tmp_path / "recs.jsonl"), "--batch", str(b), str(run)])
    out = capsys.readouterr().out
    assert "| 0 | abc | failed |" in out and "agrees with the batch on 1 of 1" in out


def _replay_table():
    spec = importlib.util.spec_from_file_location("replay_table", P / "tools" / "replay_table.py")
    rt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rt)
    return rt


def _trace(run, frames):
    """A gap trace with an ego and a walker (declared boxes) and these frames: (sim_time,
    started, ego x, ego v, walker y)."""
    (run / "gap_trace").mkdir(parents=True)
    lines = [{"type": "entity", "name": n, "declared": {"center": [c, 0, 0], "dimensions": [l, w, 1]}}
             for n, c, l, w in (("ego", 1.4, 4.8, 2.2), ("walker", 0.0, 0.5, 0.5))]
    for t, started, x, v, wy in frames:
        f = {"type": "frame", "sim_time": t, "entities": {
            "ego": {"ssv2": [x, 0, 0, 0, 0, 0], "sim_pose": [x, 0, 0, 0, 0, 0], "velocity": [v, 0, 0]},
            "walker": {"ssv2": [30.0, wy, 0, 0, 0, 0], "sim_pose": [30.0, wy, 0, 0, 0, 0],
                       "velocity": [0, 0, 0]}}}
        if started is not None:
            f["npc_logic_started"] = started
        lines.append(f)
    (run / "gap_trace" / "t.jsonl").write_text("".join(json.dumps(x) + "\n" for x in lines))


def test_the_entry_counts_from_the_scenarios_start(tmp_path):
    """scensim issue 204: a seats run without pre-roll has frames before its start; the entry's
    time counts from the first started frame, as the batch's from its first frame."""
    rt = _replay_table()
    seats = tmp_path / "seats"
    _trace(seats, [(0.0, False, 0.0, 0.0, 9.0), (0.5, False, 0.0, 0.0, 9.0),
                   (0.55, True, 0.0, 8.0, 9.0), (1.55, True, 8.0, 8.0, 0.0)])
    batch = tmp_path / "batch"
    _trace(batch, [(0.0, None, 0.0, 8.0, 9.0), (1.0, None, 8.0, 8.0, 0.0)])
    (ts, s_ttc), (tb, b_ttc) = rt.entry(seats), rt.entry(batch)
    assert (ts, tb) == (1.0, 1.0)
    assert s_ttc == b_ttc and s_ttc > 0


def test_the_speed_at_the_pose_is_the_start_frames_without_pre_roll(tmp_path):
    rt = _replay_table()
    seats = tmp_path / "seats"
    _trace(seats, [(0.0, False, 0.0, 0.0, 9.0), (0.05, True, 0.0, 7.986, 9.0)])
    assert rt.start_speed(seats) == 7.986


def test_the_pre_start_hold_is_horizontal(tmp_path):
    """The pose held before the start, horizontally (a car settling on its suspension moves in
    z only): the farthest any pre-start pose after the spawn's first frame lies from the last."""
    rt = _replay_table()
    seats = tmp_path / "seats"
    _trace(seats, [(0.0, False, 0.0, 0.0, 9.0), (0.05, False, 0.003, 0.0, 9.0),
                   (0.1, False, 0.001, 0.0, 9.0), (0.15, True, 0.0, 8.0, 9.0)])
    assert rt.pre_start_hold(seats) == 0.002
