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
    rt.entry_ttc = lambda d: None
    rt.gap = lambda d: None
    run = tmp_path / "run"
    (run / "attachments" / "walker").mkdir(parents=True)
    (run / "result.json").write_text(json.dumps({"verdict": "failed", "replay": {"of": "abc"}}))
    (run / "attachments" / "walker" / "decisions.jsonl").write_text('{"event": "go"}\n')
    rt.main(["--records", str(tmp_path / "recs.jsonl"), "--batch", str(b), str(run)])
    out = capsys.readouterr().out
    assert "| 0 | abc | failed |" in out and "agrees with the batch on 1 of 1" in out
