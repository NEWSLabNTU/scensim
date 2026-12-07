"""scripts/label_truth_fed.py (issue 202): before #202 every simple pilot drove on the car's
true pose; the script labels each such run (LABEL-truth-fed.md beside its result.json, the
data untouched) so no tool cites it as an evaluation, and lists them."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import label_truth_fed as L  # noqa: E402


def _run(root, name, pilots, **extra):
    d = root / name
    d.mkdir(parents=True)
    (d / "result.json").write_text(json.dumps(
        {"schema": "swb.result/1", "run_id": name, "verdict": "passed", "pilots": pilots,
         **extra}))
    return d


def test_which_runs_were_truth_fed(tmp_path):
    simple = _run(tmp_path / "tb" / "runs", "a", {"ego": {"kind": "simple"}})
    launch = _run(tmp_path / "tb" / "runs", "b",
                  {"ego": {"kind": "launch", "inputs": ["ground_truth"]}})
    _run(tmp_path / "tb" / "runs", "c", {"ego": {"kind": "autoware"}})
    _run(tmp_path / "tb" / "runs", "d", {"ego": {"kind": "simple"}},
         pose_source={"ego": "sensors"})   # after #202: its own record says
    assert L.why(simple) == "pilot ego: kind simple, before issue 202 (the true pose)"
    assert L.why(launch) == "pilot ego: inputs [ground_truth]"
    found = L.find([tmp_path])
    assert [d.name for d, _ in found] == ["a", "b"]


def test_labelling_writes_beside_and_never_overwrites(tmp_path):
    a = _run(tmp_path, "a", {"ego": {"kind": "simple"}})
    before = (a / "result.json").read_bytes()
    assert L.label(a, "why", "2026-12-07") is True
    text = (a / "LABEL-truth-fed.md").read_text()
    assert "scensim #202" in text and "why" in text and "2026-12-07" in text
    assert "—" not in text and "–" not in text and "·" not in text
    assert L.label(a, "other", "2026-12-08") is False
    assert (a / "LABEL-truth-fed.md").read_text() == text
    assert (a / "result.json").read_bytes() == before


def test_dry_run_writes_nothing(tmp_path, capsys):
    a = _run(tmp_path, "a", {"ego": {"kind": "simple"}})
    assert L.main([str(tmp_path), "--dry-run"]) == 0
    assert not (a / "LABEL-truth-fed.md").exists()
    assert str(a) in capsys.readouterr().out
    assert L.main([str(tmp_path), "--list", str(tmp_path / "list.md")]) == 0
    assert (a / "LABEL-truth-fed.md").is_file()
    assert str(a) in (tmp_path / "list.md").read_text()


def test_a_carla_basic_pilot_drove_on_carlas_truth(tmp_path):
    # issue 229: carla_basic reads CARLA's true state; a run already marked debug is not
    # labelled again
    old = _run(tmp_path / "runs", "a", {"ego": {"kind": "carla_basic", "inputs": []}})
    marked = _run(tmp_path / "runs", "b", {"ego": {"kind": "carla_basic",
                                                   "inputs": ["ground_truth"]}},
                  debug=["pilot_truth_pose"])
    assert L.why(old) == "pilot ego: kind carla_basic, CARLA's true state (issue 229)"
    between = _run(tmp_path / "other", "c", {"ego": {"kind": "simple"},
                                             "npc": {"kind": "carla_basic"}},
                   pose_source={"ego": "sensors"})   # after 202, before 229
    assert L.why(between) == "pilot npc: kind carla_basic, CARLA's true state (issue 229)"
    assert L.why(marked) is None
    assert [d.name for d, _ in L.find([tmp_path / "runs"])] == ["a"]
    L.label(old, L.why(old), "2026-12-07")
    text = (old / "LABEL-truth-fed.md").read_text()
    assert "simple pilot" not in text and "pilot drove on" in text


def test_a_missing_root_or_one_with_no_runs_is_refused(tmp_path, capsys):
    # a NAS mount gone empty must not read as "0 truth-fed runs"
    _run(tmp_path / "ok", "a", {"ego": {"kind": "simple"}})
    (tmp_path / "empty").mkdir()
    for bad, why in ((tmp_path / "gone", "no such directory"),
                     (tmp_path / "empty", "no result.json under it")):
        assert L.main([str(tmp_path / "ok"), str(bad), "--dry-run",
                       "--list", str(tmp_path / "list.md")]) == 2
        err = capsys.readouterr().err
        assert f"{bad}: {why}" in err
        assert not (tmp_path / "list.md").exists()
    assert L.main([str(tmp_path / "ok"), "--dry-run"]) == 0
    assert "1 run(s) read" in capsys.readouterr().err
