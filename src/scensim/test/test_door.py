"""scensim #387: `scensim.door`, the command a scenario's CustomCommandAction runs to open or
close a car's door, and how the run reads its calls."""

import json

import pytest

from scensim import door, results


def test_a_door_line_parses():
    assert door.parse(["parked", "fl", "open"]) == {"entity": "parked", "door": "FL", "open": True}
    assert door.parse(["parked", "ALL", "Close"]) == {"entity": "parked", "door": "ALL",
                                                      "open": False}


@pytest.mark.parametrize("argv, why", [
    ([], "want '<entity>"),
    (["parked", "FL"], "want '<entity>"),
    (["parked", "FL", "open", "now"], "want '<entity>"),
    (["parked", "boot", "open"], "no door named 'boot'"),
    (["parked", "FL", "ajar"], "neither open nor close"),
])
def test_a_bad_line_is_refused_by_name(argv, why):
    with pytest.raises(door.DoorError) as e:
        door.parse(argv)
    assert why in str(e.value)


def _env(tmp_path):
    return {"SCENSIM_RUN_DIR": str(tmp_path)}


def test_an_applied_door_exits_0_and_is_recorded(tmp_path, capsys):
    asked = []

    def caller(entity, which, open_):
        asked.append((entity, which, open_))
        return "APPLIED", "", 3.25

    assert door.main(["parked", "FL", "open"], env=_env(tmp_path), caller=caller) == 0
    assert asked == [("parked", "FL", True)]
    assert "applied at 3.250 s" in capsys.readouterr().out
    (t,) = door.attempts(tmp_path)
    assert {k: t[k] for k in ("entity", "door", "open", "result", "sim_time", "exit")} == {
        "entity": "parked", "door": "FL", "open": True, "result": "APPLIED", "sim_time": 3.25,
        "exit": 0}


@pytest.mark.parametrize("result, code", [
    ("UNSUPPORTED_VEHICLE", 1), ("UNSUPPORTED_SIMULATOR", 1), ("UNKNOWN_ENTITY", 1),
    ("REFUSED", 1), ("NO_BRIDGE", 2),
])
def test_a_door_not_applied_exits_nonzero_and_is_recorded(tmp_path, capsys, result, code):
    caller = lambda *a: (result, "why not", None if result == "NO_BRIDGE" else 1.0)  # noqa: E731
    assert door.main(["parked", "RR", "close"], env=_env(tmp_path), caller=caller) == code
    assert f"{result}: why not" in capsys.readouterr().err
    (t,) = door.attempts(tmp_path)
    assert t["result"] == result and t["exit"] == code and t["open"] is False


def test_an_unreadable_line_is_recorded_too(tmp_path):
    assert door.main(["parked", "boot", "open"], env=_env(tmp_path),
                     caller=lambda *a: pytest.fail("called")) == 2
    (t,) = door.attempts(tmp_path)
    assert t["result"] == "UNREADABLE" and "no door named" in t["detail"]


def test_no_calls_leave_no_block():
    assert door.check([]) == (None, None)


def test_every_door_applied_is_a_block_and_no_error():
    tried = [{"sim_time": 2.0, "entity": "parked", "door": "FL", "open": True,
              "result": "APPLIED", "detail": "", "exit": 0},
             {"sim_time": 5.0, "entity": "parked", "door": "FL", "open": False,
              "result": "APPLIED", "detail": "", "exit": 0}]
    block, why = door.check(tried)
    assert why is None
    assert block == [{k: t[k] for k in ("sim_time", "entity", "door", "open", "result",
                                        "detail")} for t in tried]


def test_a_door_not_applied_makes_a_door_refused_error_run():
    tried = [{"sim_time": 2.0, "entity": "parked", "door": "FL", "open": True,
              "result": "APPLIED", "detail": "", "exit": 0},
             {"sim_time": 2.5, "entity": "van", "door": "RR", "open": True,
              "result": "UNSUPPORTED_VEHICLE", "detail": "'van' has no doors", "exit": 1}]
    block, why = door.check(tried)
    assert len(block) == 2
    assert why.kind == "door_refused"
    assert "1 of the scenario's 2" in why and "van RR open: UNSUPPORTED_VEHICLE" in why


def test_a_result_with_doors_round_trips():
    r = results.RunResult("s", "error", doors=[
        {"sim_time": 2.0, "entity": "parked", "door": "FL", "open": True, "result": "APPLIED",
         "detail": ""},
        {"sim_time": None, "entity": "parked", "door": "FL", "open": False,
         "result": "NO_BRIDGE", "detail": "no service"}])
    d = json.loads(r.to_json())
    assert d["doors"][1]["sim_time"] is None
    assert results.RunResult.from_dict(d).doors == r.doors


def test_a_result_without_doors_has_no_doors_key():
    assert "doors" not in results.RunResult("s", "passed").to_dict()


def test_a_malformed_doors_block_is_refused():
    d = results.RunResult("s", "passed").to_dict()
    d["doors"] = [{"entity": "parked", "door": "FL", "result": 1, "detail": ""}]
    with pytest.raises(results.ResultError) as e:
        results.validate(d)
    assert "doors: expected" in str(e.value)
