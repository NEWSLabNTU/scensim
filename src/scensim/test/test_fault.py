"""scensim #198, plan tasks R1 and R5: `scensim.fault`, the command SSv2's
CustomCommandAction runs, and the environment a run gives SSv2 for it."""

import math

import pytest

from scensim import fault


def test_a_dropout_line_parses():
    f = fault.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"])
    assert f == {"kind": "sensor_dropout", "entity": "ego", "sensor": "top", "duration_s": 1.5,
                 "value": None}


@pytest.mark.parametrize("argv, why", [
    ([], "a fault kind"),
    (["sensor_freeze", "entity=ego", "sensor=top", "duration=1"], "sensor_dropout"),
    (["sensor_dropout", "entity=ego", "sensor=top"], "duration"),
    (["sensor_dropout", "entity=ego", "sensor=top", "duration=0"], "duration"),
    (["sensor_dropout", "entity=ego", "sensor=top", "duration=x"], "duration"),
    (["sensor_dropout", "entity=ego", "duration=1"], "sensor"),
    (["sensor_dropout", "sensor=top", "duration=1"], "entity"),
    (["sensor_dropout", "entity=ego", "sensor=top", "duration=1", "onset=2"], "onset"),
    (["sensor_dropout", "entity=ego", "sensor", "duration=1"], "key=value"),
])
def test_a_bad_line_is_refused_by_name(argv, why):
    with pytest.raises(fault.FaultError) as e:
        fault.parse(argv)
    assert why in str(e.value)


class FakeCommander:
    def __init__(self, status="OK", text='{"onset_sim_ns": 1, "end_sim_ns": 2}'):
        self.status, self.text, self.sent = status, text, []

    def __call__(self, relay, name, timeout):
        self.relay, self.name, self.timeout = relay, name, timeout
        return self

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def command(self, entity, name, timeout=None, **args):
        self.sent.append((entity, name, timeout, args))
        return {"status": self.status, "message": self.text}


ENV = {"SCENSIM_RELAY": "tcp://localhost:5560", "SCENSIM_RUN_ID": "r7"}
LINE = ["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"]


def test_main_sends_the_fault_through_the_relay_and_exits_0(capsys):
    c = FakeCommander()
    assert fault.main(LINE, env=ENV, commander=c) == 0
    assert c.relay == "tcp://localhost:5560" and c.timeout <= 5.0
    (entity, name, timeout, args), = c.sent
    assert (entity, name) == ("ego", "sensor_fault") and timeout <= 5.0
    assert args["id"].startswith("r7-") and args["sensor"] == "top"
    assert args["kind"] == "sensor_dropout" and args["duration_s"] == 1.5
    # a kind without a parameter: NaN, Fault.srv's none (the agent protocol writes it null)
    assert math.isnan(args["value"])


def test_main_sends_an_actuator_fault_with_its_value(capsys):
    """scensim #196 R1: the target rides in `sensor` (Fault.srv's field) and the parameter in
    `value`, the kind's default when the line gives none."""
    c = FakeCommander()
    line = ["brake_loss", "entity=ego", "target=brake.front", "remaining=0.3", "duration=2"]
    assert fault.main(line, env=ENV, commander=c) == 0
    (_, name, _, args), = c.sent
    assert name == "sensor_fault"
    assert (args["kind"], args["sensor"], args["value"], args["duration_s"]) == \
        ("brake_loss", "brake.front", 0.3, 2.0)
    c = FakeCommander()
    fault.main(["steer_assist_loss", "entity=ego", "target=steering", "duration=1"], env=ENV,
               commander=c)
    assert c.sent[0][3]["value"] == 0.2


def test_an_actuator_line_that_is_refused_exits_2_by_name(capsys):
    line = ["drive_stuck", "entity=ego", "target=drive", "remaining=0.5", "duration=1"]
    assert fault.main(line, env=ENV, commander=FakeCommander()) == 2
    assert "remaining=: drive_stuck takes no parameter" in capsys.readouterr().err


def test_a_refused_fault_exits_1_with_the_reason(capsys):
    c = FakeCommander("FAILED", "no sensor 'lidar_top'")
    assert fault.main(LINE, env=ENV, commander=c) == 1
    assert "no sensor 'lidar_top'" in capsys.readouterr().err


def test_without_the_runs_environment_it_says_so(capsys):
    assert fault.main(LINE, env={}, commander=FakeCommander()) == 2
    assert "SCENSIM_RELAY" in capsys.readouterr().err


def test_a_run_gives_ssv2_the_relay_its_id_and_its_directory(tmp_path):
    rec = {"ports": {"relay": 5561}}
    assert fault.ssv2_env(rec, "r7", tmp_path) == {"SCENSIM_RELAY": "tcp://localhost:5561",
                                                   "SCENSIM_RUN_ID": "r7",
                                                   "SCENSIM_RUN_DIR": str(tmp_path)}


def test_scensim_fault_is_on_path_after_sourcing():
    """bin/scensim.fault, installed to <prefix>/bin as bin/scensim is: SSv2 fork-execs the
    command by name (CustomCommandAction type="scensim.fault")."""
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    assert (root / "bin" / "scensim.fault").exists()
    setup = (root / "setup.py").read_text()
    assert "'bin/scensim.fault'" in setup and "'scensim.fault = scensim.fault:main'" in setup


# --- R6: the run's record of its faults ---------------------------------------------------------

def test_each_attempt_is_written_to_the_run_directory(tmp_path):
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    fault.main(LINE, env=env, commander=FakeCommander())
    fault.main(LINE, env=env, commander=FakeCommander("FAILED", "already faulted"))
    a = fault.attempts(tmp_path)
    assert [x["exit"] for x in a] == [0, 1] and a[1]["message"] == "already faulted"
    assert a[0]["entity"] == "ego" and a[0]["sensor"] == "top" and a[0]["id"].startswith("r7-")


def test_the_check_merges_attempts_with_the_relays_ledger():
    att = [{"id": "r7-a", "entity": "ego", "kind": "sensor_dropout", "sensor": "top",
            "duration_s": 1.5, "exit": 0, "message": ""}]
    led = [{"id": "r7-a", "kind": "sensor_dropout", "sensor": "top", "duration_s": 1.5,
            "status": "applied", "reason": "", "onset_sim_ns": 1, "end_sim_ns": 2,
            "affected": 30}]
    block, why = fault.check(att, led)
    assert why is None
    # #196: value and approximation, null for a sensor fault
    assert block == [{**led[0], "entity": "ego", "value": None, "approximation": None}]


def test_a_refused_fault_makes_an_error_run():
    att = [{"id": "r7-a", "entity": "ego", "kind": "sensor_dropout", "sensor": "lidar_top",
            "duration_s": 1.5, "exit": 1, "message": "no sensor"}]
    led = [{"id": "r7-a", "kind": "sensor_dropout", "sensor": "lidar_top", "duration_s": 1.5,
            "status": "refused", "reason": "no sensor 'lidar_top'; its sensors: top"}]
    block, why = fault.check(att, led)
    assert why.kind == "fault_refused" and "lidar_top" in why
    assert block[0]["status"] == "refused"


def test_a_fault_that_never_reached_the_relay_is_refused_too():
    att = [{"id": "r7-a", "entity": "ego", "kind": "sensor_dropout", "sensor": "top",
            "duration_s": 1.5, "exit": 1, "message": "the relay at tcp://x: refused"}]
    block, why = fault.check(att, [])
    assert why.kind == "fault_refused" and "never reached the relay" in why
    assert block[0]["status"] == "refused" and "the relay at" in block[0]["reason"]


def test_no_attempt_no_block():
    assert fault.check([], []) == (None, None)


# --- R7: CS4's example names a sensor the car has ----------------------------------------------

# tesla_model3's sensor ids (sim_vehicle_spec vehicles/tesla_model3.yaml), the names acb's and
# aib's fault gates answer to
MODEL3_SENSORS = {"top", "camera6", "imu", "gnss"}


def test_the_cs4_example_faults_a_sensor_the_model3_has():
    import pathlib
    import re
    import xml.etree.ElementTree as ET
    xosc = (pathlib.Path(__file__).resolve().parents[2]
            / "scensim_sampler/examples/cases/cs4_lidar_dropout_cutin.xosc")
    root = ET.parse(xosc).getroot()
    params = {p.get("name"): p.get("value") for p in root.iter("ParameterDeclaration")}
    (action,) = [a for a in root.iter("CustomCommandAction") if a.get("type") == "scensim.fault"]
    words = re.sub(r"\$(\w+)", lambda m: params[m.group(1)], action.text).split()
    f = fault.parse(words)
    assert f["sensor"] in MODEL3_SENSORS, f


# --- scensim #196 R3: result.json's faults gain value and approximation ------------------------

def _strict(text):
    """JSON as the standard has it: NaN and Infinity are not JSON."""
    import json

    def refuse(c):
        raise ValueError(f"not JSON: {c}")
    return json.loads(text, parse_constant=refuse)


def test_every_entry_has_value_and_approximation_null_where_there_is_none():
    """A sensor fault's entry keeps its shape, with value and approximation null; an actuator
    fault's takes the vehicle side's value and approximation (acb's record) where the relay
    kept them, else the asked value and a null approximation (aib's record has none)."""
    att = [{"id": "r7-a", "entity": "ego", "kind": "sensor_dropout", "sensor": "top",
            "duration_s": 1.5, "value": None, "exit": 0, "message": ""},
           {"id": "r7-b", "entity": "ego", "kind": "brake_loss", "sensor": "brake",
            "duration_s": 2.0, "value": 0.3, "exit": 0, "message": ""},
           {"id": "r7-c", "entity": "ego", "kind": "steer_stuck", "sensor": "steering",
            "duration_s": 1.0, "value": None, "exit": 0, "message": ""},
           {"id": "r7-d", "entity": "ego", "kind": "drive_loss", "sensor": "drive",
            "duration_s": 1.0, "value": 0.5, "exit": 0, "message": ""}]
    base = {"status": "applied", "reason": "", "onset_sim_ns": 1, "end_sim_ns": 2}
    led = [{"id": "r7-a", "kind": "sensor_dropout", "sensor": "top", "duration_s": 1.5,
            **base, "affected": 30},
           {"id": "r7-b", "kind": "brake_loss", "sensor": "brake", "duration_s": 2.0,
            "value": 0.3, **base, "affected": 40, "approximation": "brake x remaining"},
           {"id": "r7-c", "kind": "steer_stuck", "sensor": "steering", "duration_s": 1.0,
            "value": None, **base, "affected": 20, "approximation": "steer held"},
           {"id": "r7-d", "kind": "drive_loss", "sensor": "drive", "duration_s": 1.0,
            "value": 0.5, **base, "affected": 240}]
    block, why = fault.check(att, led)
    assert why is None
    got = {f["id"]: (f["value"], f["approximation"]) for f in block}
    assert got == {"r7-a": (None, None), "r7-b": (0.3, "brake x remaining"),
                   "r7-c": (None, "steer held"), "r7-d": (0.5, None)}
    assert block[0] == {**led[0], "entity": "ego", "value": None, "approximation": None}


def test_a_nan_value_is_null_in_the_record():
    att = [{"id": "r7-c", "entity": "ego", "kind": "steer_stuck", "sensor": "steering",
            "duration_s": 1.0, "value": float("nan"), "exit": 0, "message": ""}]
    led = [{"id": "r7-c", "kind": "steer_stuck", "sensor": "steering", "duration_s": 1.0,
            "value": float("nan"), "status": "applied", "reason": "", "onset_sim_ns": 1,
            "end_sim_ns": 2}]
    block, _ = fault.check(att, led)
    assert block[0]["value"] is None
    block, _ = fault.check(att, [])         # never reached the relay: the attempt's
    assert block[0]["value"] is None and block[0]["approximation"] is None


def test_a_refused_actuator_fault_keeps_the_asked_value():
    att = [{"id": "r7-b", "entity": "ego", "kind": "brake_loss", "sensor": "brake.fl",
            "duration_s": 2.0, "value": 0.3, "exit": 1, "message": "refused on CARLA"}]
    led = [{"id": "r7-b", "kind": "brake_loss", "sensor": "brake.fl", "duration_s": 2.0,
            "value": 0.3, "status": "refused", "reason": "brake.fl: not on CARLA"}]
    block, why = fault.check(att, led)
    assert why.kind == "fault_refused" and "brake.fl: not on CARLA" in why
    assert (block[0]["value"], block[0]["approximation"]) == (0.3, None)
    block, why = fault.check(att, [])
    assert (block[0]["value"], block[0]["approximation"]) == (0.3, None)


def test_result_json_with_faults_is_strict_json(tmp_path):
    """A NaN value is written null, never NaN: result.json parses with a strict reader."""
    from scensim.results import RunResult
    entry = {"id": "r7-c", "kind": "steer_stuck", "sensor": "steering", "duration_s": 1.0,
             "entity": "ego", "status": "applied", "reason": "", "onset_sim_ns": 1,
             "end_sim_ns": 2, "affected": 20, "value": float("nan"), "approximation": None}
    sensor = {"id": "r7-a", "kind": "sensor_dropout", "sensor": "top", "duration_s": 1.5,
              "entity": "ego", "status": "applied", "reason": "", "value": None,
              "approximation": None}
    p = RunResult("r", "passed", faults=[entry, sensor]).write(tmp_path / "result.json")
    d = _strict(p.read_text())
    assert d["faults"][0]["value"] is None and d["faults"][1]["value"] is None
    assert RunResult.read(p).faults[0]["approximation"] is None


def test_a_record_with_a_bad_value_or_approximation_is_refused():
    from scensim.results import ResultError, RunResult
    entry = {"id": "r7-c", "kind": "drive_loss", "sensor": "drive", "duration_s": 1.0,
             "entity": "ego", "status": "applied", "value": 0.5, "approximation": None}
    RunResult("r", "passed", faults=[entry]).to_json()
    for bad in ({"value": "0.5"}, {"approximation": 3}):
        with pytest.raises(ResultError, match="faults"):
            RunResult("r", "passed", faults=[{**entry, **bad}]).to_json()


# --- #251: a line the parser refuses is a refused fault, not a silent one ------------------------

@pytest.mark.parametrize("argv, why", [
    (["brake_fade", "entity=ego", "target=brake", "duration=2"], "brake_fade"),
    (["brake_loss", "entity=ego", "target=brake.middle", "duration=2"], "brake.middle"),
    (["drive_stuck", "entity=ego", "target=drive", "duration=2", "remaining=0.5"],
     "takes no parameter"),
])
def test_a_refused_line_writes_its_attempt_and_exits_2(tmp_path, argv, why):
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    sent = FakeCommander()
    assert fault.main(argv, env=env, commander=sent) == 2
    assert sent.sent == []
    [a] = fault.attempts(tmp_path)
    assert a["exit"] == 2 and why in a["message"] and a["id"].startswith("r7-")
    assert a["kind"] == argv[0] and a["entity"] == "ego"


def test_a_refused_line_makes_the_run_fault_refused_with_the_parsers_reason(tmp_path):
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    fault.main(["brake_loss", "entity=ego", "target=brake.middle", "duration=2"], env=env,
               commander=FakeCommander())
    block, why = fault.check(fault.attempts(tmp_path), [])
    assert why.kind == "fault_refused" and "brake.middle" in why
    assert "never reached the relay" not in why
    [f] = block
    assert f["status"] == "refused" and f["kind"] == "brake_loss" and f["sensor"] == "brake.middle"
    assert f["entity"] == "ego" and "its line was refused" in f["reason"]


def test_a_line_without_words_still_leaves_an_attempt(tmp_path):
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    assert fault.main([], env=env, commander=FakeCommander()) == 2
    [a] = fault.attempts(tmp_path)
    assert a["kind"] == "" and a["entity"] == "" and a["sensor"] == "" and a["exit"] == 2
    _, why = fault.check([a], [])
    assert why.kind == "fault_refused"


def test_the_ledger_is_not_asked_about_an_entity_a_refused_line_did_not_name():
    assert fault.ledger_entities([{"entity": "ego", "exit": 0}, {"entity": "", "exit": 2},
                                  {"entity": "bg_av_1", "exit": 2}]) == ["ego"]


def test_a_refused_lines_record_is_strict_json(tmp_path):
    import json
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    for argv in (["sensor_dropout", "entity=ego", "sensor=top", "duration=nan"],
                 ["sensor_dropout", "entity=ego", "sensor=top", "duration=x"], []):
        fault.main(argv, env=env, commander=FakeCommander())
    block, _ = fault.check(fault.attempts(tmp_path), [])

    def no(c):
        raise ValueError(f"not JSON: {c}")
    json.loads(json.dumps(block), parse_constant=no)
    assert [f["duration_s"] for f in block] == [None, None, None]


# --- #253: the run gives scensim.fault its parameter values; key=$name takes them ---------------

def test_ssv2_env_carries_the_runs_parameter_values(tmp_path):
    import json
    env = fault.ssv2_env({"ports": {"relay": 5561}}, "r7", tmp_path, params={"d": "1.5"})
    assert json.loads(env["SCENSIM_FAULT_PARAMS"]) == {"d": "1.5"}
    assert "SCENSIM_FAULT_PARAMS" not in fault.ssv2_env({"ports": {"relay": 5561}}, "r7",
                                                        tmp_path)


def test_a_parameterised_line_reaches_the_relay_with_its_values(tmp_path):
    import json
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path),
           "SCENSIM_FAULT_PARAMS": json.dumps({"fault_sensor": "top", "fault_duration": "1.5"})}
    sent = FakeCommander()
    line = ["sensor_dropout", "entity=ego", "sensor=$fault_sensor", "duration=$fault_duration"]
    assert fault.main(line, env=env, commander=sent) == 0
    [(entity, _, _, args)] = sent.sent
    assert entity == "ego" and args["sensor"] == "top" and args["duration_s"] == 1.5


def test_a_dollar_word_without_the_runs_values_is_fault_refused(tmp_path):
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    line = ["sensor_dropout", "entity=ego", "sensor=top", "duration=$fault_duration"]
    assert fault.main(line, env=env, commander=FakeCommander()) == 2
    _, why = fault.check(fault.attempts(tmp_path), [])
    assert why.kind == "fault_refused" and "no parameter values" in why


def test_the_runs_values_are_the_declared_defaults_with_its_overrides(tmp_path):
    x = tmp_path / "s.xosc"
    x.write_text('<OpenSCENARIO><ParameterDeclarations>'
                 '<ParameterDeclaration name="a" parameterType="string" value="top"/>'
                 '<ParameterDeclaration name="d" parameterType="double" value="1.5"/>'
                 '</ParameterDeclarations></OpenSCENARIO>')
    assert fault.run_parameters(x, {"d": 2}) == {"a": "top", "d": "2"}
    assert fault.run_parameters(x, None) == {"a": "top", "d": "1.5"}
    # a distribution's values are SSv2's to pick: scensim.fault is given none
    assert fault.run_parameters(x, {"d": 2}, distribution=True) is None


# --- #362: a refused line's record names what the line resolved to, and always writes -----------

def test_a_refused_parameterised_line_records_its_resolved_words(tmp_path):
    import json
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path), "SCENSIM_FAULT_PARAMS": json.dumps(
        {"fault_entity": "ego", "fault_target": "brake.middle", "fault_duration": "8"})}
    argv = ["brake_loss", "entity=$fault_entity", "target=$fault_target",
            "duration=$fault_duration"]
    assert fault.main(argv, env=env, commander=FakeCommander()) == 2
    [a] = fault.attempts(tmp_path)
    assert "brake.middle" in a["message"]
    assert (a["entity"], a["sensor"], a["duration_s"]) == ("ego", "brake.middle", 8.0)


def test_a_line_whose_parameters_do_not_resolve_keeps_its_raw_words(tmp_path):
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}   # no parameter values at all
    argv = ["$fault_kind", "entity=ego", "target=drive", "duration=2"]
    assert fault.main(argv, env=env, commander=FakeCommander()) == 2
    [a] = fault.attempts(tmp_path)
    assert (a["kind"], a["entity"], a["sensor"], a["duration_s"]) == (
        "$fault_kind", "ego", "drive", 2.0)


def test_a_refused_entry_without_a_usable_duration_still_writes(tmp_path):
    from scensim.results import RunResult, error_block
    env = {**ENV, "SCENSIM_RUN_DIR": str(tmp_path)}
    fault.main(["sensor_dropout", "entity=ego", "sensor=top", "duration=x"], env=env,
               commander=FakeCommander())
    block, why = fault.check(fault.attempts(tmp_path), [])
    assert block[0]["duration_s"] is None and block[0]["status"] == "refused"
    p = RunResult("r", "error", error=error_block("error", [why]), faults=block).write(
        tmp_path / "result.json")
    assert RunResult.read(p).faults[0]["duration_s"] is None


def test_an_applied_entry_still_needs_a_duration():
    from scensim.results import ResultError, RunResult
    entry = {"id": "a", "kind": "drive_loss", "sensor": "drive", "duration_s": None,
             "entity": "ego", "status": "applied", "value": 0.0, "approximation": None}
    with pytest.raises(ResultError, match="faults"):
        RunResult("r", "passed", faults=[entry]).to_json()
