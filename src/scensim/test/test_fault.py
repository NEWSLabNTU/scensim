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
    assert block == [{**led[0], "entity": "ego"}]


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
