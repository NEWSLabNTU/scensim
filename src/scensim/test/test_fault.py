"""scensim #198, plan tasks R1 and R5: `scensim.fault`, the command SSv2's
CustomCommandAction runs, and the environment a run gives SSv2 for it."""
import json

import pytest

from scensim import fault


def test_a_dropout_line_parses():
    f = fault.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"])
    assert f == {"kind": "sensor_dropout", "entity": "ego", "sensor": "top", "duration_s": 1.5}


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


def test_a_refused_fault_exits_1_with_the_reason(capsys):
    c = FakeCommander("FAILED", "no sensor 'lidar_top'")
    assert fault.main(LINE, env=ENV, commander=c) == 1
    assert "no sensor 'lidar_top'" in capsys.readouterr().err


def test_without_the_runs_environment_it_says_so(capsys):
    assert fault.main(LINE, env={}, commander=FakeCommander()) == 2
    assert "SCENSIM_RELAY" in capsys.readouterr().err


def test_a_run_gives_ssv2_the_relay_and_its_id():
    rec = {"ports": {"relay": 5561}}
    assert fault.ssv2_env(rec, "r7") == {"SCENSIM_RELAY": "tcp://localhost:5561",
                                         "SCENSIM_RUN_ID": "r7"}


def test_scensim_fault_is_on_path_after_sourcing():
    """bin/scensim.fault, installed to <prefix>/bin as bin/scensim is: SSv2 fork-execs the
    command by name (CustomCommandAction type="scensim.fault")."""
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    assert (root / "bin" / "scensim.fault").exists()
    setup = (root / "setup.py").read_text()
    assert "'bin/scensim.fault'" in setup and "'scensim.fault = scensim.fault:main'" in setup
