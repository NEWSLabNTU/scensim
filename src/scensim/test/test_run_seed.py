"""A run's world seed reaches the world (scensim #29). Before SSv2 starts, `scensim run` sends the
bridge the sample record's world seed (`seeds.world`), or none for a run without a record, so no
run inherits another's (`~/set_run_seed`); after the run it reads back what the world applied
(`~/get_run_seed`, which changes nothing) into result.json's `world_seed`: {sent, applied,
source}. A bridge that refuses or does not answer fails the run, by name."""
from types import SimpleNamespace

from scensim import results, run

REC = {"domains": {"scenario": 9}}


class Bridge:
    """`ros2 service call` against a bridge: records each call's argv, answers as it is told."""

    def __init__(self, set_ok=True, applied=(7, "run"), sent=7):
        self.calls, self.set_ok, self.applied, self.sent = [], set_ok, applied, sent

    def __call__(self, rec, argv, timeout=20.0):
        self.calls.append(argv)
        if argv[3].endswith("set_run_seed"):
            return (f"response:\nscensim_interfaces.srv.SetRunSeed_Response(success="
                    f"{self.set_ok}, message='{'seed set' if self.set_ok else 'no world'}')\n"), ""
        has = self.sent is not None
        return ("response:\nscensim_interfaces.srv.GetRunSeed_Response(has_sent="
                f"{has}, sent_seed={self.sent or 0}, applied_seed={self.applied[0]}, "
                f"applied_source='{self.applied[1]}')\n"), ""


def spec(world=None):
    return SimpleNamespace(sample=None if world is None else {"seeds": {"world": world}})


def test_a_sampled_runs_world_seed_is_sent():
    b = Bridge()
    sent, why = run.send_run_seed(REC, spec(7), call=b)
    assert (sent, why) == (7, "")
    assert b.calls[0][3:5] == ["/scenario_world_bridge/set_run_seed",
                               "scensim_interfaces/srv/SetRunSeed"]
    assert b.calls[0][5] == "{has_seed: true, seed: 7}"


def test_seed_zero_is_a_seed():
    b = Bridge()
    assert run.send_run_seed(REC, spec(0), call=b) == (0, "")
    assert b.calls[0][5] == "{has_seed: true, seed: 0}"


def test_a_run_without_a_record_sends_none_so_none_is_inherited():
    b = Bridge()
    assert run.send_run_seed(REC, spec(), call=b) == (None, "")
    assert b.calls[0][5] == "{has_seed: false, seed: 0}"


def test_a_refusal_fails_the_run_by_name():
    sent, why = run.send_run_seed(REC, spec(7), call=Bridge(set_ok=False))
    assert why.startswith("run seed: the bridge's set_run_seed refused or did not answer")
    assert "no world" in why


def test_what_the_world_applied_is_read_back():
    b = Bridge(applied=(7, "run"))
    assert run.read_run_seed(REC, call=b) == {"sent": 7, "applied": 7, "source": "run"}
    b = Bridge(applied=(2017, "config"), sent=None)
    assert run.read_run_seed(REC, call=b) == {"sent": None, "applied": 2017, "source": "config"}


def test_an_unanswered_read_back_is_recorded_as_unknown():
    def silent(rec, argv, timeout=20.0):
        return "", "no answer"
    assert run.read_run_seed(REC, call=silent) == {"sent": None, "applied": None,
                                                    "source": "unknown: no answer"}


def test_result_json_carries_world_seed_and_drops_it_when_absent():
    r = results.RunResult(run_id="r", verdict="passed",
                          world_seed={"sent": 7, "applied": 7, "source": "run"})
    assert results.RunResult.from_json(r.to_json()).world_seed["applied"] == 7
    assert "world_seed" not in results.RunResult(run_id="r", verdict="passed").to_dict()
