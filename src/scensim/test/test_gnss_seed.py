"""The run's GNSS seed reaches a stack pilot's vehicle side (scensim #148). A stack pilot's acb
outlives runs and builds its GNSS noise at each hero's spawn from `gnss_noise_seed` as it holds
then (acb 56e0f9b). So before SSv2 starts, `scensim run` sets that parameter on each CARLA
stack pilot's acb_bridge, in its own domain, to the sample record's seed for the entity, else
the run's; after the run it reads back the seed acb's receiver logged at the spawn into
result.json's `gnss_seeds`: {entity: {sent, applied}}. A refusal, or a receiver that took
another seed, fails the run, by name."""
import time
from types import SimpleNamespace

from scensim import gnss_seed, sampled

REC = {"simulator": "carla", "domains": {"scenario": 9},
       "pilots": [{"entity": "ego", "lifetime": "stack", "domain": 1, "kind": "simple"}],
       "pilot_entries": [{"entity": "ego", "kind": "simple",
                          "args": {"gnss_noise_seed": 0}}]}


class Acb:
    """`ros2 param set` against acb_bridge: records each call, answers as it is told."""

    def __init__(self, ok=True):
        self.calls, self.ok = [], ok

    def __call__(self, rec, argv, pilot, timeout=20.0):
        self.calls.append((argv, pilot["domain"]))
        return ("Set parameter successful\n" if self.ok
                else "Setting parameter failed: Parameter out of range\n"), ""


def spec(pilot_seed=None, seed=3):
    sample = None if pilot_seed is None else {"seeds": {"pilots": {"ego": pilot_seed}}}
    return SimpleNamespace(sample=sample, seed=seed)


def test_a_stack_pilots_gnss_seed_is_the_records():
    assert gnss_seed.wanted(REC, spec(1906034486), REC["pilots"]) == {"ego": 1906034486}


def test_a_run_without_a_record_gives_its_own_seed():
    assert gnss_seed.wanted(REC, spec(seed=31), REC["pilots"]) == {"ego": 31}
    assert gnss_seed.wanted(REC, spec(seed=None), REC["pilots"]) == {"ego": 0}


def test_only_a_carla_stack_pilot_with_a_vehicle_side_takes_one():
    run_pilot = [{**REC["pilots"][0], "lifetime": "run"}]
    assert gnss_seed.wanted(REC, spec(5), run_pilot) == {}
    no_side = {**REC, "pilot_entries": [{"entity": "ego", "kind": "simple", "args": {}}]}
    assert gnss_seed.wanted(no_side, spec(5), REC["pilots"]) == {}
    assert gnss_seed.wanted({**REC, "simulator": "isaac"}, spec(5), REC["pilots"]) == {}


def test_the_seed_is_set_on_acb_bridge_in_the_pilots_domain():
    a = Acb()
    assert gnss_seed.send(REC, {"ego": 7}, REC["pilots"], call=a) == ({"ego": 7}, "")
    argv, domain = a.calls[0]
    # --no-daemon: a daemon would outlive the call in the run's process group (live check)
    assert argv == ["ros2", "param", "set", "--no-daemon", "/acb_bridge", "gnss_noise_seed", "7"]
    assert domain == 1


def test_a_refusal_fails_the_run_by_name():
    sent, why = gnss_seed.send(REC, {"ego": 7}, REC["pilots"], call=Acb(ok=False))
    assert why.startswith("gnss seed: acb_bridge of pilot ego refused gnss_noise_seed 7")
    assert "out of range" in why


ESC = "\x1b"


def log_line(t_iso, seed, frame="gnss_link"):
    return (f"{ESC}[2m{t_iso}{ESC}[0m {ESC}[32m INFO{ESC}[0m {ESC}[2macb_bridge::bridge::"
            f"sensor_bridge{ESC}[0m{ESC}[2m:{ESC}[0m GNSS {frame}: error east/north 0.02 m, up "
            f"0.04 m, bias 0 m (this run's: -0.0000, 0.0000, 0.0000), heading 0.2 deg, attitude "
            f"0.05 deg, seed {seed}\n")


def acb_log(tmp_path, lines, entity="ego"):
    d = tmp_path / "proc" / f"pilot-{entity}" / "2026-12-18_12-45-12" / "node" / "acb_bridge"
    d.mkdir(parents=True)
    (d / "out").write_text("".join(lines))
    return {**REC, "proc": str(tmp_path / "proc")}


def iso(t):
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int(t % 1 * 1e6):06d}Z"


def test_the_seed_applied_is_the_first_receiver_logged_after_the_set(tmp_path):
    t = 1_797_000_000.0
    rec = acb_log(tmp_path, [log_line(iso(t - 30), 0), log_line(iso(t + 2.5), 7),
                             log_line(iso(t + 40), 9)])
    assert gnss_seed.applied(rec, "ego", since=t) == 7
    assert gnss_seed.applied(rec, "ego", since=t + 50) is None


def test_no_log_is_no_seed(tmp_path):
    assert gnss_seed.applied({**REC, "proc": str(tmp_path)}, "ego", since=0.0) is None


def test_the_block_names_a_receiver_that_took_another_seed():
    block, why = gnss_seed.block({"ego": 7}, {"ego": 7})
    assert (block, why) == ({"ego": {"sent": 7, "applied": 7}}, "")
    block, why = gnss_seed.block({"ego": 7}, {"ego": 0})
    assert block == {"ego": {"sent": 7, "applied": 0}}
    assert why == "gnss seed: pilot ego's receiver took seed 0, not the 7 the run set"
    block, why = gnss_seed.block({"ego": 7}, {"ego": None})
    assert why == ("gnss seed: pilot ego's receiver logged no seed after the run set 7 "
                   "(acb_bridge's out)")


def test_a_seed_that_reached_the_gnss_is_applied():
    rec = {"seeds": {"pilots": {"ego": 5}}}
    pilots = [{"entity": "ego", "lifetime": "stack", "kind": "simple"}]
    applied, notes = sampled.applied_seeds(rec, pilots, gnss={"ego": 5})
    assert (applied, notes) == ({"ego": 5}, [])


def test_a_kind_that_uses_no_seed_says_so():
    rec = {"seeds": {"pilots": {"ego": 5}}}
    pilots = [{"entity": "ego", "lifetime": "stack", "kind": "simple"}]
    applied, notes = sampled.applied_seeds(rec, pilots)
    assert applied == {"ego": 0}
    assert notes == ["pilot ego: kind simple uses no seed, and no GNSS took the record's 5"]


def test_a_runs_own_carla_pilot_gets_its_seed_as_a_launch_argument():
    class B:
        def __init__(self, sided):
            self._s = sided

        def sided(self):
            return self._s

    assert gnss_seed.launch_args(REC, B(True), 9) == {"gnss_noise_seed": 9}
    assert gnss_seed.launch_args(REC, B(False), 9) == {}
    assert gnss_seed.launch_args({**REC, "simulator": "isaac"}, B(True), 9) == {}


def test_a_runs_own_pilots_seed_is_read_from_the_runs_logs(tmp_path):
    t = 1_797_000_000.0
    d = tmp_path / "logs" / "pilot-ego" / "2026-12-18_12-45-12" / "node" / "acb_bridge"
    d.mkdir(parents=True)
    (d / "out").write_text(log_line(iso(t + 1), 9))
    assert gnss_seed.applied(REC, "ego", since=t, root=tmp_path / "logs") == 9


def test_result_json_carries_gnss_seeds_and_drops_them_when_absent():
    from scensim import results
    r = results.RunResult(run_id="r", verdict="passed",
                          gnss_seeds={"ego": {"sent": 7, "applied": 7}})
    assert results.RunResult.from_json(r.to_json()).gnss_seeds == {"ego": {"sent": 7,
                                                                           "applied": 7}}
    assert "gnss_seeds" not in results.RunResult(run_id="r", verdict="passed").to_dict()


# --- the Isaac half (option A): the world server's ego node, aib's isaac_vehicle -------------

ISAAC = {"simulator": "isaac", "domains": {"scenario": 9},
         "pilots": [{"entity": "ego", "lifetime": "stack", "domain": 1, "kind": "autoware"}],
         "pilot_entries": [{"entity": "ego", "kind": "autoware", "args": {}}],
         "isaac_gnss": {"entity": "ego", "node": "/isaac_vehicle"}}


def test_the_isaac_ego_takes_the_runs_seed():
    assert gnss_seed.wanted(ISAAC, spec(1906034486), ISAAC["pilots"]) == {"ego": 1906034486}
    assert gnss_seed.wanted(ISAAC, spec(seed=31), ISAAC["pilots"]) == {"ego": 31}
    # the ego node is the world server's: a run's own pilot drives it too
    run_pilot = [{**ISAAC["pilots"][0], "lifetime": "run"}]
    assert gnss_seed.wanted(ISAAC, spec(seed=31), run_pilot) == {"ego": 31}


def test_an_isaac_stack_without_a_seeded_ego_takes_none():
    no_ego = {k: v for k, v in ISAAC.items() if k != "isaac_gnss"}
    assert gnss_seed.wanted(no_ego, spec(5), ISAAC["pilots"]) == {}
    other = [{**ISAAC["pilots"][0], "entity": "npc"}]
    assert gnss_seed.wanted(ISAAC, spec(5), other) == {}


def test_the_isaac_seed_is_set_on_the_ego_node_in_the_pilots_domain():
    a = Acb()
    assert gnss_seed.send(ISAAC, {"ego": 7}, ISAAC["pilots"], call=a) == ({"ego": 7}, "")
    argv, domain = a.calls[0]
    assert argv == ["ros2", "param", "set", "--no-daemon", "/isaac_vehicle", "gnss_noise_seed",
                    "7"]
    assert domain == 1
    sent, why = gnss_seed.send(ISAAC, {"ego": 7}, ISAAC["pilots"], call=Acb(ok=False))
    assert why.startswith("gnss seed: the Isaac ego node /isaac_vehicle of pilot ego refused "
                          "gnss_noise_seed 7")


def aib_line(t, seed, marked=True):
    stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)) + f",{int(t % 1 * 1000):03d}"
    return (f"{stamp} INFO aib: GNSS gnss: error east/north 0.02 m, up 0.04 m, bias 0.0 m, "
            f"heading 0.2 deg, attitude 0.05 deg, seed {seed}"
            + (" (gnss_noise_seed)" if marked else "") + "\n")


def world_log(tmp_path, lines, name="err", when="2026-12-19_23-10-00"):
    d = tmp_path / "proc" / "simulator" / when / "node" / "scensim_isaac_world"
    d.mkdir(parents=True, exist_ok=True)
    (d / name).write_text("".join(lines))
    return {**ISAAC, "proc": str(tmp_path / "proc")}


def test_the_isaac_seed_applied_is_the_first_marked_receiver_after_the_set(tmp_path):
    t = 1_797_000_000.0
    rec = world_log(tmp_path, [aib_line(t - 30, 5), aib_line(t + 1.5, 0, marked=False),
                               aib_line(t + 2.5, 7), aib_line(t + 40, 9)])
    # an unmarked line is the rig's seed: the parameter did not reach that receiver
    assert gnss_seed.applied(rec, "ego", since=t) == 7
    assert gnss_seed.applied(rec, "ego", since=t + 50) is None
    assert gnss_seed.applied(rec, "npc", since=t) is None


def test_a_respawned_world_servers_log_is_read_too(tmp_path):
    t = 1_797_000_000.0
    world_log(tmp_path, [aib_line(t - 30, 5)])
    rec = world_log(tmp_path, [aib_line(t + 3, 11)], name="err.1")
    assert gnss_seed.applied(rec, "ego", since=t) == 11


def test_an_isaac_receiver_that_logged_no_seed_is_named():
    out, why = gnss_seed.block({"ego": 7}, {"ego": None}, simulator="isaac")
    assert out == {"ego": {"sent": 7, "applied": None}}
    assert why == ("gnss seed: pilot ego's receiver logged no seed after the run set 7 "
                   "(the Isaac world server's log)")


# --- #367: the world server logs to out; a fresh CLI may not find the node yet -------------

def test_the_isaac_seed_is_read_from_the_world_servers_out_log(tmp_path):
    # aib's receiver line goes to the world server's stdout (its `out`), as in #196's rerun
    t = 1_797_000_000.0
    world_log(tmp_path, ["start-up noise\n"], name="err")
    rec = world_log(tmp_path, [aib_line(t + 2, 196)], name="out")
    assert gnss_seed.applied(rec, "ego", since=t) == 196
    rec = world_log(tmp_path, [aib_line(t + 9, 197)], name="out.1")
    assert gnss_seed.applied(rec, "ego", since=t + 5) == 197


class Lost:
    """`ros2 param set --no-daemon` that does not find the node the first `misses` times."""

    def __init__(self, misses):
        self.calls, self.misses = 0, misses

    def __call__(self, rec, argv, pilot, timeout=20.0):
        self.calls += 1
        if self.calls <= self.misses:
            return "Node not found\n", ""
        return "Set parameter successful\n", ""


def test_a_node_not_found_is_asked_again(monkeypatch):
    monkeypatch.setattr(gnss_seed.time, "sleep", lambda s: None)
    lost = Lost(misses=2)
    assert gnss_seed.send(ISAAC, {"ego": 7}, ISAAC["pilots"], call=lost) == ({"ego": 7}, "")
    assert lost.calls == 3


def test_a_node_never_found_is_refused_naming_the_attempts(monkeypatch):
    monkeypatch.setattr(gnss_seed.time, "sleep", lambda s: None)
    lost = Lost(misses=99)
    sent, why = gnss_seed.send(ISAAC, {"ego": 7}, ISAAC["pilots"], call=lost)
    assert lost.calls == gnss_seed.FIND_ATTEMPTS
    assert why == (f"gnss seed: the Isaac ego node /isaac_vehicle of pilot ego refused "
                   f"gnss_noise_seed 7 or did not answer: Node not found "
                   f"({gnss_seed.FIND_ATTEMPTS} attempts)")


def test_a_refusal_is_not_asked_again():
    a = Acb(ok=False)
    gnss_seed.send(ISAAC, {"ego": 7}, ISAAC["pilots"], call=a)
    assert len(a.calls) == 1
