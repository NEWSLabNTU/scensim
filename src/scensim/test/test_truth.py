"""scensim.truth (roadmap 092 K4): the run's truth file for judges, and the closest-approach judge."""
import json
import math

import pytest

from scensim import truth


# the helpers live in truth_files (issue 258: pytest-free, for the Isaac lane's tests too)
from truth_files import END, EP, entity, frame, write  # noqa: E402,F401


def test_closest_is_box_to_box_with_the_offset_taken_off(tmp_path):
    # the npc's body sits 1.5 m ahead of its entity origin (offset), so its box is where the
    # entity origin is; ego at 0, npc's body at 7.5 => entity at 6.0; boxes 4 m long: gap 2.0
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("npc", "vehicle", 1, offset=(1.5, 0, 0)),
                     frame(1, {"ego": (0, 0, 0), "npc": (9.5, 0, 0)}),
                     frame(2, {"ego": (0, 0, 0), "npc": (7.5, 0, 0)}),
                     frame(3, {"ego": (0, 0, 0), "npc": (8.5, 0, 0)}), END])
    c = truth.closest(truth.load(tmp_path))
    assert c["entity"] == "npc" and c["frame"] == 2 and math.isclose(c["gap"], 2.0, abs_tol=1e-9)


def test_the_judge_passes_and_fails_by_min_gap(tmp_path, capsys):
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("npc", "vehicle", 1),
                     frame(1, {"ego": (0, 0, 0), "npc": (4.3, 0, 0)}), END])
    assert truth.main(["closest", "--min-gap", "0.2", str(tmp_path)]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["verdict"] == "passed" and out["measure"].startswith("box to box")
    assert truth.main(["closest", "--min-gap", "0.5", str(tmp_path)]) == 1
    out = json.loads(capsys.readouterr().out)
    assert out["verdict"] == "failed" and "within 0.3 m of npc" in out["message"]
    # overlapping: negative
    write(tmp_path, [EP, entity("ego", "ego", 0), entity("npc", "vehicle", 1),
                     frame(1, {"ego": (0, 0, 0), "npc": (3.0, 0, 0)}), END])
    assert truth.main(["closest", str(tmp_path)]) == 1
    assert json.loads(capsys.readouterr().out)["closest"]["gap"] < 0


def test_a_run_without_a_truth_file_is_an_error(tmp_path, capsys):
    assert truth.main(["closest", str(tmp_path)]) == 2
    assert json.loads(capsys.readouterr().out)["verdict"] == "error"


def test_a_schema_1_trace_reads_the_same(tmp_path):
    ep1 = {k: v for k, v in EP.items() if k not in ("map", "step_time")} | {"schema": 1}
    ent = []
    for e in (entity("ego", "ego", 0), entity("npc", "vehicle", 1)):
        e = {k: v for k, v in e.items() if k not in ("index", "role", "subtype")}
        e["actor_id"], e["blueprint"], e["blueprint_box"] = e.pop("sim_id"), e.pop("asset"), e.pop("asset_box")
        ent.append(e)
    f = frame(1, {"ego": (0, 0, 0), "npc": (5.0, 0, 0)})
    f.pop("sim_time_ns")
    f["carla_frame"] = f.pop("sim_frame")
    for s in f["entities"].values():
        s["carla"] = s.pop("sim_pose")
        s.pop("angular_velocity"), s.pop("velocity_source")
    write(tmp_path, [ep1, *ent, f, END])
    c = truth.closest(truth.load(tmp_path))
    assert math.isclose(c["gap"], 1.0, abs_tol=1e-9)


def test_a_schema_3_trace_with_a_commanded_walker_reads_the_same(tmp_path):
    # roadmap 092 K12: the role `model` and the walker's cmd_frame change nothing a judge reads
    walker = entity("walker", "pedestrian", 1, dims=(0.6, 0.6, 1.8)) | {"role": "model"}
    lines = [EP | {"schema": 3}, entity("ego", "ego", 0), walker]
    for n, x in ((1, 5.0), (2, 4.0), (3, 4.5)):
        f = frame(n, {"ego": (0, 0, 0), "walker": (x, 0, 0)})
        f["entities"]["walker"]["cmd_frame"] = n - 1
        lines.append(f)
    write(tmp_path, [*lines, END])
    (trace,) = truth.load(tmp_path)
    assert trace.episode.schema == 3 and trace.entities["walker"].role == "model"
    assert [f.entities["walker"].cmd_frame for f in trace.frames] == [0, 1, 2]
    assert trace.frames[0].entities["ego"].cmd_frame is None
    c = truth.closest([trace])
    # ego 4 m long, walker 0.6 m: box to box at x = 4.0 is 4.0 - 2.0 - 0.3
    assert c["entity"] == "walker" and c["frame"] == 2 and math.isclose(c["gap"], 1.7, abs_tol=1e-9)


def test_start_frames_counts_the_frames_before_npc_logic(tmp_path):
    lines = [EP, entity("ego", "ego", 0)]
    for k, started in enumerate([False, False, False, True, True]):
        f = frame(k + 1, {"ego": (0, 0, 0)})
        f["npc_logic_started"] = started
        lines.append(f)
    write(tmp_path, lines + [dict(END, frames=5)])
    assert truth.start_frames(truth.load(tmp_path)[0]) == 3


def test_start_frames_counts_by_frame_number_and_refuses_a_gap(tmp_path):
    def trace(numbers, started_from, mixed=False):
        lines = [EP, entity("ego", "ego", 0)]
        for k in numbers:
            f = frame(k, {"ego": (0, 0, 0)})
            if not (mixed and k == numbers[0]):
                f["npc_logic_started"] = k >= started_from
            lines.append(f)
        write(tmp_path, lines + [dict(END, frames=len(numbers))])
        return truth.load(tmp_path)[0]
    assert truth.start_frames(trace([3, 4, 5, 6], 5)) == 2       # from the first line's number
    assert truth.start_frames(trace([1, 2, 4, 5], 5)) is None    # frame 3 dropped before it
    assert truth.start_frames(trace([1, 2, 3, 5], 3)) == 2       # a drop after it does not matter
    assert truth.start_frames(trace([1, 2, 3, 4], 3, mixed=True)) is None


def test_start_frames_is_none_when_the_trace_does_not_say(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), frame(1, {"ego": (0, 0, 0)}), END])
    assert truth.start_frames(truth.load(tmp_path)[0]) is None


# --- the clock (roadmap 092 K4, time-and-ticking.md lockstep and paced) --------------------

def timed(walls_ms):
    """A trace whose frame k is 50 ms of simulated time on, answered at walls_ms[k]."""
    lines = [EP, entity("ego", "ego", 0)]
    for k, w in enumerate(walls_ms):
        f = frame(k + 1, {"ego": (0, 0, 0)})
        f["wall_ns"] = int(w * 1e6)
        lines.append(f)
    return lines + [dict(END, frames=len(walls_ms))]


def test_lockstep_records_the_lag_and_never_judges_it(tmp_path):
    write(tmp_path, timed([0, 50, 130, 230]))      # the third step overran by 30 ms, never caught up
    c = truth.clock(truth.load(tmp_path), "lockstep", None)
    assert c["mode"] == "lockstep" and c["ok"] and c["frames"] == 4
    assert c["lag_s"]["max"] == pytest.approx(0.08) and c["lag_s"]["final"] == pytest.approx(0.08)
    assert c["lag_s"]["p50"] == pytest.approx(0.0)


def test_paced_over_its_budget_is_not_ok(tmp_path):
    write(tmp_path, timed([0, 50, 130, 230]))
    c = truth.clock(truth.load(tmp_path), "paced", 0.05)
    assert not c["ok"] and c["frames_over"] == 1 and c["max_lag_s"] == 0.05   # lags 0, 0, 30, 80 ms
    assert truth.clock(truth.load(tmp_path), "paced", 0.1)["ok"]


def test_the_lag_follows_the_real_time_factor(tmp_path):
    write(tmp_path, timed([0, 25, 50, 75]))       # twice as fast as real time
    assert truth.clock(truth.load(tmp_path), "lockstep", None, rtf=2.0)["lag_s"]["max"] == \
        pytest.approx(0.0, abs=1e-9)
    assert truth.clock(truth.load(tmp_path), "lockstep", None)["lag_s"]["final"] < 0  # ahead at 1


def test_a_trace_without_wall_stamps_has_no_clock(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), frame(1, {"ego": (0, 0, 0)}), END])
    assert truth.clock(truth.load(tmp_path), "paced", 0.05) is None


def test_the_clock_settings_are_checked():
    assert truth.problems({}) == []
    assert truth.problems({"clock": {"mode": "lockstep"}}) == []
    assert truth.problems({"clock": {"mode": "paced", "max_lag_s": 0.05}}) == []
    msgs = " ".join(m for _, m in truth.problems({"clock": {"mode": "paced"},
                                                  "ssv2": {"global_real_time_factor": 2},
                                                  "logging": {"gap_trace": False}}))
    assert "budget" in msgs and "must be 1" in msgs and "gap_trace: false" in msgs
    assert truth.problems({"clock": {"mode": "fast", "max_lag_s": -1, "x": 1}}) == [
        ("clock.x", "unknown key (mode, max_lag_s)"),
        ("clock.mode", "is lockstep or paced, not 'fast'"),
        ("clock.max_lag_s", "is a positive number of seconds")]


def test_the_runs_own_real_time_factor_wins_over_the_testbenchs():
    ps = {"clock": {"mode": "paced", "max_lag_s": 0.05}, "ssv2": {"global_real_time_factor": 1}}
    assert truth.settings(ps)["rtf"] == 1.0
    assert truth.settings(ps, {"global_real_time_factor": 2.0})["rtf"] == 2.0


def _commanded_trace(tmp_path, cmd_frames, counts=None, name="20261123T000000.000Z_1.jsonl",
                     started_from=None):
    walker = entity("walker", "pedestrian", 1, dims=(0.6, 0.6, 1.8)) | {"role": "model"}
    lines = [EP | {"schema": 3}, entity("ego", "ego", 0), walker]
    for n, cf in enumerate(cmd_frames, start=1):
        f = frame(n, {"ego": (0, 0, 0), "walker": (5.0, 0, 0)})
        f["entities"]["walker"]["cmd_frame"] = cf
        if started_from is not None:
            f["npc_logic_started"] = n >= started_from
        if counts is not None:
            f["commands"] = counts
        lines.append(f)
    write(tmp_path, [*lines, END | {"frame": len(cmd_frames), "frames": len(cmd_frames)}], name)
    return truth.load(tmp_path)


def test_commands_lag_one_under_lockstep_is_ok(tmp_path):
    traces = _commanded_trace(tmp_path, [0, 101, 102, 103, 104],
                              {"unknown_entity": 0, "gate_misses": 0, "malformed": 0})
    c = truth.commands(traces, lockstep=True)
    assert c["ok"] and c["mode"] == "lockstep"
    w = c["entities"]["walker"]
    assert w == {"commanded_frames": 4, "held_frames": 0, "uncommanded_frames": 1,
                 "lost_frames": 0, "unmatched_frames": 0,
                 "lag_frames": {"p50": 1, "p95": 1, "max": 1}}
    assert (c["unknown_entity"], c["gate_misses"], c["malformed"]) == (0, 0, 0)


def test_commands_the_frames_before_npc_logic_are_held_not_uncommanded(tmp_path):
    """Issue 163: a model on seats waits for SSv2's NPC logic, so the frames before it carry no
    command by design. They are held, apart from the one frame before the first answer, and
    lockstep is still ok; an uncommanded frame after NPC logic starts still counts."""
    traces = _commanded_trace(tmp_path, [0, 0, 0, 0, 104, 105, 106], started_from=4,
                              counts={"unknown_entity": 0, "gate_misses": 0, "malformed": 0})
    c = truth.commands(traces, lockstep=True)
    w = c["entities"]["walker"]
    assert c["ok"], c
    assert (w["held_frames"], w["uncommanded_frames"], w["commanded_frames"]) == (3, 1, 3)
    traces = _commanded_trace(tmp_path, [0, 0, 0, 0, 0, 105, 106], started_from=4,
                              counts={"unknown_entity": 0, "gate_misses": 0, "malformed": 0})
    assert not truth.commands(traces, lockstep=True)["ok"]


def test_commands_a_late_command_fails_lockstep_and_is_a_record_free_running(tmp_path):
    traces = _commanded_trace(tmp_path, [0, 101, 101, 103, 104],
                              {"unknown_entity": 2, "gate_misses": 1, "malformed": 0})
    c = truth.commands(traces, lockstep=True)
    assert not c["ok"]
    assert c["entities"]["walker"]["lag_frames"] == {"p50": 1, "p95": 2, "max": 2}
    assert (c["unknown_entity"], c["gate_misses"]) == (2, 1)
    assert truth.commands(traces, lockstep=False)["ok"]


def test_commands_stale_is_reported_outside_ok(tmp_path):
    # 092 K12's second exit runs: a previous run's last command, read after the next run's
    # reset, is dropped as stale and counted; a leak to see, never a failed run
    traces = _commanded_trace(tmp_path, [0, 101, 102, 103],
                              {"unknown_entity": 0, "gate_misses": 0, "malformed": 0,
                               "stale": 1})
    c = truth.commands(traces, lockstep=True)
    assert c["ok"] and (c["unknown_entity"], c["stale"]) == (0, 1)


def test_commands_a_schema_3_file_without_stale_reads_it_as_0(tmp_path):
    traces = _commanded_trace(tmp_path, [0, 101, 102],
                              {"unknown_entity": 0, "gate_misses": 0, "malformed": 0})
    assert truth.commands(traces, lockstep=True)["stale"] == 0


def test_commands_foreign_or_an_owner_change_fails_lockstep_and_is_a_record_free(tmp_path):
    # scensim #178: a follower that does not own the walker sent it commands (task 6 r3b's
    # leftover attachments), or the walker passed to another follower: under lockstep the run
    # was not driven by its own model alone
    base = {"unknown_entity": 0, "gate_misses": 0, "malformed": 0, "stale": 0}
    traces = _commanded_trace(tmp_path / "f", [0, 101, 102, 103], base | {"foreign": 3})
    c = truth.commands(traces, lockstep=True)
    assert not c["ok"] and (c["foreign"], c["owner_changes"]) == (3, 0)
    assert truth.commands(traces, lockstep=False)["ok"]
    traces = _commanded_trace(tmp_path / "o", [0, 101, 102, 103], base | {"owner_changes": 1})
    c = truth.commands(traces, lockstep=True)
    assert not c["ok"] and c["owner_changes"] == 1
    traces = _commanded_trace(tmp_path / "clean", [0, 101, 102, 103], base)
    c = truth.commands(traces, lockstep=True)
    assert c["ok"] and (c["foreign"], c["owner_changes"]) == (0, 0)


def test_commands_a_lost_command_fails_lockstep(tmp_path):
    c = truth.commands(_commanded_trace(tmp_path, [0, 101, 0, 103]), lockstep=True)
    assert not c["ok"] and c["entities"]["walker"]["lost_frames"] == 1


def test_commands_is_none_without_a_commanded_entity(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), frame(1, {"ego": (0, 0, 0)}), END])
    assert truth.commands(truth.load(tmp_path)) is None


def test_commands_lag_counts_truth_frames_through_sim_frame(tmp_path):
    # cmd_frame is the world's frame (sim_frame = 100 + frame here): 3 world ticks a step would
    # not change the lag, which is counted in truth frames; a world frame no truth frame names
    # is unmatched, and fails lockstep
    c = truth.commands(_commanded_trace(tmp_path, [0, 101, 102, 57]), lockstep=True)
    assert c["entities"]["walker"]["unmatched_frames"] == 1 and not c["ok"]


def test_command_check_names_the_lag_and_stays_silent_when_nothing_ran(tmp_path):
    # 092 K12: a run whose scenario SSv2 refused has a truth file with no frame; its error is
    # SSv2's, not command_lag (the first exit runs reported command_lag for it)
    from scensim import run
    lock = [{"name": "walker", "commands": ["walker"], "lockstep": True}]
    write(tmp_path, [EP | {"schema": 3}, entity("ego", "ego", 0),
                     END | {"frame": 0, "frames": 0}])
    assert run.command_check(truth.load(tmp_path), lock) == (None, None)
    ok = _commanded_trace(tmp_path / "ok", [0, 101, 102])
    block, why = run.command_check(ok, lock)
    assert block["ok"] and why is None
    bad = _commanded_trace(tmp_path / "bad", [0, 101, 57],
                           {"unknown_entity": 1, "gate_misses": 1, "malformed": 0})
    block, why = run.command_check(bad, lock)
    assert not block["ok"]
    assert "1 unmatched" in why and "gate misses 1" in why and "unknown entities 1" in why
    assert why.kind == "command_lag"
    # scensim #178: foreign commands are their own kind, named with the counts
    foreign = _commanded_trace(tmp_path / "foreign", [0, 101, 102],
                               {"unknown_entity": 0, "gate_misses": 0, "malformed": 0,
                                "foreign": 4, "owner_changes": 1})
    block, why = run.command_check(foreign, lock)
    assert not block["ok"] and why.kind == "command_foreign"
    assert "4 foreign" in why and "1 owner change" in why
    # frames ran but no commanded entity was moved: the lag is unknown
    write(tmp_path / "none", [EP | {"schema": 3}, entity("ego", "ego", 0),
                              frame(1, {"ego": (0, 0, 0)}), END | {"frame": 1, "frames": 1}])
    block, why = run.command_check(truth.load(tmp_path / "none"), lock)
    assert block is None and "lag is unknown" in why
