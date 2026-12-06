"""scensim.lockstep (scensim #201): the world settings it checks, and the per-frame logs read
into the result."""
import json

from scensim import lockstep


def test_ticks_per_step_is_the_world_servers():
    assert lockstep.ticks_per_step(20, {"carla_tick_seconds": 0.05, "substeps": 2}) == 1
    assert lockstep.ticks_per_step(10, {"carla_tick_seconds": 0.05, "substeps": 2}) == 2
    assert lockstep.ticks_per_step(20, {"carla_tick_seconds": 0.0, "substeps": 2}) == 2


def test_the_waits_must_nest():
    assert lockstep.order_problem({"tick_gate_timeout_ms": 1000}) is None
    assert "does not hold" in lockstep.order_problem({"tick_gate_timeout_ms": 600})


def test_the_world_settings_come_from_the_testbenchs_file(tmp_path):
    (tmp_path / "w.yaml").write_text("carla_tick_seconds: 0.01\ntick_gate_timeout_ms: 2000\n")
    s = lockstep.world_settings(tmp_path, {"world_config_file": "w.yaml"})
    assert s == {"substeps": 2, "carla_tick_seconds": 0.01, "tick_gate_timeout_ms": 2000.0}


def write(path, rows):
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def test_the_summary_counts_misses_and_late_inputs(tmp_path):
    write(tmp_path / "lockstep-acb-ego.jsonl",
          [{"frame": f, "wait_ms": w, "miss": f == 3} for f, w in ((1, 2.0), (2, 4.0), (3, 600.0))])
    write(tmp_path / "lockstep-pilot-ego.jsonl",
          [{"frame_ns": 1, "late": []}, {"frame_ns": 2, "late": ["lidar"]}])
    assert lockstep.summary(tmp_path, "ego") == {
        "frames": 3, "misses": 1, "input_misses": 1,
        "wait_ms": {"p50": 4.0, "p95": 600.0, "max": 600.0}}


def test_no_acb_log_is_no_summary(tmp_path):
    assert lockstep.summary(tmp_path, "ego") is None


def test_the_lag_of_a_run(tmp_path):
    ok = {"frames": 3, "misses": 0, "input_misses": 0, "wait_ms": {}}
    assert lockstep.lag_message("ego", ok) is None
    assert lockstep.lag_message("ego", {**ok, "misses": 1}).startswith("lockstep: ego: 1 of 3")
    assert "never joined" in lockstep.lag_message("ego", None)
