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
        "frames": 3, "misses": 1, "not_started": 0, "input_misses": 1, "command_late": 0,
        "wait_ms": {"p50": 4.0, "p95": 600.0, "max": 600.0}}


def test_the_summary_counts_late_held_goals(tmp_path):
    # scensim #201 item 3: a goal held for the storyboard's start that took effect after its
    # frame; counted, so the run is not taken for a repeatability run
    write(tmp_path / "lockstep-acb-ego.jsonl", [{"frame": 1, "wait_ms": 2.0, "miss": False}])
    write(tmp_path / "lockstep-pilot-ego.jsonl",
          [{"frame_ns": 1, "late": []}, {"frame_ns": 2, "late": [], "command_late": True}])
    assert lockstep.summary(tmp_path, "ego")["command_late"] == 1


def test_no_acb_log_is_no_summary(tmp_path):
    assert lockstep.summary(tmp_path, "ego") is None


def test_the_lag_of_a_run(tmp_path):
    ok = {"frames": 3, "misses": 0, "input_misses": 0, "wait_ms": {}}
    assert lockstep.lag_message("ego", ok) is None
    assert lockstep.lag_message("ego", {**ok, "misses": 1}).startswith("lockstep: ego: 1 of 3")
    assert "no frame log" in lockstep.lag_message("ego", None)


def test_no_tick_in_the_world_file_is_the_servers_substeps(tmp_path):
    # 118's 7: the server falls back to substeps when carla_tick_seconds is absent or null
    (tmp_path / "w.yaml").write_text("substeps: 2\n")
    s = lockstep.world_settings(tmp_path, {"world_config_file": "w.yaml"})
    assert s["carla_tick_seconds"] is None
    assert lockstep.ticks_per_step(20, s) == 2
    (tmp_path / "w.yaml").write_text("substeps: 2\ncarla_tick_seconds: null\n")
    s = lockstep.world_settings(tmp_path, {"world_config_file": "w.yaml"})
    assert lockstep.ticks_per_step(20, s) == 2


def test_frames_before_the_pilots_first_control_are_counted_apart(tmp_path):
    write(tmp_path / "lockstep-acb-ego.jsonl",
          [{"frame": 1, "wait_ms": 600.0, "miss": False, "not_started": True},
           {"frame": 2, "wait_ms": 2.0, "miss": False, "not_started": False}])
    s = lockstep.summary(tmp_path, "ego")
    assert s["not_started"] == 1 and s["misses"] == 0
    assert lockstep.lag_message("ego", s) is None


def test_no_acb_log_is_lag_only_once_ssv2_initialized():
    # 118's 8: a run that died before SSv2 initialized keeps its own error kind
    assert lockstep.lag_message("ego", None, initialized=False) is None
    assert "no frame log" in lockstep.lag_message("ego", None, initialized=True)


def test_with_no_world_file_found_the_shipped_files_values(tmp_path):
    from pathlib import Path
    import yaml
    shipped = yaml.safe_load((Path(__file__).resolve().parents[2] / "scensim_carla_world"
                              / "scensim_carla_world" / "config"
                              / "scensim_carla_world.yaml").read_text())
    assert lockstep.SHIPPED["substeps"] == shipped["substeps"]
    assert lockstep.SHIPPED["carla_tick_seconds"] == shipped["carla_tick_seconds"]
    assert lockstep.SHIPPED["tick_gate_timeout_ms"] == shipped.get(
        "tick_gate_timeout_ms", lockstep.GATE_TIMEOUT_MS_DEFAULT)
    assert lockstep.world_settings(tmp_path, {}, share=tmp_path / "none") == lockstep.SHIPPED
