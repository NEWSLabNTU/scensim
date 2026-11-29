"""Issue 216 step 2: the autoware pilots that share a data_path start one at a time when their
engines would be built at the start, each after the one before has loaded (issue 065's
timeline.composables_state), failed, or waited SERIAL_TIMEOUT. GPU-free: fake pilots that only
sleep, fake engine files (32-byte plan headers), and the console state and the clock injected."""
import json
import os
import sys
import time
from pathlib import Path

import pytest

from scensim import stack, tools

SLEEP = [sys.executable, "-c", "import time; time.sleep(60)"]


def _plan(path, version):
    path.parent.mkdir(parents=True, exist_ok=True)
    head = bytearray(32)
    head[0:4] = b"ftrt"
    head[24:28] = bytes(version)
    path.write_bytes(bytes(head))
    path.with_suffix(".onnx").write_text("")
    return path


def _lib(tmp_path, version="10.8.0"):
    lib = tmp_path / "trt"
    lib.mkdir(exist_ok=True)
    (lib / "libnvinfer.so.10").write_text("")
    (lib / f"libnvinfer_builder_resource.so.{version}").write_text("")
    return str(lib)


def _rec(tmp_path, pilots, data_paths=None, lib=None):
    """A stack record with these pilots ({entity: kind}), each autoware one on its data_path."""
    data_paths = data_paths or {}
    entries = []
    for e, kind in pilots.items():
        entry = {"entity": e, "kind": kind, "domain": 1}
        if e in data_paths:
            entry["args"] = {"data_path": str(data_paths[e])}
        entries.append(entry)
    return {"proc": str(tmp_path / "proc"), "project": str(tmp_path), "map": "Town01",
            "autoware_env": {"tensorrt_lib": lib or ""},
            "pilots": [{"entity": e, "kind": k, "lifetime": "stack", "domain": 1}
                       for e, k in pilots.items()],
            "pilot_entries": entries}


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class State:
    """composables_state as 139's 065 gives it, per entity, with the offset it was read from."""

    def __init__(self):
        self.by = {}
        self.reads = []

    def __call__(self, path, offset=0):
        entity = Path(path).parent.name.removeprefix("pilot-")
        self.reads.append((entity, offset))
        return self.by.get(entity)


PL_LOADING = {"launcher": "play_launch", "complete": False, "loaded": 140, "declared": 146,
              "pending": ["traffic_light_fine_detector"]}
PL_DONE = {"launcher": "play_launch", "complete": True, "loaded": 146, "declared": 146,
           "pending": []}
PL_NO_REPORT = {"launcher": "play_launch", "complete": False, "loaded": None, "declared": None,
                "pending": []}
ROS_COMPLETE = {"launcher": "ros2 launch", "complete": True, "taken": 107, "answered": 127}


def _pilots(tmp_path, state, clock, ready=lambda rec, p: False):
    sd = tmp_path / "stack"
    sd.mkdir(exist_ok=True)
    return stack.Pilots(sd, command=lambda rec, p, e, log_dir: SLEEP, respawn_delay=0.0,
                        state=state, ready=ready, clock=clock)


def _events(tmp_path):
    f = tmp_path / "stack" / "events.jsonl"
    return [json.loads(x) for x in f.read_text().splitlines()] if f.exists() else []


@pytest.fixture
def stale(tmp_path):
    """One data_path whose classifier engine TensorRT 10.9 built; the runtime is 10.8."""
    d = tmp_path / "autoware_data"
    _plan(d / "lidar_centerpoint" / "pts_voxel_encoder_centerpoint.engine", (10, 8, 0, 43))
    e = _plan(d / "traffic_light_classifier" / "tlc_batch_6.engine", (10, 9, 0, 34))
    old = time.time() - 3600
    for f in d.glob("*/*.engine"):
        os.utime(f, (old, old))
    return d, e


def test_engine_groups_decide_serial_per_data_path(tmp_path, stale):
    d, e = stale
    lib = _lib(tmp_path)
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware", "lead": "carla_basic"},
               {"ego": d, "bg_av_1": d}, lib)
    [(path, g)] = tools.engine_groups(rec["pilot_entries"], lib).items()
    assert path == d and g["pilots"] == ["ego", "bg_av_1"] and g["serial"]
    assert "tlc_batch_6.engine (TensorRT 10.9.0)" in g["why"]
    _plan(e, (10, 8, 0, 43))   # rebuilt by 10.8: current
    assert not tools.engine_groups(rec["pilot_entries"], lib)[d]["serial"]
    # a first start (no engine) and an unknown runtime are serial too
    empty = tmp_path / "empty"
    (empty / "m").mkdir(parents=True)
    rec2 = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
                {"ego": empty, "bg_av_1": empty}, lib)
    assert tools.engine_groups(rec2["pilot_entries"], lib)[empty]["serial"]
    assert tools.engine_groups(rec["pilot_entries"], "")[d]["serial"]
    # one pilot alone is never serial
    rec3 = _rec(tmp_path, {"ego": "autoware"}, {"ego": empty}, lib)
    assert not tools.engine_groups(rec3["pilot_entries"], lib)[empty]["serial"]


def test_stale_engines_start_the_second_pilot_after_the_first_has_loaded(tmp_path, stale):
    d, _ = stale
    state, clock = State(), Clock()
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, state, clock)
    try:
        pilots.start_all(rec)
        assert set(pilots.procs) == {"ego"}
        held = next(p for p in rec["pilots"] if p["entity"] == "bg_av_1")
        assert held["held_behind"] == "ego" and held["held_since"]
        state.by["ego"] = PL_NO_REPORT   # no progress line yet: holds
        pilots.supervise(rec)
        state.by["ego"] = PL_LOADING
        clock.t += 30
        pilots.supervise(rec)
        assert set(pilots.procs) == {"ego"}
        state.by["ego"] = PL_DONE
        pilots.supervise(rec)
        assert set(pilots.procs) == {"ego", "bg_av_1"}
        assert held.get("held_behind") is None
        ev = _events(tmp_path)
        [h] = [x for x in ev if x["event"] == "pilot.held"]
        assert h["entity"] == "bg_av_1" and h["behind"] == "ego" and "10.9.0" in h["why"]
        [r] = [x for x in ev if x["event"] == "pilot.released"]
        assert r["entity"] == "bg_av_1" and r["after"] == "ego" and r["how"] == "loaded"
    finally:
        pilots.stop_all(rec)


def test_current_engines_start_both_at_once(tmp_path, stale):
    d, e = stale
    _plan(e, (10, 8, 0, 43))
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, State(), Clock())
    try:
        pilots.start_all(rec)
        assert set(pilots.procs) == {"ego", "bg_av_1"}
        assert not [x for x in _events(tmp_path) if x["event"] == "pilot.held"]
    finally:
        pilots.stop_all(rec)


def test_two_data_paths_start_at_once_and_other_kinds_never_wait(tmp_path, stale):
    d, _ = stale
    other = tmp_path / "other"
    _plan(other / "m" / "a.engine", (10, 9, 0, 34))   # stale too, but its own directory
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware", "lead": "carla_basic",
                          "cut_in": "command"},
               {"ego": d, "bg_av_1": other}, _lib(tmp_path))
    pilots = _pilots(tmp_path, State(), Clock())
    try:
        pilots.start_all(rec)
        assert set(pilots.procs) == {"ego", "bg_av_1", "lead", "cut_in"}
    finally:
        pilots.stop_all(rec)


def test_a_carla_basic_pilot_starts_while_the_second_autoware_is_held(tmp_path, stale):
    d, _ = stale
    rec = _rec(tmp_path, {"ego": "autoware", "lead": "carla_basic", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, State(), Clock())
    try:
        pilots.start_all(rec)
        assert set(pilots.procs) == {"ego", "lead"}
    finally:
        pilots.stop_all(rec)


@pytest.mark.parametrize("failure", ["load_restarts", "exits_unready"])
def test_a_failed_first_pilot_releases_the_next_and_its_error_stands(tmp_path, stale, failure):
    d, _ = stale
    state, clock = State(), Clock()
    state.by["ego"] = PL_LOADING
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, state, clock)
    try:
        pilots.start_all(rec)
        ego = rec["pilots"][0]
        if failure == "load_restarts":
            ego["load_restarts"] = stack.LOAD_RESTARTS
        else:
            ego["exits_unready"] = stack.EXITS_UNREADY
        pilots.supervise(rec)
        assert "bg_av_1" in pilots.procs
        [r] = [x for x in _events(tmp_path) if x["event"] == "pilot.released"]
        assert r["how"] == "failed"
    finally:
        pilots.stop_all(rec)


def test_the_wait_is_never_silent_and_ends_at_the_timeout(tmp_path, stale, capsys):
    d, _ = stale
    state, clock = State(), Clock()
    state.by["ego"] = PL_LOADING
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, state, clock)
    try:
        pilots.start_all(rec)
        clock.t += stack.SERIAL_NOTE_EVERY + 1
        pilots.supervise(rec)
        [s] = [x for x in _events(tmp_path) if x["event"] == "pilot.held.still"]
        assert s["entity"] == "bg_av_1" and "140 of 146" in s["why"]
        assert "pilot bg_av_1 still waits for ego" in capsys.readouterr().out
        assert "bg_av_1" not in pilots.procs
        clock.t += stack.SERIAL_TIMEOUT
        pilots.supervise(rec)
        assert "bg_av_1" in pilots.procs
        [r] = [x for x in _events(tmp_path) if x["event"] == "pilot.released"]
        assert r["how"] == "timeout" and "140 of 146" in r["reason"]
        assert "gave up waiting for ego" in capsys.readouterr().err
    finally:
        pilots.stop_all(rec)


def test_a_respawn_of_the_first_keeps_the_next_held_and_follows_the_new_start(tmp_path, stale):
    d, _ = stale
    state, clock = State(), Clock()
    state.by["ego"] = PL_DONE   # the old start's console said done; the new one has not
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, state, clock)
    try:
        pilots.start_all(rec)
        console = Path(rec["proc"]) / "pilot-ego" / "console.log"
        pilots.procs["ego"].kill()
        pilots.procs["ego"].wait()
        console.write_text("x" * 500)   # the first start's lines
        state.by["ego"] = PL_LOADING
        pilots.supervise(rec)   # the exit: due again
        pilots.supervise(rec)   # the respawn, offset 500
        assert "bg_av_1" not in pilots.procs
        assert pilots.offset["ego"] >= 500
        assert state.reads[-1] == ("ego", pilots.offset["ego"])
        state.by["ego"] = PL_DONE
        pilots.supervise(rec)
        assert "bg_av_1" in pilots.procs
    finally:
        pilots.stop_all(rec)


def test_ros2_launch_counts_alone_never_release(tmp_path, stale):
    """139's note: under ros2 launch some containers' Instantiate lines never reach the console
    (107 taken, 127 answered), so "complete" is not proof. The release needs the first pilot
    ready, the shared engines current, and no engine written for ENGINE_QUIET s."""
    d, e = stale
    state, clock = State(), Clock()
    clock.t = time.time()   # the engines' mtimes are wall times: one clock from the start
    state.by["ego"] = ROS_COMPLETE
    ready = {"ego": False}
    rec = _rec(tmp_path, {"ego": "autoware", "bg_av_1": "autoware"},
               {"ego": d, "bg_av_1": d}, _lib(tmp_path))
    pilots = _pilots(tmp_path, state, clock, ready=lambda r, p: ready[p["entity"]])
    try:
        pilots.start_all(rec)
        pilots.supervise(rec)
        assert "bg_av_1" not in pilots.procs   # complete, not ready, engines stale
        ready["ego"] = True
        pilots.supervise(rec)
        assert "bg_av_1" not in pilots.procs   # ready, but the 10.9 engine is still there
        _plan(e, (10, 8, 0, 43))   # the ego rebuilt it just now
        clock.t = time.time()
        pilots.supervise(rec)
        assert "bg_av_1" not in pilots.procs   # current, but written less than ENGINE_QUIET ago
        clock.t = time.time() + stack.ENGINE_QUIET + 1
        pilots.supervise(rec)
        assert "bg_av_1" in pilots.procs
        [r] = [x for x in _events(tmp_path) if x["event"] == "pilot.released"]
        assert r["how"] == "loaded"
    finally:
        pilots.stop_all(rec)


def test_ros2_launch_gap_a_build_not_yet_started_can_release_early(tmp_path, stale):
    """The stated gap (the 216 doc): under ros2 launch, a model whose engine the first pilot has
    not begun to build is invisible. The start was serial (a stale engine); the ego has rebuilt
    that one and gone quiet, but the fine detector's engine, never built here, is still to come.
    With the ego ready and the engines on disk current and quiet, the next pilot is released
    early. play_launch is not exposed: its own count holds until every composable has loaded."""
    d, e = stale
    (d / "traffic_light_fine_detector").mkdir()
    (d / "traffic_light_fine_detector" / "tlr_batch_6.onnx").write_text("")   # no engine yet
    lib = _lib(tmp_path)
    for launcher, st, released in (("ros2 launch", ROS_COMPLETE, True),
                                   ("play_launch", PL_LOADING, False)):
        _plan(e, (10, 9, 0, 34))   # stale again: the start is serial
        root = tmp_path / launcher.replace(" ", "_")
        root.mkdir()
        state, clock = State(), Clock()
        clock.t = time.time()   # as the engines' mtimes, so no wait reaches SERIAL_TIMEOUT
        rec = _rec(root, {"ego": "autoware", "bg_av_1": "autoware"},
                   {"ego": d, "bg_av_1": d}, lib)
        pilots = _pilots(root, state, clock, ready=lambda r, p: True)
        try:
            pilots.start_all(rec)
            assert set(pilots.procs) == {"ego"}
            _plan(e, (10, 8, 0, 43))   # rebuilt by the ego, and quiet since
            old = time.time() - 3600
            os.utime(e, (old, old))
            clock.t = time.time()
            state.by["ego"] = st
            pilots.supervise(rec)
            assert ("bg_av_1" in pilots.procs) is released, launcher
        finally:
            pilots.stop_all(rec)
