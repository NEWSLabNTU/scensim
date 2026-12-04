"""scensim #30: a knob's surface map judged from the world's read-back. The run sends the map
before frame 0 and has no read of it then; a world with SURFACE_MAP_APPLIED names the map in use
in the gap trace's road_condition records, so the run judges the knob from the first one read
back after a step, as it judges zones (092 K9f-a). A trace whose records name no map (CARLA, or
a world from before) leaves the knob `unverified`, as before."""
import json

from scensim import run

EPISODE = {"type": "episode", "schema": 4, "episode": 1, "start_unix": 0.0,
           "npc_motion": "tracked", "map": "Town01", "step_time": 0.05}


def _rc(frame, after_step, surface_map=None):
    applied = {"friction_scale_factor": 1.0, "wetness": "dry", "zones": {}}
    if surface_map is not None:
        applied["surface_map"] = surface_map
    rec = {"type": "road_condition", "frame": frame, "sim_time_ns": 10**12 + frame,
           "sent": {"friction_scale_factor": 1.0, "wetness": "dry",
                    "properties": {"scensim.surface_map": "wet"}},
           "applied": applied}
    if after_step:
        rec["after_step"] = True
    return rec


def _run_dir(tmp_path, records):
    rd = tmp_path / "run"
    (rd / "gap_trace").mkdir(parents=True, exist_ok=True)
    (rd / "gap_trace" / "episode_1.jsonl").write_text(
        "".join(json.dumps(x) + "\n" for x in [EPISODE, *records]))
    return rd


def _block():
    return {"ok": True, "knobs": {
        "surface": {"value": "wet", "ok": True,
                    "surface_map": {"sent": "wet", "read": "unverified"}},
        "illumination": {"value": "day", "ok": True, "applied": {}}}}


def test_the_map_read_back_after_a_step_verifies_the_knob(tmp_path):
    # the send's own reply may predate the swap: the record after the step decides
    rd = _run_dir(tmp_path, [_rc(1, False, ""), _rc(2, True, "wet"), _rc(3, True, "dry")])
    block, events = _block(), []
    assert run.judge_surface_maps(rd, block, events) == ""
    entry = block["knobs"]["surface"]
    assert entry["surface_map"] == {"sent": "wet", "read": "wet", "frame": 2}
    assert entry["ok"] and block["ok"]
    assert events[-1]["event"] == "knobs.surface_map" and events[-1]["ok"]
    assert "surface_map" not in block["knobs"]["illumination"]


def test_another_map_read_back_is_a_mismatch(tmp_path):
    rd = _run_dir(tmp_path, [_rc(1, True, "dry")])
    block = _block()
    why = run.judge_surface_maps(rd, block, [])
    assert why == "knobs: knob surface sent surface map 'wet', the world read back 'dry'"
    assert block["knobs"]["surface"]["surface_map"] == {"sent": "wet", "read": "dry",
                                                        "frame": 1}
    assert not block["knobs"]["surface"]["ok"] and not block["ok"]


def test_a_trace_that_names_no_map_leaves_the_knob_unverified(tmp_path):
    for records in ([_rc(1, True)], [_rc(1, False, "wet")], []):
        rd = _run_dir(tmp_path, records)
        block, events = _block(), []
        assert run.judge_surface_maps(rd, block, events) == ""
        assert block["knobs"]["surface"]["surface_map"] == {"sent": "wet", "read": "unverified"}
        assert block["ok"] and events == []


def test_an_unreadable_trace_leaves_the_knob_unverified_and_says_so(tmp_path):
    rd = tmp_path / "run"
    (rd / "gap_trace").mkdir(parents=True)
    (rd / "gap_trace" / "episode_1.jsonl").write_text("not json\n")
    block, events = _block(), []
    assert run.judge_surface_maps(rd, block, events) == ""
    assert block["knobs"]["surface"]["surface_map"]["read"] == "unverified"
    assert events[-1]["event"] == "knobs.surface_map_unread"


def test_a_block_with_no_surface_map_knob_reads_nothing(tmp_path, monkeypatch):
    def boom(*_):
        raise AssertionError("read the trace for nothing")
    monkeypatch.setattr(run.truthmod, "load", boom)
    block = {"ok": True, "knobs": {"illumination": {"value": "day", "ok": True}}}
    assert run.judge_surface_maps(tmp_path, block, []) == ""
