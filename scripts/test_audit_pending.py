"""scripts/audit_pending.py (issue 065): which past runs were judged while a pilot's launch still
had composables loading. Fixtures only: run directories and pilot consoles written here."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import audit_pending as ap  # noqa: E402

T0 = 1795948168.0   # 2026-11-29T10:29:28Z


def iso(t):
    from datetime import datetime, timezone
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def pl_progress(t, loaded, declared):
    return (f"{iso(t)}  INFO Startup: nodes 68/68 running, containers 21/21 running, "
            f"composable {loaded}/{declared} loaded ({declared - loaded} pending)")


def pl_constructing(t, name):
    return (f"{iso(t)}  INFO container:/pointcloud_container: 'composable:{name}' still "
            f"constructing after 15s (pid 1, alive)")


def make_run(root, project="p", run_id="r0", stack_id="s0", verdict="passed",
             pilots=None, ready=None, start=T0, end=T0 + 73):
    rd = root / project / "runs" / run_id
    rd.mkdir(parents=True)
    pilots = pilots or {"ego": {"kind": "autoware", "lifetime": "stack"}}
    (rd / "result.json").write_text(json.dumps(
        {"run_id": run_id, "verdict": verdict, "pilots": pilots,
         "provenance": {"stack_id": stack_id}}))
    ev = [{"t_wall": start, "event": "run.start"}]
    for ent, t in (ready or {}).items():
        ev.append({"t_wall": t, "event": "pilot.ready", "entity": ent})
    ev.append({"t_wall": end, "event": "run.end", "verdict": verdict})
    (rd / "timeline.jsonl").write_text("\n".join(json.dumps(e) for e in ev) + "\n")
    return rd


def stack_console(root, lines, project="p", stack_id="s0", entity="ego"):
    c = root / project / "stacks" / stack_id / "proc" / f"pilot-{entity}" / "console.log"
    c.parent.mkdir(parents=True)
    c.write_text("\n".join(lines) + "\n")
    return c


def test_a_run_judged_while_composables_were_pending_is_flagged_with_names_and_duration(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 28})
    stack_console(tmp_path, [
        f"{iso(T0 - 1)}  INFO Step 1/3: Parsing launch file...",
        pl_progress(T0 + 10, 139, 146),
        pl_constructing(T0 + 17, "/perception/object_recognition/detection/centerpoint/lidar_centerpoint"),
        pl_progress(T0 + 20, 139, 146),
        pl_progress(T0 + 30, 140, 146),
        pl_progress(T0 + 71, 140, 146),
    ])
    rows, missing = ap.audit(tmp_path)
    assert missing == []
    (r,) = rows
    assert r["flagged"] and r["verdict"] == "passed" and r["pilot"] == "ego"
    assert r["at_ready"] == (139, 146) and r["max_during"] == 6
    assert r["pending_until"] is None           # never reached 0 before the run's end
    assert any(n.endswith("/lidar_centerpoint") for n in r["names"])


def test_a_load_complete_before_ready_is_not_flagged(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 40})
    stack_console(tmp_path, [pl_progress(T0 + 10, 139, 146), pl_progress(T0 + 30, 146, 146)])
    rows, _ = ap.audit(tmp_path)
    assert not rows[0]["flagged"] and rows[0]["at_ready"] == (146, 146)


def test_the_pending_lasts_until_startup_complete_or_the_summary(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 5})
    stack_console(tmp_path, [pl_progress(T0 + 2, 126, 127),
                             f"{iso(T0 + 9)}  INFO Startup complete: 127/127 composables loaded"])
    (r,) = ap.audit(tmp_path)[0]
    assert r["flagged"] and r["at_ready"] == (126, 127)
    assert r["pending_until"] == pytest.approx(4.0, abs=0.01)   # 4 s after ready
    make_run(tmp_path, run_id="r1", stack_id="s1", ready={"ego": T0 + 5})
    stack_console(tmp_path, [pl_progress(T0 + 2, 126, 127),
                             f"{iso(T0 + 12)}  INFO STARTUP_SUMMARY {{\"composable_shortfall\": []}}"],
                  stack_id="s1")
    r1 = [r for r in ap.audit(tmp_path)[0] if r["run"] == "r1"][0]
    assert r1["pending_until"] == pytest.approx(7.0, abs=0.01)


def test_a_run_lifetime_pilots_console_is_read_from_the_run(tmp_path):
    rd = make_run(tmp_path, pilots={"ego": {"kind": "autoware", "lifetime": "run"}},
                  ready={"ego": T0 + 28})
    c = rd / "logs" / "pilot-ego" / "console.log"
    c.parent.mkdir(parents=True)
    c.write_text(pl_progress(T0 + 20, 140, 146) + "\n")
    (r,) = ap.audit(tmp_path)[0]
    assert r["flagged"] and r["lifetime"] == "run" and r["console"] == str(c)


def test_ros2_launch_counts_instantiations_against_replies_before_ready(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 20})
    inst = "[component_container_mt-1] [INFO] [{t:.3f}] [pointcloud_container]: Instantiate class: {c}"
    loaded = "[INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/{n}' in container '/pointcloud_container'"
    stack_console(tmp_path, [
        "[INFO] [launch]: All log files can be found below /x",
        inst.format(t=T0 + 1, c="a::A"), loaded.format(n="a"),
        inst.format(t=T0 + 2, c="b::B"),
        "[rviz2-2] [INFO] [{:.3f}] [rviz]: tick".format(T0 + 25),
        loaded.format(n="b"),
    ])
    (r,) = ap.audit(tmp_path)[0]
    assert r["launcher"] == "ros2 launch" and r["flagged"]
    assert r["at_ready"] == (1, 2)
    assert r["pending_until"] == "unknown"     # ros2 launch stamps no reply


def test_ros2_launch_with_every_load_answered_is_not_flagged(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 20})
    stack_console(tmp_path, [
        "[INFO] [launch]: All log files can be found below /x",
        f"[c-1] [INFO] [{T0 + 1:.3f}] [pointcloud_container]: Instantiate class: a::A",
        "[INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/a' in container '/pointcloud_container'",
        f"[r-2] [INFO] [{T0 + 25:.3f}] [rviz]: tick",
    ])
    assert not ap.audit(tmp_path)[0][0]["flagged"]


def test_a_console_that_cannot_be_found_is_listed_not_skipped(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 20})
    rows, missing = ap.audit(tmp_path)
    assert rows == []
    assert len(missing) == 1 and missing[0]["pilot"] == "ego" and "console" in missing[0]["why"]


def test_a_run_without_start_or_end_times_is_listed(tmp_path):
    rd = make_run(tmp_path)
    (rd / "timeline.jsonl").write_text("")
    rows, missing = ap.audit(tmp_path)
    assert rows == [] and "run.start" in missing[0]["why"]


def test_pilots_with_no_launch_are_ignored(tmp_path):
    make_run(tmp_path, pilots={"lead": {"kind": "carla_basic", "lifetime": "stack"}})
    assert ap.audit(tmp_path) == ([], [])


def test_the_tool_writes_nothing(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 28})
    stack_console(tmp_path, [pl_progress(T0 + 20, 140, 146)])
    before = {p: p.stat().st_mtime_ns for p in tmp_path.rglob("*")}
    out = ap.main([str(tmp_path)])
    assert out == 1                              # 1: something flagged
    assert {p: p.stat().st_mtime_ns for p in tmp_path.rglob("*")} == before


def test_the_launch_running_at_the_run_is_read_not_a_later_respawn(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 28})
    stack_console(tmp_path, [
        f"{iso(T0 - 100)}  INFO Step 1/3: Parsing launch file...",
        pl_progress(T0 + 20, 139, 146),          # the run's launch: 7 pending at ready
        f"{iso(T0 + 300)}  INFO Step 1/3: Parsing launch file...",
        pl_progress(T0 + 310, 146, 146),         # a later launch of the same pilot
    ])
    (r,) = ap.audit(tmp_path)[0]
    assert r["flagged"] and r["at_ready"] == (139, 146)


def test_a_composable_still_constructing_after_the_run_is_named(tmp_path):
    make_run(tmp_path, ready={"ego": T0 + 28}, end=T0 + 73)
    name = "/perception/traffic_light_recognition/camera6/classification/pedestrian_traffic_light_classifier"
    stack_console(tmp_path, [pl_progress(T0 + 20, 145, 146), pl_constructing(T0 + 17, name),
                             pl_constructing(T0 + 77, name)])   # said again after the end
    (r,) = ap.audit(tmp_path)[0]
    assert r["names"] == [name]


def test_ros2_launch_with_more_replies_than_instantiations_is_not_flagged(tmp_path):
    """118 (2026-11-29): a ros2 launch console with 127 'Loaded node' replies and 107
    'Instantiate class' lines (some containers' own output never reaches it). That is no
    pending load: not flagged, with a note that the counts are incomplete."""
    make_run(tmp_path, ready={"ego": T0 + 20})
    loaded = "[INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/{}' in container '/c'"
    stack_console(tmp_path, [
        "[INFO] [launch]: All log files can be found below /x",
        f"[c-1] [INFO] [{T0 + 1:.3f}] [c]: Instantiate class: a::A",
        loaded.format("a"), loaded.format("b"), loaded.format("c"),
        f"[r-2] [INFO] [{T0 + 25:.3f}] [rviz]: tick",
    ])
    (r,) = ap.audit(tmp_path)[0]
    assert not r["flagged"]
    assert r["at_ready"] == (3, 1) and "more replies than instantiations" in r["note"]
