"""Testing framework step 8, task 4 (plan 2026-12-02-testing-framework-step8.md): a search's
stage run on seats (`scensim search run`), its outcomes written in `explore next`'s format.

A fake runner stands in for scensim.run.run_suite: it writes each run's result.json,
sample.json and, where a test gives one, its truth trace, and links the run under the suite
directory by the spec's key, as run_suite does. Traces are hand-made with test_truth's helpers:
boxes 4 m x 2 m centred on the pose, frames 0.05 s apart."""
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from scensim import search_seats as S
from test_truth import END, EP, entity, frame, write

SCALES = {"no_contact": 1.0, "ttc_min": 1.0}


def block(**rho):
    return {"sha256": "0" * 64, "overrides": [],
            "items": {n: {"kind": "safety", "robustness": r, "passed": r > 0}
                      for n, r in rho.items()}}


def passed(**rho):
    return {"verdict": "passed", "requirements": block(**rho)}


def errored(reason, message=""):
    return {"verdict": "error", "reason": reason, "error": {"message": message}}


def record(i, **values):
    return {"id": f"rec{i:02d}", "sampler": {"index": i, "run_seed": 100 + i},
            "values": dict(values), "cell": {}, "scenario": {"path": "s.xosc", "sha256": "0"}}


def provenance(swb="abcd1234"):
    return {"provenance": {"simulator": "carla", "carla": {"version": "0.9.16"}, "swb": swb},
            "pilots": {"ego": {"kind": "simple"}}}


def run_dir(root, name, result, rec, trace=None):
    d = root / name
    d.mkdir(parents=True)
    (d / "result.json").write_text(json.dumps({**provenance(), **result}))
    (d / "sample.json").write_text(json.dumps(
        {**rec, "car": {"spec_hash": "c" * 64}, "world": {"hash": "w" * 64}}))
    if trace is not None:
        write(d, trace)
    return d


class FakeRunner:
    """run_suite's signature; each spec gets the canned result its record's id names."""

    def __init__(self, root, results, traces=None):
        self.root, self.results, self.traces = root, results, traces or {}
        self.calls = []

    def __call__(self, ctx, specs, suite_dir=None, resume=False, retry=None):
        self.calls.append({"keys": [s.key for s in specs], "suite_dir": suite_dir,
                           "resume": resume, "retry": retry})
        suite_dir.mkdir(parents=True, exist_ok=True)
        for s in specs:
            rid = s.sample["id"]
            d = run_dir(self.root, f"run_{rid}", self.results[rid], s.sample,
                        self.traces.get(rid))
            os.symlink(d, suite_dir / s.key)
        return 0


def specs_of(records, project=None):
    return [SimpleNamespace(key=f"s_s{r['sampler']['index']}_r0", sample=r) for r in records]


def k11_dir(tmp_path, records):
    """A K11 search directory at generation 0: state.json naming g0.jsonl."""
    d = tmp_path / "search"
    d.mkdir()
    (d / "g0.jsonl").write_text("".join(json.dumps(r) + "\n" for r in records))
    (d / "state.json").write_text(json.dumps(
        {"state": 1, "id": "srch", "phase": "cross_entropy",
         "generations": [{"generation": 0, "stage": "cross_entropy", "records": "g0.jsonl"}]}))
    return d


def ctx(seat=2):
    return SimpleNamespace(stack={"seat": {"seat": seat}}, project=Path("."))


def run_stage(tmp_path, records, results, traces=None, descriptors=(), **kw):
    d = k11_dir(tmp_path, records)
    runner = FakeRunner(tmp_path / "runs", results, traces)
    out = S.run_stage(d, ctx(), SCALES, list(descriptors), runner=runner, specs_for=specs_of,
                      host="hostA", **kw)
    lines = [json.loads(x) for x in Path(out).read_text().splitlines()]
    return d, out, lines, runner


# --- the plan's four ------------------------------------------------------------------------

def test_score_is_gate_scalar(tmp_path):
    recs = [record(0)]
    _, _, (ln,), _ = run_stage(tmp_path, recs, {"rec00": passed(no_contact=0.8, ttc_min=0.3)})
    assert ln["outcome"]["score"] == pytest.approx(0.3)
    assert ln["outcome"]["error"] is False and ln["outcome"]["error_class"] is None


def test_score_clips_and_divides_by_scale(tmp_path):
    recs = [record(0)]
    d = k11_dir(tmp_path, recs)
    runner = FakeRunner(tmp_path / "runs", {"rec00": passed(no_contact=math.inf, ttc_min=4.0)})
    out = S.run_stage(d, ctx(), {"no_contact": 1.0, "ttc_min": 2.0}, [], runner=runner,
                      specs_for=specs_of, host="h")
    (ln,) = [json.loads(x) for x in Path(out).read_text().splitlines()]
    assert ln["outcome"]["score"] == pytest.approx(2.0)      # min(clip(inf), 4 / 2)


def test_error_has_no_score(tmp_path):
    recs = [record(0)]
    _, _, (ln,), _ = run_stage(tmp_path, recs, {"rec00": errored(
        "the scenario ended in an error", "pilot ego: its reset failed: timeout")})
    o = ln["outcome"]
    assert o["score"] is None and o["error"] is True and o["error_class"] == "pilot"


def test_unscorable_run_is_a_harness_error(tmp_path):
    """A run that finished but whose requirement could not be evaluated (no truth recorded)
    has no score: the harness did not record what the score needs."""
    res = {"verdict": "passed", "requirements": {
        "sha256": "0" * 64, "overrides": [],
        "items": {"no_contact": {"kind": "safety", "error": "truth unreadable: no gap_trace"},
                  "ttc_min": {"kind": "safety", "robustness": 1.0, "passed": True}}}}
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": res})
    o = ln["outcome"]
    assert o["score"] is None and o["error"] is True and o["error_class"] == "harness"
    assert "no_contact" in o["why"] and "truth unreadable" in o["why"]


def test_retry_never_passed(tmp_path):
    _, _, _, runner = run_stage(tmp_path, [record(0), record(1)],
                                {"rec00": passed(no_contact=1, ttc_min=1),
                                 "rec01": errored("x")})
    (call,) = runner.calls
    assert call["retry"] == {}


def test_stream_search(tmp_path):
    recs = [record(i) for i in range(3)]
    res = {"rec00": passed(no_contact=1, ttc_min=1), "rec01": errored("x"),
           "rec02": passed(no_contact=-0.1, ttc_min=0.5)}
    _, out, lines, _ = run_stage(tmp_path, recs, res)
    assert Path(out).name == "g0.out.jsonl"
    assert [ln["record"] for ln in lines] == ["rec00", "rec01", "rec02"]
    for ln in lines:
        assert ln["stream"] == "search" and ln["host"] == "hostA" and ln["seat"] == 2
        assert Path(ln["run_dir"]).is_dir()


# --- the file K11 and explore read, the system, the descriptors -----------------------------

def test_k11_reads_the_outcomes(tmp_path):
    from scensim_sampler import search as K11
    recs = [record(i) for i in range(2)]
    d, out, _, _ = run_stage(tmp_path, recs, {"rec00": passed(no_contact=0.2, ttc_min=0.9),
                                               "rec01": errored("x")})
    got = K11.read_outcomes(out, recs)
    assert got["rec00"][0] == pytest.approx(0.2) and got["rec00"][1] is False
    assert got["rec01"][0] is None and got["rec01"][1] is True


def test_system_is_the_claims(tmp_path):
    from scensim import claim
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": passed(no_contact=1, ttc_min=1)})
    sys_ = ln["outcome"]["system"]
    assert set(sys_) == set(claim.SYSTEM_KEYS)
    assert sys_["car"] == "c" * 64 and sys_["simulator"] == {"name": "carla",
                                                              "version": "0.9.16"}


def test_a_record_without_a_run_is_refused(tmp_path):
    """A stage cut short (the runner stopped) writes no outcome file: K11 and explore would
    refuse it anyway, and a partial file would read as the stage's."""
    d = k11_dir(tmp_path, [record(0), record(1)])

    def short(ctx, specs, suite_dir=None, resume=False, retry=None):
        FakeRunner(tmp_path / "runs", {"rec00": passed(no_contact=1, ttc_min=1)})(
            ctx, specs[:1], suite_dir, resume, retry)
        return 1
    with pytest.raises(S.SearchSeatsError, match="rec01"):
        S.run_stage(d, ctx(), SCALES, [], runner=short, specs_for=specs_of, host="h")
    assert not (d / "g0.out.jsonl").exists()


def test_resume_passes_through(tmp_path):
    """The suite directory is the stage's own, and run_suite resumes it: a stage stopped half
    way runs only what has no result."""
    _, _, _, runner = run_stage(tmp_path, [record(0)], {"rec00": passed(no_contact=1,
                                                                          ttc_min=1)})
    (call,) = runner.calls
    assert call["resume"] is True and call["suite_dir"].name == "g0.runs"


def test_parameter_descriptor_from_the_record(tmp_path):
    desc = [{"name": "ttc_entry", "kind": "parameter", "source": "ttc_entry"}]
    _, _, (ln,), _ = run_stage(tmp_path, [record(0, ttc_entry=2.5)],
                               {"rec00": passed(no_contact=1, ttc_min=1)}, descriptors=desc)
    assert ln["outcome"]["descriptors"] == {"ttc_entry": 2.5}   # a lacking source: refused


def walker_trace(brake_at=None, walk_from=4, n=12, decel=2.0):
    """The ego at 8 m/s along x from 0, slowing by `decel` m/s^2 from frame `brake_at`; the
    walker at rest at (40, 3) until frame `walk_from`, then crossing at 1.4 m/s in -y."""
    lines = [EP, entity("ego", "ego", 0), entity("walker", "pedestrian", 1, dims=(0.4, 0.5, 1.8))]
    x, v = 0.0, 8.0
    wy = 3.0
    for k in range(1, n + 1):
        if brake_at is not None and k >= brake_at:
            v = max(0.0, v - decel * 0.05)
        x += v * 0.05
        if k >= walk_from:
            wy -= 1.4 * 0.05
        f = frame(k, {"ego": (x, 0, 0), "walker": (40, wy, 0)})
        f["entities"]["ego"]["velocity"] = [v, 0, 0]
        f["entities"]["walker"]["velocity"] = [0, -1.4 if k >= walk_from else 0.0, 0]
        lines.append(f)
    return lines + [dict(END, frame=n, sim_time=0.05 * n, frames=n)]


BEHAVIOUR = [{"name": "brake_onset_delay", "kind": "behaviour", "source": "brake_onset_delay"},
             {"name": "max_decel", "kind": "behaviour", "source": "max_decel"}]


def test_brake_onset_delay(tmp_path):
    # the walker first moves at frame 4 (0.20 s); the ego's speed drops 0.1 m/s a frame from
    # frame 7, so ax = -2 m/s^2 first at frame 7 (0.35 s): 0.15 s
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": passed(no_contact=1, ttc_min=1)},
                               traces={"rec00": walker_trace(brake_at=7)},
                               descriptors=BEHAVIOUR)
    d = ln["outcome"]["descriptors"]
    assert d["brake_onset_delay"] == pytest.approx(0.15, abs=1e-9)
    assert d["max_decel"] == pytest.approx(2.0, abs=1e-9)


def test_brake_onset_delay_never_and_undefined(tmp_path):
    """Issue 257: an onset with no braking after it is "never", a value of its own (the archive's
    named extra bin); no onset at all stays undefined, null, never an edge value."""
    traces = {"rec00": walker_trace(brake_at=None), "rec01": walker_trace(walk_from=99)}
    _, _, lines, _ = run_stage(tmp_path, [record(0), record(1)],
                               {"rec00": passed(no_contact=1, ttc_min=1),
                                "rec01": passed(no_contact=1, ttc_min=1)},
                               traces=traces, descriptors=BEHAVIOUR[:1])
    assert [ln["outcome"]["descriptors"]["brake_onset_delay"] for ln in lines] == ["never", None]


def test_errored_run_has_no_behaviour(tmp_path):
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": errored("x")},
                               descriptors=BEHAVIOUR)
    assert ln["outcome"]["descriptors"] == {"brake_onset_delay": None, "max_decel": None}


def test_unknown_behaviour_refused(tmp_path):
    d = k11_dir(tmp_path, [record(0)])
    with pytest.raises(S.SearchSeatsError, match="lateral_jerk"):
        S.run_stage(d, ctx(), SCALES, [{"name": "j", "kind": "behaviour",
                                        "source": "lateral_jerk"}],
                    runner=FakeRunner(tmp_path / "runs", {}), specs_for=specs_of, host="h")


def test_quality_requirement_not_in_the_score(tmp_path):
    with pytest.raises(S.SearchSeatsError, match="comfort_decel"):
        S.check_scales({"no_contact": 1.0, "comfort_decel": 1.0})


def test_cli_registered():
    from scensim import cli
    assert cli.COMMANDS["search"][0] == "scensim.search_seats"


# --- an explore's cell (step 8 task 3: each cell a plain K11 directory) ---------------------

def explore_layout(tmp_path, descriptors):
    """An explore directory as task 3 writes it: explore.json naming its spec, cells/c0/ a
    K11 directory."""
    import yaml
    (tmp_path / "explore.yaml").write_text(yaml.safe_dump({"explore": 1,
                                                           "descriptors": descriptors}))
    out = tmp_path / "ex"
    cell = out / "cells" / "c0"
    cell.mkdir(parents=True)
    (out / "explore.json").write_text(json.dumps({"spec": "../explore.yaml"}))
    return cell


def test_descriptors_from_the_explore_spec(tmp_path):
    """In an explore's cell the descriptors are the explore's, by its names: `delay` measured
    as brake_onset_delay is written under `delay`, which explore next reads."""
    cell = explore_layout(tmp_path, [
        {"name": "speed", "kind": "parameter", "low": 0, "high": 1, "bins": 2,
         "source": "ego_speed"},
        {"name": "delay", "kind": "behaviour", "low": 0, "high": 2, "bins": 4,
         "source": "brake_onset_delay"}])
    assert S.descriptors_for(cell, None) == [
        {"name": "speed", "kind": "parameter", "source": "ego_speed"},
        {"name": "delay", "kind": "behaviour", "source": "brake_onset_delay"}]


def test_explore_cell_refuses_other_descriptors(tmp_path):
    cell = explore_layout(tmp_path, [{"name": "delay", "kind": "behaviour", "low": 0,
                                      "high": 2, "bins": 4, "source": "brake_onset_delay"}])
    with pytest.raises(S.SearchSeatsError, match="explore"):
        S.descriptors_for(cell, [{"name": "max_decel", "kind": "behaviour",
                                  "source": "max_decel"}])


def test_plain_search_takes_the_given_descriptors(tmp_path):
    d = k11_dir(tmp_path, [record(0)])
    given = [{"name": "max_decel", "kind": "behaviour", "source": "max_decel"}]
    assert S.descriptors_for(d, given) == given and S.descriptors_for(d, None) == []


# --- 139's review: sustained braking, the lead's brake onset, requirement bugs ---------------

def spiked_trace(spike_at=5, brake_at=8, n=14, dip=0.1):
    """walker_trace's scene with one frame of -dip/0.05 m/s^2 (-2 at the default) at
    `spike_at` (the speed back up the next frame), and the real braking from `brake_at`."""
    lines = walker_trace(brake_at=None, n=n)
    v = 8.0
    for ln in lines:
        if ln.get("type") != "frame":
            continue
        k = ln["frame"]
        if k >= brake_at:
            v = max(0.0, v - 0.1)
        ln["entities"]["ego"]["velocity"] = [v - (dip if k == spike_at else 0.0), 0, 0]
    return lines


def test_brake_onset_ignores_a_one_frame_spike(tmp_path):
    """The ego brakes when ax stays below -1 m/s^2 for BRAKE_FRAMES frames: a one-frame dip
    (a controller's wobble, a bump) at frame 5 is not its braking; frame 8 is (0.40 - 0.20)."""
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": passed(no_contact=1, ttc_min=1)},
                               traces={"rec00": spiked_trace()}, descriptors=BEHAVIOUR[:1])
    assert ln["outcome"]["descriptors"]["brake_onset_delay"] == pytest.approx(0.20, abs=1e-9)


def lead_trace(lead_brake_at=4, ego_brake_at=8, n=14):
    """R1's lead brake: a lead 30 m ahead, both at 8 m/s; the lead slows by 3 m/s^2 from frame
    `lead_brake_at`, the ego by 2 m/s^2 from `ego_brake_at`. Nothing starts from rest."""
    lines = [EP, entity("ego", "ego", 0), entity("lead", "vehicle", 1)]
    xe, ve, xl, vl = 0.0, 8.0, 30.0, 8.0
    for k in range(1, n + 1):
        if k >= lead_brake_at:
            vl = max(0.0, vl - 3.0 * 0.05)
        if k >= ego_brake_at:
            ve = max(0.0, ve - 2.0 * 0.05)
        xe, xl = xe + ve * 0.05, xl + vl * 0.05
        f = frame(k, {"ego": (xe, 0, 0), "lead": (xl, 0, 0)})
        f["entities"]["ego"]["velocity"] = [ve, 0, 0]
        f["entities"]["lead"]["velocity"] = [vl, 0, 0]
        lines.append(f)
    return lines + [dict(END, frame=n, sim_time=0.05 * n, frames=n)]


def test_brake_onset_from_a_lead_braking(tmp_path):
    """The hazard's onset is also a moving entity's braking (R1): the lead brakes from frame 4
    (0.20 s), the ego from frame 8 (0.40 s): 0.20 s."""
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": passed(no_contact=1, ttc_min=1)},
                               traces={"rec00": lead_trace()}, descriptors=BEHAVIOUR[:1])
    assert ln["outcome"]["descriptors"]["brake_onset_delay"] == pytest.approx(0.20, abs=1e-9)


def test_min_ttc_never_closing_is_null(tmp_path):
    """Nothing closing gives an infinite ttc: written null (JSON has no Infinity), never an
    edge value."""
    lines = lead_trace(lead_brake_at=99, ego_brake_at=99)
    for ln in lines:      # the lead pulls away: 9 m/s against the ego's 8
        if ln.get("type") == "frame":
            ln["entities"]["lead"]["ssv2"][0] += 0.05 * ln["frame"]
            ln["entities"]["lead"]["sim_pose"][0] += 0.05 * ln["frame"]
    from test_requirements import lane_map
    m = lane_map(tmp_path, {1: (-100, 200, -2, 2, ())})
    _, out, (ln,), _ = run_stage(tmp_path, [record(0)],
                                 {"rec00": passed(no_contact=1, ttc_min=1)},
                                 traces={"rec00": lines},
                                 descriptors=[{"name": "ttc", "kind": "behaviour",
                                               "source": "min_ttc"}], map_dir=m)
    assert ln["outcome"]["descriptors"]["ttc"] is None
    assert "Infinity" not in Path(out).read_text()


def test_a_requirement_bug_is_unattributed_not_harness(tmp_path):
    """Only a missing truth is the harness's; a requirement that cannot be evaluated for any
    other reason (one needing a map it was not given) is unattributed, so it is seen rather
    than absorbed under the harness cap."""
    res = {"verdict": "passed", "requirements": {
        "sha256": "0" * 64, "overrides": [],
        "items": {"no_contact": {"kind": "safety", "robustness": 1.0, "passed": True},
                  "ttc_min": {"kind": "safety",
                              "error": "ttc: an entity closing ahead needs the map (map_dir) "
                                       "for the shared-path test"}}}}
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": res})
    o = ln["outcome"]
    assert o["score"] is None and o["error"] is True and o["error_class"] == "unattributed"
    assert "ttc_min" in o["why"]


# --- 139's code review: min_ttc needs the map, parameters not in the record, max_decel -------

def test_min_ttc_without_the_map_is_refused(tmp_path):
    """Without the map, min_ttc is null exactly when something closes ahead (ttc's shared-path
    test needs it) and null when nothing closes: no information, so refused before any run."""
    d = k11_dir(tmp_path, [record(0)])
    runner = FakeRunner(tmp_path / "runs", {})
    with pytest.raises(S.SearchSeatsError, match="min_ttc.*map"):
        S.run_stage(d, ctx(), SCALES, [{"name": "ttc", "kind": "behaviour",
                                        "source": "min_ttc"}],
                    runner=runner, specs_for=specs_of, host="h")
    assert runner.calls == []


def test_min_ttc_with_a_closing_lead(tmp_path):
    """With the map, a lead the ego closes on has a finite min_ttc."""
    from test_requirements import lane_map
    m = lane_map(tmp_path, {1: (-100, 200, -2, 2, ())})
    _, _, (ln,), _ = run_stage(tmp_path, [record(0)], {"rec00": passed(no_contact=1, ttc_min=1)},
                               traces={"rec00": lead_trace(lead_brake_at=2, ego_brake_at=99)},
                               descriptors=[{"name": "ttc", "kind": "behaviour",
                                             "source": "min_ttc"}], map_dir=m)
    t = ln["outcome"]["descriptors"]["ttc"]
    assert t is not None and 0 < t < 100


def k11_with_derived(tmp_path, n=4):
    """A real K11 directory (scensim-sample search init) whose model derives `double` from
    speed, a value the scenario does not read, so no record holds it."""
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scensim_sampler" / "test"))
    from _files import SCENARIO
    from scensim_sampler import search as K11
    (tmp_path / "s.xosc").write_text(SCENARIO.format(
        cells="surface", fixed='<Property name="scensim.cell.surface" value="dry"/>'))
    (tmp_path / "m.yaml").write_text(
        'model: 1\nheader: {name: t, dataset: t, version: "1", licence: t}\nvariables:\n'
        '  - {name: speed, normal: {mean: 0, sd: 1}}\n'
        '  - {name: gap, normal: {mean: 0, sd: 1}}\nderived: {double: "speed * 2"}\n')
    (tmp_path / "spec.yaml").write_text("search: 1\nid: t\nscenario: s.xosc\nmodel: m.yaml\n"
                                        f"variables: [speed, gap]\nn: {n}\nseed: 1\n")
    K11.init(tmp_path / "spec.yaml", tmp_path / "out")
    d = tmp_path / "out"
    recs = [json.loads(x) for x in (d / "g0.jsonl").read_text().splitlines()]
    return d, recs


def test_a_parameter_from_a_derived_value(tmp_path):
    """A parameter descriptor reads the record's values, then the model's derived values, as
    the archive's _value does (139, 133): `double` is no record's value, and is 2 x speed."""
    d, recs = k11_with_derived(tmp_path)
    assert all("double" not in r["values"] for r in recs)
    runner = FakeRunner(tmp_path / "runs", {r["id"]: passed(no_contact=1, ttc_min=1)
                                            for r in recs})
    out = S.run_stage(d, ctx(), SCALES, [{"name": "double", "kind": "parameter",
                                          "source": "double"},
                                         {"name": "speed", "kind": "parameter",
                                          "source": "speed"}],
                      runner=runner, specs_for=specs_of, host="h")
    lines = [json.loads(x) for x in Path(out).read_text().splitlines()]
    for r, ln in zip(recs, lines):
        got = ln["outcome"]["descriptors"]
        assert got["speed"] == pytest.approx(r["values"]["speed"])
        assert got["double"] == pytest.approx(2 * r["values"]["speed"])


def test_a_parameter_no_record_or_model_holds_is_refused(tmp_path):
    """A source neither in the records' values nor among the model's derived values would be
    null on every run: refused before any run, by name."""
    d, recs = k11_with_derived(tmp_path)
    runner = FakeRunner(tmp_path / "runs", {})
    with pytest.raises(S.SearchSeatsError, match="reveal_m"):
        S.run_stage(d, ctx(), SCALES, [{"name": "reveal", "kind": "parameter",
                                        "source": "reveal_m"}],
                    runner=runner, specs_for=specs_of, host="h")
    assert runner.calls == []


def test_max_decel_is_held_and_never_negative(tmp_path):
    """max_decel is the largest deceleration held BRAKE_FRAMES frames: a one-frame dip of
    10 m/s^2 before braking at 2 m/s^2 gives 2; an ego that never slows gives 0."""
    accel = walker_trace(brake_at=1, decel=-1.0)        # speeding up 1 m/s^2 throughout
    traces = {"rec00": spiked_trace(dip=0.5), "rec01": accel}
    _, _, lines, _ = run_stage(tmp_path, [record(0), record(1)],
                               {"rec00": passed(no_contact=1, ttc_min=1),
                                "rec01": passed(no_contact=1, ttc_min=1)},
                               traces=traces, descriptors=BEHAVIOUR[1:])
    got = [ln["outcome"]["descriptors"]["max_decel"] for ln in lines]
    assert got == [pytest.approx(2.0, abs=1e-9), 0.0]


# --- 092 K2.5: `--on` (the user's ruling, 2026-12-08); without it, seats as before (133) ---

def _main_on_seats(tmp_path, monkeypatch, *extra):
    from scensim import run as runmod
    d = k11_dir(tmp_path, [record(0)])
    calls = []
    monkeypatch.setattr(runmod, "context", lambda *a, **k: SimpleNamespace(stack={}))
    monkeypatch.setattr(runmod, "release_turn", lambda ctx: None)
    monkeypatch.setattr(S, "run_stage", lambda *a, **k: calls.append((a, k)) or d / "o.jsonl")
    rc = S.main(["run", str(d), "--project", str(tmp_path), *extra], out=open(os.devnull, "w"))
    return rc, d, calls


def test_search_run_without_on_runs_the_stage_on_seats(tmp_path, monkeypatch):
    rc, d, calls = _main_on_seats(tmp_path, monkeypatch)
    assert rc == 0
    ((args, kw),) = calls
    assert (Path(args[0]), args[2], args[3], kw) == (d, {"no_contact": 1.0}, [],
                                                    {"map_dir": None})


def test_on_seats_is_the_same_as_no_on(tmp_path, monkeypatch):
    rc, _, calls = _main_on_seats(tmp_path, monkeypatch, "--on", "seats")
    assert rc == 0 and len(calls) == 1
