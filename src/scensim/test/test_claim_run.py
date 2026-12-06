"""The claim stream (testing framework step 2, the stream part; plan task 8,
docs/design/testing-framework.md sections 2.3 and 2.4).

`claim_run.run_claim` draws the claim's records one at a time, runs each through the suite
runner (here a fake writing canned results), classes the outcome and steps the claim's test,
one line of runs.jsonl per draw. The expected counts are the spec's (59 runs at p0 0.05,
alpha 0.05; 72 with one critical cell), not the runner's output.
"""
import io
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from scensim import claim, claim_run

SPEC = """\
id: simple_p05
scenario: walker_dist.xosc
requirements: [no_contact, in_lane]
p0: 0.05
test: zero_failure
run_seed: 7
reason_table: {version: 2}
scales: {no_contact: 1.0, in_lane: 0.5}
system:
  pilot: {kind: simple, overlays: null, autoware_overlay: null, component: null}
  car: "%s"
  world: "carla-0.9.16:Town01:map:sha256:%s"
  simulator: {name: carla, version: 0.9.16}
  scensim: 3f304e1a
""" % ("a" * 64, "b" * 64)

HARNESS = "The simulator reported a failed frame"     # error_classes.yaml v1: harness
UNNAMED = "something nobody has seen before"           # no rule: unattributed


def opened(tmp_path, extra=""):
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC + extra)
    return claim.open_claim(claim.load_spec(p), tmp_path / "claims")


def fake_draw(cells=None):
    """`draw(spec, n)`: n records, index i in cell cells(i) (default {"light": "day"})."""
    def draw(spec, n):
        return [({"id": f"rec{i:04d}", "sampler": {"index": i, "run_seed": spec.run_seed},
                  "cell": (cells(i) if cells else {"light": "day"}),
                  "values": {}, "seeds": {"scenario": i, "pilots": {}}},
                 Path(spec.scenario)) for i in range(n)]
    return draw


class FakeRunner:
    """run_suite's stand-in: per draw index a kind (default `pass`): pass, fail, harness, pilot,
    unattributed, lost (no run directory), other (another scensim commit), npc_pilot."""

    def __init__(self, spec, kinds=None, robustness=None):
        self.spec, self.kinds, self.robustness = spec, kinds or {}, robustness or {}
        self.calls = []

    def __call__(self, ctx, specs, suite_dir=None, resume=False, retry=None):
        self.calls.append({"n": len(specs), "retry": retry, "resume": resume})
        for sp in specs:
            i = sp.sample["sampler"]["index"]
            kind = self.kinds.get(i, "pass")
            if kind == "lost":
                continue
            d = Path(ctx.runs_root) / f"run_{i:04d}"
            d.mkdir(parents=True)
            s = self.spec.system
            result = {"verdict": "passed", "reason": "",
                      "pilots": {"ego": {"kind": s["pilot"]["kind"]}},
                      "provenance": {"swb": s["scensim"], "simulator": "carla",
                                     "carla": {"version": "0.9.16"}, "host": "host139"},
                      "sample": {"unbound": []}}
            rob = dict(self.robustness.get(i, {"no_contact": 2.0, "in_lane": 0.3}))
            if kind == "fail":
                rob["no_contact"] = -0.1
            if kind in ("harness", "pilot", "unattributed", "npc_pilot"):
                msg = {"harness": HARNESS, "pilot": "pilot ego: never became ready",
                       "unattributed": UNNAMED, "npc_pilot": "pilot lead: lost"}[kind]
                result.update(verdict="error", reason=msg, error={"message": msg})
            else:
                result["requirements"] = {
                    "sha256": "c" * 64, "overrides": [],
                    "items": {n: {"kind": "safety", "robustness": r, "passed": r > 0}
                              for n, r in rob.items()}}
            if kind == "other":
                result["provenance"]["swb"] = "deadbeef"
            (d / "result.json").write_text(json.dumps(result))
            (d / "sample.json").write_text(json.dumps(
                {"car": {"spec_hash": s["car"]}, "world": {"hash": s["world"]}}))
            if suite_dir is not None:
                suite_dir.mkdir(parents=True, exist_ok=True)
                os.symlink(d, suite_dir / sp.key)
        return 0


def ctx_for(tmp_path):
    return SimpleNamespace(project=tmp_path, runs_root=tmp_path / "runs", out=io.StringIO(),
                           host={}, stack={})


def lines(claim_dir):
    return [json.loads(x) for x in (claim_dir / "runs.jsonl").read_text().splitlines()]


def run(tmp_path, kinds=None, extra="", cells=None, robustness=None, seat=None):
    d = opened(tmp_path, extra)
    spec = claim.load_opened(d)
    runner = FakeRunner(spec, kinds, robustness)
    state = claim_run.run_claim(d, ctx_for(tmp_path), runner=runner, draw=fake_draw(cells),
                                seat=seat)
    return state, lines(d), runner, d


def counted(ls):
    return [x for x in ls if x["outcome"] is not None]


def test_stream_recorded(tmp_path):
    state, ls, _, _ = run(tmp_path, seat=3)
    assert ls and all(x["stream"] == "claim" for x in ls)
    assert all(x["host"] == "host139" and x["seat"] == 3 and x["unbound"] == [] for x in ls)
    keys = {"index", "record_id", "run_dir", "stream", "host", "seat", "unbound", "error_class",
            "robustness", "outcome", "scalar", "state"}
    assert all(keys <= set(x) for x in ls)
    assert [x["index"] for x in ls] == list(range(len(ls)))


def test_lost_draw_counts_as_failure(tmp_path):
    """Review focus 2: a draw with no run directory is an unattributed failure, counted in n,
    not dropped: it ends a zero-failure claim not shown."""
    state, ls, _, _ = run(tmp_path, kinds={4: "lost"})
    lost = ls[4]
    assert lost["run_dir"] is None
    assert lost["error_class"] == "unattributed" and lost["outcome"] == "unattributed"
    assert state == "not_shown" and len(counted(ls)) == 5


def test_harness_replaced(tmp_path):
    """A harness error is excluded and the next index drawn: the claim still counts 59 runs."""
    kinds = {2: "harness", 10: "harness", 11: "npc_pilot"}
    state, ls, _, _ = run(tmp_path, kinds=kinds)
    assert state == "holds"
    assert [x["error_class"] for x in ls if x["index"] in kinds] == ["harness"] * 3
    assert all(x["outcome"] is None for x in ls if x["index"] in kinds)
    assert len(counted(ls)) == 59 and len(ls) == 62


def test_other_system_refused(tmp_path):
    """A run whose system under test is not the claim's is refused and not counted."""
    state, ls, _, _ = run(tmp_path, kinds={5: "other"})
    other = ls[5]
    assert other["outcome"] is None and "scensim" in other["refused"]
    assert state == "holds" and len(counted(ls)) == 59 and len(ls) == 60


def test_retry_never_passed(tmp_path):
    _, _, runner, _ = run(tmp_path)
    assert runner.calls and all(c["retry"] == {} and c["n"] == 1 for c in runner.calls)


def test_outcomes_by_class(tmp_path):
    """A judged failure is `failed`; a pilot error `pilot`; an unmatched one `unattributed`:
    task 6's outcome strings."""
    for kind, want in (("fail", "failed"), ("pilot", "pilot"), ("unattributed", "unattributed")):
        sub = tmp_path / kind
        sub.mkdir()
        state, ls, _, _ = run(sub, kinds={0: kind})
        assert ls[0]["outcome"] == want, kind
        assert state == "not_shown" and len(ls) == 1


def test_missing_requirement_is_unattributed(tmp_path):
    """A run without one of the claim's requirements recorded cannot be judged: unattributed."""
    state, ls, _, _ = run(tmp_path, robustness={0: {"no_contact": 2.0}})
    assert ls[0]["outcome"] == "unattributed" and "in_lane" in ls[0]["note"]


def test_scalar_is_the_gate_scalar(tmp_path):
    """robustness / scale, the minimum, clipped at gates.GATE_CLIP: in_lane 0.3 / 0.5 = 0.6."""
    _, ls, _, _ = run(tmp_path)
    assert ls[0]["robustness"] == {"no_contact": 2.0, "in_lane": 0.3}
    assert ls[0]["scalar"] == pytest.approx(0.6)


def test_resume_continues_the_stream(tmp_path):
    d = opened(tmp_path)
    spec = claim.load_opened(d)
    runner = FakeRunner(spec)
    calls = {"n": 0}

    def stops_after_20(*a, **k):
        calls["n"] += 1
        if calls["n"] > 20:
            raise KeyboardInterrupt
        return runner(*a, **k)

    with pytest.raises(KeyboardInterrupt):
        claim_run.run_claim(d, ctx_for(tmp_path), runner=stops_after_20, draw=fake_draw())
    assert len(lines(d)) == 20
    state = claim_run.run_claim(d, ctx_for(tmp_path), runner=runner, draw=fake_draw())
    ls = lines(d)
    assert state == "holds" and len(ls) == 59 and [x["index"] for x in ls] == list(range(59))


def test_a_run_ended_before_its_line_is_judged_not_rerun(tmp_path):
    """The stream stopped after draw 20's run and before its line: resuming judges that run
    as it is and does not run the draw again."""
    d = opened(tmp_path)
    spec = claim.load_opened(d)
    runner = FakeRunner(spec)
    n = {"runs": 0}

    def stops_after_run_21(*a, **k):
        runner(*a, **k)
        n["runs"] += 1
        if n["runs"] == 21:
            raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        claim_run.run_claim(d, ctx_for(tmp_path), runner=stops_after_run_21, draw=fake_draw())
    assert len(lines(d)) == 20
    state = claim_run.run_claim(d, ctx_for(tmp_path), runner=runner, draw=fake_draw())
    assert state == "holds" and len(lines(d)) == 59
    assert len(runner.calls) == 59          # draw 20 ran once


def test_a_finished_claim_is_not_run_again(tmp_path):
    state, ls, runner, d = run(tmp_path)
    n = len(runner.calls)
    assert claim_run.run_claim(d, ctx_for(tmp_path), runner=runner, draw=fake_draw()) == state
    assert len(runner.calls) == n and len(lines(d)) == len(ls)


def test_mixture_stops_at_its_budget(tmp_path):
    """A mixture claim at p0 0.05 with one failure in run 1 and a budget of 30: neither holds
    (the mixture needs more runs) nor refutes after run 1 at alpha 0.05 (e = 10.5 < 20); not
    shown at 30."""
    extra_text = SPEC.replace("test: zero_failure", "test: mixture\nbudget: 30")
    d_dir = tmp_path
    p = d_dir / "claim.yaml"
    p.write_text(extra_text)
    d = claim.open_claim(claim.load_spec(p), d_dir / "claims")
    spec = claim.load_opened(d)
    state = claim_run.run_claim(d, ctx_for(d_dir), runner=FakeRunner(spec, {0: "fail"}),
                                draw=fake_draw())
    assert state == "not_shown" and len(counted(lines(d))) == 30


def test_critical_cell_draws_its_shortfall(tmp_path):
    """One critical cell (light: night, every 4th draw): each test at alpha/2 = 0.025 needs 72
    runs at p0 0.05. The headline holds at 72 counted runs, 18 of them night; then only night
    draws are kept until the cell has 72, the others rejected and counted (stream.json)."""
    cells = (lambda i: {"light": "night" if i % 4 == 0 else "day"})
    state, ls, _, d = run(tmp_path, extra="critical_cells: [{name: night, light: night}]\n",
                          cells=cells)
    assert state == "holds"
    ran = counted(ls)
    night = [x for x in ran if x["cells"] == ["night"]]
    assert len(ran) == 72 + (72 - 18) and len(night) == 72
    # after the headline (indices 0-71), nights at 72, 76, ..., 284: 54 kept, the 3 days
    # between each pair rejected, 3 x 53
    assert json.loads((d / "stream.json").read_text())["rejected"] == 159


def test_step2_stream_acceptance(tmp_path):
    """Section 11, step 2 (stream): with the fake runner, a zero-failure claim at p0 0.05 stops
    at exactly 59 counted runs with holds, and at the first failure with not_shown."""
    (tmp_path / "a").mkdir()
    state, ls, _, _ = run(tmp_path / "a")
    assert state == "holds" and len(counted(ls)) == 59 and ls[-1]["state"] == "holds"
    (tmp_path / "b").mkdir()
    state, ls, _, _ = run(tmp_path / "b", kinds={37: "fail"})
    assert state == "not_shown" and len(counted(ls)) == 38 and ls[-1]["state"] == "not_shown"


def test_the_command_opens_and_refuses_an_unopened_claim(tmp_path, monkeypatch, capsys):
    from scensim import cli, config
    assert "claim" in cli.COMMANDS
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC)
    monkeypatch.setattr(config, "find_project", lambda start=None: tmp_path)
    out = io.StringIO()
    assert claim_run.main(["open", str(p)], out=out) == 0
    assert (tmp_path / "claims" / "simple_p05" / claim.SPEC_FILE).is_file()
    assert claim_run.main(["open", str(p)], out=io.StringIO()) == 2      # opened once only
    assert claim_run.main(["run", "nothing_here"], out=io.StringIO()) == 2
    assert "not opened" in capsys.readouterr().err


def test_t2_block_shapes(tmp_path):
    """T2's result block (main 8fc5fecb): an item with `error` instead of a robustness (no truth
    recorded) cannot be judged: unattributed; a robustness of +inf (no other entity) is a pass
    whose scalar is clipped at gates.GATE_CLIP."""
    import math
    state, ls, _, d = run(tmp_path, robustness={1: {"no_contact": math.inf, "in_lane": 6.0}},
                          kinds={})
    assert ls[1]["outcome"] == "passed" and ls[1]["scalar"] == 10.0
    (tmp_path / "e").mkdir()
    d = opened(tmp_path / "e")
    spec = claim.load_opened(d)
    runner = FakeRunner(spec)
    real = runner.__call__

    def with_error(ctx, specs, **k):
        real(ctx, specs, **k)
        p = Path(ctx.runs_root) / "run_0000" / "result.json"
        if p.is_file():
            r = json.loads(p.read_text())
            r["requirements"]["items"]["in_lane"] = {"kind": "safety",
                                                     "error": "truth unreadable: no gap_trace"}
            p.write_text(json.dumps(r))
        return 0

    state = claim_run.run_claim(d, ctx_for(tmp_path / "e"), runner=with_error, draw=fake_draw())
    first = lines(d)[0]
    assert first["outcome"] == "unattributed" and "in_lane" in first["note"]
    assert state == "not_shown"


def test_an_unknown_requirement_is_refused_before_any_run(tmp_path):
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC.replace("requirements: [no_contact, in_lane]",
                              "requirements: [no_contact, keeps_its_distance]")
                 .replace("in_lane: 0.5", "keeps_its_distance: 1.0"))
    d = claim.open_claim(claim.load_spec(p), tmp_path / "claims")
    runner = FakeRunner(claim.load_opened(d))
    with pytest.raises(claim.ClaimRefused, match="keeps_its_distance"):
        claim_run.run_claim(d, ctx_for(tmp_path), runner=runner, draw=fake_draw())
    assert runner.calls == []


TTC_ABOVE_11 = ('{name: ttc_above_11s, always: [{quantity: ttc, op: ">", threshold: 11.0, '
                'args: {cap_s: 10.0}}], scale: 1.0}')


class SeeingRunner(FakeRunner):
    """FakeRunner that keeps each RunSpec's requirements as the run is given them."""

    def __call__(self, ctx, specs, suite_dir=None, resume=False, retry=None):
        self.seen = getattr(self, "seen", []) + [list(sp.requirements) for sp in specs]
        return super().__call__(ctx, specs, suite_dir, resume, retry)


def test_a_formula_requirement_is_claimed_by_its_name(tmp_path):
    """A claim's requirements take a suite's forms (a name, a name with args, a formula;
    requirements.resolve): the run gets the entry as written, and the claim judges it by the
    parsed requirement's name. ttc is capped at cap_s 10 s, so ttc > 11 s fails every frame:
    not shown at the first run (zero-failure)."""
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC.replace("requirements: [no_contact, in_lane]",
                              f"requirements: [no_contact, {TTC_ABOVE_11}]")
                 .replace("scales: {no_contact: 1.0, in_lane: 0.5}", "scales: {no_contact: 1.0}"))
    d = claim.open_claim(claim.load_spec(p), tmp_path / "claims")
    runner = SeeingRunner(claim.load_opened(d),
                          robustness={0: {"no_contact": 2.0, "ttc_above_11s": -1.0}})
    state = claim_run.run_claim(d, ctx_for(tmp_path), runner=runner, draw=fake_draw())
    assert state == "not_shown"
    ls = lines(d)
    assert len(ls) == 1 and ls[0]["outcome"] == "failed"
    assert ls[0]["robustness"] == {"no_contact": 2.0, "ttc_above_11s": -1.0}
    assert runner.seen[0][0] == "no_contact"
    assert runner.seen[0][1]["name"] == "ttc_above_11s"
    assert runner.seen[0][1]["always"][0]["threshold"] == 11.0


def test_a_claim_spec_takes_a_suites_requirement_forms(tmp_path):
    p = tmp_path / "claim.yaml"
    p.write_text(SPEC.replace("requirements: [no_contact, in_lane]",
                              "requirements: [no_contact, {name: ttc_min, args: {cap_s: 5.0}}, "
                              f"{TTC_ABOVE_11}]"))
    s = claim.load_spec(p)
    assert len(s.requirements) == 3
    p.write_text(SPEC.replace("requirements: [no_contact, in_lane]",
                              "requirements: [no_contact, 3]"))
    with pytest.raises(claim.ClaimRefused, match="requirements"):
        claim.load_spec(p)
