"""World knobs per run (093 D7 gap 1): a scenario's bound knobs with the run's values, the
world's declarations, what a run sends (baseline merged, absolute), CARLA's refusals of
friction and surface maps, the read-back compared, and get_weather's answer parsed."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scensim_sampler"))

from scensim import knobs as K  # noqa: E402

WORLD = {
    "illumination": {"values": {"day": {"weather": {"sun_altitude_angle": 60}},
                                "night": {"weather": {"sun_altitude_angle": -30,
                                                      "street_lights": 100}}},
                     "default": "day"},
    "surface": {"values": {"dry": {"surface_map": "dry", "mu": 1.0},
                           "wet": {"surface_map": "wet", "mu": 0.7},
                           "wet_look": {"weather": {"wetness": 80}, "physics": "none"}}},
}
SCEN = """<?xml version="1.0"?><OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="3" date="2026-11-21T00:00:00" author="t" description="t">
    <Properties>
      <Property name="scensim.knob.illumination" value="param:light"/>
      <Property name="scensim.knob.surface" value="param:road"/>
    </Properties></FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="light" parameterType="string" value="day"/>
    <ParameterDeclaration name="road" parameterType="string" value="dry"/>
  </ParameterDeclarations><Entities/><Storyboard/></OpenSCENARIO>"""


def test_the_bound_knobs_take_the_runs_values_else_the_defaults(tmp_path):
    p = tmp_path / "s.xosc"
    p.write_text(SCEN)
    assert K.bound(p, {"light": "night"}) == {"illumination": "night", "surface": "dry"}


def test_the_declarations_are_checked():
    assert K.problems(WORLD) == []
    bad = {"illumination": {"values": {"night": {"weather": {"sun": "low"}}}, "default": "dusk"},
           "fog": {"values": {}}}
    msgs = [m for _, m in K.problems(bad)]
    assert any("parameter: number" in m for m in msgs)
    assert any("'dusk' is not one of its values" in m for m in msgs)
    assert any("needs values" in m for m in msgs)


def test_a_run_sends_the_baseline_merged_with_its_knobs():
    p = K.plan(WORLD, {"illumination": "night", "surface": "wet_look"}, "carla",
               baseline={"cloudiness": 10.0, "sun_altitude_angle": 45.0})
    assert p["weather"] == {"cloudiness": 10.0, "sun_altitude_angle": -30.0,
                            "street_lights": 100.0, "wetness": 80.0}


def test_isaac_takes_surface_maps_and_refuses_weather():
    p = K.plan(WORLD, {"surface": "wet"}, "isaac")
    assert p["surface_maps"] == {"surface": "wet"} and p["weather"] == {}
    with pytest.raises(K.KnobError, match="Isaac has no weather service"):
        K.plan(WORLD, {"illumination": "night"}, "isaac")


def test_carla_refuses_friction_and_surface_maps_but_runs_a_look():
    with pytest.raises(K.KnobError, match="a surface map, which CARLA cannot apply"):
        K.plan(WORLD, {"surface": "wet"}, "carla")
    world = {"surface": {"values": {"wet": {"mu": 0.7, "weather": {"wetness": 80}}}}}
    with pytest.raises(K.KnobError, match="weather does not change"):
        K.plan(world, {"surface": "wet"}, "carla")
    p = K.plan(WORLD, {"surface": "wet_look"}, "carla")
    assert p["weather"] == {"wetness": 80.0}
    assert p["notes"] == {"surface": "visual only: the friction was not applied"}


def test_issue_154_the_check_holds_each_value_to_the_testbenchs_simulator():
    """Issue 154: `testbench check` refuses, by name, a value its simulator's run would refuse
    (one rule, shared with plan): weather on Isaac; a surface map, or a friction that is not
    physics: none, on CARLA. Without a simulator only the shape is checked, as before."""
    assert K.problems(WORLD) == []
    isaac = K.problems(WORLD, simulator="isaac")
    assert [w for w, _ in isaac] == ["world.knobs.illumination.values.day",
                                     "world.knobs.illumination.values.night",
                                     "world.knobs.surface.values.wet_look"]
    assert all("Isaac has no weather service" in m for _, m in isaac)
    carla = K.problems(WORLD, simulator="carla")
    assert [w for w, _ in carla] == ["world.knobs.surface.values.dry",
                                     "world.knobs.surface.values.wet"]
    assert all("a surface map, which CARLA cannot apply" in m for _, m in carla)
    friction = {"surface": {"values": {"wet": {"mu": 0.7}}}}
    assert [m for _, m in K.problems(friction, simulator="carla")] == [
        "knob surface=wet: a friction (mu 0.7), which CARLA's weather does not change "
        "(wetness is visual); declare it physics: none to run it as a look only"]
    # the run refuses with the same words
    with pytest.raises(K.KnobError) as e:
        K.plan(friction, {"surface": "wet"}, "carla")
    assert str(e.value) == K.problems(friction, simulator="carla")[0][1]


def test_issue_154_testbench_check_refuses_an_isaac_weather_knob():
    from scensim import world
    tb = {"simulator": "isaac",
          "world": {"knobs": {"illumination": {
              "values": {"day": {"weather": {"sun_altitude_angle": 60}}}, "default": "day"}}}}
    assert world.problems(tb, "isaac") == [
        ("world.knobs.illumination.values.day",
         "knob illumination=day: weather parameters, but Isaac has no weather service (a "
         "scenario's EnvironmentAction sets its sky, fog and rain); declare this value without "
         "weather for Isaac")]
    tb["simulator"] = "carla"
    assert world.problems(tb, "carla") == []


def test_a_knob_or_value_the_world_lacks_is_refused():
    with pytest.raises(K.KnobError, match="declares no such knob"):
        K.plan(WORLD, {"fog": "thick"}, "carla")
    with pytest.raises(K.KnobError, match="not a value the world declares"):
        K.plan(WORLD, {"illumination": "dusk"}, "carla")


def test_the_read_back_decides():
    knobs = {"illumination": "night", "surface": "wet"}
    p = {"weather": {"sun_altitude_angle": -30.0, "street_lights": 100.0}}   # as on a world
                                                                              # with both
    good = K.compare(knobs, WORLD, p["weather"],
                     {"sun_altitude_angle": -30.0004, "street_lights": 100.0})
    assert good["ok"] and good["knobs"]["illumination"]["ok"]
    assert good["knobs"]["surface"]["surface_map"] == {"sent": "wet", "read": "unverified"}
    bad = K.compare(knobs, WORLD, p["weather"], {"sun_altitude_angle": 60.0,
                                                 "street_lights": 100.0})
    assert not bad["ok"] and bad["knobs"]["illumination"]["applied"]["sun_altitude_angle"] == 60.0
    missing = K.compare({"illumination": "night"}, WORLD, p["weather"], None)
    assert not missing["ok"]


def test_get_weathers_answer_is_parsed():
    text = ("response:\nscensim_interfaces.srv.GetWeather_Response(success=True, message='', "
            "preset='', names=['cloudiness', 'sun_altitude_angle'], values=[10.0, -30.0])")
    assert K.weather_read(text) == {"cloudiness": 10.0, "sun_altitude_angle": -30.0}
    assert K.weather_read("waiting for service") is None


# --- through the runner ---------------------------------------------------------------------

import io  # noqa: E402
import json  # noqa: E402
import signal  # noqa: E402

import yaml  # noqa: E402

from scensim import results, run  # noqa: E402
from _ceiling import STOP_WAIT  # noqa: E402
from test_run import fake, start_stack, where  # noqa: E402,F401 - the fixture
from test_sampled import SEEDED, runs_dir, sampled_project  # noqa: E402

KNOBBED = SEEDED + """world:
  knobs:
    illumination:
      values:
        day: {weather: {sun_altitude_angle: 60}}
        night: {weather: {sun_altitude_angle: -30, street_lights: 100}}
      default: day
    surface:
      values:
        dry: {weather: {wetness: 0}, physics: none}
        wet_look: {weather: {wetness: 80}, physics: none}
"""
LIGHTS = """
      <StochasticDistribution parameterName="light">
        <ProbabilityDistributionSet><Element value="day" weight="1"/><Element value="night" weight="1"/></ProbabilityDistributionSet>
      </StochasticDistribution>
      <StochasticDistribution parameterName="road">
        <ProbabilityDistributionSet><Element value="dry" weight="1"/><Element value="wet_look" weight="1"/></ProbabilityDistributionSet>
      </StochasticDistribution>"""


def knobbed_project(where):  # noqa: F811  imported pytest fixture
    d = sampled_project(where, testbench=KNOBBED)
    s = (d / "scenarios" / "sampled.xosc").read_text()
    s = s.replace('<Property name="scensim.cell_attributes" value="surface"/>'
                  '<Property name="scensim.cell.surface" value="dry"/>',
                  '<Property name="scensim.cell_attributes" value="illumination,surface"/>'
                  '<Property name="scensim.knob.illumination" value="param:light"/>'
                  '<Property name="scensim.knob.surface" value="param:road"/>', 1)
    s = s.replace('<ParameterDeclaration name="gap"',
                  '<ParameterDeclaration name="light" parameterType="string" value="day"/>'
                  '<ParameterDeclaration name="road" parameterType="string" value="dry"/>'
                  '<ParameterDeclaration name="gap"', 1)
    assert "scensim.knob.surface" in s
    (d / "scenarios" / "sampled.xosc").write_text(s)
    dist = (d / "scenarios" / "sampled_dist.xosc").read_text()
    (d / "scenarios" / "sampled_dist.xosc").write_text(
        dist.replace("</Stochastic>", LIGHTS + "\n    </Stochastic>", 1))
    return d


class Bridge:
    """The bridge's set_weather and get_weather: it keeps what it is sent, and `drop` names a
    parameter it then reports wrong (a world that did not apply it). With `stale`, the first
    get_weather after a set_weather shows the weather before it, as CARLA 0.9.16's may until it
    ticks (issue 171); `gone`: get_weather does not answer after the first (the stack gone)."""

    def __init__(self, drop=None, stale=False, gone=False):
        self.weather, self.sent, self.drop = {}, [], drop
        self.stale, self.gone, self.before, self.gets = stale, gone, None, 0

    def __call__(self, rec, argv):
        if "set_weather" in argv[3]:
            req = argv[-1]
            names = [n.strip() for n in req.split("names: [")[1].split("]")[0].split(",")]
            values = [float(v) for v in req.split("values: [")[1].split("]")[0].split(",")]
            self.sent.append(dict(zip(names, values)))
            self.before = dict(self.weather) if self.stale else None
            self.weather.update(zip(names, values))
            return "response:\nSetWeather_Response(success=True, message='')", ""
        self.gets += 1
        if self.gone and self.gets > 1:
            return "", "the service did not answer"
        w = dict(self.weather)
        if self.before is not None:
            w, self.before = {k: self.before.get(k, 0.0) for k in w}, None
        if self.drop in w:
            w[self.drop] = 12.5
        return ("response:\nGetWeather_Response(success=True, message='', preset='', names=["
                + ", ".join(f"'{k}'" for k in w) + "], values=["
                + ", ".join(repr(v) for v in w.values()) + "])"), ""


@pytest.fixture
def knob_stack(where, maps_hub, monkeypatch):  # noqa: F811  imported pytest fixture
    d = knobbed_project(where)
    monkeypatch.setattr(run, "scenario_argv", fake(where))
    # a run pilot that stays up until the run stops it, as a real one does: one that exited at
    # once raced the run's readiness wait, which checks a pilot's exit before its readiness, and
    # a loaded host (load 66, 2026-11-22) let it exit first ("its launch exited (code 0)
    # before it was ready"); the run stops it with SIGINT at its end
    monkeypatch.setattr(run, "pilot_argv", lambda *a: [
        sys.executable, "-c", "import time\ntry:\n    time.sleep(600)\nexcept KeyboardInterrupt:\n    pass"])
    p, proc = start_stack(d)
    yield d, monkeypatch
    proc.send_signal(signal.SIGTERM)
    proc.wait(timeout=STOP_WAIT())


def _use(monkeypatch, bridge):
    real = run.apply_knobs
    monkeypatch.setattr(run, "apply_knobs",
                        lambda rec, spec, ps, call=None, project=None:
                        real(rec, spec, ps, call=bridge, project=project))
    after = run.weather_after_run
    monkeypatch.setattr(run, "weather_after_run",
                        lambda rec, block, call=None: after(rec, block, call=bridge))


def _suite(d, n):
    (d / "suites" / "k.yaml").write_text(yaml.safe_dump({
        "sample": {"distribution": "../scenarios/sampled_dist.xosc", "n": n, "seed": 5},
        "logging": {"keep": {}}}))
    return d / "suites" / "k.yaml"


def test_sampled_night_and_wet_reach_the_world_and_the_record(knob_stack, where):  # noqa: F811  imported pytest fixture
    d, mp = knob_stack
    bridge = Bridge()
    _use(mp, bridge)
    out = io.StringIO()
    assert run.main([str(_suite(d, 6)), "--project", str(d)], out=out) == 0, out.getvalue()
    seen = set()
    for rd in sorted(runs_dir(where).iterdir()):
        r = results.RunResult.read(rd / "result.json")
        rec = json.loads((rd / "sample.json").read_text())
        light, road = rec["values"]["light"], rec["values"]["road"]
        assert rec["cell"] == {"illumination": light, "surface": road}
        assert r.knobs["ok"] and r.knobs["knobs"]["illumination"]["value"] == light
        want = -30.0 if light == "night" else 60.0
        # on CARLA the read right after the send is recorded (issue 171), and the knob judged
        # from the read after the run (issue 161)
        assert r.knobs["knobs"]["illumination"]["applied"]["sun_altitude_angle"] == want
        assert r.knobs["knobs"]["illumination"]["applied_after_run"]["sun_altitude_angle"] == want
        assert r.knobs["knobs"]["illumination"]["weather_read"] == run.AFTER_RUN
        assert r.knobs["weather_read"] == run.AFTER_RUN
        assert r.knobs["weather_after_run"]["label"] == run.AFTER_RUN_LABEL
        assert r.knobs["sent"]["wetness"] == (80.0 if road == "wet_look" else 0.0)
        assert r.knobs["knobs"]["surface"]["physics"].startswith("none")
        seen.add((light, road))
    assert ("night", "wet_look") in seen or len(seen) >= 2
    # absolute: every run sent every knob's parameters, so none inherits another's weather
    assert all({"sun_altitude_angle", "wetness"} <= set(s) for s in bridge.sent)
    # K7 groups the runs by the knobs the world applied; judged after the run, a weather knob
    # on CARLA is a cell of its own value (issue 161), no longer "(unverified)"
    from scensim_sampler import coverage
    rep = coverage.report(coverage.outcomes_from_runs([runs_dir(where)]))
    cells = {tuple(sorted(c["cell"].items())) for c in rep["layer3"]}
    assert cells == {(("illumination", l), ("surface", r)) for l, r in seen}


def _one_run(d, where, mp, bridge):  # noqa: F811  imported pytest fixture
    _use(mp, bridge)
    run.main([str(_suite(d, 1)), "--project", str(d)], out=io.StringIO())
    rd = sorted(runs_dir(where).iterdir())[-1]
    return results.RunResult.read(rd / "result.json")


def test_issue_161_a_stale_carla_read_back_then_a_right_one_after_the_run_is_ok(knob_stack,
                                                                                where):  # noqa: F811  imported pytest fixture
    # issue 171: CARLA's get_weather right after set_weather may show the weather before it, and
    # nothing ticks between them: recorded, not judged. Issue 161: judged from the read after
    # the run, which is right here
    d, mp = knob_stack
    r = _one_run(d, where, mp, Bridge(stale=True))
    assert r.verdict != "error", (r.verdict, r.reason)
    assert r.knobs["ok"] is True
    ill = r.knobs["knobs"]["illumination"]
    assert "sun_altitude_angle" in r.knobs["weather_read_off"]     # the stale one, recorded
    assert ill["weather_read"] == run.AFTER_RUN and ill["ok"]
    assert ill["applied_after_run"]["sun_altitude_angle"] in (-30.0, 60.0)
    assert r.knobs["weather_after_run"]["off"] == []


def test_issue_161_a_wrong_carla_weather_after_the_run_is_a_knob_mismatch(knob_stack, where):  # noqa: F811  imported pytest fixture
    d, mp = knob_stack
    r = _one_run(d, where, mp, Bridge(drop="sun_altitude_angle"))
    assert r.verdict == "error", (r.verdict, r.reason)
    assert "after the run" in r.reason and "sun_altitude_angle 12.5" in r.reason, r.reason
    assert r.knobs["ok"] is False
    assert r.knobs["weather_off_after_run"] == ["sun_altitude_angle"]
    assert r.knobs["knobs"]["illumination"]["ok"] is False
    assert r.error["kind"] == "knob_mismatch", r.error


def test_issue_161_an_end_read_that_fails_leaves_the_knob_unverified(knob_stack, where):  # noqa: F811  imported pytest fixture
    d, mp = knob_stack
    r = _one_run(d, where, mp, Bridge(drop="sun_altitude_angle", gone=True))
    assert r.verdict != "error", (r.verdict, r.reason)
    assert r.knobs["ok"] is True
    assert r.knobs["weather_read"] == K.WEATHER_UNVERIFIED
    assert r.knobs["weather_after_run"] == {"read": "unverified",
                                            "why": "the service did not answer"}
    assert r.knobs["knobs"]["illumination"]["weather_read"] == "unverified"


def test_a_world_that_did_not_apply_a_knob_gives_an_error_run(knob_stack, where, monkeypatch):  # noqa: F811  imported pytest fixture
    # a world server whose read-back follows its apply (not CARLA's, issue 171) is judged
    d, mp = knob_stack
    real = run.apply_knobs
    monkeypatch.setattr(run, "apply_knobs", lambda rec, *a, **k: real(
        dict(rec, simulator="judged"), *a, **k))
    _use(mp, Bridge(drop="sun_altitude_angle"))
    out = io.StringIO()
    run.main([str(_suite(d, 1)), "--project", str(d)], out=out)
    rd = sorted(runs_dir(where).iterdir())[-1]
    r = results.RunResult.read(rd / "result.json")
    assert r.verdict == "error", (r.verdict, r.reason)
    assert "knobs: the world did not apply illumination" in r.reason
    assert r.knobs["ok"] is False
    assert r.knobs["knobs"]["illumination"]["applied"]["sun_altitude_angle"] == 12.5
    assert r.error["kind"] == "knob_mismatch", r.error   # counted by kind (092 K4)


# --- 243's review: the baseline every run, EnvironmentAction overlap, unverified cells ------

class _Spec:
    def __init__(self, scenario, parameters=None):
        self.scenario, self.parameters = scenario, parameters or {}


PLAIN = """<?xml version="1.0"?><OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="3" date="2026-11-21T00:00:00" author="t" description="t"/>
  <ParameterDeclarations/><Entities/><Storyboard/></OpenSCENARIO>"""


def test_a_run_without_knobs_still_sends_and_checks_the_baseline(tmp_path):
    knobbed, plain = tmp_path / "k.xosc", tmp_path / "p.xosc"
    knobbed.write_text(SCEN)
    plain.write_text(PLAIN)
    rec = {"simulator": "carla", "weather": {"parameters": {"sun_altitude_angle": 45.0,
                                                            "wetness": 0.0}}}
    ps = {"world": {"knobs": {k: v for k, v in WORLD.items() if k == "illumination"}}}
    ps["world"]["knobs"]["surface"] = {"values": {"dry": {"physics": "none"}}}
    bridge = Bridge()
    a, why = run.apply_knobs(rec, _Spec(knobbed, {"light": "night"}), ps, call=bridge)
    assert a["ok"] and not why and bridge.weather["sun_altitude_angle"] == -30.0
    b, why = run.apply_knobs(rec, _Spec(plain), ps, call=bridge)
    assert b["ok"] and not why and b["knobs"] == {}
    assert bridge.sent[-1] == {"sun_altitude_angle": 45.0, "wetness": 0.0}   # back to the day
    # a world that keeps the night anyway fails the plain run, where the read-back is judged
    stuck = Bridge(drop="sun_altitude_angle")
    b, why = run.apply_knobs(dict(rec, simulator="judged"), _Spec(plain), ps, call=stuck)
    assert not b["ok"] and b["baseline_not_applied"] == ["sun_altitude_angle"] and why
    # on CARLA it is recorded, not judged (issue 171)
    b, why = run.apply_knobs(rec, _Spec(plain), ps, call=Bridge(drop="sun_altitude_angle"))
    assert b["ok"] and not why and b["weather_read_off"] == ["sun_altitude_angle"]
    assert b["weather_read"] == K.WEATHER_UNVERIFIED
    # no knobs declared and none bound: nothing is sent
    assert run.apply_knobs(rec, _Spec(plain), {"world": {}}, call=bridge) == (None, "")


def test_a_weather_knob_and_an_environment_action_setting_weather_are_refused(tmp_path):
    p = tmp_path / "s.xosc"
    p.write_text(SCEN.replace("<Entities/><Storyboard/>", "<Entities/><Storyboard><Init><Actions>"
                              "<GlobalAction><EnvironmentAction><Environment name='e'>"
                              "<TimeOfDay animation='false' dateTime='2026-11-21T07:00:00'/>"
                              "</Environment></EnvironmentAction></GlobalAction></Actions></Init>"
                              "</Storyboard>"))
    ps = {"world": {"knobs": WORLD}}
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(p, {"light": "night", "road": "wet_look"}),
                               ps, call=Bridge())
    assert not blk["ok"] and "EnvironmentAction sets TimeOfDay" in why


def test_an_unverified_surface_is_its_own_cell_in_the_coverage(tmp_path):
    from scensim_sampler import coverage
    rd = tmp_path / "r1"
    rd.mkdir()
    rec = {"cell": {"surface": "wet"}, "category": "c", "values": {}}
    (rd / "sample.json").write_text(json.dumps(rec))
    (rd / "result.json").write_text(json.dumps({
        "verdict": "passed", "knobs": {"ok": True, "knobs": {"surface": {
            "value": "wet", "ok": True, "surface_map": {"sent": "wet", "read": "unverified"}}}}}))
    [(r, o)] = coverage.outcomes_from_runs([tmp_path])
    assert r["cell"] == {"surface": "wet (unverified)"}


def test_world_anchors_are_checked():
    from scensim import world as W
    assert W.anchor_problems({"exit_n": {"kind": "lane", "heading": 1.57, "length": 40},
                              "conflict": {"kind": "point", "x": 1.0, "y": -2.0}}) == []
    bad = W.anchor_problems({"a": {"kind": "ramp", "heading": 1.0},
                             "b": {"kind": "lane", "x": 1.0},
                             "c": {"kind": "lane", "heading": "north"},
                             "d": {"kind": "point"}, "e-f": {"kind": "lane", "heading": 0}})
    text = " ".join(m for _, m in bad)
    for want in ("kind: one of lane, point",
                 "x: a lane anchor has heading, length, speed_limit, lanelet",
                 "a number, not 'north'", "no attributes", "an anchor's name is an identifier"):
        assert want in text, want
    assert W.anchor_problems([1]) and W.anchor_problems("x")
    # a stated lane's lanelet (092 K9b), which a LanePosition binds: an id
    assert W.anchor_problems({"exit_n": {"kind": "lane", "lanelet": 102}}) == []
    assert "a lanelet's id, an integer" in " ".join(
        m for _, m in W.anchor_problems({"exit_n": {"kind": "lane", "lanelet": 1.5}}))


# --- knob profiles (092 K9) -----------------------------------------------------------------

PROFILE_WORLD = {"visibility": {"profile": True, "sets": "fog_visual_range", "range": [50, 1000],
                                "default": 1000}}
PROFILED = """<?xml version="1.0"?><OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="3" date="2026-11-21T00:00:00" author="t" description="t">
    <Properties>
      <Property name="scensim.knob.visibility" value="BINDING"/>
    </Properties></FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="fog_start" parameterType="double" value="10"/>
    <ParameterDeclaration name="vmin" parameterType="double" value="80"/>
  </ParameterDeclarations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/town_street"/></RoadNetwork>
  <Entities/><Storyboard/></OpenSCENARIO>"""


class ProfileBridge(Bridge):
    """Bridge, with set_knob_profiles: it keeps the JSON it is sent."""

    def __init__(self, refuse=None):
        super().__init__()
        self.profiles, self.refuse = [], refuse

    def __call__(self, rec, argv):
        if argv[3] == K.SET_KNOB_PROFILES:
            self.profiles.append(json.loads(yaml.safe_load(argv[-1])["profiles"])["profiles"])
            if self.refuse:
                return (f"response:\nSetKnobProfiles_Response(success=False, "
                        f"message='{self.refuse}')"), ""
            return "response:\nSetKnobProfiles_Response(success=True, message='1')", ""
        return super().__call__(rec, argv)


def _profiled(tmp_path, binding="time: 0 1000; param:fog_start 1000; 20 param:vmin"):
    p = tmp_path / "f.xosc"
    p.write_text(PROFILED.replace("BINDING", binding))
    return p


def test_a_profile_knob_is_declared_with_a_range_and_a_field():
    assert K.problems(PROFILE_WORLD) == []
    bad = K.problems({"a": {"profile": True, "sets": "fog", "range": [5, 1], "default": 9,
                            "values": {}},
                      "b": {"profile": True, "sets": "sun_elevation", "range": [0, 1],
                            "default": 2, "step": 0}})
    text = " ".join(m for _, m in bad)
    for want in ("values: a profile knob has", "one of fog_visual_range", "low below high",
                 "a number in its range", "a positive number"):
        assert want in text, want


def test_a_runs_profiles_go_to_the_bridge_with_the_runs_values(tmp_path):
    ps = {"world": {"knobs": PROFILE_WORLD}}
    b = ProfileBridge()
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(_profiled(tmp_path),
                                                              {"fog_start": 12.0}), ps, call=b)
    assert not why and blk["ok"]
    (p,) = b.profiles[-1]
    assert (p["knob"], p["field"], p["coordinate"]) == ("visibility", "fog_visual_range", "time")
    assert p["points"] == [[0.0, 1000.0], [12.0, 1000.0], [20.0, 80.0]]
    assert p["step"] == pytest.approx(9.5)                 # 1 % of the range
    assert p["min_interval"] == K.PROFILE_MIN_INTERVAL      # a send a second, at most
    assert blk["_profile_plan"][0]["knob"] == "visibility"
    # a run of the same testbench binding none still sends: an empty list
    (tmp_path / "p.xosc").write_text(PLAIN)
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(tmp_path / "p.xosc"), ps, call=b)
    assert not why and b.profiles[-1] == []


def test_profiles_the_world_cannot_take_are_refused_before_the_run(tmp_path):
    ps = {"world": {"knobs": PROFILE_WORLD}}
    cases = (
        ("time: 0 1000; 20 10", "carla", "outside its range [50, 1000]"),
        ("s(exit_n): 0 1000; 20 80", "carla", "no resolved lane exit_n"),
        ("time: 0 1000; 20 80", "nowhere", "cannot apply and read back"),
    )
    for binding, sim, why_want in cases:
        blk, why = run.apply_knobs({"simulator": sim}, _Spec(_profiled(tmp_path, binding)), ps,
                                   call=ProfileBridge(), project=tmp_path)
        assert why_want in why and not blk["ok"], (binding, why)
    # Isaac has no cloud read-back
    clouds = {"overcast": {"profile": True, "sets": "cloud_cover_oktas", "range": [0, 8]}}
    p = _profiled(tmp_path, "time: 0 0; 20 8").read_text().replace("visibility", "overcast")
    (tmp_path / "c.xosc").write_text(p)
    blk, why = run.apply_knobs({"simulator": "isaac"}, _Spec(tmp_path / "c.xosc"),
                               {"world": {"knobs": clouds}}, call=ProfileBridge())
    assert "carla only" in why
    # a fixed binding on a profile knob, and a bridge that refuses
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(_profiled(tmp_path, "param:vmin")), ps,
                               call=ProfileBridge())
    assert "bound to a profile" in why
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(_profiled(tmp_path)), ps,
                               call=ProfileBridge(refuse="no ENVIRONMENT_APPLIED"))
    assert "set_knob_profiles refused" in why and "no ENVIRONMENT_APPLIED" in why


def test_a_profile_and_an_environment_action_on_the_same_part_are_refused(tmp_path):
    p = _profiled(tmp_path)
    p.write_text(p.read_text().replace("<Storyboard/>", "<Storyboard><Init><Actions>"
                 "<GlobalAction><EnvironmentAction><Environment name='e'><Weather>"
                 "<Fog visualRange='100'/></Weather></Environment></EnvironmentAction>"
                 "</GlobalAction></Actions></Init></Storyboard>"))
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(p), {"world": {"knobs": PROFILE_WORLD}},
                               call=ProfileBridge())
    assert "EnvironmentAction sets Fog too" in why


def test_a_lane_profile_carries_the_lanes_centreline(tmp_path):
    from scensim_sampler import anchors as A
    md = tmp_path / "assets" / "maps" / "town_street"
    md.mkdir(parents=True)
    (md / "lanelet2_map.osm").write_text("<osm/>")
    lane = {"kind": "lane", "lanelets": [{"id": 7, "from_s": 0.0, "to_s": 30.0}], "length": 30.0,
            "speed_limit": 13.9, "start_x": 0.0, "start_y": 0.0, "end_x": 30.0, "end_y": 0.0,
            "heading_s": [0.0, 30.0], "heading": [0.0, 0.0], "heading_max_error": 0.0,
            "x": [0.0, 30.0], "y": [0.0, 0.0]}
    doc = {"format": A.FORMAT, "version": A.VERSION, "centerline": A.LINE, "map": "town_street",
           "map_sha256": A.map_digest(md), "anchors": {"exit_n": lane}}
    (md / A.RESOLVED).write_text(json.dumps(doc))
    b = ProfileBridge()
    blk, why = run.apply_knobs({"simulator": "carla"},
                               _Spec(_profiled(tmp_path, "s(exit_n): 0 1000; 20 80")),
                               {"world": {"knobs": PROFILE_WORLD}}, call=b, project=tmp_path)
    assert not why, why
    c = b.profiles[-1][0]["coordinate"]
    assert (c["lane"], c["s"], c["x"], c["y"]) == ("exit_n", [0.0, 30.0], [0.0, 30.0], [0.0, 0.0])
    # resolved before the centreline was added: refused, naming the fix
    del lane["x"], lane["y"]
    (md / A.RESOLVED).write_text(json.dumps(doc))
    blk, why = run.apply_knobs({"simulator": "carla"},
                               _Spec(_profiled(tmp_path, "s(exit_n): 0 1000; 20 80")),
                               {"world": {"knobs": PROFILE_WORLD}}, call=ProfileBridge(),
                               project=tmp_path)
    assert "without the lane's centreline" in why


def test_the_summary_reads_the_trace_and_judges_the_read_back():
    class L:
        def __init__(self, f, c, a, s):
            self.knob, self.frame, self.commanded, self.applied, self.sent = "visibility", f, c, a, s
    plan = [{"knob": "visibility", "field": "fog_visual_range", "step": 9.5, "min_interval": 1.0,
             "coordinate": "time", "points": [[0, 1000], [20, 80]]}]
    # the first read-back is the world's weather before (not judged); a later one may show the
    # send before it (lagged: CARLA applies at its next tick)
    good = [L(1, 1000.0, 950.0, True), L(2, 995.0, 1000.0, False), L(3, 990.0, 990.0004, True),
            L(4, 980.0, 990.0, True)]
    s = K.profile_summary(PROFILE_WORLD, plan, good)["visibility"]
    assert (s["frames"], s["sent"], s["unread"], s["lagged"], s["ok"]) == (4, 3, 0, 1, True)
    assert s["max_deviation"] == pytest.approx(0.0004)
    assert s["max_lag"] == pytest.approx(10.0)      # frame 4: 980 commanded, 990 shown
    assert (s["first_read_back"], s["commanded"], s["min_interval"]) == (950.0, [980.0, 1000.0],
                                                                         1.0)
    off = good + [L(5, 970.0, 900.0, True)]
    s = K.profile_summary(PROFILE_WORLD, plan, off)["visibility"]
    assert not s["ok"] and s["off_frames"] == [5]
    unread = [L(1, 1000.0, None, True)]
    assert not K.profile_summary(PROFILE_WORLD, plan, unread)["visibility"]["ok"]
    assert not K.profile_summary(PROFILE_WORLD, plan, [])["visibility"]["ok"]


def test_a_ramp_the_world_trails_by_much_warns_naming_the_interval_that_fits():
    world = {"visibility": {"profile": True, "sets": "fog_visual_range", "range": [50, 1000],
                            "default": 1000},
             "quick": {"profile": True, "sets": "fog_visual_range", "range": [50, 1000],
                       "default": 1000, "min_interval": 0.25}}
    ramp = ("time", None, [(0.0, 1000.0), (60.0, 50.0)])     # 15.8 m/s
    notes = K.lag_notes(world, {"visibility": ramp})
    assert len(notes) == 1 and "knob visibility" in notes[0]
    assert "by up to 31.7" in notes[0] and "min_interval: 0.39" in notes[0]
    # 2 x 0.25 x 15.8 = 7.9 m, within 25 % of 50 m
    assert K.lag_notes(world, {"quick": ramp}) == []
    # a held value and a short segment (its change bounds the lag) do not warn
    assert K.lag_notes(world, {"visibility": ("time", None, [(0.0, 1000.0), (10.0, 1000.0)])}) == []
    assert K.lag_notes(world, {"visibility": ("time", None, [(0.0, 100.0), (0.1, 90.0)])}) == []
    # along a lane: per metre times the lane's speed; without a speed it is not judged
    lane = ("s", "route_n", [(0.0, 1000.0), (100.0, 50.0)])  # 9.5 per m
    assert K.lag_notes(world, {"visibility": lane}) == []
    n = K.lag_notes(world, {"visibility": lane}, {"route_n": 10.0})
    assert len(n) == 1 and "at 10 m/s" in n[0] and "0 -> 100 m" in n[0]


# --- the portable environment form (092 K9e) ------------------------------------------------

PI3 = 1.0471975511965976   # 60 deg: the environment's angles are in radians
ENV_WORLD = {"illumination": {"values": {"day": {"environment": {"sun_elevation": PI3}},
                                         "dusk": {"environment": {"sun_elevation": 0.09,
                                                                  "sun_azimuth": 1.2}}},
                              "default": "day"}}
LIT = SCEN.replace('<Property name="scensim.knob.surface" value="param:road"/>', "")


def _lit(tmp_path, extra=""):
    p = tmp_path / "lit.xosc"
    p.write_text(LIT.replace("<Storyboard/>", extra or "<Storyboard/>"))
    return p


def test_k9e_an_environment_value_is_declared_by_field_and_runs_on_both_targets():
    assert K.problems(ENV_WORLD) == []
    assert K.problems(ENV_WORLD, simulator="carla") == []
    assert K.problems(ENV_WORLD, simulator="isaac") == []
    bad = {"a": {"values": {"x": {"environment": {"sun_height": 1}}}},
           "b": {"values": {"x": {"environment": {"sun_elevation": "high"}}}},
           "c": {"values": {"x": {"environment": [60]}}}}
    text = " ".join(m for _, m in K.problems(bad))
    assert "sun_height is not one of fog_visual_range" in text
    assert "is {field: number}" in text
    # Isaac has no cloud state to read back, as for a profile
    oktas = {"sky": {"values": {"grey": {"environment": {"cloud_cover_oktas": 6}}}}}
    assert K.problems(oktas, simulator="carla") == []
    (w, m), = K.problems(oktas, simulator="isaac")
    assert w == "world.knobs.sky.values.grey" and "cloud_cover_oktas" in m and "carla" in m


def test_k9e_one_quantity_in_one_form_per_value():
    both = {"illumination": {"values": {"day": {"environment": {"sun_elevation": PI3},
                                                "weather": {"sun_altitude_angle": 60}}}}}
    (w, m), = K.problems(both)
    assert w == "world.knobs.illumination.values.day"
    assert m == ("knob illumination=day: environment.sun_elevation and "
                 "weather.sun_altitude_angle set the same quantity: one value sets it in one "
                 "form (environment: on every target, weather: CARLA only)")
    with pytest.raises(K.KnobError, match="set the same quantity"):
        K.plan(both, {"illumination": "day"}, "carla")
    # different quantities in the two forms are fine on CARLA
    mixed = {"i": {"values": {"d": {"environment": {"sun_elevation": PI3},
                                    "weather": {"street_lights": 100}}}}}
    assert K.problems(mixed, simulator="carla") == []
    fog = {"f": {"values": {"v": {"environment": {"fog_visual_range": 200},
                                  "weather": {"fog_density": 40}}}}}
    assert "weather.fog_density" in K.problems(fog)[0][1]


def test_k9e_an_environment_value_is_a_constant_profile_through_the_bridge(tmp_path):
    for sim in ("carla", "isaac"):
        b = ProfileBridge()
        blk, why = run.apply_knobs({"simulator": sim}, _Spec(_lit(tmp_path), {"light": "dusk"}),
                                   {"world": {"knobs": ENV_WORLD}}, call=b)
        assert not why and blk["ok"], (sim, why)
        assert b.sent == []                      # nothing through set_weather
        got = sorted((p["knob"], p["field"], p["coordinate"], p["points"]) for p in b.profiles[-1])
        assert got == [("illumination.sun_azimuth", "sun_azimuth", "time", [[0.0, 1.2]]),
                       ("illumination.sun_elevation", "sun_elevation", "time", [[0.0, 0.09]])]
        assert all(p.get("static") for p in blk["_profile_plan"])
        assert blk["knobs"]["illumination"]["value"] == "dusk"


def test_k9e_a_constant_profile_is_judged_on_every_frame_after_its_send():
    class L:
        def __init__(self, f, a, s):
            self.knob, self.frame, self.commanded, self.applied, self.sent = (
                "illumination.sun_elevation", f, PI3, a, s)
    plan = [{"knob": "illumination.sun_elevation", "field": "sun_elevation", "step": 1e-3,
             "min_interval": 1.0, "coordinate": "time", "points": [[0.0, PI3]],
             "static": True}]
    # issue 171: the bridge sends a constant twice (frames 1 and 2); the first read-back may
    # predate the world's tick (the 20 deg boot sun Initialize put back) and is not judged
    good = [L(1, 0.3491, True), L(2, PI3, True), L(3, PI3 + 0.0004, False)]
    s = K.profile_summary(ENV_WORLD, plan, good)["illumination.sun_elevation"]
    assert s["ok"] and s["static"] and s["sent"] == 2 and s["read_back"] == PI3 + 0.0004
    assert (s["first_read_back"], s["judged"]) == (0.3491, 2)
    assert s["tolerance"] == pytest.approx(1e-3 + 1e-4 * PI3)
    off = good + [L(4, PI3 - 0.01, False)]
    s = K.profile_summary(ENV_WORLD, plan, off)["illumination.sun_elevation"]
    assert not s["ok"] and s["off_frames"] == [4]
    # the stale first read-back carried on, as K9f-b's none-case ran before the fix: not ok
    stale = [L(1, 0.3491, True), L(2, 0.3491, True), L(3, 0.3491, False)]
    assert not K.profile_summary(ENV_WORLD, plan, stale)["illumination.sun_elevation"]["ok"]
    # read back only after its first send (no repeat), never read back, or no frame at all
    once = K.profile_summary(ENV_WORLD, plan, [L(1, PI3, True), L(2, PI3, False)])[
        "illumination.sun_elevation"]
    assert not once["ok"] and once["why"] == "unread after its send: no second send's read-back"
    assert not K.profile_summary(ENV_WORLD, plan, [L(1, 0.8, True), L(2, None, True)])[
        "illumination.sun_elevation"]["ok"]
    assert not K.profile_summary(ENV_WORLD, plan, [L(1, 0.8, True)])[
        "illumination.sun_elevation"]["ok"]


def test_k9e_two_writers_of_one_field_are_refused(tmp_path):
    sun = ("<Storyboard><Init><Actions><GlobalAction><EnvironmentAction><Environment name='e'>"
           "<Weather><Sun azimuth='0' elevation='1' intensity='1'/></Weather></Environment>"
           "</EnvironmentAction></GlobalAction></Actions></Init></Storyboard>")
    blk, why = run.apply_knobs({"simulator": "isaac"}, _Spec(_lit(tmp_path, sun)),
                               {"world": {"knobs": ENV_WORLD}}, call=ProfileBridge())
    assert "EnvironmentAction sets Sun too" in why and not blk["ok"]
    # a profile knob on the same field
    world = dict(ENV_WORLD, sunrise={"profile": True, "sets": "sun_elevation", "range": [-0.2, 1.5]})
    p = _lit(tmp_path)
    p.write_text(p.read_text().replace(
        "</Properties>", '<Property name="scensim.knob.sunrise" value="time: 0 0; 20 0.5"/>'
                         "</Properties>"))
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(p), {"world": {"knobs": world}},
                               call=ProfileBridge())
    assert "sun_elevation" in why and "two writers" in why


def test_k9e_a_fields_read_back_lands_in_its_knobs_entry_and_needs_the_gap_trace(tmp_path):
    block = {"ok": True, "knobs": {"illumination": {"value": "day", "applied": {}, "ok": True}}}
    summary = {"illumination.sun_elevation": {"static": True, "sets": "sun_elevation",
                                              "read_back": PI3, "ok": True},
               "visibility": {"sets": "fog_visual_range", "ok": True}}
    K.merge_static(block, summary)
    assert block["knobs"]["illumination"] == {"value": "day", "applied": {"sun_elevation": PI3},
                                              "ok": True}
    summary["illumination.sun_elevation"].update(read_back=PI3 - 0.01, ok=False)
    K.merge_static(block, summary)
    assert block["knobs"]["illumination"]["ok"] is False
    blk, why = run.apply_knobs({"simulator": "isaac"}, _Spec(_lit(tmp_path)),
                               {"world": {"knobs": ENV_WORLD}, "logging": {"gap_trace": False}},
                               call=ProfileBridge())
    assert "environment: values are read back from the gap trace" in why


REPO = Path(__file__).resolve().parents[3]
CS3 = REPO / "scenarios" / "projects"


@pytest.mark.skipif(not (CS3 / "k9_cs3_isaac" / "testbench.yaml").is_file(),
                    reason="the repository's scenarios/projects is not beside this package")
def test_k9e_cs3_binds_the_same_on_carla_and_isaac(tmp_path):
    """092 K9e step 1: k9_cs3 and k9_cs3_isaac, the same scenario byte for byte, give the same
    spec the same bound values (barrier_lane, light, the pilot's map) and the same knob plan
    (one constant profile, illumination.sun_elevation at 60) on both simulators. The map is a
    stand-in with west_street resolved as Town01's (lanelet 6583, 224.22 m)."""
    import shutil
    from scensim_sampler import anchors as A
    scen = (CS3 / "k9_cs3" / "scenarios" / "cs3_stale_map.xosc").read_bytes()
    assert scen == (CS3 / "k9_cs3_isaac" / "scenarios" / "cs3_stale_map.xosc").read_bytes()
    got = {}
    for name in ("k9_cs3", "k9_cs3_isaac"):
        d = tmp_path / name
        (d / "scenarios").mkdir(parents=True)
        shutil.copy(CS3 / name / "testbench.yaml", d / "testbench.yaml")
        sc = d / "scenarios" / "cs3_stale_map.xosc"
        sc.write_bytes(scen)
        md = d / "assets" / "maps" / "Town01"
        md.mkdir(parents=True)
        (md / "lanelet2_map.osm").write_text("<osm town01/>")
        lane = {"kind": "lane", "lanelets": [{"id": 6583, "from_s": 0.0, "to_s": 224.22}],
                "length": 224.22, "speed_limit": 11.17, "start_x": 325.64, "start_y": -129.52,
                "end_x": 101.42, "end_y": -129.41, "heading_s": [0.0, 224.22],
                "heading": [3.1412, 3.1412], "heading_max_error": 0.0}
        (md / A.RESOLVED).write_text(json.dumps(
            {"format": A.FORMAT, "version": A.VERSION, "centerline": A.LINE, "map": "Town01",
             "map_sha256": A.map_digest(md), "anchors": {"west_street": lane}}))
        settings = yaml.safe_load((d / "testbench.yaml").read_text())
        specs, _ = run.expand(sc, d, params={"pm": ["current", "works"]})
        out = []
        for s in specs:
            b = ProfileBridge()
            blk, why = run.apply_knobs({"simulator": settings["simulator"]}, s, settings, call=b)
            assert not why and blk["ok"], (name, why)
            out.append((s.parameters["pm"], s.parameters["barrier_lane"],
                        {k: v["value"] for k, v in s.anchors.items()},
                        [(p["knob"], p["field"], p["points"]) for p in b.profiles[-1]], b.sent))
        got[settings["simulator"]] = out
    assert got["carla"] == got["isaac"]
    assert got["isaac"] == [
        (pm, "6583", {"barrier_lane": "6583"},
         [("illumination.sun_elevation", "sun_elevation", [[0.0, PI3]])], [])
        for pm in ("current", "works")]


def test_k9e_an_environment_field_out_of_its_range_is_refused_naming_unit_and_conversion(tmp_path):
    """092 K9e: the environment's angles are radians. 60 for sun_elevation (meant as degrees, the
    value both K9e testbenches first carried) is refused in check and run, with the unit and
    the conversion; so is a profile knob's range beyond the field's."""
    deg = {"illumination": {"values": {"day": {"environment": {"sun_elevation": 60}}}}}
    (w, m), = K.problems(deg)
    assert w == "world.knobs.illumination.values.day.environment.sun_elevation"
    assert m == ("60 is outside sun_elevation's range [-1.5708, 1.5708] rad "
                 "(60 deg is 1.0472 rad)")
    with pytest.raises(K.KnobError, match=r"60 deg is 1\.0472 rad"):
        K.plan(deg, {"illumination": "day"}, "isaac")
    for field, bad, want in (("sun_azimuth", 6.3, "[0, 6.2832) rad"),
                             ("fog_visual_range", 0, "above 0 m"),
                             ("precipitation_intensity", -1, "0 or more mm/h"),
                             ("cloud_cover_oktas", 9, "[0, 8] oktas")):
        msgs = [m for _, m in K.problems({"k": {"values": {"v": {"environment": {field: bad}}}}})]
        assert len(msgs) == 1 and want in msgs[0], (field, msgs)
    prof = {"sunrise": {"profile": True, "sets": "sun_elevation", "range": [-10, 90]}}
    assert any("sun_elevation's range [-1.5708, 1.5708] rad" in m for _, m in K.problems(prof))
    # in range: accepted on both targets
    assert K.problems(ENV_WORLD, simulator="isaac") == []


ROAD = ("<Storyboard><Init><Actions><GlobalAction><EnvironmentAction><Environment name='e'>"
        "<RoadCondition frictionScaleFactor='1.0' wetness='dry'/></Environment>"
        "</EnvironmentAction></GlobalAction></Actions></Init></Storyboard>")


def test_k9e_a_weather_knob_writing_the_wet_look_and_a_road_condition_are_two_writers(tmp_path):
    """086 C7 (4aeceff): on CARLA a scenario's road condition owns the road's wet look (weather
    wetness and precipitation_deposits) until Initialize, a dry one too. A weather: knob naming
    either, in a scenario with any RoadCondition, is refused in the run and the check; without
    one, the knob's look stands. A profile cannot write them (not an environment field)."""
    from scensim import project
    world = {"surface": {"values": {"dry": {"weather": {"wetness": 0}, "physics": "none"},
                                    "wet_look": {"weather": {"wetness": 80,
                                                             "precipitation_deposits": 40},
                                                 "physics": "none"}}}}
    scen = SCEN.replace('<Property name="scensim.knob.illumination" value="param:light"/>', "")
    plain = tmp_path / "plain.xosc"
    plain.write_text(scen)
    blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(plain, {"road": "wet_look"}),
                               {"world": {"knobs": world}}, call=Bridge())
    assert not why and blk["ok"]
    road = tmp_path / "road.xosc"
    road.write_text(scen.replace("<Storyboard/>", ROAD))
    for value in ("wet_look", "dry"):
        blk, why = run.apply_knobs({"simulator": "carla"}, _Spec(road, {"road": value}),
                                   {"world": {"knobs": world}}, call=Bridge())
        assert not blk["ok"] and "RoadCondition" in why and "wetness" in why, (value, why)
        assert "the road condition owns the wet look (086 C7)" in why
    assert "wetness" not in K.PROFILE_FIELDS and "precipitation_deposits" not in K.PROFILE_FIELDS
    # the check, by scenario
    d = tmp_path / "proj"
    (d / "scenarios").mkdir(parents=True)
    (d / "testbench.yaml").write_text(yaml.safe_dump({"simulator": "carla",
                                                      "world": {"knobs": world}}))
    (d / "scenarios" / "road.xosc").write_text(road.read_text())
    (d / "scenarios" / "plain.xosc").write_text(scen)
    found = project.wet_look_problems(d, yaml.safe_load((d / "testbench.yaml").read_text()))
    assert [f.file for f in found] == ["scenarios/road.xosc"]
    assert "knob surface" in found[0].what and "two writers" in found[0].what
    assert found[0].refused


def test_issue_161_no_knob_can_ask_for_9_oktas_or_judge_isaac_clouds():
    """Issue 161 (133, 2026-11-25): why no cloud read-back of 9 oktas reaches judging, pinned.
    The protocol takes 9 (the sky cannot be seen) and CARLA shows it as 8; Isaac reads no clouds
    back. A knob cannot send 9, cannot share cloud cover with the scenario's Weather element,
    and is refused on Isaac. Changing any of these reopens the knobs follow-up in 161's doc:
    judge CARLA's 9 as shown 8, and keep Isaac's clouds unjudged."""
    # (b) 9 is refused, as a static value and as a profile's range
    static = {"sky": {"values": {"blind": {"environment": {"cloud_cover_oktas": 9}}}}}
    (_, m), = K.problems(static)
    assert "[0, 8] oktas" in m
    prof = {"overcast": {"profile": True, "sets": "cloud_cover_oktas", "range": [0, 9]}}
    assert any("[0, 8] oktas" in m for _, m in K.problems(prof))
    # (b) and the scenario's own Weather element: two writers of cloud cover are refused
    with pytest.raises(K.KnobError, match="two writers"):
        K.static_profiles({"sky": {"cloud_cover_oktas": 6}}, ("Weather",))
    # (c) no cloud knob on Isaac, in either form
    assert K.PROFILE_FIELDS["cloud_cover_oktas"] == ("carla",)
    grey = {"sky": {"values": {"grey": {"environment": {"cloud_cover_oktas": 6}}}}}
    assert K.problems(grey, simulator="carla") == []
    (_, m), = K.problems(grey, simulator="isaac")
    assert "cloud_cover_oktas" in m and "carla" in m


def test_issue_161_knobs_stay_at_8_oktas_by_design():
    """Issue 161's follow-up, decided 2026-11-26 (133): 9 oktas is WMO's "sky obscured" (code
    table 2700), not a cloud amount, so knobs keep [0, 8]; the refusal says why, and a
    scenario's own Weather may still set nineOktas (unjudged). The bridge's clamp to [0, 8] is a
    backstop behind these refusals (profiles.rs pins that it never fires on what passes)."""
    static = {"sky": {"values": {"blind": {"environment": {"cloud_cover_oktas": 9}}}}}
    (_, m), = K.problems(static)
    assert m == ("9 is outside cloud_cover_oktas's range [0, 8] oktas (9, sky obscured, is "
                 "not an amount: a scenario's Weather may set it)")
    # a profile's breakpoint past its knob's [0, 8] range is refused before the bridge sees it
    world = {"overcast": {"profile": True, "sets": "cloud_cover_oktas", "range": [0, 8]}}
    assert K.problems(world) == []
    ok = K.profile_plan(world, {"overcast": ("time", None, [(0, 0), (10, 8)])}, "carla")
    assert ok[0]["points"] == [[0, 0], [10, 8]]
    with pytest.raises(K.KnobError, match=r"value 8\.5 is outside its range \[0, 8\]"):
        K.profile_plan(world, {"overcast": ("time", None, [(0, 0), (10, 8.5)])}, "carla")
    # a scenario whose Weather sets nineOktas, with no cloud knob: nothing refuses it
    fog = {"visibility": {"profile": True, "sets": "fog_visual_range", "range": [50, 1000]}}
    assert K.profile_plan(fog, {"visibility": ("time", None, [(0, 1000), (20, 80)])}, "carla",
                          environment=("Weather",))
    assert K.static_profiles({"haze": {"fog_visual_range": 200}}, ("Weather",))
