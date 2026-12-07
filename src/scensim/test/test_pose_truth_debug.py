"""Issue 202 (the user's ruling, through 133): no pilot drives on the car's true pose in a run
unless the run is declared a debug run. A simple pilot's `pose_source: truth_debug` (its
args, or its config file) is refused by default; the testbench's `purpose: debug` is the one
opt-in, and such a run's result says so (debug option `pilot_truth_pose`, `pose_source`)."""
import pytest

from scensim import project, results, run, stack
from scensim.results import ResultError, RunResult

CTX = {"seed": 0, "scenario_domain": 7}
TB = ("simulator: carla\nassets: []\n{purpose}pilots:\n  ego: {{kind: simple, "
      "vehicle: tesla_model3, args: {args}}}\n")


def _project(host, args="{}", purpose=None, config=None):
    from test_project import make
    d = make(host["tmp"], TB.format(purpose=f"purpose: {purpose}\n" if purpose else "",
                                    args=args))
    if config is not None:
        (d / "pilots").mkdir()
        (d / "pilots" / "p.yaml").write_text(config)
    return d


def _bound(d):
    from scensim import config
    spec = dict(config.project_settings(d)["pilots"]["ego"])
    return stack.Bound("ego", "ego", spec, 2)


@pytest.mark.parametrize("args,config", [
    ("{pose_source: truth_debug}", None),
    ("{config: pilots/p.yaml}", "pose_source: truth_debug\n"),
])
def test_a_truth_pose_pilot_is_refused_outside_a_debug_testbench(host, args, config):
    d = _project(host, args, config=config)
    assert project.pose_truth_debug(_bound(d).spec, d)
    with pytest.raises(stack.StackRefused) as e:
        stack.pilot_entry(_bound(d), d, CTX)
    assert str(e.value) == (
        "pilots.ego (ego): pose_source truth_debug drives on the car's true pose (a debug "
        "pilot); a run refuses it unless the testbench says purpose: debug (issue 202)")


@pytest.mark.parametrize("args,config", [
    ("{}", None), ("{pose_source: sensors}", None),
    ("{config: pilots/p.yaml}", "max_speed_kmh: 20\n"),
])
def test_a_pilot_on_its_sensors_starts_anywhere(host, args, config):
    d = _project(host, args, config=config)
    assert not project.pose_truth_debug(_bound(d).spec, d)
    stack.pilot_entry(_bound(d), d, CTX)


def test_a_debug_testbench_lets_it_start_and_marks_it(host):
    d = _project(host, "{pose_source: truth_debug}", purpose="debug")
    entry = stack.pilot_entry(_bound(d), d, CTX)
    assert entry["args"]["pose_source"] == "truth_debug"
    pilots = [{"entity": "ego", "spec": _bound(d).spec}]
    assert run.debug_options(pilots, d) == ["pilot_truth_pose"]
    assert run.pose_sources(pilots, d) == {"ego": "truth_debug"}


def test_pose_sources_name_every_simple_pilot(host):
    d = _project(host)
    pilots = [{"entity": "ego", "spec": _bound(d).spec},
              {"entity": "npc", "spec": {"kind": "autoware"}}]
    assert run.pose_sources(pilots, d) == {"ego": "sensors"}
    assert run.debug_options(pilots, d) == []


@pytest.mark.parametrize("purpose,ok", [("debug", True), ("evaluation", True),
                                        ("demo", False)])
def test_purpose_is_evaluation_or_debug(host, purpose, ok):
    from test_project import scenario_checks
    found = [f for f in scenario_checks(_project(host, purpose=purpose)) if "purpose" in f.what]
    assert (found == []) == ok, found
    if not ok:
        assert found[0].what == "purpose demo: evaluation (the default) or debug"


def test_the_check_names_a_truth_pose_pilot(host):
    from test_project import scenario_checks
    refused = [f for f in scenario_checks(_project(host, "{pose_source: truth_debug}"))
               if "pose_source truth_debug" in f.what]
    assert refused and not refused[0].note
    noted = [f for f in scenario_checks(_project(host, "{pose_source: truth_debug}",
                                                 purpose="debug"))
             if "pose_source truth_debug" in f.what]
    assert noted and noted[0].note


def test_the_result_carries_the_mark_and_the_pose_sources():
    r = RunResult("r", "passed", debug=["pilot_truth_pose"],
                  pose_source={"ego": "truth_debug"})
    assert RunResult.from_json(r.to_json()) == r
    assert "pose_source" not in RunResult("r", "passed").to_dict()
    with pytest.raises(ResultError):
        RunResult("r", "passed", pose_source={"ego": "odom"}).to_json()
    assert "pilot_truth_pose" in results.DEBUG_OPTIONS


# --- 133 (c): any pilot declaring ground_truth among its inputs, the same rule ---------------

TB_LAUNCH = ("simulator: carla\nassets: []\n{purpose}pilots:\n  ego: {{kind: launch, "
             "launch: \"scensim_launch simple.launch.py\", agent: own, vehicle: tesla_model3, "
             "inputs: [map, ground_truth]}}\n")


def _launch_project(host, purpose=None):
    from test_project import make
    return make(host["tmp"], TB_LAUNCH.format(
        purpose=f"purpose: {purpose}\n" if purpose else ""))


def test_a_pilot_declaring_ground_truth_is_refused_outside_a_debug_testbench(host):
    d = _launch_project(host)
    assert project.pilot_truth(_bound(d).spec, d)
    with pytest.raises(stack.StackRefused) as e:
        stack.pilot_entry(_bound(d), d, CTX)
    assert str(e.value) == (
        "pilots.ego (ego): inputs [ground_truth] gives the pilot the car's true pose (a debug "
        "pilot); a run refuses it unless the testbench says purpose: debug (issue 202)")
    from test_project import scenario_checks
    assert [f for f in scenario_checks(d) if "inputs [ground_truth]" in f.what and not f.note]


def test_in_a_debug_testbench_it_starts_marked(host):
    d = _launch_project(host, purpose="debug")
    stack.pilot_entry(_bound(d), d, CTX)
    pilots = [{"entity": "ego", "spec": _bound(d).spec}]
    assert run.debug_options(pilots, d) == ["pilot_truth_pose"]
    assert run.pose_sources(pilots, d) == {}   # not a simple pilot: no pose_source of its own


# --- issue 229 (the user's ruling, through 133): carla_basic drives on CARLA's true state ------

TB_BASIC = ("simulator: carla\nassets: []\n{purpose}pilots:\n  ego: {{kind: carla_basic, "
            "vehicle: tesla_model3{inputs}}}\n")


def _basic_project(host, purpose=None, inputs=""):
    from test_project import make
    return make(host["tmp"], TB_BASIC.format(
        purpose=f"purpose: {purpose}\n" if purpose else "", inputs=inputs))


@pytest.mark.parametrize("spec,want", [
    ({"kind": "carla_basic"}, ["ground_truth"]),
    ({"kind": "carla_basic", "inputs": ["map"]}, ["map", "ground_truth"]),
    ({"kind": "carla_basic", "inputs": ["ground_truth"]}, ["ground_truth"]),
    ({"kind": "simple", "inputs": ["map", "sensors"]}, ["map", "sensors"]),
    ({"kind": "autoware"}, []),
    (None, []),
])
def test_a_kinds_inputs_include_what_the_kind_reads(spec, want):
    assert project.pilot_inputs(spec) == want


def test_carla_basic_is_refused_outside_a_debug_testbench(host):
    d = _basic_project(host)
    assert project.pilot_truth(_bound(d).spec, d)
    with pytest.raises(stack.StackRefused) as e:
        stack.pilot_entry(_bound(d), d, CTX)
    assert str(e.value) == (
        "pilots.ego (ego): kind carla_basic drives on CARLA's true state of the car (its inputs "
        "are [ground_truth], issue 229) (a debug pilot); a run refuses it unless the testbench "
        "says purpose: debug (issue 202)")
    from test_project import scenario_checks
    assert [f for f in scenario_checks(d) if "kind carla_basic" in f.what and not f.note]


def test_carla_basic_in_a_debug_testbench_starts_marked(host):
    d = _basic_project(host, purpose="debug")
    stack.pilot_entry(_bound(d), d, CTX)
    pilots = [{"entity": "ego", "spec": _bound(d).spec}]
    assert run.debug_options(pilots, d) == ["pilot_truth_pose"]
    from test_project import scenario_checks
    notes = [f for f in scenario_checks(d) if "kind carla_basic" in f.what]
    assert notes and all(f.note for f in notes)
