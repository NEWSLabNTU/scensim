"""092 E1b row 2 (133's rule): the scenario domain, the truth stream's, reaches a pilot only
when it is a simple pilot whose aeb_ttc reads truth_debug (a debug pilot, its runs marked); any
other pilot asking for it is refused, so no evaluation pilot has a path to the truth."""
import pytest

from scensim import stack


def bound(tmp_path, source=None, args=None, kind="simple"):
    spec = {"kind": kind, "vehicle": "tesla_model3", "args": dict(args or {})}
    if source:
        (tmp_path / "pilots").mkdir(exist_ok=True)
        (tmp_path / "pilots" / f"{source}.yaml").write_text(
            f"aeb_ttc: {{source: {source}, target_speed: $ego_speed}}\n")
        spec["args"]["config"] = f"pilots/{source}.yaml"
    return stack.Bound("ego", "ego", spec, 2)


CTX = {"seed": 0, "scenario_domain": 7}


def test_a_truth_debug_pilot_gets_the_scenario_domain(tmp_path):
    e = stack.pilot_entry(bound(tmp_path, "truth_debug"), tmp_path, CTX)
    assert e["args"]["truth_domain"] == "7"


@pytest.mark.parametrize("source", [None, "lidar"])
def test_no_other_simple_pilot_gets_it(tmp_path, source):
    e = stack.pilot_entry(bound(tmp_path, source), tmp_path, CTX)
    assert "truth_domain" not in (e.get("args") or {})


@pytest.mark.parametrize("kind,source", [("simple", "lidar"), ("simple", None),
                                         ("launch", None), ("autoware", None)])
def test_a_pilot_asking_for_it_is_refused(tmp_path, kind, source):
    b = bound(tmp_path, source, args={"truth_domain": 7}, kind=kind)
    with pytest.raises(stack.StackRefused, match="truth_domain"):
        stack.pilot_entry(b, tmp_path, CTX)


def test_even_a_truth_debug_pilot_cannot_name_it_itself(tmp_path):
    b = bound(tmp_path, "truth_debug", args={"truth_domain": 3})
    with pytest.raises(stack.StackRefused, match="truth_domain"):
        stack.pilot_entry(b, tmp_path, CTX)


# --- opt-in, debug only (133's answer 1): refused in a suite, named by testbench check --------

def _project(host, source):
    from test_project import make
    tbt = ("simulator: carla\nassets: []\npilots:\n  ego: {kind: simple, vehicle: tesla_model3, "
           "args: {config: pilots/aeb.yaml}}\n")
    d = make(host["tmp"], tbt)
    (d / "pilots").mkdir()
    (d / "pilots" / "aeb.yaml").write_text(f"aeb_ttc: {{source: {source}, target_speed: 8}}\n")
    (d / "suites").mkdir()
    (d / "suites" / "s.yaml").write_text("scenarios: [../scenarios/drive.xosc]\n")
    return d


def test_a_suite_with_a_truth_debug_pilot_is_refused(host):
    from scensim import run as R
    d = _project(host, "truth_debug")
    with pytest.raises(R.Refused, match="truth_debug"):
        R.expand(d / "suites" / "s.yaml", d)


def test_a_suite_cannot_switch_a_pilot_to_truth_debug_by_its_pilot_args(host):
    from scensim import run as R
    d = _project(host, "lidar")
    (d / "pilots" / "t.yaml").write_text("aeb_ttc: {source: truth_debug, target_speed: 8}\n")
    (d / "suites" / "s.yaml").write_text(
        "scenarios: [../scenarios/drive.xosc]\npilot_args: {ego: {config: pilots/t.yaml}}\n")
    with pytest.raises(R.Refused, match="truth_debug"):
        R.expand(d / "suites" / "s.yaml", d)


def test_a_lidar_suite_and_a_single_truth_debug_run_are_not_refused(host):
    from scensim import run as R
    R.expand(_project(host, "lidar") / "suites" / "s.yaml", host["tmp"] / "proj")
    import shutil
    shutil.rmtree(host["tmp"] / "proj")
    d = _project(host, "truth_debug")
    R.expand(d / "scenarios" / "drive.xosc", d)          # one run: allowed, marked debug


def test_testbench_check_names_a_truth_debug_pilot(host):
    from test_project import scenario_checks
    found = [f for f in scenario_checks(_project(host, "truth_debug")) if "truth_debug" in f.what]
    assert found and not found[0].refused and "debug" in found[0].what


def test_a_suite_in_a_bare_scenario_directory_is_not_checked_and_does_not_fail(tmp_path):
    """a09646c5: a suite beside its scenarios with no testbench file has no testbench pilots to
    refuse; reading the project's settings there raised ConfigError and failed every such suite
    (the gate of fa073391: 4 of test_run.py's suite tests)."""
    from scensim import run as R
    (tmp_path / "s.yaml").write_text("scenarios: [drive.xosc]\n")
    assert not (tmp_path / "testbench.yaml").exists()
    assert R.check_suite_truth_debug(tmp_path / "s.yaml", {"scenarios": ["drive.xosc"]},
                                     tmp_path) is None


def test_the_refusal_still_fires_when_the_testbench_names_truth_debug(host):
    from scensim import run as R
    d = _project(host, "truth_debug")
    with pytest.raises(R.Refused, match="truth_debug"):
        R.check_suite_truth_debug(d / "suites" / "s.yaml", {"scenarios": []}, d)


def test_a_truth_debug_pilot_is_a_note_a_stack_starts_on(host):
    """The note named by testbench check is a note, not a problem: a stack starts on it (the
    K11c truth_debug column's stacks were refused by it, 2026-11-29), its exit code is 0, and it
    prints as a note."""
    from scensim import project, findings
    d = _project(host, "truth_debug")
    notes = [f for f in project.check_project(d, scenarios=False) if "truth_debug" in f.what]
    assert notes and notes[0].note and not notes[0].refused
    assert str(notes[0]).startswith("note: ")
    assert findings.exit_code(notes) == findings.OK
    assert not [f for f in project.check_stack(d) if "truth_debug" in f.what]
