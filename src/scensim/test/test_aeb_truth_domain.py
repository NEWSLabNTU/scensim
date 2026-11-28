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
