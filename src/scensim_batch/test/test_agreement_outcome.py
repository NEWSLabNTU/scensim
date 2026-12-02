"""Issue 239: agreement compares like with like, component by component. The seats verdict is
SSv2's JUnit and the judges; the batch's outcome is its storyboard. outcome.storyboard compares
the JUnit's scenario testcase (not the judges' `carla_contact`) with the batch's storyboard,
outcome.box_gap the seats run's box_gap judge with the same function on the batch's truth, and
the judges that need the simulator are named seats-only, not compared."""
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim"))
sys.path.insert(0, str(HERE.parents[1] / "scensim" / "test"))
sys.path.insert(0, str(HERE.parents[1] / "scensim_launch" / "scripts"))

import pytest  # noqa: E402

from scensim import judges  # noqa: E402
from scensim_batch import agreement as A  # noqa: E402
from test_truth import END, EP, entity, frame, write  # noqa: E402

PASS_CASE = '<testcase name="k11c" />'
FAIL_CASE = ('<testcase name="k11c"><failure type="SimulationFailure" message="exitFailure"/>'
             '</testcase>')
ERROR_CASE = '<testcase name="k11c"><error type="SimulationError" message="no answer"/></testcase>'
CONTACT_PASS = '<testcase name="carla_contact"><system-out>no contact</system-out></testcase>'
CONTACT_FAIL = ('<testcase name="carla_contact"><failure type="contact" message="hit"/>'
                '</testcase>')


def junit(run, *cases):
    run.mkdir(parents=True, exist_ok=True)
    (run / "junit.xml").write_text(
        '<testsuites><testsuite name="k11c">' + "".join(cases) + "</testsuite></testsuites>")


def ped(index=1):
    return entity("walker", "pedestrian", index, dims=(0.4, 0.5, 1.8), center=(0, 0, 0.9))


def walker_trace(run, walker_x):
    """A run's truth: the ego at 0, the walker at walker_x (2.1: the boxes overlap)."""
    write(run, [EP, entity("ego", "ego", 0), ped(),
                frame(1, {"ego": (0, 0, 0), "walker": (8.0, 0, 0)}),
                frame(2, {"ego": (0, 0, 0), "walker": (walker_x, 0, 0)}), END])


def seats_run(tmp, cases, walker_x=None, verdict="passed", judged=()):
    run = tmp / "seats"
    junit(run, *cases)
    (run / "result.json").write_text(json.dumps({"verdict": verdict}))
    if walker_x is not None:
        walker_trace(run, walker_x)
    for name in judged:
        if name == judges.BOX_GAP:
            judges.box_gap(run)
        else:
            (run / "judges").mkdir(exist_ok=True)
            (run / "judges" / f"{name}.json").write_text(
                json.dumps({"name": name, "verdict": "passed"}))
    return run


def batch_slot(tmp, walker_x):
    """The batch's truth export of one slot (scensim_batch.truth: slot_<k>_ep<e>/truth.jsonl)."""
    src = tmp / "batch_src"
    walker_trace(src, walker_x)
    slot = tmp / "export" / "slot_0_ep0"
    slot.mkdir(parents=True)
    shutil.copy(next((src / "gap_trace").glob("*.jsonl")), slot / "truth.jsonl")
    return slot


def row(seats, batch_outcome, batch_box_gap, frame_base=0):
    """frame_base 0: both sides' traces here number their frames alike."""
    poses = {"ego": [(0, 0, 0)]}
    return A.compare({**seats, "poses": poses, "steps": {}, "frame_base": frame_base},
                     {"poses": poses, "steps": {}, "outcome": batch_outcome,
                      "box_gap": batch_box_gap})["outcome"]


def test_the_seats_storyboard_is_the_scenario_testcase_not_the_judges(tmp_path):
    for cases, want in (((PASS_CASE, CONTACT_FAIL), "passed"), ((FAIL_CASE, CONTACT_PASS), "failed"),
                        ((ERROR_CASE, FAIL_CASE), "error"), ((PASS_CASE,), "passed")):
        junit(tmp_path, *cases)
        assert A.seats_storyboard(tmp_path) == want, cases
    (tmp_path / "junit.xml").unlink()
    assert A.seats_storyboard(tmp_path) is None


def test_the_batch_box_gap_is_the_judges_own_function_on_the_batch_truth(tmp_path):
    seats = seats_run(tmp_path, (PASS_CASE,), walker_x=2.1, judged=(judges.BOX_GAP,))
    got = A.batch_box_gap(batch_slot(tmp_path, 2.1))
    want = json.loads((seats / "judges" / "box_gap.json").read_text())
    assert got == want and got["verdict"] == "failed"
    assert got["closest"]["gap"] == pytest.approx(want["closest"]["gap"])


def test_k11c_s76_agrees_like_with_like(tmp_path):
    """The survey's O1: the seats verdict failed by box_gap, its storyboard passed; the batch's
    storyboard passed and its own box_gap fails at the same contact."""
    run = seats_run(tmp_path, (PASS_CASE, CONTACT_PASS), walker_x=2.1, verdict="failed",
                    judged=(judges.BOX_GAP, judges.CONTACT, "context_log"))
    o = row(A.seats_outcome(run), "passed", A.batch_box_gap(batch_slot(tmp_path, 2.1)))
    assert o["seats_verdict"] == "failed"
    assert o["storyboard"] == {"seats": "passed", "batch": "passed", "agree": True}
    assert o["box_gap"]["seats"] == "failed" and o["box_gap"]["batch"] == "failed"
    assert o["box_gap"]["agree"] is True and o["box_gap"]["entity"] == "walker"
    assert o["box_gap"]["frame_offset"] == 0
    assert o["seats_only"] == {judges.CONTACT: "passed", "carla_contact": "passed",
                               "context_log": "passed"}
    assert o["agree"] is True


def test_a_box_gap_the_batch_does_not_reach_disagrees(tmp_path):
    run = seats_run(tmp_path, (PASS_CASE,), walker_x=2.1, verdict="failed",
                    judged=(judges.BOX_GAP,))
    o = row(A.seats_outcome(run), "passed", A.batch_box_gap(batch_slot(tmp_path, 6.0)))
    assert o["box_gap"]["seats"] == "failed" and o["box_gap"]["batch"] == "passed"
    assert o["box_gap"]["agree"] is False and o["agree"] is False


def test_a_seats_run_without_box_gap_compares_the_storyboard_only(tmp_path):
    run = seats_run(tmp_path, (PASS_CASE,))
    o = row(A.seats_outcome(run), "passed", None)
    assert o["box_gap"] is None and o["agree"] is True
    o = row(A.seats_outcome(run), "failed", None)
    assert o["storyboard"]["agree"] is False and o["agree"] is False


def test_box_gap_with_no_batch_truth_is_not_an_agreement(tmp_path):
    """An engine run exports no truth: the component is named, its agreement unknown."""
    run = seats_run(tmp_path, (PASS_CASE,), walker_x=2.1, judged=(judges.BOX_GAP,))
    o = row(A.seats_outcome(run), "passed", None)
    assert o["box_gap"]["batch"] is None and o["box_gap"]["agree"] is None
    assert o["agree"] is None


def test_a_caller_with_a_bare_outcome_still_compares_it(tmp_path):
    poses = {"ego": [(0, 0, 0)]}
    o = A.compare({"poses": poses, "steps": {}, "outcome": "passed"},
                  {"poses": poses, "steps": {}, "outcome": "passed"})["outcome"]
    assert o["agree"] is True and o["storyboard"]["agree"] is True and o["box_gap"] is None


def test_a_seats_run_without_its_junit_has_an_unknown_storyboard(tmp_path):
    """A bundle that kept result.json but not junit.xml (092-k23's NAS copies): the seats
    storyboard cannot be read, so the component's agreement is unknown, not a disagreement."""
    run = seats_run(tmp_path, (PASS_CASE,))
    (run / "junit.xml").unlink()
    o = row(A.seats_outcome(run), "passed", None)
    assert o["storyboard"] == {"seats": None, "batch": "passed", "agree": None}
    assert o["agree"] is None and o["seats_verdict"] == "passed"


def test_the_frame_offset_is_on_the_batchs_step_numbering(tmp_path):
    """The batch's export numbers its frames from 0 at S; the seats truth's are absolute. Batch
    frame b is seats frame frame_base + b (frame_base = the seats truth's first frame + S), so
    the same instant is offset 0 (platoon_town01 read -20 and -12 before: issue 175's score)."""
    seats = {"storyboard": "passed", "verdict": "passed", "seats_only": {},
             "box_gap": {"verdict": "passed", "closest": {"gap": 2.5991, "entity": "follower",
                                                          "frame": 117}}}
    batch = {"verdict": "passed", "closest": {"gap": 2.5992, "entity": "follower", "frame": 97}}
    assert row(seats, "passed", batch, frame_base=20)["box_gap"]["frame_offset"] == 0
    # base 19: seats frame 117 is the batch's 98, so the batch's closest (97) is a frame early
    assert row(seats, "passed", batch, frame_base=19)["box_gap"]["frame_offset"] == -1
    assert row(seats, "passed", batch, frame_base=None)["box_gap"]["frame_offset"] is None
