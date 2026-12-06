"""The error reason table and its classifier (testing framework step 3, plan task 4;
docs/design/testing-framework.md sections 2.4 and 3): an errored run is `pilot` (a failure of
the pilot under test), `harness` (excluded and replaced) or `unattributed` (a failure)."""
from pathlib import Path

import pytest

from scensim import error_classes as ec

TABLE = Path(ec.__file__).with_name("error_classes.yaml")


@pytest.fixture(scope="module")
def table():
    return ec.load_table(TABLE)


def errored(reason, kind=None, message=None):
    out = {"verdict": "error", "reason": reason}
    out["error"] = None if kind is None else {"kind": kind, "message": message or reason}
    return out


def test_the_table_is_version_2(table):
    """Version 2 (#175): an attachment's exit at stop moved from unattributed to harness."""
    assert table.version == 2 and table.rules


@pytest.mark.parametrize("code", [1, -9, 2])
def test_an_attachments_exit_at_stop_is_harness(table, code):
    """#175: a required attachment (the walker models) that exits non-zero when scensim stops
    it, or is killed at the stop timeout, failed after the scenario ran; the harness, not the
    pilot, so confirm reruns it."""
    r = errored(f"attachment walker (required) exited {code} when stopped "
                f"(see /x/attachments/walker/console.log)", kind="attachment")
    assert ec.classify(r, table, ego="ego") == "harness"


def test_an_attachment_that_ends_before_the_run_is_still_unattributed(table):
    """Only the exit at stop is reclassed: an attachment that died mid-run may have changed
    what the run measured."""
    r = errored("attachment walker (required) ended before the run did (exit 1; see /x)",
                kind="attachment")
    assert ec.classify(r, table, ego="ego") == "unattributed"


def test_unknown_reason_unattributed(table):
    assert ec.classify(errored("something new"), table, ego="ego") == "unattributed"


def test_npc_pilot_error_is_harness(table):
    """Review focus 1: results.py marks any "pilot <entity>" message kind pilot; only the pilot
    under test, the ego, is charged."""
    npc = errored("pilot lead is not coming up: its node /carla_basic_lead crashed 12 times",
                  kind="pilot")
    assert ec.classify(npc, table, ego="ego") == "harness"
    ego = errored("pilot ego: its reset failed: localization stayed INITIALIZING 60 s",
                  kind="pilot")
    assert ec.classify(ego, table, ego="ego") == "pilot"


def test_a_pilot_message_without_an_error_block_is_read_from_the_reason(table):
    """Runs before the error block (error null) carry the message in `reason` alone."""
    assert ec.classify(errored("pilot lead is not coming up: crashed"), table, ego="ego") \
        == "harness"
    assert ec.classify(errored("pilot ego: node x exited"), table, ego="ego") == "pilot"


def test_the_ego_is_whichever_entity_is_under_test(table):
    r = errored("pilot hero: its reset failed", kind="pilot")
    assert ec.classify(r, table, ego="hero") == "pilot"
    assert ec.classify(r, table, ego="ego") == "harness"


def test_passed_run_none(table):
    assert ec.classify({"verdict": "passed", "reason": "", "error": None}, table,
                       ego="ego") is None
    assert ec.classify({"verdict": "failed", "reason": "collision"}, table, ego="ego") is None


def test_first_rule_wins_on_reason_then_message(tmp_path):
    p = tmp_path / "t.yaml"
    p.write_text("version: 2\nrules:\n"
                 "  - {match: 'frame', class: harness}\n"
                 "  - {match: 'failed', class: pilot}\n")
    t = ec.load_table(p)
    assert ec.classify(errored("a failed frame"), t, ego="ego") == "harness"
    assert ec.classify(errored("x", kind="stack", message="it failed"), t, ego="ego") == "pilot"


@pytest.mark.parametrize("text, why", [
    ("rules: []\n", "version"),
    ("version: 1\nrules: []\n", "version 1"),
    ("version: 2\nrules:\n  - {match: 'x', class: ego}\n", "class 'ego'"),
    ("version: 2\nrules:\n  - {match: '(', class: pilot}\n", "regex"),
    ("version: 2\nrules:\n  - {class: pilot}\n", "match"),
])
def test_a_bad_table_is_refused_by_name(tmp_path, text, why):
    p = tmp_path / "t.yaml"
    p.write_text(text)
    with pytest.raises(ec.TableError, match=why):
        ec.load_table(p)


def test_todays_57(table):
    """Acceptance, testing framework section 11 step 3: the 57 errored runs of 241's log root
    (2026-11-15 to 2026-12-02, testing-framework.md section 3; host paths replaced by <path>)
    class as 31 pilot, 23 harness, 3 unattributed, each as 241 classed it by hand
    (class_241)."""
    import collections
    import json
    rows = [json.loads(line) for line in
            Path(__file__).with_name("data").joinpath("error_reasons_57.jsonl").open()]
    assert len(rows) == 57
    got = [ec.classify({"verdict": "error", **r}, table, ego="ego") for r in rows]
    assert collections.Counter(got) == {"pilot": 31, "harness": 23, "unattributed": 3}
    wrong = [(r["reason"][:80], g, r["class_241"]) for r, g in zip(rows, got)
             if g != r["class_241"]]
    assert wrong == []
