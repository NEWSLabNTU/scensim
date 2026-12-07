"""scensim #198 PR 7 (B1): the line of a `scensim.fault` CustomCommandAction, read in one place
for seats (`scensim.fault`, the command SSv2 runs) and the batch (scensim_batch's storyboard)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler import fault_line  # noqa: E402


def test_a_dropout_line_parses():
    f = fault_line.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"])
    assert f == {"kind": "sensor_dropout", "entity": "ego", "sensor": "top", "duration_s": 1.5,
                 "value": None}


# pytest-free (the Isaac lane runs these suites without pytest: scripts/test_isaac_lane.py)
BAD = [
    ([], "a fault kind first (sensor_dropout, drive_loss, drive_stuck, brake_loss, steer_stuck, "
         "steer_assist_loss), then entity=, sensor= (a sensor fault) or target= (an actuator "
         "fault), duration= and the kind's parameter"),
    (["sensor_freeze", "entity=ego", "sensor=top", "duration=1"],
     "fault kind 'sensor_freeze': scensim.fault has sensor_dropout, drive_loss, drive_stuck, "
     "brake_loss, steer_stuck, steer_assist_loss"),
    (["sensor_dropout", "entity=ego", "sensor=top"], "sensor_dropout needs duration="),
    (["sensor_dropout", "entity=ego", "sensor=top", "duration=0"],
     "duration=0: a positive number of seconds"),
    (["sensor_dropout", "entity=ego", "sensor=top", "duration=x"],
     "duration='x': seconds of sim time"),
    (["sensor_dropout", "entity=ego", "duration=1"], "sensor_dropout needs sensor="),
    (["sensor_dropout", "entity=ego", "sensor=top", "duration=1", "onset=2"],
     "'onset': not an argument of sensor_dropout (entity, sensor, duration)"),
    (["sensor_dropout", "entity=ego", "sensor", "duration=1"],
     "'sensor': each argument is key=value, with no spaces in it"),
]


def test_a_bad_line_is_refused_with_seats_words():
    for argv, message in BAD:
        try:
            fault_line.parse(argv)
        except fault_line.FaultError as e:
            assert str(e) == message, (argv, str(e))
            assert isinstance(e, ValueError)
        else:
            raise AssertionError(f"{argv}: not refused")


def test_seats_reads_the_same_parser():
    try:
        from scensim import fault
    except ImportError:
        return      # seats is not installed here: nothing to compare
    assert fault.FaultError is fault_line.FaultError
    assert fault.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"]) == \
        fault_line.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"])


# --- scensim #196: actuator faults (docs/design/actuator-faults.md section 2) ---------------

def line(kind, *words):
    return [kind, "entity=ego", *words, "duration=2"]


def test_the_actuator_kinds_parse_with_their_targets_and_parameters():
    cases = [
        (line("drive_loss", "target=drive"), "drive", 0.0),
        (line("drive_loss", "target=drive", "remaining=0.3"), "drive", 0.3),
        (line("drive_stuck", "target=drive"), "drive", None),
        (line("brake_loss", "target=brake"), "brake", 0.0),
        (line("brake_loss", "target=brake.front", "remaining=0.5"), "brake.front", 0.5),
        (line("brake_loss", "target=brake.rear"), "brake.rear", 0.0),
        (line("brake_loss", "target=brake.rr", "remaining=0"), "brake.rr", 0.0),
        (line("steer_stuck", "target=steering"), "steering", None),
        (line("steer_assist_loss", "target=steering"), "steering", 0.2),
        (line("steer_assist_loss", "target=steering", "rate=0.5"), "steering", 0.5),
    ]
    for argv, target, value in cases:
        f = fault_line.parse(argv)
        # the target rides in `sensor`, Fault.srv's field, which the vehicle side reads as it
        assert f == {"kind": argv[0], "entity": "ego", "sensor": target, "duration_s": 2.0,
                     "value": value}, (argv, f)
    for w in ("fl", "fr", "rl", "rr"):
        assert fault_line.parse(line("brake_loss", f"target=brake.{w}"))["sensor"] == \
            f"brake.{w}"


ACTUATOR_BAD = [
    # an unknown kind or target
    (line("drive_slip", "target=drive"),
     "fault kind 'drive_slip': scensim.fault has sensor_dropout, drive_loss, drive_stuck, "
     "brake_loss, steer_stuck, steer_assist_loss"),
    (line("brake_loss", "target=brake.xx"),
     "brake_loss target=brake.xx: its targets are brake, brake.front, brake.rear, brake.fl, "
     "brake.fr, brake.rl, brake.rr"),
    (line("drive_loss", "target=steering"), "drive_loss target=steering: its targets are drive"),
    (line("steer_stuck", "target=drive"), "steer_stuck target=drive: its targets are steering"),
    (line("drive_stuck"), "drive_stuck needs target="),
    # a value out of range
    (line("drive_loss", "target=drive", "remaining=1"),
     "drive_loss remaining=1: in [0, 1)"),
    (line("brake_loss", "target=brake", "remaining=-0.1"),
     "brake_loss remaining=-0.1: in [0, 1)"),
    (line("brake_loss", "target=brake", "remaining=nan"),
     "brake_loss remaining=nan: in [0, 1)"),
    (line("drive_loss", "target=drive", "remaining=x"),
     "drive_loss remaining='x': a number in [0, 1)"),
    (line("steer_assist_loss", "target=steering", "rate=0"),
     "steer_assist_loss rate=0: in (0, 1)"),
    (line("steer_assist_loss", "target=steering", "rate=1"),
     "steer_assist_loss rate=1: in (0, 1)"),
    (line("steer_assist_loss", "target=steering", "rate=inf"),
     "steer_assist_loss rate=inf: in (0, 1)"),
    # sensor= on an actuator kind, target= on sensor_dropout
    (line("drive_loss", "sensor=drive"),
     "sensor=: drive_loss is an actuator fault, which names its target= (drive)"),
    (line("brake_loss", "target=brake", "sensor=top"),
     "sensor=: brake_loss is an actuator fault, which names its target= (brake, brake.front, "
     "brake.rear, brake.fl, brake.fr, brake.rl, brake.rr)"),
    (line("sensor_dropout", "target=top"),
     "target=: sensor_dropout is a sensor fault, which names its sensor="),
    # a parameter on a kind that does not take it
    (line("sensor_dropout", "sensor=top", "remaining=0.5"),
     "remaining=: sensor_dropout takes no parameter"),
    (line("sensor_dropout", "sensor=top", "rate=0.5"),
     "rate=: sensor_dropout takes no parameter"),
    (line("sensor_dropout", "sensor=top", "value=0.5"),
     "value=: sensor_dropout takes no parameter"),
    (line("drive_stuck", "target=drive", "remaining=0.5"),
     "remaining=: drive_stuck takes no parameter"),
    (line("drive_stuck", "target=drive", "rate=0.5"), "rate=: drive_stuck takes no parameter"),
    (line("drive_stuck", "target=drive", "value=0"), "value=: drive_stuck takes no parameter"),
    (line("steer_stuck", "target=steering", "remaining=0.5"),
     "remaining=: steer_stuck takes no parameter"),
    (line("steer_stuck", "target=steering", "rate=0.5"),
     "rate=: steer_stuck takes no parameter"),
    (line("steer_stuck", "target=steering", "value=0.5"),
     "value=: steer_stuck takes no parameter"),
    (line("drive_loss", "target=drive", "rate=0.5"),
     "rate=: drive_loss takes remaining=, not rate="),
    (line("drive_loss", "target=drive", "value=0.5"),
     "value=: drive_loss takes remaining=, not value="),
    (line("brake_loss", "target=brake", "rate=0.5"),
     "rate=: brake_loss takes remaining=, not rate="),
    (line("steer_assist_loss", "target=steering", "remaining=0.5"),
     "remaining=: steer_assist_loss takes rate=, not remaining="),
    # any other word, by name, with the kind's arguments
    (line("drive_loss", "target=drive", "onset=1"),
     "'onset': not an argument of drive_loss (entity, target, duration, remaining)"),
    (line("steer_stuck", "target=steering", "onset=1"),
     "'onset': not an argument of steer_stuck (entity, target, duration)"),
]


def test_a_bad_actuator_line_is_refused_by_name():
    for argv, message in ACTUATOR_BAD:
        try:
            fault_line.parse(argv)
        except fault_line.FaultError as e:
            assert str(e) == message, (argv, str(e))
        else:
            raise AssertionError(f"{argv}: not refused")


# --- #253: one parameter grammar on seats and in the batch: key=$name, nothing else -----------

def _refused(fn, why):
    try:
        fn()
    except fault_line.FaultError as e:
        assert why in str(e), (why, str(e))
        return
    raise AssertionError(f"not refused: {why}")


def test_key_dollar_name_takes_the_runs_value():
    argv = ["sensor_dropout", "entity=ego", "sensor=$s", "duration=$d"]
    assert fault_line.substitute(argv, {"s": "top", "d": "1.5"}) == \
        ["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"]


def test_a_line_without_parameters_is_unchanged_and_needs_no_values():
    argv = ["drive_stuck", "entity=ego", "target=drive", "duration=2"]
    assert fault_line.substitute(argv, None) == argv


def test_any_other_dollar_word_is_refused_by_name():
    v = {"k": "drive_loss", "a": "duration=2 remaining=0", "d": "2"}
    _refused(lambda: fault_line.substitute(["$k", "entity=ego", "target=drive", "duration=2"], v),
             "'$k': a parameter is written key=$name")
    _refused(lambda: fault_line.substitute(["drive_loss", "entity=ego", "target=drive", "$a"], v),
             "'$a': a parameter is written key=$name")
    _refused(lambda: fault_line.substitute(
        ["drive_loss", "entity=ego", "target=drive", "duration=${d * 2}"], v),
        "an expression")
    _refused(lambda: fault_line.substitute(
        ["drive_loss", "entity=ego", "target=drive", "duration=2$d"], v),
        "a parameter is written key=$name")


def test_an_undeclared_name_and_a_run_without_values_are_refused_by_name():
    argv = ["sensor_dropout", "entity=ego", "sensor=top", "duration=$fault_duration"]
    _refused(lambda: fault_line.substitute(argv, {"d": "1"}),
             "duration=$fault_duration: the scenario declares no parameter 'fault_duration'")
    _refused(lambda: fault_line.substitute(argv, None),
             "duration=$fault_duration: this run gave scensim.fault no parameter values")


def test_the_grammar_check_alone_refuses_what_substitute_refuses():
    fault_line.check_grammar(["sensor_dropout", "entity=ego", "sensor=$s", "duration=$d"])
    _refused(lambda: fault_line.check_grammar(["$k", "entity=ego"]),
             "'$k': a parameter is written key=$name")
    _refused(lambda: fault_line.check_grammar(["drive_loss", "duration=${x}"]), "an expression")
