"""scensim #198 PR 7 (B1): the line of a `scensim.fault` CustomCommandAction, read in one place
for seats (`scensim.fault`, the command SSv2 runs) and the batch (scensim_batch's storyboard)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler import fault_line  # noqa: E402


def test_a_dropout_line_parses():
    f = fault_line.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"])
    assert f == {"kind": "sensor_dropout", "entity": "ego", "sensor": "top", "duration_s": 1.5}


@pytest.mark.parametrize("argv, message", [
    ([], "a fault kind first (sensor_dropout), then entity=, sensor=, duration="),
    (["sensor_freeze", "entity=ego", "sensor=top", "duration=1"],
     "fault kind 'sensor_freeze': scensim.fault has sensor_dropout"),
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
])
def test_a_bad_line_is_refused_with_seats_words(argv, message):
    with pytest.raises(fault_line.FaultError) as e:
        fault_line.parse(argv)
    assert str(e.value) == message
    assert isinstance(e.value, ValueError)


def test_seats_reads_the_same_parser():
    pytest.importorskip("scensim")
    from scensim import fault
    assert fault.FaultError is fault_line.FaultError
    assert fault.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"]) == \
        fault_line.parse(["sensor_dropout", "entity=ego", "sensor=top", "duration=1.5"])
