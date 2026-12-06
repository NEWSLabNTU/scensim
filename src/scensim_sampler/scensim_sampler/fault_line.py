"""The line of a `scensim.fault` CustomCommandAction (scensim #198,
docs/design/sensor-faults.md section 2), read in one place for seats (`scensim.fault`, the
command SSv2 runs) and the batch (scensim_batch's storyboard):

    sensor_dropout entity=ego sensor=top duration=1.5

The kind first, then `key=value` words (SSv2 splits the content on whitespace). Pure Python."""
import math

KINDS = ("sensor_dropout",)
KEYS = ("entity", "sensor", "duration")


class FaultError(ValueError):
    pass


def parse(argv) -> dict:
    """``{kind, entity, sensor, duration_s}`` from the action's words."""
    if not argv:
        raise FaultError("a fault kind first (sensor_dropout), then entity=, sensor=, "
                         "duration=")
    kind, words = argv[0], argv[1:]
    if kind not in KINDS:
        raise FaultError(f"fault kind {kind!r}: scensim.fault has {', '.join(KINDS)}")
    got = {}
    for w in words:
        key, eq, value = w.partition("=")
        if not eq or not key or not value:
            raise FaultError(f"{w!r}: each argument is key=value, with no spaces in it")
        if key not in KEYS:
            raise FaultError(f"{key!r}: not an argument of {kind} ({', '.join(KEYS)})")
        got[key] = value
    for key in KEYS:
        if key not in got:
            raise FaultError(f"{kind} needs {key}=")
    try:
        duration = float(got["duration"])
    except ValueError:
        raise FaultError(f"duration={got['duration']!r}: seconds of sim time") from None
    if not (math.isfinite(duration) and duration > 0):
        raise FaultError(f"duration={got['duration']}: a positive number of seconds")
    return {"kind": kind, "entity": got["entity"], "sensor": got["sensor"],
            "duration_s": duration}
