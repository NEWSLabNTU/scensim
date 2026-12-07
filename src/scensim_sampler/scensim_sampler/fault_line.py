"""The line of a `scensim.fault` CustomCommandAction (scensim #198, docs/design/sensor-faults.md
section 2; scensim #196, docs/design/actuator-faults.md section 2), read in one place for seats
(`scensim.fault`, the command SSv2 runs) and the batch (scensim_batch's storyboard):

    sensor_dropout entity=ego sensor=top duration=1.5
    brake_loss entity=ego target=brake.front remaining=0.3 duration=2
    steer_stuck entity=ego target=steering duration=1

The kind first, then `key=value` words (SSv2 splits the content on whitespace). A sensor fault
names its `sensor=`, an actuator fault its `target=`; the actuator kinds that take a parameter
take it by its own name (`remaining=`, `rate=`). Anything else is refused by name, a parameter
on a kind that takes none included: Fault.srv's `value` is ignored by a kind without one, so a
line that gave one would be silently ignored. Pure Python."""
import math

SENSOR_DROPOUT = "sensor_dropout"
WHEELS = ("fl", "fr", "rl", "rr")
BRAKE_TARGETS = ("brake", "brake.front", "brake.rear") + tuple(f"brake.{w}" for w in WHEELS)
# an actuator kind's targets and its parameter: (name, default, low, high, low inclusive), the
# range low..high with high excluded; None for a kind that takes none
ACTUATOR_KINDS = {
    "drive_loss": (("drive",), ("remaining", 0.0, 0.0, 1.0, True)),
    "drive_stuck": (("drive",), None),
    "brake_loss": (BRAKE_TARGETS, ("remaining", 0.0, 0.0, 1.0, True)),
    "steer_stuck": (("steering",), None),
    "steer_assist_loss": (("steering",), ("rate", 0.2, 0.0, 1.0, False)),
}
KINDS = (SENSOR_DROPOUT,) + tuple(ACTUATOR_KINDS)
# the parameters' names, and `value`, Fault.srv's, which no line gives
PARAMETERS = ("remaining", "rate", "value")
KEYS = ("entity", "sensor", "target", "duration", "remaining", "rate")


class FaultError(ValueError):
    pass


def _range(param):
    _, _, low, high, low_in = param
    return f"{'[' if low_in else '('}{low:g}, {high:g})"


def _keys(kind):
    """The arguments `kind` takes, in the line's order."""
    if kind == SENSOR_DROPOUT:
        return ("entity", "sensor", "duration")
    param = ACTUATOR_KINDS[kind][1]
    return ("entity", "target", "duration") + ((param[0],) if param else ())


def parse(argv) -> dict:
    """``{kind, entity, sensor, duration_s, value}`` from the action's words. `sensor` is a
    sensor fault's sensor or an actuator fault's target (Fault.srv's `sensor`, which the vehicle
    side reads as the target); `value` the kind's parameter, its default when the line gives
    none, None for a kind without one."""
    if not argv:
        raise FaultError(f"a fault kind first ({', '.join(KINDS)}), then entity=, sensor= (a "
                         "sensor fault) or target= (an actuator fault), duration= and the "
                         "kind's parameter")
    kind, words = argv[0], argv[1:]
    if kind not in KINDS:
        raise FaultError(f"fault kind {kind!r}: scensim.fault has {', '.join(KINDS)}")
    actuator = kind in ACTUATOR_KINDS
    targets, param = ACTUATOR_KINDS[kind] if actuator else ((), None)
    keys = _keys(kind)
    got = {}
    for w in words:
        key, eq, value = w.partition("=")
        if not eq or not key or not value:
            raise FaultError(f"{w!r}: each argument is key=value, with no spaces in it")
        if key in PARAMETERS and key not in keys:
            if param is None:
                raise FaultError(f"{key}=: {kind} takes no parameter")
            raise FaultError(f"{key}=: {kind} takes {param[0]}=, not {key}=")
        if key == "sensor" and actuator:
            raise FaultError(f"sensor=: {kind} is an actuator fault, which names its target= "
                             f"({', '.join(targets)})")
        if key == "target" and not actuator:
            raise FaultError(f"target=: {kind} is a sensor fault, which names its sensor=")
        if key not in keys:
            raise FaultError(f"{key!r}: not an argument of {kind} ({', '.join(keys)})")
        got[key] = value
    for key in keys[:3]:
        if key not in got:
            raise FaultError(f"{kind} needs {key}=")
    try:
        duration = float(got["duration"])
    except ValueError:
        raise FaultError(f"duration={got['duration']!r}: seconds of sim time") from None
    if not (math.isfinite(duration) and duration > 0):
        raise FaultError(f"duration={got['duration']}: a positive number of seconds")
    name = "target" if actuator else "sensor"
    if actuator and got["target"] not in targets:
        raise FaultError(f"{kind} target={got['target']}: its targets are "
                         f"{', '.join(targets)}")
    value = None
    if param is not None:
        pname, default, low, high, low_in = param
        raw = got.get(pname)
        if raw is None:
            value = default
        else:
            try:
                value = float(raw)
            except ValueError:
                raise FaultError(f"{kind} {pname}={raw!r}: a number in {_range(param)}") \
                    from None
            if not (math.isfinite(value) and (low <= value if low_in else low < value)
                    and value < high):
                raise FaultError(f"{kind} {pname}={raw}: in {_range(param)}")
    return {"kind": kind, "entity": got["entity"], "sensor": got[name], "duration_s": duration,
            "value": value}
