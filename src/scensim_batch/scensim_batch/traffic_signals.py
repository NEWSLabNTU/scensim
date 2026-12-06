"""Traffic signals in the batch (roadmap 092 K2.3; the plan in 092, "K2.3's remainder:
TrafficSignalStateAction, ...").

This is the scalar reference: SSv2's traffic light state (traffic_simulator
`traffic_lights/traffic_light.{hpp,cpp}`, `traffic_lights_base.cpp`, `utils/traffic_lights.cpp`, at
scensim's pin f8f3a1a4), ported in plain Python. The batch's torch form is held to it.

- **A light** holds a set of bulbs, each a (colour, status, shape).
- **A state string** is a comma-separated list of bulbs: `TrafficLight::set`'s split, then
  `Bulb::make`'s pattern of three optional names. The names and aliases are SSv2's tables. The
  defaults are green, solidOn and circle, so "red" is red solidOn circle. A lone "unknown" is
  the colour, since the colour group comes first.
- **A light requires a stop** when it holds red solidOn circle or yellow solidOn circle
  (`isRequiredStopTrafficLightState`).
- **An id** is a traffic light (a `type=traffic_light` linestring) or a traffic-light
  regulatory element, which means all of its lights (`trafficLightsIds`). Any other id is
  SSv2's error.
- `set` clears and then adds; `add` adds; `clear` empties (`setTrafficLightsState`,
  `addTrafficLightsState`, `clearTrafficLightsState`).

Only the conventional channel's ground truth reaches an NPC (`entity_manager.hpp` 200), so it is
the only state kept here.
"""
import re

GREEN, YELLOW, RED, WHITE, UNKNOWN_COLOR = "green", "yellow", "red", "white", "unknown"
SOLID_ON, SOLID_OFF, FLASHING, UNKNOWN_STATUS = "solidOn", "solidOff", "flashing", "unknown"
CIRCLE, CROSS, LEFT, DOWN, UP, RIGHT = "circle", "cross", "left", "down", "up", "right"
LOWER_LEFT, UPPER_LEFT, LOWER_RIGHT, UPPER_RIGHT, UNKNOWN_SHAPE = (
    "lowerLeft", "upperLeft", "lowerRight", "upperRight", "unknown")

# traffic_light.hpp's tables (Color 66-77, Status 111-119, Shape 185-199): name -> value
COLORS = {"amber": YELLOW, "green": GREEN, "red": RED, "white": WHITE, "yellow": YELLOW,
          "unknown": UNKNOWN_COLOR, "Green": GREEN, "Red": RED, "Yellow": YELLOW}
STATUSES = {"solidOn": SOLID_ON, "solidOff": SOLID_OFF, "flashing": FLASHING,
            "unknown": UNKNOWN_STATUS, "Blank": SOLID_OFF, "none": SOLID_OFF}
SHAPES = {"circle": CIRCLE, "cross": CROSS, "left": LEFT, "down": DOWN, "up": UP, "right": RIGHT,
          "lowerLeft": LOWER_LEFT, "upperLeft": UPPER_LEFT, "lowerRight": LOWER_RIGHT,
          "upperRight": UPPER_RIGHT, "unknown": UNKNOWN_SHAPE, "straight": UP}

STOP_BULBS = frozenset({(RED, SOLID_ON, CIRCLE), (YELLOW, SOLID_ON, CIRCLE)})


class SignalSyntaxError(ValueError):
    """SSv2's common::SyntaxError for a traffic light state."""


def _group(table):
    # longest names first so that a name is never cut short by a prefix of it (Python's
    # alternation, like ECMAScript's, takes the first alternative that lets the match finish)
    return "(" + "|".join(re.escape(n) for n in sorted(table, key=len, reverse=True)) + ")"


_BULB = re.compile("^" + _group(COLORS) + r"?\s*" + _group(STATUSES) + r"?\s*" + _group(SHAPES) + "?$")
_SPLIT = re.compile(r"^(\w[\w\s]+)(,\s*)?(.*)$", re.S)


def parse_bulb(s):
    """Bulb::make: (colour, status, shape), each SSv2's default when absent."""
    m = _BULB.match(s)
    if not m:
        raise SignalSyntaxError(f'Invalid traffic light state "{s}" given.')
    c, st, sh = m.groups()
    return (COLORS[c] if c else GREEN, STATUSES[st] if st else SOLID_ON, SHAPES[sh] if sh else CIRCLE)


def parse_state(states):
    """TrafficLight::set's bulbs: the head before a comma, then the tail, recursively."""
    out = set()
    while states:
        m = _SPLIT.match(states)
        if not m:
            raise SignalSyntaxError(f'Invalid traffic light state "{states}" given.')
        out.add(parse_bulb(m.group(1)))
        states = m.group(3)
    return frozenset(out)


def requires_stop(bulbs):
    return bool(STOP_BULBS & bulbs)


class SignalState:
    """The conventional ground truth of every light of one map (an export's light_ways and
    traffic_lights)."""

    def __init__(self, export):
        self._lights = set(export.get("light_ways", []))
        self._elements = {int(k): list(v["lights"]) for k, v in export.get("traffic_lights", {}).items()}
        self._bulbs = {}

    def lights(self, any_id):
        """trafficLightsIds: an element's lights, a light itself, else SSv2's error."""
        if any_id in self._elements:
            return list(self._elements[any_id])
        if any_id in self._lights:
            return [any_id]
        raise ValueError(f"Given lanelet ID {any_id} is neither a traffic light ID not a traffic "
                         "relation ID.")

    def clear(self, any_id):
        for light in self.lights(any_id):
            self._bulbs[light] = frozenset()

    def add(self, any_id, state):
        bulbs = parse_state(state)
        for light in self.lights(any_id):
            self._bulbs[light] = self._bulbs.get(light, frozenset()) | bulbs

    def set(self, any_id, state):
        self.clear(any_id)
        self.add(any_id, state)

    def bulbs(self, light):
        return self._bulbs.get(light, frozenset())

    def requires_stop(self, light):
        return requires_stop(self.bulbs(light))
