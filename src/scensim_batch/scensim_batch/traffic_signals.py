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
    """SSv2's isRequiredStopTrafficLightState (traffic_simulator traffic_lights_base.cpp 34-43):
    the light contains red solidOn circle or yellow solidOn circle. `contains` is a lookup of
    the exact (colour, status, shape) in the light's std::set<Bulb> (traffic_light.hpp 466-471,
    ordered by the packed hash, 250-260), so an arrow never counts: a red left arrow alone does
    not require a stop, and a green arrow beside a red circle does not lift one."""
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


# --- the interpreter's side: TrafficSignalState, Phase, TrafficSignalController, TrafficSignals
# (openscenario_interpreter syntax/traffic_signal_state.cpp, phase.cpp,
# traffic_signal_controller.cpp, traffic_signals.cpp, traffic_signal_controller_action.cpp)

class SignalSemanticError(ValueError):
    """SSv2's SemanticError for traffic signals."""


_CHANNEL = re.compile(r"^(conventional|v2i)(_detected)?$")
_LEXICAL_ID = re.compile(r"^[+-]?[0-9]+$")


class TrafficSignalState:
    """A phase's state, or an action's: `trafficSignalId` is '<id>' or '<id> <channel>' with
    channel conventional or v2i, optionally _detected. Only the conventional ground truth reaches an
    NPC (entity_manager.hpp 200), so the others are kept and change nothing here."""

    def __init__(self, traffic_signal_id, state):
        parts = traffic_signal_id.split()
        if traffic_signal_id[:1].isspace():   # boost::split keeps an empty first token
            parts = [""] + parts
        if not parts or not _LEXICAL_ID.match(parts[0]):
            raise ValueError(f"TrafficSignalState: Invalid traffic signal ID '{parts[0] if parts else ''}'. "
                             "Expected a numeric lanelet ID.")
        self.id = int(parts[0])
        self.channel, self.detected = "conventional", False
        if len(parts) == 2:
            m = _CHANNEL.match(parts[1])
            if not m:
                raise ValueError(f"TrafficSignalState: Invalid traffic signal channel type '{parts[1]}'. "
                                 "Expected 'conventional', 'conventional_detected', 'v2i', or 'v2i_detected'.")
            self.channel, self.detected = m.group(1), m.group(2) is not None
        elif len(parts) > 2:
            raise ValueError(f"TrafficSignalState: trafficSignalId '{traffic_signal_id}' has invalid format. "
                             "Expected format: '<id>' or '<id> <channel_type>'.")
        if not self.detected and "unknown" in state:
            raise ValueError(f"TrafficSignalState: The state '{state}' contains 'unknown' which is not "
                             "allowed for ground truth traffic lights. 'unknown' is reserved for traffic "
                             "light perception simulation.")
        self.state = state

    @property
    def ground_truth(self):
        return self.channel == "conventional" and not self.detected

    def clear(self, signal_state):
        if self.ground_truth:
            signal_state.clear(self.id)

    def apply(self, signal_state):
        if self.ground_truth:
            signal_state.add(self.id, self.state)


class Phase:
    def __init__(self, name, duration=float("inf"), states=()):
        self.name, self.duration = name, float(duration)
        self.states = [s if isinstance(s, TrafficSignalState) else TrafficSignalState(*s) for s in states]

    def clear_states(self, signal_state):
        for s in self.states:
            s.clear(signal_state)

    def evaluate(self, signal_state):
        self.clear_states(signal_state)       # every one first: two states of one id add up
        for s in self.states:
            s.apply(signal_state)


DBL_MIN = 2.2250738585072014e-308   # std::numeric_limits<double>::min(): the first phase start


class Controller:
    def __init__(self, name, phases, delay=float("nan"), reference=""):
        self.name, self.phases, self.delay, self.reference = name, list(phases), float(delay), reference
        if self.delay < 0:
            raise SignalSyntaxError(f'TrafficSignalController "{name}": delay must not be a negative number')
        if self.delay == self.delay and not reference:
            raise SignalSyntaxError(f'TrafficSignalController "{name}": If delay is set, reference is required')
        if reference and self.delay != self.delay:
            raise SignalSyntaxError(f'TrafficSignalController "{name}": If reference is set, delay is required')
        self.current = None            # an index into phases; None is SSv2's end()
        self.started_at = DBL_MIN
        self.begin_at = None           # change_to_begin_time
        self.observers = []

    def cycle_time(self):
        """std::accumulate(..., 0, ...): an int accumulator, each partial sum truncated."""
        total = 0
        for p in self.phases:
            if p.duration != p.duration or abs(p.duration) == float("inf"):
                raise SignalSemanticError(f'TrafficSignalController "{self.name}": phase "{p.name}" is '
                                          "unbounded; SSv2's int cycle time of it is undefined (C++ int of "
                                          "inf), so a referenced pair with it is refused")
            total = int(total + p.duration)
        return total

    def change_to(self, nxt, now, signal_state):
        if nxt == 0:
            for o in self.observers:
                o.begin_at = now + o.delay
        if self.current is not None:
            self.phases[self.current].clear_states(signal_state)
        self.started_at = now
        self.current = nxt if nxt < len(self.phases) else None
        if self.current is not None:
            self.phases[self.current].evaluate(signal_state)

    def change_to_name(self, phase, now, signal_state):
        for k, p in enumerate(self.phases):
            if p.name == phase:
                return self.change_to(k, now, signal_state)
        raise SignalSyntaxError(f'"{phase}" is not declared in TrafficSignalController "{self.name}"')

    def _should_begin(self, now):
        if not self.reference:
            return self.current is None
        if self.begin_at is not None and self.begin_at < now:
            self.begin_at = None
            return True
        return False

    def _exceeded(self, now):
        return self.current is not None and self.phases[self.current].duration <= now - self.started_at

    def evaluate(self, now, signal_state):
        if self._should_begin(now):
            self.change_to(0, now, signal_state)
        elif self._exceeded(now):
            self.change_to(self.current + 1, now, signal_state)


class TrafficSignals:
    """RoadNetwork's TrafficSignals: its controllers in declaration order, each evaluated once a
    frame before the Storyboard (ScenarioDefinition::evaluate)."""

    def __init__(self, controllers, signal_state):
        self.controllers = list(controllers)
        self.by_name = {c.name: c for c in self.controllers}
        self.state = signal_state
        for c in self.controllers:
            if c.reference:
                if c.reference not in self.by_name:
                    raise SignalSyntaxError(f"{c.reference} is not declared in the TrafficSignals.")
                ref = self.by_name[c.reference]
                if c.cycle_time() != ref.cycle_time():
                    raise SignalSemanticError(f"The cycle time of {c.name}({c.cycle_time()} sec) and "
                                              f"{c.reference}({ref.cycle_time()} sec) is different")
                ref.observers.append(c)

    def evaluate(self, now):
        for c in self.controllers:
            c.evaluate(now, self.state)

    def jump(self, controller, phase, now):
        """TrafficSignalControllerAction: the named phase, now."""
        self.by_name[controller].change_to_name(phase, now, self.state)


class BatchSignals:
    """The torch form of `TrafficSignals` over N slots: what an NPC reads, each light's stop flag
    `stop` [N, L] (L = `lights`, the export's light ways in its order), and each controller's
    phase per slot. Held to the scalar classes slot by slot (test_traffic_signals_batch).

    A light's stop flag is all its state needs: a light requires a stop when it holds a stop
    bulb, so adding bulbs ORs the flag and clearing them drops it. A controller is three [N]
    tensors: its phase (-1 for SSv2's end()), the time the phase started and the referenced
    begin time (NaN for none). Each method takes a mask [N] and never reads a tensor back to
    the host. `controllers`: the scalar `Controller`s, which this checks as TrafficSignals does
    (references and cycle times) and compiles; ids and names are resolved here, so a bad one
    is refused when the scenario compiles."""

    def __init__(self, controllers, export, n, device=None):
        import torch
        self.torch, self.n, self.device = torch, n, device
        self.ids = SignalState(export)
        TrafficSignals(controllers, SignalState(export))     # references, cycle times, observers
        self.lights = list(export.get("light_ways", []))
        self._col = {light: i for i, light in enumerate(self.lights)}
        self.controllers = list(controllers)
        self.by_name = {c.name: i for i, c in enumerate(self.controllers)}
        f64 = dict(dtype=torch.float64, device=device)
        # per controller, per phase: the columns its states clear, and (columns, stop) it adds
        self._phases = [[self._compile_phase(p) for p in c.phases] for c in self.controllers]
        self._dur = [torch.tensor([p.duration for p in c.phases] or [0.0], **f64)
                     for c in self.controllers]
        self._observers = [[(self.by_name[o.name], o.delay) for o in c.observers]
                           for c in self.controllers]
        self.cur = [torch.full((n,), -1, dtype=torch.int64, device=device) for _ in self.controllers]
        self.started = [torch.full((n,), DBL_MIN, **f64) for _ in self.controllers]
        self.begin = [torch.full((n,), float("nan"), **f64) for _ in self.controllers]
        self.stop = torch.zeros(n, len(self.lights), dtype=torch.bool, device=device)

    def _cols(self, any_id):
        return self.torch.tensor([self._col[x] for x in self.ids.lights(any_id)],
                                 dtype=self.torch.int64, device=self.device)

    def _compile_phase(self, phase):
        gt = [s for s in phase.states if s.ground_truth]
        clear = [self._cols(s.id) for s in gt]
        add = [(self._cols(s.id), requires_stop(parse_state(s.state))) for s in gt]
        return clear, add

    def _mask_cols(self, cols, m, value):
        """stop[m, cols] = value."""
        sub = self.stop[:, cols]
        mm = m.unsqueeze(1).expand_as(sub)
        self.stop[:, cols] = (sub | mm) if value else (sub & ~mm)

    def reset(self, mask):
        """A slot's episode starts: every controller at end(), no light holds a bulb."""
        t = self.torch
        for i in range(len(self.controllers)):
            self.cur[i] = t.where(mask, t.full_like(self.cur[i], -1), self.cur[i])
            self.started[i] = t.where(mask, t.full_like(self.started[i], DBL_MIN), self.started[i])
            self.begin[i] = t.where(mask, t.full_like(self.begin[i], float("nan")), self.begin[i])
        self.stop = self.stop & ~mask.unsqueeze(1)

    def _change_to(self, i, nxt, now, m):
        """Controller i's changeTo(nxt) where m: observers armed on phase 0, the current
        phase's states cleared, then the next one's evaluated (clear all, then add)."""
        t = self.torch
        first = m & (nxt == 0)
        for j, delay in self._observers[i]:
            self.begin[j] = t.where(first, now + delay, self.begin[j])
        for k, (clear, _add) in enumerate(self._phases[i]):
            mk = m & (self.cur[i] == k)
            for cols in clear:
                self._mask_cols(cols, mk, False)
        self.started[i] = t.where(m, now, self.started[i])
        n_phases = len(self._phases[i])
        nxt = t.where(nxt < n_phases, nxt, t.full_like(nxt, -1))
        self.cur[i] = t.where(m, nxt, self.cur[i])
        for k, (clear, add) in enumerate(self._phases[i]):
            mk = m & (self.cur[i] == k)
            for cols in clear:
                self._mask_cols(cols, mk, False)
            for cols, value in add:
                if value:
                    self._mask_cols(cols, mk, True)

    def evaluate(self, now, mask):
        """Every controller once, in declaration order (TrafficSignals::evaluate)."""
        t = self.torch
        for i, c in enumerate(self.controllers):
            if c.reference:
                begin = mask & (self.begin[i] < now)          # NaN compares false
                self.begin[i] = t.where(begin, t.full_like(self.begin[i], float("nan")), self.begin[i])
            else:
                begin = mask & (self.cur[i] == -1)
            on = self.cur[i] >= 0
            dur = self._dur[i][self.cur[i].clamp(min=0)]
            exceeded = mask & ~begin & on & (dur <= now - self.started[i])
            nxt = self.cur[i] + 1
            self._change_to(i, t.zeros_like(nxt), now, begin)
            self._change_to(i, nxt, now, exceeded)

    def jump_index(self, controller, phase):
        """(controller index, phase index), or the refusal: SSv2 fails at the action's start."""
        if controller not in self.by_name:
            raise SignalSyntaxError(f"TrafficSignalControllerAction: no TrafficSignalController "
                                    f"named {controller!r}")
        i = self.by_name[controller]
        for k, p in enumerate(self.controllers[i].phases):
            if p.name == phase:
                return i, k
        raise SignalSyntaxError(f'"{phase}" is not declared in TrafficSignalController "{controller}"')

    def jump(self, controller, phase, now, go):
        """TrafficSignalControllerAction where go."""
        self.apply_jump(*self.jump_index(controller, phase), now, go)

    def apply_jump(self, i, k, now, go):
        """jump's compiled form: controller i to phase k where go, at now [N]."""
        self._change_to(i, self.torch.full_like(self.cur[i], k), now, go)

    def set_cols(self, name, state):
        """TrafficSignalStateAction's compiled form: (columns, stop). Its name is read as
        boost::lexical_cast<std::int64_t>; its state is parsed as SSv2's set would."""
        if not _LEXICAL_ID.match(name or ""):
            raise ValueError(f"TrafficSignalStateAction: {name!r} is not an integer lanelet id")
        return self._cols(int(name)), requires_stop(parse_state(state))

    def set(self, name, state, go):
        """TrafficSignalStateAction where go: setConventionalTrafficLightsState, clear then add."""
        self.apply_set(*self.set_cols(name, state), go)

    def apply_set(self, cols, value, go):
        """set's compiled form."""
        self._mask_cols(cols, go, False)
        if value:
            self._mask_cols(cols, go, True)


# --- the default vehicle's StopAtTrafficLight (behavior_tree_plugin) -------------------------

STOP_MARGIN = 1.0   # stop_at_traffic_light_action.cpp 79-82: "hard coded parameter!! 1.0 is a stop margin"


def horizon(v):
    """ActionNode::getHorizon: clamp(5 v, 20, 50) m."""
    return min(max(v * 5.0, 20.0), 50.0)


def lights_on_path(export, lanelet_ids):
    """trafficLightIdsOnPath on an export: per route lanelet, per traffic-light element on it,
    per bulb naming a light, that light."""
    out = []
    tls = export.get("traffic_lights", {})
    for ll in lanelet_ids:
        for rid in export["lanelets"].get(str(ll), {}).get("traffic_lights", []):
            for b in tls[str(rid)]["bulbs"]:
                if b["traffic_light_id"] is not None:
                    out.append(b["traffic_light_id"])
    return out


def stop_lines(export, light):
    """trafficLightStopLinesPoints(light): the stop lines of the elements whose bulbs name the
    light (toAutowareTrafficLights), in the export's element order."""
    out = []
    for rid in sorted(export.get("traffic_lights", {}), key=int):
        e = export["traffic_lights"][rid]
        if any(b["traffic_light_id"] == light for b in e["bulbs"]) and e["stop_line"]:
            out.append(e["stop_line"])
    return out


def _collisions(spline, polygon):
    """CatmullRomSpline::getCollisionPointsIn2D(polygon): every s where the closed polygon's
    edges cross the spline (catmull.Spline.collision_s, all of them)."""
    poly = [tuple(p[:2]) for p in polygon]
    edges = list(zip(poly, poly[1:])) + [(poly[-1], poly[0])]
    out, acc = set(), 0.0
    for c in spline.curves:
        for a, b in edges:
            out |= {acc + t * c.length for t in c.collisions(a, b)}
        acc += c.length
    return out


def active_stop_line_distance(export, signal_state, route_lanelets, spline, s, horizon_m):
    """getDistanceToActiveTrafficLightStopLine on the subspline [s, s + horizon]: for each light
    on the route that requires a stop, the first of its stop lines the subspline crosses (its
    collision s - s, the subspline's inclusive range), the nearest over lights; None if none."""
    best = None
    for light in lights_on_path(export, route_lanelets):
        if not signal_state.requires_stop(light):
            continue
        for line in stop_lines(export, light):
            inside = sorted(x for x in _collisions(spline, line) if s <= x <= s + horizon_m)
            if inside:
                d = inside[0] - s
                if best is None or d < best:
                    best = d
                break
    return best


def follow_lane_yields(d, horizon_m):
    """FollowLaneAction fails (see_around) when an active stop line is within the horizon."""
    return d is not None and d <= horizon_m


def stop_target(d, v, length, stop_distance, target):
    """StopAtTrafficLightAction's target speed: 0 when the rest distance is below the stop
    distance, else the current speed; then the smaller of that and the kept target."""
    rest = d - (length * 0.5 + STOP_MARGIN)
    t = 0.0 if rest < stop_distance else v
    return t if target is None or target > t else target
