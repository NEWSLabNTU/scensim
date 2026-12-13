"""The compiled storyboard (roadmap 092 K2.3; batch-executor.md section 6): a scenario's Story,
Act, ManeuverGroup, Maneuver, Event and Action elements as one state machine per slot, their
triggers as per-slot boolean masks, their actions on the batch's entities.

It ports SSv2's interpreter (openscenario_interpreter), not the OpenSCENARIO text where the two
differ, since a batch episode must replay on seats:

- an element's evaluation is `StoryboardElement::evaluate`: its stop trigger first (an override),
  then the dispatch: standby -> (its start trigger) start -> running -> (its children
  accomplished) end -> standby again while executions remain, else complete; a stop transition
  overrides and evaluates every child, then completes. All in one tick, re-dispatching after an
  end, as SSv2's `goto dispatch` does;
- a condition is `Condition::update_condition`: every evaluation appends (time, value) to its
  history; the value used is the newest entry at least `delay` old, an edge compares it with
  the one before; a trigger evaluated only when its element is (a start trigger in standby)
  appends only then;
- `equalTo` is |a - b| < machine epsilon, `notEqualTo` exact; standstill is |v| <= epsilon;
- a lane-coordinate longitudinal or lateral relative distance is signed (SSv2's "historical
  reasons"); an entity-coordinate one is absolute;
- a StoryboardElementStateCondition latches: once its element has passed through the state, it
  stays true (SSv2's transition callback);
- a SpeedAction: step sets the target and the speed at once and ends; linear (and cubic and
  sinusoidal, which SSv2 maps to linear) at a rate sets the acceleration to the rate and the
  acceleration or deceleration limit to its magnitude until the speed passes the target, then
  resets the limits; over a time it is that change at (target - speed) / time from the start
  speed, a step over no time, and a non-step change over a distance is refused (our SSv2 fork,
  issue 219); it ends when the speed equals the target (to machine epsilon);
- exitSuccess and exitFailure end the slot with that outcome. Nothing else ends it: SSv2 keeps
  evaluating a storyboard that completed or was stopped, and only the test runner's timeout
  (a Failure, "Timeout") ends such a run; `complete` and `stopped` say which slots are there.

What it does not run is refused by name when it is compiled (`StoryboardError`), and listed in
`scensim_sampler.subset.EXECUTOR_PENDING` for the checker. IMPLEMENTED is the rows it runs.

A tick evaluates the whole storyboard for every live slot, at the slot's simulation time, on
the state the last step left (SSv2 evaluates the storyboard, then updates the entities).
"""
import math
import re

import torch

from . import npc
from . import ped_speed

IMPLEMENTED = frozenset("""
AbsoluteTargetSpeed RelativeTargetSpeed SpeedAction SpeedProfileAction TeleportAction
LaneChangeAction AbsoluteTargetLane RelativeTargetLane FollowTrajectoryAction
AcquirePositionAction
AccelerationCondition CollisionCondition DistanceCondition ParameterCondition
ReachPositionCondition RelativeClearanceCondition RelativeDistanceCondition
AssignRouteAction
RelativeSpeedCondition TimeHeadwayCondition
SimulationTimeCondition SpeedCondition StandStillCondition StoryboardElementStateCondition
WorldPosition LanePosition RelativeWorldPosition RelativeObjectPosition
exitSuccess exitFailure : test ParameterAction SetAction ParameterSetAction
AddEntityAction DeleteEntityAction
TrafficSignalStateAction TrafficSignalControllerAction
scensim.fault
""".split())
# the ego's routing, compiled into the slot's route goal (the policy's task), not executed;
# a default vehicle's AcquirePositionAction runs, in the story or in Init (NpcRouteAction,
# Storyboard.start_init); its AssignRouteAction is executor pending (scensim_sampler.subset)
EGO_GOAL = frozenset(("AcquirePositionAction", "AssignRouteAction"))

EPS = 2.220446049250313e-16          # std::numeric_limits<double>::epsilon()
# the entity conditions whose reading of an absent entity is ported (092 section 13): NaN, so
# false, where it is not added or was deleted (simulator_core.hpp 123-161, collision_condition.cpp
# 57-62, relative_distance_condition.cpp 324), but a SpeedCondition on a deleted one, an error
# (speed_condition.cpp 52). Any other condition on an entity that may be absent is refused.
ABSENT_READERS = frozenset(("SpeedCondition", "ReachPositionCondition", "CollisionCondition",
                            "RelativeDistanceCondition"))
REACHED = 0.01                       # LongitudinalSpeedPlanner::isTargetSpeedReached's tolerance

STANDBY, RUNNING, COMPLETE, STOPPING = 0, 1, 2, 3
STATES = {"standbyState": STANDBY, "runningState": RUNNING, "completeState": COMPLETE}
TRANSITIONS = ("startTransition", "endTransition", "stopTransition")
OUTCOMES = ("running", "success", "failure", "error")   # error: Storyboard.errors[slot] says why


class StoryboardError(ValueError):
    pass


def _pending(where, what):
    return StoryboardError(f"{where}: {what} (batch executor pending)")


# SSv2's FunctionCallExpression (openscenario_interpreter regex/function_call_expression.hpp
# 36-55): a CustomCommandAction type `name(arg, "quoted, arg", ...)`; std::regex's \w is ASCII
_CALL = re.compile(r'([\w@]+)(\(((?:(?:[^\("\s,\)]+|\"[^"]*\"),?\s*)*)\))?', re.ASCII)
_ARG = re.compile(r'([^\("\s,\)]+|\"[^"]*\"),?\s*', re.ASCII)


def function_call(type_):
    """(name, parameters) as SSv2's makeCustomCommand reads a CustomCommandAction type (the
    whole type must match, std::regex_match; parameters as splitParameters captures them, quotes
    kept), or None where SSv2 would fork-exec the type as a process."""
    m = _CALL.fullmatch(type_)
    if m is None:
        return None
    return m.group(1), tuple(_ARG.findall(m.group(3) or ""))


def _no_process(where, type_):
    return StoryboardError(
        f"{where}: CustomCommandAction {type_!r}: SSv2 runs it as a command or a process; the "
        f"batch never runs one and takes exitSuccess, exitFailure, :, test(...) and "
        f"scensim.fault only (run it on seats)")


# --- rules ----------------------------------------------------------------------------------

def compare(rule, a, b, where="rule"):
    if rule == "greaterThan":
        return a > b
    if rule == "lessThan":
        return a < b
    if rule == "greaterOrEqual":
        return a >= b
    if rule == "lessOrEqual":
        return a <= b
    if rule == "equalTo":
        return (a - b).abs() < EPS
    if rule == "notEqualTo":
        return a != b
    raise StoryboardError(f"{where}: rule {rule!r}")


# --- conditions -----------------------------------------------------------------------------

class Condition:
    """One Condition: `fn(ctx) -> [N] bool`, its edge and delay [N], its history per slot."""

    def __init__(self, name, fn, edge, delay):
        if edge not in ("none", "rising", "falling", "risingOrFalling", "sticky"):
            raise StoryboardError(f"Condition {name!r}: conditionEdge {edge!r}")
        self.name, self.fn, self.edge, self.delay = name, fn, edge, delay
        self.reset_all(1)

    def reset_all(self, n):
        self.t, self.val, self.ok = [], [], []      # history: [N] tensors per entry
        self.current = torch.zeros(n, dtype=torch.bool)

    def reset(self, mask):
        self.ok = [o & ~mask for o in self.ok]
        self.current = self.current & ~mask

    def evaluate(self, ctx, mask):
        """The condition for the slots in `mask` (others keep their value and history)."""
        ctx.mask = mask        # the slots evaluated: a condition that throws in SSv2 fails them
        raw = self.fn(ctx).to(torch.bool)
        n = raw.shape[0]
        if self.current.shape[0] != n:
            self.reset_all(n)
        self.t.append(ctx.t.clone())
        self.val.append(raw)
        self.ok.append(mask.clone())
        T, V, O = torch.stack(self.t), torch.stack(self.val), torch.stack(self.ok)   # [H, N]
        # the entries before SSv2's iterator: time <= now - delay
        old = O & (T <= ctx.t - self.delay)
        k = 1 if self.edge in ("none", "sticky") else 2
        count = old.sum(0)
        rank = torch.cumsum(old.to(torch.int64), 0)                      # 1-based among `old`
        a_sel = old & (rank == count)                                     # newest old entry
        b_sel = old & (rank == count - 1)
        a = (V & a_sel).any(0)
        b = (V & b_sel).any(0)
        enough = count >= k
        if self.edge == "none":
            out = a
        elif self.edge == "sticky":
            out = self.current | a
        elif self.edge == "rising":
            out = a & ~b
        elif self.edge == "falling":
            out = ~a & b
        else:
            out = a != b
        out = enough & out
        # SSv2 erases the entries before the oldest it used
        keep_from = torch.where(enough, count - (k - 1), torch.zeros_like(count))
        self.ok = list(O & ~(old & (rank < keep_from)))
        # the entries no slot keeps, dropped; a lazy tick (Storyboard.lazy) leaves them to the
        # next checking one, as finding them is a host sync
        lazy = getattr(getattr(ctx, "storyboard", None), "lazy", False)
        while self.ok and not lazy and not bool(self.ok[0].any()):
            self.t.pop(0), self.val.pop(0), self.ok.pop(0)
        self.current = torch.where(mask, out, self.current)
        return self.current & mask


class Trigger:
    """ConditionGroups: OR of ANDs, every condition evaluated (SSv2 evaluates them all)."""

    def __init__(self, groups):
        self.groups = groups

    def evaluate(self, ctx, mask):
        out = torch.zeros_like(mask)
        for g in self.groups:
            acc = mask.clone()
            for c in g:
                acc = acc & c.evaluate(ctx, mask)
            out = out | acc
        return out & mask

    def conditions(self):
        return [c for g in self.groups for c in g]


# --- the context ----------------------------------------------------------------------------

# --- RelativeClearanceCondition (092 K2.3) ------------------------------------------------
# SSv2's openscenario_interpreter relative_clearance_condition.cpp on the lane graph
# (world_lanelet.LaneletWorld's route_lc, lane_changes, relative_s). Per slot, on the host, as
# the lane change: lanelet routing is graph search. oppositeLanes is read and not used, as in
# SSv2 (OpenSCENARIOSupport.md); its lane checks pass no opposite direction either.

CLEARANCE_WORLD = ("lanelet_pose", "spline", "lane_changes", "relative_s", "lanelets")


def check_clearance_world(world, here):
    """Refused by name: a world adapter without SSv2's lane graph, and a map whose lanelets
    include road shoulders, where our export's graph (lanelet2 Germany/Vehicle) and SSv2's
    (VEHICLE_WITH_ROAD_SHOULDER) can route differently (equal without shoulders: Town01)."""
    missing = [m for m in CLEARANCE_WORLD if not hasattr(world, m)]
    if missing:
        raise _pending(here, "a RelativeClearanceCondition on a world adapter without the lane "
                       f"graph ({', '.join(missing)})")
    shoulders = sorted(k for k, v in world.lanelets.items()
                       if v.get("subtype") == "road_shoulder")
    if shoulders:
        raise _pending(here, f"a RelativeClearanceCondition on a map with road_shoulder "
                       f"lanelets ({len(shoulders)}, e.g. {shoulders[0]}): the export's routing "
                       "graph has no shoulders, SSv2's has")


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clearance_blocks(world, trig, other, forward, backward, free_space, ranges):
    """Whether `other` blocks `trig`'s clearance (cpp 85-141): an entity is a dict {x, y, yaw,
    length, cx}, `other` None when not added; `ranges` [(from, to)], None unbounded, inclusive.
    A target blocks only when the lateral check (no ranges: every lane; else the lane changes
    along the route with lane changes, left minus right, negated when the trigger faces
    against its lane, in a range; no lanelet pose or no route: false) and the longitudinal one
    (the relative lane position's s, forward and backward the shorter, freeSpace taking off
    the boxes' front and rear edges, negated likewise; within distanceForward ahead or
    distanceBackward behind; NaN: false) both hold."""
    tlp = world.lanelet_pose(trig["x"], trig["y"], trig["yaw"])
    olp = None if other is None else world.lanelet_pose(other["x"], other["y"], other["yaw"])
    is_back = tlp is not None and abs(
        _wrap(trig["yaw"] - world.spline(tlp[0]).yaw(tlp[1]))) > math.pi / 2
    if not ranges:
        lat = True
    else:
        lc = (None if tlp is None or olp is None else world.lane_changes(tlp[0], olp[0]))
        if lc is None:
            lat = False
        else:
            v = (lc[1] - lc[0]) if is_back else (lc[0] - lc[1])
            lat = any((lo is None or lo <= v) and (hi is None or hi >= v) for lo, hi in ranges)
    if not lat:
        return False
    if tlp is None or olp is None:
        return False                 # s is NaN: neither window holds
    s = world.relative_s(tlp[:2], olp[:2])
    if math.isnan(s):
        return False
    if free_space:
        if s > 0:
            s -= abs(trig["cx"] + trig["length"] / 2) + abs(other["cx"] - other["length"] / 2)
        elif s < 0:
            s += abs(trig["cx"] - trig["length"] / 2) + abs(other["cx"] + other["length"] / 2)
    if is_back:
        s = -s
    return abs(s) <= backward if s < 0 else s <= forward


class Context:
    """What the conditions and actions read: every entity's state [N, E] after the last step."""

    def __init__(self, run):
        self.run = run
        c = run.c
        self.n, self.e = c.n, len(c.entities)
        self.t = torch.zeros(self.n, dtype=torch.float64)
        self.mask = None       # the slots the condition being evaluated is evaluated for
        self.standstill = torch.zeros(self.n, self.e, dtype=torch.float64)
        self.obs = None

    def update(self, obs, dt):
        self.obs = obs
        v = obs["v"]
        still = v.abs() <= EPS
        self.standstill = torch.where(still, self.standstill + dt, torch.zeros_like(v))

    def col(self, name, i):
        return self.obs[name][:, i]

    def accel(self, i):
        run = self.run
        if i == run.ego:
            return self.obs["ego"]["accel_x"]
        if i in run.defaults:
            return run.vehicles.a[:, run.defaults.index(i)]
        return torch.zeros(self.n, dtype=torch.float64)


# --- the storyboard -------------------------------------------------------------------------

class _Frame:
    """The element a trigger's conditions resolve their storyboardElementRef in (scensim
    #194): its node once compiled, and each condition's resolved element."""

    def __init__(self):
        self.node = None
        self.cells = {}


class Node:
    def __init__(self, kind, name, children=(), start=None, stop=None, max_exec=1,
                 priority=None, action=None):
        self.kind, self.name = kind, name
        self.children = list(children)
        self.start, self.stop = start, stop
        self.max_exec, self.priority, self.action = max_exec, priority, action
        self.parent = None
        for ch in self.children:
            ch.parent = self


class Storyboard:
    """The state machine of one storyboard over N slots."""

    def __init__(self, root, n, latches):
        self.root, self.n = root, n
        self.nodes = []
        self._index(root)
        self.state = {id(x): torch.zeros(n, dtype=torch.int8) for x in self.nodes}
        self.count = {id(x): torch.zeros(n, dtype=torch.int64) for x in self.nodes}
        self.latches = latches      # (node id, state name) -> [Latch]
        self.outcome = torch.zeros(n, dtype=torch.int8)     # OUTCOMES index
        # the parameters a story's ParameterAction sets (092 section 13): name -> [N] int64,
        # the current value and the declared one a reset restores (the compiler's dict: the
        # ParameterConditions read it at each evaluation)
        self.params, self.params0 = {}, {}
        self.test_log = []   # (t, slot, parameters): each test(...) command started, as SSv2
                             # logs it (TestCommand, custom_command_action.cpp 312-326)
        self.errors = {}     # slot -> why it ended in "error" (SSv2 behaviour not ported, or an
                             # error SSv2 itself raises there, e.g. FollowTrajectoryAction's)
        self._failed = []    # (mask, why): a lazy tick's errors (fail), named at the next check
        self.stopped = torch.zeros(n, dtype=torch.bool)     # the storyboard's StopTrigger fired
        self.ctx = None
        # a lazy tick (092 K2.2c, a device-resident run between its checks): no branch is
        # skipped for an empty mask, as testing one is a host sync; every branch is masked
        # work, so the result is the same. What a check would have raised (an element past
        # its executions in one tick) is kept in `overflow` on the device, raised by `check`
        self.lazy = False
        self.overflow = None
        # the host-action elements (Action.host) no slot can start again: each slot's outcome
        # decided, or its event complete, or an ancestor above that complete with nothing above
        # it to execute again. Not the action's own COMPLETE: Event::start restarts its actions
        # from COMPLETE (an event of more executions back in STANDBY, 243). An event leaves
        # COMPLETE only by a reset; a maneuver could by its group's next execution in SSv2
        # (ManeuverGroup::start restarts its maneuvers; the port does not yet), so above the
        # event a COMPLETE counts only where no element above it executes more than once.
        # Found at checks (one sync each); a lazy tick starts no settled element and asks the
        # host about the others (a sync each time, until they settle)
        self.host_nodes = [x for x in self.nodes if x.action is not None and x.action.host]
        self.settled = set()
        # set by compile_storyboard (094 P4): the parameters a reset may set per slot, those
        # compiled in, and the recompute of every tensor a live parameter made
        self.params_live, self.params_fixed = set(), set()
        self._rebinds, self._declared = [], {}
        # Init's actions that run in the storyboard (compile_storyboard sets them): a default
        # vehicle's AcquirePositionAction (NpcRouteAction), started by start_init
        self.init_actions = []

    def rebind(self, records, ids):
        """Slots `ids` take `records` (one each, in order) as their parameters: every tensor the
        compile made from a live parameter is recomputed for those records and written into
        those slots in place (the closures hold the same tensors), nothing compiled again.
        A record that sets a fixed parameter to a value its slot was not compiled with is the
        caller's to refuse (StartPool.check_storyboard)."""
        if not self._rebinds:
            return
        from .compile import _Params
        from .core import _OnDevice
        P = _Params(self._declared, list(records))
        for recompute, outs in self._rebinds:
            dev = next(o.device for o in outs if o is not None)
            with _OnDevice(None if dev.type == "cpu" else dev):    # as the compile ran
                new = recompute(P)
            for o, v in zip(outs, new):
                if o is None:
                    continue
                at = torch.as_tensor(ids, dtype=torch.long, device=o.device)
                o[at] = torch.as_tensor(v).to(o.device, o.dtype)

    def _index(self, x):
        self.nodes.append(x)
        for ch in x.children:
            self._index(ch)

    def fault_sensors(self):
        """The sensors the storyboard's scensim.fault actions fault, in order."""
        out = []
        for x in self.nodes:
            if isinstance(x.action, FaultAction) and not x.action.actuator \
                    and x.action.sensor not in out:
                out.append(x.action.sensor)
        return tuple(out)

    def fault_actuators(self):
        """The (kind, target) of the storyboard's actuator faults (scensim #196), in order."""
        out = []
        for x in self.nodes:
            if isinstance(x.action, FaultAction) and x.action.actuator:
                key = (x.action.kind, x.action.sensor)
                if key not in out:
                    out.append(key)
        return tuple(out)

    def by_name(self, kind, name):
        for x in self.nodes:
            if x.kind == kind and x.name == name:
                return x
        return None

    def resolve(self, ref, frame):
        """A StoryboardElementStateCondition's element: `ref` resolved from `frame`, the node
        whose trigger holds the condition (an event, an act or the storyboard), as SSv2
        resolves it (scensim_sampler.scope, scensim #194): outward through the enclosing
        elements, never into a sibling's; a prefixed name through the frames it names. The
        nearest element of that name, whatever its kind. StoryboardError with SSv2's words
        where SSv2's preprocessor refuses it."""
        from scensim_sampler import scope
        try:
            return scope.resolve(ref, frame)
        except scope.ScopeError as e:
            raise StoryboardError(str(e)) from None

    def conditions(self):
        out = []
        for x in self.nodes:
            for t in (x.start, x.stop):
                if t is not None:
                    out += t.conditions()
        return out

    # --- per slot ---------------------------------------------------------------------------

    def reset(self, mask):
        self.settled = set()      # a reset slot can start them again
        for x in self.nodes:
            self.state[id(x)] = torch.where(mask, torch.zeros_like(self.state[id(x)]),
                                            self.state[id(x)])
            self.count[id(x)] = torch.where(mask, torch.zeros_like(self.count[id(x)]),
                                            self.count[id(x)])
            if x.action is not None:
                x.action.reset(mask)
        for c in self.conditions():
            c.reset(mask)
        for ls in self.latches.values():
            for latch in ls:
                latch.reset(mask)
        for k in self.params:
            self.params[k] = torch.where(mask, self.params0[k], self.params[k])
        self.outcome = torch.where(mask, torch.zeros_like(self.outcome), self.outcome)
        self.stopped = self.stopped & ~mask
        for k in [k for k in self.errors if bool(mask[k])]:
            del self.errors[k]
        self._failed = [(m & ~mask, why) for m, why in self._failed]

    def start_init(self, ctx, mask):
        """Init's actions for the slots in `mask`, at their reset: SSv2 runs Init before the
        story's first evaluation. Outside `_start` and its absent-entity check: an entity Init
        routes is one Init placed, so present here, except an optional entity (scensim.present)
        where it is absent: seats drop its Init Privates, the route with them."""
        if not self.init_actions:
            return
        self.ctx = ctx
        go = mask & (self.outcome == 0)
        present = ctx.run.present
        for a in self.init_actions:
            a.reset(mask)
            a.start(self, go & present[:, a.ents].all(1))

    def tick(self, ctx):
        """Evaluate the storyboard once for every live slot."""
        self.ctx = ctx
        if self.overflow is None:
            self.overflow = torch.zeros((), dtype=torch.bool, device=self.outcome.device)
        live = self.outcome == 0
        if self._some(live):
            self.evaluate(self.root, live)
        return self.outcome

    def _some(self, mask):
        """Whether any slot is in `mask`; on a lazy tick, yes (no sync: the work is masked)."""
        return True if self.lazy else bool(mask.any())

    def check(self):
        """Raise what the lazy ticks since the last check would have (one host sync)."""
        failed, self._failed = self._failed, []
        for m, why in failed:
            for k in torch.nonzero(m).flatten().tolist():
                self.errors.setdefault(k, why(k) if callable(why) else why)
        if self.overflow is not None and bool(self.overflow):
            raise StoryboardError("an element ran more than its executions in one tick (a "
                                  "lazy tick since the last check; rerun from the same seed "
                                  "with sync_every=1 to name it)")
        for x in self.host_nodes:
            if id(x) in self.settled:
                continue
            done = self.outcome != 0
            a = x.parent if x.kind == "action" else x
            first = True
            while a is not None:
                once_above = all(u.max_exec <= 1 for u in _above(a))
                if first or once_above:
                    done = done | (self.state[id(a)] == COMPLETE)
                first = False
                a = a.parent
            if bool(done.all()):
                self.settled.add(id(x))

    @property
    def complete(self):
        """[N]: the storyboard reached its completeState (all stories done, or stopped)."""
        return self.state[id(self.root)] == COMPLETE

    def end_slot(self, mask, outcome, why=None):
        mask = mask & (self.outcome == 0)
        if outcome == "error":
            for k in torch.nonzero(mask).flatten().tolist():
                self.errors[k] = why
        self.outcome = torch.where(mask, torch.full_like(self.outcome, OUTCOMES.index(outcome)),
                                   self.outcome)

    def fail(self, mask, why):
        """An error SSv2 throws in the slots of `mask` (a SemanticError, getEntity's "does not
        exist"): each live one ends as an error naming `why`, a text or a function of the slot
        that writes one (from what it kept of the tick). The outcome is set on the device; the
        message is written now on an eager tick (the one host read), at the next check on a
        lazy one."""
        mask = mask & (self.outcome == 0)
        self.outcome = torch.where(mask, torch.full_like(self.outcome, OUTCOMES.index("error")),
                                   self.outcome)
        if self.lazy:
            self._failed.append((mask, why))
            return
        for k in torch.nonzero(mask).flatten().tolist():
            self.errors.setdefault(k, why(k) if callable(why) else why)

    # --- SSv2's StoryboardElement::evaluate, per slot ----------------------------------------

    def _emit(self, x, state, mask):
        for latch in self.latches.get((id(x), state), ()):
            latch.seen = latch.seen | mask

    def _set(self, x, value, mask):
        self.state[id(x)] = torch.where(mask, torch.full_like(self.state[id(x)], value),
                                        self.state[id(x)])

    def override(self, x, mask):
        st = self.state[id(x)]
        m = mask & (st != STANDBY) & (st != STOPPING)
        if self._some(m):
            self._set(x, STOPPING, m)
            self._emit(x, "stopTransition", m)
            if x is self.root:
                self.stopped = self.stopped | m

    def accomplished(self, x, mask):
        if x.action is not None:
            return x.action.done & mask
        out = mask.clone()
        for ch in x.children:
            out = out & (self.state[id(ch)] == COMPLETE)
        return out

    def evaluate(self, x, mask):
        mask = mask & (self.outcome == 0)
        if x.stop is not None and self._some(mask):
            self.override(x, x.stop.evaluate(self.ctx, mask))
        m = mask
        # an end re-dispatches the slots that went back to standby: SSv2 loops as long as the
        # element accomplishes at once, at most its executions (243); one pass more ends it
        # (an element of one execution never goes again: its count is 1 once it started, so a
        # lazy tick makes the one pass)
        for _ in range(max(1, x.max_exec) + 1):
            if not self._some(m):
                return
            st = self.state[id(x)]
            sb = m & (st == STANDBY)
            if self._some(sb):
                go = sb if x.start is None else x.start.evaluate(self.ctx, sb)
                if self._some(go):
                    self._start(x, go)
            run = m & (self.state[id(x)] == RUNNING) & (self.outcome == 0)
            again = torch.zeros_like(m)
            joint = self.lazy and x.action is None
            if joint:
                # a lazy tick takes both branches: the children once over the running slots and
                # the stopping ones together (disjoint, and every step masked per slot, so the
                # same as the two passes; two would evaluate the children twice a level). The
                # stopping slots' children overridden first, each before it is evaluated, as
                # the stopping branch does
                stp0 = m & (self.state[id(x)] == STOPPING)
                notacc0 = stp0 & ~self.accomplished(x, stp0)
                for ch in x.children:
                    self.override(ch, notacc0)
                    self.evaluate(ch, run | notacc0)
            if self._some(run):
                if x.action is not None:
                    x.action.run(self, run)
                elif not joint:
                    for ch in x.children:
                        self.evaluate(ch, run)
                run = run & (self.outcome == 0)
                acc = self.accomplished(x, run)
                if self._some(acc):
                    self._emit(x, "endTransition", acc)
                    more = acc & (self.count[id(x)] < x.max_exec)
                    self._set(x, STANDBY, more)
                    self._set(x, COMPLETE, acc & ~more)
                    self._emit(x, "standbyState", more)
                    self._emit(x, "completeState", acc & ~more)
                    again = more
            stp = m & (self.state[id(x)] == STOPPING)
            if joint:
                self._set(x, COMPLETE, stp0)       # its children done above
                self._emit(x, "completeState", stp0)
            elif self._some(stp):
                notacc = stp & ~self.accomplished(x, stp)
                if self._some(notacc):
                    if x.action is not None:
                        x.action.stop(self, notacc)
                    for ch in x.children:
                        self.override(ch, notacc)
                        self.evaluate(ch, notacc)
                self._set(x, COMPLETE, stp)
                self._emit(x, "completeState", stp)
            m = again
            if self.lazy and x.max_exec <= 1:
                break
        if self.lazy:
            self.overflow = self.overflow | m.any()
            return
        raise StoryboardError(f"{x.kind} {x.name!r}: more than its {x.max_exec} executions in "
                              "one tick")

    def _start(self, x, go):
        """startTransition, start(), runningState (and the execution counted)."""
        self._emit(x, "startTransition", go)
        if x.kind == "maneuverGroup":
            # ManeuverGroup::start (maneuver_group.cpp 53-60): every maneuver to startTransition,
            # its callbacks firing now, before the group runs any of them, and complete ones
            # included: a later execution restarts each (it reruns no event: they are complete),
            # so it goes running, counts an execution and ends complete again in this tick, as
            # SSv2's (issue 190)
            for ch in x.children:
                self._emit(ch, "startTransition", go)
                self._set(ch, STANDBY, go & (self.state[id(ch)] == COMPLETE))
        if x.kind == "event":
            if x.priority == "override" and x.parent is not None:
                # Maneuver::overrideEvents: every event of the maneuver, this one too (in its
                # startTransition, so its stopTransition fires; it goes running all the same);
                # the others are evaluated when the maneuver next runs them
                self._emit(x, "stopTransition", go)
                for sib in x.parent.children:
                    if sib is not x:
                        self.override(sib, go)
            for ch in x.children:     # Event::start: its actions to startTransition, run again
                self._start(ch, go)
        if x.action is not None:
            go_a = go
            for i, name in x.action.private:
                # a PrivateAction on an entity not in the entity manager (never added, or
                # deleted): its start reaches getEntity, which throws (entity_manager.cpp 292-298)
                gone = go_a & ~self.ctx.run.present[:, i]
                self.fail(gone, f'Entity : "{name}" does not exist.')
                go_a = go_a & ~gone
            if not (x.action.host and self.lazy):
                x.action.start(self, go_a)
            elif id(x) not in self.settled and bool(go_a.any()):   # settled: go is empty
                x.action.start(self, go_a)
        self._set(x, RUNNING, go)
        self.count[id(x)] = torch.where(go, self.count[id(x)] + 1, self.count[id(x)])
        self._emit(x, "runningState", go)


def _above(x):
    """The elements above `x`, its parent first."""
    out, a = [], x.parent
    while a is not None:
        out.append(a)
        a = a.parent
    return out


class Latch:
    """StoryboardElementStateCondition's current_state, per slot: seen once, true for good."""

    def __init__(self, n):
        self.seen = torch.zeros(n, dtype=torch.bool)

    def reset(self, mask):
        self.seen = self.seen & ~mask


# --- actions --------------------------------------------------------------------------------

class Action:
    # an action whose start computes on the host (a lane change's curve, a route goal's
    # route): a lazy tick starts it only when a slot does, at one sync (Storyboard._start)
    host = False
    # the actors that may be absent, [(entity column, name)]: a PrivateAction's start on one
    # absent is SSv2's "does not exist" error (Storyboard._start); set by the compiler
    private = ()

    def __init__(self, n):
        self.done = torch.zeros(n, dtype=torch.bool)

    def reset(self, mask):
        self.done = self.done & ~mask

    def start(self, sb, go):
        self.done = self.done & ~go

    def run(self, sb, mask):
        pass

    def stop(self, sb, mask):
        pass


class Instant(Action):
    """An action that ends as it starts: EnvironmentAction (its rendering is a condition the
    environment declared), the no-op command, an Init-only form."""

    def start(self, sb, go):
        self.done = self.done | go


class RoadConditionAction(Instant):
    """An EnvironmentAction with a RoadCondition: it ends as it starts, as SSv2's
    (environment_action.cpp 36-38), and from that tick its slots run on its condition
    (`BatchRun.road`, scensim_batch.road): the whole road state, replacing the last, as the
    Isaac world server takes it. `states`: N `(surfaces.RoadCondition, the map)`, compiled."""

    host = True     # the road state is per slot on the host: a lazy tick starts it only when
                    # some slot goes (one sync), and a run without one makes none

    def __init__(self, n, states):
        super().__init__(n)
        self.states = states

    def start(self, sb, go):
        super().start(sb, go)
        mask = go.tolist()
        if any(mask):
            sb.ctx.run.road.set(mask, self.states)


class TestCommand(Instant):
    """SSv2's `test(...)` command (custom_command_action.cpp 312-326): it logs its parameters
    and ends as it starts. The batch logs them to `Storyboard.test_log` per slot."""

    host = True     # the log is the host's: a lazy tick syncs only when some slot starts it

    def __init__(self, n, parameters):
        super().__init__(n)
        self.parameters = parameters

    def start(self, sb, go):
        super().start(sb, go)
        mask = go.tolist()
        if any(mask):
            t = sb.ctx.t.tolist()
            sb.test_log.extend((t[k], k, self.parameters) for k, g in enumerate(mask) if g)


class FaultAction(Instant):
    """`scensim.fault` (scensim #198, sensor-faults.md section 4; #196, actuator-faults.md
    section 3): it ends as it starts, as every CustomCommand (SSv2 waits for the command, which
    returns once the fault is applied), and from that tick the run faults its slots
    (`BatchRun.faults`, scensim_batch.faults). A sensor fault masks the readings stamped in
    (now, now + duration]; an actuator fault hands the ECU component its ActuatorFaults for the
    steps applied in that window. `kind` and `sensor` (the line's sensor or target) are the
    same in every slot; `duration` [N] s, `value` [N] (the kind's parameter; None for a kind
    without one)."""

    def __init__(self, n, kind, sensor, duration, value=None):
        super().__init__(n)
        self.kind, self.sensor, self.duration, self.value = kind, sensor, duration, value

    @property
    def actuator(self):
        return self.kind != "sensor_dropout"

    def start(self, sb, go):
        super().start(sb, go)
        if self.actuator:
            sb.ctx.run.faults.start_actuator(self.kind, self.sensor, go, sb.ctx.t,
                                             self.duration, self.value)
        else:
            sb.ctx.run.faults.start(self.sensor, go, sb.ctx.t, self.duration)


class ParameterSet(Instant):
    """A ParameterAction's SetAction on an integer parameter: SSv2's ParameterSetAction::start
    writes it at once (parameter_set_action.cpp 37-61) and the action ends as it starts
    (parameter_action.cpp 34); a ParameterCondition later in this frame's evaluation reads it."""

    def __init__(self, n, name, values):
        super().__init__(n)
        self.name, self.values = name, values       # values [N] int64

    def start(self, sb, go):
        super().start(sb, go)
        sb.params[self.name] = torch.where(go, self.values, sb.params[self.name])


class AddEntity(Instant):
    """SSv2's AddEntityAction (add_entity_action.cpp 48-183): where the entity was already added
    (`BatchRun.added`, the sticky is_added) a SemanticError, an error; elsewhere it is added and
    present, at its add position (the compile's pose for it: BatchRun.spawn), its controller the
    compile's and, for a vehicle, its out-of-range job armed (it is stepped and checked from
    now). Ends as it starts."""

    def __init__(self, n, entity, name):
        super().__init__(n)
        self.entity, self.name = entity, name

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        i = self.entity
        again = go & run.added[:, i]
        sb.fail(again, f'Applying action AddEntityAction to an entity "{self.name}" that has '
                       'already been added.')
        ok = go & ~again
        run.added[:, i] = run.added[:, i] | ok
        run.present[:, i] = run.present[:, i] | ok
        run.spawn(ok, i)


class DeleteEntity(Instant):
    """SSv2's DeleteEntityAction, API::despawn (delete_entity_action.cpp 22-25): the entity is
    no longer present; deleting one absent is a no-op, and `added` stays (a later add is an
    error, a SpeedCondition on it is "does not exist"). Ends as it starts."""

    def __init__(self, n, entity):
        super().__init__(n)
        self.entity = entity

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        run.present[:, self.entity] = run.present[:, self.entity] & ~go


class Exit(Instant):
    def __init__(self, n, outcome):
        super().__init__(n)
        self.outcome = outcome

    def start(self, sb, go):
        super().start(sb, go)
        sb.end_slot(go, self.outcome)


class GoalAction(Instant):
    """The ego's AcquirePositionAction or AssignRouteAction: the slot's route goal from now
    (BatchRun.route), for the policy; it ends as it starts."""
    host = True

    def __init__(self, n, waypoints):
        super().__init__(n)
        self.waypoints = waypoints          # [(x [N], y [N], yaw [N])]

    def start(self, sb, go):
        super().start(sb, go)
        sb.ctx.run.route.set(go, self.waypoints)


GOAL_OFF_LANE = "Goal of the vehicle entity should be on lane."   # vehicle_entity.cpp 198


class SignalStateAction(Instant):
    """TrafficSignalStateAction (traffic_signal_state_action.cpp): SSv2's
    setConventionalTrafficLightsState on its light or element, clear then add; it ends as it
    starts. Compiled to its lights' columns and their stop flag (traffic_signals.BatchSignals)."""

    ents = ()

    def __init__(self, n, signals, cols, value):
        super().__init__(n)
        self.signals, self.cols, self.value = signals, cols, value

    def start(self, sb, go):
        super().start(sb, go)
        self.signals.apply_set(self.cols, self.value, go)


class SignalControllerAction(Instant):
    """TrafficSignalControllerAction (traffic_signal_controller_action.cpp): the controller's
    changePhaseTo now; it ends as it starts."""

    ents = ()

    def __init__(self, n, signals, controller, phase):
        super().__init__(n)
        self.signals, self.i, self.k = signals, controller, phase

    def start(self, sb, go):
        super().start(sb, go)
        self.signals.apply_jump(self.i, self.k, sb.ctx.t, go)


def signal_action(n, signals, el, where, P):
    """An InfrastructureAction's TrafficSignalAction, compiled, or the refusal by name."""
    from .compile import CompileError, _fixed
    tsa = el.find("TrafficSignalAction")
    kind = next(iter(tsa), None) if tsa is not None else None
    try:
        if kind is not None and kind.tag == "TrafficSignalStateAction":
            name = _fixed(P, kind.get("name", ""), where + "/@name")
            state = _fixed(P, kind.get("state", ""), where + "/@state")
            return SignalStateAction(n, signals, *signals.set_cols(name, state))
        if kind is not None and kind.tag == "TrafficSignalControllerAction":
            i, k = signals.jump_index(
                _fixed(P, kind.get("trafficSignalControllerRef", ""), where),
                _fixed(P, kind.get("phase", ""), where))
            return SignalControllerAction(n, signals, i, k)
    except (CompileError, ValueError) as e:
        raise StoryboardError(f"{where}: {e}") from None
    raise _pending(where, f"InfrastructureAction/{getattr(kind, 'tag', 'empty')}")


ASSIGN_MATCHING = 1.0   # toCanonicalizedLaneletPose's matching distance for a waypoint


class NpcRouteAction(Instant):
    """SSv2's AcquirePositionAction on default vehicles (roadmap 092, K2.3's remainder). It ends
    as it starts (acquire_position_action.hpp 42-46). At its start, per slot, SSv2 matches the
    goal to a lanelet with its heading, crosswalks excluded, and throws "Goal of the vehicle
    entity should be on lane." when none matches; a vehicle on a lanelet then gets the
    waypoint, one off every lanelet none (vehicle_entity.cpp 178-200). The route is lanelet2's
    shortest path without lane changes (world.lane_path); past its end, and on arrival, the
    default followers. Here: the off-lane goal ends the slot, outcome error, with SSv2's
    message; otherwise each vehicle on a lanelet gets the waypoint (DefaultVehicles.assign:
    SSv2's RoutePlanner, scensim_batch.route_planner, its route kept through re-plans).
    AssignRouteAction (`kind`) is the same over its waypoints (assign_route_action.cpp 57-101,
    vehicle_entity.cpp 202-215): a WorldPosition matched at 1.0 m (none: SSv2's "could not be
    approximated to the proper Lane", the slot's error), a LanePosition as given (`lanes`).
    `waypoints`: [(x [N], y [N], yaw [N])].
    """
    host = True

    def __init__(self, n, cols, ents, names, waypoints, lanes=None,
                 kind="AcquirePositionAction"):
        super().__init__(n)
        self.cols, self.ents, self.names = cols, ents, names
        self.waypoints, self.kind = waypoints, kind
        self.lanes = lanes or [None] * len(waypoints)

    def _match(self, world, k, j):
        """Waypoint j of slot k as (lanelet, s), or the error that ends the slot."""
        lanes = self.lanes[j]
        if lanes is not None:
            return (int(lanes[0][k]), float(lanes[1][k])), None
        x, y, yaw = (float(v[k]) for v in self.waypoints[j])
        if self.kind == "AcquirePositionAction":
            g = world.lanelet_pose(x, y, yaw)
            return (g[:2] if g else None), (None if g else GOAL_OFF_LANE)
        g = world.lanelet_pose(x, y, yaw, matching_distance=ASSIGN_MATCHING)
        if g is None:
            return None, (f"The specified WorldPosition = [{x}, {y}, 0] could not be "
                          "approximated to the proper Lane. (simulator_core.hpp 95-113)")
        return g[:2], None

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        world = run.world
        for k in torch.nonzero(go).flatten().tolist():
            one = torch.zeros_like(go)
            one[k] = True
            wps, why = [], None
            for j in range(len(self.waypoints)):
                w, why = self._match(world, k, j)
                if why:
                    break
                wps.append((int(w[0]), float(w[1])))
            if why:
                sb.end_slot(one, "error", f"{self.kind} on {self.names[0]!r}: {why}")
                continue
            veh = run.vehicles
            for d, i in zip(self.cols, self.ents):
                x, y, yaw = (float(run.obs[q][k, i]) for q in ("x", "y", "yaw"))
                veh.assign(k, d, wps, x, y, yaw)


DEFAULT_LANECHANGE_DISTANCE = 20.0   # lane_change::Parameter::default_lanechange_distance


class LaneChangeAction(Action):
    """SSv2's LaneChangeAction on default vehicles. The interpreter maps the dynamics shape
    linear to LINEAR and every other (cubic, sinusoidal, step) to CUBIC, the dimension rate to
    LATERAL_VELOCITY, time to TIME, distance to LONGITUDINAL_DISTANCE, the policy FORCE. It is
    accomplished as it starts: SSv2 reads the actor's current behaviour (lane_change or not)
    from the behaviour tree's last tick, which ran before the request, so the latch is set at
    once while the vehicle goes on changing lanes.

    The geometry is route::laneChangeTrajectory's, through the world adapter (each map query by
    name, docs: batch-executor.md section 6): the along pose at the dimension's distance (20 m
    but for a distance dimension), the target centreline's crossing between offsets +5 and -5
    there, the goal on the target lanelet at that s and the target offset, a Hermite curve with
    tangents of half the start-to-goal distance (CUBIC: the start heading and the target
    lanelet's tangent; LINEAR: the chord), and the forced speed: length / T (time), length /
    (lateral offset / rate) (rate), the current speed (distance), clamped to [0, target speed]
    when a SpeedAction set one."""
    host = True

    def __init__(self, n, actors, names, shape, dimension, value, target):
        super().__init__(n)
        self.actors, self.names = actors, names
        self.shape = "LINEAR" if shape == "linear" else "CUBIC"
        self.dimension = {"rate": "LATERAL_VELOCITY", "time": "TIME",
                          "distance": "LONGITUDINAL_DISTANCE"}[dimension]
        self.value, self.target = value, target       # target(ctx, k, lane) -> (lane, offset)

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        veh, world = run.vehicles, run.world
        for k in torch.nonzero(go).flatten().tolist():
            for d in self.actors:
                x, y, h = (float(t[k, d]) for t in veh.poses())
                lp = world.lanelet_pose(x, y, h)
                if lp is None:
                    continue     # BT FAILURE: not on a lanelet; the request stays unmet
                lane, s0, off0 = lp
                to = self.target(sb.ctx, k, lane)
                if to is None or not world.can_change_lane(lane, to[0]):
                    continue
                self._begin(run, veh, world, k, d, (lane, s0, off0), to, float(self.value[k]))
        self.done = self.done | go        # accomplished at once, as in SSv2

    def _begin(self, run, veh, world, k, d, frm, to, value):
        lane, s0, off0 = frm
        to_lane, to_off = to
        dist = value if self.dimension == "LONGITUDINAL_DISTANCE" else DEFAULT_LANECHANGE_DISTANCE
        a_lane, a_s = world.along_lanelet(lane, s0, dist)
        pt = lambda ln, s_, o: tuple(float(q) for q in world.lane_pose(   # noqa: E731
            [ln], torch.tensor([s_], dtype=torch.float64), torch.tensor([o], dtype=torch.float64)))
        left = pt(a_lane, a_s, off0 + 5.0)[:2]
        right = pt(a_lane, a_s, off0 - 5.0)[:2]
        to_s = world.collision_s(to_lane, left, right)
        if to_s is None:
            return
        fx, fy, fh = pt(lane, s0, off0)
        gx, gy, gh = pt(to_lane, to_s, to_off)
        size = math.hypot(gx - fx, gy - fy) * 0.5
        if self.shape == "CUBIC":
            v0 = (size * math.cos(fh), size * math.sin(fh))
            tx, ty = world.tangent(to_lane, to_s)
            v1 = (tx * size, ty * size)
        else:
            v0 = (gx - fx, gy - fy)
            v1 = v0
        t64 = lambda q: torch.tensor(q, dtype=torch.float64)               # noqa: E731
        coef = npc.hermite_coefficients(t64((fx, fy)), t64((gx, gy)), t64(v0), t64(v1))
        length = float(npc.hermite_length(coef))
        if self.dimension == "TIME":
            v = length / value
        elif self.dimension == "LATERAL_VELOCITY":
            # the goal's lateral offset from the along pose at the default distance
            b_lane, b_s = world.along_lanelet(lane, s0, DEFAULT_LANECHANGE_DISTANCE)
            bx, by, bh = pt(b_lane, b_s, off0)
            lat = abs(-math.sin(bh) * (gx - bx) + math.cos(bh) * (gy - by))
            v = length / (lat / value)
        else:
            v = float(veh.v[k, d])
        tgt = float(veh.target[k, d])
        if not math.isnan(tgt):
            v = min(max(v, 0.0), tgt)
        veh.lc[k, d] = True
        veh.lc_started = True
        veh.lc_coef[k, d] = coef
        veh.lc_len[k, d], veh.lc_s[k, d], veh.lc_v[k, d] = length, 0.0, v
        veh.lc_to_s[k, d] = to_s
        veh.lc_to_lane[k][d] = to_lane


class SpeedAction(Action):
    """SSv2's SpeedAction on default vehicles (`actors`: their columns in BatchRun.vehicles)."""

    def __init__(self, n, actors, entity_cols, shape, dimension, value, target, relative=False):
        super().__init__(n)
        self.actors, self.cols = actors, entity_cols
        self.shape, self.dimension, self.value = shape, dimension, value
        self.target = target                     # fn(ctx) -> [N] absolute target at start
        self.relative = relative                 # a RelativeTargetSpeed (not continuous)
        self.goal = torch.zeros(n, dtype=torch.float64)
        self.reached = torch.zeros(n, len(actors), dtype=torch.bool)

    def reset(self, mask):
        super().reset(mask)
        self.reached = self.reached & ~mask[:, None]

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        veh = run.vehicles
        goal = self.target(sb.ctx)
        self.goal = torch.where(go, goal, self.goal)
        self.reached = self.reached & ~go[:, None]
        # a step, or a change over a time of at most machine epsilon (EntityBase::
        # requestSpeedChangeWithTimeConstraint turns that into a step); per slot
        stepping = torch.full_like(go, self.shape == "step")
        if self.dimension == "time":
            stepping = stepping | (self.value.abs() <= EPS)
        for a in self.actors:
            m = go[:, None] & (torch.arange(veh.v.shape[1]) == a)[None, :]
            if not sb._some(m):
                continue
            tgt = goal[:, None].expand_as(veh.v)
            v = veh.v
            if run.vjobs:
                # its LINEAR_VELOCITY job inactivates a continuous relative one, whose cleanup
                # does nothing (job_list.cpp 22-32); a relative target already reached appends
                # none (requestSpeedChange's isTargetSpeedReached && !continuous)
                ends = m & (run.vjob == 3)
                if self.relative:
                    ends = ends & ((v - tgt).abs() > REACHED)
                run.vjob = torch.where(ends, torch.zeros_like(run.vjob), run.vjob)
            # SSv2 (our fork, issue 219) hands `rate` to the entity as LONGITUDINAL_ACCELERATION
            # and `time` as TIME; a non-step `distance` is refused when compiled, and a step
            # does not read its value. An absolute target is continuous, so a linear change over
            # a time is the constant-acceleration change at (target - speed) / time, the speed
            # taken when the action starts (requestSpeedChangeWithTimeConstraint's LINEAR);
            # cubic is LINEAR too (DynamicsShape's `default: return {};`)
            step = m & stepping[:, None]
            lin = m & ~step
            if self.dimension == "time":
                time = torch.where(stepping, torch.ones_like(self.value), self.value)
                rate = (tgt - v) / time[:, None]
            else:
                rate = self.value[:, None].expand_as(v)
            if sb._some(step):
                veh.set_target_speed(tgt, step)
                veh.v = torch.where(step, tgt, veh.v)
            if sb._some(lin):
                veh.a = torch.where(lin, rate, veh.a)
                up = lin & (v <= tgt)
                down = lin & ~up & (v >= tgt)
                veh.c.max_acceleration = torch.where(up, rate.abs(), veh.c.max_acceleration)
                veh.c.max_deceleration = torch.where(down, rate.abs(), veh.c.max_deceleration)
                run.limit_jobs(up, down, tgt)
                veh.set_target_speed(tgt, lin)

    def run(self, sb, mask):
        if self.shape == "step":                   # SpeedAction::endsImmediately
            self.done = self.done | mask
            return
        veh = sb.ctx.run.vehicles
        idx = getattr(self, "_actors_t", None)
        if idx is None or idx.device != veh.v.device:   # once: a list index is a host copy a step
            idx = self._actors_t = torch.tensor(self.actors, dtype=torch.int64,
                                                device=veh.v.device)
        v = veh.v[:, idx]
        hit = (self.goal[:, None] - v).abs() < EPS
        self.reached = self.reached | (hit & mask[:, None])
        self.done = self.done | (mask & self.reached.all(-1))


class ContinuousRelativeSpeed(Instant):
    """A step SpeedAction to a continuous RelativeTargetSpeed with a delta, on default vehicles
    (`actors`: their columns in BatchRun.vehicles); SSv2 at f8f3a1a43. start: requestSpeedChange
    (relative, continuous) appends the continuous LINEAR_VELOCITY job, which leaves
    target_speed_ as it is now (entity_base.cpp 513-553), then setLinearVelocity(the
    reference's speed + delta) (STEP, 344-397 and 400-447). The job (BatchRun.velocity_job,
    kind 3) sets target_speed_ each POST_UPDATE from the reference's start-of-frame speed; it
    ends only when a later SpeedAction's job replaces it (job_list.cpp 22-32), since a
    reference that may be absent is refused when compiled. The action ends as it starts:
    endsImmediately is checked before the continuous target's lack of a regular ending
    (speed_action.cpp 48-109)."""

    def __init__(self, n, actors, entity_cols, ref, delta):
        super().__init__(n)
        self.actors, self.cols = actors, entity_cols
        self.ref, self.delta = ref, delta

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        veh = run.vehicles
        n, d = veh.v.shape
        speed = sb.ctx.col("v", self.ref).to(torch.float64) + self.delta
        for a in self.actors:
            m = go[:, None] & (torch.arange(d) == a)[None, :]
            if not sb._some(m):
                continue
            run.velocity_job(m, 3, ref=torch.full((n, d), self.ref, dtype=torch.int64),
                             delta=self.delta[:, None].expand(n, d).clone())
            veh.v = torch.where(m, speed[:, None].expand(n, d), veh.v)


class SpeedProfileAction(Action):
    """SSv2's SpeedProfileAction on default vehicles (`actors`: their columns in
    BatchRun.vehicles), op for op in float64. start applies the first entry; each tick run
    compares each actor's speed (getCurrentTwist().linear.x, signed) with its entry's target,
    the absolute speed or the reference's speed plus the entry's (speed_profile_action.cpp
    120-140), equal only within DBL_EPSILON (functional/equal_to.hpp 42-54), and then applies
    the next entry in the same call; done when every actor passed its last.

    An entry (apply, 52-107): the profile's finite DynamicConstraints into the vehicle's
    (applyProfileAction, simulator_core.hpp 329-343), then the speed change:
    - position, no time: requestSpeedChangeWithConstantAcceleration(target, LINEAR,
      max_acceleration's default 10, continuous): the acceleration set to 10, the AUTO limit
      job, a continuous target;
    - position, a time: requestSpeedChangeWithTimeConstraint(target, LINEAR, time): nothing
      when the speed is within 0.01 of the target; else the acceleration (target - v) / time,
      the limit job, a target released once reached within 0.01 (entity_base.cpp 270-292);
    - follow, no time (NONE): requestSpeedChange(target, continuous) only; with an entityRef
      a continuous relative job, its target set at each POST_UPDATE.
    The vehicle's constraints are clamped to its Performance as SSv2's tree does
    (npc.DefaultVehicles.limits). A timed ramp can land within 0.01 but not to DBL_EPSILON:
    the target is released, the vehicle runs to the route's speed limit, and the profile never
    leaves that entry (SSv2's own behaviour, kept: k23_speed_profile's pos)."""
    host = True
    LINEAR_ACCELERATION = 10.0     # BehaviorParameter().dynamic_constraints.max_acceleration

    def __init__(self, n, actors, mode, ref, constraints, entries):
        super().__init__(n)
        self.actors, self.mode, self.ref = actors, mode, ref
        self.constraints, self.entries = constraints, entries
        self.entry = torch.zeros(n, len(actors), dtype=torch.int64)

    def reset(self, mask):
        super().reset(mask)
        self.entry = torch.where(mask[:, None], torch.zeros_like(self.entry), self.entry)

    def _target(self, ctx, j):
        speed = self.entries[j][0]
        if self.ref is None:
            return speed
        return speed + ctx.col("v", self.ref).to(torch.float64)

    def _apply(self, sb, k, a, j):
        """Entry j for slot k, actor a (a column of BatchRun.vehicles)."""
        run = sb.ctx.run
        veh = run.vehicles
        n, d = veh.v.shape
        m = torch.zeros(n, d, dtype=torch.bool)
        m[k, a] = True
        for key, val in self.constraints.items():          # applyProfileAction
            if math.isfinite(float(val[k])):
                field = getattr(veh.c, key)
                field[k, a] = val[k]
        speed, time = self.entries[j]
        v = veh.v[k, a]
        if self.ref is not None:                             # follow, continuous, relative
            ref = torch.full((n, d), self.ref, dtype=torch.int64)
            run.velocity_job(m, 3, ref=ref, delta=speed[:, None].expand(n, d).clone())
            return
        tgt = float(speed[k])
        if self.mode == "follow":                            # NONE: the target, continuous
            run.velocity_job(m, 1, target=torch.full((n, d), tgt, dtype=torch.float64))
            return
        full = lambda x: torch.full((n, d), x, dtype=torch.float64)   # noqa: E731
        if time is None:
            acc, kind = self.LINEAR_ACCELERATION, 1
        else:
            t = float(time[k])
            if abs(tgt - float(v)) <= REACHED:              # requestSpeedChangeWithTimeConstraint
                return
            if abs(t) <= EPS:                                # STEP
                run.velocity_job(m, 2, target=full(tgt))
                veh.v[k, a] = tgt
                return
            acc, kind = (tgt - float(v)) / t, 2
        veh.a[k, a] = acc                                    # setLinearAcceleration
        up = full(float(v)) <= tgt
        down = ~up & (full(float(v)) >= tgt)
        run.accel_job(m, up, down, full(acc), full(tgt))
        run.velocity_job(m, kind, target=full(tgt))

    def start(self, sb, go):
        super().start(sb, go)
        self.entry = torch.where(go[:, None], torch.zeros_like(self.entry), self.entry)
        for k in torch.nonzero(go).flatten().tolist():
            for a in self.actors:
                self._apply(sb, k, a, 0)

    def run(self, sb, mask):
        veh = sb.ctx.run.vehicles
        last = len(self.entries)
        for k in torch.nonzero(mask).flatten().tolist():
            for c, a in enumerate(self.actors):
                j = int(self.entry[k, c])
                if j >= last:
                    continue
                tgt = self._target(sb.ctx, j)
                tgt = float(tgt[k]) if torch.is_tensor(tgt) else float(tgt)
                if abs(float(veh.v[k, a]) - tgt) < EPS:
                    self.entry[k, c] = j + 1
                    if j + 1 < last:
                        self._apply(sb, k, a, j + 1)
            if bool((self.entry[k] >= last).all()):
                self.done[k] = True


class PedestrianSpeed(Instant):
    """A step SpeedAction on default pedestrians: their speed and target at once."""

    def __init__(self, n, entities, speed):
        super().__init__(n)
        self.entities, self.speed = entities, speed

    def start(self, sb, go):
        super().start(sb, go)
        sb.ctx.run.trajectories.set_speed(go, self.entities, self.speed)


class PedestrianSpeedChange(Action):
    """A non-step SpeedAction on default pedestrians to an absolute speed (scensim issue 299;
    ped_speed holds SSv2's flow): a slot whose change is over a time of at most epsilon steps
    (PedestrianSpeed's), the others change linearly at the rate, or at (target - speed) / time
    from the speed at the start (requestSpeedChangeWithTimeConstraint's LINEAR). It ends when
    each pedestrian's speed equals the target (SpeedAction::accomplished, to epsilon, as
    SpeedAction's). On the host: the rates name the constraint sets the torch rows' loop bounds
    must cover."""
    host = True

    def __init__(self, n, entities, shape, dimension, value, speed):
        super().__init__(n)
        self.entities, self.shape, self.dimension = entities, shape, dimension
        self.value, self.speed = value, speed
        self.reached = torch.zeros(n, len(entities), dtype=torch.bool)

    def reset(self, mask):
        super().reset(mask)
        self.reached = self.reached & ~mask[:, None]

    def start(self, sb, go):
        super().start(sb, go)
        tr = sb.ctx.run.trajectories
        self.reached = self.reached & ~go[:, None]
        stepping = torch.full_like(go, self.shape == "step")
        if self.dimension == "time":
            stepping = stepping | (self.value.abs() <= EPS)
        step, lin = go & stepping, go & ~stepping
        if bool(step.any()):
            tr.set_speed(step, self.entities, self.speed)
        if bool(lin.any()):
            speed = {i: sb.ctx.col("v", i).clone() for i in self.entities}
            rates = []
            for i in self.entities:
                if self.dimension == "time":
                    time = torch.where(stepping, torch.ones_like(self.value), self.value)
                    rate = (self.speed - speed[i]) / time
                else:
                    rate = self.value.expand_as(self.speed)
                tr.linear_speed(lin, [i], rate, self.speed, speed)
                rates += rate[lin].tolist()
            tr.add_bounds(ped_speed.PedestrianJobs.sets(rates))

    def run(self, sb, mask):
        for a, i in enumerate(self.entities):
            hit = (self.speed - sb.ctx.col("v", i)).abs() < EPS
            self.reached[:, a] = self.reached[:, a] | (hit & mask)
        self.done = self.done | (mask & self.reached.all(-1))


class FollowTrajectoryAction(Action):
    """SSv2's FollowTrajectoryAction on default vehicles and pedestrians: one row of
    follow_trajectory_torch.Rows per slot and actor, set from the actor's pose and speed at the
    tick it starts (on the host) and stepped in each entity update after it (trajectories.py).
    Done in a slot when every actor's is (the port's `done`: SSv2's completeState tick).
    `vertices`: [(x [N], y [N], time [N] or None)]; `timing`: relative or absolute. `host`: the
    start reads each slot it starts on the host; the run's engine clears it where an action
    can start on the device, every slot at once (trajectories.TorchTrajectories, sync-free and
    no lanelets)."""
    start_on_device = True      # the engine may clear `host`

    def __init__(self, n, entities, vertices, timing, closed):
        super().__init__(n)
        self.entities, self.vertices, self.timing, self.closed = \
            entities, vertices, timing, closed
        self.host = True

    def start(self, sb, go):
        super().start(sb, go)
        run = sb.ctx.run
        if not self.host:
            run.trajectories.start_masked(go, self.entities, self.vertices, self.timing,
                                          self.closed, sb.ctx.t, self)
            return
        for k in torch.nonzero(go).flatten().tolist():
            verts = [[float(x[k]), float(y[k]), 0.0, None if t is None else float(t[k])]
                     for x, y, t in self.vertices]
            for i in self.entities:
                run.trajectories.start(k, i, verts, self.timing, self.closed,
                                       float(sb.ctx.t[k]), self)

    def run(self, sb, mask):
        self.done = self.done | (mask & sb.ctx.run.trajectories.done(self.entities, self))

    def stop(self, sb, mask):
        sb.ctx.run.trajectories.cancel(mask, self.entities, self)


# --- compiling ------------------------------------------------------------------------------

def compile_storyboard(sb_el, ctx_info):
    """The Storyboard of a scenario's <Storyboard> element. `ctx_info`: the compile step's
    parameters, entities, world and position resolver (compile._StoryInfo). Its
    `params_live` are the parameters a reset can set per slot (rebind), `params_fixed` those
    compiled in (094 P4)."""
    from .compile import _Reads
    P = ctx_info.P
    P.reads = reads = _Reads()
    try:
        sb = _Compiler(ctx_info).storyboard(sb_el)
    finally:
        P.reads = None
    sb.params_fixed = set(reads.fixed)
    sb.params_live = set(reads.live) - sb.params_fixed
    sb._rebinds = reads.entries
    sb._declared = P.declared
    return sb


class _Compiler:
    def __init__(self, info):
        self.i = info
        self.n = info.n
        self.latches = {}
        self.pending_latches = []        # (Latch, ref, state, where, frame), bound at the end
        self._frame = None               # the element whose trigger is being compiled (#194)
        self.names = {}
        self.params = {}                 # name -> [N] int64: those a story's ParameterAction sets

    def _integers(self, text, where):
        """An attribute (literal or `$name`) as N integers, as boost::lexical_cast reads an
        Integer; anything else is refused by name (the batch takes integer parameters only)."""
        vals = self.i.P.value(text, where)
        if not all(re.fullmatch(r"[+-]?[0-9]+", str(v).strip()) for v in vals):
            bad = next(v for v in vals if not re.fullmatch(r"[+-]?[0-9]+", str(v).strip()))
            raise StoryboardError(f"{where}: {str(bad)!r} is not an integer: the batch sets and "
                                  f"compares integer parameters only")
        return torch.tensor([int(str(v).strip()) for v in vals], dtype=torch.int64)

    def _set_parameters(self, el):
        """The parameters the stories' ParameterActions set: each must be a declared integer,
        set by a SetAction; it becomes a per-slot tensor from its declared (or the slot's)
        value. Its value is then compiled in, not drawn per episode (a start pool refuses it)."""
        for story in el.findall("Story"):
            for pa in story.iter("ParameterAction"):
                name = pa.get("parameterRef")
                where = f"/Storyboard/Story[@name={story.get('name')!r}]//ParameterAction[{name}]"
                kind = next(iter(pa)).tag if len(pa) else "(empty)"
                if kind != "SetAction":
                    raise StoryboardError(f"{where}: {kind} on parameter {name!r}: the batch "
                                          f"takes a SetAction only (run it on seats)")
                if name not in self.i.P.declared:
                    raise StoryboardError(f"{where}: parameter {name!r} is not declared")
                ptype = self.i.P.declared[name][0]
                if ptype != "integer":
                    raise StoryboardError(f"{where}: parameter {name!r} is {ptype}: the batch "
                                          f"sets integer parameters only (run it on seats)")
                if name not in self.params:
                    self.params[name] = self._integers("$" + name, where)

    # elements
    def storyboard(self, el):
        self._set_parameters(el)
        stories = [self.story(s, "/Storyboard") for s in el.findall("Story")]
        fr = self._frame = _Frame()
        stop = self.trigger(el.find("StopTrigger"), "/Storyboard/StopTrigger")
        self._frame = None
        root = fr.node = Node("storyboard", "storyboard", stories, stop=stop)
        sb = Storyboard(root, self.n, self.latches)
        sb.params = self.params             # the same dict the conditions read
        sb.params0 = {k: v.clone() for k, v in self.params.items()}
        i = self.i
        sb.init_actions = [NpcRouteAction(self.n, [i.defaults.index(e)], [e], [i.names[e]], wps,
                                          lanes=lanes, kind=kind)
                           for e, wps, lanes, kind in getattr(i, "init_routes", ())]
        # Init's TrafficSignalActions, in document order (SSv2 runs Init's actions before the
        # first frame; the lights are the slot's own, reset with it)
        init = getattr(i, "init_el", None)
        for k, ga in enumerate(init.findall("Actions/GlobalAction") if init is not None else []):
            ia = ga.find("InfrastructureAction")
            if ia is not None and getattr(i, "signals", None) is not None:
                sb.init_actions.append(signal_action(
                    self.n, i.signals, ia,
                    f"/Storyboard/Init/Actions/GlobalAction[{k + 1}]/InfrastructureAction", i.P))
        for latch, ref, state, where, frame in self.pending_latches:
            try:
                x = sb.resolve(ref, frame.node)
            except StoryboardError as e:
                raise StoryboardError(f"{where}: storyboardElementRef {ref!r}: {e}") from None
            frame.cells[id(latch)][0] = x
            self.latches.setdefault((id(x), state), []).append(latch)
        return sb

    def story(self, el, where):
        here = f"{where}/Story[@name='{el.get('name')}']"
        if el.find("ParameterDeclarations/ParameterDeclaration") is not None:
            raise _pending(here, "a Story's own ParameterDeclarations")
        acts = [self.act(a, here) for a in el.findall("Act")]
        return Node("story", el.get("name"), acts)

    def act(self, el, where):
        here = f"{where}/Act[@name='{el.get('name')}']"
        mgs = [self.maneuver_group(m, here) for m in el.findall("ManeuverGroup")]
        prev, fr = self._frame, _Frame()
        self._frame = fr
        start = self.trigger(el.find("StartTrigger"), here + "/StartTrigger")
        stop = self.trigger(el.find("StopTrigger"), here + "/StopTrigger")
        self._frame = prev
        fr.node = Node("act", el.get("name"), mgs, start=start, stop=stop)
        return fr.node

    def maneuver_group(self, el, where):
        here = f"{where}/ManeuverGroup[@name='{el.get('name')}']"
        actors = el.find("Actors")
        if actors is not None and str(actors.get("selectTriggeringEntities")).lower() == "true":
            raise _pending(here, "selectTriggeringEntities=true")
        refs = [r.get("entityRef") for r in (actors.findall("EntityRef")
                                             if actors is not None else [])]
        if el.find("CatalogReference") is not None:
            raise _pending(here, "a Maneuver from a catalog")
        mans = [self.maneuver(m, here, refs) for m in el.findall("Maneuver")]
        return Node("maneuverGroup", el.get("name"), mans,
                    max_exec=self.int_(el.get("maximumExecutionCount", "1"), here))

    def maneuver(self, el, where, actors):
        here = f"{where}/Maneuver[@name='{el.get('name')}']"
        events = [self.event(e, here, actors) for e in el.findall("Event")]
        return Node("maneuver", el.get("name"), events)

    def event(self, el, where, actors):
        here = f"{where}/Event[@name='{el.get('name')}']"
        pr = el.get("priority", "parallel")
        pr = {"overwrite": "override"}.get(pr, pr)
        if pr not in ("override", "parallel"):
            raise _pending(here, f"priority {pr!r} (SSv2: skip is unimplemented)")
        acts = [self.action(a, here, actors) for a in el.findall("Action")]
        prev, fr = self._frame, _Frame()
        self._frame = fr
        start = self.trigger(el.find("StartTrigger"), here + "/StartTrigger")
        self._frame = prev
        fr.node = Node("event", el.get("name"), acts, start=start,
                       max_exec=self.int_(el.get("maximumExecutionCount", "1"), here),
                       priority=pr)
        return fr.node

    def action(self, el, where, actors):
        here = f"{where}/Action[@name='{el.get('name')}']"
        body = self.action_body(el, here, actors)
        if el.find("PrivateAction") is not None:
            body.private = [(k, a) for a in actors
                            for k in [self.i.index(a, here)] if k in self.i.absent_able]
        return Node("action", el.get("name"), action=body)

    def int_(self, text, where):
        reads = self.i.P.reads
        v = (reads.frame("fixed", lambda: self.i.P._floats(text, where)) if reads is not None
             else self.i.P.floats(text, where))     # an execution count is compiled in
        if not bool((v == v[0]).all()):
            raise _pending(where, "a maximumExecutionCount that differs between slots")
        return int(v[0])

    def fault(self, text, where):
        """A `scensim.fault` line (scensim_sampler.fault_line, seats' grammar and refusals),
        its `$parameter` values per slot. The entity must be the ego (the batch's only entity
        with sensors and actuators), the kind and the sensor or target the same in every slot;
        the duration and the value may differ."""
        from scensim_sampler import fault_line
        from .compile import CompileError
        from .faults import ECU_CHANNELS
        n, P = self.n, self.i.P
        words = text.split()
        try:
            fault_line.check_grammar(words)   # #253: key=$name only, as on seats
        except fault_line.FaultError as e:
            raise StoryboardError(f"{where}: {e}") from None
        dur, per = None, []         # per: [(key or None, word, N values)]
        for w in words[1:]:
            key, eq, val = w.partition("=")
            if key == "duration" and eq and val:
                try:
                    dur = P.floats(val, where + "@duration")
                except CompileError as e:
                    raise StoryboardError(str(e)) from None
                per.append((key, w, None))
            elif eq and val.startswith("$"):
                per.append((key, w, [str(v) for v in P.value(val, where + f"@{key}")]))
            else:
                per.append((key, w, None))
        lines = []
        for k in range(n):
            argv = words[:1]
            for key, w, vals in per:
                if key == "duration" and dur is not None:
                    argv.append(f"duration={float(dur[k])!r}")
                else:
                    argv.append(w if vals is None else f"{key}={vals[k]}")
            try:
                lines.append(fault_line.parse(argv))
            except fault_line.FaultError as e:
                raise StoryboardError(f"{where}: {e}" + (f" (slot {k})" if n > 1 else "")) \
                    from None
        kind = lines[0]["kind"]
        actuator = kind in fault_line.ACTUATOR_KINDS
        for key in ("entity", "sensor"):
            vals = list(dict.fromkeys(f[key] for f in lines))
            if len(vals) > 1:
                word = "target" if key == "sensor" and actuator else key
                raw = next(w for k_, w, _ in per if k_ == word)
                one = "faults one target" if word == "target" else f"masks one {key}"
                raise StoryboardError(
                    f"{where}: scensim.fault's {raw} is {', '.join(map(repr, vals))} across "
                    f"the slots: the batch {one} per action, the same in every slot")
        entity, sensor = lines[0]["entity"], lines[0]["sensor"]
        egos = [e.name for e in self.i.entities if e.role == "ego"]
        if entity not in egos:
            raise StoryboardError(
                f"{where}: scensim.fault entity={entity}: the batch faults the ego's "
                f"{'actuators' if actuator else 'sensors'} only ({', '.join(egos) or 'no ego'}); "
                f"the other entities have none")
        if not actuator and sensor.startswith("ecu.") and sensor not in ECU_CHANNELS:
            raise StoryboardError(f"{where}: scensim.fault sensor={sensor}: the ECU's channels "
                                  f"are {', '.join(ECU_CHANNELS)}")
        value = None
        if lines[0]["value"] is not None:
            value = torch.tensor([f["value"] for f in lines], dtype=torch.float64)
        return FaultAction(n, kind, sensor, dur, value)

    # actions
    def action_body(self, el, here, actors):
        n = self.n
        g = el.find("GlobalAction")
        if g is not None:
            pa = g.find("ParameterAction")
            if pa is not None:              # checked by _set_parameters: a SetAction, integer
                name = pa.get("parameterRef")
                return ParameterSet(n, name, self._integers(
                    pa.find("SetAction").get("value"), here + "/GlobalAction/ParameterAction"))
            env = g.find("EnvironmentAction")
            if env is not None:
                from .compile import road_condition
                states = road_condition(env, here + "/GlobalAction/EnvironmentAction", self.i.P,
                                        self.i.surface_maps, self.i.road_bases)
                if states is None:
                    return Instant(n)       # time of day, weather: the subset check's conditions
                self.i.road_used = True
                return RoadConditionAction(n, states)
            ea = g.find("EntityAction")
            if ea is not None:
                return self.entity_action(ea, here + "/GlobalAction/EntityAction")
            ia = g.find("InfrastructureAction")
            if ia is not None and self.i.signals is not None:
                return signal_action(n, self.i.signals, ia,
                                     here + "/GlobalAction/InfrastructureAction", self.i.P)
            raise _pending(here, f"GlobalAction/{next(iter(g)).tag}")
        u = el.find("UserDefinedAction/CustomCommandAction")
        if u is not None:
            t = (u.get("type") or "").strip()
            key = t.split("(")[0].strip()
            if key == "exitSuccess":
                return Exit(n, "success")
            if key == "exitFailure":
                return Exit(n, "failure")
            if key == ":":
                return Instant(n)
            if t == "scensim.fault":
                return self.fault(u.text or "", here + "/UserDefinedAction/"
                                  "CustomCommandAction[@type='scensim.fault']")
            call = function_call(t)
            if call is not None and call[0] == "test":
                return TestCommand(n, call[1])
            raise _no_process(here, t)
        p = el.find("PrivateAction")
        if p is None:
            raise _pending(here, next(iter(el)).tag if len(el) else "an empty Action")
        ra = p.find("RoutingAction")
        if ra is not None:
            kind = next(iter(ra)).tag
            if kind in EGO_GOAL and actors and all(
                    self.i.entities[self.i.index(a, here)].role == "ego" for a in actors):
                return GoalAction(n, self.waypoints(next(iter(ra)), here + "/RoutingAction/"
                                                    + kind, story=True))
            if kind == "FollowTrajectoryAction":
                return self.follow_trajectory(next(iter(ra)), here + "/RoutingAction/" + kind,
                                              actors)
            if kind in ("AcquirePositionAction", "AssignRouteAction"):
                return self.npc_route(next(iter(ra)), here + "/RoutingAction/" + kind, actors)
            raise _pending(here, f"RoutingAction/{kind}")
        lc = p.find("LateralAction/LaneChangeAction")
        if lc is not None:
            return self.lane_change(lc, here + "/PrivateAction/LateralAction/LaneChangeAction",
                                    actors)
        sp = p.find("LongitudinalAction/SpeedAction")
        if sp is not None:
            return self.speed_action(sp, here + "/PrivateAction/LongitudinalAction/SpeedAction",
                                     actors)
        spp = p.find("LongitudinalAction/SpeedProfileAction")
        if spp is not None:
            return self.speed_profile_action(
                spp, here + "/PrivateAction/LongitudinalAction/SpeedProfileAction", actors)
        first = next(iter(p), None)
        inner = next(iter(first), None) if first is not None else None
        raise _pending(here, "/".join(x.tag for x in (first, inner) if x is not None)
                       + " in the story")

    def entity_action(self, el, here):
        """An EntityAction: AddEntityAction or DeleteEntityAction on a default vehicle, a default
        pedestrian or a prop (092 section 13). An Add's position is a WorldPosition or a
        LanePosition, compiled in (fixed per slot): it is where the compile placed the entity
        (compile_scenario), so every Add of an entity the Init does not place must agree."""
        i = self.i
        ref = el.get("entityRef")
        idx = i.index(ref, here)
        kind = next(iter(el), None)
        tag = getattr(kind, "tag", "an empty EntityAction")
        role = i.entities[idx].role
        if role not in ("default", "pedestrian", "prop"):
            raise _pending(here, f"{tag} on {ref!r}, a {role} entity")
        if tag == "AddEntityAction":
            pos = kind.find("Position")
            first = next(iter(pos), None) if pos is not None else None
            if first is None or first.tag not in ("WorldPosition", "LanePosition"):
                raise _pending(here + "/AddEntityAction/Position",
                               f"an AddEntityAction at a {getattr(first, 'tag', 'missing')} "
                               "position")
            where = here + "/AddEntityAction/Position"
            reads = i.P.reads
            pose = (reads.frame("fixed", lambda: tuple(i.position(pos, where)))
                    if reads is not None else tuple(i.position(pos, where)))
            if idx in i.add_pose:
                old = i.add_pose[idx]
                if not all(bool(torch.equal(torch.as_tensor(a, dtype=torch.float64),
                                            torch.as_tensor(b, dtype=torch.float64)))
                           for a, b in zip(old, pose)):
                    raise _pending(here, f"AddEntityActions on {ref!r} at different positions "
                                         "(the batch places an added entity at one)")
            else:
                i.add_pose[idx] = pose
            return AddEntity(self.n, idx, ref)
        if tag == "DeleteEntityAction":
            return DeleteEntity(self.n, idx)
        raise _pending(here, tag)

    def _present_ref(self, idx, here, what):
        """Refuse a reference to an entity that may be absent where the batch's reading of it
        is not SSv2's (an absent entity is NaN or "does not exist" there, per construct)."""
        if idx in self.i.absent_able:
            raise _pending(here, f"{what} on {self.i.names[idx]!r}, an entity an "
                                 "AddEntityAction, a DeleteEntityAction or scensim.present "
                                 "makes absent at times")

    def lane_change(self, el, here, actors):
        i, P = self.i, self.i.P
        cols = []
        for a in actors:
            idx = i.index(a, here)
            role = i.entities[idx].role
            if role != "default":
                raise _pending(here, f"a LaneChangeAction on {a!r}, a {role} entity (it acts "
                                     "on SSv2's default vehicles)")
            cols.append(i.defaults.index(idx))
        d = el.find("LaneChangeActionDynamics")
        if d is None:
            raise StoryboardError(f"{here}: no LaneChangeActionDynamics")
        shape, dim = d.get("dynamicsShape"), d.get("dynamicsDimension")
        if dim not in ("rate", "time", "distance"):
            raise StoryboardError(f"{here}: dynamicsDimension {dim!r}")
        value = P.floats(d.get("value"), here + "/LaneChangeActionDynamics@value")
        offset = P.floats(el.get("targetLaneOffset") or "0", here + "@targetLaneOffset")
        t = el.find("LaneChangeTarget")
        ab = t.find("AbsoluteTargetLane") if t is not None else None
        rel = t.find("RelativeTargetLane") if t is not None else None
        if ab is not None:
            lanes = P.value(ab.get("value"), here + "/.../AbsoluteTargetLane@value")
            target = lambda ctx, k, lane: (int(float(lanes[k])), float(offset[k]))  # noqa: E731
        elif rel is not None:
            ref = rel.get("entityRef")
            ref_i = i.index(ref, here)
            self._present_ref(ref_i, here, "a RelativeTargetLane")
            shift = P.floats(rel.get("value"), here + "/.../RelativeTargetLane@value")

            def target(ctx, k, lane, ref_i=ref_i, shift=shift):
                run = ctx.run
                rx, ry, rh = (float(ctx.col(q, ref_i)[k]) for q in ("x", "y", "yaw"))
                lp = run.world.lanelet_pose(rx, ry, rh)
                if lp is None:
                    raise StoryboardError(f"{here}: {ref!r} is not on a lanelet")
                n_ = int(shift[k])
                to = run.world.adjacent_lane(lp[0], "left" if n_ > 0 else "right", abs(n_)) \
                    if n_ != 0 else lp[0]
                if to is None:
                    raise StoryboardError(f"{here}: no lane {n_:+d} from {ref!r}'s lanelet")
                return int(to), float(offset[k])
        else:
            raise StoryboardError(f"{here}: no LaneChangeTarget")
        for need in ("lanelet_pose", "can_change_lane", "along_lanelet", "collision_s",
                     "tangent", "adjacent_lane"):
            if not hasattr(i.world, need):
                raise _pending(here, f"a world adapter without {need} (lane changes read the "
                                     "lanelet map)")
        names = [i.entities[i.defaults[c]].name for c in cols]
        return LaneChangeAction(self.n, cols, names, shape, dim, value, target)

    def speed_profile_action(self, el, here, actors):
        """SpeedProfileAction on SSv2's default vehicles (openscenario_interpreter
        syntax/speed_profile_action.cpp). Ported: followingMode position (each entry LINEAR at
        the default max_acceleration, or in its time) and follow (each entry a target, the
        behaviour's planner reaching it), absolute entries, entityRef entries in follow mode
        without a time; the DynamicConstraints. Refused by name: a follow-mode entry with a
        time (AUTO under TIME: planConstraintsFromJerkAndTimeConstraint, not ported), an
        entityRef profile in position mode (the relative LINEAR job, not ported)."""
        i, P = self.i, self.i.P
        cols = []
        for a in actors:
            idx = i.index(a, here)
            role = i.entities[idx].role
            if role != "default":
                raise _pending(here, f"a SpeedProfileAction on {a!r}, a {role} entity (it acts "
                                     "on SSv2's default vehicles)")
            cols.append(i.defaults.index(idx))
        mode = el.get("followingMode")
        if mode not in ("position", "follow"):
            raise StoryboardError(f"{here}: followingMode {mode!r}")
        ref = el.get("entityRef")
        ref_i = i.index(ref, here) if ref else None
        if ref_i is not None:
            self._present_ref(ref_i, here, "a SpeedProfileAction's entityRef")
        if ref_i is not None and mode == "position":
            raise _pending(here, "an entityRef SpeedProfileAction in followingMode position "
                                 "(SSv2's relative LINEAR job)")
        dc = el.find("DynamicConstraints")
        constraints = {}
        if dc is not None:
            for attr, key in (("maxAcceleration", "max_acceleration"),
                              ("maxAccelerationRate", "max_acceleration_rate"),
                              ("maxDeceleration", "max_deceleration"),
                              ("maxDecelerationRate", "max_deceleration_rate"),
                              ("maxSpeed", "max_speed")):
                if dc.get(attr) is not None:
                    constraints[key] = P.floats(dc.get(attr), f"{here}/DynamicConstraints@{attr}")
        entries = []
        for j, e in enumerate(el.findall("SpeedProfileEntry")):
            speed = P.floats(e.get("speed"), f"{here}/SpeedProfileEntry[{j}]@speed")
            time = (P.floats(e.get("time"), f"{here}/SpeedProfileEntry[{j}]@time")
                    if e.get("time") is not None else None)
            if time is not None and mode == "follow":
                raise _pending(here, "a followingMode follow SpeedProfileEntry with a time "
                                     "(SSv2's AUTO speed change under TIME)")
            if time is not None and ref_i is not None:
                raise _pending(here, "an entityRef SpeedProfileEntry with a time")
            entries.append((speed, time))
        if not entries:
            raise StoryboardError(f"{here}: no SpeedProfileEntry")
        return SpeedProfileAction(self.n, cols, mode, ref_i, constraints, entries)

    def npc_route(self, el, here, actors):
        i = self.i
        cols, ents = [], []
        for a in actors:
            idx = i.index(a, here)
            role = i.entities[idx].role
            if role != "default" or i.entities[idx].kind != "vehicle":
                raise _pending(here, f"an {el.tag} on {a!r}, a {role} "
                                     f"{i.entities[idx].kind} (it routes SSv2's default "
                                     "vehicles; a pedestrian's route is not ported)")
            cols.append(i.defaults.index(idx))
            ents.append(idx)
        wps = self.waypoints(el, here, story=True)
        return NpcRouteAction(self.n, cols, ents, list(actors), wps,
                              lanes=route_lanes(el, i.P, here), kind=el.tag)

    def speed_action(self, el, here, actors):
        i, P = self.i, self.i.P
        roles = {i.entities[i.index(a, here)].role for a in actors}
        if roles == {"pedestrian"}:
            return self.pedestrian_speed(el, here, actors)
        cols = []
        for a in actors:
            idx = i.index(a, here)
            role = i.entities[idx].role
            if role != "default":
                raise _pending(here, f"a SpeedAction on {a!r}, a {role} entity (it acts on "
                                     "SSv2's default vehicles)")
            cols.append(i.defaults.index(idx))
        d = el.find("SpeedActionDynamics")
        if d is None:
            raise StoryboardError(f"{here}: no SpeedActionDynamics")
        shape, dim = d.get("dynamicsShape"), d.get("dynamicsDimension")
        if shape not in ("linear", "cubic", "sinusoidal", "step"):
            raise StoryboardError(f"{here}: dynamicsShape {shape!r}")
        if dim not in ("rate", "time", "distance"):
            raise StoryboardError(f"{here}: dynamicsDimension {dim!r}")
        if dim == "distance" and shape != "step":
            # SSv2's SyntaxError when the scenario is read (our fork, issue 219:
            # TransitionDynamics' speed_change::Constraint); a step over a distance is a step
            raise StoryboardError(
                f"{here}: SpeedAction with dynamicsShape {shape} and dynamicsDimension distance "
                "is not supported: traffic_simulator has no speed change over a distance. Use "
                "dynamicsDimension rate or time.")
        value = P.floats(d.get("value"), here + "/SpeedActionDynamics@value")
        tgt = el.find("SpeedActionTarget")
        ab = tgt.find("AbsoluteTargetSpeed") if tgt is not None else None
        rel = tgt.find("RelativeTargetSpeed") if tgt is not None else None
        if ab is not None:
            speed = P.floats(ab.get("value"), here + "/.../AbsoluteTargetSpeed@value")
            target = lambda ctx: speed                       # noqa: E731
        elif rel is not None:
            ref = i.index(rel.get("entityRef"), here)
            self._present_ref(ref, here, "a RelativeTargetSpeed")
            val = P.floats(rel.get("value"), here + "/.../RelativeTargetSpeed@value")
            kind = rel.get("speedTargetValueType")
            if kind not in ("delta", "factor"):
                raise StoryboardError(f"{here}: speedTargetValueType {kind!r}")
            if str(rel.get("continuous")).lower() == "true":
                # ported: the step with a delta, every continuous one our scenarios hold
                if shape != "step":
                    raise _pending(here, f"a continuous RelativeTargetSpeed with dynamicsShape "
                                         f"{shape}")
                if kind != "delta":
                    raise _pending(here, "a continuous RelativeTargetSpeed with "
                                         "speedTargetValueType factor")
                return ContinuousRelativeSpeed(self.n, cols, actors, ref, val)
            target = ((lambda ctx: ctx.col("v", ref) + val) if kind == "delta"
                      else (lambda ctx: ctx.col("v", ref) * val))
        else:
            raise StoryboardError(f"{here}: no SpeedActionTarget")
        return SpeedAction(self.n, cols, actors, shape, dim, value, target,
                           relative=rel is not None)

    def pedestrian_speed(self, el, here, actors):
        """A SpeedAction to an absolute speed on SSv2's default pedestrians. A step sets their
        speed and target at once and ends (SpeedAction::endsImmediately); a linear change (or
        cubic or sinusoidal: SSv2's LINEAR) at a rate or over a time runs SSv2's jobs on them
        (PedestrianSpeedChange, issue 299). What moves them is a FollowTrajectoryAction. A
        RelativeTargetSpeed is not ported; a non-step change over a distance is SSv2's
        error."""
        i, P = self.i, self.i.P
        d = el.find("SpeedActionDynamics")
        if d is None:
            raise StoryboardError(f"{here}: no SpeedActionDynamics")
        shape, dim = d.get("dynamicsShape"), d.get("dynamicsDimension")
        if shape not in ("linear", "cubic", "sinusoidal", "step"):
            raise StoryboardError(f"{here}: dynamicsShape {shape!r}")
        if dim not in ("rate", "time", "distance"):
            raise StoryboardError(f"{here}: dynamicsDimension {dim!r}")
        if dim == "distance" and shape != "step":
            # as a default vehicle's (speed_action): SSv2's SyntaxError (our fork, issue 219)
            raise StoryboardError(
                f"{here}: SpeedAction with dynamicsShape {shape} and dynamicsDimension distance "
                "is not supported: traffic_simulator has no speed change over a distance. Use "
                "dynamicsDimension rate or time.")
        value = P.floats(d.get("value"), here + "/SpeedActionDynamics@value")
        step = shape == "step" or (dim == "time" and bool((value.abs() <= EPS).all()))
        if el.find("SpeedActionTarget/RelativeTargetSpeed") is not None:
            raise _pending(here, "a RelativeTargetSpeed on a pedestrian")
        ab = el.find("SpeedActionTarget/AbsoluteTargetSpeed")
        if ab is None:
            raise StoryboardError(f"{here}: no SpeedActionTarget")
        speed = P.floats(ab.get("value"), here + "/.../AbsoluteTargetSpeed@value")
        idx = [i.index(a, here) for a in actors]
        if step:
            return PedestrianSpeed(self.n, idx, speed)
        return PedestrianSpeedChange(self.n, idx, shape, dim, value, speed)

    def follow_trajectory(self, el, here, actors):
        """SSv2's FollowTrajectoryAction (follow_trajectory.FollowTrajectory per slot and actor):
        a Polyline, followingMode position, initialDistanceOffset 0; on default vehicles and
        default pedestrians (the ego's is refused by the checker: it would drive the ego)."""
        i, P = self.i, self.i.P
        idx = []
        for a in actors:
            k = i.index(a, here)
            role = i.entities[k].role
            if role not in ("default", "pedestrian"):
                raise _pending(here, f"a FollowTrajectoryAction on {a!r}, a {role} entity")
            idx.append(k)
        off = P.floats(el.get("initialDistanceOffset") or "0", here + "@initialDistanceOffset")
        if not bool((off == 0).all()):
            raise _pending(here, "an initialDistanceOffset other than 0")
        mode = el.find("TrajectoryFollowingMode")
        if mode is None or mode.get("followingMode") != "position":
            raise _pending(here, "followingMode other than position (SSv2 refuses it too)")
        if el.find("TrajectoryRef/CatalogReference") is not None or el.find("CatalogReference") \
                is not None:
            raise _pending(here, "a Trajectory from a catalog")
        tr = el.find("TrajectoryRef/Trajectory")
        if tr is None:
            tr = el.find("Trajectory")
        if tr is None:
            raise StoryboardError(f"{here}: no Trajectory")
        th = here + "/TrajectoryRef/Trajectory"
        if tr.find("Shape/Polyline") is None:
            raise _pending(th, "a non-Polyline trajectory (SSv2 refuses it too)")
        closed = str(tr.get("closed", "false")).lower() == "true"
        tref = el.find("TimeReference")
        timing = tref.find("Timing") if tref is not None else None
        if timing is not None:
            kind = timing.get("domainAbsoluteRelative")
            if kind not in ("absolute", "relative"):
                raise StoryboardError(f"{here}: domainAbsoluteRelative {kind!r}")
            t_off = P.floats(timing.get("offset") or "0", here + "/.../Timing@offset")
            t_scale = P.floats(timing.get("scale") or "1", here + "/.../Timing@scale")
        else:
            kind, t_off, t_scale = "relative", None, None   # TimeReference/None: no times
        vertices = []
        for j, vx in enumerate(tr.findall("Shape/Polyline/Vertex")):
            vh = f"{th}/Shape/Polyline/Vertex[{j + 1}]"
            px, py, _ = self.position(vx.find("Position"), vh + "/Position")
            if vx.get("time") is None or t_off is None:
                tt = None
            else:   # the interpreter's offset + scale * time (follow_trajectory_action.cpp 94)
                tt = t_off + t_scale * P.floats(vx.get("time"), vh + "@time")
            vertices.append((px, py, tt))
        if not vertices:
            raise StoryboardError(f"{th}: a Polyline with no Vertex")
        return FollowTrajectoryAction(self.n, idx, vertices, kind, closed)

    def position(self, pos, where):
        """A story-time position: world or lane coordinates. One relative to an entity would be
        resolved at compile time against the entity's Init pose, not where it is when the
        condition or action runs: refused. Live: a position from sampled parameters (a lane's
        `$onset_s`) is resolved again for a reset slot's record (094 P4)."""
        if pos is not None and next(iter(pos), None) is not None and \
                next(iter(pos)).tag.startswith("Relative"):
            raise _pending(where, f"a {next(iter(pos)).tag} at story time")
        i = self.i
        reads = i.P.reads
        if reads is None:
            return i.position(pos, where)
        return reads.frame("live", lambda: tuple(i.position(pos, where)),
                           recompute=lambda P: tuple(i.position_with(P, pos, where)))

    def waypoints(self, el, where, story):
        return routing_waypoints(el, where, self.position if story else self.i.position)

    # triggers and conditions
    def trigger(self, el, where):
        if el is None:
            return None
        groups = []
        for k, g in enumerate(el.findall("ConditionGroup")):
            groups.append([self.condition(c, f"{where}/ConditionGroup[{k + 1}]")
                           for c in g.findall("Condition")])
        if not groups:
            return Trigger([[Condition("never", lambda ctx: torch.zeros(ctx.n, dtype=torch.bool),
                                       "none", torch.zeros(self.n, dtype=torch.float64))]])
        return Trigger(groups)

    def condition(self, el, where):
        name = el.get("name")
        here = f"{where}/Condition[@name='{name}']"
        delay = self.i.P.floats(el.get("delay", "0"), here + "@delay")
        bv, be = el.find("ByValueCondition"), el.find("ByEntityCondition")
        if bv is not None:
            fn = self.by_value(next(iter(bv)), here + "/ByValueCondition")
        elif be is not None:
            fn = self.by_entity(be, here + "/ByEntityCondition")
        else:
            raise StoryboardError(f"{here}: neither ByValueCondition nor ByEntityCondition")
        return Condition(name, fn, el.get("conditionEdge", "none"), delay)

    def by_value(self, c, here):
        P = self.i.P
        here = f"{here}/{c.tag}"
        rule = c.get("rule")
        if c.tag == "SimulationTimeCondition":
            value = P.floats(c.get("value"), here + "@value")
            return lambda ctx: compare(rule, ctx.t, value, here)
        if c.tag == "ParameterCondition" and c.get("parameterRef") in self.params:
            # set mid-run: read at each evaluation, an Integer against Integer(value)
            # (parameter_condition.cpp 35-78)
            name = c.get("parameterRef")
            ref = self._integers(c.get("value"), here + "@value")
            params = self.params
            return lambda ctx: compare(rule, params[name], ref, here)
        if c.tag == "ParameterCondition":
            name = c.get("parameterRef")
            vals = P.value("$" + name, here + "@parameterRef")
            ref = P.value(c.get("value"), here + "@value")
            nums = [(_num(a), _num(b)) for a, b in zip(vals, ref)]
            if all(a is not None and b is not None for a, b in nums):
                a = torch.tensor([x for x, _ in nums], dtype=torch.float64)
                b = torch.tensor([y for _, y in nums], dtype=torch.float64)
                res = compare(rule, a, b, here)
            elif rule in ("equalTo", "notEqualTo"):
                eq = torch.tensor([str(x) == str(y) for x, y in zip(vals, ref)])
                res = eq if rule == "equalTo" else ~eq
            else:
                raise StoryboardError(f"{here}: rule {rule!r} on a string parameter")
            return lambda ctx: res     # a parameter is fixed for the slot (no mid-run set)
        if c.tag == "StoryboardElementStateCondition":
            state = c.get("state")
            if state not in STATES and state not in TRANSITIONS:
                raise _pending(here, f"state {state!r}")
            latch = Latch(self.n)
            frame = self._frame
            if frame is None:
                raise _pending(here, "a StoryboardElementStateCondition outside an Event's, an "
                                     "Act's or the Storyboard's trigger")
            # the element, resolved once at the end from this frame (scensim #194); SSv2's
            # lookup takes the nearest element of that name whatever its kind (`kind`, the
            # scenario's storyboardElementType, is not part of the lookup)
            cell = frame.cells[id(latch)] = [None]
            self.pending_latches.append((latch, c.get("storyboardElementRef"), state, here,
                                         frame))
            code = STATES.get(state)

            def fn(ctx, latch=latch, code=code, cell=cell):
                sb = ctx.storyboard
                if code is not None:
                    latch.seen = latch.seen | (sb.state[id(cell[0])] == code)
                return latch.seen
            return fn
        raise _pending(here, c.tag)

    def by_entity(self, be, here):
        i = self.i
        te = be.find("TriggeringEntities")
        rule = te.get("triggeringEntitiesRule")
        if rule not in ("any", "all"):
            raise StoryboardError(f"{here}: triggeringEntitiesRule {rule!r}")
        ents = [i.index(r.get("entityRef"), here) for r in te.findall("EntityRef")]
        c = next(iter(be.find("EntityCondition")))
        cw = f"{here}/EntityCondition/{c.tag}"
        if c.tag not in ABSENT_READERS or (
                c.tag == "RelativeDistanceCondition"
                and (c.get("coordinateSystem") or "entity") == "lane"):
            for e in ents:
                self._present_ref(e, cw, f"a {c.tag}")
        if c.tag == "RelativeClearanceCondition":
            per = self.relative_clearance(c, cw, ents)
        else:
            per = self.entity_condition(c, cw)

        def fn(ctx):
            vals = torch.stack([per(ctx, e) for e in ents], -1)
            return vals.any(-1) if rule == "any" else vals.all(-1)
        return fn

    def entity_condition(self, c, here):
        i, P = self.i, self.i.P
        rule = c.get("rule")
        tag = c.tag
        if tag in ("SpeedCondition", "AccelerationCondition", "RelativeSpeedCondition") and \
                c.get("direction") is not None:
            raise _pending(here, "a direction")
        if tag == "SpeedCondition":
            value = P.floats(c.get("value"), here + "@value")
            absent = i.absent_able
            ent_names = i.names

            def speed(ctx, e):
                if e in absent:
                    # not added: NaN, false (speed_condition.cpp 52, isAdded); added and since
                    # deleted: isAdded holds, getEntity throws (entity_manager.cpp 292-298)
                    run = ctx.run
                    gone = run.added[:, e] & ~run.present[:, e]
                    if ctx.mask is not None:
                        gone = gone & ctx.mask
                    ctx.storyboard.fail(gone, f'Entity : "{ent_names[e]}" does not exist.')
                return compare(rule, ctx.col("v", e), value, here)
            return speed
        if tag == "AccelerationCondition":
            value = P.floats(c.get("value"), here + "@value")
            return lambda ctx, e: compare(rule, ctx.accel(e), value, here)
        if tag == "RelativeSpeedCondition":
            ref = i.index(c.get("entityRef"), here)
            self._present_ref(ref, here, "a RelativeSpeedCondition")
            value = P.floats(c.get("value"), here + "@value")
            return lambda ctx, e: compare(rule, ctx.col("v", e) - ctx.col("v", ref), value, here)
        if tag == "StandStillCondition":
            dur = P.floats(c.get("duration"), here + "@duration")
            return lambda ctx, e: compare("greaterThan", ctx.standstill[:, e], dur, here)
        if tag == "ReachPositionCondition":
            tol = P.floats(c.get("tolerance"), here + "@tolerance")
            px, py, _ = self.position(c.find("Position"), here + "/Position")
            return lambda ctx, e: compare("lessThan", torch.hypot(
                ctx.col("x", e) - px, ctx.col("y", e) - py), tol, here)
        if tag in ("RelativeDistanceCondition", "DistanceCondition"):
            return self.distance(c, here, rule)
        if tag == "TimeHeadwayCondition":
            # SSv2's evaluateTimeHeadway(entityRef, triggering): the triggering entity in the
            # reference's frame; behind it (x <= 0), -x over the triggering entity's speed (NaN,
            # 0 / 0, as +inf); ahead, NaN. freespace and alongRoute are read and not used.
            ref = i.index(c.get("entityRef"), here)
            self._present_ref(ref, here, "a TimeHeadwayCondition")
            value = P.floats(c.get("value"), here + "@value")

            def headway(ctx, e, ref=ref):
                dx = ctx.col("x", e) - ctx.col("x", ref)
                dy = ctx.col("y", e) - ctx.col("y", ref)
                h = ctx.col("yaw", ref)
                x = torch.cos(h) * dx + torch.sin(h) * dy
                hw = (-x) / ctx.col("v", e)
                hw = torch.where(torch.isnan(hw), torch.full_like(hw, math.inf), hw)
                return torch.where(x <= 0, hw, torch.full_like(hw, math.nan))
            return lambda ctx, e: compare(rule, headway(ctx, e), value, here)
        if tag == "CollisionCondition":
            return self.collision(c, here)
        raise _pending(here, tag)

    def relative_clearance(self, c, here, triggering):
        """RelativeClearanceCondition (cpp 143-203): per triggering entity, no target blocks it
        (clearance_blocks). Targets: the EntityRefs, else every entity but the triggering ones;
        an entity not present (not yet added, or deleted) is clear, as SSv2's NaN. Host-side
        per slot, like the lane change."""
        i, P = self.i, self.i.P
        check_clearance_world(i.world, here)
        forward = P.floats(c.get("distanceForward") or "0", here + "@distanceForward")
        backward = P.floats(c.get("distanceBackward") or "0", here + "@distanceBackward")
        free_space = str(c.get("freeSpace")).lower() == "true"
        ranges = []
        for k, r in enumerate(c.findall("RelativeLaneRange")):
            w = f"{here}/RelativeLaneRange[{k}]"
            lo = P.floats(r.get("from"), w + "@from") if r.get("from") is not None else None
            hi = P.floats(r.get("to"), w + "@to") if r.get("to") is not None else None
            ranges.append((lo, hi))
        refs = [i.index(r.get("entityRef"), here) for r in c.findall("EntityRef")]
        targets = refs or [k for k in range(len(i.entities)) if k not in triggering]
        ents, world = i.entities, i.world

        def fn(ctx, e):
            run = ctx.run
            ks = [e] + targets
            cols = {n: torch.stack([ctx.col(n, k) for k in ks], -1).tolist()
                    for n in ("x", "y", "yaw")}
            present = run.present[:, ks].tolist()
            fw, bw = forward.tolist(), backward.tolist()
            rs = [(None if lo is None else lo.tolist(), None if hi is None else hi.tolist())
                  for lo, hi in ranges]
            out = []
            for n in range(ctx.n):
                def body(j):
                    k = ks[j]
                    return {"x": cols["x"][n][j], "y": cols["y"][n][j],
                            "yaw": cols["yaw"][n][j], "length": ents[k].length,
                            "cx": ents[k].cx}
                trig = body(0)
                rn = [(None if lo is None else lo[n], None if hi is None else hi[n])
                      for lo, hi in rs]
                clear = True
                for j in range(1, len(ks)):
                    other = body(j) if present[n][j] else None
                    if clearance_blocks(world, trig, other, fw[n], bw[n], free_space, rn):
                        clear = False
                        break
                out.append(clear)
            return torch.tensor(out, dtype=torch.bool, device=ctx.col("x", e).device)
        return fn

    def distance(self, c, here, rule):
        i, P = self.i, self.i.P
        if (c.get("routingAlgorithm") or "undefined") != "undefined":
            raise _pending(here, f"routingAlgorithm {c.get('routingAlgorithm')!r}")
        cs = c.get("coordinateSystem") or "entity"
        kind = c.get("relativeDistanceType") or "euclidianDistance"
        value = P.floats(c.get("value"), here + "@value")
        if str(c.get("freespace")).lower() == "true":
            if c.tag != "RelativeDistanceCondition":
                raise _pending(here, "a DistanceCondition with freespace=true")
            if cs != "entity":
                raise _pending(here, f"freespace=true in coordinateSystem {cs!r}")
            return self.freespace(c, here, rule, kind, value)
        if c.tag == "RelativeDistanceCondition":
            ref = i.index(c.get("entityRef"), here)
            if cs == "lane":
                self._present_ref(ref, here, "a lane-coordinate RelativeDistanceCondition")
            other = lambda ctx: (ctx.col("x", ref), ctx.col("y", ref))     # noqa: E731
        else:
            if kind != "euclidianDistance" and kind != "cartesianDistance":
                raise _pending(here, f"a DistanceCondition by {kind}")
            px, py, _ = self.position(c.find("Position"), here + "/Position")
            other = lambda ctx: (px, py)                                    # noqa: E731
        if kind in ("euclidianDistance", "cartesianDistance"):
            def euclid(ctx, e):
                ox, oy = other(ctx)
                return torch.hypot(ox - ctx.col("x", e), oy - ctx.col("y", e))
            dist = euclid
        elif cs == "entity":
            def entity(ctx, e):
                ox, oy = other(ctx)
                dx, dy = ox - ctx.col("x", e), oy - ctx.col("y", e)
                h = ctx.col("yaw", e)
                lon = torch.cos(h) * dx + torch.sin(h) * dy
                lat = -torch.sin(h) * dx + torch.cos(h) * dy
                return (lon if kind == "longitudinal" else lat).abs()
            dist = entity
        elif cs == "lane":
            st = getattr(i.world, "lane_st", None)
            if st is None:
                raise _pending(here, "coordinateSystem=lane on a world adapter without lane_st")

            def lane(ctx, e):     # signed: SSv2's historical lane-coordinate distance
                ox, oy = other(ctx)
                s0, t0 = st(ctx.col("x", e), ctx.col("y", e))
                s1, t1 = st(ox, oy)
                return (s1 - s0) if kind == "longitudinal" else (t1 - t0)
            dist = lane
        else:
            raise _pending(here, f"coordinateSystem {cs!r}")
        return lambda ctx, e: compare(rule, dist(ctx, e), value, here)

    def freespace(self, c, here, rule, kind, value):
        """RelativeDistanceCondition freespace="true", entity coordinates: |x|, |y| or the
        hypot of the boxes' closest points' offset (relative_distance_condition.cpp 75-86,
        96-107, 109-117), NaN, so false, where the boxes are not disjoint."""
        i = self.i
        if kind not in ("longitudinal", "lateral", "euclidianDistance"):
            raise _pending(here, f"freespace=true by {kind}")
        ref = i.index(c.get("entityRef"), here)
        ents = i.entities

        def box(ctx, k):
            ent = ents[k]
            x, y, h = ctx.col("x", k), ctx.col("y", k), ctx.col("yaw", k)
            return ssv2_box(x, y, h, ent.length, ent.width, ent.cx, ent.cy)

        def dist(ctx, e):
            lon, lat = freespace_offset(box(ctx, e), box(ctx, ref), ctx.col("yaw", e))
            if kind == "longitudinal":
                return lon.abs()
            if kind == "lateral":
                return lat.abs()
            return torch.hypot(lon, lat)
        return lambda ctx, e: compare(rule, dist(ctx, e), value, here)

    def collision(self, c, here):
        i = self.i
        er = c.find("EntityRef")
        bt = c.find("ByType")
        if er is not None:
            targets = [i.index(er.get("entityRef"), here)]
        elif bt is not None:
            want = bt.get("type")
            kinds = {"vehicle": "vehicle", "pedestrian": "pedestrian", "miscellaneous": "misc"}
            targets = [k for k, e in enumerate(i.entities) if e.kind == kinds.get(want)]
        else:
            raise StoryboardError(f"{here}: neither EntityRef nor ByType")

        def fn(ctx, e):
            hit = torch.zeros(ctx.n, dtype=torch.bool)
            for t in targets:
                if t != e:
                    hit = hit | overlap(ctx, e, t)
            return hit
        return fn


def routing_waypoints(el, where, position):
    """An AcquirePositionAction's position or an AssignRouteAction's waypoints, each
    `(x, y, yaw)` [N] through `position(pos_el, where)`."""
    if el.tag == "AcquirePositionAction":
        return [position(el.find("Position"), where + "/Position")]
    if el.find("CatalogReference") is not None:
        raise _pending(where, "a Route from a catalog")
    wps = el.findall("Route/Waypoint")
    if len(wps) < 2:
        raise StoryboardError(f"{where}: a Route needs 2 or more Waypoints (SSv2's route.cpp), "
                              f"this one has {len(wps)}")
    return [position(w.find("Position"), f"{where}/Route/Waypoint[{k + 1}]/Position")
            for k, w in enumerate(wps)]


def route_lanes(el, P, where):
    """Each waypoint's lanelet when it is a LanePosition, else None: (lanelet ids [N], s [N]).
    SSv2 canonicalizes a LanePosition as given (lane_position.cpp 40-50) and matches only a
    WorldPosition (at 1.0 m, no box), so a LanePosition in a junction keeps its lanelet."""
    poss = ([el.find("Position")] if el.tag == "AcquirePositionAction"
            else [w.find("Position") for w in el.findall("Route/Waypoint")])
    out = []
    for k, pos in enumerate(poss):
        lp = pos.find("LanePosition") if pos is not None else None
        if lp is None:
            out.append(None)
            continue
        w = f"{where}/Waypoint[{k + 1}]/LanePosition"
        lanes = [int(float(v)) for v in P.value(lp.get("laneId"), w + "@laneId")]
        out.append((lanes, P.floats(lp.get("s"), w + "@s")))
    return out


class RouteGoal:
    """The slot's route goal (the ego's routing, the policy's task): the route polyline
    [N, P, 2] from where the ego was when it was given to the goal, the goal pose [N, 3], and per
    step the ego's progress along it, the distance left, the distance to the goal and whether
    it has been reached (within `tolerance`, latched). The route is the world adapter's
    (`route_through(x, y, yaw, waypoints [N, W, 3], points)`, the lanes' centre lines on
    LaneletWorld: docs/roadmap/092-k23/route-through.md) when it has one, else the chords
    through the waypoints."""

    def __init__(self, run, points=128, tolerance=1.0):
        n = run.c.n
        self.run, self.p, self.tolerance = run, points, tolerance
        z = torch.zeros(n, dtype=torch.float64)
        self.has = torch.zeros(n, dtype=torch.bool)
        self.reached = torch.zeros(n, dtype=torch.bool)
        self.points = torch.zeros(n, points, 2, dtype=torch.float64)
        # the routes' arc lengths, made when the points change (set), not every step; and
        # whether any slot was ever given a goal: a run with none skips the projection
        # (094 P3: 23 % of the terminations stage on the drift task, which has no route goal)
        self._routes = None
        self._given = False
        self.goal = torch.zeros(n, 3, dtype=torch.float64)
        self.progress, self.remaining, self.to_goal = z.clone(), z.clone(), z.clone()

    def reset(self, mask):
        self.has = self.has & ~mask
        self.reached = self.reached & ~mask

    def set(self, mask, waypoints):
        if not bool(mask.any()):
            return
        run = self.run
        obs = run.obs
        e = run.ego
        x0 = obs["x"][:, e] if obs is not None else run.c.x[:, e]
        y0 = obs["y"][:, e] if obs is not None else run.c.y[:, e]
        wp = torch.stack([torch.stack([w[0], w[1]], -1) for w in waypoints], 1)   # [N, W, 2]
        through = getattr(run.world, "route_through", None)
        if through is not None:
            yaw0 = obs["yaw"][:, e] if obs is not None else run.c.yaw[:, e]
            wph = torch.stack([torch.stack([torch.as_tensor(w[0], dtype=torch.float64),
                                            torch.as_tensor(w[1], dtype=torch.float64),
                                            torch.as_tensor(w[2], dtype=torch.float64)], -1)
                               .expand(x0.shape[0], 3) for w in waypoints], 1)  # [N, W, 3]
            pts = torch.as_tensor(through(x0, y0, yaw0, wph, self.p), dtype=torch.float64)
        else:
            pts = _resample(torch.cat([torch.stack([x0, y0], -1)[:, None], wp], 1), self.p)
        self.points = torch.where(mask[:, None, None], pts, self.points)
        last = waypoints[-1]
        g = torch.stack([last[0], last[1], last[2]], -1)
        self.goal = torch.where(mask[:, None], g, self.goal)
        self.has = self.has | mask
        self.reached = self.reached & ~mask
        self._routes, self._given = None, True

    def update(self, obs):
        """The ego's progress, from the observation; returns the route's block of it."""
        e = self.run.ego
        x, y = obs["x"][:, e], obs["y"][:, e]
        if not self._given:          # no slot has had a goal: every value stays 0, unreached
            now = torch.zeros_like(self.reached)
            return {"has_goal": self.has.clone(), "points": self.points, "goal": self.goal,
                    "progress": self.progress, "remaining": self.remaining,
                    "to_goal": self.to_goal, "goal_reached": self.reached.clone(),
                    "goal_reached_now": now}
        if self._routes is None:
            self._routes = npc.Routes(self.points[:, None])
        r = self._routes
        s, _ = r.project(torch.stack([x, y], -1)[:, None, None])
        s = s[:, 0, 0]
        self.progress = torch.where(self.has, s, torch.zeros_like(s))
        self.remaining = torch.where(self.has, r.length[:, 0] - s, torch.zeros_like(s))
        self.to_goal = torch.where(self.has, torch.hypot(self.goal[:, 0] - x, self.goal[:, 1] - y),
                                   torch.zeros_like(s))
        now = self.has & ~self.reached & (self.to_goal <= self.tolerance)
        self.reached = self.reached | now
        return {"has_goal": self.has.clone(), "points": self.points, "goal": self.goal,
                "progress": self.progress, "remaining": self.remaining,
                "to_goal": self.to_goal, "goal_reached": self.reached.clone(),
                "goal_reached_now": now}


def _resample(poly, p):
    """A polyline [N, K, 2] as `p` points evenly spaced along its arc length [N, P, 2]."""
    n = poly.shape[0]
    pts = poly[:, None].expand(n, p, *poly.shape[1:])        # one route per sample point
    r = npc.Routes(pts)
    want = torch.linspace(0, 1, p, dtype=torch.float64)[None] * r.length[:, :1]
    x, y, _ = r.pose(want)
    return torch.stack([x, y], -1)


def _num(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def overlap(ctx, a, b):
    """Whether entities a and b's boxes overlap, per slot (separating axes)."""
    run = ctx.run
    ents = run.c.entities
    pa = _corners(ctx, a, ents[a])
    pb = _corners(ctx, b, ents[b])
    sep = torch.zeros(ctx.n, dtype=torch.bool)
    for poly in (pa, pb):
        for k in range(4):
            e = poly[:, (k + 1) % 4] - poly[:, k]
            ax = torch.stack([-e[:, 1], e[:, 0]], -1)                  # [N, 2]
            ra = (pa * ax[:, None]).sum(-1)
            rb = (pb * ax[:, None]).sum(-1)
            sep = sep | (ra.max(-1).values < rb.min(-1).values) | \
                (rb.max(-1).values < ra.min(-1).values)
    # an absent entity's pose is NaN (092 section 13): no overlap, as SSv2's checkCollision
    # needs both entities (api.cpp 427-437); every comparison above is false on NaN
    return ~sep & torch.isfinite(pa).all(-1).all(-1) & torch.isfinite(pb).all(-1).all(-1)


def _corners(ctx, i, ent):
    x, y, h = ctx.col("x", i), ctx.col("y", i), ctx.col("yaw", i)
    c, s = torch.cos(h), torch.sin(h)
    cx = x + c * ent.cx - s * ent.cy
    cy = y + s * ent.cx + c * ent.cy
    return npc.box_corners(cx, cy, h, torch.full_like(x, ent.length),
                           torch.full_like(x, ent.width))


def ssv2_box(x, y, yaw, length, width, cx=0.0, cy=0.0):
    """A box's corners [N, 4, 2] as SSv2's getPointsFromBbox orders them: front-left,
    rear-left, rear-right, front-right (common/math/geometry bounding_box.cpp 129-157, 251-263),
    each through the pose (transform.cpp 65-82; planar: yaw only)."""
    c, s = torch.cos(yaw), torch.sin(yaw)
    front, rear = cx + length * 0.5, cx - length * 0.5
    left, right = cy + width * 0.5, cy - width * 0.5
    out = []
    for px, py in ((front, left), (rear, left), (rear, right), (front, right)):
        out.append(torch.stack([c * px - s * py + x, s * px + c * py + y], -1))
    return torch.stack(out, -2)


def _disjoint(pa, pb):
    """Whether convex boxes pa and pb [N, 4, 2] share no point (boost::geometry::disjoint): a
    separating axis with a gap; boxes that touch are not disjoint."""
    sep = torch.zeros(pa.shape[0], dtype=torch.bool)
    for poly in (pa, pb):
        for k in range(4):
            e = poly[:, (k + 1) % 4] - poly[:, k]
            ax = torch.stack([-e[:, 1], e[:, 0]], -1)
            ra = (pa * ax[:, None]).sum(-1)
            rb = (pb * ax[:, None]).sum(-1)
            sep = sep | (ra.max(-1).values < rb.min(-1).values) | \
                (rb.max(-1).values < ra.min(-1).values)
    return sep


def freespace_offset(pa, pb, yaw):
    """SSv2's boundingBoxRelativePose (traffic_simulator pose.cpp 263-281) of box pb from box
    pa (corners [N, 4, 2] from `ssv2_box`), in the frame of yaw [N]: (x, y), NaN where the boxes
    are not disjoint. The closest points are getClosestPoses' (bounding_box.cpp 58-99): pb's
    vertices projected onto pa's edges (pointToSegmentProjection 101-119), then pa's onto pb's,
    the first strict minimum kept; the first point less the second, in the frame."""
    n = pa.shape[0]
    best = torch.full((n,), math.inf, dtype=pa.dtype)
    p0 = torch.zeros(n, 2, dtype=pa.dtype)
    p1 = torch.zeros(n, 2, dtype=pa.dtype)
    for seg_poly, pts_poly in ((pa, pb), (pb, pa)):
        ring = [pts_poly[:, k] for k in (0, 1, 2, 3, 0)]     # the closed ring's points
        for k in range(4):
            a, b = seg_poly[:, k], seg_poly[:, (k + 1) % 4]
            v = b - a
            c2 = v[:, 0] * v[:, 0] + v[:, 1] * v[:, 1]
            for p in ring:
                w = p - a
                c1 = w[:, 0] * v[:, 0] + w[:, 1] * v[:, 1]
                prj = a + v * (c1 / c2)[:, None]
                prj = torch.where((c2 <= c1)[:, None], b, prj)
                prj = torch.where((c1 <= 0)[:, None], a, prj)
                d = torch.sqrt((p[:, 0] - prj[:, 0]) ** 2 + (p[:, 1] - prj[:, 1]) ** 2)
                take = d < best
                best = torch.where(take, d, best)
                p0 = torch.where(take[:, None], p, p0)
                p1 = torch.where(take[:, None], prj, p1)
    c, s = torch.cos(yaw), torch.sin(yaw)
    dx, dy = p0[:, 0] - p1[:, 0], p0[:, 1] - p1[:, 1]
    x = c * dx + s * dy
    y = -s * dx + c * dy
    nan = torch.full_like(x, math.nan)
    ok = _disjoint(pa, pb)
    return torch.where(ok, x, nan), torch.where(ok, y, nan)


_ = math
