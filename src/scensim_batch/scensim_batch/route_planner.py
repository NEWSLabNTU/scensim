"""SSv2's RoutePlanner for the batch's default vehicles (roadmap 092 K2.3, AssignRouteAction part A).

traffic_simulator `src/behavior/route_planner.cpp` keeps, per vehicle, a waypoint queue and a route
(`route_`) and is asked every frame for the lanelets ahead (getRouteLanelets):

- with a queue, updateRoute first: the front is popped (with every waypoint on the vehicle's
  lanelet) once the vehicle is on its lanelet at or past its s; route_ is planned to the front
  (lanelet2's shortest path without lane changes, `LaneletWorld.lane_path`) when there is none or
  the vehicle has left it, and kept otherwise, even after a pop or a new setWaypoints;
- no route: the default followers (`LaneletWorld.following`); on the route: the route from the
  vehicle's lanelet, then the default followers of its last lanelet; off it: same-lanelet
  waypoints cancelled, the defaults.

The batch asks only when it builds a route (reset, a re-plan, a lane change's end, an action's
start), on the host. `lookahead` simulates the per-frame questions lanelet by lanelet: the
planner's state changes only on a lanelet the vehicle is on, at its entry and as its s passes a
waypoint's, so asking at each lanelet's entry and at its end gives the lanelets the per-frame
planner drives (test_route_planner holds it to ssv2_ref.RoutePlannerRef driven every 0.25 m).
"""
import copy
from dataclasses import dataclass, field


@dataclass
class RouteState:
    queue: list = field(default_factory=list)     # waypoint_queue_: [(lanelet, s)]
    route: list = None                            # route_: None (nullopt) or lanelet ids, maybe []

    def set_waypoints(self, waypoints):
        """setWaypoints: replaces the queue; route_ is kept (route_planner.cpp 25-38)."""
        self.queue = [(int(w[0]), float(w[1])) for w in waypoints]

    def copy(self):
        return copy.deepcopy(self)

    @property
    def idle(self):
        return not self.queue and self.route is None


def _cancel_waypoint(st, lane):
    while True:
        if not st.queue:
            st.queue, st.route = [], None
            return
        if st.queue[0][0] == lane:
            st.queue.pop(0)
            continue
        return


def route_lanelets(world, st, lane, s, horizon):
    """getRouteLanelets (route_planner.cpp 40-64, updateRoute 106-136): the lanelets ahead of a
    vehicle on (lane, s), updating `st`."""
    lane = int(lane)
    if st.queue:
        front = st.queue[0]
        popped = False
        if front[0] == lane and front[1] <= s:
            _cancel_waypoint(st, lane)
            popped = not st.queue
        if not popped and (st.route is None or lane not in st.route):
            st.route = world.lane_path(lane, st.queue[0][0])
    if st.route is None:
        return world.following(lane, horizon)
    if lane in st.route:
        return following_on_route(world, lane, st.route, horizon)
    _cancel_waypoint(st, lane)
    return world.following(lane, horizon)


def following_on_route(world, lane, route, horizon):
    """lanelet_wrapper route.cpp followingLanelets(current, route, horizon, true): the route from
    `lane` until past `horizon` (the current lanelet's length not counted), then the default
    followers of the route's last lanelet."""
    out, total, found = [], 0.0, False
    for c in route:
        if found:
            out.append(c)
            total += world.length(c)
            if total > horizon:
                break
        elif c == lane:
            found = True
            out.append(c)
    if total <= horizon:
        out += world.following(route[-1], horizon - total, include_self=False)
    return out


@dataclass
class Lookahead:
    ids: list                 # the lanelets the vehicle drives, from its current one
    states: list              # the planner's state on entering each (states[0]: before asking)

    def state_at(self, i):
        """The planner's state as the vehicle enters ids[i] (a rebuild there continues from
        it)."""
        return self.states[i].copy()


def lookahead(world, st, lane, s, distance, horizon=300.0):
    """The lanelets a vehicle on (lane, s) drives for `distance` metres with planner `st` (not
    changed), and the planner's state on entering each."""
    st = st.copy()
    lane, s = int(lane), float(s)
    ids, states = [lane], [st.copy()]
    covered = world.length(lane) - s
    while True:
        route_lanelets(world, st, lane, s, horizon)                  # at entry (or the start)
        ahead = route_lanelets(world, st, lane, world.length(lane), horizon)   # its last frame
        i = ahead.index(lane) if lane in ahead else -1
        if covered >= distance or i < 0 or i + 1 >= len(ahead):
            return Lookahead(ids, states)
        lane, s = ahead[i + 1], 0.0
        ids.append(lane)
        states.append(st.copy())
        covered += world.length(lane)


def cut(length, chain, lane, s, horizon):
    """`chain`'s lanelets from `lane` (at `s` on it) until `horizon` metres are covered:
    route_ahead's cut (`length` gives a lanelet's length)."""
    if lane not in chain:
        return []
    out, covered = [], -float(s)
    for k in chain[chain.index(lane):]:
        out.append(k)
        covered += length(k)
        if covered >= horizon:
            break
    return out
