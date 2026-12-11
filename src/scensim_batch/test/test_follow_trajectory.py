"""SSv2's FollowTrajectoryAction (092 K2.3) against SSv2 itself: a timed polyline for a car and an
untimed one for a pedestrian, recorded from a seats run (data/seats_k23_follow_trajectory.json,
scenarios/projects/k23_follow_trajectory). The port steps each entity from its start pose at the
action's start, one step per recorded frame, and must hold the recorded pose every frame and
finish on the frame SSv2 did."""
import json
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

FIXTURE = Path(__file__).resolve().parent / "data" / "seats_k23_follow_trajectory.json"

# The tolerance, fixed before the port (133, K2.3): every frame, the position within 5 cm and the
# yaw within 0.01 rad of SSv2's; the action complete on the same frame as SSv2's.
POSITION_TOL = 0.05
YAW_TOL = 0.01

# The map the fixture ran on: Town01 of carla-town-autoware-maps at the commit the k23 project
# fetched (its scensim.lock), from scensim's dataset cache; SSv2's distances need its lanelets.
TOWN01_DATASET = ("carla-town-autoware-maps", "df499322639f279f588ff5f6fd661169027eb7a8",
                  "Town01")
TOWN01_SHA256 = "ee291b6e7d19"   # map_export.map_digest's first 12


def town01_world():
    """The LaneletWorld of the fixture's Town01, or the reason there is none on this host."""
    try:
        from scensim import assets, config
    except ImportError as e:
        return None, f"scensim is not importable ({e})"
    name, commit, town = TOWN01_DATASET
    cache = Path(config.host_settings()["cache"]).expanduser()
    d = assets.commit_dir(cache, f"{assets.DEFAULT_NAMESPACE}/{name}", commit) / town
    if not (d / "lanelet2_map.osm").is_file():
        return None, f"{name}@{commit[:12]}/{town} is not in the dataset cache ({cache})"
    try:
        import lanelet2   # noqa: F401
    except ImportError:
        return None, "no python3 lanelet2 to export the map"
    from scensim_batch import map_export, world_lanelet
    doc = map_export.export(d)
    if not doc["map_sha256"].startswith(TOWN01_SHA256):
        raise AssertionError(f"{d}: map {doc['map_sha256'][:12]}, not the fixture's "
                             f"{TOWN01_SHA256}")
    return world_lanelet.LaneletWorld(doc["lanelets"], doc["map"], doc["map_sha256"],
                                      signals=world_lanelet.signals_of(doc)), None


def yaw_error(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class FollowTrajectoryAgainstSSv2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(FIXTURE.read_text())

    def replay(self, name, world=None):
        from scensim_batch import follow_trajectory as fta
        fx = self.fx
        e = fx[name]
        action = fta.FollowTrajectory(
            kind=e["kind"], pose=e["start"], speed=e["speed"], vertices=e["vertices"],
            timing=e["timing"], constraints=e["constraints"], target_speed=e["target_speed"],
            start_time=fx["action_start"], step_time=fx["step_time"],
            distance=fta.lanelet_distance(world, e["kind"]) if world is not None else None)
        worst_pos = worst_yaw = 0.0
        done_at = None
        for t, want in zip(fx["t"], e["poses"]):
            x, y, z, yaw = action.step(t)
            pos = math.dist((x, y, z), want[:3])
            self.assertLessEqual(pos, POSITION_TOL, f"{name} at t={t}: {pos:.3f} m off")
            self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, f"{name} yaw at t={t}")
            worst_pos = max(worst_pos, pos)
            worst_yaw = max(worst_yaw, yaw_error(yaw, want[3]))
            if done_at is None and action.done:
                done_at = t
        self.assertIsNotNone(done_at, f"{name} never completed")
        # completeState in the evaluation a step before its context line (issue 226)
        self.assertAlmostEqual(done_at, fx["done"][name] - fx["step_time"],
                               delta=fx["step_time"] / 2)
        return worst_pos, worst_yaw

    def test_a_timed_polyline_holds_ssv2s_car_every_frame(self):
        """Relative timing restarting at each timed vertex reached, the wait on the start vertex
        (its yaw then SSv2's turn on 1e-8 m), the jerk-limited legs and the stop on the final
        vertex. On Town01's lanelets: its second leg's target is 0.9 m off the lane's centre,
        where SSv2's distance exceeds the Euclidean one by 0.35 % (measured, K2.3 run A)."""
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        self.replay("tracker", world)

    def test_an_untimed_polyline_holds_ssv2s_pedestrian_every_frame(self):
        """At the target speed of its SpeedAction, turning at each vertex, stopping on the last.
        Off every lanelet (SSv2's lanelet_pose_valid false throughout): Euclidean, no map."""
        self.replay("walker")

    def test_the_fixture_covers_both_actions_to_completion(self):
        fx = self.fx
        self.assertEqual(fx["t"][0], fx["action_start"])
        self.assertGreater(fx["t"][-1], max(fx["done"].values()))
        for name in ("tracker", "walker"):
            self.assertEqual(len(fx[name]["poses"]), len(fx["t"]))
            last = fx[name]["vertices"][-1]
            self.assertLess(math.dist(fx[name]["poses"][-1][:2], last[:2]), 0.01, name)



STALE_FIXTURE = Path(__file__).resolve().parent / "data" / "seats_225_pedestrian_stale_start.json"
# SSv2's walker on our fork (issue 225): the harness's poses, rounded to 1e-9 m
FORK_FIXTURE = Path(__file__).resolve().parent / "data" / "ssv2_fork_225_pedestrian_after_clamp.json"
# the stale-start crossing's tolerance against FORK_FIXTURE: its 1e-9 rounding allows 0.7 nm; 1 um
# is three orders above that, while a step's difference in the slow legs' chatter (0.1 mm and up)
# still fails
CROSSING_TOL = 1e-6


class StaleStatusTimeAgainstSSv2(unittest.TestCase):
    """scensim issue 225. SSv2 stamps every entity's status time at startNpcLogic (0.0,
    entity_manager.cpp 45-51) and a pedestrian off every lanelet then runs FollowLane's
    stopEntity, which writes no time (follow_lane_action.cpp 180-184, action_node.cpp 145-150).
    Its FollowTrajectoryAction starts from that stale time: town01_pedestrian's walker, started
    at 1.00 s (1.0000000000000142 > 1) with a first vertex at relative time 0, spends 1.0 s
    reaching the vertex it stands on (about 0.2 mm of dither) before its 12 s leg. The fixture is
    the 118 seats run (092-freespace)."""

    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(STALE_FIXTURE.read_text())

    def replay(self, status_time, poses=None):
        from scensim_batch import follow_trajectory as fta
        fx = self.fx
        e = fx["pedestrian_0"]
        dt = fx["step_time"]
        # the storyboard evaluates the start a step before the fixture's first frame (its times
        # are the context log's, a tick after the evaluation)
        action = fta.FollowTrajectory(
            kind=e["kind"], pose=e["start"], speed=e["speed"], vertices=e["vertices"],
            timing=e["timing"], constraints=e["constraints"], target_speed=e["target_speed"],
            start_time=fx["action_start"] - dt, step_time=dt, status_time=status_time)
        out = []
        for t, want in zip(fx["t"], poses or e["poses"]):
            x, y, z, yaw = action.step()
            out.append((t, math.dist((x, y), want[:2]), (x, y), want))
        return out

    def first_move(self, frames, which):
        start = self.fx["pedestrian_0"]["start"]
        for t, _, got, want in frames:
            p = got if which == "port" else want
            if math.dist(p[:2], start[:2]) > 1e-3:
                return t
        return None

    def test_the_walker_waits_out_its_stale_status_time(self):
        """Its first leg (to the vertex reached at 14.0 s) within 1 mm of SSv2's every frame, and
        its first step of more than 1 mm on SSv2's frame (2.15 s): the port given the status time
        SSv2's walker had, 0.0. Without it the walker leads by 0.693 m (issue 225)."""
        frames = self.replay(self.fx["pedestrian_0"]["status_time"])
        leg1 = [(t, d) for t, d, _, _ in frames if t <= 14.0]
        worst = max(leg1, key=lambda e: e[1])
        self.assertLessEqual(worst[1], 1e-3, f"{worst[1]:.4f} m off at t={worst[0]}")
        self.assertEqual(self.first_move(frames, "port"), self.first_move(frames, "ssv2"))

    def test_the_whole_crossing_holds_the_fork_ssv2s_walker(self):
        """Every frame to its completion within CROSSING_TOL of SSv2's walker as our SSv2 fork
        drives it (b0fc6569, the clamp; data/ssv2_fork_225_pedestrian_after_clamp.json, SSv2's own
        makeUpdatedStatus over this crossing on the fork's library), Euclidean, no map. The seats
        run above came from the upstream build, whose wrap made the walker dither on its first
        vertex and lag about 3 mm on the slow legs; the fork's walker stands still there."""
        ref = json.loads(FORK_FIXTURE.read_text())
        for t, d, _, _ in self.replay(self.fx["pedestrian_0"]["status_time"],
                                      ref["pedestrian_0"]["poses"]):
            self.assertLessEqual(d, CROSSING_TOL, f"{d * 1e6:.3f} um off at t={t}")

    def test_the_fixture_is_the_stale_start(self):
        fx = self.fx
        e = fx["pedestrian_0"]
        self.assertEqual(fx["t"][0], fx["action_start"])
        self.assertEqual(len(e["poses"]), len(fx["t"]))
        self.assertEqual(e["vertices"][0][3], 0.0)
        self.assertEqual(e["status_time"], 0.0)
        self.assertEqual(fx["start_frames"], 249)


PARKED_FIXTURE = Path(__file__).resolve().parent / "data" / "ssv2_51_parked_stale_start.json"


class TheParkedCarsStaleStatusTime(unittest.TestCase):
    """scensim issue 51, doc-225's known gap: a default vehicle off every lanelet is held by
    FollowLane's stopEntity (vehicle follow_lane_action.cpp 90-95), which writes no status time,
    so its FollowTrajectoryAction starts from startNpcLogic's 0.0, as the walker's. A source
    reading, not yet observed in a seats run. The reference is SSv2's own makeUpdatedStatus over
    issue51_idle_vehicle's `parked` from that time (data/ssv2_51_parked_stale_start.json,
    scripts/ssv2_harness/traj_vehicle.cpp): it stands 1.0 s on its first vertex, then drives
    12 m in 8 s. Euclidean distances: it is on no lanelet."""

    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(PARKED_FIXTURE.read_text())

    def replay(self, status_time):
        from scensim_batch import follow_trajectory as fta
        fx, e = self.fx, self.fx["parked"]
        dt = fx["step_time"]
        action = fta.FollowTrajectory(
            kind=e["kind"], pose=e["start"], speed=e["speed"], vertices=e["vertices"],
            timing=e["timing"], constraints=e["constraints"], target_speed=e["target_speed"],
            start_time=fx["action_start"] - dt, step_time=dt, status_time=status_time)
        out = []
        for k, (t, want) in enumerate(zip(fx["t"], e["poses"])):
            x, y, _, yaw = action.step()
            out.append((t, math.dist((x, y), want[:2]), yaw_error(yaw, want[3]),
                        action.finished, (x, y)))
        return out

    def first_move(self, frames):
        start = self.fx["parked"]["start"]
        return next(t for t, _, _, _, p in frames if math.dist(p, start[:2]) > 1e-3)

    def test_the_port_from_status_time_zero_holds_ssv2s_car(self):
        """Every frame within 1 mm and 0.01 rad of SSv2's, its first move on SSv2's frame
        (2.15 s) and makeUpdatedStatus's nullopt on SSv2's step (180)."""
        frames = self.replay(0.0)
        worst = max(frames, key=lambda f: f[1])
        self.assertLessEqual(worst[1], 1e-3, f"{worst[1]:.6f} m off at t={worst[0]}")
        self.assertLessEqual(max(f[2] for f in frames), YAW_TOL)
        self.assertEqual(self.first_move(frames), self.fx["parked"]["first_move"])
        self.assertEqual(next(k for k, f in enumerate(frames) if f[3]),
                         self.fx["parked"]["nullopt_step"])

    def test_from_the_start_time_it_leads_by_a_second(self):
        """The batch's start today, the action's base time: SSv2's own harness from that time
        first moves at 1.15 s and ends at step 160, both 1.0 s early; the port agrees."""
        frames = self.replay(self.fx["action_start"] - self.fx["step_time"])
        self.assertEqual(self.first_move(frames), self.fx["fresh"]["first_move"])
        self.assertEqual(next(k for k, f in enumerate(frames) if f[3]),
                         self.fx["fresh"]["nullopt_step"])


class TheControllerAtRestOnItsWaypoint(unittest.TestCase):
    """scensim issue 225. SSv2's FollowWaypointController::getAcceleration on the Town01
    pedestrian's stale-start wait: at rest, within 1.88e-4 m of its timed waypoint. Every
    candidate overshoots, so getPredictedWaypointArrivalState rounds a negative constant-speed
    time. Upstream converts it to std::size_t, undefined behaviour that wraps on x86-64 gcc and
    gave the maximum acceleration; our SSv2 fork clamps the step count at zero (b0fc6569), and the
    entity stays at rest. The expected values are the fork's own, from its libtraffic_simulator
    called with these inputs (scripts/ssv2_harness/ctl.cpp; constraints 50/10/3/10/3, step 0.05,
    no braking): (remaining_time, remaining_distance, accel) -> acceleration."""

    BASE = 1.0000000000000142     # the walker's base_time at its stale status time 0.0
    ROWS = [
        (BASE, 0.0, 0.0, 0.0),
        (BASE, 0.0, 0.15, 0.0),
        (BASE, 1e-08, 0.0, 0.0),
        (BASE, 1e-06, 0.15, 0.0),
        (BASE - 0.2, 0.0, 0.0, 0.0),
        (BASE - 0.2, 1e-06, 0.0, 0.0),
        (BASE - 0.4, 1e-08, 0.15, 0.0),
        (BASE - 0.4, 1.88e-4, 0.0, 0.15000000000000002),
        (BASE - 0.6, 1.88e-4, 0.0, 0.010000000000000002),
        (BASE - 0.8, 0.0, 0.0, 0.0),
        (BASE - 0.8, 1.88e-4, 0.15, 0.020000000000000004),
        (BASE, 1.88e-4, 0.0, 0.0),
        (BASE - 0.2, 1.88e-4, 0.15, 0.0),
    ]

    def test_ssv2s_accelerations(self):
        from scensim_batch import follow_trajectory as fta
        for rt, d, a, want in self.ROWS:
            with self.subTest(remaining_time=rt, remaining_distance=d, accel=a):
                c = fta.FollowWaypointController(dict(fta.DEFAULT_CONSTRAINTS), 0.05, False)
                got = c.acceleration(rt, d, fta.Status(0, 0, 0, 0, 0, 0.0, a, 0.0))
                self.assertAlmostEqual(got, want, places=12)

    def test_a_negative_time_is_zero_steps(self):
        """The fork's clamp: any negative time rounds to zero steps (the tolerance alone)."""
        from scensim_batch import follow_trajectory as fta
        c = fta.FollowWaypointController(dict(fta.DEFAULT_CONSTRAINTS), 0.05, False)
        tol = fta.STEP_TIME_TOLERANCE
        for t in (-0.04, -0.05, -3.0):
            self.assertEqual(c.round_time_to_full_steps_with_tolerance(t, tol), tol, t)


class TheTurnTowardTheTargetVertex(unittest.TestCase):
    """follow_trajectory.cpp 471-480: the entity faces previous vertex -> target vertex, and keeps
    its orientation when that vector is no longer than the double epsilon (L475)."""

    def waiting(self, start):
        from scensim_batch import follow_trajectory as fta
        action = fta.FollowTrajectory(
            kind="vehicle", pose=start, speed=0.0, vertices=[[285.0, -129.5, 0.0, 1.0],
                                                              [265.0, -129.5, 0.0, 6.0]],
            timing="relative", constraints=None, target_speed=None, start_time=1.05,
            step_time=0.05)
        return action.step(1.05)[3]

    def test_a_zero_vector_keeps_the_old_yaw(self):
        """An entity started exactly on its first vertex (an exact xosc start, as in the batch)."""
        self.assertEqual(self.waiting([285.0, -129.5, 0.0, 3.14115]), 3.14115)

    def test_a_vector_of_1e_8_m_turns_to_it(self):
        """SSv2 on CARLA: the spawn left the entity 1.36e-8 m off its first vertex (the
        fixture's start), and SSv2 turned to that offset's direction."""
        yaw = self.waiting([284.99999998644233, -129.49999999999397, 0.0, 3.14115])
        self.assertAlmostEqual(yaw, math.atan2(-129.5 - -129.49999999999397,
                                               285.0 - 284.99999998644233), places=12)
        self.assertLess(abs(yaw), 1e-3)


def straight_world(lanes, routing=True):
    """Lanes along +x, each {id: (x0, x1, y)}, points every 2 m, 3.5 m wide; following by id
    order where one ends at the next's start. With `routing`, each lanelet's routing_length
    (lanelet2's approximatedLength2d) is its centre line's length, as for a straight lanelet
    (issue 188)."""
    from scensim_batch import world_lanelet as W
    lines = {k: [[x0 + 2.0 * i, y] for i in range(int((x1 - x0) / 2) + 1)]
             for k, (x0, x1, y) in lanes.items()}
    following = {k: [j for j, (a0, _, b) in lanes.items() if a0 == x1 and b == y]
                 for k, (_, x1, y) in lanes.items()}
    w = W.LaneletWorld.from_polylines(lines, following=following, width=3.5)
    if routing:
        for k in lanes:
            w.lanelets[k]["routing_length"] = w.length(k)
    return w


def centre_line_route(world, a, b):
    """The route lanelet_distance took before issue 188: lanelet2's shortest path with lane
    changes, but each following step costed on the centre lines' lengths."""
    import heapq
    from scensim_batch.follow_trajectory import LANE_CHANGE_COST
    best, prev, todo = {a: 0.0}, {}, [(0.0, a)]
    while todo:
        cost, k = heapq.heappop(todo)
        if k == b:
            out = [b]
            while out[-1] != a:
                out.append(prev[out[-1]])
            return out[::-1]
        if cost > best.get(k, math.inf):
            continue
        v = world.lanelets[k]
        edges = [(n, (world.length(k) + world.length(n)) / 2.0) for n in v.get("following") or []]
        edges += [(n, LANE_CHANGE_COST) for n in (v.get("left"), v.get("right")) if n is not None]
        for n, step in edges:
            if cost + step < best.get(n, math.inf):
                best[n], prev[n] = cost + step, k
                heapq.heappush(todo, (cost + step, n))
    return []


class TheDistanceIsSSv2sHypot(unittest.TestCase):
    """SSv2's math::geometry::hypot and norm call std::hypot of three, which libstdc++ (gcc 11)
    computes as the largest magnitude times the root of the scaled squares; Python's
    math.hypot rounds otherwise in the last bit (here by one ulp)."""

    def test_the_euclidean_distance_is_libstdcxxs(self):
        from scensim_batch import follow_trajectory as fta
        self.assertEqual(fta.euclidean((0.0, 0.0, 0.0), (-48.683, 33.747, 0.0)),
                         59.235922361350966)
        self.assertNotEqual(math.hypot(-48.683, 33.747, 0.0), 59.235922361350966)

    def test_the_norm_is_the_same_hypot(self):
        from scensim_batch import follow_trajectory as fta
        self.assertEqual(fta.norm((-48.683, 33.747, 0.0)), 59.235922361350966)
        self.assertEqual(fta.norm((0.0, 0.0, 0.0)), 0.0)


def glibc_hypot():
    """glibc's hypot(x, y), through ctypes: what libstdc++'s std::hypot of two calls."""
    import ctypes
    libm = ctypes.CDLL("libm.so.6")
    libm.hypot.restype = ctypes.c_double
    libm.hypot.argtypes = [ctypes.c_double, ctypes.c_double]
    return libm.hypot


def hypot_draw(n, seed):
    """n (x, y) pairs over the magnitudes a lanelet distance has, and their edge cases."""
    rng = random.Random(seed)
    out = [(0.0, 0.0), (-0.0, 3.0), (3.0, 4.0), (1e-300, 1e-300), (1e300, 1e300),
           (5e-324, 1.0), (math.inf, math.nan), (math.nan, 1.0), (-math.inf, 2.0)]
    while len(out) < n:
        out.append((rng.uniform(-300.0, 300.0) * 10.0 ** rng.uniform(-8.0, 0.0),
                    rng.uniform(-300.0, 300.0) * 10.0 ** rng.uniform(-8.0, 0.0)))
    return out


def same(a, b):
    return a == b or (math.isnan(a) and math.isnan(b))


class TheLaneletDistanceEndsInGlibcsHypot(unittest.TestCase):
    """SSv2's distance_along_lanelet ends in std::hypot(longitudinal, lateral)
    (follow_trajectory.cpp 215), which is glibc's hypot of two; Python's math.hypot rounds
    otherwise in the last bit for about 0.2 % of arguments (the user's ruling, 2026-12-11)."""

    def test_hypot2_is_glibcs_bit_for_bit(self):
        from scensim_batch import follow_trajectory as fta
        libm = glibc_hypot()
        draw = hypot_draw(200000, 21)
        bad = [(x, y) for x, y in draw if not same(fta.hypot2(x, y), libm(x, y))]
        self.assertEqual(bad[:5], [])
        self.assertGreater(sum(math.hypot(x, y) != libm(x, y) for x, y in draw), 100)

    def test_the_lanelet_distance_ends_in_it(self):
        try:
            from test_lanelet_distance_torch import _points, lane_world
            world = lane_world()
        except ImportError as e:
            self.skipTest(f"no lanelet world here ({e})")
        from unittest import mock
        from scensim_batch import follow_trajectory as fta
        libm = glibc_hypot()
        calls = []

        def spy(x, y):
            calls.append((x, y))
            return libm(x, y)

        rng = random.Random(23)
        a, b = _points(world, 6000, rng), _points(world, 6000, rng)
        with mock.patch.object(fta, "hypot2", spy):
            f = fta.lanelet_distance(world)
            got = [f(p, q) for p, q in zip(a, b)]
        self.assertGreater(len(calls), 400)       # 478: the others end Euclidean
        ends = set(libm(x, y) for x, y in calls)
        self.assertGreater(sum(g in ends for g in got), 400)
        self.assertGreater(sum(math.hypot(x, y) != libm(x, y) for x, y in calls), 0)


class TheRouteIsLanelet2s(unittest.TestCase):
    """Issue 188: FollowTrajectory's route is lanelet2's (RoutingCostDistance on
    approximatedLength2d, the export's routing_length), the same router as
    RelativeClearanceCondition's (LaneletWorld.route_lc); a world without lanelet2's lengths (a
    polyline world) keeps its centre lines'."""

    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def test_on_town01_it_is_route_lc_where_the_centre_lines_disagree(self):
        if self.world is None:
            self.skipTest(self.why)
        from scensim_batch import follow_trajectory as fta
        w = self.world
        lanes = sorted(k for k, v in w.lanelets.items() if v.get("subtype") == "road")
        rng = random.Random(188)
        differ = 0
        for _ in range(3000):
            a, b = rng.choice(lanes), rng.choice(lanes)
            want = w.route_lc(a, b)
            self.assertEqual(fta.lanelet_route(w, a, b), want or None, (a, b))
            differ += centre_line_route(w, a, b) != want
        self.assertGreater(differ, 0, "no sampled pair where the two costs choose differently")

    def test_a_polyline_world_keeps_its_centre_lines(self):
        from scensim_batch import follow_trajectory as fta
        w = straight_world({1: (0.0, 30.0, 0.0), 2: (30.0, 60.0, 0.0)}, routing=False)
        self.assertEqual(fta.lanelet_route(w, 1, 2), [1, 2])
        self.assertIsNone(fta.lanelet_route(w, 2, 1))


class LaneletDistance(unittest.TestCase):
    """SSv2's distance_along_lanelet (follow_trajectory.cpp 172-216): both ends matched to their
    lanelets with the from -> to direction as their orientation, hypot(longitudinal, lateral),
    Euclidean when a match, the longitudinal distance (or a negative one) or the lateral one
    fails."""

    def distance(self, world, kind="vehicle"):
        from scensim_batch import follow_trajectory as fta
        return fta.lanelet_distance(world, kind)

    def test_along_the_centre_it_is_euclidean(self):
        d = self.distance(straight_world({1: (0.0, 60.0, 0.0)}))
        self.assertAlmostEqual(d((10.0, 0.0, 0.0), (30.0, 0.0, 0.0)), 20.0, places=9)

    def test_an_offset_target_matches_on_the_tilted_normal(self):
        """The 1.0035 of K2.3's leg 2: the target 0.9 m left, the query yaw atan2(0.9, 15), so
        the normal through it meets the lane at s + 0.9 tan(yaw), its offset 0.9 / cos(yaw)."""
        d = self.distance(straight_world({1: (0.0, 60.0, 0.0)}))
        psi = math.atan2(0.9, 15.0)
        want = math.hypot(15.0 + 0.9 * math.tan(psi), 0.9 / math.cos(psi))
        self.assertAlmostEqual(d((10.0, 0.0, 0.0), (25.0, 0.9, 0.0)), want, places=6)
        self.assertGreater(want, math.hypot(15.0, 0.9) + 0.05)

    def test_a_target_behind_is_euclidean(self):
        """A negative longitudinal distance falls back (SSv2's DIRTY HACK, cpp 195-207)."""
        d = self.distance(straight_world({1: (0.0, 60.0, 0.0)}))
        self.assertAlmostEqual(d((30.0, 0.5, 0.0), (10.0, 0.0, 0.0)), math.hypot(20.0, 0.5),
                               places=9)

    def test_off_every_lanelet_it_is_euclidean(self):
        d = self.distance(straight_world({1: (0.0, 60.0, 0.0)}))
        self.assertAlmostEqual(d((10.0, 20.0, 0.0), (30.0, 25.0, 0.0)), math.hypot(20.0, 5.0),
                               places=9)

    def test_across_a_following_lanelet_it_adds_the_lengths(self):
        w = straight_world({1: (0.0, 30.0, 0.0), 2: (30.0, 60.0, 0.0)})
        d = self.distance(w)
        self.assertAlmostEqual(d((20.0, 0.0, 0.0), (40.0, 0.0, 0.0)), 20.0, places=6)

    def test_a_route_with_a_lane_change_takes_ssv2s_arithmetic(self):
        """Issue 230. SSv2's FollowTrajectory routes with lane changes (allow_lane_change true,
        follow_trajectory.cpp 125). lanelet_wrapper's longitudinalDistance (distance.cpp) adds,
        at a lane change, the first of: the current lanelet's s of the next one's start, minus
        the next one's s of the current one's start, then the same at half the shorter length
        (matching distance 10). lateralDistance adds the next lanelet's origin's offset on the
        current one, else minus the current origin's offset on the next one. Lane 2 starts 10 m
        before lane 1, so lane 1 misses lane 2's start (-10, 3.5), and lane 2 has lane 1's start
        at s 10, offset -3.5: longitudinal -10 - 10 + 40 = 20, lateral 0 - 0 + 3.5. Backward
        (2 -> 1 by its right): +10 - 40 + 10 < 0, none."""
        w = straight_world({1: (0.0, 60.0, 0.0), 2: (-10.0, 60.0, 3.5)})
        w.lanelets[1]["left"] = 2
        w.lanelets[2]["right"] = 1
        d = self.distance(w)
        self.assertAlmostEqual(d((10.0, 0.0, 0.0), (30.0, 3.5, 0.0)), math.hypot(20.0, 3.5),
                               places=6)

    def test_a_lanelet_beside_but_not_changeable_gives_no_route(self):
        """Issue 230. lanelet2's routing graph changes lanes only to left()/right(); a lanelet
        that is only adjacentLeft() is no route, so SSv2's longitudinal distance is none both
        ways and it takes the Euclidean distance (the batch refused it as a lane change)."""
        w = straight_world({1: (0.0, 60.0, 0.0), 2: (0.0, 60.0, 3.5)})
        w.lanelets[1]["adjacent_left"] = 2
        w.lanelets[2]["adjacent_right"] = 1
        d = self.distance(w)
        self.assertAlmostEqual(d((10.0, 0.0, 0.0), (40.0, 3.5, 0.0)), math.hypot(30.0, 3.5),
                               places=9)

    def test_i6s_ride_leg_on_town01_is_euclidean(self):
        """Issue 230's case: i6's ride from (332.81, -145.84) to (332.79, -185.65). The start is on
        29044 (s 2.17), a dead end; the vertex lies 2.5 mm past 29044's end, so it matches 39718
        backward (s 236.3). Town01 has no lane-changeable lanelets, so neither way has a route
        and SSv2 takes the Euclidean distance."""
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        d = self.distance(world, "bicycle")
        a, b = (332.81, -145.84, 0.0), (332.79, -185.65, 0.0)
        self.assertAlmostEqual(d(a, b), math.hypot(b[0] - a[0], b[1] - a[1]), places=9)


if __name__ == "__main__":
    unittest.main()
