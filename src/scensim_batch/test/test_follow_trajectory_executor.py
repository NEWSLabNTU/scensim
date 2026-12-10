"""FollowTrajectoryAction in the batch executor (092 K2.3): the k23 scenario compiled and run by
BatchRun against its seats run (data/seats_k23_follow_trajectory.json), at the scalar port's
tolerance; SSv2's behaviour around the action (a pedestrian off every lanelet holds, a default
vehicle at target speed 0 holds after it) and what is refused by name, each ending only its own
slot."""
import json
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

from test_follow_trajectory import FIXTURE, POSITION_TOL, YAW_TOL, town01_world, yaw_error  # noqa: E402


def cmds(n):
    """No request: the ego is played back, its actuation dropped."""
    import numpy as np
    return {"acceleration": np.zeros(n), "velocity": np.zeros(n), "tire_angle": np.zeros(n),
            "gear": np.zeros(n, dtype=np.int64), "valid": np.ones(n, bool)}

# the FollowTrajectoryAction engine every BatchRun here gets (None: the run's default); the
# classes at the end run the same tests on the torch engines
ENGINE = None

XOSC = REPO / "scenarios" / "projects" / "k23_follow_trajectory" / "scenarios" / \
    "k23_follow_trajectory.xosc"
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}
DT = 0.05
# the seats run's frames before startNpcLogic: the trace's sim_time there, 0.95 s (the fixture's
# note), in steps; SSv2's scenario time counts from it (BatchRun's start_frames)
START_FRAMES = 19
EGO = {"x": 330.0, "y": -129.5, "yaw": 3.14115, "vx_map": 0.0, "vy_map": 0.0}   # held still


def run_k23(world, xosc=XOSC, n=1, steps=None):
    """Compile `xosc` on `world` and run it for `steps` (default: the fixture's span) with the
    ego held at its start; returns (compiled, run, frames): frames[j] = (ctx.t, obs) after
    step j."""
    from scensim_batch import compile as C, core, playback
    c = C.compile_scenario(xosc, [{}] * n, world, catalogs=CATALOGS)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO], n=n), comp,
                        start_frames=START_FRAMES, step_time=DT, trajectories=ENGINE)
    run.reset()
    frames = []
    for _ in range(steps or int(round(17.3 / DT))):
        obs = run.step(cmds(n), DT)
        frames.append((run.ctx.t.clone(), {k: obs[k].clone() for k in ("x", "y", "yaw", "v")}))
    return c, run, frames


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class K23InTheBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = json.loads(FIXTURE.read_text())
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_the_tracker_and_the_walker_hold_seats_every_frame(self):
        """The fixture's pose at t is the batch's observation of the step whose storyboard
        evaluates at t. Both actions start at the tick SSv2's clock passes 1 s (1.00, as
        1.0000000000000009 > 1), and their first update is the next step's (BatchRun.
        after_physics: the entities move, then the storyboard ticks), the frame the fixture
        names t0 = 1.05 (its times are the context log's, a tick after the evaluation).

        Every frame compares the position and the yaw, the frames an entity waits on its first
        vertex too (before its arrival time: the tracker's 20, 1.05 to 2.00 s; the walker's
        none), where it faces its start-to-vertex vector, 1.4e-8 m long on both sides: the batch
        spawns its default vehicle where SSv2 does (the Init x and y, a lanelet offset;
        entity_status.cpp 28-41), checked in test_the_tracker_spawns_where_ssv2_did. While it
        waits SSv2 steps it +-0.19 mm about the vertex and the port holds it there, inside the
        tolerance."""
        fx = self.fx
        c, run, frames = run_k23(self.world)
        at = {round(float(t[0]) / DT): obs for t, obs in frames}
        waits = {}
        for name in ("tracker", "walker"):
            i = c.index(name)
            v0 = fx[name]["vertices"][0]
            release = fx["action_start"] + (v0[3] if v0[3] is not None else 0.0)
            waits[name] = 0
            for t, want in zip(fx["t"], fx[name]["poses"]):
                obs = at[round(t / DT)]
                x, y, yaw = (float(obs[k][0, i]) for k in ("x", "y", "yaw"))
                pos = math.hypot(x - want[0], y - want[1])
                self.assertLessEqual(pos, POSITION_TOL, f"{name} at t={t}: {pos:.3f} m off")
                if t < release - DT / 2:
                    waits[name] += 1
                self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, f"{name} yaw at t={t}")
        self.assertEqual(waits, {"tracker": 20, "walker": 0})

    def test_the_tracker_spawns_where_ssv2_did(self):
        """SSv2 keeps an Init WorldPosition's x and y (entity_status.cpp 28-41: only z and the
        orientation come from the lanelet) and FollowLane holds a vehicle at rest there with its
        offset: the seats run's tracker stood 1.4e-8 m from the xosc pose (the fixture's start),
        3.1 mm off its lane's centreline. The batch's tracker at rest, before its action starts
        at 1.00 s, is there to 1e-6 m, its yaw the lanelet's."""
        c, run, frames = run_k23(self.world, steps=20)
        i = c.index("tracker")
        want = self.fx["tracker"]["start"]
        at_rest = [(t, o) for t, o in frames if float(t[0]) < self.fx["action_start"] - DT / 2]
        self.assertEqual(len(at_rest), 20)          # 0.05 to 1.00 s
        for t, o in at_rest:
            x, y, yaw = (float(o[k][0, i]) for k in ("x", "y", "yaw"))
            self.assertLessEqual(math.hypot(x - want[0], y - want[1]), 1e-6, float(t[0]))
            self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, float(t[0]))
        d = run.defaults.index(i)
        self.assertAlmostEqual(float(run.vehicles.offset[0, d]), 3.13e-3, delta=1e-4)

    def test_each_action_completes_on_seats_tick(self):
        """completeState on SSv2's tick: the evaluation a step before the context line that
        records it (9.95 and 16.65 s), as every storyboard line (issue 226: SSv2's
        FollowTrajectoryAction completes in its evaluate, two evaluations after the update
        where makeUpdatedStatus returns nullopt, which is one batch step)."""
        from scensim_batch.storyboard import COMPLETE
        _, run, _ = run_k23(self.world, steps=1)
        sb = run.storyboard
        nodes = {n: sb.by_name("action", f"{n}_path") for n in ("tracker", "walker")}
        seen = {}
        for _ in range(int(round(17.3 / DT))):
            run.step(cmds(1), DT)
            for n, x in nodes.items():
                if n not in seen and bool(sb.state[id(x)][0] == COMPLETE):
                    seen[n] = float(run.ctx.t[0])
        for n in nodes:
            self.assertIn(n, seen, f"{n}_path never completed")
            self.assertAlmostEqual(seen[n], self.fx["done"][n] - DT, delta=DT / 2, msg=n)
        self.assertEqual(run.outcome(), ["running"])     # its exit is at 20 s
        self.assertEqual(run.storyboard.errors, {})


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class WhatIsRefusedEndsItsSlot(unittest.TestCase):
    """SSv2 behaviour around the action that is not ported ends that slot with outcome "error",
    naming it (Storyboard.errors), and leaves the other slots running."""

    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def write(self, text):
        import tempfile
        d = Path(tempfile.mkdtemp())
        p = d / "k23_variant.xosc"
        p.write_text(text)
        return p

    def test_a_vehicle_moving_on_after_its_trajectory_is_an_error_of_its_slot_only(self):
        """After its FTA a default vehicle lane-follows on the route the FTA set
        (vehicle_entity.cpp 241-254), at its target speed: not ported. A SpeedAction to 3 m/s
        once the tracker's path completed, in the slots where a parameter says so."""
        text = XOSC.read_text()
        text = text.replace("<ParameterDeclarations />",       # the scenario's, the first
                            '<ParameterDeclarations><ParameterDeclaration name="go" '
                            'parameterType="double" value="0" /></ParameterDeclarations>', 1)
        go_event = (
            '<Event name="tracker_go" priority="parallel"><Action name="tracker_go_speed">'
            '<PrivateAction><LongitudinalAction><SpeedAction>'
            '<SpeedActionDynamics dynamicsShape="step" value="0" dynamicsDimension="time" />'
            '<SpeedActionTarget><AbsoluteTargetSpeed value="$go" /></SpeedActionTarget>'
            '</SpeedAction></LongitudinalAction></PrivateAction></Action><StartTrigger>'
            '<ConditionGroup><Condition name="after_path" delay="0" conditionEdge="none">'
            '<ByValueCondition><StoryboardElementStateCondition storyboardElementType="action" '
            'storyboardElementRef="tracker_timed::tracker_path" state="completeState" /></ByValueCondition>'
            '</Condition></ConditionGroup></StartTrigger></Event>')
        text = text.replace("</Event>", "</Event>" + go_event, 1)   # after tracker_timed
        from scensim_batch import compile as C, core, playback
        c = C.compile_scenario(self.write(text), [{"values": {"go": 0.0}},
                                                  {"values": {"go": 3.0}}],
                               self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1, 1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=2), comp,
                            start_frames=START_FRAMES, step_time=DT,
                            trajectories=ENGINE)
        run.reset()
        for _ in range(int(round(17.3 / DT))):
            run.step(cmds(2), DT)
        self.assertEqual(run.outcome(), ["running", "error"])
        self.assertIn("lane following on the FollowTrajectoryAction's route",
                      run.storyboard.errors[1])
        self.assertNotIn(0, run.storyboard.errors)

    def test_a_pedestrian_on_a_lanelet_outside_its_trajectory_is_an_error(self):
        """A pedestrian on a lanelet follows it (pedestrian follow_lane_action.cpp 186-196): not
        ported. The walker started in the road at (245, -129.5) instead of on the kerb."""
        old = '<WorldPosition x="245.00" y="-134.00" z="0.00" h="1.5708" p="0" r="0" />'
        text = XOSC.read_text().replace(         # the first: its Init teleport, not a vertex
            old, '<WorldPosition x="245.00" y="-129.50" z="0.00" h="3.14115" p="0" r="0" />', 1)
        _, run, _ = run_k23(self.world, self.write(text), steps=10)
        self.assertEqual(run.outcome(), ["error"])
        self.assertIn("a pedestrian's lane following", run.storyboard.errors[0])



PEDESTRIAN_XOSC = (REPO / "src" / "scensim_examples" / "scenarios" / "basic" /
                   "town01_pedestrian.xosc")
PEDESTRIAN_EGO = {"x": 320.0, "y": -129.8, "yaw": 3.14159, "vx_map": 0.0, "vy_map": 0.0}


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class Issue225TheWalkersStaleStart(unittest.TestCase):
    """scensim issue 225: town01_pedestrian's walker against the 118 seats run
    (data/seats_225_pedestrian_stale_start.json). It stands off every lanelet from startNpcLogic
    to its FollowTrajectoryAction, so SSv2 starts the action from status time 0.0 and the first
    vertex (relative time 0, where it stands) takes 1.0 s to reach. The ego is held at its Init
    pose: no condition on the walker reads it."""

    @classmethod
    def setUpClass(cls):
        from test_follow_trajectory import STALE_FIXTURE
        cls.fx = json.loads(STALE_FIXTURE.read_text())
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def scenario(self):
        """town01_pedestrian without its ego's pedestrian_clearance event, whose freespace
        RelativeDistanceCondition the batch does not compile yet (092-freespace, on its own
        branch); it reads the held ego only, never the walker."""
        import tempfile
        import xml.etree.ElementTree as ET
        tree = ET.parse(PEDESTRIAN_XOSC)
        for maneuver in tree.getroot().iter("Maneuver"):
            for event in list(maneuver.findall("Event")):
                if event.get("name") == "pedestrian_clearance":
                    maneuver.remove(event)
        p = Path(tempfile.mkdtemp()) / "town01_pedestrian.xosc"
        tree.write(p)
        return p

    def run_walker(self):
        from scensim_batch import compile as C, core, playback
        from scensim_batch.storyboard import COMPLETE
        fx = self.fx
        c = C.compile_scenario(self.scenario(), [{}], self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([PEDESTRIAN_EGO], n=1), comp,
                            start_frames=fx["start_frames"], step_time=DT,
                            trajectories=ENGINE)
        run.reset()
        node = run.storyboard.by_name("action", "walk_across")
        i = c.index("pedestrian_0")
        at, done = {}, None
        for _ in range(int(round((fx["done"] + 0.5) / DT))):
            obs = run.step(cmds(1), DT)
            t = float(run.ctx.t[0])
            at[round(t / DT)] = tuple(float(obs[k][0, i]) for k in ("x", "y", "yaw"))
            if done is None and bool(run.storyboard.state[id(node)][0] == COMPLETE):
                done = t
        return run, at, done

    def test_the_walker_holds_seats_every_frame(self):
        """Its first leg within 1 mm of SSv2's and its first step of more than 1 mm on SSv2's
        frame (2.15 s); every frame to completion within the K2.3 tolerance; complete in the
        evaluation a step before the context line (106.15 s), as agreement_run counts it
        (step 2122; issue 226). The 5 cm is K2.3's tolerance, applied here after the replay had
        shown 1.2 cm on the slow legs (issue 225); tighten it once their cause is known."""
        fx = self.fx
        e = fx["pedestrian_0"]
        run, at, done = self.run_walker()
        moved = {}
        for t, want in zip(fx["t"], e["poses"]):
            x, y, yaw = at[round(t / DT)]
            pos = math.hypot(x - want[0], y - want[1])
            self.assertLessEqual(pos, 1e-3 if t <= 14.0 else POSITION_TOL,
                                 f"walker at t={t}: {pos:.4f} m off")
            self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, f"walker yaw at t={t}")
            for side, p in (("batch", (x, y)), ("ssv2", want[:2])):
                if side not in moved and math.dist(p, e["start"][:2]) > 1e-3:
                    moved[side] = t
        self.assertEqual(moved["batch"], moved["ssv2"])
        self.assertIsNotNone(done, "walk_across never completed")
        self.assertAlmostEqual(done, fx["done"] - DT, delta=DT / 2)
        self.assertEqual(run.storyboard.errors, {})


ISSUE51_XOSC = HERE / "data" / "issue51_idle_vehicle.xosc"


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class Issue51TheParkedCarsStaleStart(unittest.TestCase):
    """scensim issue 51: issue51_idle_vehicle's `parked`, a default car at rest off every
    lanelet, then a FollowTrajectoryAction from t = 1 s, against SSv2's own makeUpdatedStatus
    from the stale status time 0.0 (data/ssv2_51_parked_stale_start.json; the premise is a source
    reading, follow_lane_action.cpp 90-95, until a seats run shows it). The ego is held at its
    Init pose, as k23's."""

    @classmethod
    def setUpClass(cls):
        from test_follow_trajectory import PARKED_FIXTURE
        cls.fx = json.loads(PARKED_FIXTURE.read_text())
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_the_parked_car_holds_ssv2s_every_frame(self):
        """It holds its pose until the action, then every frame to 1 s past SSv2's nullopt
        within 1 mm and 0.01 rad of SSv2's car, its first move on SSv2's frame (2.15 s), the
        action complete COMPLETION_STEPS after SSv2's nullopt, and no slot error."""
        from scensim_batch import follow_trajectory as fta
        from scensim_batch.storyboard import COMPLETE
        fx, e = self.fx, self.fx["parked"]
        from scensim_batch import compile as C, core, playback
        c = C.compile_scenario(ISSUE51_XOSC, [{}], self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=START_FRAMES, step_time=DT,
                            trajectories=ENGINE)
        run.reset()
        i = c.index("parked")
        node = run.storyboard.by_name("action", "parked_path")
        # to 1 s past SSv2's nullopt: the scenario itself ends at 20 s
        end = fx["t"][e["nullopt_step"]] + 1.0
        at, done = {}, None
        for _ in range(int(round(end / DT)) + 1):
            obs = run.step(cmds(1), DT)
            k = round(float(run.ctx.t[0]) / DT)
            at[k] = tuple(float(obs[q][0, i]) for q in ("x", "y", "yaw"))
            if done is None and bool(run.storyboard.state[id(node)][0] == COMPLETE):
                done = k
        for k in range(1, round(fx["action_start"] / DT)):
            self.assertLessEqual(math.dist(at[k][:2], e["start"][:2]), 1e-9, f"moved at step {k}")
        moved = None
        for t, want in zip(fx["t"], e["poses"]):
            if t > end:
                break
            x, y, yaw = at[round(t / DT)]
            d = math.dist((x, y), want[:2])
            self.assertLessEqual(d, 1e-3, f"parked at t={t}: {d:.6f} m off")
            self.assertLessEqual(yaw_error(yaw, want[3]), YAW_TOL, f"parked yaw at t={t}")
            if moved is None and math.dist((x, y), e["start"][:2]) > 1e-3:
                moved = t
        self.assertEqual(moved, e["first_move"])
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual(done, round(fx["t"][e["nullopt_step"]] / DT) + fta.COMPLETION_STEPS)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class BatchRunTakesEachVehiclesPerformance(unittest.TestCase):
    def test_the_trackers_limits_are_its_performance_clamp(self):
        """k23's tracker: Performance maxSpeed 20, maxAcceleration 3, maxDeceleration 8 (no
        rates: infinity), clamping the defaults 10 / 3 / 10 / 3 / 50 (behavior_tree.cpp 106-137)."""
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        c, run, _ = run_k23(world, steps=1)
        d = run.defaults.index(c.index("tracker"))
        lim = run.vehicles.limits()
        self.assertEqual([float(getattr(lim, k)[0, d]) for k in (
            "max_acceleration", "max_acceleration_rate", "max_deceleration",
            "max_deceleration_rate", "max_speed")], [3.0, 3.0, 8.0, 3.0, 20.0])


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TheEgosTrajectoryStaysRefused(unittest.TestCase):
    def test_the_checker_still_refuses_an_ego_follow_trajectory(self):
        from scensim_sampler import subset
        self.assertIn("FollowTrajectoryAction", subset.EGO_OVERRIDES)
        self.assertNotIn("FollowTrajectoryAction", subset.EXECUTOR_PENDING)


class _OnEngine:
    """Runs a test class's tests with every BatchRun on `engine`."""
    engine = None

    def setUp(self):
        global ENGINE
        self._was, ENGINE = ENGINE, self.engine
        super().setUp()

    def tearDown(self):
        global ENGINE
        super().tearDown()
        ENGINE = self._was


class K23InTheBatchOnTorch(_OnEngine, K23InTheBatch):
    engine = "torch"


class WhatIsRefusedEndsItsSlotOnTorch(_OnEngine, WhatIsRefusedEndsItsSlot):
    engine = "torch"


class Issue225TheWalkersStaleStartOnTorch(_OnEngine, Issue225TheWalkersStaleStart):
    engine = "torch"


class Issue51TheParkedCarsStaleStartOnTorch(_OnEngine, Issue51TheParkedCarsStaleStart):
    engine = "torch"


class K23InTheBatchSyncFree(_OnEngine, K23InTheBatch):
    """On a world with lanelets the sync-free engine still starts on the host and takes the
    host's lanelet distance (until its torch form): the same results."""
    engine = "torch_sync_free"


if __name__ == "__main__":
    unittest.main()
