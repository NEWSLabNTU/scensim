"""092 K8 gap 3: `scensim.present` optional entities in the batch (red first).

The design (roadmap 092, "K8 gap 3", 2026-12-01): an entity whose own Properties carry
`scensim.present = $<boolean parameter>` is, where the parameter is false, an entity SSv2 never
adds (no Init teleport on seats). The batch reuses section 13's presence masks: compile sets
`present0[:, e]` from the parameter per slot and puts the column in `absent_able`.

What SSv2 (bacd9865) reads of a never-added entity: SpeedCondition, ReachPositionCondition and
RelativeDistanceCondition are NaN, so false (speed_condition.cpp 52-56, simulator_core.hpp
123-161, relative_distance_condition.cpp 324); CollisionCondition is false on either side
(collision_condition.cpp 57-62; API::checkCollision needs both entities, api.cpp 427-440); a
PrivateAction on it is the error 'Entity : "carol" does not exist.'.

data/present.xosc: carol (optional) and dave stand on one spot; five watcher events read carol.
"""
import math
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_blind import EGO  # noqa: E402
from test_speed_profile_executor import CATALOGS, DT, START_FRAMES, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

XOSC = HERE / "data" / "present.xosc"
WATCHERS = ("carol_reach", "carol_slow", "dave_hits_carol", "carol_hits_dave", "ego_near_carol")
BOTH = [{"values": {"carol_here": True}}, {"values": {"carol_here": False}}]
SPEED = ('<ManeuverGroup maximumExecutionCount="1" name="push"><Actors selectTriggeringEntities='
         '"false"><EntityRef entityRef="carol" /></Actors><Maneuver name="push_m">'
         '<Event name="push_e" priority="parallel"><Action name="push_a"><PrivateAction>'
         '<LongitudinalAction><SpeedAction><SpeedActionDynamics dynamicsShape="step" value="0" '
         'dynamicsDimension="time" /><SpeedActionTarget><AbsoluteTargetSpeed value="1" />'
         '</SpeedActionTarget></SpeedAction></LongitudinalAction></PrivateAction></Action>'
         '<StartTrigger><ConditionGroup><Condition name="push_t" delay="0" conditionEdge="none">'
         '<ByValueCondition><SimulationTimeCondition value="0.5" rule="greaterThan" />'
         '</ByValueCondition></Condition></ConditionGroup></StartTrigger></Event></Maneuver>'
         '</ManeuverGroup>')


def case(text=None, extra=""):
    p = Path(tempfile.mkdtemp()) / "present.xosc"
    p.write_text((text or XOSC.read_text()).replace("<!--EXTRA-->", extra))
    return p


def compile_case(world, path, values=BOTH):
    from scensim_batch import compile as C
    return C.compile_scenario(path, values, world, catalogs=CATALOGS)


def run_case(world, path, values=BOTH, seconds=1.5):
    """(compiled, run, per step: the run's observation), stepped until every slot ends."""
    from scensim_batch import core, playback
    from sim_vehicle_ecu import batch as ecu_batch
    c = compile_case(world, path, values)
    n = len(values)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO] * n, n=n), comp,
                        start_frames=START_FRAMES, step_time=DT)
    frames = [run.reset()]
    for _ in range(int(round(seconds / DT))):
        frames.append(run.step(cmds(n), DT))
        if all(o != "running" for o in run.outcome()):
            break
    return c, run, frames


def fired(run, name):
    """[N] whether event `name` ever started (it is COMPLETE or RUNNING)."""
    from scensim_batch.storyboard import STANDBY
    x = run.storyboard.by_name("event", name)
    return [bool(s) for s in (run.storyboard.state[id(x)] != STANDBY)]


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class PresentInTheBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    # P3
    def test_p3_present0_follows_the_parameter_per_slot(self):
        c = compile_case(self.world, case())
        carol = [e.name for e in c.entities].index("carol")
        dave = [e.name for e in c.entities].index("dave")
        self.assertIsNotNone(c.present0)
        self.assertEqual(c.present0[:, carol].tolist(), [True, False])
        self.assertEqual(c.present0[:, dave].tolist(), [True, True])

    # P4
    def test_p4_absent_carol_reads_as_ssv2s_never_added_entity(self):
        c, run, frames = run_case(self.world, case())
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual(run.outcome(), ["success", "success"])
        for name in WATCHERS:
            self.assertEqual(fired(run, name), [True, False], name)
        carol = [e.name for e in c.entities].index("carol")
        for f in frames[1:]:
            self.assertTrue(math.isnan(float(f["x"][1, carol])))
            self.assertFalse(math.isnan(float(f["x"][0, carol])))

    def test_p4_a_story_action_on_absent_carol_is_ssv2s_error_in_that_slot_only(self):
        _, run, _ = run_case(self.world, case(extra=SPEED))
        self.assertEqual(run.outcome(), ["success", "error"])
        self.assertIn('Entity : "carol" does not exist.', run.storyboard.errors[1])

    def test_p4_a_masked_reset_takes_the_slots_parameter_again(self):
        c, run, _ = run_case(self.world, case(), seconds=0.5)
        carol = [e.name for e in c.entities].index("carol")
        run.reset(mask=[False, True])
        self.assertEqual(run.present[:, carol].tolist(), [True, False])

    # P5
    def test_p5_the_policy_and_the_score_see_no_nan(self):
        """The policy's observation is the ego's own state (env.py _get_observations): finite,
        and the same in both slots. The score's closest gap (ClosestGap, 092 K11f) skips absent
        carol: dave is the slot's nearest, at a finite gap."""
        from scensim_batch import score as scoremod
        c, run, frames = run_case(self.world, case())
        for f in frames:
            for k, v in f["ego"].items():
                if torch.is_tensor(v) and v.is_floating_point():
                    self.assertTrue(bool(torch.isfinite(v).all()), k)
                    self.assertTrue(torch.equal(v[0], v[1]), k)
        cg = scoremod.ClosestGap(run)
        cg.begin(frames[0])
        for f in frames[1:]:
            cg.record(f)
        names = [e.name for e in c.entities]
        self.assertTrue(bool(torch.isfinite(cg.best).all()), cg.best)
        self.assertEqual(names[int(cg.best_entity[1])], "dave")
        self.assertAlmostEqual(float(cg.best[0]), float(cg.best[1]), places=9)


    # P6
    def test_p6_an_init_acquire_position_routes_present_carol_only(self):
        """An Init AcquirePositionAction on carol: seats drop it with carol's Init Privates
        where carol_here is false, so the batch starts it only where carol is present. An
        off-lane goal shows which slots started it (SSv2's GOAL_OFF_LANE error)."""
        from scensim_batch.storyboard import GOAL_OFF_LANE
        text = XOSC.read_text()
        end = "</TeleportAction></PrivateAction>"
        k = text.index(end, text.index('<Private entityRef="carol">')) + len(end)
        text = (text[:k] + '\n\t\t\t\t\t<PrivateAction><RoutingAction><AcquirePositionAction>'
                '<Position><WorldPosition x="5000.0" y="5000.0" z="0" h="0" p="0" r="0" />'
                '</Position></AcquirePositionAction></RoutingAction></PrivateAction>' + text[k:])
        _, run, _ = run_case(self.world, case(text))
        self.assertEqual(run.outcome(), ["error", "success"])
        self.assertIn(GOAL_OFF_LANE, run.storyboard.errors[0])

class PresentRefusals(unittest.TestCase):
    """P2, compile: what reads an optional entity in a way SSv2 throws on, or that the batch
    would resolve silently, is refused by name."""

    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world() if torch is not None else (None, "no torch")

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def refused(self, text, pattern, extra=""):
        from scensim_batch import compile as C
        with self.assertRaisesRegex(C.CompileError, pattern):
            compile_case(self.world, case(text, extra))

    def test_p2_an_acceleration_condition_on_it(self):
        text = XOSC.read_text().replace('<SpeedCondition value="1" rule="lessThan" />',
                                        '<AccelerationCondition value="1" rule="lessThan" />')
        self.refused(text, "AccelerationCondition on 'carol'")

    def test_p2_a_relative_target_speed_to_it(self):
        extra = SPEED.replace('<AbsoluteTargetSpeed value="1" />',
                              '<RelativeTargetSpeed entityRef="carol" value="1" '
                              'speedTargetValueType="delta" continuous="false" />').replace(
            '<EntityRef entityRef="carol" />', '<EntityRef entityRef="dave" />')
        self.refused(None, "RelativeTargetSpeed on 'carol'", extra)

    def test_p2_an_init_position_relative_to_it(self):
        text = XOSC.read_text()
        dave_at = ('<Private entityRef="dave">\n\t\t\t\t\t<PrivateAction><TeleportAction>'
                   '<Position>\n'
                   '\t\t\t\t\t\t<WorldPosition x="300.00" y="-129.51" z="0.30" h="3.14115" p="0" '
                   'r="0" />')
        assert text.count(dave_at) == 1
        text = text.replace(dave_at, '<Private entityRef="dave">\n\t\t\t\t\t<PrivateAction>'
                            '<TeleportAction><Position>\n\t\t\t\t\t\t<RelativeObjectPosition '
                            'entityRef="carol" dx="-10" dy="0" />')
        self.refused(text, "RelativeObjectPosition .*'carol'.*scensim.present")

    def test_p2_the_property_without_an_init_teleport(self):
        text = XOSC.read_text()
        start = text.index('<Private entityRef="carol">')
        end = text.index("</Private>", start) + len("</Private>")
        self.refused(text[:start] + text[end:], "'carol'.*scensim.present.*no Init TeleportAction")


class PresentInAStartPool(unittest.TestCase):
    def test_a_pool_refuses_a_record_that_sets_presence(self):
        """A reset writes a record's Init and storyboard values, not presence (Compiled.present0):
        a pool whose records set the parameter is refused by name, not run on stale presence."""
        if torch is None:
            self.skipTest("no torch")
        from scensim_batch import start_pool
        pool = start_pool.StartPool.__new__(start_pool.StartPool)
        pool.scenario, pool.sampled = XOSC, {"carol_here"}
        with self.assertRaisesRegex(start_pool.PoolError, "carol_here.*scensim.present"):
            pool.check_storyboard(None)
        pool.sampled = set()
        pool.check_storyboard(None)


if __name__ == "__main__":
    unittest.main()
