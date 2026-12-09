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


class FakeSampler:
    """The pool's sampler, its records drawn in the order given: `values` the carol_here of
    each record, in draw order, chunk after chunk."""

    def __init__(self, path, values):
        from types import SimpleNamespace
        self.scenario = SimpleNamespace(path=str(path), parameters={"carol_here": None})
        self.values, self.drawn = list(values), 0

    def draw(self, n, seed):
        from types import SimpleNamespace
        # past the values given, carol present (the pool refills ahead of what a test takes)
        vals = (self.values[self.drawn:] + [True] * n)[:n]
        out = [{"id": f"r{self.drawn + i}", "values": {"carol_here": v}}
               for i, v in enumerate(vals)]
        self.drawn += len(out)
        return SimpleNamespace(records=out, summary=lambda: f"{len(out)} drawn")


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class PresentInAStartPool(unittest.TestCase):
    """Issue 271: a pooled reset gives each slot its record's presence (`StartPool.
    write_presence`, before `BatchRun.reset`, beside `write_init` and `Storyboard.rebind`), as
    a compile of those records as slots gives it."""

    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def pooled(self, pool_values, chunk=2, compiled_with=BOTH):
        """(pool, compiled, run): the env's compile of `compiled_with` (one slot each), and a
        pool whose records carry `pool_values` in draw order."""
        from scensim_batch import core, playback, start_pool
        from sim_vehicle_ecu import batch as ecu_batch
        path = case()
        c = compile_case(self.world, path, compiled_with)
        n = len(compiled_with)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO] * n, n=n), comp,
                            start_frames=START_FRAMES, step_time=DT)
        pool = start_pool.StartPool(path, self.world, seed=7, chunk=chunk, catalogs=CATALOGS,
                                    background=False, sampler=FakeSampler(path, pool_values))
        pool.check_storyboard(c.storyboard)
        return pool, c, run

    def start(self, pool, c, run, ids):
        """The env's pooled reset of slots `ids` (env.py `_draw_starts`, then `run.reset`)."""
        rows = pool.take(len(ids))
        pool.write_init(c, ids, rows)
        pool.write_presence(run, ids, rows)
        if c.storyboard is not None:
            c.storyboard.rebind([pool.record(r) for r in rows], ids)
        mask = [k in ids for k in range(c.n)]
        return run.reset(mask=mask)

    def frames(self, run, first, seconds=1.5):
        out = [first]
        for _ in range(int(round(seconds / DT))):
            out.append(run.step(cmds(run.c.n), DT))
            if all(o != "running" for o in run.outcome()):
                break
        return out

    def test_a_pooled_reset_takes_each_records_presence(self):
        """The env compiled carol present in slot 0, absent in slot 1; the pool's records swap
        them. The run is the records', not the compile's: masks, watchers, NaN frames."""
        pool, c, run = self.pooled([False, True])
        carol = [e.name for e in c.entities].index("carol")
        frames = self.frames(run, self.start(pool, c, run, [0, 1]))
        self.assertEqual(run.storyboard.errors, {})
        for name in WATCHERS:
            self.assertEqual(fired(run, name), [False, True], name)
        for f in frames[1:]:
            self.assertTrue(math.isnan(float(f["x"][0, carol])))
            self.assertFalse(math.isnan(float(f["x"][1, carol])))
        self.assertEqual(run.added[:, carol].tolist(), [False, True])

    def test_each_reset_takes_its_next_records_presence_both_ways(self):
        pool, c, run = self.pooled([False, True, True, False])
        carol = [e.name for e in c.entities].index("carol")
        self.start(pool, c, run, [0, 1])
        self.assertEqual(run.present[:, carol].tolist(), [False, True])
        self.start(pool, c, run, [0, 1])
        self.assertEqual(run.present[:, carol].tolist(), [True, False])
        self.assertEqual(run.added[:, carol].tolist(), [True, False])

    def test_one_slot_reset_alone_keeps_the_others(self):
        pool, c, run = self.pooled([False, False])
        carol = [e.name for e in c.entities].index("carol")
        self.start(pool, c, run, [0])
        self.assertEqual(run.present[:, carol].tolist(), [False, False])

    def test_a_pooled_slot_runs_as_a_compile_of_its_record(self):
        """Every entity's frames of a pooled run equal those of the same records compiled as
        slots (NaN where absent in both)."""
        pool, c, run = self.pooled([False, True])
        got = self.frames(run, self.start(pool, c, run, [0, 1]))
        _, _, want = run_case(self.world, case(), [{"values": {"carol_here": False}},
                                                   {"values": {"carol_here": True}}])
        self.assertEqual(len(got), len(want))
        for g, w in zip(got, want):
            for key in ("x", "y"):
                self.assertTrue(torch.allclose(g[key], w[key], equal_nan=True, atol=0, rtol=0),
                                key)

    def test_a_pool_no_longer_refuses_a_record_that_sets_presence(self):
        from scensim_batch import start_pool
        pool = start_pool.StartPool.__new__(start_pool.StartPool)
        pool.scenario, pool.sampled = XOSC, {"carol_here"}
        pool.check_storyboard(None)

    def test_a_run_compiled_without_presence_is_refused_by_name(self):
        from types import SimpleNamespace
        from scensim_batch import start_pool
        pool, c, run = self.pooled([False, True])
        bare = SimpleNamespace(comes_and_goes=False, present0=run.present0.clone())
        with self.assertRaisesRegex(start_pool.PoolError, "scensim.present.*presence"):
            pool.write_presence(bare, [0], pool.take(1))

    def test_the_env_writes_presence_before_the_reset(self):
        """env.py's `_draw_starts` calls `write_presence` (its reset follows it in `_reset_idx`);
        read from the code, since the env needs Isaac Lab."""
        import ast
        src = (HERE.parent / "scensim_batch" / "env.py").read_text()
        fn = next(n for n in ast.walk(ast.parse(src))
                  if isinstance(n, ast.FunctionDef) and n.name == "_draw_starts")
        calls = [n.func.attr for n in ast.walk(fn)
                 if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]
        self.assertIn("write_presence", calls)


if __name__ == "__main__":
    unittest.main()
