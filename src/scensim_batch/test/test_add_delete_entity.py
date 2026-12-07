"""092 section 13: AddEntityAction and DeleteEntityAction in the batch, as SSv2 (red first).

data/add_delete.xosc: `bob`, a default vehicle no Init action places, is added at SimulationTime
> 1 and deleted at > 2, then deleted again at > 2.5. What the tests expect is SSv2's control flow
(scenario_simulator_v2 7e98ecc4f), not the batch's output:

- AddEntityAction::operator() (add_entity_action.cpp 48-183) spawns and teleports the entity and
  sets the ScenarioObject's `is_added`, which nothing resets; an Add on an entity already added
  throws SemanticError 'Applying action AddEntityAction to an entity "bob" that has already been
  added.' (174-180), an error.
- An entity not yet added is not in the entity manager: a ReachPositionCondition on it is NaN, so
  false (simulator_core.hpp 123-161); a SpeedCondition on it is NaN, so false
  (speed_condition.cpp 52, `isAdded`).
- DeleteEntityAction is API::despawn (delete_entity_action.cpp 22-25), which erases the entity if
  it exists and ignores the result: deleting twice, or deleting what was never added, is a no-op.
- After a delete `is_added` stays true, so a SpeedCondition on the entity calls getEntity, which
  throws 'Entity : "bob" does not exist.' (entity_manager.cpp 292-298), an error; so does a
  PrivateAction started on a deleted entity or on one never added.
- A ConditionGroup evaluates every condition, no short-circuit (condition_group.cpp 29), so a
  condition that throws throws whatever its group's other conditions say.

The section 13 design names the batch's presence mask `present` [N, E], read here per tick.
"""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_blind import batch_run  # noqa: E402
from test_speed_profile_executor import DT, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

XOSC = HERE / "data" / "add_delete.xosc"
ADD = ('<Action name="add_bob_{k}"><GlobalAction><EntityAction entityRef="bob"><AddEntityAction>'
       '<Position><WorldPosition x="300.00" y="-129.51" z="0.30" h="3.14115" p="0" r="0" />'
       '</Position></AddEntityAction></EntityAction></GlobalAction></Action>')
DEL = ('<Action name="delete_bob_{k}"><GlobalAction><EntityAction entityRef="bob">'
       '<DeleteEntityAction /></EntityAction></GlobalAction></Action>')
SPEED = ('<Action name="speed_bob_{k}"><PrivateAction><LongitudinalAction><SpeedAction>'
         '<SpeedActionDynamics dynamicsShape="step" value="0" dynamicsDimension="time" />'
         '<SpeedActionTarget><AbsoluteTargetSpeed value="1" /></SpeedActionTarget>'
         '</SpeedAction></LongitudinalAction></PrivateAction></Action>')
RIDE = ('<Action name="ride_bob"><PrivateAction><RoutingAction><FollowTrajectoryAction '
        'initialDistanceOffset="0"><TimeReference><Timing domainAbsoluteRelative="relative" '
        'offset="0" scale="1" /></TimeReference>'
        '<TrajectoryFollowingMode followingMode="position" />'
        '<TrajectoryRef><Trajectory name="bob_line" closed="false"><ParameterDeclarations />'
        '<Shape><Polyline>'
        '<Vertex><Position><WorldPosition x="290.00" y="-129.51" z="0.00" h="3.14115" '
        'p="0" r="0" /></Position></Vertex>'
        '<Vertex><Position><WorldPosition x="270.00" y="-129.51" z="0.00" h="3.14115" '
        'p="0" r="0" /></Position></Vertex>'
        '</Polyline></Shape></Trajectory></TrajectoryRef></FollowTrajectoryAction>'
        '</RoutingAction>'
        '</PrivateAction></Action>')
LOG = '<Action name="log_{k}"><UserDefinedAction><CustomCommandAction type="test({k})" /></UserDefinedAction></Action>'


def at(t):
    return ('<StartTrigger><ConditionGroup><Condition name="c" delay="0" conditionEdge="none">'
            f'<ByValueCondition><SimulationTimeCondition value="{t}" rule="greaterThan" />'
            '</ByValueCondition></Condition></ConditionGroup></StartTrigger>')


def speed_of_bob():
    return ('<StartTrigger><ConditionGroup><Condition name="bob_fast" delay="0" conditionEdge="none">'
            '<ByEntityCondition><TriggeringEntities triggeringEntitiesRule="any">'
            '<EntityRef entityRef="bob" /></TriggeringEntities><EntityCondition>'
            '<SpeedCondition value="5" rule="greaterThan" /></EntityCondition></ByEntityCondition>'
            '</Condition></ConditionGroup></StartTrigger>')


def group(name, actor, action, trigger):
    return (f'<ManeuverGroup maximumExecutionCount="1" name="{name}"><Actors selectTriggeringEntities='
            f'"false"><EntityRef entityRef="{actor}" /></Actors><Maneuver name="{name}_m">'
            f'<Event name="{name}_e" priority="parallel">{action}{trigger}</Event></Maneuver>'
            '</ManeuverGroup>')


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class AddDeleteAsSSv2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def run_case(self, extra="", until=4.5):
        """Steps the scenario with `extra` maneuver groups; (per tick (t, bob present),
        error text or None, the tick it ended in as an error, the outcome)."""
        import tempfile
        text = XOSC.read_text().replace("<!--EXTRA-->", extra)
        with tempfile.TemporaryDirectory() as tmp:
            x = Path(tmp) / "case.xosc"
            x.write_text(text)
            c, run = batch_run(self.world, x)
        bob = [e.name for e in c.entities].index("bob")
        seen = []
        for _ in range(int(round(until / DT))):
            run.step(cmds(1), DT)
            t = float(run.ctx.t[0])
            seen.append((t, bool(run.present[0, bob])))
            if run.storyboard.errors:
                return seen, " ".join(map(str, run.storyboard.errors.values())), t, None
            if run.outcome()[0] != "running":
                break
        return seen, None, None, run.outcome()[0]

    def test_bob_is_absent_until_its_add_and_after_its_delete(self):
        seen, err, _, outcome = self.run_case()
        self.assertIsNone(err)
        self.assertEqual(outcome, "success")          # the second delete is a no-op
        first = next(t for t, p in seen if p)
        last = max(t for t, p in seen if p)
        self.assertGreaterEqual(first, 1.0)
        self.assertLessEqual(first, 1.0 + 2 * DT)
        self.assertGreaterEqual(last, 2.0 - DT)
        self.assertLessEqual(last, 2.0 + 2 * DT)
        self.assertTrue(all(p for t, p in seen if first <= t <= last))

    def test_a_condition_on_bob_waits_for_its_add(self):
        """bob_here (ReachPosition, 1 km tolerance) is NaN while bob is absent: the event it
        starts does not run before the add."""
        _, run = None, None
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            x = Path(tmp) / "case.xosc"
            x.write_text(XOSC.read_text().replace("<!--EXTRA-->", ""))
            _, run = batch_run(self.world, x)
        cond = next(x for x in run.storyboard.conditions() if x.name == "bob_here")
        fired = None
        for _ in range(int(round(1.5 / DT))):
            run.step(cmds(1), DT)
            if fired is None and bool(cond.current[0]):
                fired = float(run.ctx.t[0])
        self.assertIsNotNone(fired)
        self.assertGreaterEqual(fired, 1.0)

    def test_the_closest_gap_has_no_gap_to_an_absent_entity(self):
        """score.ClosestGap (092 K11f) measures the ego's gap to the entities in the scene: bob,
        absent before its add, is in no gap (the seats gap trace has no frame of it), so the
        slot's closest gap stays unset until the add and is then bob's clearance, not 0
        (243, 2026-12-02: a NaN box read as touching)."""
        import tempfile
        from scensim_batch import score as S
        with tempfile.TemporaryDirectory() as tmp:
            x = Path(tmp) / "case.xosc"
            x.write_text(XOSC.read_text().replace("<!--EXTRA-->", ""))
            _, run = batch_run(self.world, x)
        cg = S.ClosestGap(run)
        cg.begin(run.reset())
        while float(run.ctx.t[0]) < 0.9:
            cg.record(run.step(cmds(1), DT))
        self.assertEqual(float(cg.best[0]), float("inf"))
        self.assertEqual(int(cg.best_entity[0]), -1)
        while float(run.ctx.t[0]) < 1.5:
            cg.record(run.step(cmds(1), DT))
        self.assertGreater(float(cg.best[0]), 1.0)      # bob is 5 m ahead in the other lane

    def test_a_ride_started_in_the_adds_tick_starts_from_the_add_position(self):
        """Issue 233: SSv2's AddEntityAction spawns and teleports bob at once
        (add_entity_action.cpp 48-183), so a FollowTrajectoryAction started later in the same
        evaluation (the ride's event, after bob_add in story order, on the same condition)
        reads bob's status at the add position, at rest: the ride runs, westward along its
        line, and bob's status at the add's step is the add pose (300.00, -129.51). The step
        SpeedAction sets 5 m/s at once, and the untimed ride keeps it: 5 x 0.05 = 0.25 m west
        per step after the add's (as seats' i6: the add pose at the add's step, then 7.5 x 0.05
        per step)."""
        import tempfile
        speed = SPEED.format(k="ride").replace('value="1"', 'value="5"')
        extra = group("ride", "bob", speed + RIDE, at(1))
        with tempfile.TemporaryDirectory() as tmp:
            x = Path(tmp) / "case.xosc"
            x.write_text(XOSC.read_text().replace("<!--EXTRA-->", extra))
            c, run = batch_run(self.world, x)
        bob = [e.name for e in c.entities].index("bob")
        at_add, n_add, last, n = None, None, None, 0
        for n in range(int(round(1.8 / DT))):
            obs = run.step(cmds(1), DT)
            self.assertFalse(run.storyboard.errors, run.storyboard.errors)
            if at_add is None and bool(run.present[0, bob]):
                at_add, n_add = (float(obs["x"][0, bob]), float(obs["y"][0, bob])), n
            last = (float(obs["x"][0, bob]), float(obs["y"][0, bob]))
        self.assertIsNotNone(at_add)
        self.assertAlmostEqual(at_add[0], 300.00, places=6)
        self.assertAlmostEqual(at_add[1], -129.51, places=6)
        self.assertGreater(n - n_add, 10)
        self.assertAlmostEqual(last[0], 300.00 - 5.0 * DT * (n - n_add), delta=1e-6)
        self.assertAlmostEqual(last[1], -129.51, delta=0.05)

    def test_a_ride_deleted_by_the_evaluation_that_completes_it_is_no_error(self):
        """Issue 234 (i6 at 1081): bob rides an untimed trajectory at 5 m/s, and an event on
        the ride's completeState deletes him. SSv2 evaluates, then updates. The evaluation that
        completes the ride also runs the delete, and the next update has no bob. So SSv2 never
        has bob present with his trajectory done, and never lane-follows him (the batch's
        ROUTE_NOT_PORTED). The run succeeds. The base deletes move past the ride (30 m at
        5 m/s from the add at 1 s: done after 7 s)."""
        import tempfile
        speed = SPEED.format(k="ride").replace('value="1"', 'value="5"')
        done = ('<StartTrigger><ConditionGroup><Condition name="ride_done" delay="0" '
                'conditionEdge="none"><ByValueCondition><StoryboardElementStateCondition '
                'storyboardElementType="action" storyboardElementRef="ride::ride_m::ride_e::ride_bob" '
                'state="completeState" /></ByValueCondition></Condition></ConditionGroup>'
                '</StartTrigger>')
        extra = (group("ride", "bob", speed + RIDE, at(1))
                 + group("ride_end", "bob", DEL.format(k=9), done))
        text = XOSC.read_text().replace("<!--EXTRA-->", extra)
        for old, new in (("2", "11"), ("2.5", "11.5"), ("4", "12")):
            cond = f'<SimulationTimeCondition value="{old}" rule="greaterThan" />'
            self.assertEqual(text.count(cond), 1)
            text = text.replace(cond, cond.replace(f'"{old}"', f'"{new}"'))
        with tempfile.TemporaryDirectory() as tmp:
            x = Path(tmp) / "case.xosc"
            x.write_text(text)
            c, run = batch_run(self.world, x)
        bob = [e.name for e in c.entities].index("bob")
        seen = []
        for _ in range(int(round(12.5 / DT))):
            run.step(cmds(1), DT)
            self.assertFalse(run.storyboard.errors, run.storyboard.errors)
            seen.append((float(run.ctx.t[0]), bool(run.present[0, bob])))
            if run.outcome()[0] != "running":
                break
        self.assertEqual(run.outcome()[0], "success")
        last = max(t for t, p in seen if p)
        self.assertGreater(last, 7.0)
        self.assertLess(last, 11.0)        # deleted at the ride's end, not by the base's delete

    def test_a_delete_before_the_add_is_a_no_op(self):
        _, err, _, outcome = self.run_case(group("early_delete", "bob", DEL.format(k=0), at(0.5)))
        self.assertIsNone(err)
        self.assertEqual(outcome, "success")

    def test_a_second_add_is_an_error(self):
        _, err, t, _ = self.run_case(group("again", "bob", ADD.format(k=2), at(1.5)))
        self.assertIn('Applying action AddEntityAction to an entity "bob" that has already '
                      'been added.', err or "")
        self.assertAlmostEqual(t, 1.5, delta=2 * DT)

    def test_an_add_after_the_delete_is_an_error(self):
        _, err, t, _ = self.run_case(group("readd", "bob", ADD.format(k=3), at(3)))
        self.assertIn("has already been added", err or "")
        self.assertAlmostEqual(t, 3.0, delta=2 * DT)

    def test_a_speed_condition_on_bob_is_false_while_absent_and_an_error_once_deleted(self):
        _, err, t, _ = self.run_case(group("fast", "ego", LOG.format(k="fast"), speed_of_bob()))
        self.assertIn('Entity : "bob" does not exist.', err or "")
        self.assertGreaterEqual(t, 2.0)
        self.assertLessEqual(t, 2.0 + 2 * DT)

    def test_a_private_action_on_a_deleted_bob_is_an_error(self):
        _, err, t, _ = self.run_case(group("late_speed", "bob", SPEED.format(k=3), at(3)))
        self.assertIn('Entity : "bob" does not exist.', err or "")
        self.assertAlmostEqual(t, 3.0, delta=2 * DT)

    def test_a_private_action_on_bob_before_its_add_is_an_error(self):
        _, err, t, _ = self.run_case(group("early_speed", "bob", SPEED.format(k=0), at(0.5)))
        self.assertIn('Entity : "bob" does not exist.', err or "")
        self.assertAlmostEqual(t, 0.5, delta=2 * DT)


if __name__ == "__main__":
    unittest.main()
