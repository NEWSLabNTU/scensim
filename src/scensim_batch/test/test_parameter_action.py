"""ParameterAction (SetAction) mid-run in the batch (092 section 13): integer parameters only.

SSv2 (scenario_simulator_v2 bacd9865): ParameterAction dispatches to ParameterSetAction or
ParameterModifyAction (openscenario_interpreter parameter_action.cpp 23-29) and ends as it starts
(34). ParameterSetAction::start writes the value at once, boost::lexical_cast to the declared type
(parameter_set_action.cpp 37-61). A ParameterCondition reads the parameter each evaluation
(parameter_condition.cpp 71-78; `compare`, 35, by the declared type: an Integer against
Integer(value)). So, as SSv2 evaluates the storyboard in document order each frame, a condition
after the set in that order sees the new value in the same frame, and one before it sees the value
in the next frame."""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import DT, run_sp, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

BASE = (REPO / "scenarios" / "projects" / "k219_speed_dimension" / "scenarios"
        / "k219_speed_dimension.xosc")


def event(name, action, condition):
    return (f'<Event name="{name}" priority="parallel"><Action name="{name}_a">{action}</Action>'
            f'<StartTrigger><ConditionGroup><Condition name="{name}_c" delay="0" '
            f'conditionEdge="none"><ByValueCondition>{condition}</ByValueCondition></Condition>'
            f'</ConditionGroup></StartTrigger></Event>')


NOOP = '<UserDefinedAction><CustomCommandAction type=":" /></UserDefinedAction>'


def set_p(value, kind="SetAction"):
    return (f'<GlobalAction><ParameterAction parameterRef="p"><{kind} value="{value}" />'
            f'</ParameterAction></GlobalAction>')


def p_is(value):
    return f'<ParameterCondition parameterRef="p" value="{value}" rule="equalTo" />'


def scenario(tmp, ptype="integer", init="0", set_value="1", kind="SetAction"):
    """BASE with parameter p and three events before time_up, in this document order: `before`
    (p == 1), `setter` (at t > 2, p := set_value), `after` (p == 1)."""
    s = BASE.read_text()
    assert s.count("<ParameterDeclarations />") == 1
    s = s.replace("<ParameterDeclarations />", f'<ParameterDeclarations><ParameterDeclaration '
                  f'name="p" parameterType="{ptype}" value="{init}" /></ParameterDeclarations>')
    anchor = '<Event name="time_up"'
    assert s.count(anchor) == 1
    timed = '<SimulationTimeCondition value="2" rule="greaterThan" />'
    s = s.replace(anchor, event("before", NOOP, p_is(1)) + event("setter", set_p(set_value, kind),
                                                                   timed)
                  + event("after", NOOP, p_is(1)) + anchor)
    p = Path(tmp) / "param.xosc"
    p.write_text(s)
    return p


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class SetMidRun(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def started(self, run, names, steps):
        """The tick (ctx.t) each named event first leaves standby."""
        sb = run.storyboard
        nodes = {n: sb.by_name("event", n) for n in names}
        seen = {}
        for _ in range(steps):
            run.step(cmds(1), DT)
            for n, x in nodes.items():
                if n not in seen and int(sb.state[id(x)][0]) != 0:
                    seen[n] = float(run.ctx.t[0])
        return seen

    def test_a_condition_after_the_set_sees_it_that_frame_one_before_the_next(self):
        with tempfile.TemporaryDirectory() as tmp:
            _, run, _ = run_sp(self.world, xosc=str(scenario(tmp)), steps=1)
            seen = self.started(run, ("before", "setter", "after"), int(round(4.0 / DT)))
        self.assertEqual(set(seen), {"before", "setter", "after"})
        self.assertEqual(seen["after"], seen["setter"])
        self.assertAlmostEqual(seen["before"], seen["setter"] + DT, delta=DT / 4)

    def test_a_reset_slot_starts_from_the_declared_value(self):
        with tempfile.TemporaryDirectory() as tmp:
            _, run, _ = run_sp(self.world, xosc=str(scenario(tmp)), steps=1)
            self.started(run, ("setter",), int(round(3.0 / DT)))
            sb = run.storyboard
            self.assertEqual(int(sb.params["p"][0]), 1)
            sb.reset(torch.ones(1, dtype=torch.bool))
            self.assertEqual(int(sb.params["p"][0]), 0)

    def refused(self, **kw):
        from scensim_batch.compile import CompileError
        from scensim_batch.storyboard import StoryboardError
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises((CompileError, StoryboardError)) as e:
                run_sp(self.world, xosc=str(scenario(tmp, **kw)), steps=1)
        return str(e.exception)

    def test_a_parameter_that_is_not_an_integer_is_refused_by_name(self):
        msg = self.refused(ptype="double", init="0.0", set_value="1.0")
        self.assertIn("'p'", msg)
        self.assertIn("integer", msg)

    def test_a_value_that_is_not_an_integer_is_refused_by_name(self):
        msg = self.refused(set_value="1.5")
        self.assertIn("'1.5'", msg)
        self.assertIn("integer", msg)

    def test_a_modify_action_is_refused_by_name(self):
        msg = self.refused(kind="ModifyAction")
        self.assertIn("ModifyAction", msg)


class TheCheckerTakesASetAction(unittest.TestCase):
    def test_set_is_batch_and_modify_is_seats(self):
        from scensim_sampler import subset
        for tag in ("ParameterAction", "SetAction", "ParameterSetAction"):
            self.assertEqual(subset.TABLE[tag][0], subset.BATCH, tag)
        for tag in ("ModifyAction", "ParameterModifyAction"):
            self.assertEqual(subset.TABLE[tag][0], subset.SEATS, tag)


if __name__ == "__main__":
    unittest.main()
