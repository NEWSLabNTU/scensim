"""CustomCommandAction in the batch (092 section 13): SSv2's `test(...)` command, and every other
command name refused by name (the batch never runs a process).

SSv2 (scenario_simulator_v2 bacd9865): makeCustomCommand (openscenario_interpreter
custom_command_action.cpp 342-381) matches the type against FunctionCallExpression::pattern
(regex/function_call_expression.hpp 36-41); a name in its table (365-368) is that command, built
from splitParameters (43-55); anything else is fork-exec'd as a process (380). `test` is
TestCommand (312-326): it logs "test" and each parameter at INFO and does nothing else; like
every CustomCommand it ends as it starts (custom_command_action.hpp 187-189)."""
import sys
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


def with_command(tmp, type_, at=2.0):
    """BASE with one more event in time_up's maneuver: a CustomCommandAction `type_` that
    starts when the simulation time passes `at`."""
    s = BASE.read_text()
    anchor = '<Event name="time_up"'
    assert s.count(anchor) == 1
    event = (f'<Event name="cmd_event" priority="parallel"><Action name="cmd">'
             f'<UserDefinedAction><CustomCommandAction type="{type_}" /></UserDefinedAction>'
             f'</Action><StartTrigger><ConditionGroup><Condition name="cmd_t" delay="0" '
             f'conditionEdge="none"><ByValueCondition><SimulationTimeCondition value="{at}" '
             f'rule="greaterThan" /></ByValueCondition></Condition></ConditionGroup>'
             f'</StartTrigger></Event>')
    s = s.replace(anchor, event + anchor)
    p = Path(tmp) / "cmd.xosc"
    p.write_text(s)
    return p


class SplitAsSSv2(unittest.TestCase):
    """The parameters SSv2's TestCommand logs: splitParameters' captures, quotes kept."""

    def test_plain_and_quoted_parameters(self):
        from scensim_batch.storyboard import function_call
        self.assertEqual(function_call("test(i1, brake, i1_lead)"),
                         ("test", ("i1", "brake", "i1_lead")))
        self.assertEqual(function_call('test(a, "b, c")'), ("test", ("a", '"b, c"')))
        self.assertEqual(function_call("test"), ("test", ()))
        self.assertEqual(function_call("test()"), ("test", ()))

    def test_a_type_the_pattern_does_not_match_is_none(self):
        """SSv2 fork-execs it (custom_command_action.cpp 380)."""
        from scensim_batch.storyboard import function_call
        self.assertIsNone(function_call("echo hello"))
        self.assertIsNone(function_call("test(a"))


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class TestCommandInTheBatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_it_ends_as_it_starts_and_logs_its_parameters(self):
        import tempfile
        from scensim_batch.storyboard import COMPLETE
        with tempfile.TemporaryDirectory() as tmp:
            xosc = with_command(tmp, "test(i1, brake, i1_lead)")
            _, run, _ = run_sp(self.world, xosc=str(xosc), steps=1)
            sb = run.storyboard
            node = sb.by_name("action", "cmd")
            done = None
            for _ in range(int(round(4.0 / DT))):
                run.step(cmds(1), DT)
                if done is None and bool(sb.state[id(node)][0] == COMPLETE):
                    done = float(run.ctx.t[0])
            self.assertIsNotNone(done)
            self.assertGreater(done, 2.0)
            self.assertEqual(sb.test_log, [(done, 0, ("i1", "brake", "i1_lead"))])
            self.assertNotIn(0, sb.errors)

    def test_any_other_command_name_is_refused_by_name(self):
        """printParameter is in SSv2's table, but the batch takes `test` only; a name outside the
        table is a process (fork-exec), which the batch never runs."""
        import tempfile
        from scensim_batch.compile import CompileError
        from scensim_batch.storyboard import StoryboardError
        for type_, name in (("printParameter(x)", "printParameter"), ("my_tool", "my_tool"),
                            ("echo hello", "echo hello")):
            with tempfile.TemporaryDirectory() as tmp:
                xosc = with_command(tmp, type_)
                with self.assertRaises((CompileError, StoryboardError)) as e:
                    run_sp(self.world, xosc=str(xosc), steps=1)
                self.assertIn(repr(name), str(e.exception))
                self.assertIn("never runs", str(e.exception))

    def test_the_storyboard_refuses_what_the_checker_would(self):
        """Behind the checker, the storyboard refuses a command by name too."""
        from scensim_batch import storyboard as S
        err = S._no_process("here", "printParameter(x)")
        self.assertIn("'printParameter(x)'", str(err))
        self.assertIn("never runs", str(err))


class TheCheckerTakesTest(unittest.TestCase):
    def test_test_is_batch_and_a_process_is_seats(self):
        from scensim_sampler import subset
        self.assertEqual(subset.COMMANDS["test"][0], subset.BATCH)
        self.assertNotIn("printParameter", subset.COMMANDS)


if __name__ == "__main__":
    unittest.main()
