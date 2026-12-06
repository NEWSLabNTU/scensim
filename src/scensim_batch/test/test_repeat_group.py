"""State conditions on a maneuver of a repeated ManeuverGroup (issue 190; 092 K2.3).

SSv2's ManeuverGroup::start (maneuver_group.cpp 53-60) transitions every maneuver of the group
to startTransition on each execution, before the group runs them. A maneuver has
maximumExecutionCount 1 and no start() of its own, and an execution ends only with all its
maneuvers (so all their events) complete. So execution 2 and later take each maneuver through
startTransition, runningState, endTransition and back to completeState in the group's one
evaluate, rerunning no event. StoryboardElementStateCondition latches
(storyboard_element_state_condition.cpp): once its state has been seen it stays true. The
reference run is k23_repeat_group on SSv2's own simple_sensor_simulator (issue 190's
acceptance, NAS 092-replay-survey/243/issue190)."""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import CATALOGS, DT, START_FRAMES, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

XOSC = REPO / "scenarios" / "projects" / "k23_repeat_group" / "scenarios" / "k23_repeat_group.xosc"
EGO = {"x": 330.0, "y": -129.5, "yaw": 3.14115, "vx_map": 0.0, "vy_map": 0.0}
STATES = ("startTransition", "runningState", "endTransition", "completeState")
EDGES = ("none", "rising", "falling")


class Checker(unittest.TestCase):
    def test_it_compiles_with_no_executor_pending(self):
        from scensim_sampler import subset
        v = subset.check(XOSC)
        self.assertTrue(v.compiles, v.line())
        self.assertFalse([c for c in v.conditions if "a state condition on maneuver" in c],
                         v.conditions)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class QualifiedReference(unittest.TestCase):
    """SSv2 resolves `prefix::name` through the frames the prefixes name (scope.cpp
    lookupFrame), from the element whose trigger holds the condition (scensim #194): the
    watcher's `rep::m1` is maneuver m1 of ManeuverGroup rep."""

    def board(self, groups):
        """Act `a` with `groups` [(name, maneuvers)] and a watcher group `w` whose maneuver
        `wm` holds event `we`, the condition's frame."""
        from scensim_batch.storyboard import Node, Storyboard
        mgs = [Node("maneuverGroup", g, [Node("maneuver", m) for m in ms]) for g, ms in groups]
        we = Node("event", "we")
        mgs.append(Node("maneuverGroup", "w", [Node("maneuver", "wm", [we])]))
        act = Node("act", "a", mgs)
        sb = Storyboard(Node("storyboard", "storyboard", [Node("story", "s", [act])]), 1, {})
        return sb, we

    def test_a_prefix_names_the_enclosing_elements(self):
        from scensim_batch.storyboard import StoryboardError
        sb, we = self.board([("rep", ["m1"]), ("other", ["m1"])])
        rep = sb.by_name("maneuverGroup", "rep")
        self.assertIs(sb.resolve("rep::m1", we).parent, rep)
        self.assertEqual(sb.resolve("a::other::m1", we).parent.name, "other")
        for ref in ("nope::m1", "a::m1", "m1"):     # SSv2's preprocessor refuses each
            with self.assertRaisesRegex(StoryboardError, "No such variable named"):
                sb.resolve(ref, we)

    def test_two_matches_are_refused_as_ssv2_does(self):
        # two unnamed groups (unnamed frames, which resolvePrefix descends) each hold mm
        from scensim_batch.storyboard import StoryboardError
        sb, we = self.board([("", ["mm"]), ("", ["mm"])])
        with self.assertRaisesRegex(StoryboardError, "multiple StoryboardElements"):
            sb.resolve("mm::e", we)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class Run(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()
        if cls.world is None:
            return
        from scensim_batch import compile as C, core, playback
        from scensim_batch.storyboard import RUNNING, COMPLETE
        from sim_vehicle_ecu import batch as ecu_batch
        c = C.compile_scenario(XOSC, [{}], cls.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, cls.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=START_FRAMES, step_time=DT)
        run.reset()
        sb = run.storyboard
        cls.sb = sb
        names = [("act", "k23_act"), ("maneuverGroup", "rep"), ("event", "e1"), ("event", "e2"),
                 ("event", "e3")]
        names += [("event", f"w_{s}_{e}") for s in STATES for e in EDGES]
        cls.first = {}
        for _ in range(int(round(4.5 / DT))):
            run.step(cmds(1), DT)
            t = round(float(run.ctx.t[0]), 6)
            for kind, name in names:
                st = sb.state[id(sb.by_name(kind, name))][0]
                if name not in cls.first and bool((st == RUNNING) | (st == COMPLETE)):
                    cls.first[name] = t
            if int(sb.outcome[0]) != 0:
                break

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_e2_starts_with_the_groups_first_execution(self):
        """ManeuverGroup::start fires m3's startTransition before m2's events evaluate."""
        self.assertEqual(self.first["e2"], self.first["rep"])
        self.assertEqual(self.first["rep"], self.first["k23_act"])

    def test_a_falling_edge_on_a_latch_never_fires(self):
        for s in STATES:
            self.assertNotIn(f"w_{s}_falling", self.first, s)

    def test_the_edge_none_watchers(self):
        self.assertEqual(self.first["w_startTransition_none"], self.first["k23_act"])
        self.assertEqual(self.first["w_runningState_none"], self.first["k23_act"])
        self.assertEqual(self.first["w_endTransition_none"], self.first["e1"])
        self.assertEqual(self.first["w_completeState_none"], self.first["e1"])

    def test_three_executions_restart_the_maneuvers_not_their_events(self):
        sb = self.sb
        count = lambda kind, name: int(sb.count[id(sb.by_name(kind, name))][0])  # noqa: E731
        self.assertEqual(count("maneuverGroup", "rep"), 3)
        self.assertEqual(count("maneuver", "m1"), 3)
        self.assertEqual(count("event", "e1"), 1)
        self.assertEqual(count("event", "e3"), 1)
        self.assertEqual(count("action", "e1_hold"), 1)

    def test_success(self):
        from scensim_batch.storyboard import OUTCOMES
        self.assertEqual(OUTCOMES[int(self.sb.outcome[0])], "success")


if __name__ == "__main__":
    unittest.main()
