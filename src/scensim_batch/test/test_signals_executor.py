"""092 K2.3 signals in the batch run: RoadNetwork's TrafficSignals, Init's and the story's
TrafficSignalStateAction and TrafficSignalControllerAction, held to the scalar reference
(traffic_signals.TrafficSignals) tick by tick.

data/signals.xosc (Town01): what the test expects is SSv2's order (scenario_simulator_v2 at
scensim's pin): Init's actions before the first frame; each frame, the controllers
(ScenarioDefinition::evaluate: RoadNetwork, then the Storyboard), then the storyboard's actions,
SimulationTimeCondition reading this frame's time.
"""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_blind import CATALOGS, EGO, START_FRAMES  # noqa: E402
from test_speed_profile_executor import DT, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

XOSC = HERE / "data" / "signals.xosc"
SIGNAL_ROWS = ("TrafficSignalStateAction", "TrafficSignalControllerAction")


def batch_run(world, xosc, n=1):
    """test_blind.batch_run for n slots."""
    from scensim_batch import compile as C, core, playback
    from sim_vehicle_ecu import batch as ecu_batch
    c = C.compile_scenario(xosc, [{}] * n, world, catalogs=CATALOGS)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO] * n, n=n), comp,
                        start_frames=START_FRAMES, step_time=DT)
    run.reset()
    return c, run


LIGHTS = (43757, 43763)


def scalar(world):
    from scensim_batch import traffic_signals as T

    def c(name, phases, delay=float("nan"), reference=""):
        return T.Controller(name, [T.Phase(n, d, s) for n, d, s in phases], delay, reference)
    st = T.SignalState(world.signals)
    sig = T.TrafficSignals([
        c("main", [("go", 2.0, [("43763", "green")]),
                   ("stop", 1.5, [("43763", "red"), ("43757", "red")])]),
        c("follow", [("a", 1.5, [("43757", "green")]), ("b", 2.0, [("43757", "amber")])],
          0.5, "main")], st)
    return T, st, sig


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class SignalsAsSSv2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_the_run_holds_the_scalar_state_tick_by_tick(self):
        T, st, sig = scalar(self.world)
        st.set(43852, "red")                 # Init
        c, run = batch_run(self.world, XOSC, n=2)
        cols = [run.signals.lights.index(x) for x in LIGHTS]
        self.assertEqual(run.signals.stop[:, cols].tolist(), [[True, False]] * 2)
        jumped = setted = False
        seen = 0
        for _ in range(int(round(4.5 / DT))):
            run.step(cmds(2), DT)
            if run.outcome()[0] != "running":
                break
            t = float(run.ctx.t[0])
            sig.evaluate(t)
            if t > 1 and not jumped:
                sig.jump("main", "stop", t)
                jumped = True
            if t > 2.5 and not setted:
                st.set(43763, "green")
                setted = True
            want = [st.requires_stop(x) for x in LIGHTS]
            self.assertEqual(run.signals.stop[:, cols].tolist(), [want] * 2, f"t {t:.2f}")
            seen += 1
        self.assertTrue(jumped and setted)
        self.assertGreater(seen, 70)

    def test_a_reset_slot_starts_its_signals_again(self):
        _, run = batch_run(self.world, XOSC, n=2)
        for _ in range(int(round(1.5 / DT))):
            run.step(cmds(2), DT)
        run.reset(torch.tensor([False, True]))
        col = run.signals.lights.index(43763)
        cur = [int(x) for x in run.signals.cur[run.signals.by_name["main"]]]
        self.assertEqual(cur, [1, -1])        # slot 0 jumped to stop; slot 1 not begun again
        self.assertTrue(bool(run.signals.stop[0, col]))

    def test_a_signal_action_needs_an_export_with_its_lights(self):
        from scensim_batch import compile as C, world_lanelet
        bare = world_lanelet.LaneletWorld(self.world.lanelets, self.world.name, self.world.sha256)
        with self.assertRaisesRegex(C.CompileError, "traffic lights"):
            batch_run(bare, XOSC)


class Rows(unittest.TestCase):
    def test_both_signal_rows_run_in_the_batch(self):
        from scensim_sampler import subset
        from scensim_batch.storyboard import IMPLEMENTED
        for row in SIGNAL_ROWS:
            self.assertNotIn(row, subset.EXECUTOR_PENDING)
            self.assertIn(row, IMPLEMENTED)


class BulbReadersRefused(unittest.TestCase):
    """The batch keeps a stop flag per light, not its bulbs (133, 2026-12-06): a condition that
    reads a light's state stays refused by name; porting one brings the bulb sets back."""

    def test_signal_conditions_are_refused_by_name(self):
        import tempfile
        from scensim_sampler import subset
        conds = {
            "TrafficSignalCondition": '<TrafficSignalCondition name="43763" state="red" />',
            "TrafficSignalControllerCondition":
                '<TrafficSignalControllerCondition trafficSignalControllerRef="main" phase="stop" />',
        }
        for tag, cond in conds.items():
            text = XOSC.read_text().replace(
                '<SimulationTimeCondition value="2.5" rule="greaterThan" />', cond)
            with tempfile.TemporaryDirectory() as tmp:
                x = Path(tmp) / "case.xosc"
                x.write_text(text)
                v = subset.check(x)
            self.assertFalse(v.compiles, tag)
            self.assertIn(tag, v.line(), tag)


if __name__ == "__main__":
    unittest.main()
