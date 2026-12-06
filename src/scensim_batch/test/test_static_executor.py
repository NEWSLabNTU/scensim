"""A static entity in the batch (092 K2.3, `scensim.static`; compilable-subset.md).

SSv2 ignores `scensim.static` (our checker's property); the controller's `maxSpeed = 0` the
checker requires beside it is what holds the car on seats: applyAssignControllerAction
(simulator_core.hpp 357-381) sets its velocity limit and its behaviour's max_speed to it, so it
is an ordinary default vehicle (spawned on its lanelet offset, in every other vehicle's front
view and every condition) whose lane following targets 0. The batch runs it the same way: its
default vehicle with the controller's maxSpeed as its max_speed, not a prop."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import CATALOGS, DT, START_FRAMES, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

XOSC = REPO / "scenarios" / "projects" / "k23_static" / "scenarios" / "k23_static.xosc"
CS6 = REPO / "src" / "scensim_sampler" / "examples" / "cases" / "cs6_cut_out_stopped_car.xosc"
# k23_static's ego start, held there (TruthPlayback): both vehicles are ahead of it
EGO = {"x": 330.0, "y": -129.5, "yaw": 3.14115, "vx_map": 0.0, "vy_map": 0.0}


def batch_run(world, xosc, n=1):
    from scensim_batch import compile as C, core, playback
    from sim_vehicle_ecu import batch as ecu_batch
    c = C.compile_scenario(xosc, [{}] * n, world, catalogs=CATALOGS)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO] * n, n=n), comp,
                        start_frames=START_FRAMES, step_time=DT)
    run.reset()
    return c, run


def static_xosc(tmp, max_speed="0", static="true"):
    """k23_static with `parked`'s controller properties changed."""
    text = XOSC.read_text()
    text = text.replace('<Property name="scensim.static" value="true" />',
                        f'<Property name="scensim.static" value="{static}" />')
    text = text.replace('<Property name="maxSpeed" value="0" />',
                        f'<Property name="maxSpeed" value="{max_speed}" />')
    p = Path(tmp) / "k23_static_variant.xosc"
    p.write_text(text)
    return p


class Checker(unittest.TestCase):
    """scensim_sampler's subset: a static entity compiles, with no executor pending."""

    def test_k23_static_compiles_unconditionally(self):
        from scensim_sampler import subset
        v = subset.check(XOSC)
        self.assertTrue(v.compiles, v.line())
        self.assertFalse([c for c in v.conditions if c.startswith(subset.STATIC + ":")],
                         v.conditions)

    def test_cs6_keeps_only_its_other_conditions(self):
        from scensim_sampler import subset
        v = subset.check(CS6)
        self.assertTrue(v.compiles, v.line())
        self.assertFalse([c for c in v.conditions if c.startswith(subset.STATIC + ":")],
                         v.conditions)
        self.assertTrue(v.conditions, "CS6 still needs its camera and models")

    def test_a_static_entity_with_a_speed_action_is_still_refused(self):
        from scensim_sampler import subset
        text = CS6.read_text()
        self.assertIn('entityRef="stopped"', text)
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "static_moved.xosc"
            p.write_text(XOSC.read_text().replace(
                '<Private entityRef="parked">',
                '<Private entityRef="parked">\n\t\t\t\t\t<PrivateAction><LongitudinalAction>'
                '<SpeedAction><SpeedActionDynamics dynamicsShape="step" value="0" '
                'dynamicsDimension="time" /><SpeedActionTarget><AbsoluteTargetSpeed '
                'value="3" /></SpeedActionTarget></SpeedAction></LongitudinalAction>'
                '</PrivateAction>'))
            with self.assertRaisesRegex(subset.SubsetError, "static entity has no motion"):
                subset.check(p)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class Compile(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_the_static_entity_is_a_default_vehicle_at_max_speed_0(self):
        from scensim_batch import compile as C
        c = C.compile_scenario(XOSC, [{}], self.world, catalogs=CATALOGS)
        e = c.entities[c.index("parked")]
        self.assertEqual(e.role, "default")
        self.assertEqual(e.max_speed, 0.0)
        f = c.entities[c.index("follower")]
        self.assertEqual(f.role, "default")
        self.assertIsNone(f.max_speed)

    def test_a_controller_max_speed_other_than_0_is_not_compiled_yet(self):
        """Only a static entity's 0 has a seats check (k23_static); another maxSpeed, with or
        without scensim.static, is refused by name."""
        import tempfile
        from scensim_batch import compile as C
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex((C.CompileError, ValueError), "maxSpeed"):
                C.compile_scenario(static_xosc(tmp, max_speed="5", static="false"), [{}],
                                   self.world, catalogs=CATALOGS)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class Run(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()
        if cls.world is None:
            return
        c, run = batch_run(cls.world, XOSC, n=2)
        cls.c, cls.brun = c, run
        p, f = run.defaults.index(c.index("parked")), run.defaults.index(c.index("follower"))
        cls.trace = []
        from scensim_batch.storyboard import RUNNING, COMPLETE
        cls.first = {}
        for k in range(int(round(26.0 / DT))):
            obs = run.step(cmds(2), DT)
            t = float(run.ctx.t[0])
            cls.trace.append((t, float(obs["x"][0, c.index("parked")]),
                              float(obs["y"][0, c.index("parked")]),
                              float(obs["yaw"][0, c.index("parked")]),
                              float(run.vehicles.v[0, p]), float(run.vehicles.v[0, f]),
                              float(obs["x"][0, c.index("follower")])))
            for name in ("parked_still", "follower_close", "touched", "time_up"):
                st = run.storyboard.state[id(run.storyboard.by_name("event", name))][0]
                if name not in cls.first and bool((st == RUNNING) | (st == COMPLETE)):
                    cls.first[name] = t
            if run.storyboard.outcome[0] != 0:
                break

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_parked_holds_its_pose_at_speed_0(self):
        t0, x0, y0, yaw0 = self.trace[0][:4]
        for t, x, y, yaw, v, _, _ in self.trace:
            self.assertLessEqual(math.hypot(x - x0, y - y0), 1e-6, t)
            self.assertLessEqual(abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))),
                                 1e-9, t)
            self.assertEqual(v, 0.0, t)

    def test_parked_stands_still_from_the_start(self):
        """StandStillCondition(parked, 3 s): true once 3 s have passed at rest."""
        self.assertIn("parked_still", self.first)
        self.assertAlmostEqual(self.first["parked_still"], 3.0, delta=2 * DT)

    def test_the_follower_stops_behind_parked(self):
        self.assertIn("follower_close", self.first)
        self.assertNotIn("touched", self.first)
        *_, v_f, x_f = self.trace[-1]
        self.assertLess(abs(v_f), 1e-6)
        x_p = self.trace[-1][1]
        self.assertGreater(x_f, x_p, "the follower is east of (behind) parked, westbound")

    def test_success_at_25_s(self):
        from scensim_batch.storyboard import OUTCOMES
        self.assertEqual(OUTCOMES[int(self.brun.storyboard.outcome[0])], "success")
        self.assertEqual(OUTCOMES[int(self.brun.storyboard.outcome[1])], "success")


if __name__ == "__main__":
    unittest.main()
