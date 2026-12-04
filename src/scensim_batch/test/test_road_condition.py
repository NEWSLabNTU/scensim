"""The road condition in the batch (092 K2.3's remainder, batch-executor.md section 11): R1, the
condition per slot, and the friction rule engine A's wheels take from the Isaac world server.

SSv2 does nothing with a RoadCondition but hand it to the simulator (openscenario_interpreter
environment_action.cpp 105-116; the action ends as it starts, 36-38). The Isaac world server
turns it into each wheel's friction (scensim_isaac_world.surface_layer, surfaces); the batch
keeps it per slot and calls the same rule."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))
# the rule's package and its dependency, as scensim_isaac_world's own tests find them (a plain
# checkout or Isaac's Python lane, where no colcon install is sourced)
ISAAC_WORLD = REPO / "src" / "scensim_isaac_world"
for p in (ISAAC_WORLD / "deps" / "scensim_world_protocol" / "scensim_world_server", ISAAC_WORLD):
    if p.is_dir() and str(p) not in sys.path:
        sys.path.append(str(p))

from test_speed_profile_executor import CATALOGS, DT, EGO, START_FRAMES, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402

# isaac_soil's files the tests read (#131: the project left for its own repository)
SOIL = HERE / "data" / "isaac_soil"
WET = SOIL / "scenarios" / "town01_wet.xosc"
MUD = SOIL / "scenarios" / "town01_mud.xosc"
SURFACE_MAPS = {"town01_mud": str(SOIL / "ground" / "town01_mud.yaml"),
                "town01_route": str(SOIL / "ground" / "town01_route.yaml")}


def compile_(world, xosc, params):
    from scensim_batch import compile as C
    return C.compile_scenario(xosc, params, world, catalogs=CATALOGS, surface_maps=SURFACE_MAPS)


def batch_run(world, xosc, params):
    from scensim_batch import core, playback
    from sim_vehicle_ecu import batch as ecu_batch
    c = compile_(world, xosc, params)
    n = len(params)
    comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
    run = core.BatchRun(c, world, playback.TruthPlayback([EGO] * n, n=n), comp,
                        start_frames=START_FRAMES, step_time=DT)
    run.reset()
    return c, run


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class RoadConditionPerSlot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_town01_wet_compiles_with_its_condition_per_slot(self):
        """The Init's RoadCondition (frictionScaleFactor $friction_scale, moist) per slot,
        before step 0: each slot its own parameter value."""
        _, run = batch_run(self.world, WET, [{"values": {"friction_scale": 0.9}}, {"values": {"friction_scale": 0.5}}])
        got = [(run.road.condition(k).friction_scale, run.road.condition(k).wetness)
               for k in range(2)]
        self.assertEqual(got, [(0.9, "moist"), (0.5, "moist")])

    def test_the_storys_condition_takes_effect_on_its_actions_tick(self):
        """`road_changes` (SimulationTimeCondition > 20) is an instant action: the condition is
        wetWithPuddles from the tick it starts, moist before, the scale unchanged."""
        from scensim_batch.storyboard import COMPLETE, RoadConditionAction
        _, run = batch_run(self.world, WET, [{"values": {"friction_scale": 0.7}}])
        node = run.storyboard.by_name("action", "road_changes")
        self.assertIsInstance(node.action, RoadConditionAction)
        seen = None
        for _ in range(int(round(25.0 / DT))):
            run.step(cmds(1), DT)
            wet = run.road.condition(0).wetness
            if seen is None and wet == "wetWithPuddles":
                seen = float(run.ctx.t[0])
                self.assertTrue(bool(run.storyboard.state[id(node)][0] == COMPLETE))
            elif seen is None:
                self.assertEqual(wet, "moist")
        self.assertIsNotNone(seen)
        self.assertGreater(seen, 20.0)
        self.assertLessEqual(seen, 20.0 + 2 * DT)
        self.assertEqual(run.road.condition(0).friction_scale, 0.7)

    def test_an_engine_that_does_not_apply_it_refuses_the_run(self):
        """Until engine A's wheels take the condition (R2), a backend without `applies_road`
        refuses a scenario that sets one, rather than run it on the dry road unsaid."""
        from scensim_batch import core, playback
        from sim_vehicle_ecu import batch as ecu_batch
        c = compile_(self.world, WET, [{}])
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])

        class Engine:          # an engine with physics that does not apply a road condition
            pass

        with self.assertRaises(ValueError) as e:
            core.BatchRun(c, self.world, Engine(), comp, start_frames=START_FRAMES,
                          step_time=DT)
        self.assertIn("road condition", str(e.exception))

    def test_a_soil_zone_is_refused_by_name(self):
        """town01_mud's map has a soil zone: the soil layer is batch pending (R4)."""
        from scensim_batch.compile import CompileError
        with self.assertRaises(CompileError) as e:
            compile_(self.world, MUD, [{}])
        self.assertIn("soil", str(e.exception))
        self.assertIn("batch pending", str(e.exception))


def fresh_python(code):
    """`code` in a fresh interpreter on this process's import path (no installed overlay
    needed): (exit status, output)."""
    import os
    import subprocess
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=300,
                       env=env, cwd=str(HERE))
    out = r.stdout + r.stderr
    if r.returncode == 0 and out.startswith("SKIP "):
        raise unittest.SkipTest(out[5:].strip())
    return r.returncode, out


ISAAC_MODULES = "('isaacsim', 'omni', 'carb', 'pxr', 'isaaclab')"


class TheRuleNeedsNoIsaac(unittest.TestCase):
    def test_scensim_batch_road_imports_without_isaac(self):
        """The rule is scensim_isaac_world.surfaces (numpy): importing scensim_batch.road in a
        fresh interpreter loads no Isaac Sim, Kit or PhysX module."""
        rc, out = fresh_python(
            "import sys, scensim_batch.road\n"
            f"bad = sorted(m for m in sys.modules if m.split('.')[0] in {ISAAC_MODULES})\n"
            "print(bad); sys.exit(1 if bad else 0)")
        self.assertEqual(rc, 0, out)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class OnlyARoadConditionNeedsTheRule(unittest.TestCase):
    """The R1 gate's failure (2026-12-01): compile imported scensim_batch.road for every
    scenario, so every compile failed where scensim_isaac_world was not importable."""

    def test_a_scenario_without_one_imports_nothing_of_it(self):
        rc, out = fresh_python(
            "import sys\n"
            "from test_follow_trajectory import town01_world\n"
            "from test_speed_profile_executor import CATALOGS, XOSC as K23_XOSC\n"
            "from scensim_batch import compile as C\n"
            "world, why = town01_world()\n"
            "if world is None: print('SKIP', why); sys.exit(0)\n"
            "C.compile_scenario(K23_XOSC, [{}], world, catalogs=CATALOGS)\n"
            "bad = sorted(m for m in sys.modules if m.split('.')[0] == 'scensim_isaac_world'"
            " or m == 'scensim_batch.road')\n"
            "print(bad); sys.exit(1 if bad else 0)")
        self.assertEqual(rc, 0, out)

    def test_a_scenario_with_one_and_no_rule_is_refused_naming_it(self):
        rc, out = fresh_python(
            "import sys\n"
            "sys.modules['scensim_isaac_world'] = None    # not importable here\n"
            "from test_follow_trajectory import town01_world\n"
            "from test_speed_profile_executor import CATALOGS\n"
            "from scensim_batch import compile as C\n"
            "world, why = town01_world()\n"
            "if world is None: print('SKIP', why); sys.exit(0)\n"
            "try:\n"
            f"    C.compile_scenario({str(WET)!r}, [{{}}], world, catalogs=CATALOGS)\n"
            "except C.CompileError as e:\n"
            "    print(e); sys.exit(0 if 'scensim_isaac_world' in str(e) else 1)\n"
            "sys.exit(2)")
        self.assertEqual(rc, 0, out)
        self.assertIn("scensim_isaac_world", out)


class WheelFrictionIsTheIsaacLayers(unittest.TestCase):
    def test_a_wheel_on_the_reference_class_under_a_moist_condition(self):
        """No map: every wheel on the reference class (asphalt). The friction is the rig's
        tire friction times the Isaac layer's peak for the condition: scale times asphalt's
        moist factor (0.9, `surface_classes.yaml`; CARLA's WET_FRICTION has the same)."""
        from scensim_isaac_world import surfaces
        from scensim_batch import road
        smap = surfaces.parse({}, surfaces.NO_MAP)
        condition, smap = surfaces.road_condition(smap, 0.8, "moist", {}, None)
        mu = road.wheel_friction(condition, smap, x=100.0, y=-130.0, label=None,
                                 tire_friction=1.1, speed=5.0)
        surface = smap.at(100.0, -130.0, None)
        want = 1.1 * surfaces.peak_mu(smap.table, surface, condition, 5.0)
        self.assertTrue(math.isclose(mu, want, rel_tol=0, abs_tol=1e-12), (mu, want))
        self.assertTrue(math.isclose(mu, 1.1 * 0.8 * 0.9, rel_tol=1e-9), mu)


if __name__ == "__main__":
    unittest.main()
