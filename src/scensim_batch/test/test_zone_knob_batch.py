"""A zone-scoped surface knob per slot in the batch (issue 301): each slot runs on the zones
its knob value sets, as a seats run of that value does.

Seats (roadmap 092 K9f-a, scensim.zones): a world knob value's `zones: {<zone>: {class,
wetness, water_depth}}` becomes `scensim.zone.<id>.<field>` properties of the run's copy, in
the Init's RoadCondition when the source has one, else in a new Init EnvironmentAction holding
only that RoadCondition (zones.write). zones.for_run refuses, by name, a zone the scenario's
surface map lacks, a class not in the table, a class on a soil zone and a field the source
sets too. The batch calls zones.for_run per slot and carries the properties in the slot's Init
road condition (R1)."""
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_batch_ground import ROUTE, project, scenario  # noqa: E402
from test_road_condition import CATALOGS  # noqa: E402
from test_speed_profile_executor import torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402

KNOBS = {"goal_surface": {"values": {"asphalt": {"zones": {"ice_at_goal": {"class": "asphalt"}}},
                                     "wet": {"zones": {"ice_at_goal": {"wetness": "lowFlooded",
                                                                       "water_depth": 0.004}}},
                                     "ice": None},
                          "default": "ice"}}
NAMED = '<Property name="scensim.surface_map" value="town01_route" />'


def knob_scenario(dest, init_properties=None, no_road=False, value="ice"):
    """test_batch_ground's scenario, bound to world knob goal_surface by $goal_surface."""
    x = scenario(dest, init_properties, no_road)
    t = x.read_text()
    t = t.replace('revMinor="2" />', 'revMinor="2"><Properties><Property '
                  'name="scensim.knob.goal_surface" value="param:goal_surface" />'
                  '</Properties></FileHeader>', 1)
    t = t.replace("<ParameterDeclarations>", '<ParameterDeclarations><ParameterDeclaration '
                  f'name="goal_surface" parameterType="string" value="{value}" />', 1)
    x.write_text(t)
    return x


def knob_project(root, ground):
    import yaml
    p = project(root, ground)
    doc = yaml.safe_load((p / "testbench.yaml").read_text())
    doc["world"] = {"knobs": KNOBS}
    (p / "testbench.yaml").write_text(yaml.safe_dump(doc, sort_keys=False))
    return p


def rec(v):
    return {"values": {"goal_surface": v, "friction_scale": 0.9}}


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class ZoneKnobPerSlot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)
        self.tmp = Path(tempfile.mkdtemp(prefix="zone_knob_"))
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def compile_(self, x, p, records):
        from scensim_batch import compile as C
        return C.compile_scenario(x, records, self.world, catalogs=CATALOGS, project=p)

    def zone(self, smap, zid="ice_at_goal"):
        return next(z for z in smap.zones if z.id == zid)

    def test_the_checker_takes_a_zone_knob_per_slot(self):
        """A knob whose every value is zones (or nothing) is the batch's, not conditional."""
        from scensim_sampler import subset
        p = knob_project(self.tmp / "p", {"surface_maps": {"town01_route": ROUTE}})
        x = knob_scenario(p / "scenarios" / "s.xosc", NAMED)
        v = subset.check(x, world_knobs=KNOBS)
        self.assertFalse([c for c in v.conditions if "goal_surface" in c], v.conditions)

    def test_each_slot_runs_on_its_values_zones(self):
        """Into the Init's RoadCondition on the map it names, per slot; a value of nothing
        leaves the zone as the map has it."""
        p = knob_project(self.tmp / "p", {"surface_maps": {"town01_route": ROUTE}})
        x = knob_scenario(p / "scenarios" / "s.xosc", NAMED)
        c = self.compile_(x, p, [rec("asphalt"), rec("ice"), rec("wet")])
        got = [(self.zone(m).cls, self.zone(m).wetness, self.zone(m).water_depth)
               for _, m in c.road_init]
        self.assertEqual(got, [("asphalt", None, None), ("ice", None, None),
                               ("ice", "lowFlooded", 0.004)])
        self.assertEqual([cond.wetness for cond, _ in c.road_init], ["moist"] * 3)
        self.assertEqual([cond.friction_scale for cond, _ in c.road_init], [0.9] * 3)

    def test_without_a_road_condition_the_zones_go_on_the_worlds_map(self):
        """No RoadCondition in the source: seats adds one (scale 1, dry) holding the zones, on
        the world's own map (issue 300)."""
        p = knob_project(self.tmp / "p", {"surfaces": ROUTE})
        x = knob_scenario(p / "scenarios" / "s.xosc", no_road=True)
        c = self.compile_(x, p, [rec("asphalt"), rec("ice")])
        self.assertEqual([self.zone(m).cls for _, m in c.road_init], ["asphalt", "ice"])
        self.assertEqual([(cond.friction_scale, cond.wetness) for cond, _ in c.road_init],
                         [(1.0, "dry")] * 2)

    def test_no_map_to_hold_the_zones_is_refused(self):
        """The world has no map of its own and the scenario names none: seats' refusal."""
        from scensim_batch.compile import CompileError
        p = knob_project(self.tmp / "p", None)
        x = knob_scenario(p / "scenarios" / "s.xosc", no_road=True)
        with self.assertRaises(CompileError) as e:
            self.compile_(x, p, [rec("asphalt")])
        self.assertIn("to hold zones", str(e.exception))

    def test_a_zone_the_map_lacks_is_refused(self):
        """The world's map has no such zone: refused by name."""
        import yaml
        from scensim_batch.compile import CompileError
        p = knob_project(self.tmp / "p", {"surfaces": ROUTE})
        f = next((p / "ground").glob("surfaces_*"))
        doc = yaml.safe_load(f.read_text())
        doc["zones"] = [z for z in doc["zones"] if z["id"] != "ice_at_goal"]
        f.write_text(yaml.safe_dump(doc))
        x = knob_scenario(p / "scenarios" / "s.xosc", no_road=True)
        with self.assertRaises(CompileError) as e:
            self.compile_(x, p, [rec("asphalt")])
        self.assertIn("ice_at_goal", str(e.exception))

    def test_a_field_the_source_sets_too_is_two_writers(self):
        from scensim_batch.compile import CompileError
        p = knob_project(self.tmp / "p", {"surface_maps": {"town01_route": ROUTE}})
        x = knob_scenario(p / "scenarios" / "s.xosc",
                          NAMED + '<Property name="scensim.zone.ice_at_goal.class" '
                                  'value="ice" />')
        with self.assertRaises(CompileError) as e:
            self.compile_(x, p, [rec("asphalt")])
        self.assertIn("two writers", str(e.exception))


if __name__ == "__main__":
    unittest.main()
