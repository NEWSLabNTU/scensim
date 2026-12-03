"""Scensim #53: the road knob per slot on the batch. A scenario binding a knob whose values set
the road (`road: {wetness, friction_scale}`, scensim.roads) compiles each slot's Init road
condition from its record's knob value, the condition seats write into their run's copy; a
seats run's copy, which holds it already, compiles to the same condition."""
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
REPO = SRC.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(SRC / "scensim_sampler"))
sys.path.insert(0, str(SRC / "scensim"))
sys.path.insert(0, str(SRC / "sim_vehicle_ecu"))
ISAAC_WORLD = SRC / "scensim_isaac_world"
for p in (ISAAC_WORLD / "deps" / "scensim_world_protocol" / "scensim_world_server", ISAAC_WORLD):
    if p.is_dir() and str(p) not in sys.path:
        sys.path.append(str(p))

try:
    import torch
    from test_layout_props import X0, Y0, WestStreet
    from scensim_isaac_world import surfaces  # noqa: F401  (the friction rule)
except ImportError:
    torch = None

WORLD_KNOBS = {"surface": {"values": {"dry": {"road": {"wetness": "dry"}},
                                      "wet": {"road": {"wetness": "moist"}},
                                      "slick": {"road": {"wetness": "moist",
                                                         "friction_scale": 0.4}}},
                           "default": "dry"}}
XOSC = """<?xml version="1.0"?>
<OpenSCENARIO>
  <FileHeader revMajor="1" revMinor="2" date="2026-12-04T00:00:00" author="t" description="t">
    <Properties><Property name="scensim.knob.surface" value="param:surface"/></Properties>
  </FileHeader>
  <ParameterDeclarations>
    <ParameterDeclaration name="surface" parameterType="string" value="dry"/>
  </ParameterDeclarations>
  <RoadNetwork><LogicFile filepath="$(env SCENSIM_MAPS)/Town01"/></RoadNetwork>
  <Entities>
    <ScenarioObject name="ego"><Vehicle name="c"><BoundingBox><Center x="0" y="0" z="0"/>
      <Dimensions length="4" width="2" height="1.5"/></BoundingBox></Vehicle>
      <ObjectController><Controller name="e"><Properties><Property name="isEgo" value="true"/>
      </Properties></Controller></ObjectController></ScenarioObject>
  </Entities>
  <Storyboard><Init><Actions>
    <Private entityRef="ego"><PrivateAction><TeleportAction><Position>
      <WorldPosition x="{ex}" y="{ey}" h="3.141592653589793"/></Position></TeleportAction>
    </PrivateAction></Private>
  </Actions></Init><StopTrigger/></Storyboard></OpenSCENARIO>"""


def project(d, xosc=None):
    d = Path(d)
    (d / "scenarios").mkdir(parents=True)
    (d / "testbench.yaml").write_text(yaml.safe_dump(
        {"simulator": "isaac", "maps": ["Town01"], "world": {"knobs": WORLD_KNOBS}}))
    p = d / "scenarios" / "road.xosc"
    p.write_text(xosc or XOSC.format(ex=X0 - 60.0, ey=Y0))
    return d, p


def rec(surface):
    return {"values": {"surface": surface}, "seeds": {"scenario": 7}}


@unittest.skipIf(torch is None, "torch or the friction rule is not importable here")
class RoadKnobPerSlot(unittest.TestCase):
    def setUp(self):
        from scensim_batch import compile as C
        self.C = C
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def test_each_slot_takes_its_knob_values_road(self):
        d, p = project(self.tmp.name)
        c = self.C.compile_scenario(p, [rec("dry"), rec("wet"), rec("slick")], WestStreet(),
                                    ego="truth", project=d)
        self.assertTrue(c.road_used)
        got = [(cond.wetness, cond.friction_scale) for cond, _ in c.road_init]
        self.assertEqual(got, [("dry", 1.0), ("moist", 1.0), ("moist", 0.4)])

    def test_a_seats_copy_compiles_to_the_same_road(self):
        import xml.etree.ElementTree as ET
        from scensim import roads as R
        d, p = project(self.tmp.name)
        root = ET.parse(p).getroot()
        R.write(root, R.for_run(p, {"surface": "wet"}, WORLD_KNOBS))
        copy = p.with_name("copy.xosc")
        copy.write_bytes(ET.tostring(root))
        c = self.C.compile_scenario(copy, [rec("wet")], WestStreet(), ego="truth", project=d)
        self.assertEqual([(x.wetness, x.friction_scale) for x, _ in c.road_init],
                         [("moist", 1.0)])


if __name__ == "__main__":
    unittest.main()
