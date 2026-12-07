"""An occluder declared by a scenario (093 D2; 133 and the user, 2026-12-07): FileHeader
`scensim.occluder.<name> = <lane anchor>:<entity>` makes an occluder anchor of that entity's
box, its BoundingBox (inline), standing where its Init TeleportAction's LanePosition puts it:
the position's offset (a number, or a parameter the sampler does not draw) and its relative
Orientation h. Its s along the lane is the expression's argument (anchor.<name>.<field>(s)).
Refused by name: an entity the scenario lacks, one without such an Init, one whose Init moves
it, one from a catalog (not read yet), and a malformed declaration."""
import sys
import tempfile
import unittest
from pathlib import Path

from scensim_sampler import xosc

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
CS1 = HERE.parent / "examples" / "cases" / "cs1_walker_dartout.xosc"
VAN_INIT = ('<LanePosition roadId="" laneId="34513" s="40" offset="0"/></Position>'
            '</TeleportAction></PrivateAction></Private>')


CATEGORY = ('<Property name="scensim.category" value="R2.dart_out.occluded"/>'
            '<Property name="scensim.cell_attributes" value="behaviour"/>')


def scenario(declare="cs1_lane:van", init=None, extra_header=CATEGORY, entity_box=None):
    text = CS1.read_text()
    header = (f'<Property name="scensim.occluder.van_occl" value="{declare}"/>'
              if declare is not None else "") + extra_header
    if "<FileHeader" in text and "</FileHeader>" not in text:
        text = text.replace('description="a walker darts out from behind a parked van"/>',
                            'description="a walker darts out from behind a parked van">'
                            f'<Properties>{header}</Properties></FileHeader>', 1)
    else:
        text = text.replace("</Properties></FileHeader>", f"{header}</Properties></FileHeader>",
                            1)
    if init is not None:
        assert VAN_INIT in text
        text = text.replace(VAN_INIT, init, 1)
    if entity_box is not None:
        old = ('<MiscObject name="van" miscObjectCategory="obstacle" mass="2000"><BoundingBox>'
               '<Center x="0" y="0" z="1.1"/><Dimensions length="5.2" width="2.0" height="2.2"/>'
               '</BoundingBox><Properties/></MiscObject>')
        assert old in text
        text = text.replace(old, entity_box, 1)
    d = tempfile.mkdtemp()
    p = Path(d) / "cs1.xosc"
    p.write_text(text)
    return xosc.Scenario(p)


class Declared(unittest.TestCase):
    def test_an_entitys_box_where_its_init_puts_it(self):
        sc = scenario(init='<LanePosition roadId="" laneId="34513" s="40" offset="$van_offset">'
                           '<Orientation type="relative" h="0.1"/></LanePosition></Position>'
                           '</TeleportAction></PrivateAction></Private>')
        self.assertEqual(sc.occluders, {"van_occl": {
            "kind": "occluder", "lane": "cs1_lane", "entity": "van",
            "center": [0.0, 0.0, 1.1], "dimensions": [5.2, 2.0, 2.2],
            "offset": 2.0, "offset_param": "van_offset", "h": 0.1}})

    def test_a_literal_offset_and_no_orientation(self):
        occ = scenario().occluders["van_occl"]
        self.assertEqual((occ["offset"], occ["offset_param"], occ["h"]), (0.0, None, 0.0))

    def test_none_declared(self):
        self.assertEqual(scenario(declare=None).occluders, {})


class Refused(unittest.TestCase):
    def check(self, why, **kw):
        with self.assertRaisesRegex(xosc.SpecError, why):
            scenario(**kw)

    def test_a_malformed_declaration(self):
        self.check(r"scensim.occluder.van_occl = 'van': <lane anchor>:<entity>", declare="van")

    def test_an_entity_the_scenario_lacks(self):
        self.check("no entity 'truck'", declare="cs1_lane:truck")

    def test_an_entity_without_an_init_lane_position(self):
        self.check("no Init TeleportAction to a LanePosition",
                   init='<WorldPosition x="1" y="2"/></Position></TeleportAction>'
                        '</PrivateAction></Private>')

    def test_an_entity_its_init_moves(self):
        self.check("its Init moves it",
                   init=VAN_INIT.replace(
                       "</Private>",
                       '<PrivateAction><LongitudinalAction><SpeedAction><SpeedActionDynamics '
                       'dynamicsShape="step" value="0" dynamicsDimension="time"/>'
                       '<SpeedActionTarget><AbsoluteTargetSpeed value="3"/></SpeedActionTarget>'
                       '</SpeedAction></LongitudinalAction></PrivateAction></Private>'))

    def test_an_absolute_orientation(self):
        self.check("a relative Orientation",
                   init='<LanePosition roadId="" laneId="34513" s="40" offset="2">'
                        '<Orientation type="absolute" h="0.1"/></LanePosition></Position>'
                        '</TeleportAction></PrivateAction></Private>')

    def test_an_entity_from_a_catalog(self):
        self.check("an inline BoundingBox",
                   entity_box='<CatalogReference catalogName="MiscObjectCatalog" '
                              'entryName="van"/>')


class InTheSampler(unittest.TestCase):
    """The sampler merges a scenario's occluders into the world's anchors: an expression reads
    anchor.<name>.<field>(s); a drawn offset is refused (an anchor call takes s alone)."""

    def test_the_scenarios_occluder_reads_in_expressions(self):
        from scensim_sampler.sampler import Sampler
        from test_occluder import straight
        sc = scenario(init='<LanePosition roadId="" laneId="34513" s="40" offset="$van_offset"/>'
                           '</Position></TeleportAction></PrivateAction></Private>')
        smp = Sampler(sc, [], anchors={"cs1_lane": straight()})
        self.assertAlmostEqual(smp._functions["anchor.van_occl.far_s"](40.0), 42.6, places=9)
        self.assertAlmostEqual(smp._functions["anchor.van_occl.edge_offset"](40.0), 1.0,
                               places=9)

    def test_a_drawn_offset_is_refused(self):
        from scensim_sampler.plugins import Plugin
        from scensim_sampler.sampler import Sampler
        from test_occluder import straight

        class Draws(Plugin):
            name = "draws"
            names = ("van_offset",)

            def draw(self, rng, index, values):
                return {"van_offset": 2.0}

        sc = scenario(init='<LanePosition roadId="" laneId="34513" s="40" offset="$van_offset"/>'
                           '</Position></TeleportAction></PrivateAction></Private>')
        with self.assertRaisesRegex(xosc.SpecError, "occluder van_occl: its offset "
                                                    "van_offset is drawn"):
            Sampler(sc, [Draws()], anchors={"cs1_lane": straight()})


if __name__ == "__main__":
    unittest.main()
