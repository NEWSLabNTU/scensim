"""092 K8 gap 3: the subset checker on `scensim.present` (red first).

The property is the entity's own (Vehicle, Pedestrian or MiscObject Properties), its value a
`$<parameter>` declared boolean. Refused by name: a literal, another type, the property on the
ego, on an entity no Init TeleportAction places, an AddEntityAction or DeleteEntityAction on it,
and an Init position relative to it (roadmap 092, "K8 gap 3").
"""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

from scensim_sampler import subset  # noqa: E402

XOSC = REPO / "src" / "scensim_batch" / "test" / "data" / "present.xosc"
PROP = '<Property name="scensim.present" value="$carol_here" />'


def check(text):
    p = Path(tempfile.mkdtemp()) / "present.xosc"
    p.write_text(text)
    return subset.check(p)


def present_refusals(v):
    return [r for r in v.refusals if "scensim.present" in r["construct"]
            or "scensim.present" in (r.get("reason") or "")]


class PresentInTheChecker(unittest.TestCase):
    def test_p1_a_boolean_parameter_is_batch(self):
        v = check(XOSC.read_text())
        self.assertEqual(present_refusals(v), [], v.refusals)
        self.assertFalse(any("scensim.present" in c for c in v.to_dict()["conditions"]))

    def test_p1_a_literal_is_refused(self):
        v = check(XOSC.read_text().replace(PROP, PROP.replace("$carol_here", "true")))
        self.assertEqual(len(present_refusals(v)), 1, v.refusals)
        self.assertIn("a $<parameter>", present_refusals(v)[0]["reason"])

    def test_p1_a_double_parameter_is_refused(self):
        v = check(XOSC.read_text().replace(
            'name="carol_here" parameterType="boolean" value="true"',
            'name="carol_here" parameterType="double" value="1"'))
        self.assertEqual(len(present_refusals(v)), 1, v.refusals)
        self.assertIn("boolean", present_refusals(v)[0]["reason"])

    def test_p1_on_the_ego_it_is_refused(self):
        # the ego as an inline Vehicle (dave's) with the property, carol without it
        text = XOSC.read_text().replace(PROP, "")
        start = text.index('<ScenarioObject name="dave">')
        dave = text[start:text.index("</ScenarioObject>", start)]
        ego_start = text.index('<ScenarioObject name="ego">')
        ego_end = text.index("</ScenarioObject>", ego_start)
        ego = dave.replace('name="dave"', 'name="ego"').replace(
            "<Properties />\n\t\t\t</Vehicle>", f"<Properties>{PROP}</Properties>\n\t\t\t</Vehicle>"
        ).replace('<Controller name="">', '<Controller name="Autoware">')
        text = text[:ego_start] + ego + text[ego_end:]
        v = check(text)
        self.assertTrue(any("the ego" in r["reason"] for r in present_refusals(v)), v.refusals)

    def test_p1_no_init_teleport_is_refused(self):
        text = XOSC.read_text()
        start = text.index('<Private entityRef="carol">')
        end = text.index("</Private>", start) + len("</Private>")
        v = check(text[:start] + text[end:])
        self.assertTrue(any("Init TeleportAction" in r["reason"] for r in present_refusals(v)),
                        v.refusals)

    def test_p1_an_add_or_delete_on_it_is_refused(self):
        delete = ('<ManeuverGroup maximumExecutionCount="1" name="del"><Actors '
                  'selectTriggeringEntities="false"><EntityRef entityRef="ego" /></Actors>'
                  '<Maneuver name="del_m"><Event name="del_e" priority="parallel">'
                  '<Action name="del_a"><GlobalAction><EntityAction entityRef="carol">'
                  '<DeleteEntityAction /></EntityAction></GlobalAction></Action><StartTrigger>'
                  '<ConditionGroup><Condition name="del_t" delay="0" conditionEdge="none">'
                  '<ByValueCondition><SimulationTimeCondition value="0.5" rule="greaterThan" />'
                  '</ByValueCondition></Condition></ConditionGroup></StartTrigger></Event>'
                  '</Maneuver></ManeuverGroup>')
        v = check(XOSC.read_text().replace("<!--EXTRA-->", delete))
        self.assertTrue(any("DeleteEntityAction" in r["construct"]
                            for r in present_refusals(v)), v.refusals)

    def test_p1_an_init_position_relative_to_it_is_refused(self):
        text = XOSC.read_text()
        dave_at = ('<Private entityRef="dave">\n\t\t\t\t\t<PrivateAction><TeleportAction>'
                   '<Position>\n'
                   '\t\t\t\t\t\t<WorldPosition x="300.00" y="-129.51" z="0.30" h="3.14115" p="0" '
                   'r="0" />')
        assert text.count(dave_at) == 1
        text = text.replace(dave_at, '<Private entityRef="dave">\n\t\t\t\t\t<PrivateAction>'
                            '<TeleportAction><Position>\n\t\t\t\t\t\t<RelativeObjectPosition '
                            'entityRef="carol" dx="-10" dy="0" />')
        v = check(text)
        self.assertTrue(any("RelativeObjectPosition" in r["construct"]
                            for r in present_refusals(v)), v.refusals)


if __name__ == "__main__":
    unittest.main()
