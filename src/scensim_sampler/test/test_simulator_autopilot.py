"""Issue 229: controller simulator_autopilot is the simulator's, not SSv2's default.

town01_simulator_autopilot (roadmap 017 step 6) gives npc_autopilot the controller
simulator_autopilot: SSv2 hands its AcquirePositionAction and SpeedAction to the simulator
(UpdateEntityGoal), CARLA's Traffic Manager drives it with physics and scensim stops it at the
goal. The subset checker and compile used to read that controller as SSv2's default one, so a
batch would drive npc_autopilot as a default vehicle that does not stop at its goal, and the
scenario's success judge (npc_autopilot_stopped, SpeedCondition < 0.05) would never fire. It is
refused by name: a batch has no simulator traffic.
"""
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

from scensim_sampler import subset  # noqa: E402

AUTOPILOT = (REPO / "src" / "scensim_examples" / "scenarios" / "basic"
             / "town01_simulator_autopilot.xosc")


class SimulatorAutopilot(unittest.TestCase):
    def test_a1_npc_autopilot_is_refused_by_its_controllers_name(self):
        v = subset.check(AUTOPILOT)
        refused = [r for r in v.refusals if "npc_autopilot" in r["at"]
                   and "simulator_autopilot" in r["construct"]]
        self.assertEqual(len(refused), 1, v.refusals)
        self.assertFalse(v.compiles)
        # nothing else refuses the entity itself
        self.assertFalse(any("ScenarioObject[@name='npc_autopilot']" in r["at"]
                             for r in v.refusals if r not in refused))

    def test_a2_compile_refuses_it_with_the_checkers_words(self):
        try:
            from scensim_batch import compile as C
        except ImportError as e:
            self.skipTest(f"scensim_batch is not importable here ({e})")
        with self.assertRaisesRegex(C.CompileError, "controller simulator_autopilot at "
                                    r".*ScenarioObject\[@name='npc_autopilot'\]"):
            C.compile_scenario(AUTOPILOT, [{}], None)

    def test_a2b_an_init_controller_action_giving_it_is_refused_too(self):
        text = AUTOPILOT.read_text().replace(
            '<Private entityRef="npc_route">',
            '<Private entityRef="npc_route"><PrivateAction><ControllerAction>'
            '<AssignControllerAction><Controller name="simulator_autopilot"><Properties />'
            '</Controller></AssignControllerAction></ControllerAction></PrivateAction>', 1)
        p = Path(tempfile.mkdtemp()) / "init_controller.xosc"
        p.write_text(text)
        v = subset.check(p)
        self.assertTrue(any(r["at"].startswith("/OpenSCENARIO/Storyboard/Init/")
                            and r["at"].endswith("/ControllerAction")
                            and r["construct"] == "controller simulator_autopilot"
                            for r in v.refusals), v.refusals)

    def test_a3_it_is_not_read_as_ssv2s_default_controller(self):
        """Only npc_route has SSv2's default controller: the scenario without npc_route has
        no default-controller condition."""
        root = ET.parse(AUTOPILOT).getroot()
        ents = root.find("Entities")
        ents.remove(next(o for o in ents if o.get("name") == "npc_route"))
        acts = root.find("Storyboard/Init/Actions")
        acts.remove(next(p for p in acts if p.get("entityRef") == "npc_route"))
        p = Path(tempfile.mkdtemp()) / "no_npc_route.xosc"
        ET.ElementTree(root).write(p)
        d = subset.check(p).to_dict()
        self.assertFalse(any("default controller" in c for c in d["conditions"]),
                         d["conditions"])

    def test_a4_without_npc_autopilot_nothing_routes_pending(self):
        """The scenario without npc_autopilot: Init's AcquirePositionAction on npc_route is
        not pending (roadmap 092, the Init form)."""
        root = ET.parse(AUTOPILOT).getroot()
        ents = root.find("Entities")
        ents.remove(next(o for o in ents if o.get("name") == "npc_autopilot"))
        acts = root.find("Storyboard/Init/Actions")
        acts.remove(next(p for p in acts if p.get("entityRef") == "npc_autopilot"))
        p = Path(tempfile.mkdtemp()) / "no_autopilot.xosc"
        ET.ElementTree(root).write(p)
        d = subset.check(p).to_dict()
        self.assertFalse(any("AcquirePositionAction" in c for c in d["conditions"]),
                         d["conditions"])


if __name__ == "__main__":
    unittest.main()
