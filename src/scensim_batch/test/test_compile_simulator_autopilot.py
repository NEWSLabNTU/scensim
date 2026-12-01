"""Issue 229, compile's side: controller simulator_autopilot is the simulator's (CARLA's
Traffic Manager), not SSv2's default; a batch has no simulator traffic, so compile refuses it in
the subset checker's words (the checker's side: scensim_sampler's test_simulator_autopilot.py).
"""
import unittest
from pathlib import Path

try:
    import torch
except ImportError:
    torch = None

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
AUTOPILOT = (REPO / "src" / "scensim_examples" / "scenarios" / "basic"
             / "town01_simulator_autopilot.xosc")


@unittest.skipIf(torch is None, "torch is not importable here")
class SimulatorAutopilotInCompile(unittest.TestCase):
    def test_a2_compile_refuses_it_with_the_checkers_words(self):
        from scensim_batch import compile as C
        with self.assertRaisesRegex(C.CompileError, "controller simulator_autopilot at "
                                    r".*ScenarioObject\[@name='npc_autopilot'\]"):
            C.compile_scenario(AUTOPILOT, [{}], None)


if __name__ == "__main__":
    unittest.main()
