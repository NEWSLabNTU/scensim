"""Issue 238: agreement_run on a scenario without an ego (bench/'s town01_npc_10, _20, _50,
gap/'s town01_npc_shoulder) is refused by name, with the batch's rule (one ego, one policy:
core.BatchRun), instead of an IndexError at the ego's name."""
import importlib.util
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE.parents[1] / "scensim"))

from scensim_batch import agreement as A  # noqa: E402


class Compiled:
    """The two things the_ego reads of a compiled scenario: its entities and their roles."""

    def __init__(self, roles, scenario="town01_npc_10.xosc"):
        self.scenario = scenario
        self.entities = [types.SimpleNamespace(name=f"e{i}", role=r) for i, r in enumerate(roles)]

    def of_role(self, role):
        return [i for i, e in enumerate(self.entities) if e.role == role]


class TheEgo(unittest.TestCase):
    def test_one_ego_is_named(self):
        self.assertEqual(A.the_ego(Compiled(["default", "ego", "model"])), "e1")

    def test_no_ego_is_refused_with_the_batchs_rule(self):
        with self.assertRaisesRegex(A.NoAgreement, r"town01_npc_10\.xosc: 0 egos; the batch runs "
                                    r"one ego, one policy .*\(issue 238\)"):
            A.the_ego(Compiled(["default"] * 10))

    def test_two_egos_are_refused_too(self):
        with self.assertRaisesRegex(A.NoAgreement, r": 2 egos; the batch runs one ego"):
            A.the_ego(Compiled(["ego", "default", "ego"]))


class AgreementRun(unittest.TestCase):
    def test_from_truth_refuses_an_ego_less_scenario_by_name(self):
        """The script exits with the reason, not a traceback (the survey's R3: IndexError at
        agreement_run.py:106)."""
        spec = importlib.util.spec_from_file_location(
            "agreement_run", HERE.parent / "scripts" / "agreement_run.py")
        ar = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(ar)
            from scensim_batch import compile as C, world_lanelet
        except ImportError as e:   # aib, torch or lanelet2 absent: the unit tests above stand
            self.skipTest(f"agreement_run does not import here: {e}")
        trace = types.SimpleNamespace(episode=types.SimpleNamespace(step_time=0.05),
                                      frames=[types.SimpleNamespace(frame=f) for f in range(5)])
        with tempfile.TemporaryDirectory() as d:
            rec = Path(d) / "record.json"
            rec.write_text(json.dumps({}))
            a = types.SimpleNamespace(world="w.json", map="", record=str(rec),
                                      scenario="town01_npc_10.xosc", route_points=121,
                                      truth_out=None, attachment="", dump=None, out=None,
                                      project=None)
            with mock.patch.object(world_lanelet.LaneletWorld, "load", return_value=object()), \
                    mock.patch.object(C, "compile_scenario",
                                      return_value=Compiled(["default"] * 10)):
                with self.assertRaisesRegex(SystemExit, r"0 egos; the batch runs one ego, one "
                                            r"policy .*\(issue 238\)"):
                    ar.from_truth(a, Path(d), trace, 1, A)


if __name__ == "__main__":
    unittest.main()
