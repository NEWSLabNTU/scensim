"""Issue 244: the ego-from-truth compile is explicit, and its premise is checked.

`subset.check(..., ego="truth")` plays back the bindings that reach only the ego's inputs
(subset.EGO_INPUTS). That holds only while nothing else in the batch reads them: no behaviour
model, no default vehicle, nothing in scensim_batch. A future model that reads the illumination,
say, makes this test fail, and the binding goes back to refused."""
import importlib.util
import re
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(SRC / "scensim_sampler"))

from scensim_sampler import subset  # noqa: E402

# what simulates in a batch besides the ego: the batch itself, SSv2's default vehicles in it,
# and the behaviour models (scensim.behaviour) it runs
READERS = [*(SRC / "scensim_batch" / "scensim_batch").glob("*.py"),
           *(SRC / "scensim" / "scensim" / "behaviour").rglob("*.py")]


class Premise(unittest.TestCase):
    def test_no_batch_model_or_npc_reads_an_ego_input(self):
        self.assertGreater(len(READERS), 10)
        found = []
        for f in READERS:
            text = f.read_text()
            for name, (token, _why) in subset.EGO_INPUTS.items():
                for m in re.finditer(token, text):
                    line = text.count("\n", 0, m.start()) + 1
                    found.append(f"{f.relative_to(SRC)}:{line} reads {name}")
        self.assertEqual(found, [], "an ego input is read beside the ego: it is not the ego's "
                                    "alone, so it cannot be played back (issue 244)")

    def test_every_ego_input_has_a_reader_token_and_a_reason(self):
        self.assertEqual(set(subset.EGO_INPUTS),
                         {"scensim.pilot_map", "knob illumination", "TimeOfDay", "pilot.*"})
        for token, why in subset.EGO_INPUTS.values():
            re.compile(token)
            self.assertTrue(why)


class Explicit(unittest.TestCase):
    def test_compile_passes_the_mode_and_defaults_to_policy(self):
        from scensim_batch import compile as C
        seen = []

        def check(path, ego="policy", camera=True):
            seen.append((ego, camera))
            raise RuntimeError("stop")
        with mock.patch.object(C.subset, "check", check):
            for kw in ({}, {"ego": "truth"}, {"camera": False}):
                with self.assertRaises(RuntimeError):
                    C.compile_scenario("s.xosc", [{}], object(), **kw)
        # an ego may have a camera unless the caller says it has none (scensim #53)
        self.assertEqual(seen, [("policy", True), ("truth", True), ("policy", False)])

    def test_agreement_run_from_truth_compiles_in_truth_mode(self):
        spec = importlib.util.spec_from_file_location(
            "agreement_run", HERE.parent / "scripts" / "agreement_run.py")
        ar = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(ar)
            from scensim_batch import compile as C, world_lanelet
            from scensim_batch import agreement as A
        except ImportError as e:   # aib, torch or lanelet2 absent
            self.skipTest(f"agreement_run does not import here: {e}")
        seen = {}

        def compile_scenario(path, records, world, **kw):
            seen.update(kw)
            raise RuntimeError("stop")
        trace = types.SimpleNamespace(episode=types.SimpleNamespace(step_time=0.05),
                                      frames=[types.SimpleNamespace(frame=f) for f in range(3)])
        a = types.SimpleNamespace(world="w.json", map="", record=None, scenario="s.xosc",
                                  route_points=121, truth_out=None, attachment="", dump=None,
                                  out=None, project=None)
        with mock.patch.object(world_lanelet.LaneletWorld, "load", return_value=object()), \
                mock.patch.object(C, "compile_scenario", compile_scenario), \
                mock.patch.object(A, "run_record", return_value={}):
            with self.assertRaises(RuntimeError):
                ar.from_truth(a, Path("."), trace, 1, A)
        self.assertEqual(seen.get("ego"), "truth")


if __name__ == "__main__":
    unittest.main()
