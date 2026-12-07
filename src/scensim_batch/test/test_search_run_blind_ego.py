"""Scensim #53: search_run's ego, the point mass driven by aeb_ttc, has no camera. A scenario that
binds the illumination knob (so that seats render the cell's light) compiles for it, the binding
played back and named in run.json; the outcomes are bit-exact with the same scenario without
the binding. A compile for an ego that may have a camera still needs a slot camera."""
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE.parents[1] / "scensim"))
sys.path.insert(0, str(HERE.parents[1] / "scensim_launch" / "scripts"))
sys.path.insert(0, str(HERE))

try:
    import torch  # noqa: F401
    from test_core import DT, StraightWorld
except ImportError:
    torch = None

# issue 204: search_run runs aeb_ttc on the walker's true box, a debug run (#225)
DEBUG = HERE / "data" / "batch_debug"
CASE = HERE.parents[1] / "scensim_sampler" / "examples" / "cases" / "cs1_walker_gap_acceptance.xosc"
RECS = [{"id": f"{i:064x}", "values": {"ttc_entry": t},
         "scenario": {"path": "cases/cs1.xosc", "sha256": "0" * 64},
         "seeds": {"scenario": 1 + i, "pilots": {"walker": 2 + i}}}
        for i, t in enumerate((0.5, 1.5, 3.0, 6.0))]


def _search_run():
    spec = importlib.util.spec_from_file_location("search_run",
                                                  HERE.parent / "scripts" / "search_run.py")
    sr = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sr)
    return sr


def lit(d):
    """CS1's case with its light as a world knob bound to a parameter (night), as a
    cs1_illumination cell binds it."""
    text = CASE.read_text()
    for old, new in (
            ('description="a walker behind a parked van takes or rejects the ego\'s gap"/>',
             'description="a walker behind a parked van takes or rejects the ego\'s gap">'
             '<Properties><Property name="scensim.knob.illumination" value="param:illumination"/>'
             '</Properties></FileHeader>'),
            ('  </ParameterDeclarations>',
             '    <ParameterDeclaration name="illumination" parameterType="string" value="night"/>\n'
             '  </ParameterDeclarations>')):
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    p = Path(d) / "cs1_lit.xosc"
    p.write_text(text)
    return p


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class BlindEgo(unittest.TestCase):
    def test_the_light_is_played_back_and_the_outcomes_are_bit_exact(self):
        sr = _search_run()
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            sr.run(RECS, CASE, StraightWorld(), Path(a) / "out", steps=240, step_time=DT,
                   project=DEBUG)
            sr.run(RECS, lit(b), StraightWorld(), Path(b) / "out", steps=240, step_time=DT,
                   project=DEBUG)
            plain = Path(a, "out", "outcomes.jsonl").read_text()
            night = Path(b, "out", "outcomes.jsonl").read_text()
            run = json.loads(Path(b, "out", "run.json").read_text())
            run0 = json.loads(Path(a, "out", "run.json").read_text())
        self.assertEqual(night, plain)
        self.assertEqual([x["binding"] for x in run["played_back"]], ["knob illumination"])
        self.assertIn("no camera", run["played_back"][0]["why"])
        self.assertEqual(run0["played_back"], [])

    def test_an_ego_that_may_have_a_camera_still_needs_a_slot_camera(self):
        from scensim_batch.compile import CompileError, compile_scenario
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(CompileError) as e:
                compile_scenario(lit(d), RECS, StraightWorld())
        self.assertIn("a slot camera", str(e.exception))


if __name__ == "__main__":
    unittest.main()
