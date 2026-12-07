"""Issue 254: the batch search runner's outcomes carry the descriptors and the system explore
reads (testing framework step 8, task 6's P1).

The batch's own small case, as test_score's runner tests: CS1's gap-acceptance walker on the
straight world, four records. A behaviour descriptor's value is `scensim.search_seats.behaviour`
on the slot's exported truth, so the batch and seats read one definition; a parameter comes
from the record; the system is the surrogate's, the same on every row."""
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
    import torch
    from scensim import claim, search_seats, truth as T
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
DESC = [{"name": "delay", "kind": "behaviour", "source": "brake_onset_delay"},
        {"name": "decel", "kind": "behaviour", "source": "max_decel"},
        {"name": "ttc_entry", "kind": "parameter", "source": "ttc_entry"}]


def _search_run():
    spec = importlib.util.spec_from_file_location("search_run",
                                                  HERE.parent / "scripts" / "search_run.py")
    sr = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sr)
    return sr


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Descriptors(unittest.TestCase):
    def run_batch(self, out, **kw):
        sr = _search_run()
        sr.run(RECS, CASE, StraightWorld(), Path(out), steps=240, step_time=DT, project=DEBUG,
               **kw)
        return [json.loads(x) for x in Path(out, "outcomes.jsonl").read_text().splitlines()]

    def test_behaviour_is_search_seats_on_the_slots_truth(self):
        with tempfile.TemporaryDirectory() as d:
            rows = self.run_batch(d, truth=True, descriptors=DESC)
            self.assertEqual(len(rows), len(RECS))
            for r in rows:
                o = r["outcome"]
                got = o["descriptors"]
                self.assertEqual(set(got), {"delay", "decel", "ttc_entry"})
                if o.get("error"):
                    self.assertIsNone(got["delay"])
                    continue
                # a batch slot's truth is one episode's truth.jsonl (scensim.truth.slot_outcome)
                traces = [T._module("gap_trace").load_trace(Path(d, "truth", o["run"],
                                                                 "truth.jsonl"))]
                for name, source in (("delay", "brake_onset_delay"), ("decel", "max_decel")):
                    want = search_seats.descriptor_value(search_seats.behaviour(traces, source))
                    self.assertEqual(got[name], want, (o["run"], name))
            by_id = {x["id"]: x["values"]["ttc_entry"] for x in RECS}
            self.assertEqual([r["outcome"]["descriptors"]["ttc_entry"] for r in rows],
                             [by_id[r["record"]] for r in rows])
        # aeb_ttc brakes for at least one of the four walkers
        self.assertTrue(any(r["outcome"]["descriptors"]["decel"] for r in rows))

    def test_a_behaviour_descriptor_needs_the_truth_export(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(SystemExit, "--truth"):
                self.run_batch(d, descriptors=DESC[:1])

    def test_every_row_carries_the_surrogates_system(self):
        with tempfile.TemporaryDirectory() as d:
            rows = self.run_batch(d, truth=True, descriptors=DESC[2:])
        systems = [r["outcome"]["system"] for r in rows]
        self.assertTrue(all(s == systems[0] for s in systems))
        s = systems[0]
        self.assertEqual(set(s), set(claim.SYSTEM_KEYS))
        self.assertEqual(s["pilot"]["kind"], "aeb_ttc (lidar)")   # #225: the sensed walker
        self.assertEqual(s["simulator"]["name"], "scensim_batch")

    def test_without_descriptors_the_rows_still_carry_the_system(self):
        with tempfile.TemporaryDirectory() as d:
            rows = self.run_batch(d)
        self.assertTrue(all("system" in r["outcome"] for r in rows))
        self.assertTrue(all("descriptors" not in r["outcome"] for r in rows))


class Arguments(unittest.TestCase):
    def test_descriptor_flags_and_an_explore_cells_spec(self):
        sr = _search_run()
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            plain = d / "search" / "g0.jsonl"
            plain.parent.mkdir()
            plain.write_text("")
            self.assertEqual(sr.descriptors_for(plain, ["behaviour:max_decel"]),
                             [{"name": "max_decel", "kind": "behaviour",
                               "source": "max_decel"}])
            (d / "explore.yaml").write_text(
                "explore: 1\ndescriptors:\n  - {name: delay, kind: behaviour, low: 0, high: 2,"
                " bins: 4, source: brake_onset_delay}\n")
            cell = d / "ex" / "cells" / "c0"
            cell.mkdir(parents=True)
            (d / "ex" / "explore.json").write_text(json.dumps({"spec": "../explore.yaml"}))
            recs = cell / "g0.jsonl"
            recs.write_text("")
            self.assertEqual(sr.descriptors_for(recs, []),
                             [{"name": "delay", "kind": "behaviour",
                               "source": "brake_onset_delay"}])


if __name__ == "__main__":
    unittest.main()
