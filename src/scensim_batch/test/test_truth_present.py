"""Issue 243: TruthRecorder writes an entity into a frame only while it is present in the slot
(core.BatchRun.present): one the story adds later is absent from the frames before its add, as
on seats, instead of a NaN pose the gap-trace reader refuses (i6's cyclist, 092 replay survey,
issue 239's run: "entities.i6_cyclist.ssv2[0]: not finite: nan")."""
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_launch" / "scripts"))

try:
    import torch
    import gap_trace
    from scensim_batch.truth import TruthRecorder
except ImportError:
    torch = None

NAN = math.nan


def _run():
    ents = [SimpleNamespace(name="ego", kind="vehicle", cx=1.4, cy=0.0, length=4.6, width=1.9,
                            height=1.5),
            SimpleNamespace(name="cyclist", kind="pedestrian", cx=0.0, cy=0.0, length=1.8,
                            width=0.6, height=1.7)]
    c = SimpleNamespace(n=1, entities=ents, records=[{"id": "0" * 64}], seeds=[0],
                        scenario="i6.xosc")
    return SimpleNamespace(c=c, ego=0, ctx=SimpleNamespace(t=torch.zeros(1, dtype=torch.float64)),
                           present=torch.tensor([[True, False]]))


def _obs(cx):
    x = torch.tensor([[0.0, cx]], dtype=torch.float64)
    z = torch.zeros_like(x)
    return {"x": x, "y": z, "yaw": z, "v": z,
            "ego": {"yaw_rate": torch.zeros(1, dtype=torch.float64)},
            "outcome": torch.zeros(1, dtype=torch.int8)}


@unittest.skipIf(torch is None, "no torch")
class Present(unittest.TestCase):
    def test_an_added_entity_is_absent_from_the_frames_before_its_add(self):
        run = _run()
        rec = TruthRecorder(run, step_time=0.05, start_unix=0.0)
        rec.begin(_obs(NAN))                                  # not yet added: no pose
        for f, (cx, here) in enumerate([(NAN, False), (12.0, True), (11.0, True)], 1):
            run.ctx.t = torch.full((1,), f * 0.05, dtype=torch.float64)
            run.present = torch.tensor([[True, here]])
            rec.record(_obs(cx))
        with tempfile.TemporaryDirectory() as d:
            (slot,) = rec.write(d)
            tr = gap_trace.load_trace(Path(slot, "truth.jsonl"), require_end=True)
        seen = [("cyclist" in fr.entities, fr.entities["ego"].sim_pose.x) for fr in tr.frames]
        self.assertEqual(seen, [(False, 0.0), (False, 0.0), (True, 0.0), (True, 0.0)])
        self.assertEqual([fr.entities["cyclist"].sim_pose.x for fr in tr.frames
                          if "cyclist" in fr.entities], [12.0, 11.0])
        # its first frame is a spawn: no yaw rate from the NaN yaw before its add
        first = next(fr for fr in tr.frames if "cyclist" in fr.entities)
        self.assertEqual(first.entities["cyclist"].angular_velocity[2], 0.0)

    def test_a_run_without_presence_writes_every_entity_as_before(self):
        run = _run()
        del run.present
        rec = TruthRecorder(run, step_time=0.05, start_unix=0.0)
        rec.begin(_obs(9.0))
        run.ctx.t = torch.full((1,), 0.05, dtype=torch.float64)
        rec.record(_obs(8.0))
        with tempfile.TemporaryDirectory() as d:
            (slot,) = rec.write(d)
            tr = gap_trace.load_trace(Path(slot, "truth.jsonl"))
        self.assertEqual([fr.entities["cyclist"].sim_pose.x for fr in tr.frames], [9.0, 8.0])


if __name__ == "__main__":
    unittest.main()
