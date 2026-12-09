"""The batch's lidar against seats' lidar on a real CARLA cloud (scensim #225 open item 1, #227).

GPU1 item 12 records two seats runs with the seats lidar and the truth: a walker (k12_commanded,
K11c index 6) and a lead car (town01_i1_lead_brake). `scripts/lidar_capture_fixture.py` reduces
each to `data/lidar_capture/<name>.npz`, small enough to keep:

- `seats_gap` [K]: `scensim_agent.adapters.aeb_ttc.lidar_gap` on the bag's cloud k, the gap
  seats' pilot braked on (inf for none);
- `ego` [K, 3, 3]: the ego's true (x, y, yaw) at CARLA frames k-1, k, k+1, where k is the frame
  the cloud is stamped at (gap_trace's CARLA poses);
- `boxes` [K, 3, E, 8], `valid` [K, 3, E]: every other entity's CARLA box at the same frames,
  as `scensim_batch.lidar.Lidar.sweep` takes them;
- `columns_used`, `record`: the spec's columns and the run id, for the message.

The pins, written before the data exists (139, 2026-12-10, with the capture's spec):
1. The frame: the sweep cast at frame k agrees best (issue 130's frame rule), so `CorridorGap`
   reading the observation's own frame is right and its OPEN note can go.
2. The gap: at frame k the batch's gap is within one column's chord at that range plus 0.05 m
   of seats' on at least 95 % of the frames where seats sees something within 40 m.

Until item 12's capture is reduced, these fail on purpose: the fixture is missing.
"""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))

try:
    import numpy as np
    import torch
except ImportError:          # the lane's rule: say so rather than fail to collect
    torch = None

MODEL3 = REPO / "src" / "sim_vehicle_spec" / "vehicles" / "tesla_model3.yaml"
EGO_BOX = (1.4, 4.79, 2.06, 1.44)       # the Model 3's corridor (cx, length, width, height)
DATA = HERE / "data" / "lidar_capture"
RECORDS = ("walker", "lead")
NEAR = 40.0                              # m: the frames the gap pin judges
SHARE = 0.95
SLACK = 0.05                             # m beyond one column's chord


def load(name):
    path = DATA / f"{name}.npz"
    if not path.is_file():
        raise AssertionError(f"{path} is missing: GPU1 item 12's {name} capture has not been "
                             "reduced yet (scripts/lidar_capture_fixture.py)")
    return dict(np.load(path, allow_pickle=False))


def batch_gaps(rec, spec, offset):
    """The batch's gap per frame k, cast from frame k + offset (offset in -1, 0, 1)."""
    from scensim_batch import lidar as L
    i = offset + 1
    ego = torch.as_tensor(rec["ego"][:, i], dtype=torch.float64)
    boxes = torch.as_tensor(rec["boxes"][:, i], dtype=torch.float64)
    valid = torch.as_tensor(rec["valid"][:, i], dtype=torch.bool)
    lidar = L.Lidar(spec, n=len(ego), dtype=torch.float64, corridor=EGO_BOX)
    pts, hit = lidar.sweep(ego, boxes, valid)
    return L.corridor_gap(L.to_base_link(pts, spec.mount), hit, *EGO_BOX).numpy()


def tolerance(gap, spec):
    """One column's chord at the hit's range from the sensor, plus SLACK."""
    reach = gap + EGO_BOX[0] + EGO_BOX[1] / 2 - spec.mount[0][0]
    return 2 * math.pi * reach / spec.columns + SLACK


@unittest.skipIf(torch is None, "no torch (the batch lane says so: `just test`)")
class SeatsCapturePin(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from scensim_batch import lidar as L
        cls.spec = L.LidarSpec.from_vehicle(MODEL3, "top")

    def judged(self, rec):
        seats = rec["seats_gap"]
        return np.isfinite(seats) & (seats <= NEAR)

    def test_the_sweep_at_the_clouds_own_frame_agrees_best(self):
        for name in RECORDS:
            with self.subTest(record=name):
                rec = load(name)
                m = self.judged(rec)
                self.assertGreaterEqual(int(m.sum()), 100, f"{name}: too few judged frames")
                err = {d: float(np.median(np.abs(batch_gaps(rec, self.spec, d)[m]
                                                  - rec["seats_gap"][m])))
                       for d in (-1, 0, 1)}
                # <=, not argmin: a stopped ego behind a stopped lead ties all three
                self.assertLessEqual(err[0], min(err[-1], err[1]),
                                     f"{name}: median |error| by frame offset {err}")

    def test_the_gap_is_seats_gap_within_a_column(self):
        for name in RECORDS:
            with self.subTest(record=name):
                rec = load(name)
                m = self.judged(rec)
                seats, ours = rec["seats_gap"][m], batch_gaps(rec, self.spec, 0)[m]
                ok = np.abs(ours - seats) <= tolerance(seats, self.spec)
                self.assertGreaterEqual(float(ok.mean()), SHARE,
                                        f"{name}: {int(ok.sum())} of {len(ok)} frames agree; "
                                        f"worst {float(np.max(np.abs(ours - seats))):.3f} m")


if __name__ == "__main__":
    unittest.main()
