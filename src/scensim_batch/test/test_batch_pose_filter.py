"""The batch ego's pose from its own sensors (issue 204): scensim_batch.pose_filter, the torch
form of #202's PoseFilter (scensim_agent.adapters.pose_filter), held to it frame by frame.

Under lockstep (#218) frame k's pose folds in the velocity reports stamped up to k and the fixes
and headings stamped before k, in stamp order (velocity, heading, fix at one stamp). The batch's
inputs come in order, one frame at a time, so its filter applies the previous frame's fix and
heading, then this frame's velocity, then estimates at this frame's stamp, and holds this frame's
fix and heading for the next. The scalar filter, fed the same streams, gives every frame's
reference through estimate_frame_ns: the same pose or None, in float64, within 1e-12.
"""
import math
import random
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_agent"))

try:
    import torch
except ImportError:   # no pytest here: the Isaac lane runs these suites without it
    raise unittest.SkipTest("no torch")
try:
    from scensim_agent.adapters.pose_filter import PoseFilter
except ImportError as e:
    raise unittest.SkipTest(f"no scensim_agent ({e})")
if not hasattr(PoseFilter, "estimate_frame_ns"):
    raise unittest.SkipTest("scensim_agent's PoseFilter predates #218 (no estimate_frame_ns)")

NS = 1_000_000_000
FRAME_NS = 50_000_000            # 20 Hz, the batch's and seats' lockstep step
LEVER = (0.797, 0.0, 1.80)       # base_link -> gnss_link, the Model 3's (from the spec chain)
MOUNT_YAW = -0.0364
SIGMA_XY, SIGMA_YAW = 0.02, math.radians(0.2)
ATOL = 1e-12


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def drive(kind, frames=120, seed=0):
    """One slot's per-frame inputs: [(t_ns, (v, v_lat, yaw_rate), heading or None, fix or
    None)], a fix and a heading every second frame (10 Hz), stamped with their frame.

    kind: "ins" (a heading with each fix, a turn), "motion" (no heading: it starts from its
    track), "still" (no heading and no speed: never starts), "teleport" (20 m away at frame 50:
    a restart), "dropout" (no fix from frame 40 to 70: no pose past 1 s), "reverse" (backwards,
    started from motion), "lateral" (a sideways speed)."""
    rng = random.Random(f"{kind}-{seed}")
    x, y, yaw = rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(-math.pi, math.pi)
    out = []
    for k in range(1, frames + 1):
        t = k * FRAME_NS / NS
        v = {"still": 0.0, "reverse": -min(3.0, 2.0 * t)}.get(kind, min(8.0, 3.0 * t))
        vl = 0.4 if kind == "lateral" else 0.0
        w = 0.2 if (kind in ("ins", "lateral") and t > 2.0) else 0.0
        dt = FRAME_NS / NS
        x += (v * math.cos(yaw) - vl * math.sin(yaw)) * dt
        y += (v * math.sin(yaw) + vl * math.cos(yaw)) * dt
        yaw = wrap(yaw + w * dt)
        if kind == "teleport" and k == 50:
            x, y = x + 20.0, y - 3.0
        heading = fix = None
        if k % 2 == 0 and not (kind == "dropout" and 40 <= k <= 70):
            c, s = math.cos(yaw), math.sin(yaw)
            ax = x + c * LEVER[0] - s * LEVER[1] + rng.gauss(0, SIGMA_XY)
            ay = y + s * LEVER[0] + c * LEVER[1] + rng.gauss(0, SIGMA_XY)
            fix = (ax, ay, LEVER[2] + rng.gauss(0, 0.04), SIGMA_XY ** 2)
            if kind not in ("motion", "still", "reverse"):
                heading = (wrap(yaw + MOUNT_YAW + rng.gauss(0, SIGMA_YAW)), SIGMA_YAW ** 2)
        out.append((k * FRAME_NS, (v, vl, w), heading, fix))
    return out


def scalar_frames(stream, receiver_first):
    """The scalar filter's pose per frame (estimate_frame_ns), the receiver's inputs delivered
    before or after the frame's own velocity report (#218: the same either way)."""
    f = PoseFilter(lever=LEVER, mount_yaw=MOUNT_YAW)
    out = []
    for t, vel, heading, fix in stream:
        def receiver():
            if heading is not None:
                f.heading_ns(t, *heading)
            if fix is not None:
                f.fix_ns(t, *fix)
        if receiver_first:
            receiver()
        f.velocity_ns(t, *vel)
        e = f.estimate_frame_ns(t)
        out.append(None if e is None else (e.x, e.y, e.z, e.yaw, e.v, e.sigma_xy, e.sigma_yaw,
                                           e.fix_stamp_ns, e.heading_stamp_ns))
        if not receiver_first:
            receiver()
    return out


def batch_frames(streams, dtype=torch.float64, device="cpu"):
    """The batch filter's poses, all slots at once: per slot, per frame, as scalar_frames."""
    from scensim_batch import pose_filter as BPF
    n = len(streams)
    f = BPF.BatchPoseFilter(n, lever=LEVER, mount_yaw=MOUNT_YAW, dtype=dtype, device=device)
    out = [[] for _ in range(n)]
    for k in range(len(streams[0])):
        rows = [s[k] for s in streams]
        t = torch.tensor([r[0] for r in rows], dtype=torch.int64)
        vel = torch.tensor([r[1] for r in rows], dtype=dtype)
        hm = torch.tensor([r[2] is not None for r in rows])
        hv = torch.tensor([r[2] if r[2] is not None else (0.0, 1.0) for r in rows], dtype=dtype)
        fm = torch.tensor([r[3] is not None for r in rows])
        fv = torch.tensor([r[3] if r[3] is not None else (0.0, 0.0, 0.0, 1.0) for r in rows],
                          dtype=dtype)
        t, vel, hm, hv, fm, fv = (a.to(device) for a in (t, vel, hm, hv, fm, fv))
        e = f.frame(t, vel[:, 0], vel[:, 1], vel[:, 2],
                    heading=(hm, hv[:, 0], hv[:, 1]),
                    fix=(fm, fv[:, 0], fv[:, 1], fv[:, 2], fv[:, 3]))
        for i in range(n):
            if not bool(e.valid[i]):
                out[i].append(None)
                continue
            fs, hs = int(e.fix_stamp_ns[i]), int(e.heading_stamp_ns[i])
            out[i].append((float(e.x[i]), float(e.y[i]), float(e.z[i]), float(e.yaw[i]),
                           float(e.v[i]), float(e.sigma_xy[i]), float(e.sigma_yaw[i]),
                           fs if fs >= 0 else None, hs if hs >= 0 else None))
    return out


class TheTorchFilterIsTheScalarOne(unittest.TestCase):
    KINDS = ("ins", "motion", "still", "teleport", "dropout", "reverse", "lateral")

    def same(self, got, want, where):
        self.assertEqual(len(got), len(want), where)
        for k, (g, w) in enumerate(zip(got, want)):
            self.assertEqual(g is None, w is None, f"{where} frame {k + 1}: {g} vs {w}")
            if g is None:
                continue
            for j, (a, b) in enumerate(zip(g[:7], w[:7])):
                d = wrap(a - b) if j == 3 else a - b
                self.assertLessEqual(abs(d), ATOL, f"{where} frame {k + 1} field {j}: {a} {b}")
            self.assertEqual(g[7:], w[7:], f"{where} frame {k + 1}: stamps")

    def test_every_path_slot_by_slot_in_one_batch(self):
        streams = [drive(kind, seed=s) for kind in self.KINDS for s in range(3)]
        got = batch_frames(streams)
        for i, s in enumerate(streams):
            self.same(got[i], scalar_frames(s, receiver_first=False), f"slot {i}")

    def test_the_receivers_arrival_order_changes_nothing(self):
        s = drive("ins", seed=9)
        self.assertEqual(scalar_frames(s, True), scalar_frames(s, False))
        self.same(batch_frames([s])[0], scalar_frames(s, True), "receiver first")

    def test_each_path_is_reached(self):
        """The streams take the paths they name, so the comparison covers them."""
        f = {kind: scalar_frames(drive(kind), False) for kind in self.KINDS}
        self.assertTrue(all(p is None for p in f["still"]))
        self.assertIsNotNone(f["motion"][-1])
        self.assertIsNotNone(f["reverse"][-1])
        self.assertTrue(any(p is None for p in f["dropout"][70:80]))
        self.assertIsNotNone(f["dropout"][-1])
        ins = f["ins"]
        self.assertIsNone(ins[0])
        self.assertIsNotNone(ins[3])     # started by the first fix with its heading

    def test_a_slot_alone_and_in_a_batch_is_the_same(self):
        streams = [drive(kind, seed=1) for kind in self.KINDS]
        self.assertEqual(batch_frames(streams)[3], batch_frames([streams[3]])[0])


class AResetSlotStartsAgain(unittest.TestCase):
    def test_reset_forgets_only_its_slots(self):
        from scensim_batch import pose_filter as BPF
        streams = [drive("ins", seed=s) for s in range(2)]
        f = BPF.BatchPoseFilter(2, lever=LEVER, mount_yaw=MOUNT_YAW, dtype=torch.float64)
        last = None
        for k, rows in enumerate(zip(*streams)):
            if k == 60:
                f.reset(torch.tensor([True, False]))
            t = torch.tensor([r[0] for r in rows])
            vel = torch.tensor([r[1] for r in rows], dtype=torch.float64)
            hm = torch.tensor([r[2] is not None for r in rows])
            hv = torch.tensor([r[2] or (0.0, 1.0) for r in rows], dtype=torch.float64)
            fm = torch.tensor([r[3] is not None for r in rows])
            fv = torch.tensor([r[3] or (0.0, 0.0, 0.0, 1.0) for r in rows], dtype=torch.float64)
            last = f.frame(t, vel[:, 0], vel[:, 1], vel[:, 2], heading=(hm, hv[:, 0], hv[:, 1]),
                           fix=(fm, fv[:, 0], fv[:, 1], fv[:, 2], fv[:, 3]))
            if k == 60:
                self.assertFalse(bool(last.valid[0]), "the reset slot has no pose yet")
                self.assertTrue(bool(last.valid[1]), "the other slot keeps its own")
        self.assertTrue(bool(last.valid.all()), "the reset slot starts again from its fixes")


class OnTheGpuItIsTheCpuForm(unittest.TestCase):
    def test_cuda_float64_matches_the_cpu(self):
        """No host sync in a step is the module's rule; here, the same numbers (`just gpu-test`
        runs it; a gate is CPU-only)."""
        if not torch.cuda.is_available():
            self.skipTest("no cuda")
        streams = [drive(kind, seed=2) for kind in TheTorchFilterIsTheScalarOne.KINDS]
        cpu, gpu = batch_frames(streams), batch_frames(streams, device="cuda")
        TheTorchFilterIsTheScalarOne.same(self, gpu[0], cpu[0], "cuda")
        for i in range(len(streams)):
            TheTorchFilterIsTheScalarOne.same(self, gpu[i], cpu[i], f"cuda slot {i}")


if __name__ == "__main__":
    unittest.main()
