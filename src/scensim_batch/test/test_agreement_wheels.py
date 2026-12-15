"""Issue 265 part 4: the town01_wet agreement compares every wheel's friction, besides the
trajectory. The seats side is the Isaac world server's `--record` state.jsonl (each wheel's
`friction_layer`, `load_scale`, `friction_applied`, `load_n`; scensim_isaac_world #28), paired
with the truth's frames S + k; the batch side is engine A's car and its SlotWheels after each
step. The tolerances are the caller's: no default (the user's ruling for the run sits in its
predictions, not in code). CPU only: stand-ins for the trace, the backend and the record."""
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from scensim_batch import agreement as A  # noqa: E402

STEP = 1 / 30
PATH = "/World/envs/env_0/ego"


BASE_NS = 1_000_000_000_000


def trace(n, first=100, start=5, t0=10.0, speed=3.0):
    """Frames first..first+n-1, the ego's body moving along x at `speed`; each frame's
    `sim_time_ns` the world server's clock (its nanos plus 1000 s)."""
    frames = []
    for j in range(n):
        x = speed * j * STEP
        ego = SimpleNamespace(sim_pose=SimpleNamespace(x=x, y=-130.0, yaw=3.14))
        t = t0 + j * STEP
        frames.append(SimpleNamespace(frame=first + j, sim_time=t,
                                      sim_time_ns=round(t * 1e9) + BASE_NS,
                                      entities={"ego": ego}))
    return SimpleNamespace(frames=frames), start


def record_rows(tr, lag=0, applied=0.9, loads=(4000, 4000, 3500, 3500)):
    """The recorder's rows for the trace's frames: each row stamped with its frame's world
    time (`t`, s, no base), its pose `lag` frames later (0: the same instant)."""
    rows = []
    fr = tr.frames
    for n, f in enumerate(fr):
        g = fr[min(len(fr) - 1, max(0, n + lag))]
        p = g.entities["ego"].sim_pose
        rows.append({"frame": n, "t": round((f.sim_time_ns - BASE_NS) / 1e9, 3),
                     "x": round(p.x, 3), "y": round(p.y, 3),
                     "wheels": [{"friction_layer": 0.9, "load_scale": 1.0,
                                 "friction_applied": applied, "load_n": loads[i]}
                                for i in range(4)]})
    return rows


class SeatsWheelsTest(unittest.TestCase):
    def test_rows_pair_with_frames_s_plus_k_on_time(self):
        tr, S = trace(40)
        out = A.seats_wheels(record_rows(tr), tr, S, 20, "ego")
        self.assertEqual(out["paired"], 20)
        self.assertLess(out["pose_residual_m"], 1e-3)
        self.assertEqual(len(out["wheels"]), 20)
        self.assertEqual(len(out["wheels"][0]), 4)

    def test_the_same_path_at_another_time_is_not_matched(self):
        """133's review: a record whose rows follow the truth's path two frames late pairs
        with the frames of its own time, and the residual shows the drift; pairing by
        position would have matched the path and hidden it."""
        tr, S = trace(40)
        rows = record_rows(tr, lag=2)
        for r, f in zip(rows, tr.frames):   # each row's wheels name its own time
            r["wheels"][0]["friction_applied"] = f.frame
        out = A.seats_wheels(rows, tr, S, 20, "ego")
        self.assertEqual([w[0]["friction_applied"] for w in out["wheels"]],
                         [tr.frames[S + k].frame for k in range(20)])
        self.assertAlmostEqual(out["pose_residual_m"], 2 * 3.0 * STEP, places=3)

    def test_a_frame_without_a_row_is_none(self):
        tr, S = trace(40)
        rows = [r for r in record_rows(tr) if r["frame"] != S + 3]
        out = A.seats_wheels(rows, tr, S, 20, "ego")
        self.assertIsNone(out["wheels"][3])
        self.assertEqual(out["paired"], 19)

    def test_a_truth_without_its_clock_is_refused(self):
        tr, S = trace(30)
        rows = record_rows(tr)
        for f in tr.frames:
            f.sim_time_ns = None
        with self.assertRaises(ValueError):
            A.seats_wheels(rows, tr, S, 10, "ego")

    def test_reads_a_state_jsonl(self):
        tr, S = trace(30)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "state.jsonl"
            p.write_text("".join(json.dumps(r) + "\n" for r in record_rows(tr)))
            self.assertEqual(len(A.read_record(d)), 30)
            self.assertEqual(len(A.read_record(p)), 30)


class BatchWheelsTest(unittest.TestCase):
    def test_each_wheel_of_the_slot_car(self):
        car = SimpleNamespace(
            path=PATH, wheel_paths=[f"{PATH}/w{i}" for i in range(4)],
            wheel_friction=SimpleNamespace(values=[0.8, 0.85, 0.9, 0.95]),
            contacts=[SimpleNamespace(load=1000.0 * (i + 1)) for i in range(4)])
        layer = SimpleNamespace(mu={(PATH, i): 0.9 for i in range(4)},
                                bars=SimpleNamespace(scale=lambda p, i: 1.0 + 0.01 * i), road=None)
        backend = SimpleNamespace(cars=[car], wheels=SimpleNamespace(layers=[layer]))
        w = A.batch_wheels(backend, 0)
        self.assertEqual([x["friction_applied"] for x in w], [0.8, 0.85, 0.9, 0.95])
        self.assertEqual([x["friction_layer"] for x in w], [0.9] * 4)
        self.assertEqual([round(x["load_scale"], 2) for x in w], [1.0, 1.01, 1.02, 1.03])
        self.assertEqual([x["load_n"] for x in w], [1000.0, 2000.0, 3000.0, 4000.0])

    def test_no_road_no_layer_values(self):
        car = SimpleNamespace(path=PATH, wheel_paths=["a", "b"],
                              wheel_friction=SimpleNamespace(values=[0.9, 0.9]), contacts=None)
        w = A.batch_wheels(SimpleNamespace(cars=[car], wheels=None), 0)
        self.assertEqual(w, [{"friction_applied": 0.9}, {"friction_applied": 0.9}])


def wheels(applied, loads=(4000.0, 4000.0, 3500.0, 3500.0)):
    return [{"friction_applied": a, "friction_layer": 0.9, "load_scale": 1.0, "load_n": l}
            for a, l in zip(applied, loads)]


class WheelErrorTest(unittest.TestCase):
    def test_within_the_tolerances_agrees(self):
        s = [wheels([0.9] * 4) for _ in range(10)]
        b = [wheels([0.905] * 4, (4050.0, 3950.0, 3500.0, 3510.0)) for _ in range(10)]
        out = A.wheel_error(s, b, friction_tol=0.01, load_rms_frac=0.05)
        self.assertTrue(out["agree"])
        self.assertAlmostEqual(out["wheels"][0]["friction_applied"]["max"], 0.005, places=6)
        self.assertEqual(out["frames"], 10)
        self.assertEqual(out["static_load_n"], [4000.0, 4000.0, 3500.0, 3500.0])

    def test_one_wheel_past_the_friction_tolerance_disagrees(self):
        s = [wheels([0.9] * 4) for _ in range(10)]
        b = [wheels([0.9] * 4) for _ in range(10)]
        b[6] = wheels([0.9, 0.9, 0.92, 0.9])
        out = A.wheel_error(s, b, friction_tol=0.01, load_rms_frac=0.05)
        self.assertFalse(out["agree"])
        self.assertEqual(out["failed"], ["wheel 2 friction_applied max 0.0200 > 0.01"])

    def test_load_rms_is_against_the_static_load(self):
        s = [wheels([0.9] * 4) for _ in range(4)]
        b = [wheels([0.9] * 4, (4000.0, 4000.0, 3500.0, 3500.0 + 300.0)) for _ in range(4)]
        out = A.wheel_error(s, b, friction_tol=0.01, load_rms_frac=0.05)
        self.assertFalse(out["agree"])
        self.assertAlmostEqual(out["wheels"][3]["load_n"]["rms_frac"], 300 / 3500, places=6)

    def test_missing_frames_are_counted_not_compared(self):
        s = [wheels([0.9] * 4), None, wheels([0.9] * 4)]
        b = [wheels([0.9] * 4), wheels([0.5] * 4), None]
        out = A.wheel_error(s, b, friction_tol=0.01, load_rms_frac=0.05)
        self.assertEqual((out["frames"], out["missing"]), (1, 2))
        self.assertTrue(out["agree"])

    def test_the_tolerances_have_no_default(self):
        with self.assertRaises(TypeError):
            A.wheel_error([], [])


def load_ar():
    spec = importlib.util.spec_from_file_location(
        "agreement_run", HERE.parent / "scripts" / "agreement_run.py")
    ar = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ar)
    return ar


class RunArgumentsTest(unittest.TestCase):
    def setUp(self):
        try:
            self.ar = load_ar()
        except ImportError as e:   # aib (app_exit) not on the path: the gate's lane has it
            self.skipTest(f"agreement_run does not import here: {e}")

    def test_a_seats_record_needs_both_tolerances(self):
        ar = self.ar
        base = ["--run", "r", "--scenario", "s.xosc", "--world", "w.json",
                "--seats-record", "rec"]
        for extra in ([], ["--friction-tol", "0.01"], ["--load-rms-frac", "0.05"]):
            with self.assertRaises(SystemExit) as cm:
                ar.main(base + extra)
            self.assertIn("--friction-tol and --load-rms-frac", str(cm.exception))

    def test_tolerances_without_a_record_are_refused(self):
        ar = self.ar
        with self.assertRaises(SystemExit) as cm:
            ar.main(["--run", "r", "--scenario", "s.xosc", "--world", "w.json",
                     "--friction-tol", "0.01", "--load-rms-frac", "0.05"])
        self.assertIn("--seats-record", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
