"""Issue 241: agreement_run's engine path (--engine A, the batch ego on aib's PhysX vehicle)
reaches its row. Since 092 K11b (b49efe26) its end read `truth`, a name only the
--ego-from-truth path defines, so every engine run raised NameError after its replay, before
writing the row. Isaac, the environment and torch are stand-ins here: the test drives main()'s
own lines, on CPU; --truth-out without --ego-from-truth is refused up front."""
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
sys.path.insert(0, str(HERE.parents[1] / "scensim"))


def load_ar():
    spec = importlib.util.spec_from_file_location(
        "agreement_run", HERE.parent / "scripts" / "agreement_run.py")
    ar = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ar)
    return ar


class Env:
    """ScensimEnv's surface main() touches, one slot that ends at its first step."""

    def __init__(self, cfg):
        ent = types.SimpleNamespace(name="ego", role="ego")
        self.compiled = types.SimpleNamespace(entities=[ent])
        self.run = types.SimpleNamespace(ego=0, obs={}, outcome=lambda: ["success"])
        self.obs = {}
        self.closed = False

    def reset(self):
        pass

    def dones(self):
        return [True], [False]

    def step(self, act):
        self.dones()

    def close(self):
        self.closed = True


class Recorder:
    def __init__(self, run):
        self.k, self.poses, self.steps = 0, {"ego": []}, {}

    def record(self, obs):
        self.k += 1


def stand_ins():
    """sys.modules entries for what the engine path imports from Isaac, aib, torch and the env."""
    app = types.SimpleNamespace(close=lambda: None)
    isaaclab, isaaclab_app = types.ModuleType("isaaclab"), types.ModuleType("isaaclab.app")
    isaaclab_app.AppLauncher = lambda headless: types.SimpleNamespace(app=app)
    torch = types.ModuleType("torch")
    torch.tensor = lambda x: x
    rig = types.SimpleNamespace(spec={"powertrain": {"model": "ev"}})
    aib_rig = types.ModuleType("aib.rig")
    aib_rig.EgoConfig = types.SimpleNamespace(
        load=lambda p: types.SimpleNamespace(load_rig=lambda: rig, ecu={}))
    env = types.ModuleType("scensim_batch.env")
    env.ScensimEnv = Env
    env.ScensimEnvCfg = lambda: types.SimpleNamespace(scene=types.SimpleNamespace(),
                                                      sim=types.SimpleNamespace())
    world = types.ModuleType("scensim_batch.world_lanelet")
    world.LaneletWorld = types.SimpleNamespace(load=lambda *a, **k: object())
    comp = types.ModuleType("scensim_batch.compile")
    comp.compile_scenario = lambda *a, **k: types.SimpleNamespace(
        scenario="s.xosc", entities=[types.SimpleNamespace(name="ego", role="ego")],
        of_role=lambda r: [0] if r == "ego" else [])
    pilot = types.ModuleType("scensim_agent.adapters.replay_pilot")
    pilot.load_commands = lambda p: (0.05, [{"accel": 0.0, "velocity": 0.0, "steer": 0.0}])
    return {"isaaclab": isaaclab, "isaaclab.app": isaaclab_app, "torch": torch,
            "aib.rig": aib_rig, "scensim_batch.env": env, "scensim_batch.world_lanelet": world,
            "scensim_batch.compile": comp, "scensim_agent.adapters.replay_pilot": pilot}


class EngineRow(unittest.TestCase):
    def setUp(self):
        try:
            self.ar = load_ar()
        except ImportError as e:   # aib (app_exit) absent
            self.skipTest(f"agreement_run does not import here: {e}")

    def run_main(self, d, *extra):
        ar = self.ar
        run = Path(d) / "run"
        (run / "gap_trace").mkdir(parents=True)
        (run / "gap_trace" / "ep0.jsonl").write_text("")
        trace = types.SimpleNamespace(episode=types.SimpleNamespace(step_time=0.05),
                                      frames=[types.SimpleNamespace(frame=f) for f in range(4)])
        gt = types.SimpleNamespace(load_trace=lambda p: trace)
        from scensim_batch import agreement as A
        patches = [
            mock.patch.dict(sys.modules, stand_ins()),
            mock.patch.object(ar, "_gap_trace", return_value=gt),
            mock.patch.object(ar, "start_frames", return_value=1),
            mock.patch.object(ar.app_exit, "guard", lambda app: None),
            mock.patch.object(A, "replay_log", return_value=[{}]),
            mock.patch.object(A, "first_command", return_value={"clock_ns": 0}),
            mock.patch.object(A, "hold_steps", return_value=0),
            mock.patch.object(A, "taken_before", return_value=[]),
            mock.patch.object(A, "taken_commands", return_value=[None]),
            mock.patch.object(A, "seats_poses", return_value={"ego": []}),
            mock.patch.object(A, "BatchRecorder", Recorder),
            mock.patch.object(A, "compare", side_effect=self.compared),
        ]
        for p in patches:
            p.start()
        self.addCleanup(mock.patch.stopall)
        out = Path(d) / "row.json"
        argv = ["--run", str(run), "--scenario", "s.xosc", "--world", "w.json", "--map", "m",
                "--ego", "ego.yaml", "--commands", "c.json", "--out", str(out), *extra]
        ar.main(argv)
        return json.loads(out.read_text())

    def compared(self, seats, batch):
        self.seats = seats
        return {"outcome": {"agree": True}}

    def test_the_engine_path_gives_the_seats_frame_base(self):
        """Issue 239's frame offset on the engine path too (139's review of issue-175-agree):
        the seats truth's frame of the batch's frame 0, its first frame (0 here) + S (1)."""
        with tempfile.TemporaryDirectory() as d:
            self.run_main(d)
        self.assertEqual(self.seats.get("frame_base"), 1)

    def test_an_engine_run_reaches_its_row(self):
        with tempfile.TemporaryDirectory() as d:
            row = self.run_main(d)
        self.assertEqual(row["engine"], "A")
        self.assertEqual(row["outcome"], {"agree": True})

    def test_truth_out_without_ego_from_truth_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(SystemExit, r"--truth-out .*--ego-from-truth"):
                self.run_main(d, "--truth-out", str(Path(d) / "t"))


if __name__ == "__main__":
    unittest.main()
