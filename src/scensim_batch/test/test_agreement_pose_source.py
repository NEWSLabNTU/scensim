"""Issue 204's last item (133, 2026-12-09): the ego's pose source cannot move the K2.4/K10
agreement tolerances on the batch side. Agreement replays the seats ego as recorded
(TruthPlayback): a replay, not a pilot, so it is exempt from the sensors rule (133's addendum
to #204). It reads no sensor, consults no purpose rule, and plays the recorded states exactly,
in an evaluation project as in a debug one.

A guard: it passes on main. A change that wires the batch's GNSS, pose filter or pose rule into
the agreement path makes it fail; such a change must then measure the tolerances first. The
seats side is the other half of #204's item: its recorded egos (CARLA's BasicAgent,
replay_pilot's open-loop commands, Autoware) do not read the simple pilot's pose either; any
re-record on sensors is its own measurement issue."""
import ast
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE.parents[1] / "scensim"))
sys.path.insert(0, str(HERE))

# Only torch's absence skips the exact replay: the batch lane runs where torch imports and says so
# where it does not (`just test`), so in the lane a broken sim_vehicle_ecu or test_core is an
# error here, never a silent skip (243's review of #263).
try:
    import torch
except ImportError:
    torch = None
if torch is not None:
    from sim_vehicle_ecu import batch as ecu_batch
    from test_core import DT, StraightWorld, cmds

# the agreement path: its comparison, the backend that replays the seats ego, the script, and
# engine A's Isaac Lab env, which agreement_run drives (read as source: it imports Isaac Lab)
AGREEMENT = [PKG / "scensim_batch" / "agreement.py", PKG / "scensim_batch" / "playback.py",
             PKG / "scripts" / "agreement_run.py", PKG / "scensim_batch" / "env.py"]
BANNED = ("pose_source", "require_debug", "purpose")
SENSED = {"scensim_batch.ego_pose", "scensim_batch.gnss", "scensim_batch.pose_filter",
          "ego_pose", "gnss", "pose_filter"}
CASE = (HERE.parents[1] / "scensim_sampler" / "examples" / "cases"
        / "cs1_walker_gap_acceptance.xosc")
REC = [{"values": {}, "seeds": {"scenario": 100, "pilots": {"walker": 7}}}]
EVALUATION = HERE.parents[1] / "scensim_examples" / "sampling"     # purpose: evaluation


def code_words(path):
    """Every name the code uses: identifiers, attributes, keyword and parameter names, and
    string constants other than docstrings (a key such as cfg["purpose"]). Comments and
    docstrings are prose and may name a rule to say the path does not read it."""
    tree = ast.parse(Path(path).read_text())
    docs = set()
    for n in ast.walk(tree):
        if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = n.body
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
                docs.add(id(body[0].value))
    out = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Name):
            out.add(n.id)
        elif isinstance(n, ast.Attribute):
            out.add(n.attr)
        elif isinstance(n, ast.keyword) and n.arg:
            out.add(n.arg)
        elif isinstance(n, ast.arg):
            out.add(n.arg)
        elif isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs:
            out.add(n.value)
    return out


def imported(path):
    tree = ast.parse(Path(path).read_text())
    out = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            out |= {a.name for a in n.names}
        elif isinstance(n, ast.ImportFrom):
            mod = n.module or ""
            out.add(mod)
            out |= {f"{mod}.{a.name}" if mod else a.name for a in n.names}
    return out


class TheAgreementPathReadsNoSensor(unittest.TestCase):
    def test_no_sensor_or_pose_rule_is_imported(self):
        for f in AGREEMENT:
            self.assertEqual(sorted(imported(f) & SENSED), [], f.name)

    def test_no_pose_source_or_purpose_is_read(self):
        for f in AGREEMENT:
            words = code_words(f)
            for word in BANNED:
                self.assertEqual([w for w in words if word in w], [], f"{f.name} reads {word}")

    def test_the_ban_reads_code_not_prose(self):
        """A comment or docstring naming a rule is not a read; a name or a key is."""
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            prose = Path(d) / "prose.py"
            prose.write_text('"""No purpose rule here."""\n# nor pose_source\nx = 1\n')
            code = Path(d) / "code.py"
            code.write_text('def f(cfg):\n    return cfg["purpose"], cfg.pose_source\n')
            self.assertFalse(any(b in w for w in code_words(prose) for b in BANNED))
            self.assertTrue({"purpose", "pose_source"} <= code_words(code))

    def test_the_evaluation_project_is_one(self):
        self.assertIn("purpose: evaluation", (EVALUATION / "testbench.yaml").read_text())


@unittest.skipIf(torch is None, "no torch (the batch lane says so: `just test`)")
class AReplayIsExact(unittest.TestCase):
    def test_the_played_ego_is_the_recording_in_an_evaluation_project(self):
        """The batch's ego, compiled from the truth in an evaluation project, is each recorded
        state to the last digit: no noise, no filter, nothing refused."""
        from scensim_batch import compile as C, core
        from scensim_batch.playback import NoComponent, TruthPlayback
        states = [{"x": 10.0 + 0.4 * k, "y": 0.0, "yaw": 0.0, "vx_map": 8.0, "vy_map": 0.0}
                  for k in range(60)]
        c = C.compile_scenario(CASE, REC, StraightWorld(), ego="truth", project=EVALUATION)
        run = core.BatchRun(c, StraightWorld(), TruthPlayback(states),
                            ecu_batch.load_batch(NoComponent, {}, {}, [0]), model_dt=DT)
        run.reset()
        ego = [e.name for e in c.entities].index("ego")
        got = []
        for _ in range(len(states) - 1):
            obs = run.step(cmds(1, 0.0), DT)
            got.append((float(obs["x"][0, ego]), float(obs["y"][0, ego]),
                        float(obs["yaw"][0, ego])))
        for k, (x, y, yaw) in enumerate(got, start=1):
            s = states[k]
            self.assertEqual((x, y), (s["x"], s["y"]), k)
            self.assertLess(abs(math.remainder(yaw - s["yaw"], 2 * math.pi)), 1e-15)


if __name__ == "__main__":
    unittest.main()
