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

try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
    from test_core import DT, StraightWorld, cmds
except ImportError:
    torch = None

# the agreement path: its comparison, the backend that replays the seats ego, and the script
AGREEMENT = [PKG / "scensim_batch" / "agreement.py", PKG / "scensim_batch" / "playback.py",
             PKG / "scripts" / "agreement_run.py"]
SENSED = {"scensim_batch.ego_pose", "scensim_batch.gnss", "scensim_batch.pose_filter",
          "ego_pose", "gnss", "pose_filter"}
CASE = (HERE.parents[1] / "scensim_sampler" / "examples" / "cases"
        / "cs1_walker_gap_acceptance.xosc")
REC = [{"values": {}, "seeds": {"scenario": 100, "pilots": {"walker": 7}}}]
EVALUATION = HERE.parents[1] / "scensim_examples" / "sampling"     # purpose: evaluation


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
            text = f.read_text()
            for word in ("pose_source", "require_debug", "purpose"):
                self.assertNotIn(word, text, f"{f.name} reads {word}")

    def test_the_evaluation_project_is_one(self):
        self.assertIn("purpose: evaluation", (EVALUATION / "testbench.yaml").read_text())


@unittest.skipIf(torch is None, "no torch or sim_vehicle_ecu")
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
