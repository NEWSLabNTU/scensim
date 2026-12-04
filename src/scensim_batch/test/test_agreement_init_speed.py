"""Issue 175, since issue 204 (the replay survey's R2): agreement takes a scenario whose model
entity has an Init speed when the seats run's own truth shows that entity at its Init speed at S
and for the 5 frames after (within 0.1 m/s), and refuses it by name otherwise. The run is judged,
not the simulator's name: a start right at S that then drops (a physics re-apply resetting the
velocity) still refuses."""
import importlib.util
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

try:
    import torch
    from scensim_batch import agreement as A
except ImportError:
    torch = None


def compiled(init=8.0, with_exception=True):
    ents = [types.SimpleNamespace(name="ego", role="ego"),
            types.SimpleNamespace(name="follower", role="model"),
            types.SimpleNamespace(name="lead", role="default")]
    speed = torch.tensor([[0.0, init, 8.0]], dtype=torch.float64)
    speed_set = torch.tensor([[False, with_exception, True]])
    return types.SimpleNamespace(
        scenario="platoon_town01.xosc", entities=ents, speed=speed, speed_set=speed_set,
        of_role=lambda r: [i for i, e in enumerate(ents) if e.role == r])


def trace(speeds, first=100, entity="follower"):
    """Frames first .. first + len(speeds) - 1; the entity's speed per frame (None: absent)."""
    frames = []
    for k, v in enumerate(speeds):
        ents = {"ego": types.SimpleNamespace(velocity=(5.0, 0.0, 0.0))}
        if v is not None:
            ents[entity] = types.SimpleNamespace(velocity=(0.6 * v, 0.8 * v, 0.0))
        frames.append(types.SimpleNamespace(frame=first + k, entities=ents))
    return types.SimpleNamespace(frames=frames, episode=types.SimpleNamespace(step_time=0.05))


S = 3


@unittest.skipIf(torch is None, "no torch")
class InitSpeed(unittest.TestCase):
    def test_the_seats_start_at_the_init_speed_is_taken(self):
        tr = trace([0.0, 0.0, 0.0, 8.0, 7.99, 8.01, 7.95, 7.994, 8.0])
        got = A.init_speed_check(compiled(), tr, S)
        self.assertEqual(list(got), ["follower"])
        self.assertEqual(got["follower"]["init"], 8.0)
        self.assertEqual(len(got["follower"]["seats"]), 6)              # S and the 5 after
        self.assertAlmostEqual(got["follower"]["seats"][0], 8.0)

    def test_a_rest_start_is_refused_naming_both_speeds(self):
        tr = trace([0.0] * 10)
        with self.assertRaisesRegex(A.NoAgreement, r"follower.*8\.0.*0\.0.*issue 175"):
            A.init_speed_check(compiled(), tr, S)

    def test_a_start_that_drops_after_s_is_refused(self):
        tr = trace([0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 0.0, 0.5, 1.0])      # reset at S + 3
        with self.assertRaisesRegex(A.NoAgreement, r"follower.*S \+ 3"):
            A.init_speed_check(compiled(), tr, S)

    def test_a_model_that_ramps_from_s_is_taken(self):
        """139's review: a model that speeds up (or brakes) right after S is not a reset; only
        a drop toward rest is (below half the Init speed). 0.4 m/s a frame from S."""
        tr = trace([0.0, 0.0, 0.0, 8.0, 8.4, 8.8, 9.2, 9.6, 10.0])
        got = A.init_speed_check(compiled(), tr, S)
        self.assertEqual(got["follower"]["seats"], [8.0, 8.4, 8.8, 9.2, 9.6, 10.0])

    def test_r3_seats_starts_are_taken_and_a_wrong_start_is_not(self):
        """scensim #95: the follower of #74's r3 (platoon_town01-init204, Init 8 m/s, an IDM)
        on CARLA, its seats speeds S .. S + 5 from the runs' truth. BEFORE (the lead crawling)
        its IDM brakes first; AFTER (the lead at 8 m/s, 25 m ahead) it accelerates at
        +0.76 m/s^2. Both are the model's own command, both are taken. A start that is not
        the Init speed at S is refused."""
        before = [0.0, 0.0, 0.0, 8.0, 7.961, 7.933, 7.916, 7.955, 7.994]
        after = [0.0, 0.0, 0.0, 8.0, 8.039, 8.076, 8.113, 8.15, 8.185]
        for name, speeds in (("before", before), ("after", after)):
            with self.subTest(name):
                got = A.init_speed_check(compiled(), trace(speeds), S)
                for g, w in zip(got["follower"]["seats"], speeds[S:], strict=True):
                    self.assertAlmostEqual(g, w)
        wrong = [0.0, 0.0, 0.0, 0.83, 1.66, 2.5, 3.3, 4.1, 4.9]   # started near rest
        with self.assertRaisesRegex(A.NoAgreement, r"follower.*8\.0.*0\.83"):
            A.init_speed_check(compiled(), trace(wrong), S)

    def test_a_drop_toward_rest_is_named_a_reset(self):
        tr = trace([0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 0.0, 0.5, 1.0])
        with self.assertRaisesRegex(A.NoAgreement, r"follower.*0\.000 m/s at S \+ 3.*reset"):
            A.init_speed_check(compiled(), tr, S)

    def test_a_reverse_init_speed_is_its_magnitude(self):
        """139's review: the truth's speed is a magnitude; a reverse Init speed (-3 m/s) is
        compared by its size."""
        got = A.init_speed_check(compiled(init=-3.0), trace([0.0] * 3 + [3.0] * 7), S)
        self.assertEqual(got["follower"]["init"], -3.0)

    def test_an_entity_missing_from_the_truth_is_refused(self):
        tr = trace([None] * 10)
        with self.assertRaisesRegex(A.NoAgreement, r"follower.*not in the seats truth"):
            A.init_speed_check(compiled(), tr, S)

    def test_a_truth_too_short_is_refused(self):
        tr = trace([0.0, 0.0, 0.0, 8.0, 8.0])
        with self.assertRaisesRegex(A.NoAgreement, r"follower.*S \+ 2"):
            A.init_speed_check(compiled(), tr, S)

    def test_no_exception_no_check(self):
        self.assertEqual(A.init_speed_check(compiled(with_exception=False), trace([0.0] * 10), S),
                         {})

    def test_from_truth_refuses_on_the_evidence_and_takes_it_on_the_evidence(self):
        spec = importlib.util.spec_from_file_location(
            "agreement_run", HERE.parent / "scripts" / "agreement_run.py")
        ar = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(ar)
            from scensim_batch import compile as C, world_lanelet
        except ImportError as e:   # aib or lanelet2 absent
            self.skipTest(f"agreement_run does not import here: {e}")
        a = types.SimpleNamespace(world="w.json", map="", record=None, scenario="s.xosc",
                                  route_points=121, truth_out=None, attachment="", dump=None,
                                  out=None, project=None)
        with tempfile.TemporaryDirectory() as d:
            for speeds, want in (([0.0] * 10, "refused"), ([0.0] * 3 + [8.0] * 7, "taken")):
                with self.subTest(want=want), \
                        mock.patch.object(world_lanelet.LaneletWorld, "load", return_value=object()), \
                        mock.patch.object(C, "compile_scenario", return_value=compiled()), \
                        mock.patch.object(A, "run_record", return_value={}), \
                        mock.patch.object(A, "the_ego", side_effect=RuntimeError("past the check")):
                    if want == "refused":
                        with self.assertRaisesRegex(SystemExit, r"follower.*issue 175"):
                            ar.from_truth(a, Path(d), trace(speeds), S, A)
                    else:
                        with self.assertRaisesRegex(RuntimeError, "past the check"):
                            ar.from_truth(a, Path(d), trace(speeds), S, A)


if __name__ == "__main__":
    unittest.main()
