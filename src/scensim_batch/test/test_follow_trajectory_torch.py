"""The torch form of SSv2's FollowTrajectoryAction (follow_trajectory_torch, 092 K2.3) against
the scalar port (follow_trajectory), which stays the reference: on the CPU, every row stepped in
one batch holds the scalar port's status every step (position, yaw, pitch, speed, acceleration,
status time), finishes and completes on the same step, and fails on the same step with the same
message. The rows: k23_follow_trajectory's car and walker (its fixture's starts), and seeded
random polylines, timed and untimed, relative and absolute, open and closed, with vertices
closer than a step and limits the timing cannot meet, so the controller's errors are covered
too.

Bit for bit on glibc's math: torch's vectorised atan2, sin and cos (SLEEF's, 1 ulp) differ from
the libm the scalar port calls in the last bit for about 2 % of arguments, and an entity that
lands on a vertex turns by atan2 of what is left, so one bit can send it another way. With
ATEN_CPU_CAPABILITY=default torch calls the same libm, and the two forms agree exactly; that
run is a subprocess (the variable is read when torch loads). In this process (torch's own
math) the cases that never land on a vertex agree to 1e-9, their messages to 9 digits.

In Isaac's Python torch 2.11.0+cu128's default-capability cos and sin are not glibc's (1 ulp
off for about 0.15 % of arguments, issue 290), so there the subprocess compares under the
user's ruling of 2026-12-14 (subtest.ISAAC): every outcome and its step exact, the values and
the messages' numbers within 1e-8, relative with a floor at 1. A row whose controller search
flips to a neighbouring acceleration is left out by name (ISAAC_FLIPS), its skip giving the
measured flip, until the user rules on the closed-form loops (issue 290, Q2). The system
lane stays bit for bit. CUDA is not covered: its tolerance is set when someone measures it on
a GPU."""
import json
import math
import os
import random
import re
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

try:
    import torch
except ImportError:     # pragma: no cover - the gate's lanes all have torch
    torch = None

import subtest  # noqa: E402
from test_follow_trajectory import FIXTURE, town01_world  # noqa: E402

DT = 0.05
# Gate-only (pr-workflow-and-github-issues.md, the lanes): the local gate runs the bit-for-bit
# subprocess, GitHub's CI lanes (GITHUB_ACTIONS) skip it by this name
ON_CI = os.environ.get("GITHUB_ACTIONS") == "true"
GATE_ONLY = "gate-only: the bit-for-bit comparison in a subprocess on libm, over 1 min on CI"
EXACT = (os.environ.get("SCENSIM_FTT_EXACT") == "1"
         and os.environ.get("ATEN_CPU_CAPABILITY") == "default")
TOLERANT = EXACT and subtest.tolerant()
TOL = (subtest.ISAAC["trajectory"] if TOLERANT else 0.0) if EXACT else 1e-9
# The seeded polylines' rows (test_seeded_random_polylines) whose controller search flips in
# Isaac's Python, measured 2026-12-14 (torch 2.11.0+cu128, ATEN_CPU_CAPABILITY=default): left out
# there until the user rules on issue 290's Q2
ISAAC_FLIPS = {
    30: "case 30 (vehicle, relative timing) oscillates about its first vertex, then at step "
        "159 FollowWaypointController's search picks acceleration -3.30 against the scalar "
        "port's -3.29: speed 1e-3 and accel 0.01 apart until the same error at step 161 "
        "(issue 290, Q2)",
}


def _close(a, b):
    if math.isnan(a) or math.isnan(b):
        return math.isnan(a) and math.isnan(b)
    return abs(a - b) <= TOL * max(1.0, abs(a), abs(b))


def _numbers(msg):
    """A message with each number cut to 9 significant digits: the torch form's values agree to
    the last bits, its text to these."""
    def cut(m):
        v = float(m.group(0))
        return f"{v:.9g}" if math.isfinite(v) else m.group(0)
    return re.sub(r"-?\d+\.\d+(?:e[-+]?\d+)?|-?\d+e[-+]?\d+", cut, msg)


class Scalar:
    """One scalar FollowTrajectory, stepped until it completes or raises."""

    def __init__(self, case):
        from scensim_batch import follow_trajectory as fta
        self.f = fta.FollowTrajectory(**case)
        self.error = None
        self.error_step = None

    def step(self, k):
        from scensim_batch import follow_trajectory as fta
        if self.error is not None or self.f.done:
            return False
        try:
            self.f.step()
        except fta.TrajectoryError as e:
            self.error, self.error_step = str(e), k
        return True


def random_case(rng):
    """A FollowTrajectory's arguments: a polyline of 1 to 6 vertices from a random start."""
    kind = rng.choice(["vehicle", "pedestrian"])
    x, y, yaw = rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(-math.pi, math.pi)
    timing = rng.choice(["relative", "absolute"])
    start_time = round(rng.uniform(0.0, 5.0) / DT) * DT
    closed = rng.random() < 0.1
    verts, px, py, t_abs = [], x, y, start_time
    for _ in range(rng.randint(1, 6)):
        step = rng.choice([rng.uniform(0.0, 0.02), rng.uniform(0.5, 4.0), rng.uniform(4.0, 40.0)])
        a = rng.uniform(-math.pi, math.pi)
        px, py = px + step * math.cos(a), py + step * math.sin(a)
        if closed or rng.random() < 0.4:
            t = None
        else:
            leg = rng.uniform(0.2, 12.0)
            t_abs += leg
            t = leg if timing == "relative" else t_abs
        verts.append([px, py, 0.0, t])
    constraints = None
    if rng.random() < 0.6:
        constraints = {"max_acceleration": rng.uniform(0.5, 10.0),
                       "max_acceleration_rate": rng.uniform(0.5, 5.0),
                       "max_deceleration": rng.uniform(0.5, 10.0),
                       "max_deceleration_rate": rng.uniform(0.5, 5.0),
                       "max_speed": rng.uniform(3.0, 40.0)}
    speed = rng.choice([0.0, rng.uniform(0.0, 12.0)])
    target = rng.choice([None, rng.uniform(0.5, 15.0)])
    status_time = rng.choice([None, max(0.0, start_time - round(rng.uniform(0, 2) / DT) * DT)])
    return dict(kind=kind, pose=[x, y, 0.0, yaw], speed=speed, vertices=verts, timing=timing,
                constraints=constraints, target_speed=target, start_time=start_time,
                step_time=DT, closed=closed, status_time=status_time)


def fixture_cases():
    fx = json.loads(FIXTURE.read_text())
    out = []
    for name in ("tracker", "walker"):
        e = fx[name]
        out.append(dict(kind=e["kind"], pose=e["start"], speed=e["speed"],
                        vertices=e["vertices"], timing=e["timing"],
                        constraints=e["constraints"], target_speed=e["target_speed"],
                        start_time=fx["action_start"], step_time=fx["step_time"]))
    return out


@unittest.skipIf(torch is None, "no torch")
class TheTorchFormHoldsTheScalarPort(unittest.TestCase):
    def compare(self, cases, steps, distance=None, legs=None):
        """Step `cases` in one batch of rows and each in the scalar port; returns the rows."""
        from scensim_batch import follow_trajectory_torch as ftt
        rows = ftt.Rows(len(cases), step_time=cases[0]["step_time"])
        scalars = []
        for r, case in enumerate(cases):
            s = Scalar(dict(case, distance=legs(case) if legs else None))
            scalars.append(s)
            rows.set(r, **case, leg=legs(case) if legs else None)
        live = torch.ones(len(cases), dtype=torch.bool)
        for k in range(steps):
            stepped = [s.step(k) for s in scalars]
            rows.step(live, distance=distance)
            for r, s in enumerate(scalars):
                if not stepped[r]:
                    continue
                why = f"case {r} at step {k}: {cases[r]}"
                if s.error is not None:
                    self.assertEqual(int(rows.error[r]) != 0, True, f"{why}: no error, the "
                                     f"scalar port raised {s.error!r}")
                    if TOLERANT:
                        self.assertTrue(subtest.same_message(rows.message(r), s.error, TOL),
                                        f"{why}: {rows.message(r)!r} against {s.error!r}")
                    elif EXACT:
                        self.assertEqual(rows.message(r), s.error, why)
                    else:
                        self.assertEqual(_numbers(rows.message(r)), _numbers(s.error), why)
                    live[r] = False
                    continue
                self.assertEqual(int(rows.error[r]), 0, f"{why}: {rows.message(r)}")
                st = s.f.status
                got = rows.status(r)
                for q in ("x", "y", "z", "yaw", "pitch", "speed", "accel", "time"):
                    self.assertTrue(_close(got[q], getattr(st, q)),
                                    f"{why}: {q} {got[q]!r} against {getattr(st, q)!r}")
                self.assertEqual(bool(rows.finished[r]), s.f.finished, why)
                self.assertEqual(bool(rows.done[r]), s.f.done, why)
                if s.f.done:
                    live[r] = False
        self.assertFalse(bool(rows.overflow), "a loop ran past its bound")
        return rows, scalars

    def test_k23s_car_and_walker(self):
        cases = fixture_cases()
        _, scalars = self.compare(cases, int(round(17.3 / DT)))
        self.assertTrue(all(s.f.done for s in scalars))

    @unittest.skipIf(ON_CI, GATE_ONLY)
    def test_bit_for_bit_on_glibcs_math(self):
        """The seeded random polylines, bit for bit, in a subprocess on glibc's math."""
        if EXACT:
            self.skipTest("this is that subprocess")
        lane = subtest.glibc_lane(self)
        r = subtest.run([f"{Path(__file__).stem}.BitForBitOnGlibcMath"], cwd=HERE,
                        timeout=1200, SCENSIM_FTT_EXACT="1", ATEN_CPU_CAPABILITY="default",
                        **lane)
        self.assertTrue(r.ok, r.output[-8000:])
        self.assertGreater(r.passed, 0, r.output[-8000:])

    def test_vertices_closer_than_a_step_are_passed_in_one(self):
        """Several vertices within one step's travel: makeUpdatedStatus discards each and
        recurses, all in the same step."""
        case = dict(kind="vehicle", pose=[0.0, 0.0, 0.0, 0.0], speed=10.0,
                    vertices=[[0.1 * j, 0.0, 0.0, None] for j in range(1, 9)]
                    + [[30.0, 0.0, 0.0, None]],
                    timing="relative", constraints=None, target_speed=10.0, start_time=0.0,
                    step_time=DT)
        _, scalars = self.compare([case], 200)
        self.assertTrue(scalars[0].f.done)

    def test_k23_on_town01s_lanelet_distance(self):
        """The host's lanelet distance (until its torch form): the rows step on it as the scalar
        port does."""
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        from scensim_batch import follow_trajectory as fta
        from scensim_batch import follow_trajectory_torch as ftt
        cases = fixture_cases()
        kinds = [c["kind"] for c in cases]
        self.compare(cases, int(round(17.3 / DT)),
                     distance=ftt.HostDistance([fta.lanelet_distance(world, k) for k in kinds]),
                     legs=lambda c: fta.lanelet_distance(world, c["kind"]))

    def test_k23_on_town01s_lanelet_distance_in_torch(self):
        """The lanelet distance's torch form (lanelet_distance_torch, its default last hypot, the
        scalar port's): the rows step on it as the scalar port does on its own."""
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        from scensim_batch import follow_trajectory as fta
        from scensim_batch import lanelet_distance_torch as ldt
        cases = fixture_cases()
        d = ldt.LaneletDistance(world, len(cases))
        for r, c in enumerate(cases):
            d.set(r, c["kind"])
        self.compare(cases, int(round(17.3 / DT)), distance=d,
                     legs=lambda c: fta.lanelet_distance(world, c["kind"]))


@unittest.skipUnless(EXACT, "run by test_bit_for_bit_on_glibcs_math, with "
                     "ATEN_CPU_CAPABILITY=default and SCENSIM_FTT_EXACT=1")
class BitForBitOnGlibcMath(TheTorchFormHoldsTheScalarPort):
    def test_torch_calls_glibcs_math(self):
        xs = [0.1 * k - 7.0 for k in range(140)]
        t = torch.tensor(xs, dtype=torch.float64)
        got = torch.cos(t).tolist() + torch.atan2(t, t.flip(0)).tolist()
        want = [math.cos(x) for x in xs] + [math.atan2(a, b) for a, b in zip(xs, xs[::-1])]
        if TOLERANT:
            self.assertLessEqual(max(subtest.ulps(a, b) for a, b in zip(got, want)),
                                 subtest.ISAAC["ulp"])
        else:
            self.assertEqual(got, want)

    def test_seeded_random_polylines(self):
        rng = random.Random(20261210)
        cases = [random_case(rng) for _ in range(100)]
        if TOLERANT:
            for r, why in ISAAC_FLIPS.items():
                with self.subTest(case=r):
                    self.skipTest(f"Isaac's Python: {why}")
            cases = [c for r, c in enumerate(cases) if r not in ISAAC_FLIPS]
        _, scalars = self.compare(cases, 300)
        errors = sum(s.error is not None for s in scalars)
        done = sum(s.f.done for s in scalars)
        # the draw covers both ends: completions and SSv2's errors
        self.assertGreater(errors, 10)
        self.assertGreater(done, 10)


if __name__ == "__main__":
    unittest.main()
