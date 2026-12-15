"""No host read between BatchRun's checks, on the CPU (092 K2.3): test_device.NoHostSync's twin
for hosts without a GPU (the gate's lanes). There torch's sync debug mode raises on a sync; here
`no_host_reads` makes every way a tensor reaches the host raise for the duration of a lazy step:
a tensor in an `if` (Tensor.__bool__), float(), int(), item(), tolist(), numpy(), cpu(),
nonzero() and a mask used as an index (both syncs on CUDA). Not a tensor used as a Python
sequence's index (`__index__`): replacing that changes how torch indexes with a tensor. A tensor
made from a host value (torch.tensor, torch.as_tensor and torch.asarray of anything but a
tensor, Tensor.new_tensor, a Python list as an index) raises too: on CUDA it is a copy to the
device, a sync as a read is (issue 283). On the CPU none of them is a sync, so one the CUDA run would pay is found here all
the same.

The run, on the sync-free engine (BatchRun(trajectories="torch_sync_free")): a
FollowTrajectoryAction on a default car (timed) and on a pedestrian (untimed) on a world
without lanelets (data/ft_straight.xosc), lazy (`sync_every` 16): every step between two
checks runs under the guard, from the first, the actions' start and their completion included,
and the run equals the same run stepped eagerly, bit for bit. A default car has one read of its
own, which the guard lets through and counts: SSv2's running distance, its planner looped until
every vehicle reached its target (npc.running_distance, batch-executor.md's 2.5 syncs a step
for cs2)."""
import contextlib
import os
import sys
import traceback
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

import subtest  # noqa: E402

try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
except ImportError:
    torch = None

XOSC = HERE / "data" / "ft_straight.xosc"
# The guard replaces Tensor methods, and CPython cannot fully undo a replaced slot (a
# Tensor.__getitem__ put back reads a tensor index as a sequence for the rest of the process),
# so the guarded tests run in a subprocess of their own (InASubprocess), with this set.
GUARDED = os.environ.get("SCENSIM_NO_HOST_READS") == "1"
# Gate-only (pr-workflow-and-github-issues.md, the lanes): the local gate runs it, GitHub's CI
# lanes (GITHUB_ACTIONS) skip it by this name, as they skip the Isaac-Python lane
ON_CI = os.environ.get("GITHUB_ACTIONS") == "true"
GATE_ONLY = "gate-only: the lazy sync-free run in a subprocess, over 3 min on CI's runner"
# the frame where both actions are done and the scenario still runs (it ends at 6 s; an ended
# slot's frames no longer show its entities)
LAST = int(round(5.7 / 0.05)) - 1
# the lanelet run's reads the guard lets through, none of them the trajectories' (part b): the
# default vehicles' running distance, and the truth playback's component, a numpy one (the CPU
# contract: host arrays each step, core.BatchRun._sensors)
LANELET_ALLOW = {"npc.py:running_distance", "core.py:_sensors"}
# its span: the actions start (on the device) and run (the executor's tests run them to the end)
K23_SPAN = 8.0


class HostRead(AssertionError):
    """A tensor's value read on the host, or a tensor made from a host value, inside
    `no_host_reads`."""


def _bool_index(idx):
    items = idx if isinstance(idx, tuple) else (idx,)
    return any(torch.is_tensor(i) and i.dtype == torch.bool for i in items)


def _list_index(idx):
    items = idx if isinstance(idx, tuple) else (idx,)
    return any(isinstance(i, list) for i in items)


def _allowed(allow):
    """Whether a frame of the calling stack is one of `allow` ("file.py:function")."""
    if not allow:
        return None
    for fr in traceback.extract_stack()[:-2]:
        where = f"{fr.filename.rsplit('/', 1)[-1]}:{fr.name}"
        if where in allow:
            return where
    return None


_GUARD = {"on": False, "allow": (), "allowed": None, "installed": False}


MADE = "a tensor made from a host value"


def _read(name, what="a host read"):
    """A host read (or `what`) of `name` under the guard: refused, or let through and counted."""
    if not _GUARD["on"]:
        return
    where = _allowed(_GUARD["allow"])
    if where is None:
        raise HostRead(f"{what}: {name}")
    allowed = _GUARD["allowed"]
    if allowed is not None:
        allowed[where] = allowed.get(where, 0) + 1


def _install():
    """Wrap every way a tensor reaches the host, once for the process (a replaced Tensor slot
    cannot be put back as it was); the wrappers read only while `no_host_reads` is entered."""
    if _GUARD["installed"]:
        return
    T = torch.Tensor

    def wrap(owner, name, label):
        orig = getattr(owner, name)

        def f(*a, **k):
            _read(label)
            return orig(*a, **k)
        setattr(owner, name, f)

    # not __index__: replacing it changes how torch's own indexing reads a tensor index
    for m in ("__bool__", "__float__", "__int__", "item", "tolist", "numpy", "cpu", "nonzero"):
        wrap(T, m, f"Tensor.{m}")
    for f in ("nonzero", "masked_select", "unique", "argwhere"):
        if hasattr(torch, f):
            wrap(torch, f, f"torch.{f}")

    def wrap_made(owner, name, label):
        orig = getattr(owner, name)

        def f(*a, **k):
            # a tensor given to as_tensor or asarray is on the device already
            if name in ("tensor", "new_tensor") or not (a and torch.is_tensor(a[0])):
                _read(label, MADE)
            return orig(*a, **k)
        setattr(owner, name, f)

    for f in ("tensor", "as_tensor", "asarray"):
        if hasattr(torch, f):               # torch 1.8 has no asarray
            wrap_made(torch, f, f"torch.{f}")
    wrap_made(T, "new_tensor", "Tensor.new_tensor")
    get, put = T.__getitem__, T.__setitem__

    # the slot wrapper called from Python reads a lone tensor index as a sequence: a tuple
    def getitem(self, idx):
        if _bool_index(idx):
            _read("a mask as an index")
        if _list_index(idx):
            _read("a list as an index", MADE)
        return get(self, idx if isinstance(idx, tuple) else (idx,))

    def setitem(self, idx, value):
        if _bool_index(idx):
            _read("a mask as an index")
        if _list_index(idx):
            _read("a list as an index", MADE)
        return put(self, idx if isinstance(idx, tuple) else (idx,), value)
    T.__getitem__, T.__setitem__ = getitem, setitem
    _GUARD["installed"] = True


@contextlib.contextmanager
def no_host_reads(allow=(), allowed=None):
    """Every host read of a tensor raises HostRead while inside, but those made under a frame
    of `allow` ("file.py:function": a read known and paid elsewhere), each counted into the
    dict `allowed`. Installs the wrappers for good on its first use: a guarded process only."""
    if not GUARDED:
        raise RuntimeError("no_host_reads replaces Tensor methods for the process: run it in "
                           "InASubprocess's subprocess (SCENSIM_NO_HOST_READS=1)")
    _install()
    _GUARD.update(on=True, allow=allow, allowed=allowed)
    try:
        yield
    finally:
        _GUARD.update(on=False, allow=(), allowed=None)


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
@unittest.skipIf(ON_CI, GATE_ONLY)
class InASubprocess(unittest.TestCase):
    def test_the_guarded_tests_pass(self):
        if GUARDED:
            self.skipTest("this is that subprocess")
        from test_follow_trajectory import town01_world
        r = subtest.run([Path(__file__).stem], cwd=HERE, timeout=1200,
                        SCENSIM_NO_HOST_READS="1")
        self.assertTrue(r.ok, r.output[-8000:])
        # (ran, skipped): this test skips there; the lanelet one too where Town01's map cannot
        # be exported (no python3 lanelet2: Isaac's Python, CI)
        self.assertEqual((r.ran, r.skipped), (5, 1 if town01_world()[0] is not None else 2),
                         r.output[-8000:])


@unittest.skipUnless(torch is not None and GUARDED, "run by InASubprocess")
class TheGuard(unittest.TestCase):
    def test_a_tensor_in_an_if_raises(self):
        t = torch.tensor([1.0, 2.0])
        with no_host_reads():
            with self.assertRaises(HostRead):
                if (t > 1.0).any():
                    pass
            for read in (lambda: float(t[0]), lambda: t.tolist(), lambda: t[t > 1.0],
                         lambda: t.nonzero(), lambda: int(t[0]), lambda: t.item()):
                with self.assertRaises(HostRead):
                    read()
            torch.where(t > 1.0, t, -t)        # tensor work is not a read
        self.assertTrue(bool((t > 1.0).any()))   # and the guard is gone after

    def test_a_tensor_made_from_a_host_value_raises(self):
        t = torch.tensor([1.0, 2.0])
        with no_host_reads():
            for make in (lambda: torch.tensor([1.0]), lambda: torch.as_tensor(0),
                         lambda: t.new_tensor([1.0]),
                         lambda: t[[0]], lambda: t.__setitem__([0], 0.0)):
                with self.assertRaises(HostRead):
                    make()
            torch.as_tensor(t, dtype=torch.float64)       # a tensor already: no copy from the host
            torch.full_like(t, 0.5), torch.zeros(2)       # a fill on the device
        torch.tensor([1.0])                               # and the guard is gone after


@unittest.skipUnless(torch is not None and GUARDED, "run by InASubprocess")
class AFollowTrajectoryRunReadsNothingBetweenChecks(unittest.TestCase):
    def run_steps(self, sync_every, guard, xosc=XOSC, allow=(), allowed=None):
        from scensim_batch import compile as C, core
        from test_core import DT, PointMass, StraightWorld, cmds
        from test_device import AccelX
        n = 2
        c = C.compile_scenario(xosc, [{}] * n, StraightWorld())
        comp = ecu_batch.load_batch(AccelX, {}, {}, list(range(n)), array_api="torch")
        run = core.BatchRun(c, StraightWorld(), PointMass(n), comp, sync_every=sync_every,
                            trajectories="torch_sync_free")
        run.route_length = 1000.0
        run.reset()
        cm = {f: torch.as_tensor(v) for f, v in cmds(n, 0.0).items()}
        frames, quiet = [], 0
        for _ in range(int(round(6.5 / DT))):
            lazy = run._lazy()
            with (no_host_reads(allow, allowed) if guard and lazy
                  else contextlib.nullcontext()):
                obs = run.step(cm, DT)
            quiet += lazy
            frames.append({k: obs[k].clone() for k in ("x", "y", "yaw", "v")})
        run._check()
        return c, run, frames, quiet

    def test_lazy_steps_read_nothing_and_equal_the_eager_run(self):
        allowed = {}
        c, lazy, lf, quiet = self.run_steps(16, guard=True, allow={"npc.py:running_distance"},
                                            allowed=allowed)
        _, eager, ef, _ = self.run_steps(1, guard=False)
        self.assertEqual(set(allowed), {"npc.py:running_distance"})
        self.assertGreater(quiet, 115)
        self.assertEqual(lazy.outcome(), ["success"] * 2)
        self.assertEqual(eager.outcome(), ["success"] * 2)
        for k, (a, b) in enumerate(zip(lf, ef)):
            for q in a:
                self.assertTrue(torch.equal(a[q], b[q]), (k, q))
        tracker, walker = c.index("tracker"), c.index("walker")
        tr = lazy.trajectories
        # both actions ran to completion: the car at its last vertex, the walker at its
        self.assertTrue(bool((tr.state[:, tracker] == tr.FINISHED).all()))
        self.assertTrue(bool((tr.state[:, walker] == tr.FINISHED).all()))
        self.assertLess(abs(float(lf[LAST]["x"][0, tracker]) - 75.0), 0.1)
        self.assertLess(abs(float(lf[LAST]["y"][0, walker]) + 10.5), 0.1)


@unittest.skipUnless(torch is not None and GUARDED, "run by InASubprocess")
class AFollowTrajectoryOnLaneletsReadsNothingBetweenChecks(unittest.TestCase):
    """k23_follow_trajectory on Town01 (part b): the actions' distances along the lanelets and
    their start on the device (lanelet_distance_torch), so a lazy step of the sync-free engine
    reads nothing of them; the reads it lets through are named (`allow`) and are none of the
    trajectories' (trajectories.py, follow_trajectory_torch.py, lanelet_distance_torch.py)."""

    def run_k23(self, sync_every, guard, allow=(), allowed=None):
        from scensim_batch import compile as C, core, playback
        from test_follow_trajectory import town01_world
        from test_follow_trajectory_executor import (CATALOGS, DT, EGO, START_FRAMES, XOSC as K23,
                                                     cmds)
        world, why = town01_world()
        if world is None:
            self.skipTest(why)
        n = 2
        c = C.compile_scenario(K23, [{}] * n, world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1] * n)
        run = core.BatchRun(c, world, playback.TruthPlayback([EGO], n=n), comp,
                            start_frames=START_FRAMES, step_time=DT, sync_every=sync_every,
                            trajectories="torch_sync_free")
        run.reset()
        frames, quiet = [], 0
        for _ in range(int(round(K23_SPAN / DT))):
            lazy = run._lazy()
            with (no_host_reads(allow, allowed) if guard and lazy
                  else contextlib.nullcontext()):
                obs = run.step(cmds(n), DT)
            quiet += lazy
            frames.append({k: obs[k].clone() for k in ("x", "y", "yaw", "v")})
        run._check()
        return c, run, frames, quiet

    def test_lazy_steps_read_nothing_of_the_trajectories_and_equal_the_eager_run(self):
        allowed = {}
        c, lazy, lf, quiet = self.run_k23(16, guard=True, allow=LANELET_ALLOW, allowed=allowed)
        _, eager, ef, _ = self.run_k23(1, guard=False)
        mine = {"trajectories.py", "follow_trajectory_torch.py", "lanelet_distance_torch.py"}
        self.assertFalse({w for w in allowed if w.split(":")[0] in mine}, allowed)
        self.assertGreater(quiet, 100)
        for k, (a, b) in enumerate(zip(lf, ef)):
            for q in a:
                self.assertTrue(torch.equal(a[q], b[q]), (k, q))
        tr = lazy.trajectories
        self.assertTrue(bool((tr.state != tr.NONE).any()))       # started on the device


if __name__ == "__main__":
    unittest.main()
