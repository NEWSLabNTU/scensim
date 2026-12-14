"""Tests in a subprocess under unittest, for the tests that need a fresh interpreter (an
environment variable torch reads when it loads, a guard installed before import).

unittest, not pytest (issue 288): scripts/isaac_lane.sh runs this suite under unittest in Isaac's
Python, where pytest may be absent (newslab-server243) or, present, autoload launch_testing's
pytest11 entry point from isaacsim.ros2.core's rclpy, which imports lark and exits 3 where lark
is absent (newslab-server118). unittest loads no plugin and is always there."""
import os
import re
import subprocess
import sys
from dataclasses import dataclass


@dataclass
class Result:
    """A subprocess's exit code, its output (stdout, then stderr, where unittest writes) and
    unittest's tally: tests ran, tests skipped, and whether it ended in OK."""
    returncode: int
    output: str
    ran: int
    skipped: int
    ok: bool

    @property
    def passed(self):
        return self.ran - self.skipped if self.ok else 0


def argv(targets):
    """`python -m unittest -v <targets>`, each a module or Module.Class."""
    return [sys.executable, "-m", "unittest", "-v", *targets]


def _own(p):
    """Whether `p` is the interpreter's own (its standard library, its site-packages), which a
    child finds without PYTHONPATH."""
    prefixes = {os.path.realpath(x) for x in (sys.prefix, sys.base_prefix, sys.exec_prefix,
                                              sys.base_exec_prefix)}
    r = os.path.realpath(p)
    return any(r == q or r.startswith(q.rstrip(os.sep) + os.sep) for q in prefixes)


def env(**extra):
    """This process's environment, plus `extra`, with this process's sys.path entries outside
    the interpreter's own ahead of PYTHONPATH: the suite's modules put src/scensim and
    src/scensim_sampler on sys.path when they load, which under `unittest discover` (the
    Isaac-Python lane) holds for the whole process and would not for the child."""
    e = dict(os.environ, **extra)
    given = [p for p in e.get("PYTHONPATH", "").split(os.pathsep) if p]
    path = []
    for p in sys.path + given:
        if p and p not in path and (p in given or not _own(p)):
            path.append(p)
    e["PYTHONPATH"] = os.pathsep.join(path)
    return e


def run(targets, cwd, timeout, **extra):
    """unittest on `targets` in `cwd`, with env(**extra); its Result."""
    p = subprocess.run(argv(targets), env=env(**extra), cwd=str(cwd), capture_output=True,
                       text=True, timeout=timeout)
    out = p.stdout + p.stderr
    ran = re.search(r"^Ran (\d+) tests? in ", out, re.M)
    end = re.search(r"^(OK|FAILED)(?: \((.*)\))?\s*\Z", out, re.M)
    skipped = re.search(r"\bskipped=(\d+)", end.group(2) or "") if end else None
    return Result(returncode=p.returncode, output=out, ran=int(ran.group(1)) if ran else 0,
                  skipped=int(skipped.group(1)) if skipped else 0,
                  ok=p.returncode == 0 and end is not None and end.group(1) == "OK")


def in_isaacs_python(environ=None):
    """Whether this interpreter is Isaac's (the Isaac-Python lane, scripts/isaac_lane.sh): its
    prefix is under ISAAC_ROOT. ISAAC_ROOT alone is not enough: a gate passes it to every lane."""
    root = (os.environ if environ is None else environ).get("ISAAC_ROOT")
    if not root:
        return False
    r, p = os.path.realpath(root), os.path.realpath(sys.prefix)
    return p == r or p.startswith(r.rstrip(os.sep) + os.sep)


_PROBE = r"""
import ctypes, json, math, random, struct, sys, torch
n = int(sys.argv[1])
lm = ctypes.CDLL("libm.so.6")
lm.hypot.restype = ctypes.c_double
lm.hypot.argtypes = [ctypes.c_double, ctypes.c_double]
rng = random.Random(20261213)
xs = [rng.uniform(-300.0, 300.0) for _ in range(n)]
ys = [rng.uniform(-300.0, 300.0) for _ in range(n)]
t, u = torch.tensor(xs, dtype=torch.float64), torch.tensor(ys, dtype=torch.float64)
pairs = {"cos": (torch.cos(t), [math.cos(x) for x in xs]),
         "sin": (torch.sin(t), [math.sin(x) for x in xs]),
         "atan2": (torch.atan2(t, u), [math.atan2(a, b) for a, b in zip(xs, ys)]),
         "hypot": (torch.hypot(t, u), [lm.hypot(a, b) for a, b in zip(xs, ys)])}
def ordered(x):
    i = struct.unpack("<q", struct.pack("<d", x))[0]
    return i if i >= 0 else -(i & 0x7FFFFFFFFFFFFFFF)
print(json.dumps({"torch": torch.__version__, "n": n,
                  "differ": {k: sum(a != b for a, b in zip(v.tolist(), ref))
                             for k, (v, ref) in pairs.items()},
                  "max_ulp": {k: max(abs(ordered(a) - ordered(b))
                                     for a, b in zip(v.tolist(), ref))
                              for k, (v, ref) in pairs.items()}}))
"""
_measured = {}


def glibc_mismatch(n=200000):
    """torch's default-capability cos, sin, atan2 and hypot against glibc's (math's, and
    hypot through ctypes, as the scalar port calls them) over a seeded draw of n, in a child
    with ATEN_CPU_CAPABILITY=default: {"torch": version, "n": n, "differ": {op: count},
    "max_ulp": {op: ulp}}."""
    if n not in _measured:
        import json
        p = subprocess.run([sys.executable, "-c", _PROBE, str(n)], capture_output=True,
                           text=True, timeout=600, env=env(ATEN_CPU_CAPABILITY="default"))
        if p.returncode != 0:
            raise RuntimeError(f"the glibc probe failed: {p.stderr[-2000:]}")
        _measured[n] = json.loads(p.stdout.strip().splitlines()[-1])
    return _measured[n]


# The tolerance of the user's ruling of 2026-12-14 (issue 290) for Isaac's torch on the CPU,
# measured that day (torch 2.11.0+cu128, ATEN_CPU_CAPABILITY=default): the ops within 1 ulp of
# glibc's (measured 1), the lanelet distance 1e-12 (measured 2.5e-14), the trajectories 1e-8
# (measured 2.7e-9), relative with a floor at 1; their outcomes, steps and NaN patterns exact.
# CUDA is not covered: its tolerance is set when someone measures it on a GPU.
ISAAC = {"ulp": 1, "lanelet": 1e-12, "trajectory": 1e-8}
TOLERANCE_ENV = "SCENSIM_GLIBC_TOLERANCE"


def glibc_lane(test, probe=glibc_mismatch, isaac=None):
    """The bit-for-bit subprocess's extra environment. Anywhere but Isaac's Python, or where
    torch's default-capability math is glibc's, none: the run is strict, so a mismatch fails it
    (the system lane keeps proving exactness). In Isaac's Python with a measured mismatch
    within ISAAC["ulp"], TOLERANCE_ENV, under which the run compares by ISAAC (issue 290); a
    larger one fails `test` with the numbers."""
    if not (in_isaacs_python() if isaac is None else isaac):
        return {}
    m = probe()
    if not any(m["differ"].values()):
        return {}
    worse = [f"{k} differs from glibc's by up to {u} ulp" for k, u in m["max_ulp"].items()
             if u > ISAAC["ulp"]]
    if worse:
        test.fail(f"Isaac's Python: torch {m['torch']}'s default-capability "
                  + ", ".join(worse) + f" (issue 290 tolerates {ISAAC['ulp']})")
    return {TOLERANCE_ENV: "isaac"}


def tolerant(environ=None):
    """Whether this process compares by ISAAC: a subprocess glibc_lane asked for."""
    return (os.environ if environ is None else environ).get(TOLERANCE_ENV) == "isaac"


def _ordered(x):
    import struct
    i = struct.unpack("<q", struct.pack("<d", x))[0]
    return i if i >= 0 else -(i & 0x7FFFFFFFFFFFFFFF)


def ulps(a, b):
    """The doubles between a and b (0 for equal values, both zeros, both NaN)."""
    import math
    if a == b or (math.isnan(a) and math.isnan(b)):
        return 0
    return abs(_ordered(a) - _ordered(b))


def close(a, b, rel):
    """|a - b| <= rel * max(1, |a|, |b|), NaN only with NaN."""
    import math
    if math.isnan(a) or math.isnan(b):
        return math.isnan(a) and math.isnan(b)
    return abs(a - b) <= rel * max(1.0, abs(a), abs(b))


_NUMBER = re.compile(r"-?\d+\.\d+(?:e[-+]?\d+)?|-?\d+e[-+]?\d+")


def same_message(a, b, rel):
    """Two messages with the same text around their numbers and each pair of numbers close."""
    if _NUMBER.sub("#", a) != _NUMBER.sub("#", b):
        return False
    return all(close(float(x), float(y), rel)
               for x, y in zip(_NUMBER.findall(a), _NUMBER.findall(b)))
