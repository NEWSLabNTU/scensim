"""Issue 168: a search's own sums do not depend on the host's BLAS, and a search records the host's
BLAS fingerprint and warns when a later step runs on another.

K11e's g1 sd was 1.2082754427139257 on 241 and 1.208275442713926 on 118: refit's weighted
variance went through np.dot, whose summation order is the BLAS library's and the kernel's
(NAS testing-framework/118/ulp-g1/FINDINGS.md). The search's sums (refit's weighted mean and
variance, the plain estimate) are math.fsum now, correctly rounded on any host and library."""
import json
import math
import os
import subprocess
import sys
import unittest
import warnings
from pathlib import Path
from unittest import mock

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from _files import Dir  # noqa: E402
from scensim_sampler import record as R, search as S  # noqa: E402
from test_search import TAIL_MODEL, records, run, spec, tail_score  # noqa: E402

ALPHA = S.ALPHA


def data(seed, n=100):
    rng = np.random.default_rng(seed)
    lw = rng.normal(0.0, 0.5, n)
    x = rng.normal(8.3, 1.26, n)
    return lw, x


def exact_refit(lw, x, th):
    """refit's weighted mean and sd as math.fsum makes them: what every host must give."""
    top = max(lw)
    w = [math.exp(v - top) for v in lw]
    s = math.fsum(w)
    w = [v / s for v in w]
    m = math.fsum(wi * xi for wi, xi in zip(w, x))
    var = math.fsum(wi * (xi - m) ** 2 for wi, xi in zip(w, x))
    sd = math.sqrt(max(var, 0.0))
    return ALPHA * m + (1 - ALPHA) * th["mean"], max(ALPHA * sd + (1 - ALPHA) * th["sd"],
                                                    S.SD_FLOOR * th["sd"])


TH = {"kind": "normal", "mean": 8.3, "sd": 1.2649110640673518, "range": [1.0, 16.68]}


def refit_of(lw, x):
    lw = [float(v) for v in lw]
    top = max(lw)
    w = [math.exp(v - top) for v in lw]
    out = S.refit({"v": TH}, {"v": TH}, [{"v": float(xi)} for xi in x], w)["v"]
    return out["mean"], out["sd"]


def reversed_dot(a, b):
    """A BLAS with another summation order: the products added last to first."""
    acc = 0.0
    for ai, bi in zip(reversed(np.asarray(a, dtype=float).ravel().tolist()),
                      reversed(np.asarray(b, dtype=float).ravel().tolist())):
        acc += ai * bi
    return acc


class Refit(unittest.TestCase):
    def test_refit_is_the_correctly_rounded_sum_in_every_seed(self):
        bites = 0
        for seed in range(30):
            lw, x = data(seed)
            got = refit_of(lw, x)
            self.assertEqual(got, exact_refit(lw.tolist(), x.tolist(), TH), seed)
            w = np.exp(lw - lw.max()); w = w / w.sum()
            m = float(np.dot(w, x))
            bites += float(np.dot(w, (x - m) ** 2)) != math.fsum(
                wi * (xi - m) ** 2 for wi, xi in zip(w.tolist(), x.tolist()))
        self.assertGreater(bites, 0, "no seed where the BLAS sum differs: the test does not bite")

    def test_another_blas_summation_order_gives_the_same_refit(self):
        for seed in range(30):
            lw, x = data(seed)
            plain = refit_of(lw, x)
            with mock.patch.object(S.np, "dot", reversed_dot):
                other = refit_of(lw, x)
            self.assertEqual(plain, other, seed)

    def test_k11e_g1_on_any_host(self):
        """K11e's g0 elite gave 241 1.2082754427139257 (OpenBLAS, Prescott) and 118
        1.208275442713926 (reference BLAS). Neither is the reference: with every sum correctly
        rounded (the weights' total too, which moves the mean by an ulp to 0x1.027db57d98a46p+3)
        the sd is 1.208275442713926, on any host and under any summation order."""
        fx = json.loads((HERE / "data" / "k11e_g0_elite.json").read_text())
        lw, x = fx["log_weight"], fx["ego_speed"]
        got = refit_of(lw, x)
        with mock.patch.object(S.np, "dot", reversed_dot):
            self.assertEqual(refit_of(lw, x), got)
        self.assertEqual(got, exact_refit(lw, x, TH))
        self.assertEqual(got, (8.144491731370577, 1.208275442713926))


class PlainEstimate(unittest.TestCase):
    def test_the_estimate_is_the_correctly_rounded_sums(self):
        for seed in range(10):
            rng = np.random.default_rng(100 + seed)
            lw = rng.normal(-0.5, 1.0, 1000).tolist()
            failed = (rng.random(1000) < 0.05).tolist()
            e = S.plain_estimate(lw, 0.9997, failed, 0.0, cap=10.0)
            w = [math.exp(v) * 0.9997 for v in lw]
            wf = [wi if f else 0.0 for wi, f in zip(w, failed)]
            n, k = len(w), sum(failed)
            p = math.fsum(wf) / n
            self.assertEqual(e["p"], p)
            self.assertEqual(e["n_eff"], math.fsum(w) ** 2 / math.fsum(v * v for v in w))
            self.assertEqual(e["failure_mean_weight"], math.fsum(wf) / k)
            se0 = math.sqrt(math.fsum((v - p) ** 2 for v in wf) / (n - 1)) / math.sqrt(n)
            self.assertEqual(e["se"], se0)

    def test_another_blas_or_numpy_sum_gives_the_same_estimate(self):
        rng = np.random.default_rng(7)
        lw = rng.normal(-0.5, 1.0, 1000).tolist()
        failed = (rng.random(1000) < 0.05).tolist()
        plain = S.plain_estimate(lw, 1.0, failed, 0.0, cap=10.0)
        with mock.patch.object(S.np, "dot", reversed_dot):
            other = S.plain_estimate(lw, 1.0, failed, 0.0, cap=10.0)
        self.assertEqual(plain, other)


def _openblas():
    np.dot(np.ones(4), np.ones(4))
    return any("openblas" in os.path.basename(line.split()[-1])
               for line in open("/proc/self/maps") if len(line.split()) >= 6)


def _cores():
    """The OpenBLAS kernels this CPU can run: forcing one it cannot (SkylakeX without
    AVX-512) dies on an illegal instruction."""
    flags = set()
    for line in open("/proc/cpuinfo"):
        if line.startswith("flags"):
            flags = set(line.split(":", 1)[1].split())
            break
    cores = ["Prescott"]
    if "avx" in flags:
        cores.append("Sandybridge")
    if {"avx2", "fma"} <= flags:
        cores.append("Haswell")
    if {"avx512f", "avx512dq", "avx512bw", "avx512vl"} <= flags:
        cores.append("SkylakeX")
    return cores


# Runs where numpy uses OpenBLAS: CI's image (Ubuntu's OpenBLAS 0.3.20, its python3-numpy), and
# 241. It skips on 118, whose numpy uses the reference BLAS (the fake dot above stands in).
@unittest.skipUnless(_openblas(), "numpy here does not use OpenBLAS: OPENBLAS_CORETYPE "
                                  "changes nothing (the fake dot above stands in)")
class CoreTypes(unittest.TestCase):
    def test_every_openblas_kernel_gives_the_same_refit(self):
        code = ("import json,sys; sys.path.insert(0, %r); sys.path.insert(0, %r);"
                "import test_search_fsum as T; from scensim_sampler import fingerprint as F;"
                "print(json.dumps([F.blas()['openblas_core'], [T.refit_of(*T.data(s)) "
                "for s in range(10)], [T.np.dot(*T.data(s)) for s in range(10)]]))"
                % (str(HERE.parent), str(HERE)))
        got = {}
        for core in _cores():
            env = dict(os.environ, OPENBLAS_CORETYPE=core, OPENBLAS_NUM_THREADS="1")
            out = subprocess.run([sys.executable, "-c", code], env=env, check=True,
                                 capture_output=True, text=True).stdout
            got[core] = json.loads(out)
        print(f"\nissue 168: OpenBLAS kernels {[g[0] for g in got.values()]} ran", file=sys.stderr)
        self.assertGreaterEqual(len(got), 2, got)
        refits = {json.dumps(g[1]) for g in got.values()}
        self.assertEqual(len(refits), 1, got)


class Fingerprint(unittest.TestCase):
    def test_the_fingerprint_names_the_blas_numpy_and_cpu(self):
        from scensim_sampler import fingerprint as F
        fp = F.blas()
        for k in ("library", "kind", "openblas_core", "openblas_threads", "numpy", "cpu",
                  "cpu_flags"):
            self.assertIn(k, fp)
        self.assertEqual(fp["numpy"], np.__version__)
        self.assertIsInstance(F.text(fp), str)

    def test_a_search_records_it_in_its_state_and_its_records(self):
        from scensim_sampler import fingerprint as F
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(1, n=100), tail_score, until_done=False)
        self.assertEqual(st["fingerprint"], F.blas())
        r = records(out / "g0.jsonl")[0]
        self.assertEqual(r["sampler"]["env"]["blas"], F.text(F.blas()))
        self.assertEqual(R.check(r), [])
        d.close()

    def test_a_record_without_it_still_checks(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(1, n=20), tail_score, until_done=False)
        r = records(out / "g0.jsonl")[0]
        r["sampler"]["env"].pop("blas")
        self.assertEqual(R.check(r), [])
        d.close()

    def test_a_step_on_another_host_warns_and_says_so(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        out, st = run(d, spec(1, n=200), tail_score, until_done=False)
        sp = json.loads((out / S.STATE).read_text())
        # values no real host has, so that both differ on every host (CI's runner is Haswell)
        sp["fingerprint"] = dict(sp["fingerprint"], library="/elsewhere/libnot-a-blas.so",
                                 openblas_core="not-a-core")
        (out / S.STATE).write_text(json.dumps(sp))
        g = st["generations"][-1]
        o = out / "g1.out"
        o.write_text("".join(json.dumps({"record": r["id"], "outcome": {"score": tail_score(r)}})
                             + "\n" for r in records(out / g["records"])))
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            st = S.next_step(out, o)
            rep = S.report(out)
        d.close()
        msgs = [str(c.message) for c in caught if issubclass(c.category, S.FingerprintWarning)]
        self.assertTrue(any("library" in m and "openblas_core" in m for m in msgs), msgs)
        self.assertEqual(st["generations"][1]["fingerprint_differs"],
                         ["library", "openblas_core"])
        self.assertEqual(rep["fingerprint_differs"], ["library", "openblas_core"])

    def test_the_same_host_does_not_warn(self):
        d = Dir()
        d.write("m.yaml", TAIL_MODEL)
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            out, st = run(d, spec(1, n=200), tail_score)
            rep = S.report(out)
        d.close()
        self.assertFalse([c for c in caught if issubclass(c.category, S.FingerprintWarning)])
        self.assertEqual(rep["fingerprint_differs"], [])


if __name__ == "__main__":
    unittest.main()
