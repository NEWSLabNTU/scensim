"""Testing framework step 8, task 1 (docs/superpowers/plans/2026-12-02-testing-framework-step8.md;
docs/design/testing-framework.md section 2.5): the MAP-Elites failure archive and its bins' mass
under the base.

- A bin keeps its most critical run (the lowest score; a tie keeps the earlier). The first
  failure (score at most 0) in a bin is `new_failing_bin`, which the bandit's reward reads.
- An errored run, or a descriptor value outside its range, NaN or missing, enters no bin.
- One system under test per archive (UC4): a run of another is refused by the key that differs.
- Bins are ranked by the base's mass of them over the parameter descriptors, drawn from the base
  with no runs; an archive of behaviour descriptors only is not ranked. A bin's mass, unlike a
  point's density, does not depend on the parameterisation."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _files import Dir  # noqa: E402
from scensim_sampler import Sampler  # noqa: E402
from scensim_sampler.archive import (  # noqa: E402
    Archive, ArchiveError, Descriptor, bin_masses, load, save)

HEADER = "model: 1\nheader: {name: m, dataset: d, version: '1', licence: CC-BY-4.0}\n"
SYSTEM = {"pilot": "simple", "car": "a" * 64, "world": "w", "simulator": "batch",
          "scensim": "x"}


def phi(x):
    return 0.5 * (1 + math.erf(x / math.sqrt(2)))


def run(rid, values, score, error=False, system=SYSTEM):
    return {"record_id": rid, "values": values, "score": score, "error": error,
            "system": system, "run": f"run-{rid}"}


def two(kinds=("parameter", "parameter")):
    return (Descriptor("speed", kinds[0], -2.0, 2.0, 4, "speed"),
            Descriptor("gap", kinds[1], -2.0, 2.0, 4, "gap"))


def delay(extra=("never",)):
    """speed (parameter) x delay (behaviour, 4 numeric bins on [0, 2] and named extra ones)."""
    return (Descriptor("speed", "parameter", -2.0, 2.0, 4, "speed"),
            Descriptor("delay", "behaviour", 0.0, 2.0, 4, "brake_onset_delay", extra=extra))


class ANamedExtraBin(unittest.TestCase):
    """Issue 257: a behaviour descriptor may declare named extra bins beyond its range
    (`extra: [never]`), indexed after the numeric ones. A run that never brakes is a value of
    its own, "never", so a failure that never brakes is an elite, not lost in `outside`."""

    def test_a_never_braking_failure_is_an_elite_in_the_never_bin(self):
        a = Archive(delay(), SYSTEM, "under_test")
        self.assertEqual(a.insert(run("n", {"speed": 0.1, "delay": "never"}, -1.0)),
                         "new_failing_bin")
        (e,) = a.elites()
        self.assertEqual((e["bin"], e["elite"]["record_id"]), ((2, 4), "n"))
        self.assertEqual((a.outside, a.overflow), ([], []))

    def test_the_extra_bins_come_after_the_numeric_ones_in_their_order(self):
        d = Descriptor("delay", "behaviour", 0.0, 2.0, 4, "brake_onset_delay",
                       extra=("never", "late"))
        self.assertEqual([d.index(v) for v in (0.0, 2.0, "never", "late")], [0, 3, 4, 5])

    def test_a_name_not_declared_and_null_stay_outside(self):
        a = Archive(delay(), SYSTEM, "under_test")
        self.assertEqual(a.insert(run("x", {"speed": 0.1, "delay": "late"}, -1.0)), "outside")
        self.assertEqual(a.insert(run("u", {"speed": 0.1, "delay": None}, -1.0)), "outside")
        self.assertEqual(Archive(delay(extra=()), SYSTEM, "under_test").insert(
            run("n", {"speed": 0.1, "delay": "never"}, -1.0)), "outside")

    def test_a_failure_never_braking_and_off_the_grid_elsewhere_overflows(self):
        """The overflow counting: a declared name is a value in the grid's terms, so a failure
        at speed 5 (outside the range) that never braked is a mode the grid did not foresee."""
        a = Archive(delay(), SYSTEM, "under_test")
        self.assertEqual(a.insert(run("o", {"speed": 5.0, "delay": "never"}, -1.0)), "overflow")
        self.assertEqual(a.insert(run("p", {"speed": 5.0, "delay": "late"}, -1.0)), "outside")
        self.assertEqual([o["record_id"] for o in a.overflow], ["o"])

    def test_extra_bins_are_for_behaviour_descriptors_and_named_once(self):
        for bad in (dict(kind="parameter"), dict(extra=("never", "never")), dict(extra=("",)),
                    dict(extra=(1,))):
            kw = dict(name="delay", kind="behaviour", low=0.0, high=2.0, bins=4,
                      source="brake_onset_delay", extra=("never",))
            kw.update(bad)
            with self.assertRaises(ArchiveError, msg=bad):
                Descriptor(**kw)

    def test_round_trip_keeps_the_extra_bin(self):
        a = Archive(delay(), SYSTEM, "under_test")
        a.insert(run("n", {"speed": 0.1, "delay": "never"}, -1.0))
        with tempfile.TemporaryDirectory() as d:
            save(a, Path(d) / "a.json")
            b = load(Path(d) / "a.json")
        self.assertEqual(b.descriptors, a.descriptors)
        self.assertEqual(b.elites(), a.elites())

    def test_ranked_over_the_parameter_part(self):
        a = Archive(delay(), SYSTEM, "under_test")
        a.insert(run("n", {"speed": 0.1, "delay": "never"}, -1.0))
        (r,) = a.ranked({(2,): {"mass": 0.25, "se": 0.01}})
        self.assertEqual((r["bin"], r["mass"]), ((2, 4), 0.25))


class Bins(unittest.TestCase):
    def test_lowest_score_kept(self):
        a = Archive(two(), SYSTEM, "under_test")
        v = {"speed": 0.1, "gap": 0.2}
        self.assertEqual(a.insert(run("a", v, 0.5)), "elite")
        self.assertEqual(a.insert(run("b", v, -0.2)), "new_failing_bin")
        self.assertEqual(a.insert(run("c", v, 0.1)), "kept")
        self.assertEqual(a.insert(run("d", v, -0.2)), "kept")      # a tie keeps the earlier
        self.assertEqual(a.insert(run("e", v, -0.5)), "elite")     # a failing bin improved
        (e,) = a.elites()
        self.assertEqual((e["elite"]["record_id"], e["runs"]), ("e", 5))

    def test_bin_edges(self):
        a = Archive(two(), SYSTEM, "under_test")
        self.assertEqual(a.bin_of({"speed": -2.0, "gap": 2.0}), (0, 3))   # the top edge is in
        self.assertEqual(a.bin_of({"speed": -1.0, "gap": 0.999}), (1, 2))
        self.assertIsNone(a.bin_of({"speed": 2.0001, "gap": 0.0}))

    def test_errored_and_nan_go_outside(self):
        a = Archive(two(), SYSTEM, "under_test")
        self.assertEqual(a.insert(run("e", {"speed": 0.0, "gap": 0.0}, None, error=True)),
                         "error")
        self.assertEqual(a.insert(run("n", {"speed": math.nan, "gap": 0.0}, -1.0)), "outside")
        # a failure at numbers outside the range overflows (133's call), and is outside too
        self.assertEqual(a.insert(run("o", {"speed": 5.0, "gap": 0.0}, -1.0)), "overflow")
        self.assertEqual(a.insert(run("m", {"speed": 0.0}, -1.0)), "outside")
        self.assertEqual(a.elites(), [])
        self.assertEqual((a.errors, [o["record_id"] for o in a.outside]), (1, ["n", "o", "m"]))

    def test_a_failure_outside_the_grid_overflows(self):
        """133's call on 139's review: a failure whose values are numbers outside the bins is a
        mode the grid did not foresee: `overflow`, kept in the archive's overflow list (the
        explore's report then says the grid is too small). A pass outside, and any run with a
        NaN or missing value, is `outside` only."""
        a = Archive(two(), SYSTEM, "under_test")
        self.assertEqual(a.insert(run("f", {"speed": 5.0, "gap": 0.0}, -1.0)), "overflow")
        self.assertEqual(a.insert(run("p", {"speed": 5.0, "gap": 0.0}, 1.0)), "outside")
        self.assertEqual(a.insert(run("n", {"speed": math.nan, "gap": 0.0}, -1.0)), "outside")
        self.assertEqual(a.insert(run("m", {"speed": 0.0}, -1.0)), "outside")
        self.assertEqual([o["record_id"] for o in a.overflow], ["f"])
        self.assertEqual([o["record_id"] for o in a.outside], ["f", "p", "n", "m"])

    def test_other_system_refused(self):
        a = Archive(two(), SYSTEM, "under_test")
        with self.assertRaisesRegex(ArchiveError, r"\bcar\b"):
            a.insert(run("x", {"speed": 0.0, "gap": 0.0}, 1.0, system=dict(SYSTEM, car="b" * 64)))

    def test_descriptor_refused(self):
        for bad in (dict(kind="other"), dict(low=1.0, high=1.0), dict(bins=0)):
            kw = dict(name="speed", kind="parameter", low=-2.0, high=2.0, bins=4, source="speed")
            kw.update(bad)
            with self.assertRaises(ArchiveError):
                Descriptor(**kw)

    def test_round_trip(self):
        a = Archive(two(("parameter", "behaviour")), SYSTEM, "surrogate")
        a.insert(run("a", {"speed": 0.1, "gap": 0.2}, -0.3))
        a.insert(run("b", {"speed": 1.5, "gap": -1.0}, 0.7))
        a.insert(run("c", {"speed": 9.0, "gap": 0.0}, 0.7))
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "archive.json"
            save(a, p)
            b = load(p)
        self.assertEqual((b.descriptors, b.system, b.pilot), (a.descriptors, a.system, a.pilot))
        self.assertEqual((b.elites(), b.outside, b.errors, b.overflow),
                         (a.elites(), a.outside, a.errors, a.overflow))


class Masses(unittest.TestCase):
    def setUp(self):
        self.d = Dir(cells="surface")

    def tearDown(self):
        self.d.close()

    def sampler(self, variables, derived=""):
        self.d.write("m.yaml", HEADER + "variables:\n" + variables
                     + (f"derived: {{{derived}}}\n" if derived else ""))
        return Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml")

    def test_behaviour_only_archive_not_ranked(self):
        a = Archive((Descriptor("delay", "behaviour", 0.0, 2.0, 4, "brake_onset_delay"),),
                    SYSTEM, "under_test")
        a.insert(run("a", {"delay": 0.5}, -1.0))
        with self.assertRaisesRegex(ArchiveError, "behaviour"):
            a.ranked({})

    def test_mass_invariant_under_reparameterisation(self):
        s = self.sampler("  - {name: gap, lognormal: {mean: 3.0, sd: 1.0}}\n"
                         "  - {name: speed, normal: {mean: 0, sd: 1}}\n",
                         derived="lgap: 'log(gap)'")
        for lo, hi in ((1.0, 2.0), (2.0, 3.0), (3.0, 6.0)):
            on_x = bin_masses(s, (Descriptor("g", "parameter", lo, hi, 1, "gap"),),
                              draws=4000, seed=3)
            on_log = bin_masses(s, (Descriptor("g", "parameter", math.log(lo), math.log(hi), 1,
                                               "lgap"),), draws=4000, seed=3)
            self.assertAlmostEqual(on_x[(0,)]["mass"], on_log[(0,)]["mass"], places=12)

    def test_masses_from_a_proposal_refused(self):
        s = self.sampler("  - {name: speed, normal: {mean: 0, sd: 1}}\n")
        self.d.write("q.yaml", "proposal: 1\nname: q\nbase: m.yaml\nvariables:\n"
                               "  - {name: speed, normal: {mean: 1, sd: 1}}\n")
        q = Sampler.from_file(self.d.path / "s.xosc", model=self.d.path / "m.yaml",
                              proposal=self.d.path / "q.yaml")
        with self.assertRaisesRegex(ArchiveError, "base"):
            bin_masses(q, (Descriptor("speed", "parameter", -2.0, 2.0, 4, "speed"),), draws=100)
        self.assertTrue(bin_masses(s, (Descriptor("speed", "parameter", -2.0, 2.0, 4, "speed"),),
                                   draws=100))


class Acceptance(unittest.TestCase):
    """Step 8 task 1's acceptance: a synthetic score over two normal variables, no simulator."""

    def test_archive_acceptance(self):
        d = Dir(cells="surface")
        try:
            d.write("m.yaml", HEADER + "variables:\n  - {name: speed, normal: {mean: 0, sd: 1}}\n"
                                       "  - {name: gap, normal: {mean: 0, sd: 1}}\n")
            s = Sampler.from_file(d.path / "s.xosc", model=d.path / "m.yaml")
            desc = (Descriptor("speed", "parameter", -2.5, 2.5, 5, "speed"),
                    Descriptor("gap", "parameter", -2.5, 2.5, 5, "gap"))
            a = Archive(desc, SYSTEM, "surrogate")
            seen = {}
            for r in s.draw(n=2000, seed=0).records:
                v = r["values"]
                score = 1.5 - v["speed"] + 0.5 * v["gap"]       # fails where speed is high
                a.insert(run(r["id"], dict(v), score))
                b = a.bin_of(v)
                if b is not None:
                    seen.setdefault(b, []).append(score)
            for e in a.elites():
                self.assertEqual(e["elite"]["score"], min(seen[e["bin"]]))
                self.assertEqual(e["runs"], len(seen[e["bin"]]))
            self.assertTrue(any(e["elite"]["score"] <= 0 for e in a.elites()))

            m = bin_masses(s, desc, draws=20000, seed=1)
            total = sum(x["mass"] for k, x in m.items() if k != "outside") + m["outside"]["mass"]
            self.assertAlmostEqual(total, 1.0, places=12)
            edges = np.linspace(-2.5, 2.5, 6)
            for i in range(5):
                for j in range(5):
                    want = ((phi(edges[i + 1]) - phi(edges[i]))
                            * (phi(edges[j + 1]) - phi(edges[j])))
                    got = m.get((i, j), {"mass": 0.0, "se": math.sqrt(want * (1 - want) / 20000)})
                    se = math.sqrt(want * (1 - want) / 20000)
                    self.assertLess(abs(got["mass"] - want), 3 * se + 1e-12, (i, j))
            ranked = a.ranked(m)
            masses = [r["mass"] for r in ranked]
            self.assertEqual(masses, sorted(masses, reverse=True))
        finally:
            d.close()


if __name__ == "__main__":
    unittest.main()
