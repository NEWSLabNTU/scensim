"""094 P2's start pool (scensim_batch.start_pool): real sample records, compiled to the ego's
Init, taken one per reset, never one used before; a dry pool waits and counts it; a storyboard
that reads a sampled parameter is refused."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
REPO = HERE.parents[2]
# the MuSHR drift project's files the tests read (#131: the project left for its own repository)
DRIFT = HERE / "data" / "mushr_drift" / "scenarios" / "mushr_drift_dist.xosc"
CATALOGS = {"vehicles": str(REPO / "src" / "sim_vehicle_spec" / "catalogs" / "vehicles.xosc")}
CASES = HERE.parents[1] / "scensim_sampler" / "examples" / "cases"

try:
    import torch
    from scensim_batch import start_pool as SP
    from test_core import StraightWorld
except ImportError:      # no torch
    torch = None


@unittest.skipIf(torch is None, "no torch")
class StartPoolTest(unittest.TestCase):
    def pool(self, **kw):
        return SP.StartPool(DRIFT, StraightWorld(), seed=7, chunk=kw.pop("chunk", 40),
                            catalogs=CATALOGS,
                            background=kw.pop("background", False), **kw)

    def test_rows_are_records_never_reused(self):
        p = self.pool()
        seen = set()
        for _ in range(10):
            rows = p.take(13)
            ids = [p.record(r)["id"] for r in rows]
            self.assertFalse(seen & set(ids))
            seen.update(ids)
        self.assertEqual(len(seen), 130)
        self.assertGreaterEqual(p.chunks, 4)            # refilled as it ran low

    def test_init_is_the_records_start(self):
        p = self.pool()
        rows = p.take(5)
        x, y, yaw, v = p.init(rows)
        for i, r in enumerate(rows):
            vals = p.record(r)["values"]
            self.assertAlmostEqual(x[i].item(), vals["start_x"], places=12)
            self.assertAlmostEqual(y[i].item(), vals["start_y"], places=12)
            self.assertAlmostEqual(math.remainder(yaw[i].item() - vals["start_h"], 2 * math.pi),
                                   0.0, places=9)
            self.assertEqual(v[i].item(), 0.0)          # at rest, as stock's reset

    def test_a_dry_pool_waits_and_counts_it(self):
        p = self.pool(chunk=10, low_water=-1)           # no refill ahead of need
        p.take(10)
        self.assertEqual(p.stalls, 0)
        p.take(15)                                      # 0 left: two refills, both waited on
        self.assertEqual(p.stalls, 2)
        self.assertGreater(p.stats()["stall_s"], 0.0)

    def test_chunks_are_reproducible(self):
        a = [r["id"] for r in self.pool().records]
        b = [r["id"] for r in self.pool().records]
        self.assertEqual(a, b)
        self.assertEqual(len(set(a)), len(a))

    # --- issue 213: each chunk's seed from (pool seed, k), not their sum ------------------

    def _chunks(self, seed, n, **kw):
        p = SP.StartPool(DRIFT, StraightWorld(), seed=seed, chunk=20, catalogs=CATALOGS,
                         background=False, **kw)
        while p.chunks < n:
            p.refill()
        return p, [{r["id"] for r in p.records if r["pool_chunk"] == k} for k in range(n)]

    def test_adjacent_pool_seeds_share_no_record(self):
        """Issue 213: with seed + k, chunk k + 1 of seed 4 was chunk 0 of seed 5."""
        _, a = self._chunks(4, 4)
        _, b = self._chunks(5, 4)
        self.assertFalse(set().union(*a) & set().union(*b))

    def test_a_chunk_is_drawn_with_the_seed_of_its_pool_seed_and_index(self):
        p, chunks = self._chunks(4, 2)
        self.assertEqual(p.seeding, 2)
        self.assertNotEqual(SP.chunk_seed(4, 1), SP.chunk_seed(5, 0))
        for k in range(2):
            want = {r["id"] for r in p.sampler.draw(n=20, seed=SP.chunk_seed(4, k)).records}
            self.assertEqual(chunks[k], want)
        self.assertEqual(SP.chunk_seed(4, 1), SP.chunk_seed(4, 1))   # reproducible

    def test_seeding_1_still_draws_the_old_stream(self):
        """A pool asked for version 1 (an old run's) draws seed + k, as runs before 213 did."""
        p4, a = self._chunks(4, 2, seeding=1)
        _, b = self._chunks(5, 1, seeding=1)
        self.assertEqual(p4.seeding, 1)
        self.assertEqual(a[1], b[0])

    def test_the_starts_log_header_names_the_pool_seeding(self):
        """The field that tells a run after issue 213 from one before (the env writes this)."""
        p = self.pool(seeding=2)
        h = SP.run_header(p, seed=7, knobs={}, distribution=str(DRIFT), run_knobs=None,
                          replayed=None)
        self.assertEqual(h["run"]["pool_seeding"], 2)
        self.assertEqual(h["run"]["seed"], 7)
        h1 = SP.run_header(self.pool(seeding=1), seed=7, knobs={}, distribution=str(DRIFT),
                           run_knobs=None, replayed=None)
        self.assertEqual(h1["run"]["pool_seeding"], 1)

    def test_an_unknown_pool_seeding_is_refused_by_name(self):
        with self.assertRaises(SP.PoolError) as e:
            SP.StartPool(DRIFT, StraightWorld(), seed=4, chunk=20, catalogs=CATALOGS,
                         background=False, seeding=3)
        self.assertIn("pool_seeding 3", str(e.exception))
        self.assertIn("1 (pool_seed + k), 2 (SeedSequence([pool_seed, k]))", str(e.exception))
        with self.assertRaises(SP.PoolError) as e:                  # 139's nit: not int()'s
            SP.StartPool(DRIFT, StraightWorld(), seed=4, chunk=20, catalogs=CATALOGS,
                         background=False, seeding="two")
        self.assertIn("pool_seeding 'two'", str(e.exception))
        self.assertEqual(SP.StartPool(DRIFT, StraightWorld(), seed=4, chunk=20,
                                      catalogs=CATALOGS, background=False,
                                      seeding="1").seeding, 1)

    def test_a_background_refill_lands(self):
        p = self.pool(chunk=20, low_water=15, background=True)
        p.take(10)                                      # 10 left < 15: a refill starts
        p._thread.join()
        self.assertEqual(len(p.records), 40)

    def test_a_storyboard_reading_a_sampled_parameter_live_is_accepted_compiled_in_refused(self):
        """094 P4: the drift episode with its time-up at $start_x, a value the storyboard reads
        live (a reset sets it per slot, Storyboard.rebind): the pool takes it. A parameter the
        compiled storyboard holds in its structure (params_fixed) is refused by name."""
        import shutil
        import tempfile
        import types
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            shutil.copytree(DRIFT.parent, d / "scenarios")
            x = d / "scenarios" / "mushr_drift.xosc"
            text = x.read_text()
            self.assertIn('SimulationTimeCondition value="5"', text)
            x.write_text(text.replace('SimulationTimeCondition value="5"',
                                      'SimulationTimeCondition value="$start_x"'))
            self.assertIn("start_x", SP.storyboard_parameters(x))
            p = SP.StartPool(d / "scenarios" / DRIFT.name, StraightWorld(), seed=1, chunk=5,
                             background=False, catalogs=CATALOGS)
            from scensim_batch import compile as C
            rows = p.take(2)
            c = C.compile_scenario(p.scenario, [p.record(r) for r in rows], StraightWorld(),
                                   catalogs=CATALOGS)
            self.assertIn("start_x", c.storyboard.params_live)
            p.check_storyboard(c.storyboard)                       # live: accepted
            fixed = types.SimpleNamespace(params_fixed={"start_x"}, params_live=set())
            with self.assertRaisesRegex(SP.PoolError, "its storyboard compiles in start_x"):
                p.check_storyboard(fixed)
            p.check_storyboard(None)

    def test_stocks_20_points_a_run_then_an_index_per_episode(self):
        from scensim_batch.tasks.drift_start import TRACK_LENGTH, reference_points
        knobs = reference_points(3)
        self.assertEqual(knobs, reference_points(3))               # the run's, reproducibly
        self.assertNotEqual(knobs, reference_points(4))
        self.assertEqual(len(knobs), 20)
        self.assertTrue(all(0.0 <= v < TRACK_LENGTH for v in knobs.values()))
        p = SP.StartPool(DRIFT, StraightWorld(), seed=3, chunk=200, background=False,
                         catalogs=CATALOGS,
                         knobs=knobs)
        refs = set()
        for r in p.records:
            refs.add(r["latent"]["ref"])
            dx = r["latent"]["dx"]
            self.assertLessEqual(abs(dx), 0.5)
        self.assertEqual(refs, set(range(20)))       # every point drawn, only those 20

    def test_the_drift_storyboard_reads_no_parameter(self):
        self.assertEqual(SP.storyboard_parameters(DRIFT.parent / "mushr_drift.xosc"), set())


if __name__ == "__main__":
    unittest.main()
