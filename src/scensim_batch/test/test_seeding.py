"""Issue 227 (ruling 2026-12-19): one seeding scheme for the batch's per-slot noise, fold-v1.

`scensim_batch.seeding.slot_key(seed, slot, episode, stream)` folds the four into one key with
splitmix64 (gnss.py's), as JAX's fold_in does, instead of packing them into bits
(`(seed << 40) + (slot << 20) + episode`, which overflowed int64 from seed 2^23 and aliased an
episode 2^20 with the next slot). A seed is any integer from 0 to 2^64 - 1; anything else is
refused by name. SensedEgo, SensedState (the VIO and the gyro) and the sensed lead's lidar take
their keys from it, the lidar's with the episode too, so its noise is new each episode. A search
refuses a record without a seed, and each run records its seed and the scheme's id."""
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_agent"))
SVS = Path(__file__).resolve().parents[2] / "sim_vehicle_spec"
if str(SVS) not in sys.path:
    sys.path.insert(0, str(SVS))
NS = 1_000_000_000
STEP = 50_000_000

try:
    import torch
except ImportError:      # pragma: no cover
    torch = None
if torch is not None:
    from scensim_batch import seeding

EVAL_SEED = 20261122       # eval_leadbrake's default, the closing smoke's
TOP = 2 ** 64 - 1


def key(seed, slot, episode, stream=7):
    return int(seeding.slot_key(seed, slot, episode, stream))


@unittest.skipIf(torch is None, "no torch")
class TheSeeds(unittest.TestCase):
    def test_the_whole_unsigned_64_bit_range_is_accepted(self):
        for s in (0, 1, EVAL_SEED, 2 ** 23, 2 ** 63, TOP):
            self.assertEqual(seeding.check_seed(s), s)
            self.assertIsInstance(key(s, 0, 0), int)

    def test_anything_else_is_refused_by_name(self):
        for bad in (-1, 2 ** 64, 1.5, True, "3", None):
            with self.assertRaisesRegex(ValueError, f"seed {bad!r}"):
                seeding.check_seed(bad)
            with self.assertRaisesRegex(ValueError, f"seed {bad!r}"):
                seeding.slot_key(bad, 0, 0, 0)

    def test_the_scheme_is_recorded_with_the_seed(self):
        self.assertEqual(seeding.SCHEME, "fold-v1")
        self.assertEqual(seeding.record(EVAL_SEED), {"seed": EVAL_SEED, "seed_scheme": "fold-v1"})
        with self.assertRaisesRegex(ValueError, "seed -1"):
            seeding.record(-1)


@unittest.skipIf(torch is None, "no torch")
class TheKeys(unittest.TestCase):
    def test_the_old_packings_colliding_pairs_are_distinct(self):
        # (seed << 40) + (slot << 20) + episode made each pair one key
        self.assertNotEqual(key(0, 0, 2 ** 20), key(0, 1, 0))
        self.assertNotEqual(key(0, 2 ** 20, 0), key(1, 0, 0))

    def test_seed_slot_episode_and_stream_each_change_the_key(self):
        base = key(5, 3, 2, 7)
        for other in (key(6, 3, 2, 7), key(5, 4, 2, 7), key(5, 3, 3, 7), key(5, 3, 2, 8)):
            self.assertNotEqual(base, other)

    def test_no_collision_over_a_grid(self):
        ks = {key(s, i, e) for s in (0, 1, EVAL_SEED, TOP) for i in range(64) for e in range(16)}
        self.assertEqual(len(ks), 4 * 64 * 16)

    def test_a_slots_key_is_the_same_alone_and_in_any_batch(self):
        slots = torch.arange(10, dtype=torch.int64)
        eps = torch.tensor([0, 1, 2, 3, 4, 5, 6, 7, 8, 9], dtype=torch.int64)
        batch = seeding.slot_key(EVAL_SEED, slots, eps, 7)
        self.assertEqual(batch.dtype, torch.int64)
        self.assertEqual(batch.shape, (10,))
        for i in range(10):
            self.assertEqual(int(batch[i]), key(EVAL_SEED, i, i))

    def test_the_top_seed_folds_as_its_twos_complement(self):
        # 2^64 - 1 is -1 as an int64 tensor; the fold is uint64 arithmetic either way
        self.assertNotEqual(key(TOP, 0, 0), key(0, 0, 0))
        self.assertEqual(key(TOP, 0, 0), key(TOP, 0, 0))


@unittest.skipIf(torch is None, "no torch")
class TheSensors(unittest.TestCase):
    """Each user takes its keys from slot_key, and constructs at the evaluation's seed."""

    def test_the_sensed_ego_takes_fold_keys_and_a_new_one_each_episode(self):
        from scensim_batch.tasks import leadbrake as LB
        ego = LB.SensedEgo(3, seed=EVAL_SEED, device="cpu")        # #227: OverflowError before
        want = seeding.slot_key(EVAL_SEED, torch.arange(3), torch.zeros(3, dtype=torch.int64),
                                LB.GNSS_STREAM)
        self.assertTrue(torch.equal(ego.pose.gnss.seeds.cpu(), want))
        ego.reset(torch.tensor([False, True, False]))
        self.assertEqual(int(ego.pose.gnss.seeds[1]), key(EVAL_SEED, 1, 1, LB.GNSS_STREAM))
        self.assertEqual(int(ego.pose.gnss.seeds[0]), int(want[0]))

    def test_the_sensed_state_takes_fold_keys_and_a_new_one_each_episode(self):
        from scensim_batch import vio
        st = vio.SensedState(2, seed=TOP)
        want = seeding.slot_key(TOP, torch.arange(2), torch.zeros(2, dtype=torch.int64),
                                vio.STATE_STREAM)
        self.assertTrue(torch.equal(st.vio.seeds.cpu(), want))
        self.assertTrue(torch.equal(st.gyro.seeds.cpu(), want))
        st.reset(torch.tensor([True, False]))
        self.assertEqual(int(st.vio.seeds[0]), key(TOP, 0, 1, vio.STATE_STREAM))
        self.assertEqual(int(st.vio.seeds[1]), int(want[1]))


@unittest.skipIf(torch is None, "no torch")
class TheLeadsLidar(unittest.TestCase):
    """The sensed lead's lidar: its key has the episode, so its noise is new each episode (it
    repeated before: reseeded from (seed, slot) alone at every reset)."""

    def run_of(self, n=1):
        from types import SimpleNamespace as NS_
        ent = lambda cx, ln, w, h: NS_(cx=cx, cy=0.0, length=ln, width=w, height=h)  # noqa: E731
        return NS_(ego=0, c=NS_(n=n, entities=[ent(1.4, 4.79, 2.06, 1.44),
                                               ent(1.4, 4.79, 2.06, 1.44)]))

    def lead(self, seed=EVAL_SEED, n=1):
        from scensim_batch.tasks import leadbrake as LB
        return LB.SensedLead(self.run_of(n), STEP / NS, seed=seed, range_sigma_m=0.05,
                             dtype=torch.float64)

    def gaps(self, lead, frames=6, n=1):
        out = []
        for k in range(frames):
            t = k * STEP / NS
            ex, lx = 12.0 * t, 30.0 + 12.0 * t
            obs = {"x": torch.tensor([[ex, lx]] * n, dtype=torch.float64),
                   "y": torch.zeros(n, 2, dtype=torch.float64),
                   "yaw": torch.zeros(n, 2, dtype=torch.float64),
                   "v": torch.full((n, 2), 12.0, dtype=torch.float64)}
            out.append(float(lead.gap(obs)[0]))
        return out

    def test_its_keys_are_fold_keys_with_the_episode(self):
        from scensim_batch import lidar as L
        lead = self.lead(n=2)
        self.assertEqual([int(s) for s in lead.gap.lidar.seeds],
                         [key(EVAL_SEED, i, 0, L.STREAM) for i in range(2)])
        lead.reset(torch.tensor([False, True]))
        self.assertEqual([int(s) for s in lead.gap.lidar.seeds],
                         [key(EVAL_SEED, 0, 0, L.STREAM), key(EVAL_SEED, 1, 1, L.STREAM)])

    def test_each_episode_draws_new_noise_and_a_replay_the_same(self):
        def two_episodes():
            lead = self.lead()
            a = self.gaps(lead)
            lead.reset(torch.tensor([True]))
            return a, self.gaps(lead)
        a, b = two_episodes()
        self.assertTrue(all(math.isfinite(g) for g in a + b))
        self.assertNotEqual(a, b, "a new episode, a new draw")
        self.assertEqual((a, b), two_episodes(), "a replay draws the same")


@unittest.skipIf(torch is None, "no torch")
class TheSearch(unittest.TestCase):
    def test_a_record_without_a_seed_is_refused_by_its_index(self):
        from scensim_batch import search_exec as SE
        self.assertEqual(SE.record_seeds([{"seeds": {"scenario": 0}},
                                          {"seeds": {"scenario": EVAL_SEED}}]), [0, EVAL_SEED])
        for bad in ({}, {"seeds": {}}, {"seeds": {"scenario": None}}):
            with self.assertRaisesRegex(ValueError, r"record 1: no seed \(seeds\.scenario\)"):
                SE.record_seeds([{"seeds": {"scenario": 4}}, bad])
        with self.assertRaisesRegex(ValueError, "record 0: seed -2"):
            SE.record_seeds([{"seeds": {"scenario": -2}}])


if __name__ == "__main__":
    unittest.main()
