"""CS1 and CS2 bound to anchors (roadmap 093 D2): new variants beside the originals, which keep
their literal lane positions for the batch's tests.

- CS1 (a walker darts out from behind a parked van): the van is an occluder anchor of the
  scenario's own (`scensim.occluder.van_occl = cs1_lane:van`); the walker starts at its reveal
  point, `anchor.van_occl.reveal_s(van_s) + clearance` along the lane and just behind the van's
  lane-side edge, each sample where its van stands.
- CS2 (the lead brakes in a curve): the braking onset is bound to the curve's apex
  (`scensim.anchor.onset_s = cs2_bend.apex_s`).

Both read example anchors files (INVENTED, as CS6's and CS7's are)."""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from scensim_sampler import Sampler, check  # noqa: E402
from scensim_sampler import anchors as A  # noqa: E402

CASES = HERE.parent / "examples" / "cases"


def anchors(name):
    import yaml
    return yaml.safe_load((CASES / name).read_text())


class CS1(unittest.TestCase):
    def test_the_walker_starts_at_the_vans_reveal_point(self):
        an = anchors("cs1_anchors.yaml")
        b = Sampler.from_file(CASES / "cs1_walker_dartout_anchored_dist.xosc",
                              anchors=an).draw(n=50, seed=1)
        self.assertEqual(len(b.records), 50)
        from scensim_sampler.xosc import Scenario
        occ = Scenario(CASES / "cs1_walker_dartout_anchored.xosc").occluders
        _, f = A.env(A.merge(an, occ))
        lane = A.env(an)[1]
        for r in b.records:
            v = r["values"]
            van_s = v["van_s"]
            self.assertAlmostEqual(v["walker_s"],
                                   f["anchor.van_occl.reveal_s"](van_s) + v["clearance"],
                                   places=9)
            self.assertAlmostEqual(v["walker_offset"],
                                   f["anchor.van_occl.edge_offset"](van_s) + 0.5, places=9)
            # bound, as the lanelet's id and the s in it
            self.assertEqual(v["walker_lane"], str(lane["anchor.cs1_lane.lanelet_at"](
                v["walker_s"])))
            self.assertAlmostEqual(float(v["walker_local_s"]),
                                   lane["anchor.cs1_lane.local_s"](v["walker_s"]), places=9)
            self.assertAlmostEqual(float(v["van_local_s"]),
                                   lane["anchor.cs1_lane.local_s"](van_s), places=9)
            self.assertEqual(check(r), [])
        self.assertEqual({r["cell"]["reveal"] for r in b.records}, {"hidden", "in_view"})


class CS2(unittest.TestCase):
    def test_the_braking_onset_is_the_curves_apex(self):
        an = anchors("cs2_anchors.yaml")
        b = Sampler.from_file(CASES / "cs2_lead_brakes_curve_anchored_dist.xosc",
                              anchors=an).draw(n=20, seed=2)
        apex = an["cs2_bend"]["apex_s"]
        lane = A.env(an)[1]
        for r in b.records:
            v = r["values"]
            self.assertEqual(float(v["onset_s"]), apex)
            self.assertEqual(v["onset_lane"], str(lane["anchor.cs2_lane.lanelet_at"](apex)))
            self.assertAlmostEqual(float(v["onset_local_s"]),
                                   lane["anchor.cs2_lane.local_s"](apex), places=9)
            self.assertEqual(check(r), [])


if __name__ == "__main__":
    unittest.main()
