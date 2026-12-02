"""scensim.requirements (testing framework step 1, docs/design/testing-framework.md section 2.1):
requirements over the truth trace, their per-step margins and the trace's robustness.

The traces are hand-made with test_truth's helpers. Every expected value is worked out by hand
from the geometry: boxes 4 m x 2 m centred on the pose, frames 0.05 s apart.
"""
import json
import math

import pytest

from scensim import requirements as R
from scensim import truth
from test_truth import END, EP, entity, frame, write


def trace(tmp_path, poses, others=("npc",), velocities=None):
    """A run of one episode: the ego and `others`, one frame per entry of `poses`
    ({name: (x, y, yaw)}); `velocities` ({name: [(vx, vy)] per frame}) sets the measured
    velocity."""
    lines = [EP, entity("ego", "ego", 0)]
    lines += [entity(n, "vehicle", i + 1) for i, n in enumerate(others)]
    for k, p in enumerate(poses):
        f = frame(k + 1, p)
        for name, vs in (velocities or {}).items():
            vx, vy = vs[k]
            f["entities"][name]["velocity"] = [vx, vy, 0]
        lines.append(f)
    write(tmp_path, lines + [dict(END, frame=len(poses), frames=len(poses))])
    return truth.load(tmp_path)


def lane_map(tmp_path, lanelets):
    """A map_export file of straight lanelets: {id: (x0, x1, y_right, y_left, following)}."""
    doc = {"format": "scensim-batch-lanelet-map", "version": 4, "map": "hand", "frame": "map",
           "lanelets": {str(i): {"left_bound": [[x0, yl], [x1, yl]],
                                 "right_bound": [[x0, yr], [x1, yr]],
                                 "following": list(f), "previous": [], "subtype": "road"}
                        for i, (x0, x1, yr, yl, f) in lanelets.items()}}
    p = tmp_path / "map.json"
    p.write_text(json.dumps(doc))
    return p


def test_catalogue_names():
    c = R.catalogue()
    assert set(c) == {"no_contact", "ttc_min", "in_lane", "comfort_decel", "reach_goal"}
    assert c["comfort_decel"].kind == "quality"
    assert all(c[n].kind == "safety" for n in c if n != "comfort_decel")
    assert all(isinstance(r, R.Requirement) for r in c.values())
    assert c["ttc_min"].predicates[0].args["cap_s"] == 10.0
    assert c["ttc_min"].predicates[0].threshold == 2.0
    assert c["comfort_decel"].predicates[0].threshold == -3.0
    assert [c[n].scale for n in ("no_contact", "ttc_min", "in_lane", "comfort_decel",
                                 "reach_goal")] == [1.0, 1.0, 0.5, 1.0, 10.0]


def test_always_is_min_eventually_is_max(tmp_path):
    # npc ahead, boxes 4 m long: gap = dx - 4 = 3, 1, 2 (frames at 0.05, 0.10, 0.15 s)
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (7, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (5, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (6, 0, 0)}])
    always = R.parse({"name": "gap_always", "always": ["gap > 0"]})
    assert [m for _, m in R.margins(always, t)] == pytest.approx([3.0, 1.0, 2.0], abs=1e-9)
    assert R.robustness(always, t) == pytest.approx(1.0, abs=1e-9)
    ev = R.parse({"name": "gap_eventually", "eventually": ["gap > 0"]})
    assert R.robustness(ev, t) == pytest.approx(3.0, abs=1e-9)
    first = R.parse({"name": "gap_first", "eventually": ["gap > 0"], "before": 0.01})
    assert R.robustness(first, t) == pytest.approx(3.0, abs=1e-9)
    late = R.parse({"name": "gap_late", "eventually": ["gap > 2.5"], "before": 0.06})
    assert R.robustness(late, t) == pytest.approx(0.5, abs=1e-9)     # frames 1, 2: 0.5, -1.5


def test_contact_gives_nonpositive(tmp_path):
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (8, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (3, 0, 0)}])    # overlap by 1 m
    assert R.robustness(R.catalogue()["no_contact"], t) <= 0


def test_ttc_not_closing_is_capped(tmp_path):
    """Review focus 3: both stopped, then the other behind and coming closer. Not closing, or
    not on the ego's path ahead: TTC is +inf, clipped at the cap, so the margin is cap - tau =
    10 - 2 = 8 on every frame, finite. No map is needed to tell either."""
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (10, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (10, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (-20, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (-15, 0, 0)}])
    req = R.catalogue()["ttc_min"]
    ms = [m for _, m in R.margins(req, t)]
    assert ms == pytest.approx([8.0] * 4, abs=1e-12)
    assert all(math.isfinite(m) for m in ms)
    assert R.robustness(req, t) == pytest.approx(8.0, abs=1e-12)


def test_ttc_closing_on_the_shared_path(tmp_path):
    """The npc ahead in the ego's lanelet, 2 m closer each 0.05 s: closing 40 m/s. Frame 2:
    centres 18 m apart, gap 14 m, TTC 0.35 s, margin 0.35 - 2 = -1.65. Frame 1 has no previous
    frame: not closing, the cap."""
    m = lane_map(tmp_path, {1: (-50, 100, -1.75, 1.75, [])})
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (20, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (18, 0, 0)}])
    ms = [x for _, x in R.margins(R.catalogue()["ttc_min"], t, map_dir=m)]
    assert ms == pytest.approx([8.0, -1.65], abs=1e-9)


def test_ttc_off_the_shared_path_is_capped(tmp_path):
    """The same closing npc in a lanelet that neither is the ego's nor follows it: +inf."""
    m = lane_map(tmp_path, {1: (-50, 100, -1.75, 1.75, []), 2: (-50, 100, 1.75, 5.25, [])})
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (20, 3.5, 0)},
                         {"ego": (0, 0, 0), "npc": (18, 3.5, 0)}])
    ms = [x for _, x in R.margins(R.catalogue()["ttc_min"], t, map_dir=m)]
    assert ms == pytest.approx([8.0, 8.0], abs=1e-9)


def test_ttc_in_the_following_lanelet_is_shared(tmp_path):
    """The npc in the lanelet that follows the ego's: on the shared path. Gap 14, TTC 0.35."""
    m = lane_map(tmp_path, {1: (-50, 10, -1.75, 1.75, [2]), 2: (10, 100, -1.75, 1.75, [])})
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (20, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (18, 0, 0)}])
    ms = [x for _, x in R.margins(R.catalogue()["ttc_min"], t, map_dir=m)]
    assert ms[1] == pytest.approx(-1.65, abs=1e-9)


def test_ttc_closing_ahead_without_a_map_is_refused(tmp_path):
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (20, 0, 0)},
                         {"ego": (0, 0, 0), "npc": (18, 0, 0)}])
    with pytest.raises(R.RequirementError, match="map"):
        R.robustness(R.catalogue()["ttc_min"], t)


def test_lane_margin_hand(tmp_path):
    """A 3.5 m lanelet, right bound y = 0, left y = 3.5; the ego (2 m wide) centred at y = 1.4:
    its right side 0.4 m inside the right bound, its left 1.1 m inside the left: 0.4."""
    m = lane_map(tmp_path, {1: (0, 100, 0.0, 3.5, [])})
    t = trace(tmp_path, [{"ego": (50, 1.4, 0)}], others=())
    assert R.robustness(R.catalogue()["in_lane"], t, map_dir=m) == pytest.approx(0.4, abs=1e-6)


def test_lane_margin_goes_negative_through_a_lane_change(tmp_path):
    """A deliberate lane change from lanelet 1 (y 0 to 3.5) to lanelet 2 (y 3.5 to 7): in_lane
    measures the ego's box against the edges of the lanelet holding its centre, so while the
    box straddles the shared bound the margin is negative. At y = 3.4 the centre is in 1 and
    the left side at 4.4, 0.9 m past 1's left bound: -0.9. In_lane fails a lane change by
    design; a claim over lane changes declares no in_lane."""
    m = lane_map(tmp_path, {1: (0, 100, 0.0, 3.5, []), 2: (0, 100, 3.5, 7.0, [])})
    t = trace(tmp_path, [{"ego": (40, 1.75, 0)}, {"ego": (45, 3.4, 0)},
                         {"ego": (50, 5.25, 0)}], others=())
    ms = [x for _, x in R.margins(R.catalogue()["in_lane"], t, map_dir=m)]
    assert ms == pytest.approx([0.75, -0.9, 0.75], abs=1e-6)
    assert R.robustness(R.catalogue()["in_lane"], t, map_dir=m) < 0


def test_lane_margin_off_every_lanelet_is_negative(tmp_path):
    """The ego's centre 2 m beyond the right bound (y = -2): minus that distance, a failure,
    not an error."""
    m = lane_map(tmp_path, {1: (0, 100, 0.0, 3.5, [])})
    t = trace(tmp_path, [{"ego": (50, -2.0, 0)}], others=())
    assert R.robustness(R.catalogue()["in_lane"], t, map_dir=m) == pytest.approx(-2.0, abs=1e-9)


def test_comfort_decel_hand(tmp_path):
    """Speeds 10, 9.8, 9.75 m/s along the ego's heading, 0.05 s apart: a_x = -4, then -1;
    margin a_x + 3 = -1, then 2. The first frame has no a_x."""
    t = trace(tmp_path, [{"ego": (0, 0, 0)}, {"ego": (0.5, 0, 0)}, {"ego": (1.0, 0, 0)}],
              others=(), velocities={"ego": [(10, 0), (9.8, 0), (9.75, 0)]})
    ms = [x for _, x in R.margins(R.catalogue()["comfort_decel"], t)]
    assert ms == pytest.approx([-1.0, 2.0], abs=1e-9)


def test_reach_goal_hand(tmp_path):
    """Goal (10, 0), within 2 m: the ego at 10, 5, 1 m from it gives margins -8, -3, 1;
    eventually: 1."""
    t = trace(tmp_path, [{"ego": (0, 0, 0)}, {"ego": (5, 0, 0)}, {"ego": (9, 0, 0)}],
              others=())
    req = R.parse({"name": "reach_goal", "args": {"goal": [10.0, 0.0]}})
    assert [x for _, x in R.margins(req, t)] == pytest.approx([-8.0, -3.0, 1.0], abs=1e-9)
    assert R.robustness(req, t) == pytest.approx(1.0, abs=1e-9)


def test_reach_goal_without_a_goal_is_refused(tmp_path):
    t = trace(tmp_path, [{"ego": (0, 0, 0)}], others=())
    with pytest.raises(R.RequirementError, match="goal"):
        R.robustness(R.catalogue()["reach_goal"], t)


def test_and_is_the_minimum(tmp_path):
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (7, 0, 0)}])      # gap 3
    req = R.parse({"name": "both", "always": ["gap > 1", "gap < 5.5"]})   # margins 2, 2.5
    assert R.robustness(req, t) == pytest.approx(2.0, abs=1e-9)
    req = R.parse({"name": "both", "always": ["gap > 2.5", "gap < 5"]})
    assert R.robustness(req, t) == pytest.approx(0.5, abs=1e-9)


def test_nested_refused():
    with pytest.raises(R.RequirementError, match="nesting"):
        R.parse({"always": {"eventually": ["gap > 0"]}})


def test_unknown_names_refused():
    with pytest.raises(R.RequirementError, match="no_such"):
        R.parse("no_such")
    with pytest.raises(R.RequirementError, match="speed_of_light"):
        R.parse({"always": ["speed_of_light > 0"]})


def test_no_ego_frames_refused(tmp_path):
    write(tmp_path, [EP, entity("ego", "ego", 0), dict(END, frame=0, frames=0)])
    with pytest.raises(R.RequirementError, match="no ego frames"):
        R.robustness(R.catalogue()["no_contact"], truth.load(tmp_path))
    with pytest.raises(R.RequirementError, match="no ego frames"):
        R.robustness(R.catalogue()["no_contact"], [])


@pytest.mark.parametrize("npc", [(3.0, 0.0, 0.0), (5.5, 0.0, 0.0), (0.0, 3.0, 0.0)],
                         ids=["overlapping", "gap_1.5", "side_by_side"])
def test_no_contact_matches_closest(tmp_path, npc):
    """Acceptance (section 11, step 1): no_contact's robustness is the closest gap of
    scensim.truth closest."""
    t = trace(tmp_path, [{"ego": (0, 0, 0), "npc": (12, 0, 0)}, {"ego": (0, 0, 0), "npc": npc}])
    got = R.robustness(R.catalogue()["no_contact"], t)
    assert got == pytest.approx(truth.closest(t)["gap"], abs=1e-9)
