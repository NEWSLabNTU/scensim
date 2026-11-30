"""Roadmap 091 W10, the pure parts: the stage intervals (a jackknife over the repetitions), the
anchor and the drift rule. No simulator."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "protocol"), str(ROOT / "tools")]
pytest.importorskip("scipy")
import fit  # noqa: E402
import refine_twin  # noqa: E402

FRICTION = "vehicle.axle_tires.rear.tire_friction"


def test_a_fit_flattens_to_its_vehicle_and_component_parameters():
    f = {"vehicle": {"mass": 3.5, "axle_tires": {"rear": {"tire_friction": 1.0}}},
         "component": {"latency": 0.03}, "noise": {"erpm": 40.0}, "not_identified": []}
    assert fit.flatten(f) == {"vehicle.mass": 3.5, FRICTION: 1.0, "component.latency": 0.03}


def test_the_interval_is_twice_the_jackknife_error():
    # leave-one-out values 1, 2, 3, 4, 5: the jackknife's error is sqrt(4/5 * 10) = 2.828...
    leave = [{"vehicle.mass": v} for v in (1.0, 2.0, 3.0, 4.0, 5.0)]
    lo, hi = fit.intervals({"vehicle.mass": 3.0}, leave)["vehicle.mass"]
    assert hi - 3.0 == pytest.approx(2 * (4 / 5 * 10) ** 0.5, rel=1e-5)
    assert 3.0 - lo == pytest.approx(hi - 3.0, rel=1e-5)


def test_an_interval_is_at_least_the_stages_resolution_and_a_lower_bound_is_one_sided():
    leave = [{"component.latency": 0.036, FRICTION: 1.1} for _ in range(5)]
    iv = fit.intervals({"component.latency": 0.036, FRICTION: 1.11}, leave, {FRICTION: 0.84})
    assert iv["component.latency"] == pytest.approx([0.035, 0.037])
    assert iv[FRICTION] == [0.84, None]


def test_the_anchor_costs_half_widths_and_nothing_above_a_lower_bound():
    ivs = {"vehicle.mass": [3.0, 4.0], FRICTION: [0.8, None]}
    stage = {"vehicle.mass": 3.5, FRICTION: 1.1}
    a = refine_twin.anchor_terms({"vehicle.mass": 4.5, FRICTION: 1.3}, stage, ivs)
    assert a == pytest.approx([2.0, 0.0])
    a = refine_twin.anchor_terms({"vehicle.mass": 3.5, FRICTION: 0.76}, stage, ivs)
    assert a == pytest.approx([0.0, 1.0])  # 0.04 below the bound: 5 % of 0.8


def test_the_drift_rule_flags_what_left_its_interval():
    """W23's p2: the refinement took the rear friction below what the logs already show."""
    ivs = {FRICTION: [0.843, None], "component.latency": [0.035, 0.037]}
    stage = {FRICTION: 1.11, "component.latency": 0.036, "vehicle.mass": 3.47}
    d = refine_twin.drift(stage, {FRICTION: 0.72, "component.latency": 0.0362,
                                  "vehicle.mass": 3.6}, ivs)
    assert d[FRICTION]["outside"] is True and d[FRICTION]["change"] == pytest.approx(-0.3514)
    assert d["component.latency"]["outside"] is False
    assert d["vehicle.mass"]["outside"] is None  # no interval: reported, not judged


def test_the_batched_replay_is_each_slots_own_replay():
    """fit.replay_batch: (params, run) pairs as slots of the batched component, each equal to
    that pair replayed alone, bit for bit."""
    pytest.importorskip("sim_vehicle_ecu")
    import numpy as np
    import protocol as protomod
    import yaml
    sys.path.insert(0, str(ROOT / "component" / "roboracer_vesc"))
    from roboracer_vesc.component import RoboRacerVesc
    car = yaml.safe_load((ROOT / "vehicles" / "roboracer.yaml").read_text())
    doc = protomod.load()
    rng = np.random.default_rng(3)
    streams = []
    for run, length in zip(protomod.runs(doc, only=["M1", "M3b"], repetitions=1)[:2], (6.0, 4.0)):
        ct = np.arange(0.0, length, 0.02)
        cmds = [protomod.command(run, t, 0.36) for t in ct]
        kt = np.arange(0.02, length, 0.02)
        streams.append({"cmd_t": ct, "cmd_mode": np.array([protomod.MOTORS.index(c[0]) for c in cmds]),
                        "cmd_value": np.array([c[1] for c in cmds]),
                        "cmd_servo": np.array([c[2] for c in cmds]),
                        "core_t": kt, "core_erpm": 4614.0 * np.clip(kt - 1.0, 0, 2)
                        + rng.normal(0, 30, len(kt))})
    params = [{"latency": 0.03}, {"latency": 0.05, "speed_kp": 0.006, "latency_jitter": 0.01}]
    got = fit.replay_batch(RoboRacerVesc, car, params, streams, protomod.MOTORS)
    for p, row in zip(params, got):
        for st, pred in zip(streams, row):
            alone = fit.replay_batch(RoboRacerVesc, car, [p], [st], protomod.MOTORS)[0][0]
            assert np.array_equal(pred, alone) and len(pred) == len(st["core_t"])


def test_the_refinement_refines_only_what_the_logs_leave_open():
    """W10's profile: with the stiffnesses free the twin's cost has a valley the manoeuvres cannot
    separate, so by default only what the stages leave unidentified is refined."""
    f = {"not_identified": [FRICTION, "vehicle.something_else"]}
    assert refine_twin.default_params(f) == [FRICTION]
    assert refine_twin.default_params({"not_identified": []}) == []
    assert refine_twin.default_params({}) == []


def test_physx_lateral_is_the_michigan_tyre_with_the_denominator_added():
    # at rest load the stiffness is lat_stiff_value * rest * s(1.5) = 0.875 of it (W8's 4.4/5.0)
    k, rest, d = 5.0, 10.0, 0.05
    f = fit.physx_lateral(1.0, -1e-5, rest, rest, k, 1.0, d)  # small enough that s(K) = K
    assert f == pytest.approx(0.875 * k * rest * 1e-5 / (1.0 + d), rel=1e-4)
    # saturated: the force is friction times load, whatever the slip
    assert fit.physx_lateral(1.0, -2.0, rest, rest, k, 0.9, d) == pytest.approx(0.9 * rest)


def test_a_circle_from_the_pose_gives_its_speed_and_sideslip_exactly():
    """The chord over the window is shorter than the arc: the segment corrects it."""
    import math
    import numpy as np
    v, r, beta, hz = 3.0, 2.9, -0.05, 100.0
    t = np.arange(0.0, 8.0, 1.0 / hz)
    yaw = r * t
    R = v / r  # the path's radius; its tangent is the heading plus the sideslip
    ang = yaw + beta - math.pi / 2
    x, y = R * np.cos(ang), R * np.sin(ang)
    session = {"manoeuvre": "M5", "condition": {"angle": 0.3, "speed": 3.0, "side": 1}}
    streams = {"ref_t": t, "ref_x": x - x[0], "ref_y": y - y[0], "ref_yaw": yaw}
    car = {"geometry": {"max_steer_angle": 0.36}}
    seg = fit.axle_segments([(session, streams)], None, car)[0]
    assert seg["v"] == pytest.approx(v, rel=1e-4)
    assert seg["beta"] == pytest.approx(beta, abs=1e-6)
    assert seg["r"] == pytest.approx(r, rel=1e-6)


def test_the_linear_range_keeps_only_the_gentle_circles():
    tg = {("M5", "a", "lateral_acceleration"): (1.0, 0.1), ("M5", "a", "radius"): (2.0, 0.1),
          ("M5", "b", "lateral_acceleration"): (6.0, 0.1), ("M5", "b", "radius"): (1.0, 0.1),
          ("M6", "c", "lateral_acceleration_at_slide"): (8.0, 0.1)}
    out = refine_twin.linear_range(tg, 2.0)
    assert set(out) == {("M5", "a", "lateral_acceleration"), ("M5", "a", "radius"),
                        ("M6", "c", "lateral_acceleration_at_slide")}


def test_a_drawn_perturbation_stays_in_its_ranges_and_has_twin_runs_format():
    import random
    import draw_perturbation as dp
    p = dp.draw(random.Random(7))
    assert set(p) == {"vehicle", "component", "noise"}
    for (sec, key), (lo, hi) in dp.RANGES.items():
        v = (p["vehicle"][key] if sec == "vehicle" else
             p["component"][key] if sec == "component" else p["vehicle"]["axle_tires"][sec][key])
        assert lo <= v <= hi


def test_a_parameter_is_constrained_only_if_the_cost_rises_on_both_sides():
    assert refine_twin.is_constrained(0.20, [0.30, 0.26])
    assert not refine_twin.is_constrained(0.20, [0.30, 0.205])  # flat on one side
    assert not refine_twin.is_constrained(0.001, [0.004, 0.005])  # below the search's resolution


# --- the friction search: a coarse grid, then Nelder-Mead from its best (W12's probe A) -------

FRONT = "vehicle.axle_tires.front.tire_friction"
REAR = FRICTION
START = (0.6638, 0.6532)   # main 826451f5's p1 stage: the rear at its lower bound
TRUE = (0.6796, 1.1913)    # p1's truth, cost about 1
FALSE = (0.535, 0.638)     # the valley main's refinement ended in, cost about 14


def two_valleys(z):
    """A friction cost with two valleys in log space, shaped as probe A found it: the false one
    nearer the start and 14 deep, the true one 1 deep."""
    import numpy as np

    def bowl(at, depth):
        return depth + float(np.sum(np.square((np.asarray(z) - np.log(at)) / 0.1)))
    return min(bowl(FALSE, 14.0), bowl(TRUE, 1.0))


def test_nelder_mead_alone_from_the_stage_ends_in_the_false_valley():
    import numpy as np
    best_z, best_c, evals, _ = refine_twin.search(two_valleys, np.log(START), [FRONT, REAR],
                                                  max_evals=30, grid=0)
    assert best_c > 10.0
    assert np.exp(best_z)[1] < 0.8
    assert evals[0][1] == pytest.approx(np.log(START).tolist())   # the start is evaluated first


def test_the_grid_then_nelder_mead_finds_the_true_valley():
    import numpy as np
    best_z, best_c, evals, _ = refine_twin.search(two_valleys, np.log(START), [FRONT, REAR],
                                                  max_evals=30, grid=4, starts=1)
    assert best_c == pytest.approx(1.0, abs=0.05)
    assert np.exp(best_z) == pytest.approx(TRUE, rel=0.02)
    assert evals[0][1] == pytest.approx(np.log(START).tolist())
    assert len(evals) <= 1 + 16 + 30


def test_the_grid_spans_only_the_frictions():
    import numpy as np
    pts = refine_twin.grid_points(np.log([0.6, 0.03]), [FRONT, "component.latency"], 4)
    assert len(pts) == 4
    assert {round(float(np.exp(p[1])), 6) for p in pts} == {0.03}   # the latency held
    fr = sorted(float(np.exp(p[0])) for p in pts)
    lo, hi = refine_twin.GRID_RANGE["tire_friction"]
    assert fr[0] == pytest.approx(lo) and fr[-1] == pytest.approx(hi)
    assert refine_twin.grid_points(np.log([0.03]), ["component.latency"], 4) == []


# --- issue 217: the deep basin between the coarse grid's cells (the W10 re-judge's p1) --------
#
# On main 881d4058 p1's pass ended at rear 2.294, cost 2.0065, and the probe called it
# constrained; p1's truth with the stage's other values costs 0.145. At 4 points per axis the
# cells around the truth cost 168 to 298 on three sides: the deep basin lies between cells and
# is no grid minimum, so no start reaches it. These costs are shaped so: a narrow deep basin,
# and a shallower one up the rear that the 4-point grid's best cell leads into.

P1_STAGE = (0.6638, 0.6532)       # main's p1 stage: the rear at its lower bound
DEEP = (0.6796, 1.1913)           # cost 0.15 (p1's truth point: 0.145)
SHALLOW = (0.70, 2.30)            # cost 2.0 (the pass's end: rear 2.294, cost 2.0065)


def p1_shaped(z):
    import numpy as np
    z = np.asarray(z, dtype=float)
    deep = 0.15 + float(np.sum(np.square((z - np.log(DEEP)) / 0.08)))
    shallow = 2.0 + float(np.sum(np.square((z - np.log(SHALLOW)) / np.array([0.15, 0.35]))))
    return min(deep, shallow)


def test_the_coarse_grid_and_one_start_end_in_the_shallow_basin():
    import numpy as np
    best_z, best_c, _, starts = refine_twin.search(p1_shaped, np.log(P1_STAGE), [FRONT, REAR],
                                                   max_evals=30, grid=4, starts=1)
    assert best_c > 1.5
    assert np.exp(best_z)[1] > 1.8                     # up the rear, as the pass went
    assert len(starts) == 1


def test_the_finer_grid_with_several_starts_finds_the_deep_basin_and_names_both():
    import numpy as np
    best_z, best_c, evals, starts = refine_twin.search(p1_shaped, np.log(P1_STAGE),
                                                       [FRONT, REAR], max_evals=20)
    assert refine_twin.GRID_POINTS == 6 and refine_twin.STARTS == 3
    assert best_c == pytest.approx(0.15, abs=0.05)
    assert np.exp(best_z) == pytest.approx(DEEP, rel=0.03)
    assert len(evals) <= 1 + 36 + 3 * 20
    found = refine_twin.basins(starts)
    assert len(found) == 2                              # the shallow one is reported too
    assert found[0]["cost"] == pytest.approx(0.15, abs=0.05)
    assert found[1]["cost"] == pytest.approx(2.0, abs=0.1)
    ident = refine_twin.identified(found, [FRONT, REAR])
    assert ident == {FRONT: True, REAR: True}           # 2.0 is over 1.5 x 0.15


def test_each_start_is_reported_with_its_own_end():
    """The first start is the grid's best cell: its end is what the finer grid alone, with one
    start, would give from the same evaluations."""
    import numpy as np
    _, _, evals, starts = refine_twin.search(p1_shaped, np.log(P1_STAGE), [FRONT, REAR],
                                             max_evals=20)
    first = min(evals[:1 + 36], key=lambda e: e[0])
    assert starts[0]["start"] == pytest.approx(first[1])
    assert starts[0]["start_cost"] == pytest.approx(first[0])
    for s in starts:
        assert s["end_cost"] <= s["start_cost"]
        assert 0 < s["evals"] <= 20
    assert sorted(s["start_cost"] for s in starts) == [s["start_cost"] for s in starts]


def equal_basins(z):
    import numpy as np
    z = np.asarray(z, dtype=float)
    a = 1.0 + float(np.sum(np.square((z - np.log((0.50, 0.80))) / 0.15)))
    b = 1.05 + float(np.sum(np.square((z - np.log((1.00, 1.30))) / 0.15)))
    return min(a, b)


def test_two_basins_of_about_equal_depth_identify_neither_friction():
    import numpy as np
    best_z, best_c, _, starts = refine_twin.search(equal_basins, np.log(P1_STAGE),
                                                   [FRONT, REAR], max_evals=20)
    found = refine_twin.basins(starts)
    assert len(found) == 2
    assert found[1]["cost"] < 1.5 * found[0]["cost"]
    assert refine_twin.identified(found, [FRONT, REAR]) == {FRONT: False, REAR: False}


def test_basins_that_agree_on_a_friction_identify_it():
    one = {"z": list(map(float, __import__("numpy").log([0.70, 1.20]))), "cost": 1.0}
    two = {"z": list(map(float, __import__("numpy").log([0.71, 2.30]))), "cost": 1.1}
    assert refine_twin.identified([one, two], [FRONT, REAR]) == {FRONT: True, REAR: False}
    assert refine_twin.identified([one], [FRONT, REAR]) == {FRONT: True, REAR: True}


def test_ends_within_five_percent_are_one_basin():
    import numpy as np
    starts = [{"end": np.log([0.70, 1.20]).tolist(), "end_cost": 1.0},
              {"end": np.log([0.72, 1.25]).tolist(), "end_cost": 1.02},
              {"end": np.log([0.70, 1.40]).tolist(), "end_cost": 1.5}]
    found = refine_twin.basins(starts)
    assert [b["starts"] for b in found] == [[0, 1], [2]]
    assert found[0]["cost"] == pytest.approx(1.0)


def test_the_grid_depends_only_on_the_span_and_the_count():
    import numpy as np
    a = refine_twin.grid_points(np.log([0.66, 0.65]), [FRONT, REAR], 6)
    b = refine_twin.grid_points(np.log([1.30, 0.40]), [FRONT, REAR], 6)
    assert len(a) == 36
    assert [p.tolist() for p in a] == [p.tolist() for p in b]
    vals = sorted({round(float(np.exp(p[1])), 4) for p in a})
    lo, hi = refine_twin.GRID_RANGE["tire_friction"]
    assert vals[0] == pytest.approx(lo) and vals[-1] == pytest.approx(hi)
    assert np.diff(np.log(vals)) == pytest.approx([np.log(hi / lo) / 5] * 5, rel=1e-3)


# --- issue 217: budget to the leader (the plan, 48b8ca70) ----------------------------------------
#
# Every start runs FIRST_ROUND evaluations; a start whose best is over DROP_RATIO times the
# leader's is dropped; each other survivor gets one more round and the leader the rest of
# NM_BUDGET (a total for all starts), so the winning basin is searched at least LEADER_MIN deep.

def test_the_plans_constants():
    assert refine_twin.FIRST_ROUND == 10
    assert refine_twin.DROP_RATIO == 3.0
    assert refine_twin.NM_BUDGET == 70
    assert refine_twin.LEADER_MIN == 30


def counted(cost):
    calls = []

    def f(z):
        calls.append(1)
        return cost(z)
    return f, calls


def test_a_near_tie_keeps_both_starts_alive_and_identifies_neither():
    import numpy as np
    f, calls = counted(equal_basins)
    _, _, evals, starts = refine_twin.search(f, np.log(P1_STAGE), [FRONT, REAR])
    alive = [s for s in starts if not s["dropped"]]
    assert len(alive) >= 2                                  # both basins survive round 1
    assert all(len(s["rounds"]) == 2 for s in alive)        # and both get a second round
    found = refine_twin.basins(starts)
    assert refine_twin.identified(found, [FRONT, REAR]) == {FRONT: False, REAR: False}
    assert len(calls) == len(evals) <= 1 + 36 + refine_twin.NM_BUDGET


def clear_leader(z):
    """p3-shaped: one narrow deep basin between the grid's cells, and two grid minima far worse
    (over DROP_RATIO times its first-round best) but within START_RATIO of the grid's best."""
    import numpy as np
    z = np.asarray(z, dtype=float)
    deep = 0.36 + float(np.sum(np.square((z - np.log((0.70, 0.9066))) / np.array([0.06, 0.3]))))
    b = 20.0 + float(np.sum(np.square((z - np.log((0.30, 0.30))) / 0.3)))
    c = 25.0 + float(np.sum(np.square((z - np.log((0.30, 1.6))) / 0.3)))
    return min(deep, b, c)


def test_a_clear_leader_drops_the_others_and_takes_the_rest_of_the_budget():
    import numpy as np
    f, calls = counted(clear_leader)
    far = np.log((1.5, 0.35))                       # a stage fit far from every basin
    best_z, best_c, evals, starts = refine_twin.search(f, far, [FRONT, REAR])
    assert len(starts) == 3
    assert len(starts) >= 2
    lead = starts[0]
    assert not lead["dropped"] and lead["rounds"][0] == refine_twin.FIRST_ROUND
    assert all(s["dropped"] and s["rounds"] == [refine_twin.FIRST_ROUND] for s in starts[1:])
    # the leader is allowed the rest of the budget, at least LEADER_MIN over both rounds
    # (Nelder-Mead may converge before it uses all of it)
    assert lead["allowed"] == [refine_twin.FIRST_ROUND,
                               refine_twin.NM_BUDGET - refine_twin.FIRST_ROUND * len(starts)]
    assert sum(lead["allowed"]) >= refine_twin.LEADER_MIN
    assert lead["evals"] <= sum(lead["allowed"])
    assert np.exp(best_z)[0] == pytest.approx(0.70, rel=0.05)


def test_the_total_never_exceeds_the_budget():
    import numpy as np
    for cost in (p1_shaped, equal_basins, clear_leader, two_valleys):
        for budget in (5, 20, 33, 70):
            for starts in (1, 2, 3):
                f, calls = counted(cost)
                _, _, evals, st = refine_twin.search(f, np.log(P1_STAGE), [FRONT, REAR],
                                                     max_evals=budget, grid=6, starts=starts)
                assert len(calls) == len(evals) <= 1 + 36 + budget, (cost, budget, starts)
                assert sum(s["evals"] for s in st) <= budget


def test_round_two_restarts_from_each_survivors_best_with_the_small_simplex():
    import numpy as np
    for cost, z0 in ((equal_basins, np.log(P1_STAGE)), (clear_leader, np.log((1.5, 0.35)))):
        _, _, evals, starts = refine_twin.search(cost, z0, [FRONT, REAR])
        two = [s for s in starts if len(s["rounds"]) == 2]
        assert two
        for s in two:
            assert s["round2_from"] == pytest.approx(s["round1_end"])
            assert s["round2_step"] == 0.05
            assert not np.allclose(s["round2_from"], s["start"])     # never the original start
            # round 1's end is the best of its own evaluations
            assert s["round1_cost"] <= s["start_cost"]
