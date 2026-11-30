"""Roadmap 091 W10: refine a fit with the twin in the loop. The twin runs on Isaac for each
candidate, and the error is in the protocol's own quantities: the long-horizon error from
matched starts, since every run starts from rest at the start of its manoeuvre.

    python3 refine_twin.py --logs REAL_LOGS --fitted FITTED.yaml --out REFINED.yaml
        --twin-cmd "CMD" [--only M1,M3,M5,M6,M6b] [--max-evals 80] [--params a,b] [--grid 4]
        [--anchor 1] [--starts 3]

The fit's stages (fit_twin.py) take each parameter from the manoeuvre that shows it most
directly, through simple models. Some parameters those models cannot reach. A rear tyre that
never nears its lateral limit still limits the launch and the braking, and the steady
single-track model misses some of the twin's own behaviour. Here the twin itself decides.
The search runs over the logarithms of the parameters the logs leave open, starting from the fit:
by default the fit's `not_identified` (a friction its axle's points never come near), or
`--params` (dotted names, any of PARAMS). Everything else stays at its stage value. W10's profile
showed why: with the tyres' stiffness free, the twin's cost has a long valley along the rear
stiffness against the rear friction (p1: rear stiffness down 25 % for friction up 25 %), which
the manoeuvres cannot separate, and a refinement slides along it (p2's rear friction to 0.717,
below what the logs show). The stages already fix the stiffnesses (each axle's slip points) and
the latency (the drive unit's replay) to well within that; the twin's own cost barely tells the
latency apart and prefers one far from the stage's, making up for the tyres.

The search first lays a coarse grid (`--grid`, points per axis, 6) over the frictions among
the refined parameters, over GRID_RANGE (fit.FRICTION_SPAN, 0.3 to 1.6), the others at the fit,
and runs Nelder-Mead from the best of the grid and the fit, and from the grid's other local
minima within START_RATIO of it, up to `--starts` (3) in all. A friction outside the span is
reached only by those Nelder-Mead steps. From the fit alone the search fell into a false valley
(issue 215; W12's probe A, main 826451f5's p1: front 0.535 and rear 0.638 at cost 14.45, where
the truth costs 1.36): a rear friction the logs do not identify starts at its lower bound, and
a low front made up for it. A start chosen for one draw would fall into another valley on the
next. At 4 points per axis the grid missed p1's deep basin, which lay between its cells, and
the one start climbed into a shallower basin up the rear, which the probe certified (issue
217: rear 2.294 at 2.0065, where the truth's frictions cost 0.145). So the starts' ends are
merged into basins (within BASIN_TOL), and a parameter is identified only when one basin is
best by BASIN_MARGIN or the basins under that margin agree on it; otherwise it is reported not
identified, whatever the probe says. The grid costs its points (36 at 6 per axis on both
frictions). `--max-evals` is the Nelder-Mead budget for all starts together, spent in rounds:
FIRST_ROUND each, then the starts within DROP_RATIO of the leader one more round and the
leader the rest (issue 217: an even split stopped p3's winning start short of its minimum).

The cost is the mean, over the chosen runs' quantities, of the squared difference from the
real runs' mean in units of 5.3's band half-width. `--twin-cmd` runs the twin: a shell command
given `{fitted}` and `{out}`, which writes runs into `{out}` as twin_runs.py does (Isaac's
environment, so it runs apart from this one).

The refinement is anchored to the stages (W23's p2: with the latency held wrong, the twin in the
loop bent the tyres to pass more bands). Each parameter with a stage interval (fit_twin.py) adds
a term to the cost, `--anchor` times its distance from the stage estimate in units of the
interval's half-width; a lower bound only (a friction the logs do not identify) costs nothing
above the bound.

The drift rule (roadmap 091 W10): the result reports, per refined parameter, its stage value,
its refined value and the change, and flags (`drift_flagged`) every one the refinement moved out
of its stage interval. A refined twin that passes its bands with flagged parameters is not a
good fit: the model cannot hold the car, and the parameters are bent to make up for it.
"""
import argparse
import copy
import itertools
import math
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import minimize

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "protocol"), str(HERE)]
import protocol as protomod  # noqa: E402
import fit  # noqa: E402
import quantities as qmod  # noqa: E402
from compare_runs import load_runs  # noqa: E402

PARAMS = ("vehicle.axle_tires.front.lat_stiff_value", "vehicle.axle_tires.front.tire_friction",
          "vehicle.axle_tires.rear.lat_stiff_value", "vehicle.axle_tires.rear.tire_friction",
          "component.latency")


def get(d, name):
    for k in name.split("."):
        d = d[k]
    return float(d)


def put(d, name, value):
    *path, last = name.split(".")
    for k in path:
        d = d[k]
    d[last] = value


def default_params(fitted):
    """The parameters the logs leave open: the fit's `not_identified`, those of PARAMS only."""
    return [n for n in fitted.get("not_identified") or [] if n in PARAMS]


def anchor_terms(values, stage, intervals):
    """[a] per parameter with an interval: its distance from the stage estimate in half-widths,
    or below a lower bound in 5 % of the bound; nothing above a lower bound."""
    out = []
    for name, v in values.items():
        iv = (intervals or {}).get(name)
        if not iv:
            continue
        lo, hi = iv
        if hi is None:
            out.append(max(0.0, lo - v) / (0.05 * abs(lo)) if lo else 0.0)
        else:
            out.append((v - stage[name]) / max((hi - lo) / 2, 1e-12))
    return out


def drift(stage, refined, intervals):
    """The drift rule: {name: {stage, refined, change, interval, outside}} per refined parameter;
    `change` is relative; `outside` when the refined value is out of the stage interval (None
    when the stage gave none)."""
    out = {}
    for name, v in refined.items():
        s = stage[name]
        iv = (intervals or {}).get(name)
        outside = None
        if iv:
            lo, hi = iv
            outside = bool(v < lo or (hi is not None and v > hi))
        out[name] = {"stage": s, "refined": v, "change": round((v - s) / s, 4) if s else None,
                     "interval": iv, "outside": outside}
    return out


def targets(real, doc):
    """{(manoeuvre, condition, quantity): (mean, half-width)} over the real runs."""
    groups = {}
    for s, st in real:
        key = (s["manoeuvre"], qmod.condition_key(s))
        groups.setdefault(key, []).append((s, qmod.quantities(s, st, doc)))
    out = {}
    for (m, c), runs in groups.items():
        for q in runs[0][1]:
            vals = [r[q] for _, r in runs if r.get(q) is not None]
            b = qmod.band(vals, qmod.resolution(q, runs[0][0])) if vals else None
            if b:
                out[(m, c, q)] = (float(np.mean(vals)), (b[1] - b[0]) / 2)
    return out


def is_constrained(best, probes, rel=0.05, floor=0.005):
    """A parameter the cost pins: at both probes the cost exceeds the best by more than
    max(rel x best, floor), the search's own resolution (fatol 0.01 on the log cost)."""
    margin = max(rel * best, floor)
    return all(c > best + margin for c in probes)


def linear_range(tg, max_ay):
    """targets without the M5 circles whose real lateral acceleration is max_ay or more: the
    stiffness from the tyres' linear range, where the friction does not bind (W10)."""
    keep = {(m, c) for (m, c, q), (mean, _) in tg.items()
            if m == "M5" and q == "lateral_acceleration" and mean < max_ay}
    return {k: v for k, v in tg.items() if k[0] != "M5" or (k[0], k[1]) in keep}


def cost_of(twin, doc, tg, anchor=()):
    total, n, worst = 0.0, 0, (0.0, None)
    for s, st in twin:
        q = qmod.quantities(s, st, doc)
        for name, v in q.items():
            key = (s["manoeuvre"], qmod.condition_key(s), name)
            if key not in tg or v is None or (isinstance(v, float) and math.isnan(v)):
                continue
            mean, half = tg[key]
            e = (v - mean) / max(half, 1e-9)
            total += e * e
            n += 1
            if abs(e) > abs(worst[0]):
                worst = (e, key)
    total += sum(a * a for a in anchor)
    return total / max(n, 1), worst


# the grid's span per kind of parameter (the last dotted name): the tyre stages' own,
# fit.FRICTION_SPAN (0.3 to 1.6, W23's prior; neither the spec nor the rig bounds a friction).
# A friction outside it is found, if at all, only by Nelder-Mead from the grid's best.
GRID_RANGE = {"tire_friction": fit.FRICTION_SPAN}


def grid_points(z0, names, n):
    """The grid's points in log space: n log-spaced values over GRID_RANGE on each axis with a
    range, every other parameter at z0; [] when n < 2 or no parameter has a range."""
    axes = [i for i, name in enumerate(names) if name.rsplit(".", 1)[-1] in GRID_RANGE]
    if n < 2 or not axes:
        return []
    values = [np.linspace(*np.log(GRID_RANGE[names[i].rsplit(".", 1)[-1]]), n) for i in axes]
    out = []
    for combo in itertools.product(*values):
        z = np.array(z0, dtype=float)
        z[axes] = combo
        out.append(z)
    return out


# issue 217: 6 points per axis (a step of x 1.40), and Nelder-Mead from up to 3 of the grid's
# local minima within START_RATIO of its best; a basin is identified only by BASIN_MARGIN
GRID_POINTS = 6
STARTS = 3
START_RATIO = 10.0
BASIN_TOL = 0.05
BASIN_MARGIN = 1.5


def grid_minima(costs, n, k):
    """The indices of a k-axis grid's local minima (lower than each neighbour along every
    axis), the grid's points in itertools.product order, n per axis."""
    out = []
    for i, c in enumerate(costs):
        idx = np.unravel_index(i, (n,) * k)
        low = True
        for ax in range(k):
            for d in (-1, 1):
                j = list(idx)
                j[ax] += d
                if 0 <= j[ax] < n and costs[int(np.ravel_multi_index(j, (n,) * k))] <= c:
                    low = False
        if low:
            out.append(i)
    return out


# issue 217, budget to the leader (plan 48b8ca70): every start runs FIRST_ROUND evaluations;
# a start whose best is over DROP_RATIO times the leader's is dropped; each other survivor gets
# one more round and the leader the rest of NM_BUDGET, all starts together, so the winning
# basin is searched at least LEADER_MIN deep with 3 starts (10 + 70 - 30 - 20). A second round
# restarts from the start's best with a SECOND_STEP simplex, since it resumes inside a basin.
FIRST_ROUND = 10
DROP_RATIO = 3.0
NM_BUDGET = 70
LEADER_MIN = 30
FIRST_STEP = 0.15
SECOND_STEP = 0.05


class _Spent(Exception):
    """A Nelder-Mead round used its evaluations (scipy may ask for a few past maxfev)."""


def search(f, z0, names, max_evals=NM_BUDGET, grid=GRID_POINTS, starts=STARTS,
           ratio=START_RATIO):
    """(best z, best cost, [(cost, z list)], starts): f at z0, then at each grid point, then
    Nelder-Mead from the best of the fit and the grid, and from the grid's other local minima
    within ratio times the best, up to starts in all, in rounds over max_evals evaluations in
    all: FIRST_ROUND each, then (with more than one start) the ones within DROP_RATIO of the
    leader's best one more round each and the leader the rest. Each start is {start,
    start_cost, end, end_cost, evals, rounds, allowed, dropped, round1_end, round1_cost}, with
    round2_from and round2_step when it ran a second; the best first. The best is that of
    every evaluation, which may be a trial point the simplex had not taken."""
    evals = []

    def g(z):
        c = float(f(np.asarray(z, dtype=float)))
        evals.append((c, np.asarray(z, dtype=float).tolist()))
        return c
    z0 = np.asarray(z0, dtype=float)
    g(z0)
    pts = grid_points(z0, names, grid)
    for z in pts:
        g(z)
    first = min(evals, key=lambda e: e[0])
    chosen = [first]
    if pts and starts > 1:
        k = sum(1 for n in names if n.rsplit(".", 1)[-1] in GRID_RANGE)
        gc = [e[0] for e in evals[1:1 + len(pts)]]
        mins = sorted(grid_minima(gc, grid, k), key=lambda i: gc[i])
        for i in mins:
            e = evals[1 + i]
            if len(chosen) >= starts:
                break
            if e[0] <= ratio * first[0] and not np.allclose(e[1], chosen[0][1]):
                chosen.append(e)

    def nm(zs, c0, n, step):
        """Nelder-Mead from zs for at most n evaluations: (best cost, best z, evaluations)."""
        n0 = len(evals)
        zs = np.asarray(zs, dtype=float)
        if n > 0:
            def h(z):
                if len(evals) - n0 >= n:
                    raise _Spent
                return g(z)
            try:
                minimize(h, zs, method="Nelder-Mead",
                         options={"maxfev": n, "xatol": 0.01, "fatol": 0.01,
                                  "initial_simplex": [zs] + [zs + step * e
                                                             for e in np.eye(len(zs))]})
            except _Spent:
                pass
        ce, ze = min([(c0, zs.tolist())] + evals[n0:], key=lambda e: e[0])
        return ce, list(ze), len(evals) - n0

    out = []
    left = max_evals
    r1 = left if len(chosen) == 1 else min(FIRST_ROUND, left // len(chosen))
    for c0, zs in chosen:
        ce, ze, used = nm(zs, c0, r1, FIRST_STEP)
        left -= used
        out.append({"start": list(zs), "start_cost": c0, "end": ze, "end_cost": ce,
                    "evals": used, "rounds": [used], "allowed": [r1], "dropped": False,
                    "round1_end": ze, "round1_cost": ce})
    if len(out) > 1:
        lead = min(range(len(out)), key=lambda i: out[i]["end_cost"])
        others = [i for i in range(len(out)) if i != lead]
        for i in others:
            out[i]["dropped"] = out[i]["end_cost"] > DROP_RATIO * out[lead]["end_cost"]
        for i in [i for i in others if not out[i]["dropped"]] + [lead]:
            s = out[i]
            n = left if i == lead else min(FIRST_ROUND, left)
            if n <= 0:
                continue
            s["round2_from"], s["round2_step"] = list(s["end"]), SECOND_STEP
            ce, ze, used = nm(s["end"], s["end_cost"], n, SECOND_STEP)
            left -= used
            s["end"], s["end_cost"] = ze, ce
            s["evals"] += used
            s["rounds"].append(used)
            s["allowed"].append(n)
    c, z = min(evals, key=lambda e: e[0])
    return np.array(z), c, evals, out


def basins(starts, tol=BASIN_TOL):
    """The starts' ends merged into basins, ends within tol (relative) in every parameter one
    basin: [{z, cost, starts}], cheapest first, each at its cheapest end."""
    out = []
    for i in sorted(range(len(starts)), key=lambda i: starts[i]["end_cost"]):
        z = np.asarray(starts[i]["end"], dtype=float)
        for b in out:
            if np.all(np.abs(z - np.asarray(b["z"])) <= math.log(1.0 + tol)):
                b["starts"].append(i)
                break
        else:
            out.append({"z": z.tolist(), "cost": float(starts[i]["end_cost"]), "starts": [i]})
    for b in out:
        b["starts"].sort()
    return out


def identified(found, names, margin=BASIN_MARGIN, tol=BASIN_TOL):
    """Per parameter, whether the basins name one value: every basin costing under margin
    times the best agrees with the best on it within tol (one basin, or one best by margin)."""
    best = found[0]
    near = [b for b in found if b["cost"] < margin * best["cost"]]
    return {n: all(abs(b["z"][i] - best["z"][i]) <= math.log(1.0 + tol) for b in near)
            for i, n in enumerate(names)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--logs", required=True)
    ap.add_argument("--fitted", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--twin-cmd", required=True)
    ap.add_argument("--protocol", default=str(HERE.parent / "protocol" / "protocol.yaml"))
    ap.add_argument("--only", default="M1,M3,M5,M6,M6b")
    ap.add_argument("--max-evals", type=int, default=NM_BUDGET,
                    help="Nelder-Mead's evaluations for all starts together, in rounds: "
                         "FIRST_ROUND each, then the leader the rest (issue 217)")
    ap.add_argument("--params", default="",
                    help="dotted names to refine (default: the fit's not_identified)")
    ap.add_argument("--probe", type=float, default=0.1,
                    help="after the search, each parameter at the best times (1 -/+ this): it "
                         "is constrained only if the cost rises on both sides (0: no probe)")
    ap.add_argument("--max-ay", type=float, default=None,
                    help="keep only the M5 circles whose real lateral acceleration (m/s^2) is "
                         "below this: the tyres' linear range, for their stiffness")
    ap.add_argument("--grid", type=int, default=GRID_POINTS,
                    help="points per axis of the coarse grid over the frictions before "
                         "Nelder-Mead (GRID_RANGE); 0: Nelder-Mead from the fit alone")
    ap.add_argument("--starts", type=int, default=STARTS,
                    help="Nelder-Mead starts: the best of the fit and the grid, then the grid's "
                         "other local minima within START_RATIO of it (issue 217); 1: one")
    ap.add_argument("--anchor", type=float, default=1.0,
                    help="the stage intervals' weight in the cost; 0: unanchored")
    args = ap.parse_args(argv)
    doc = protomod.load(args.protocol)
    only = [m for m in args.only.split(",") if m]
    real = load_runs(args.logs, only)
    tg = targets(real, doc)
    if args.max_ay is not None:
        tg = linear_range(tg, args.max_ay)
        print(f"M5 circles below {args.max_ay} m/s^2: "
              f"{len({c for m, c, _ in tg if m == 'M5'})}", flush=True)
    base = yaml.safe_load(Path(args.fitted).read_text())
    names = [n for n in args.params.split(",") if n] or default_params(base)
    if not names:
        sys.exit("nothing to refine: the fit identifies every parameter (give --params to refine "
                 "some anyway)")
    print("refining " + ", ".join(names), flush=True)
    stage = {n: get(base, n) for n in names}
    ivs = base.get("intervals") or {}
    if not ivs:
        print("no stage intervals in the fit (fit_twin.py --no-intervals?): unanchored, and the "
              "drift rule has nothing to check", flush=True)
    x0 = np.log([stage[n] for n in names])
    work = Path(tempfile.mkdtemp(prefix="refine_"))
    history = []

    def values(z):
        return {n: round(float(v), 6) for n, v in zip(names, np.exp(z))}

    def candidate(z):
        f = copy.deepcopy(base)
        for n, v in values(z).items():
            put(f, n, v)
        return f

    def evaluate(z):
        f = candidate(z)
        fp = work / f"fitted_{len(history)}.yaml"
        fp.write_text(yaml.safe_dump(f, sort_keys=False))
        out = work / f"twin_{len(history)}"
        cmd = args.twin_cmd.format(fitted=shlex.quote(str(fp)), out=shlex.quote(str(out)))
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True)
        if r.returncode != 0:
            history.append((float("inf"), z.tolist(), None))
            return 1e6
        anchor = [args.anchor ** 0.5 * a for a in anchor_terms(values(z), stage, ivs)]
        c, worst = cost_of(load_runs(out, only), doc, tg, anchor)
        history.append((c, z.tolist(), worst))
        print(f"eval {len(history):3d} cost {c:9.3f} " +
              " ".join(f"{n.split('.', 1)[1]}={v:.4g}" for n, v in values(z).items()) +
              f" worst {worst[0]:+.2f} {worst[1]}", flush=True)
        shutil.rmtree(out, ignore_errors=True)
        return c

    _, _, _, starts = search(evaluate, x0, names, args.max_evals, args.grid, args.starts)
    found = basins(starts)
    ident = identified(found, names)
    def show(z):
        return " ".join(f"{n.split('.', 1)[1]}={v:.4g}" for n, v in values(np.array(z)).items())
    for i, s in enumerate(starts):
        print(f"start {i}: from cost {s['start_cost']:.4f} {show(s['start'])} to "
              f"{s['end_cost']:.4f} {show(s['end'])} in {s['evals']} evaluations "
              f"(rounds {s['rounds']}{', dropped after round 1' if s['dropped'] else ''})",
              flush=True)
    for j, b in enumerate(found):
        print(f"basin {j}: cost {b['cost']:.4f} {show(b['z'])} (starts {b['starts']})",
              flush=True)
    for n in names:
        print(f"basins {n}: {'one value' if ident[n] else 'NOT identified (several basins)'}"
              f" (margin x{BASIN_MARGIN})", flush=True)
    # the best evaluation (a failed twin run costs 1e6 to the search and inf here)
    best = min((h for h in history if h[0] != float("inf")), key=lambda h: h[0])
    # whether the twin's runs constrain each parameter: the cost at the best with that one
    # moved by -/+ probe must rise on both sides by more than the search's own resolution
    constrained = {}
    if args.probe > 0:
        zb = np.array(best[1])
        for i, n in enumerate(names):
            costs = []
            for sgn in (-1.0, 1.0):
                z = zb.copy()
                z[i] += math.log(1.0 + sgn * args.probe)
                costs.append(evaluate(z))
            constrained[n] = is_constrained(best[0], costs) and ident[n]
            print(f"probe {n}: best {best[0]:.4f}, at -/+{args.probe:.0%} "
                  f"{costs[0]:.4f} / {costs[1]:.4f}: "
                  f"{'constrained' if constrained[n] else 'NOT constrained'}"
                  f"{'' if ident[n] else ' (several basins)'}", flush=True)
    refined = candidate(np.array(best[1]))
    # what the refinement constrains is no longer unidentified; what it leaves flat stays so,
    # its refined value only the search's start or wander, reported as at least its bound
    refined["not_identified"] = sorted(
        {n for n in refined.get("not_identified") or [] if n not in names}
        | {n for n in names if constrained.get(n) is False
           and n in (base.get("not_identified") or [])}
        | {n for n in names if not ident[n]})   # several basins (issue 217)
    refined["refine"] = {"cost_start": history[0][0], "cost_end": float(best[0]),
                         "evals": len(history), "runs": only, "params": names,
                         "grid": args.grid, "starts": starts, "basins": found,
                         "identified": ident,
                         "anchor": args.anchor, "probe": args.probe,
                         "constrained": constrained}
    d = drift(stage, values(np.array(best[1])), ivs)
    refined["drift"] = d
    refined["drift_flagged"] = [n for n, r in d.items() if r["outside"]]
    Path(args.out).write_text(yaml.safe_dump(refined, sort_keys=False))
    for n, r in d.items():
        mark = "DRIFT" if r["outside"] else ("ok   " if r["outside"] is False else "n/a  ")
        print(f"{mark} {n:42} stage {r['stage']:<10.5g} refined {r['refined']:<10.5g} "
              f"change {r['change']:+.1%} interval {r['interval']}")
    if refined["drift_flagged"]:
        print(f"the drift rule: {len(refined['drift_flagged'])} parameter(s) moved out of their "
              "stage interval; the bands this twin passes do not make it a good fit")
    shutil.rmtree(work, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
