"""The search (purpose B, roadmap 092 K11): the cross-entropy method over one cell of a scenario,
each generation a proposal file, stepped from outside, and the rate from a fresh stage.

    scensim-sample search init spec.yaml -o dir      # g0 and its draws (g0.yaml, g0.jsonl)
    scensim-sample search next dir --outcomes g0.out.jsonl   # refit: g1 (or the fresh stage)
    scensim-sample search report dir                 # the estimate and the failures found

The method is de Boer, Kroese, Mannor and Rubinstein, "A Tutorial on the Cross-Entropy
Method" (Annals of OR 134, 2005): draw N from the current density, take the most critical
fraction rho by the score as the elite, set the level gamma_t to the elite's least critical
score (never past the failure threshold), and refit the density to the elite, each sample
weighted by base / the density it was drawn from; smooth the update by alpha. Each generation is
drawn from the defensive mixture (1 - beta) g_t + beta base (Hesterberg 1995), through the
importance plug-in's `defensive:`. When the level reaches the threshold, after the last
generation, or when the level has not moved for STALL generations (issue 162), N fresh draws
from the last mixture give the estimate, with the plain likelihood-ratio estimator: the
generations chose their densities from their own draws, so an estimate from them is biased,
and is reported only as a diagnostic.

Only a search whose level reached the threshold, and whose fresh failures weigh less than 1
on average, presents its fresh estimate as the rate (issue 162). A failures' mean weight of 1
or more says the proposal finds failures no more often than the base: the estimate is then no
better than plain Monte Carlo of the same N, and its normal interval hides how skewed it is.
Such a search, and one stopped by the cap or a stall, is "not converged": its report gives the
fresh estimate as a diagnostic only, and `search next <dir> --fallback mc N` draws N records
from the base whose plain Monte Carlo rate (Clopper-Pearson) it then presents.

The weights must be exact density ratios for the plain estimator. A range's truncation is
renormalised by the distributions themselves (scensim_sampler.dist). Constraints are not: they
draw from base 1_C / Z_b and from q 1_C / Z_q, so the weight is (base / q) (Z_q / Z_b). Both
acceptance probabilities are estimated by drawing (constraints need no simulation), and the
record carries the ratio as `search.normaliser`, with the binomial errors in the estimate's
standard error.

The search's own sums (refit's weighted moments, the plain estimate) are math.fsum, correctly
rounded on any host: through np.dot they took the BLAS library's and kernel's summation order,
and K11e's g1 sd differed by an ulp between two hosts (issue 168). The search records the host's
BLAS fingerprint (scensim_sampler.fingerprint) in its state, and a step or report on a host
whose fingerprint differs warns (FingerprintWarning) and says which parts differ.

A score is lower for more critical, and a run fails when its score is at most the threshold
(K11: the closest gap, box to box, at most 0 m). The parameters are fixed (092, "K11's plan").
"""
import hashlib
import json
import math
import os
import warnings
from pathlib import Path

import numpy as np
import yaml

from . import fingerprint as FP, record as R
from .dist import Categorical, LogNormal, Normal, SpecError, Uniform
from .expr import Expr
from .plugins.joint import Joint
from .plugins.model import Var
from .sampler import Sampler

RHO, ALPHA, BETA, MAX_GENERATIONS, FLOOR = 0.1, 0.7, 0.1, 20, 0.01
# Issue 162: two levels within LEVEL_TIE are the same level (only when levels are compared: the
# elite stays s <= gamma), and a level unmoved for STALL generations stops the search. 5 was
# chosen so that K11e, which held its level for 4 generations (g3 to g7, 0.5205 m) before it
# reached the threshold at g8, passes; the cs1_illumination cells, unmoved from g1, stop at g6.
LEVEL_TIE, STALL = 1e-9, 5
SD_FLOOR = 1e-3        # a refitted sd never below this share of the base's: the density stays one
ACCEPTANCE_DRAWS = 100_000
Z95 = 1.959963984540054
STATE = "state.json"
SPEC_KEYS = {"search", "id", "scenario", "model", "variables", "n", "seed", "threshold", "knobs",
             "acceptance_draws", "map", "explore"}


class FingerprintWarning(UserWarning):
    """A step or report runs on a host whose BLAS fingerprint differs from the search's (issue
    168)."""


def _check_fingerprint(state, what):
    """The keys of this host's fingerprint that differ from the search's, warned about."""
    diff = FP.differs(state.get("fingerprint"), FP.blas())
    if diff:
        warnings.warn(FingerprintWarning(
            f"search {state['id']}: {what} on a host whose BLAS fingerprint differs from the "
            f"one the search started on ({', '.join(diff)}): the search's own sums do not "
            f"depend on it (math.fsum), but host-dependent arithmetic elsewhere (libm, numpy's "
            f"CPU-dispatched loops) may move a value by an ulp; started on "
            f"{FP.text(state['fingerprint'])}, here {FP.text(FP.blas())}"), stacklevel=3)
    return diff


class SearchError(SpecError):
    pass


# -- the spec ---------------------------------------------------------------------------------

def read_spec(path):
    path = Path(path)
    data = path.read_bytes()
    doc = yaml.safe_load(data)
    where = str(path)
    if not isinstance(doc, dict) or doc.get("search") != 1:
        raise SearchError(f"{where}: `search: 1` (the format's version) is required")
    extra = set(doc) - SPEC_KEYS
    if extra:
        raise SearchError(f"{where}: unknown {sorted(extra)} (a search has "
                          f"{', '.join(sorted(SPEC_KEYS))})")
    if not isinstance(doc.get("id"), str) or not doc["id"].strip() or "/" in doc["id"]:
        raise SearchError(f"{where}: id is a name (no /)")
    if not isinstance(doc.get("scenario"), str):
        raise SearchError(f"{where}: scenario is the path of a distribution file, or of a "
                          f"scenario with model:")
    v = doc.get("variables")
    if not isinstance(v, list) or not v or not all(isinstance(x, str) for x in v) \
            or len(set(v)) != len(v):
        raise SearchError(f"{where}: variables is a non-empty list of the base's variable names")
    for k, lo in (("n", 2), ("seed", 0)):
        x = doc.get(k)
        if isinstance(x, bool) or not isinstance(x, int) or x < lo:
            raise SearchError(f"{where}: {k} is an integer >= {lo}")
    th = doc.get("threshold", 0.0)
    if isinstance(th, bool) or not isinstance(th, (int, float)) or not math.isfinite(th):
        raise SearchError(f"{where}: threshold is a number (a run fails at a score at most it)")
    m = doc.get("acceptance_draws", ACCEPTANCE_DRAWS)
    if isinstance(m, bool) or not isinstance(m, int) or m < 1000:
        raise SearchError(f"{where}: acceptance_draws is an integer >= 1000")
    knobs = doc.get("knobs") or {}
    if not isinstance(knobs, dict):
        raise SearchError(f"{where}: knobs is {{name: value}}")
    ex = doc.get("explore")
    if ex is not None and not (isinstance(ex, dict) and set(ex) == {"id", "cell"}
                               and all(isinstance(ex[k], str) and ex[k] for k in ex)):
        raise SearchError(f"{where}: explore is {{id, cell}}, each a non-empty string: the "
                          f"explore whose cell this is (written by scensim-sample explore)")
    base = path.parent
    return {"id": doc["id"], "explore": ex, "scenario": (base / doc["scenario"]).resolve(),
            "model": (base / doc["model"]).resolve() if doc.get("model") else None,
            "model_as_written": doc.get("model"),
            "scenario_as_written": doc["scenario"],
            "variables": list(v), "n": doc["n"], "seed": doc["seed"], "threshold": float(th),
            "knobs": knobs, "acceptance_draws": m,
            # the map whose anchors the scenario binds (its anchors.resolved.json, checked
            # against the map's digest), as `scensim run` reads them for a project's map
            "map": (base / doc["map"]).resolve() if doc.get("map") else None,
            "sha256": hashlib.sha256(data).hexdigest(), "path": path.resolve()}


def _sampler(spec, proposal=None):
    anchors = None
    if spec["map"] is not None:
        from . import anchors as A
        f = spec["map"] / A.RESOLVED
        if not f.is_file():
            raise SearchError(f"{spec['map']}: no {A.RESOLVED} (the map's resolved anchors)")
        try:
            anchors = A.merge(None, A.load_resolved(f, map_dir=spec["map"]))
        except A.AnchorError as e:
            raise SearchError(str(e)) from None
    s = Sampler.from_file(spec["scenario"], model=spec["model"], proposal=proposal,
                          knobs=spec["knobs"] or None, anchors=anchors)
    if spec["model_as_written"]:
        # the base's id is the model's path as the spec writes it, not where this host keeps
        # it: the id is part of the record's identity
        base = dict(s.base, id=spec["model_as_written"])
        s.base = base
        for p in s.plugins:
            if getattr(p, "base", None) is not None:
                p.base = base
    return s


def _joint(sampler):
    for p in sampler.plugins:
        if isinstance(p, Joint):
            return p
    raise SearchError("a search explores a fitted base model (scensim.sampler:joint), and "
                      "this scenario's distributions have none")


# -- the searched family ----------------------------------------------------------------------

def _const(p):
    return None if isinstance(p, Expr) else p


def initial(model, names):
    """{name: theta} for the searched variables, from the base: a normal or log-normal keeps its
    kind and range, a uniform stays uniform in g0 and becomes a normal within its range from g1
    (refit), a categorical keeps its values. Anything else is refused by name."""
    by = {e.names: e for e in model.entries}
    theta = {}
    for n in names:
        e = by.get((n,))
        if e is None:
            grouped = any(n in e2.names for e2 in model.entries)
            raise SearchError(f"{n}: " + ("drawn in a joint group, which K11 does not search"
                                          if grouped else
                                          f"not a variable of the base {model.where}"))
        if not isinstance(e, Var):
            raise SearchError(f"{n}: conditional (given), which K11 does not search")
        if e.latent:
            raise SearchError(f"{n}: latent, which K11 does not search")
        d = e.dist
        rng = list(d.range) if d.range is not None else None
        if isinstance(d, (Normal, LogNormal)):
            m, s = _const(d.mean), _const(d.sd)
            if m is None or s is None:
                raise SearchError(f"{n}: its {d.kind} reads other values; K11 searches only "
                                  f"constant parameters")
            theta[n] = {"kind": d.kind, "mean": m, "sd": s, "range": rng}
        elif isinstance(d, Uniform):
            lo, hi = _const(d.low), _const(d.high)
            if lo is None or hi is None:
                raise SearchError(f"{n}: its uniform reads other values; K11 searches only "
                                  f"constant parameters")
            # g0 keeps the uniform, the base itself (092 K11e; K11d's centred normal put less
            # mass where failures live); refit turns it into a normal within its range from g1,
            # starting from the uniform's own mean and sd
            theta[n] = {"kind": "uniform", "mean": (lo + hi) / 2,
                        "sd": (hi - lo) / math.sqrt(12.0), "range": [lo, hi]}
        elif isinstance(d, Categorical):
            if len(d.values) * FLOOR >= 1:
                raise SearchError(f"{n}: {len(d.values)} categories leave no room above the "
                                  f"floor {FLOOR}")
            theta[n] = {"kind": "categorical", "values": list(d.values), "p": list(d.p)}
        else:
            raise SearchError(f"{n}: a {d.kind}, which K11 does not search (normal, log-normal, "
                              f"uniform, categorical)")
    return theta


def _floor(p):
    k = len(p)
    return [FLOOR + (1.0 - k * FLOOR) * x for x in p]


def refit(theta, theta0, values, weights):
    """The weighted elite's moments (frequencies for a categorical), smoothed by alpha."""
    # math.fsum throughout (issue 168): correctly rounded, so no host's BLAS or SIMD order
    w = [float(x) for x in weights]
    s = math.fsum(w)
    w = [x / s for x in w]
    out = {}
    for n, th in theta.items():
        x = [v[n] for v in values]
        if th["kind"] == "categorical":
            f = [math.fsum(wi for wi, xi in zip(w, x) if str(xi) == str(c))
                 for c in th["values"]]
            p = [ALPHA * a + (1 - ALPHA) * b for a, b in zip(f, th["p"])]
            s = math.fsum(p)
            out[n] = dict(th, p=_floor([q / s for q in p]))
            continue
        xa = [float(v) for v in x]
        m = math.fsum(wi * xi for wi, xi in zip(w, xa))
        sd = math.sqrt(max(math.fsum(wi * (xi - m) ** 2 for wi, xi in zip(w, xa)), 0.0))
        m = ALPHA * m + (1 - ALPHA) * th["mean"]
        sd = max(ALPHA * sd + (1 - ALPHA) * th["sd"], SD_FLOOR * theta0[n]["sd"])
        if th["kind"] == "lognormal" and m <= 0:
            raise SearchError(f"{n}: the refitted log-normal's mean is {m}, not > 0")
        kind = "normal" if th["kind"] == "uniform" else th["kind"]
        out[n] = dict(th, kind=kind, mean=m, sd=sd)
    return out


def proposal_doc(sid, t, base_rel, theta):
    variables = []
    for n, th in theta.items():
        if th["kind"] == "categorical":
            variables.append({"name": n, "categorical": dict(zip(th["values"], th["p"]))})
        elif th["kind"] == "uniform":
            lo, hi = th["range"]
            variables.append({"name": n, "uniform": {"low": lo, "high": hi}})
        else:
            v = {"name": n, th["kind"]: {"mean": th["mean"], "sd": th["sd"]}}
            if th["range"] is not None:
                v["range"] = list(th["range"])
            variables.append(v)
    return {"proposal": 1, "name": f"{sid}.g{t}", "base": base_rel, "defensive": BETA,
            "variables": variables}


# -- drawing ----------------------------------------------------------------------------------

def _seed(seed, *key):
    return int(np.random.SeedSequence(seed, spawn_key=key).generate_state(1)[0])


def _truncates(sampler):
    sc = sampler.scenario
    models = [p.model for p in sampler.plugins if hasattr(p, "model")]
    return bool(any(m.constraints for m in models) or sc.anchor_bindings or sc.knob_profiles)


def acceptance(sampler, m, seed):
    """(Z, draws): the share of `m` draws the constraints (and the base's support) accept."""
    if not _truncates(sampler):
        return 1.0, 0
    ok = 0
    rng = np.random.Generator(np.random.PCG64(np.random.SeedSequence(seed)))
    for i in range(m):
        values = {}
        for p in sampler.plugins:
            env = dict(sampler.knobs)
            env.update(values)
            values.update(p.draw(rng, i, env))
        ok += not sampler._finish(values)[4]
    if ok == 0:
        raise SearchError(f"none of {m} draws passes the constraints")
    return ok / m, m


def _rel_err(z, m):
    return 0.0 if m == 0 else math.sqrt((1 - z) / (z * m))


def draw_stage(spec, out, state, t, stage):
    """Draw generation t's records (stage cross_entropy or fresh) from g<t>.yaml's mixture."""
    prop = out / f"g{t}.yaml"
    s = _sampler(spec, proposal=prop)
    zq, mq = acceptance(s, spec["acceptance_draws"], _seed(spec["seed"], t, 2))
    norm = zq / state["z_base"]
    key = (t,) if stage == "cross_entropy" else (t, 1)
    batch = s.draw(n=spec["n"], seed=_seed(spec["seed"], *key))
    recs, cells = [], set()
    for r in batch.records:
        # the scenario's path as the spec writes it, not this host's (not part of the identity,
        # but what a run's outcome.json names; 133)
        # the record's own normaliser stays null (version 1): search.normaliser applies
        block = {"id": spec["id"], "generation": t, "stage": stage, "normaliser": norm}
        if spec.get("explore"):
            block["explore"] = spec["explore"]   # step 8: the explore and its cell
        r = dict(r, search=block, normaliser=None,
                 scenario=dict(r["scenario"], path=spec["scenario_as_written"]))
        r.pop("id")
        r["id"] = R.record_id(r)
        recs.append({k: r[k] for k in R.KEYS if k in r})
        cells.add(json.dumps(r["cell"], sort_keys=True))
    if len(cells) > 1:
        raise SearchError(f"a search is one cell, and generation {t} drew {len(cells)}: fix the "
                          f"cell's attributes (knobs, or scensim.cell.<attribute>)")
    name = f"g{t}.jsonl" if stage == "cross_entropy" else "fresh.jsonl"
    _write(out / name, "".join(json.dumps(r, sort_keys=True) + "\n" for r in recs))
    return {"generation": t, "stage": stage, "records": name, "proposal": prop.name,
            "proposal_sha256": hashlib.sha256(prop.read_bytes()).hexdigest(),
            "z_proposal": zq, "z_proposal_draws": mq, "normaliser": norm,
            "rejected": batch.rejected}


def _write(path, text):
    Path(path).write_text(text)


def _dump(obj):
    return json.dumps(obj, sort_keys=True, indent=1) + "\n"


def _write_proposal(out, t, spec, state, theta):
    doc = proposal_doc(spec["id"], t, state["base_rel"], theta)
    _write(out / f"g{t}.yaml", yaml.safe_dump(doc, sort_keys=False))


# -- the steps --------------------------------------------------------------------------------

def init(spec_path, out):
    spec = read_spec(spec_path)
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise SearchError(f"{out}: not empty; a search starts in a new directory")
    out.mkdir(parents=True, exist_ok=True)
    base = _sampler(spec)
    joint = _joint(base)
    theta = initial(joint.model, spec["variables"])
    zb, mb = acceptance(base, spec["acceptance_draws"], _seed(spec["seed"], 0, 3))
    state = {"state": 1, "id": spec["id"], "spec": os.path.relpath(spec["path"], out.resolve()),
             "spec_sha256": spec["sha256"],
             "base_rel": os.path.relpath(Path(joint.path).resolve(), out.resolve()),
             "base": joint.base,
             "parameters": {"rho": RHO, "alpha": ALPHA, "beta": BETA,
                            "max_generations": MAX_GENERATIONS, "floor": FLOOR,
                            "sd_floor": SD_FLOOR, "n": spec["n"],
                            "threshold": spec["threshold"]},
             "z_base": zb, "z_base_draws": mb, "theta0": theta, "theta": theta,
             "generations": [], "failures": [], "phase": "cross_entropy", "stop": None,
             "fingerprint": FP.blas()}     # issue 168: the host the search started on
    _write_proposal(out, 0, spec, state, theta)
    try:
        state["generations"].append(draw_stage(spec, out, state, 0, "cross_entropy"))
    except Exception:
        (out / "g0.yaml").unlink()       # a refused start leaves the directory as it was
        raise
    _write(out / STATE, _dump(state))
    return state


def read_outcomes(path, records):
    """{record id: (score or None, error, outcome)} for every record, from a JSONL of
    {record, outcome}."""
    ids = {r["id"] for r in records}
    got = {}
    for i, line in enumerate(Path(path).read_text().splitlines()):
        if not line.strip():
            continue
        row = json.loads(line)
        if not isinstance(row, dict) or "record" not in row or "outcome" not in row:
            raise SearchError(f"{path}: line {i + 1}: {{record, outcome}}")
        rid = row["record"]["id"] if isinstance(row["record"], dict) else row["record"]
        if rid not in ids:
            raise SearchError(f"{path}: line {i + 1}: record {rid} is not this stage's")
        o = row["outcome"] or {}
        sc = o.get("score")
        if sc is not None and (isinstance(sc, bool) or not isinstance(sc, (int, float))
                               or not math.isfinite(sc)):
            raise SearchError(f"{path}: line {i + 1}: score is a number, not {sc!r}")
        got[rid] = (None if o.get("error") else sc, bool(o.get("error")), o)
    missing = ids - set(got)
    if missing:
        raise SearchError(f"{path}: {len(missing)} of {len(ids)} records have no outcome "
                          f"(first: {sorted(missing)[0]})")
    return got


def _note_debug(state, got):
    """Issue 234: the debug options any row carries (a run whose pilot read the ground truth:
    the batch search's aeb_ttc on the walker's true box until scensim issue 225). The search still
    steers on them; its report says debug."""
    seen = set(state.get("debug_options") or ())
    for _, _, o in got.values():
        seen.update(o.get("debug") or ())
    if seen:
        state["debug_options"] = sorted(seen)


def _records(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()]


# 183's one-sided 95 % split (Bonferroni): the failure share at ALPHA_F, each acceptance at ALPHA_Z
ALPHA_F, ALPHA_Z = 0.025, 0.0125


def _betacf(a, b, x):
    """The continued fraction of the regularised incomplete beta (modified Lentz)."""
    tiny, qab, qap, qam = 1e-300, a + b, a + 1.0, a - 1.0
    c, d = 1.0, 1.0 - qab * x / qap
    d = 1.0 / (d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 10000):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / c
        c = c if abs(c) > tiny else tiny
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / c
        c = c if abs(c) > tiny else tiny
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-15:
            return h
    raise ArithmeticError("the incomplete beta did not converge")


def _betainc(a, b, x):
    """I_x(a, b), the regularised incomplete beta."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    lb = (math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b)
          + a * math.log(x) + b * math.log1p(-x))
    if x < (a + 1.0) / (a + b + 2.0):
        return math.exp(lb) * _betacf(a, b, x) / a
    return 1.0 - math.exp(lb) * _betacf(b, a, 1.0 - x) / b


def _beta_quantile(a, b, q):
    """x with I_x(a, b) = q, by bisection (to 1e-15)."""
    lo, hi = 0.0, 1.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if _betainc(a, b, mid) < q:
            lo = mid
        else:
            hi = mid
        if hi - lo < 1e-15:
            break
    return 0.5 * (lo + hi)


def clopper_pearson(k, n, alpha):
    """(lower, upper): Clopper-Pearson's one-sided bounds at `alpha` each for k of n."""
    lo = 0.0 if k == 0 else _beta_quantile(k, n - k + 1, alpha)
    hi = 1.0 if k == n else _beta_quantile(k + 1, n - k, 1.0 - alpha)
    return lo, hi


def _normaliser_bounds(z_q, m_q, z_b, m_b):
    """(low, high) of Z_q / Z_b at ALPHA_Z for each acceptance, or None: taken as exact (no
    counts given, or both acceptances exact: no constraints draw)."""
    if z_q is None or z_b is None:
        return None
    def side(z, m):
        if not m:
            return z, z
        k = round(z * m)
        return clopper_pearson(k, m, ALPHA_Z)
    (ql, qh), (bl, bh) = side(z_q, m_q), side(z_b, m_b)
    return ql / bh, qh / bl


def plain_estimate(log_w, normaliser, failed, rel_err, *, cap=None, z_q=None, m_q=None,
                   z_b=None, m_b=None):
    """The plain likelihood-ratio estimate {p, se, interval, interval_method, interval_exact,
    interval_normal, upper_exact, n_eff, max_weight} (issue 183).

    `upper_exact` is a rigorous one-sided 95 % upper bound at any failure count k: every weight
    before the normaliser is at most `cap` (the defensive mixture's 1 / beta), so
    p <= cap (Z_q / Z_b) q(F), q(F) the proposal's own failure share, bounded by Clopper-Pearson
    for k of n at ALPHA_F; the normaliser's two acceptances by Clopper-Pearson at ALPHA_Z each
    (`z_q`, `m_q`, `z_b`, `m_b`; without them it is taken as exact). It is loose: it charges
    every failure the largest weight. Without `cap` there is none.

    At k = 0 the normal interval is [0, 0], which is no answer: the interval is [0, upper_exact],
    exact (None without `cap`). At k >= 1 the interval is the normal (delta-method) one,
    p +- 1.96 se, approximate; with counts its ends are widened by the normaliser's bounds
    instead of `rel_err`; an upper end past `upper_exact` is clipped there."""
    # math.fsum and math.exp throughout (issue 168): the same on any host's BLAS and SIMD
    w = [math.exp(float(v)) * normaliser for v in log_w]
    f = [bool(x) for x in failed]
    n = len(w)
    wf = [wi if fi else 0.0 for wi, fi in zip(w, f)]
    swf = math.fsum(wf)
    p = swf / n
    se0 = (math.sqrt(math.fsum((x - p) ** 2 for x in wf) / (n - 1)) / math.sqrt(n)
           if n > 1 else math.inf)
    se = math.sqrt(se0 ** 2 + (p * rel_err) ** 2)
    k = sum(f)
    nb = _normaliser_bounds(z_q, m_q, z_b, m_b)
    if nb is None:
        normal = [max(0.0, p - Z95 * se), p + Z95 * se]
        how = "normaliser taken as exact"
    else:
        normal = [max(0.0, p - Z95 * se0) * nb[0] / normaliser,
                  (p + Z95 * se0) * nb[1] / normaliser]
        how = f"normaliser by Bonferroni ({ALPHA_F} / {ALPHA_Z} / {ALPHA_Z})"
    upper = None
    if cap is not None:
        upper = cap * (normaliser if nb is None else nb[1]) * clopper_pearson(k, n, ALPHA_F)[1]
    out = {"n": n, "failures": k, "p": p, "se": se, "interval_normal": normal,
           "upper_exact": upper,
           "n_eff": math.fsum(w) ** 2 / math.fsum(x * x for x in w), "max_weight": max(w),
           # issue 162: the failures' mean weight, p / (k / n); 1 or more and the proposal
           # finds failures no more often than the base
           "failure_mean_weight": swf / k if k else None}
    if k == 0:
        if upper is None:
            return dict(out, interval=None, interval_exact=False,
                        interval_method="0 failures: no bound (the proposal's weight cap is not "
                                        "known here; the search's report has it)")
        return dict(out, interval=[0.0, upper], interval_exact=True,
                    interval_method=f"0 failures: exact one-sided 95 % bound through the weight "
                                    f"cap {cap:.4g}, Clopper-Pearson, {how}")
    method = f"plain likelihood ratio, normal 95 % (delta; approximate), {how}"
    interval = list(normal)
    if upper is not None and interval[1] > upper:
        interval[1] = upper
        method += "; upper end clipped at the exact bound"
    return dict(out, interval=interval, interval_exact=False, interval_method=method)


def _cap(out, gen):
    """The largest weight the stage's proposal can give before the normaliser: 1 / its
    `defensive` share of the base (issue 183), or 1 for a proposal without one."""
    doc = yaml.safe_load((Path(out) / gen["proposal"]).read_text()) or {}
    beta = doc.get("defensive")
    return 1.0 / float(beta) if beta else 1.0


def _estimate(out, gen, state, rows, th):
    """A stage's plain estimate from its scored rows [(record, score)]."""
    rel = math.sqrt(_rel_err(state["z_base"], state["z_base_draws"]) ** 2
                    + _rel_err(gen["z_proposal"], gen["z_proposal_draws"]) ** 2)
    return plain_estimate([r["log_weight"] for r, _ in rows], gen["normaliser"],
                          [s <= th for _, s in rows], rel, cap=_cap(out, gen),
                          z_q=gen["z_proposal"], m_q=gen["z_proposal_draws"],
                          z_b=state["z_base"], m_b=state["z_base_draws"])


def _scored(out, gen, outcomes_path, spec, state):
    recs = _records(out / gen["records"])
    got = read_outcomes(outcomes_path, recs)
    _note_debug(state, got)
    th = spec["threshold"]
    base_model = _joint(_sampler(spec)).model
    rows, errors, avoided = [], 0, set()
    for r in recs:
        sc, err, o = got[r["id"]]
        if sc is None:
            errors += 1
            continue
        rows.append((r, float(sc)))
        # 092 K11e: a walker that went (decision margin < 0) and was avoided (gap > 0): the
        # near-failures a sloped score's elite should climb through
        m, g = o.get("decision_margin"), o.get("closest_gap")
        if m is not None and g is not None and m < 0 and g > th:
            avoided.add(r["id"])
        if sc <= th:
            vals = dict(r["values"], **(r.get("latent") or {}))
            state["failures"].append({"record": r["id"], "generation": gen["generation"],
                                      "stage": gen["stage"], "score": float(sc),
                                      "log_base_density": base_model.logpdf(vals)})
    if not rows:
        raise SearchError(f"generation {gen['generation']}: no run has a score")
    est = _estimate(out, gen, state, rows, th)
    gen.update(outcomes=os.path.relpath(Path(outcomes_path).resolve(), out.resolve()),
               errors=errors, estimate=est, max_weight=est["max_weight"],
               went_avoided=len(avoided))
    gen["_avoided"] = sorted(avoided)
    return rows


def unmoved(levels):
    """Whether `levels`, the last STALL + 1 generations' levels in order, never moved: each
    within LEVEL_TIE of the one before (issue 162)."""
    return (len(levels) == STALL + 1
            and all(abs(a - b) <= LEVEL_TIE for a, b in zip(levels, levels[1:])))


def not_converged(stop, estimate):
    """Why a finished search presents no rate (issue 162), or None when it converged: the level
    reached the threshold and the fresh failures weigh less than 1 on average."""
    if stop != "the level reached the threshold":
        return f"the search stopped ({stop}); its level never reached the threshold"
    mw = (estimate or {}).get("failure_mean_weight")
    if mw is not None and mw >= 1.0:
        return (f"the fresh failures' mean weight {mw:.3g} is at least 1: the proposal finds "
                f"failures no more often than the base")
    return None


def _fallback(out, state, spec, kind, n):
    """Draw the plain Monte Carlo fallback of a search that did not converge: n records from
    the base, weight 1 (issue 162)."""
    if kind != "mc":
        raise SearchError(f"--fallback {kind}: the fallback is mc (plain Monte Carlo)")
    if n < 1:
        raise SearchError(f"--fallback mc {n}: draw at least one record")
    if state["phase"] != "done":
        raise SearchError(f"{out}: the search is not done; a fallback follows its fresh stage")
    if state.get("fallback"):
        raise SearchError(f"{out}: the fallback is drawn already")
    why = not_converged(state["stop"], state.get("estimate"))
    if why is None:
        raise SearchError(f"{out}: the search converged; its fresh stage is the rate")
    t = state["generations"][-1]["generation"] + 1
    batch = _sampler(spec).draw(n=n, seed=_seed(spec["seed"], t, 4))
    recs = []
    for r in batch.records:
        block = {"id": spec["id"], "generation": t, "stage": "fallback_mc", "normaliser": 1.0}
        if spec.get("explore"):
            block["explore"] = spec["explore"]
        r = dict(r, search=block, normaliser=None,
                 scenario=dict(r["scenario"], path=spec["scenario_as_written"]))
        r.pop("id")
        r["id"] = R.record_id(r)
        recs.append({k: r[k] for k in R.KEYS if k in r})
    _write(out / "fallback.jsonl", "".join(json.dumps(r, sort_keys=True) + "\n" for r in recs))
    state["generations"].append({"generation": t, "stage": "fallback_mc",
                                 "records": "fallback.jsonl", "proposal": None,
                                 "normaliser": 1.0, "rejected": batch.rejected})
    state["phase"], state["fallback"] = "fallback", {"kind": "mc", "n": n}
    _write(out / STATE, _dump(state))
    return state


def mc_estimate(failed):
    """Plain Monte Carlo: k of n, weight 1, with Clopper-Pearson's exact two-sided 95 %."""
    k, n = int(sum(failed)), len(failed)
    lo, hi = clopper_pearson(k, n, ALPHA_F)
    return {"n": n, "failures": k, "p": k / n, "se": math.sqrt(k / n * (1 - k / n) / n),
            "interval": [lo, hi], "interval_exact": True,
            "interval_method": "plain Monte Carlo from the base (the fallback), "
                               "Clopper-Pearson 95 %",
            "n_eff": float(n), "max_weight": 1.0, "failure_mean_weight": 1.0 if k else None}


def next_step(out, outcomes_path, fallback=None):
    """Read a stage's outcomes and draw the next; or, with `fallback` ("mc", N) and no
    outcomes, draw a finished, not converged search's plain Monte Carlo fallback."""
    out = Path(out)
    state = json.loads((out / STATE).read_text())
    spec = read_spec((out / state["spec"]).resolve())
    if spec["sha256"] != state["spec_sha256"]:
        raise SearchError(f"{state['spec']}: changed since the search started")
    if fallback is not None:
        return _fallback(out, state, spec, *fallback)
    if state["phase"] == "done":
        raise SearchError(f"{out}: the search is done (search report)")
    if state["phase"] == "fallback":
        gen = state["generations"][-1]
        diff = _check_fingerprint(state, "the fallback is read")
        if diff:
            gen["fingerprint_differs"] = diff
        recs = _records(out / gen["records"])
        got = read_outcomes(outcomes_path, recs)
        _note_debug(state, got)
        th = spec["threshold"]
        rows = [(r, float(got[r["id"]][0])) for r in recs if got[r["id"]][0] is not None]
        if not rows:
            raise SearchError("the fallback: no run has a score")
        for r, sc in rows:
            if sc <= th:
                vals = dict(r["values"], **(r.get("latent") or {}))
                state["failures"].append({"record": r["id"], "generation": gen["generation"],
                                          "stage": gen["stage"], "score": sc,
                                          "log_base_density":
                                          _joint(_sampler(spec)).model.logpdf(vals)})
        est = mc_estimate([sc <= th for _, sc in rows])
        gen.update(outcomes=os.path.relpath(Path(outcomes_path).resolve(), out.resolve()),
                   errors=len(recs) - len(rows), estimate=est, max_weight=1.0)
        state["fallback"]["estimate"] = est
        state["phase"] = "done"
        _write(out / STATE, _dump(state))
        return state
    gen = state["generations"][-1]
    if "outcomes" in gen:
        raise SearchError(f"{out}: generation {gen['generation']} has its outcomes already")
    diff = _check_fingerprint(state, f"generation {gen['generation']} is read")
    if diff:
        gen["fingerprint_differs"] = diff
    rows = _scored(out, gen, outcomes_path, spec, state)
    if state["phase"] == "fresh":
        gen.pop("_avoided", None)
        state["estimate"] = gen["estimate"]
        ce = [g for g in state["generations"] if g["stage"] == "cross_entropy"]
        # the generations' own estimate, each generation's plain estimate averaged: biased by
        # the adaptation, a diagnostic only
        state["diagnostic"] = {"generations_estimate":
                               math.fsum(g["estimate"]["p"] for g in ce) / len(ce),
                               "note": "from the adaptive generations: biased, not the rate"}
        state["phase"] = "done"
        _write(out / STATE, _dump(state))
        return state
    th = spec["threshold"]
    t = gen["generation"]
    scores = sorted(s for _, s in rows)
    k = max(1, math.ceil(RHO * len(rows)))
    gamma = scores[k - 1]
    reached = gamma <= th
    if reached:
        gamma = th
    elite = [(r, s) for r, s in rows if s <= gamma]
    stalled = not reached and unmoved(
        [g["level"] for g in state["generations"][-(STALL + 1):-1]
         if g["stage"] == "cross_entropy"] + [gamma])
    lw = [float(r["log_weight"]) for r, _ in elite]
    top = max(lw)
    w = [math.exp(v - top) for v in lw]
    values = [dict(r["values"], **(r.get("latent") or {})) for r, _ in elite]
    theta = refit(state["theta"], state["theta0"], values, w)
    av = set(gen.pop("_avoided", []))
    gen.update(level=gamma, elite=len(elite),
               elite_went_avoided=sum(1 for r, _ in elite if r["id"] in av))
    state["theta"] = theta
    _write_proposal(out, t + 1, spec, state, theta)
    if reached or stalled or t + 1 >= MAX_GENERATIONS:
        state["stop"] = ("the level reached the threshold" if reached
                         else f"stalled at level {gamma:.6g} (unmoved for {STALL} generations)"
                         if stalled else f"the generation cap ({MAX_GENERATIONS})")
        state["phase"] = "fresh"
        state["generations"].append(draw_stage(spec, out, state, t + 1, "fresh"))
    else:
        state["generations"].append(draw_stage(spec, out, state, t + 1, "cross_entropy"))
    _write(out / STATE, _dump(state))
    return state


def _fresh_estimate(out, state):
    """The fresh stage's estimate read again from its records and outcomes, so a search done
    before issue 183 reports by today's rule (nothing is re-run); None before the fresh stage
    has its outcomes."""
    fresh = [g for g in state["generations"] if g.get("stage") == "fresh"]
    gen = fresh[-1] if fresh else None
    if gen is None or "outcomes" not in gen:
        return state.get("estimate")
    recs = _records(out / gen["records"])
    got = read_outcomes(out / gen["outcomes"], recs)
    rows = [(r, float(got[r["id"]][0])) for r in recs if got[r["id"]][0] is not None]
    return _estimate(out, gen, state, rows, state["parameters"]["threshold"])


def report(out):
    out = Path(out)
    state = json.loads((out / STATE).read_text())
    fails = sorted(state["failures"], key=lambda f: (-f["log_base_density"], f["record"]))
    return {"schema": "scensim.search/2", "id": state["id"], "phase": state["phase"],
            "stop": state["stop"], "parameters": state["parameters"],
            "z_base": state["z_base"],
            "generations": [{k: g.get(k) for k in ("generation", "stage", "level", "elite",
                                                   "errors", "normaliser", "max_weight",
                                                   "went_avoided", "elite_went_avoided")}
                            | {"failures": (g.get("estimate") or {}).get("failures"),
                               "estimate": (g.get("estimate") or {}).get("p")}
                            for g in state["generations"]],
            **_presented(out, state), **_estimand(out, state),
            "diagnostic": state.get("diagnostic"),
            "fingerprint": state.get("fingerprint"),
            "fingerprint_differs": _check_fingerprint(state, "the report is made"),
            "failures": fails,
            # issue 234: rows whose pilot read the ground truth: readable, never cited
            **({"debug": True, "debug_options": state["debug_options"]}
               if state.get("debug_options") else {})}


ESTIMAND_NOTE = ("search.normaliser is against the full base under the spec's knobs, so the rate "
                 "is the joint; it is also P(failure | cell) when the cell's attributes are "
                 "fixed (base mass 1), the only cell a search admits for sure (one set by a "
                 "drawn variable is refused as more than one cell unless every draw lands in "
                 "it); a search rate is reported, not claim evidence (issue 311)")


def _estimand(out, state):
    """What the presented rate estimates (issue 311): the fresh stage's plain mean(w normaliser
    f) and the fallback's k / n are both over the full base under the spec's knobs, so the joint
    P(failure and cell); the note says why it equals the conditional here, and that it is not
    claim evidence. None when no rate is presented."""
    from .coverage import JOINT  # noqa: PLC0415 (coverage imports this module)
    if _presented(out, state)["estimate"] is None:
        return {"estimand": None, "estimand_note": None}
    return {"estimand": JOINT, "estimand_note": ESTIMAND_NOTE}


def _presented(out, state):
    """The report's estimate (issue 162): the fresh stage's when the search converged; when it
    did not, none, or the plain Monte Carlo fallback's once run, with the fresh stage's estimate
    beside it as a diagnostic."""
    e = _fresh_estimate(out, state)
    if state["phase"] != "done" and not state.get("fallback"):
        return {"estimate": e, "converged": None, "not_converged": None,
                "diagnostic_estimate": None, "fallback": None}
    why = not_converged(state["stop"], e)
    if why is None:
        return {"estimate": e, "converged": True, "not_converged": None,
                "diagnostic_estimate": None, "fallback": None}
    fb = state.get("fallback")
    return {"estimate": (fb or {}).get("estimate"), "converged": False, "not_converged": why,
            "diagnostic_estimate": e, "fallback": fb}


DEBUG_BANNER = "DEBUG, not an evaluation"


def print_report(rep, file):
    p = print
    if rep.get("debug"):
        p(f"{DEBUG_BANNER}: its runs' pilot read the ground truth "
          f"({', '.join(rep.get('debug_options') or ())}; issue 234)", file=file)
    p(f"search {rep['id']}: {rep['phase']}" + (f", stopped: {rep['stop']}" if rep["stop"]
                                                else ""), file=file)
    for g in rep["generations"]:
        p(f"  g{g['generation']} {g['stage']}: level {g['level']}, elite {g['elite']}, "
          f"failures {g['failures']}, errors {g['errors']}, normaliser {g['normaliser']:.4g}, "
          f"largest weight {g['max_weight']}"
          + (f", went and avoided {g['went_avoided']} (elite {g['elite_went_avoided']})"
             if g.get("went_avoided") is not None else ""), file=file)
    e = rep["estimate"]
    if rep.get("estimand"):
        p(f"  estimand: {rep['estimand']}; {rep['estimand_note']}", file=file)
    if rep.get("converged") is False:
        p(f"  not converged: {rep['not_converged']}; no rate from the search", file=file)
        d = rep["diagnostic_estimate"]
        if d:
            mw = d.get("failure_mean_weight")
            iv = ("none" if d.get("interval") is None
                  else f"[{d['interval'][0]:.4g}, {d['interval'][1]:.4g}]")
            p(f"  diagnostic, not the rate: the fresh stage's estimate {d['p']:.4g} "
              f"({d['failures']} failures of {d['n']}"
              + ("" if mw is None else f", failures' mean weight {mw:.3g}")
              + f"), interval {iv} ({d['interval_method']})", file=file)
        if e is None:
            p("  for a rate, plain Monte Carlo: scensim-sample search next <dir> "
              "--fallback mc <N>, then run and read its records as a stage", file=file)
        else:
            p(f"  the plain Monte Carlo fallback: failures {e['failures']} of {e['n']}: rate "
              f"{e['p']:.4g}, interval [{e['interval'][0]:.4g}, {e['interval'][1]:.4g}] "
              f"({e['interval_method']})", file=file)
        e = None
    if e:
        iv = ("none" if e.get("interval") is None
              else f"[{e['interval'][0]:.4g}, {e['interval'][1]:.4g}]")
        p(f"  failures {e['failures']} of {e['n']}: rate {e['p']:.4g} (se {e['se']:.3g}), "
          f"interval {iv} ({e['interval_method']}), n_eff {e['n_eff']:.1f}, largest weight "
          f"{e['max_weight']:.4g}", file=file)
        if e.get("upper_exact") is not None and e["failures"] > 0:
            p(f"  exact one-sided 95 % upper bound {e['upper_exact']:.4g} (loose: every "
              f"failure charged the largest weight)", file=file)
        p(f"  diagnostic, not the rate: the generations' own estimate "
          f"{rep['diagnostic']['generations_estimate']:.4g}", file=file)
    p(f"  failures found: {len(rep['failures'])}", file=file)
    for f in rep["failures"][:20]:
        p(f"    {f['record'][:16]} g{f['generation']} {f['stage']}: score {f['score']:.4g}, "
          f"log base density {f['log_base_density']:.3f}", file=file)


__all__ = ["init", "next_step", "report", "read_spec", "plain_estimate", "not_converged"]
