"""The exact P(cell) under the base (roadmap 092 K7, sample-record.md section 9; 139's review,
2026-12-02): the probability the base model gives a record's cell, so the coverage report can
print the conditional P(failure | cell) = the plain joint / this mass.

A cell attribute's value comes, through the scenario's bindings, from a fixed value (mass 1), a
drawn parameter (a categorical, Poisson or constant variable: its probability), or a derived
value: one over categorical variables only (evaluated over their enumerated values), or an
interval chain on one continuous variable ("a" if x < t1 else ("b" if x < t2 else "c"),
thresholds numeric and increasing, labels strings), whose mass is its CDF within the variable's
own range. The attributes' joint sums, over every combination of the categorical variables they
depend on (a given's parent, a parameter expression's names, a derived value's), the product of
their conditional masses; so two attributes that share an ancestor are not multiplied as if
independent. Anything else is null, naming the first rule that failed and the attribute: a
constraint (it truncates the base by a constant not computed), an anchor binding, a lookup, a
mixture group, a parameter reading a continuous variable, another expression form, more than
MAX_COMBINATIONS combinations, or a cell the base gives no mass."""
import ast
import itertools
import math

from .dist import Categorical, Constant, Histogram, LogNormal, Normal, Poisson, Uniform, _phi
from .expr import Expr
from .plugins.model import Given, Group, Var

MAX_COMBINATIONS = 100_000
CONTINUOUS = (Normal, LogNormal, Uniform, Histogram)


class _Null(Exception):
    pass


def base_model(sampler):
    models = [getattr(p, "base_model", None) or getattr(p, "model", None)
              for p in sampler.plugins]
    if len(sampler.plugins) != 1 or models[0] is None:
        raise _Null("the cell mass needs one model plugin (a model file, or a proposal on one)")
    return models[0]


def fixed_attributes(sampler):
    """The cell attributes to which `mass` gives 1 by construction: those the scenario fixes,
    and those bound to a parameter the base does not draw (the scenario's value in every
    record). Their mass is a probability within this scenario, not a share of a base that other
    scenarios share (issue 256)."""
    sc = sampler.scenario
    try:
        entry = {n for e in base_model(sampler).entries for n in e.names}
    except _Null:
        entry = set()
    out = []
    for a in sc.cell_attributes:
        src = sc.cell_source(a, sampler.derived_ok)
        if src is None:
            continue
        kind, ref = src
        if kind == "fixed" or (kind in ("knob", "parameter") and ref not in entry
                               and ref not in sc.anchor_bindings):
            out.append(a)
    return out


def mass(sampler, cell):
    """(mass, None) or (None, why)."""
    try:
        return _mass(sampler, cell), None
    except _Null as e:
        return None, str(e)


def _mass(sampler, cell):
    model = base_model(sampler)
    if model.constraints:
        raise _Null(f"the base's constraint {model.constraints[0].text!r} truncates it by a "
                    f"constant not computed")
    sc = sampler.scenario
    entry = {n: e for e in model.entries for n in e.names}
    lookups = set(sampler.knobs) | set(getattr(model, "knobs", {}) or {})
    cats, poisson, chains, derived_cats = [], [], [], []
    for a in sc.cell_attributes:
        src = sc.cell_source(a, sampler.derived_ok)
        if src is None:
            raise _Null(f"{a}: no source")
        kind, ref = src
        want = cell.get(a)
        if kind == "fixed":
            if not _same(want, ref):
                raise _Null(f"{a}: the scenario fixes {ref!r}, the cell has {want!r}: no mass")
            continue
        if kind in ("knob", "parameter"):
            if ref in sc.anchor_bindings:
                raise _Null(f"{a}: parameter {ref} is bound to the world's anchor")
            e = entry.get(ref)
            if e is None:
                # not drawn: a given knob's value (#156), else the scenario's default, the same
                # in every record
                have = getattr(sampler, "knob_values", {}).get(ref, sc.parameters[ref][1])
                if not _same(want, have):
                    raise _Null(f"{a}: every record has {have!r}, the cell has {want!r}: "
                                f"no mass")
                continue
            if isinstance(e, Group):
                raise _Null(f"{a}: {ref} is drawn in a mixture group (a multivariate CDF)")
            if isinstance(e, Var) and isinstance(e.dist, Poisson):
                poisson.append((a, e, want))
            elif _discrete(e):
                cats.append((a, ref, want))
            else:
                raise _Null(f"{a}: {ref} is continuous: a cell per value has no mass")
            continue
        x = model.derived.get(ref)
        if not isinstance(x, Expr):
            raise _Null(f"{a}: derived {ref} is not the model's")
        reads = _reads(model, ref)
        hit = sorted(r for r in reads if r in lookups or r.startswith("anchor."))
        if hit:
            raise _Null(f"{a}: derived {ref} reads {hit[0]}, a lookup")
        drawn = {r for r in reads if r in entry}
        if not drawn:
            # a value of the scenario's parameters' defaults alone: the same in every draw
            env = {k: v for k, (_t, v) in sc.parameters.items()}
            if not _same(_derived(model, ref, env), want):
                raise _Null(f"{a}: derived {ref} is {_derived(model, ref, env)!r} in every draw, "
                            f"the cell has {want!r}: no mass")
            continue
        if all(_discrete(entry[r]) for r in drawn):
            derived_cats.append((a, ref, want))
            continue
        chain = _chain(x)
        if chain is None:
            raise _Null(f"{a}: cell expression form not exact (an interval chain on one "
                        f"variable, numeric thresholds increasing, string labels)")
        v, edges, labels = chain
        e = entry.get(v)
        if e is None or isinstance(e, Group):
            raise _Null(f"{a}: {v} is " + ("drawn in a mixture group" if e else "not drawn"))
        if not isinstance(e, Var) or not isinstance(e.dist, CONTINUOUS):
            raise _Null(f"{a}: {v} is not a continuous variable")
        if str(want) not in labels:
            raise _Null(f"{a}: {want!r} is not one of its labels: no mass")
        i = labels.index(str(want))
        chains.append((a, e, edges[i], edges[i + 1]))
    used = [e.name for _, e, _, _ in chains]
    if len(set(used)) < len(used):
        raise _Null("two attributes read one continuous variable")
    # the categorical variables the attributes depend on, and their ancestors
    need = set(r for _, r, _ in cats)
    for _, ref, _ in derived_cats:
        need |= {r for r in _reads(model, ref) if r in entry}
    for a, e, _, _ in chains:
        for r in _param_reads(e):
            if r in entry and not _discrete(entry[r]):
                raise _Null(f"{a}: {e.name}'s parameters read {r}, a continuous variable")
            need.add(r)
    for a, e, _ in poisson:
        if _param_reads(e):
            raise _Null(f"{a}: {e.name}'s parameters read other variables")
    need = _ancestors(need, entry)
    order = [e for e in model.entries if e.names[0] in need]
    supports = [_support(e) for e in order]
    size = math.prod(len(s) for s in supports)
    if size > MAX_COMBINATIONS:
        raise _Null(f"too many categorical ancestors ({len(order)}, {size} combinations)")
    total = 0.0
    for combo in itertools.product(*supports):
        env, p = {}, 1.0
        for e, v in zip(order, combo):
            env[e.names[0]] = v
            p *= math.exp(e.logpdf(env)) if p else 0.0
            if p == 0.0:
                break
        if p == 0.0:
            continue
        if any(not _same(env[r], want) for _, r, want in cats):
            continue
        if any(not _same(_derived(model, ref, env), want) for _, ref, want in derived_cats):
            continue
        for _, e, lo, hi in chains:
            p *= _interval(e.dist, lo, hi, env)
        total += p
    # one factor per Poisson variable, however many attributes read it (139's review)
    by_var = {}
    for _, e, want in poisson:
        by_var.setdefault(e.name, (e, []))[1].append(want)
    for e, wants in by_var.values():
        if any(not _same(w, wants[0]) for w in wants[1:]):
            raise _Null(f"{e.name}: its attributes want {sorted(set(map(str, wants)))}: no mass")
        try:
            k = float(wants[0])
            total *= math.exp(e.dist.logpdf(int(k), {})) if k == int(k) else 0.0
        except (TypeError, ValueError):
            total = 0.0
    if not total > 0:
        raise _Null("the base gives this cell no mass")
    return total


def _same(a, b):
    """Two cell values alike: numbers as numbers (a drawn 1.0 and a cell "1"), else as text."""
    try:
        return float(a) == float(b)
    except (TypeError, ValueError):
        return str(a) == str(b)


def _discrete(e):
    if isinstance(e, Given):
        return all(isinstance(d, (Categorical, Constant)) for d in e.cases.values())
    return isinstance(e, Var) and isinstance(e.dist, (Categorical, Constant))


def _support(e):
    if isinstance(e, Given):
        vals = []
        for d in e.cases.values():
            for v in _dist_values(d):
                if v not in vals:
                    vals.append(v)
        return vals
    return _dist_values(e.dist)


def _dist_values(d):
    if isinstance(d, Constant):
        return [d.value]
    return [v for v, p in zip(d.values, d.p) if p > 0]


def _param_reads(e):
    out = set()
    for a in ("mean", "sd", "low", "high"):
        x = getattr(e.dist, a, None)
        if isinstance(x, Expr):
            out |= x.names
    return out


def _ancestors(names, entry):
    out, todo = set(), list(names)
    while todo:
        n = todo.pop()
        if n in out or n not in entry:
            continue
        e = entry[n]
        if not _discrete(e):
            raise _Null(f"{n}: an ancestor of the cell that is not categorical")
        out.add(n)
        if isinstance(e, Given):
            todo.append(e.given)
        todo.extend(_param_reads(e) if isinstance(e, Var) else ())
    return out


def _reads(model, ref, seen=None):
    """The names derived value `ref` reads, through other derived values."""
    seen = set() if seen is None else seen
    out = set()
    for r in model.derived[ref].names:
        if r in model.derived and r not in seen:
            seen.add(r)
            out |= _reads(model, r, seen)
        else:
            out.add(r)
    return out


def _derived(model, ref, env):
    env = dict(env)
    for r in model.derived[ref].names:
        if r in model.derived and r not in env:
            env[r] = _derived(model, r, env)
    return model.derived[ref](env)


def _chain(x):
    """(variable, edges [-inf, t1, ..., inf], labels) of an interval chain, or None."""
    edges, labels, var, n = [-math.inf], [], None, x.tree
    while isinstance(n, ast.IfExp):
        t = n.test
        if not (isinstance(t, ast.Compare) and len(t.ops) == 1
                and isinstance(t.ops[0], (ast.Lt, ast.LtE)) and isinstance(t.left, ast.Name)
                and isinstance(t.comparators[0], ast.Constant)
                and isinstance(t.comparators[0].value, (int, float))
                and not isinstance(t.comparators[0].value, bool)):
            return None
        if var is None:
            var = t.left.id
        if t.left.id != var or not (isinstance(n.body, ast.Constant)
                                    and isinstance(n.body.value, str)):
            return None
        th = float(t.comparators[0].value)
        if th <= edges[-1]:
            return None
        edges.append(th)
        labels.append(n.body.value)
        n = n.orelse
    if var is None or not (isinstance(n, ast.Constant) and isinstance(n.value, str)):
        return None
    labels.append(n.value)
    edges.append(math.inf)
    if len(set(labels)) < len(labels):
        return None
    return var, edges, labels


def _cdf(d, x, env):
    if x == -math.inf:
        return 0.0
    if x == math.inf:
        return 1.0
    if isinstance(d, Normal):
        m, s = d._ms(env)
        return _phi((x - m) / s)
    if isinstance(d, LogNormal):
        if x <= 0:
            return 0.0
        mu, sg = d._mu_sigma(env)
        return _phi((math.log(x) - mu) / sg)
    if isinstance(d, Uniform):
        lo, hi = d._lh(env)
        return min(1.0, max(0.0, (x - lo) / (hi - lo)))
    return sum(p * min(1.0, max(0.0, (x - a) / (b - a))) for (a, b, _), p in zip(d.bins, d.p))


def _interval(d, lo, hi, env):
    """P(lo <= x < hi) under d within its own range (thresholds clipped to it)."""
    rlo, rhi = d.range if d.range is not None else (-math.inf, math.inf)
    a, b = max(lo, rlo), min(hi, rhi)
    if not b > a:
        return 0.0
    z = _cdf(d, rhi, env) - _cdf(d, rlo, env)
    return (_cdf(d, b, env) - _cdf(d, a, env)) / z if z > 0 else 0.0
