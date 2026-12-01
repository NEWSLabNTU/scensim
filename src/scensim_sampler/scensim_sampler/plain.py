"""Whether a proposal's weights are exact (roadmap 092 K7, sample-record.md section 5, "The plain
estimate, when the weights are exact").

The sampler writes the record's `normaliser`: 1 when it drew from a closed-form proposal whose
support is the base's (equal; inside it is enough under a defensive mixture, which covers the
base by itself), so that each weight is the exact ratio of two normalised densities
and the rate can be the plain mean sum(w f) / n; null anywhere else, where the weights carry
constants that only the self-normalised estimate cancels. Decided before drawing, from the
files, conservatively: a case it cannot decide is null, with the first rule that failed and its
variable named. A batch that rejects a draw anyway is null as a whole (the sampler's backstop).
"""
import math

from .dist import Categorical, Constant, Histogram, LogNormal, Normal, Poisson, Uniform
from .expr import Expr
from .plugins.importance import Importance
from .plugins.model import Given, Group, Var

CONTINUOUS = (Normal, LogNormal, Uniform, Histogram)
DISCRETE = (Poisson, Categorical)


def rule(sampler):
    """(1, None) or (None, why)."""
    if sampler.proposal is None:
        return None, "no proposal (a draw from the base: weight 1, the unweighted rate applies)"
    imps = [p for p in sampler.plugins if isinstance(p, Importance)]
    if len(imps) != 1 or len(sampler.plugins) != 1:
        names = ", ".join(p.name for p in sampler.plugins)
        return None, (f"plugins {names}: the plain path needs the proposal's importance plugin "
                      f"alone")
    imp = imps[0]
    base = imp.base_model
    if base.constraints:
        return None, (f"the base's constraint {base.constraints[0].text!r} truncates both "
                      f"densities by constants not computed")
    sc = sampler.scenario
    for param, text in sc.anchor_bindings.items():
        return None, f"parameter {param} is bound to the world's anchor ({text}): a lookup"
    for knob in sc.knob_profiles:
        return None, f"knob profile {knob}: its breakpoints can reject a draw"
    why = _derived(base, set(sampler.knobs) | set(base.knobs))
    if why:
        return None, why
    for old, new in zip(base.entries, imp.proposal_model.entries):
        if old is new:
            continue
        why = _entry(old, new, imp.beta > 0)
        if why:
            return None, why
    return 1, None


def _derived(model, knobs):
    """A derived value whose inputs include a lookup (a knob, an anchor), directly or through
    another derived value."""
    looked = set()
    for name, x in model.derived.items():
        reads = getattr(x, "names", set())
        hit = sorted(r for r in reads
                     if r in knobs or r.startswith("anchor.") or r in looked)
        if hit:
            looked.add(name)
            kind = ("an anchor" if hit[0].startswith("anchor.") else
                    "a knob" if hit[0] in knobs else "a lookup")
            return (f"derived value {name} reads {hit[0]}, {kind}: its inputs include a "
                    f"lookup")
    return None


def _constant(d):
    return all(not isinstance(getattr(d, a, None), Expr)
               for a in ("mean", "sd", "low", "high"))


def _entry(old, new, defensive=False):
    """Why the proposal's entry `new` for the base's `old` does not keep the weights exact, or
    None. The support must be the base's: not wider (a draw the base gives 0 is rejected, a
    truncation not computed) and not narrower (base mass the proposal never reaches drops out
    of sum(w f) / n unseen; 243's review). Under a defensive mixture the base's own share covers
    the base, so only not wider is needed."""
    names = ", ".join(new.names)
    for e in (old, new):
        if isinstance(e, Group):
            return f"{names}: a mixture group (its support is not checked here)"
        if isinstance(e, Given):
            return f"{names}: a given (conditional) variable (its support is not checked here)"
    if not (isinstance(old, Var) and isinstance(new, Var)):
        return f"{names}: not a plain variable"
    b, q = old.dist, new.dist
    for d in (b, q):
        if not _constant(d):
            return f"{names}: an expression parameter (its support depends on the draw)"
    if isinstance(q, Constant) or isinstance(b, Constant):
        if (isinstance(q, Constant) and isinstance(b, Constant)
                and str(q.value) == str(b.value)):
            return None
        return f"{names}: a constant proposal or base, not the same constant on both"
    if isinstance(b, CONTINUOUS) and isinstance(q, CONTINUOUS):
        bs, qs = _interval(b), _interval(q)
        if bs is None:
            return f"{names}: the base's histogram has a gap (its support is not one interval)"
        if qs is None:
            return f"{names}: the proposal's histogram support is not known"
        if qs[0] < bs[0] or qs[1] > bs[1]:
            return (f"{names}: the proposal's support [{qs[0]}, {qs[1]}] is not inside the "
                    f"base's [{bs[0]}, {bs[1]}]")
        if not defensive and (qs[0] > bs[0] or qs[1] < bs[1]):
            return (f"{names}: the base's support is not covered: the proposal's is "
                    f"[{qs[0]}, {qs[1]}], the base's [{bs[0]}, {bs[1]}] (a defensive mixture "
                    f"would cover it)")
        return None
    if type(b) is not type(q):
        return f"{names}: a {q.kind} proposal on a {b.kind} base is not the same family"
    if isinstance(b, Categorical):
        bv = {str(v) for v, p in zip(b.values, b.p) if p > 0}
        extra = sorted(str(v) for v, p in zip(q.values, q.p) if p > 0 and str(v) not in bv)
        if extra:
            return (f"{names}: the proposal's support has {', '.join(extra)}, where the base "
                    f"has no mass")
        qv = {str(v) for v, p in zip(q.values, q.p) if p > 0}
        missing = sorted(bv - qv)
        if missing and not defensive:
            return (f"{names}: the base's support is not covered: the proposal gives "
                    f"{', '.join(missing)} no mass (a defensive mixture would cover it)")
        return None
    # Poisson on Poisson: the same support but for the ranges
    bs, qs = _range(b), _range(q)
    if qs[0] < bs[0] or qs[1] > bs[1]:
        return f"{names}: the proposal's support is not inside the base's"
    if not defensive and (qs[0] > bs[0] or qs[1] < bs[1]):
        return f"{names}: the base's support is not covered (the proposal's range is narrower)"
    return None


def _range(d):
    return d.range if d.range is not None else (-math.inf, math.inf)


def _interval(d):
    """The support of a continuous distribution as [low, high], or None (a gapped histogram)."""
    lo, hi = _range(d)
    if isinstance(d, LogNormal):
        lo = max(lo, 0.0)
    elif isinstance(d, Uniform):
        lo, hi = max(lo, d.low), min(hi, d.high)
    elif isinstance(d, Histogram):
        bins = [(a, b) for (a, b, _), p in zip(d.bins, d.p) if p > 0]
        bins.sort()
        for (_, b0), (a1, _) in zip(bins, bins[1:]):
            if a1 > b0:
                return None
        lo, hi = max(lo, bins[0][0]), min(hi, bins[-1][1])
    return lo, hi
