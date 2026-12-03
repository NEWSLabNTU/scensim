"""The failure archive (testing-framework.md section 2.5; step 8 task 1): MAP-Elites over 2 or 3
descriptors, each bin keeping its most critical run, and the base's mass of each bin.

A **descriptor** is a parameter (a base variable of the record, or a derived value of the model)
or a behaviour (a quantity measured from the run's truth trace, such as the ego's brake onset
delay). Its range [low, high] is cut into `bins` equal bins, fixed before the search; the top edge
belongs to the last bin. A value outside the range, NaN or missing puts the run in the archive's
`outside` list, never into an edge bin. A behaviour descriptor may also declare **named extra
bins** (`extra: [never]`, issue 257): a value that is one of those names goes in its own bin,
indexed after the numeric ones in the order declared, so a run that never brakes is a value of
its own and not lost in `outside`; any other name stays outside. A bin's base mass is over the
parameter descriptors only, so an extra bin needs none of its own.

**A bin keeps its most critical run**: the lowest score (task 7's gate scalar, so a run fails at a
score at most 0); a tie keeps the earlier run. The first failure in a bin that held none is
`new_failing_bin`, which the bandit's reward reads (task 2). An errored run has no score: it is
counted, not inserted. A failure whose values are numbers (or declared names) but outside the
bins is a mode the grid did not foresee: `overflow`, kept in the `overflow` list as well as `outside` (133's call on
139's review); the explore's reward counts it as a new bin and its report says the grid is too
small.

**One system under test per archive** (UC4): the archive records the system (the pilot, car,
world, simulator and scensim of task 3's `system_under_test`), and refuses a run of another,
naming the key that differs. After a pilot update the archive is rebuilt, not reused.

**Ranking by the base**: a point's base density changes under a change of variables; a bin's
mass does not. `bin_masses` draws from the base (no runs) and counts the draws per bin over the
**parameter** descriptors, with the binomial standard error. `Archive.ranked` orders the elites
by the mass of their bin's parameter part; an archive with a behaviour descriptor is ranked by
that marginal and says so, and one of behaviour descriptors only cannot be ranked. Modes are
ranked within their scenario's subtype only (UC3)."""
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

SCHEMA = "scensim.archive/1"
KINDS = ("parameter", "behaviour")
PILOTS = ("under_test", "surrogate")


class ArchiveError(ValueError):
    pass


@dataclass(frozen=True)
class Descriptor:
    name: str
    kind: str
    low: float
    high: float
    bins: int
    source: str
    extra: tuple = ()

    def __post_init__(self):
        object.__setattr__(self, "extra", tuple(self.extra or ()))
        if self.kind not in KINDS:
            raise ArchiveError(f"descriptor {self.name}: kind {self.kind!r}, not one of "
                               f"{', '.join(KINDS)}")
        if not (math.isfinite(self.low) and math.isfinite(self.high) and self.high > self.low):
            raise ArchiveError(f"descriptor {self.name}: range [{self.low}, {self.high}] "
                               f"is empty or not finite")
        if isinstance(self.bins, bool) or not isinstance(self.bins, int) or self.bins < 1:
            raise ArchiveError(f"descriptor {self.name}: bins {self.bins!r}, an integer >= 1")
        if self.extra and self.kind != "behaviour":
            raise ArchiveError(f"descriptor {self.name}: named extra bins are for a behaviour "
                               "descriptor (a value the run measures, issue 257), not a parameter")
        if not all(isinstance(x, str) and x for x in self.extra) or \
                len(set(self.extra)) < len(self.extra):
            raise ArchiveError(f"descriptor {self.name}: extra {list(self.extra)!r}, names "
                               "(non-empty strings), each once")

    def named(self, v):
        """Whether v is one of the declared extra names."""
        return isinstance(v, str) and v in self.extra

    def index(self, v):
        """The bin of value v, or None (outside the range, NaN, missing, not a number and not a
        declared name). A declared name's bin follows the numeric ones."""
        if self.named(v):
            return self.bins + self.extra.index(v)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        v = float(v)
        if not math.isfinite(v) or v < self.low or v > self.high:
            return None
        return min(int((v - self.low) / (self.high - self.low) * self.bins), self.bins - 1)


def _differs(a, b):
    return sorted(k for k in set(a) | set(b) if a.get(k) != b.get(k))


class Archive:
    def __init__(self, descriptors, system, pilot):
        descriptors = tuple(descriptors)
        if not 1 <= len(descriptors) <= 3:
            raise ArchiveError(f"an archive has 1 to 3 descriptors, not {len(descriptors)}")
        if len({d.name for d in descriptors}) < len(descriptors):
            raise ArchiveError("two descriptors share a name")
        if pilot not in PILOTS:
            raise ArchiveError(f"pilot {pilot!r}, not one of {', '.join(PILOTS)}")
        self.descriptors, self.system, self.pilot = descriptors, dict(system), pilot
        self.bins = {}        # bin -> {"elite": run, "runs": n}
        self.outside = []     # runs whose values put them in no bin
        self.overflow = []    # failures whose values are numbers outside the bins
        self.errors = 0

    def bin_of(self, values):
        idx = tuple(d.index((values or {}).get(d.name)) for d in self.descriptors)
        return None if None in idx else idx

    def insert(self, run):
        """`new_failing_bin`, `elite`, `kept`, `overflow`, `outside` or `error`."""
        bad = _differs(self.system, run.get("system") or {})
        if bad:
            raise ArchiveError(f"run {run.get('record_id')}: another system under test "
                               f"({', '.join(bad)} differs); an archive holds one (UC4)")
        if run.get("error"):
            self.errors += 1
            return "error"
        score = run.get("score")
        if isinstance(score, bool) or not isinstance(score, (int, float)) or math.isnan(score):
            raise ArchiveError(f"run {run.get('record_id')}: score {score!r} is not a number")
        b = self.bin_of(run.get("values"))
        if b is None:
            self.outside.append(run)
            vals = [(d, (run.get("values") or {}).get(d.name)) for d in self.descriptors]
            numbers = all(d.named(v) or (not isinstance(v, bool) and isinstance(v, (int, float))
                                         and math.isfinite(v)) for d, v in vals)
            if numbers and score <= 0:
                self.overflow.append(run)
                return "overflow"
            return "outside"
        cur = self.bins.get(b)
        if cur is None:
            self.bins[b] = {"elite": run, "runs": 1}
            return "new_failing_bin" if score <= 0 else "elite"
        cur["runs"] += 1
        failing = cur["elite"]["score"] <= 0
        if score < cur["elite"]["score"]:
            cur["elite"] = run
            return "new_failing_bin" if score <= 0 and not failing else "elite"
        return "kept"

    def elites(self):
        return [{"bin": b, "elite": v["elite"], "runs": v["runs"]}
                for b, v in sorted(self.bins.items())]

    def parameter_part(self, b):
        return tuple(i for i, d in zip(b, self.descriptors) if d.kind == "parameter")

    def ranked(self, masses):
        """The elites by the base's mass of their bin over the parameter descriptors, largest
        first (ties by bin); `masses` from `bin_masses` over the parameter descriptors."""
        if not any(d.kind == "parameter" for d in self.descriptors):
            raise ArchiveError("an archive of behaviour descriptors only cannot be ranked by the "
                               "base: a behaviour needs runs, the base's mass none (section 2.5)")
        marginal = any(d.kind == "behaviour" for d in self.descriptors)
        out = []
        for e in self.elites():
            m = masses.get(self.parameter_part(e["bin"])) or {"mass": 0.0, "se": 0.0}
            out.append(dict(e, mass=m["mass"], se=m["se"],
                            mass_over="the parameter descriptors (marginal)" if marginal
                            else "every descriptor"))
        return sorted(out, key=lambda e: (-e["mass"], e["bin"]))


def _value(sampler, record, source):
    v = (record.get("values") or {}).get(source)
    if v is not None:
        return v
    from .cellmass import _derived, base_model  # noqa: PLC0415
    model = base_model(sampler)
    if source in (getattr(model, "derived", None) or {}):
        try:
            return _derived(model, source, dict(record.get("values") or {}))
        except (ValueError, ArithmeticError):
            return None
    return None


def bin_masses(sampler, descriptors, draws: int = 100_000, seed: int = 0) -> dict:
    """{bin over the parameter descriptors: {mass, se}, "outside": {mass, se}}: the share of
    `draws` draws from the base in each bin, its binomial standard error. Refused for a sampler
    with a proposal: the masses are the base's."""
    params = tuple(d for d in descriptors if d.kind == "parameter")
    if not params:
        raise ArchiveError("no parameter descriptor: the base's mass needs one (section 2.5)")
    if getattr(sampler, "proposal", None) is not None or any(
            getattr(p, "proposal", None) is not None for p in getattr(sampler, "plugins", [])):
        raise ArchiveError("bin masses are drawn from the base: give a sampler without a proposal")
    counts, outside = {}, 0
    records = sampler.draw(n=draws, seed=seed).records
    for r in records:
        if r.get("proposal") is not None:
            raise ArchiveError("bin masses are drawn from the base: a record names a proposal")
        idx = tuple(d.index(_value(sampler, r, d.source)) for d in params)
        if None in idx:
            outside += 1
        else:
            counts[idx] = counts.get(idx, 0) + 1
    n = len(records)

    def cell(k):
        m = k / n
        return {"mass": m, "se": math.sqrt(m * (1 - m) / n)}

    out = {b: cell(k) for b, k in sorted(counts.items())}
    out["outside"] = cell(outside)
    return out


def save(archive, path):
    doc = {"schema": SCHEMA, "descriptors": [asdict(d) for d in archive.descriptors],
           "system": archive.system, "pilot": archive.pilot, "errors": archive.errors,
           "outside": archive.outside, "overflow": archive.overflow,
           "bins": [{"bin": list(b), "elite": v["elite"], "runs": v["runs"]}
                    for b, v in sorted(archive.bins.items())]}
    Path(path).write_text(json.dumps(doc, indent=1, allow_nan=True) + "\n")


def load(path):
    doc = json.loads(Path(path).read_text())
    if doc.get("schema") != SCHEMA:
        raise ArchiveError(f"{path}: schema {doc.get('schema')!r}, not {SCHEMA}")
    a = Archive([Descriptor(**d) for d in doc["descriptors"]], doc["system"], doc["pilot"])
    a.errors, a.outside, a.overflow = doc["errors"], doc["outside"], doc.get("overflow", [])
    a.bins = {tuple(x["bin"]): {"elite": x["elite"], "runs": x["runs"]} for x in doc["bins"]}
    return a
