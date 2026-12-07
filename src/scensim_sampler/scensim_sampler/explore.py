"""The explore loop (testing-framework.md section 2.5; step 8 task 3): the bandit over cells
(task 2) chooses which cell's K11 search (sample-record.md section 10) steps next, and the runs'
outcomes fill the MAP-Elites archive (task 1). Stepped from outside, as K11 is:

    scensim-sample explore init explore.yaml -o dir    # the first cell's draws
    scensim-sample explore next dir --outcomes o.jsonl  # archive, bandit, K11; the next draws
    scensim-sample explore report dir [--json r.json]   # per cell, the archive, the bandit

Each cell is a plain K11 directory, `dir/cells/c<i>/`, so any executor that runs a K11 stage runs
it (`scensim search run <dir>`, the batch's runner); `explore next` names the directory and the
records to run next. A cell is a scenario that fixes its cell attributes
(`scensim.cell.<attribute>`), with optional knobs; the bandit keys it by `cell_key` of the
attributes a draw from it carries. An attribute the scenario also declares as a parameter takes
the parameter's value, not the fixed property: fix attributes that are not parameters, or the
explore's cells come out the same and are refused as one.

**The reward** of a step is task 2's rule: 1 when a run of the step's stage failed in a bin of
the archive that held no failure (task 1's `new_failing_bin`) or outside every bin (`overflow`,
a mode the grid did not foresee: the most novel there is, 133's call; the report then says the
grid is too small), 0.5 when it failed only in bins already holding one, 0 when none failed. A
cell whose search is done, or whose base mass is 0, is no longer chosen.

**Rates** (section 2.5; section 9, item 5): per cell only. A cell's conditional P(failure | cell)
is its K11 fresh stage's estimate (exact weights from a proposal fixed before the draw); its
joint, through the base's exact mass of the cell (K7's `cell_mass`). The bandit moves the mixture
of cells from step to step, so no rate is pooled over the cells, and asking for one is refused.

**Outcomes** are a JSONL of `{record, outcome: {score, error, descriptors, system}}` for every
record of the stage: `descriptors` holds the behaviour descriptors' values (a parameter
descriptor's comes from the record), `system` the system under test (one per archive)."""
import hashlib
import json
import os
from pathlib import Path

import yaml

from . import search as S
from . import cellmass as CM
from .archive import Archive, Descriptor, _value, bin_masses
from .archive import load as load_archive
from .archive import save as save_archive
from .bandit import Bandit, cell_key, reward
from .dist import SpecError

STATE = "explore.json"
ARCHIVE = "archive.json"
SCHEMA = "scensim.explore/1"
COND = "P(failure | cell) under the base (testing-framework.md section 2.5)"
JOINT = "P(failure and cell) under the base: the conditional times the cell's exact mass"
# issue 256: a cell its scenario fixes has mass 1 within that scenario; its share of the
# population is the user's exposure statistic (testing-framework.md section 7, item 4)
JOINT_EXPOSED = ("P(failure and cell) in the declared population: the conditional times the "
                 "cell's declared exposure weight times the mass of its drawn attributes")
SUMMED = ("P(failure) over the declared population: the sum of the cells' joints (no interval: "
          "the cells' intervals are not joint)")
SPEC_KEYS = {"explore", "id", "model", "variables", "n", "seed", "steps", "pilot", "cells",
             "descriptors", "map", "exposure"}


class ExploreError(SpecError):
    pass


def read_spec(path):
    path = Path(path)
    data = path.read_bytes()
    doc = yaml.safe_load(data)
    where = str(path)
    if not isinstance(doc, dict) or doc.get("explore") != 1:
        raise ExploreError(f"{where}: `explore: 1` (the format's version) is required")
    extra = set(doc) - SPEC_KEYS
    if extra:
        raise ExploreError(f"{where}: unknown {sorted(extra)}")
    if not isinstance(doc.get("id"), str) or not doc["id"].strip() or "/" in doc["id"]:
        raise ExploreError(f"{where}: id is a name (no /)")
    for k, lo in (("n", 2), ("seed", 0), ("steps", 1)):
        x = doc.get(k)
        if isinstance(x, bool) or not isinstance(x, int) or x < lo:
            raise ExploreError(f"{where}: {k} is an integer >= {lo}")
    if doc.get("pilot") not in ("under_test", "surrogate"):
        raise ExploreError(f"{where}: pilot is under_test or surrogate (a surrogate's failures "
                           f"are candidates, section 2.5)")
    cells = doc.get("cells")
    if not isinstance(cells, list) or not cells or not all(
            isinstance(c, dict) and isinstance(c.get("scenario"), str)
            and set(c) <= {"scenario", "knobs"} for c in cells):
        raise ExploreError(f"{where}: cells is a list of {{scenario, knobs}}: a scenario that "
                           f"fixes the cell, and optional knobs")
    ds = doc.get("descriptors")
    if not isinstance(ds, list) or not 1 <= len(ds) <= 3:
        raise ExploreError(f"{where}: descriptors is a list of 1 to 3")
    try:
        desc = tuple(Descriptor(**{**d, "low": float(d["low"]), "high": float(d["high"])})
                     for d in ds)
    except (TypeError, KeyError) as e:
        raise ExploreError(f"{where}: a descriptor is {{name, kind, low, high, bins, source}}, "
                           f"and a behaviour's optional extra (named bins: [never]) ({e})") from None
    exposure = doc.get("exposure") or {}
    if not isinstance(exposure, dict):
        raise ExploreError(f"{where}: exposure is {{<cell index>: <weight>}}")
    weights = {}
    for i, w in exposure.items():
        if isinstance(i, bool) or not isinstance(i, int) or not 0 <= i < len(cells):
            raise ExploreError(f"{where}: exposure: no cell {i} (cells 0 to {len(cells) - 1})")
        if isinstance(w, bool) or not isinstance(w, (int, float)) or not 0 < w <= 1:
            raise ExploreError(f"{where}: exposure of cell {i}: {w!r}: a share in (0, 1]")
        weights[i] = float(w)
    if sum(weights.values()) > 1 + 1e-9:
        raise ExploreError(f"{where}: exposure weights sum to {sum(weights.values()):g}: shares "
                           "of one population sum to at most 1")
    base = path.parent
    return {"id": doc["id"], "model": (base / doc["model"]).resolve() if doc.get("model") else None,
            "variables": doc.get("variables"), "n": doc["n"], "seed": doc["seed"],
            "steps": doc["steps"], "pilot": doc["pilot"], "descriptors": desc,
            "cells": [{"scenario": (base / c["scenario"]).resolve(),
                       "knobs": c.get("knobs") or {}} for c in cells],
            "map": (base / doc["map"]).resolve() if doc.get("map") else None,
            "exposure": weights,
            "sha256": hashlib.sha256(data).hexdigest(), "path": path.resolve()}


def _cell_spec(spec, i, out):
    """Cell i's K11 spec, written in dir/cells/; its paths relative to it."""
    d = out / "cells"
    rel = lambda p: os.path.relpath(p, d.resolve())  # noqa: E731
    c = spec["cells"][i]
    doc = {"search": 1, "id": f"{spec['id']}.c{i}", "scenario": rel(c["scenario"]),
           "variables": spec["variables"], "n": spec["n"],
           # each cell's own seed, from the explore's and the cell's index
           "seed": spec["seed"] * 1009 + i}
    if spec["model"] is not None:
        doc["model"] = rel(spec["model"])
    if c["knobs"]:
        doc["knobs"] = c["knobs"]
    if spec["map"] is not None:
        doc["map"] = rel(spec["map"])
    return doc


def _write(path, text):
    path.write_text(text)


def _save(out, state):
    _write(out / STATE, json.dumps(state, indent=1, sort_keys=True) + "\n")


def init(spec_path, out):
    spec = read_spec(spec_path)
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise ExploreError(f"{out}: not empty; an explore starts in a new directory")
    (out / "cells").mkdir(parents=True, exist_ok=True)
    cells, keys, masses, why = [], [], {}, {}
    for i in range(len(spec["cells"])):
        doc = _cell_spec(spec, i, out)
        sampler = S._sampler(S.read_spec(_spec_file(out, i, doc)))
        cell = sampler.draw(n=1, seed=0).records[0]["cell"]
        k = cell_key(cell)
        if k in keys:
            raise ExploreError(f"cells {keys.index(k)} and {i} are the same cell {k}")
        doc["explore"] = {"id": spec["id"], "cell": k}
        _spec_file(out, i, doc)
        m, w = sampler.cell_mass(cell)
        if i in spec["exposure"] and not CM.fixed_attributes(sampler):
            raise ExploreError(f"exposure of cell {i}: its scenario fixes none of its attributes, "
                               "so its mass is already its share of the base (issue 256)")
        cells.append(cell)
        keys.append(k)
        if m is not None:
            masses[k] = m
        else:
            why[k] = w
    bandit = Bandit(cells, masses, spec["seed"])
    state = {"state": 1, "id": spec["id"], "spec": os.path.relpath(spec["path"], out.resolve()),
             "spec_sha256": spec["sha256"], "cells": keys, "masses": masses, "mass_why": why,
             "bandit": bandit.state(), "bandit_means": {k: 0.5 for k in keys}, "done": [],
             "started": [], "steps": [], "step": 0, "phase": "explore", "current": None,
             "stop": None, "pending": None}
    _choose(spec, out, state)
    _save(out, state)
    return state


def _spec_file(out, i, doc):
    p = out / "cells" / f"c{i}.yaml"
    _write(p, yaml.safe_dump(doc, sort_keys=True))
    return p


def _choose(spec, out, state):
    """The next cell (the bandit, the done cells masked by mass 0) and its stage's records."""
    # a cell of base mass 0 is never chosen, so it never finishes: not open (139's review, E1)
    masses0 = state["bandit"]["masses"]
    open_ = [k for k in state["cells"] if k not in state["done"] and masses0.get(k, 1.0) > 0]
    if not open_:
        state["phase"], state["stop"], state["current"] = "done", "every cell's search is done", None
        return
    masked = dict(state["bandit"], masses={**state["bandit"]["masses"],
                                           **{k: 0.0 for k in state["done"]}})
    cell = Bandit.from_state(masked).choose(state["step"])
    k = cell_key(cell)
    i = state["cells"].index(k)
    d = out / "cells" / f"c{i}"
    if (d / S.STATE).is_file():
        # started before (a step killed after this choice, before its state was saved, began it)
        st = json.loads((d / S.STATE).read_text())
    else:
        st = S.init(out / "cells" / f"c{i}.yaml", d)
    if k not in state["started"]:
        state["started"].append(k)
    g = st["generations"][-1]
    recs = d / g["records"]
    state["current"] = {"step": state["step"], "cell": k, "dir": f"cells/c{i}",
                        "generation": g["generation"], "stage": g["stage"],
                        "records": f"cells/c{i}/{g['records']}",
                        "records_sha256": hashlib.sha256(recs.read_bytes()).hexdigest()}


def _outcomes(path, ids):
    got = {}
    for i, line in enumerate(Path(path).read_text().splitlines()):
        if not line.strip():
            continue
        row = json.loads(line)
        if not isinstance(row, dict) or "record" not in row or "outcome" not in row:
            raise ExploreError(f"{path}: line {i + 1}: {{record, outcome}}")
        rid = row["record"]["id"] if isinstance(row["record"], dict) else row["record"]
        if rid not in ids:
            raise ExploreError(f"{path}: line {i + 1}: record {rid} is not this stage's")
        o = row["outcome"] or {}
        sc = o.get("score")
        if not o.get("error") and (isinstance(sc, bool) or not isinstance(sc, (int, float))
                                   or sc != sc):
            raise ExploreError(f"{path}: line {i + 1}: outcome {{score, error}}: a score is "
                               f"required when error is not set (has {sc!r})")
        got[rid] = o
    missing = ids - set(got)
    if missing:
        raise ExploreError(f"{path}: {len(missing)} of {len(ids)} records have no outcome")
    return got


def next_step(out, outcomes_path):
    """One step: the stage's outcomes into the archive, the bandit's reward, the cell's K11 step,
    the next cell. Safe to repeat after a kill (139's review, E2): the archive and the step's
    figures are written first (the archive to a temporary file, the explore's state with a
    `pending` step), then the cell's K11 step, then the archive moved into place and the state
    finished. A repeat finds the pending step and does not insert its runs again, and skips the
    K11 step when the cell's search has already moved past the stage."""
    out = Path(out)
    state = json.loads((out / STATE).read_text())
    spec = read_spec((out / state["spec"]).resolve())
    if spec["sha256"] != state["spec_sha256"]:
        raise ExploreError(f"{state['spec']}: changed since the explore started")
    if state["phase"] == "done":
        raise ExploreError(f"{out}: the explore is done (explore report)")
    cur = state["current"]
    pend = state.get("pending")
    if pend is None or pend["step"] != cur["step"]:
        pend = _apply(spec, out, state, cur, outcomes_path)
        state["pending"] = pend
        _save(out, state)
    k11 = out / cur["dir"]
    st = json.loads((k11 / S.STATE).read_text())
    if st["phase"] != "done" and st["generations"][-1]["generation"] == cur["generation"] \
            and "outcomes" not in st["generations"][-1]:
        st = S.next_step(k11, outcomes_path)
    tmp = out / (ARCHIVE + ".tmp")
    if tmp.is_file():
        os.replace(tmp, out / ARCHIVE)
    bandit = Bandit.from_state(state["bandit"])
    if bandit.n == pend["bandit_n"]:
        bandit.update(json.loads(cur["cell"]), pend["reward"])
    state["bandit"] = bandit.state()
    state["bandit_means"] = {k: bandit.mean(json.loads(k)) for k in state["cells"]}
    if st["phase"] == "done" and cur["cell"] not in state["done"]:
        state["done"].append(cur["cell"])
    state["steps"].append(dict(cur, **{k: v for k, v in pend.items()
                                       if k not in ("step", "bandit_n")}))
    state["pending"] = None
    state["step"] += 1
    if state["step"] >= spec["steps"]:
        state["phase"], state["stop"], state["current"] = ("done",
                                                           f"the step budget ({spec['steps']})",
                                                           None)
    else:
        _choose(spec, out, state)
    _save(out, state)
    return state


def _apply(spec, out, state, cur, outcomes_path):
    """The stage's runs into the archive (written to archive.json.tmp) and the step's figures."""
    recs = [json.loads(x) for x in (out / cur["records"]).read_text().splitlines() if x.strip()]
    got = _outcomes(outcomes_path, {r["id"] for r in recs})
    i = state["cells"].index(cur["cell"])
    sampler = S._sampler(S.read_spec(out / "cells" / f"c{i}.yaml"))
    arch = load_archive(out / ARCHIVE) if (out / ARCHIVE).is_file() else None
    results, missing = [], set()
    for r in recs:
        o = got[r["id"]]
        if arch is None and not o.get("error"):
            arch = Archive(spec["descriptors"], o.get("system") or {}, spec["pilot"])
        values = {}
        for d in spec["descriptors"]:
            if d.kind == "parameter":
                values[d.name] = _value(sampler, r, d.source)
            elif d.name in (o.get("descriptors") or {}):
                values[d.name] = o["descriptors"][d.name]
            elif not o.get("error"):
                missing.add(d.name)
        run = {"record_id": r["id"], "values": values, "score": o.get("score"),
               "error": bool(o.get("error")), "system": o.get("system") or {}, "run": r["id"]}
        if o.get("debug"):     # issue 234: kept with an elite, so confirm can mark its source
            run["debug"] = list(o["debug"])
        results.append((run, arch.insert(run) if arch is not None else "error"))
    if arch is not None:
        save_archive(arch, out / (ARCHIVE + ".tmp"))
    failures = sum(1 for run, _ in results if not run["error"] and run["score"] <= 0)
    new = sum(1 for _, res in results if res == "new_failing_bin")
    over = sum(1 for _, res in results if res == "overflow")
    # a failure outside every bin is a mode the grid did not foresee: a new bin (133's call)
    return {"step": cur["step"], "bandit_n": state["bandit"]["n"],
            "reward": reward(failures > 0, new + over > 0), "failures": failures,
            "new_failing_bins": new, "overflow": over,
            "errors": sum(1 for run, _ in results if run["error"]),
            "outside": sum(1 for _, res in results if res in ("outside", "overflow")),
            "missing_descriptors": sorted(missing)}


def report(out, pooled=False, summed=False, mass_draws=100_000):
    """schema scensim.explore/1: per cell its K11 search, its conditional rate where its fresh
    stage gave one and its joint through the cell's mass; the ranked archive; the bandit.

    Issue 256: a cell whose attributes its scenario fixes (`fixed`) has mass 1 within its own
    scenario, which is not its share of the population; its joint needs the spec's declared
    `exposure` weight, and without one it is null with `joint_why`. `summed`: also the summed
    joint over the cells, refused unless every cell has a joint, naming those without."""
    if pooled:
        raise ExploreError("no rate is pooled over an explore's cells: the bandit changes the "
                           "mixture of cells from step to step, so only per-cell rates hold "
                           "(testing-framework.md section 2.5; section 9, item 5)")
    out = Path(out)
    state = json.loads((out / STATE).read_text())
    spec = read_spec((out / state["spec"]).resolve())
    cells, debug = [], set()
    for i, k in enumerate(state["cells"]):
        fixed = CM.fixed_attributes(S._sampler(S.read_spec(out / "cells" / f"c{i}.yaml")))
        weight = spec["exposure"].get(i)
        c = {"cell": json.loads(k), "key": k, "dir": f"cells/c{i}",
             "mass": state["masses"].get(k), "mass_why": state["mass_why"].get(k),
             "fixed": fixed, "exposure": weight, "joint_why": None,
             "steps": sum(1 for s in state["steps"] if s["cell"] == k),
             "done": k in state["done"], "conditional": None, "joint": None, "search": None}
        if k in state["started"]:
            rep = S.report(out / "cells" / f"c{i}")
            debug.update(rep.get("debug_options") or ())    # issue 234
            c["search"] = {"phase": rep["phase"], "stop": rep["stop"],
                           "generations": len(rep["generations"]), "failures": len(rep["failures"]),
                           "converged": rep["converged"], "not_converged": rep["not_converged"],
                           "diagnostic_estimate": rep["diagnostic_estimate"]}
            e = rep["estimate"]
            if e is not None:
                c["conditional"] = dict(e, estimand=COND)
        if c["conditional"] is None and c["search"] and c["search"]["converged"] is False:
            # issue 162: no rate from a search that did not converge (its fallback's, once run)
            c["joint_why"] = (f"no conditional: the cell's search did not converge "
                              f"({c['search']['not_converged']}); search next {c['dir']} "
                              f"--fallback mc N gives a plain Monte Carlo rate")
        elif c["conditional"] is None:
            c["joint_why"] = "no conditional yet: the cell's search has not reached its fresh stage"
        elif c["mass"] is None:
            c["joint_why"] = f"no exact mass: {c['mass_why']}"
        elif fixed and weight is None:
            c["joint_why"] = (f"its scenario fixes {', '.join(fixed)}: mass 1 within that "
                              "scenario, not a share of the population; a joint needs the cell's "
                              "declared exposure weight (exposure: {" + f"{i}: <share>" + "})")
        else:
            m = c["mass"] * (weight if fixed else 1.0)
            e = c["conditional"]
            c["joint"] = {"estimand": JOINT_EXPOSED if fixed else JOINT, "p": e["p"] * m,
                          "interval": None if e.get("interval") is None
                          else [x * m for x in e["interval"]]}
        cells.append(c)
    summed_joint = None
    if summed:
        missing = [f"cell {i} {c['key']}: {c['joint_why']}" for i, c in enumerate(cells)
                   if c["joint"] is None]
        if missing:
            raise ExploreError("no summed joint: every cell needs a joint, and these have none "
                               "(issue 256; testing-framework.md section 7, item 4: no "
                               "cross-category headline without exposure statistics): "
                               + "; ".join(missing))
        summed_joint = {"estimand": SUMMED, "p": sum(c["joint"]["p"] for c in cells),
                        "interval": None,
                        "weights": {str(i): w for i, w in sorted(spec["exposure"].items())}}
    archive = None
    if (out / ARCHIVE).is_file():
        a = load_archive(out / ARCHIVE)
        archive = {"pilot": a.pilot, "system": a.system, "errors": a.errors,
                   "outside": len(a.outside), "bins": len(a.bins), "overflow": len(a.overflow),
                   # failures outside every bin: modes the grid did not foresee (133's call)
                   "grid_too_small": bool(a.overflow)}
        if any(d.kind == "parameter" for d in a.descriptors):
            i0 = state["cells"].index(state["started"][0]) if state["started"] else 0
            base = S._sampler(S.read_spec(out / "cells" / f"c{i0}.yaml"))
            masses = bin_masses(base, a.descriptors, draws=mass_draws, seed=spec["seed"])
            archive["ranked"] = a.ranked(masses)
        else:
            archive["ranked"] = None
            archive["note"] = "behaviour descriptors only: not ranked by the base (section 2.5)"
    b = state["bandit"]
    rep = {"schema": SCHEMA, "id": state["id"], "phase": state["phase"], "stop": state["stop"],
           "steps": len(state["steps"]), "cells": cells, "archive": archive,
           "bandit": {"pulls": dict(zip(state["cells"], b["pulls"])),
                      "means": state["bandit_means"]}}
    if summed_joint is not None:
        rep["summed_joint"] = summed_joint
    if debug:   # issue 234: a cell's runs read the ground truth: readable, never cited
        rep.update(debug=True, debug_options=sorted(debug))
    return rep
