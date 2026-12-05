"""Records that ran at another knob value than their search's (scensim #156).

Before #156 a knob given to the sampler (a search spec's or an explore cell's `knobs:`) for a
knob the scenario binds to a parameter moved the draws but not the record: the record kept the
parameter's default, and the run applied that default to the world. `check(root)` walks `root`
for searches (a directory with `state.json` naming a search spec, an explore's cells among
them) and, for each, compares every record's value of each bound parameter (its own, else the
scenario's default) with the spec's knob. Read only."""
import json
from pathlib import Path

import yaml

from .dist import SpecError
from .xosc import Distribution, Scenario


def _scenario(path):
    sc = Scenario(path)
    return Distribution(path).scenario if sc.is_distribution else sc


def _records(d):
    for f in sorted(d.glob("*.jsonl")):
        for line in f.read_text().splitlines():
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if isinstance(r, dict) and isinstance(r.get("values"), dict):
                yield r


def _search(d, state):
    out = {"dir": str(d), "spec": None, "knobs": {}, "bound": {}, "records": 0, "disagree": 0,
           "ran_at": {}, "status": "ok", "why": ""}
    spec_path = d / state["spec"]
    try:
        doc = yaml.safe_load(spec_path.read_text())
    except (OSError, yaml.YAMLError) as e:
        return dict(out, status="unchecked", why=f"spec {spec_path}: {e}")
    if not isinstance(doc, dict) or doc.get("search") != 1:
        return None                      # an explore's own state: its cells are searches
    out["spec"] = str(spec_path)
    knobs = doc.get("knobs") or {}
    out["knobs"] = knobs
    recs = list(_records(d))
    out["records"] = len(recs)
    if not knobs:
        return out
    scen = spec_path.parent / str(doc.get("scenario"))
    try:
        sc = _scenario(scen)
    except (OSError, SpecError, ValueError) as e:
        return dict(out, status="unchecked", why=f"scenario {scen}: {e}")
    bound = {k: sc.knobs[k] for k in knobs if k in sc.knobs}
    out["bound"] = bound
    for r in recs:
        off = False
        for knob, param in bound.items():
            ran = r["values"].get(param, sc.parameters[param][1])
            if sc.cast(param, ran) != sc.cast(param, knobs[knob]):
                off = True
                n = out["ran_at"].setdefault(knob, {})
                n[str(ran)] = n.get(str(ran), 0) + 1
        out["disagree"] += off
    if out["disagree"]:
        out["status"] = "disagree"
    return out


def check(*roots):
    """One finding per search under `roots`: {dir, spec, knobs, bound, records, disagree,
    ran_at: {knob: {value: records}}, status: ok | disagree | unchecked, why}."""
    found = []
    for root in roots:
        for st in sorted(Path(root).rglob("state.json")):
            try:
                state = json.loads(st.read_text())
            except (OSError, ValueError):
                continue
            if not isinstance(state, dict) or state.get("state") != 1 \
                    or not isinstance(state.get("spec"), str):
                continue
            f = _search(st.parent, state)
            if f is not None:
                found.append(f)
    return found
