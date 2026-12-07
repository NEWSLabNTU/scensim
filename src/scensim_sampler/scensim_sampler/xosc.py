"""OpenSCENARIO in: a scenario's parameters, header properties and entities, and a
ParameterValueDistribution file's distributions, as plug-ins (scensim_sampler.plugins).

Read with xml.etree; only what the sampler needs is parsed. Supported: Deterministic
(DistributionSet, DistributionRange, ValueSetDistribution, UserDefinedDistribution) and
Stochastic (ProbabilityDistributionSet, Normal-, LogNormal-, Uniform-, PoissonDistribution,
Histogram, UserDefinedDistribution), numberOfTestRuns and randomSeed. SSv2 itself does not
read ValueSetDistribution (commented out) or LogNormalDistribution (no case for it); both are
read here.
"""
import hashlib
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from . import dist, plugins
from .dist import SpecError
from .plugins.independent import Independent

OCCLUDER = "scensim.occluder."   # 093 D2: <name> = <lane anchor>:<entity>

INTEGER = ("integer", "int", "unsignedInt", "unsignedShort")
TYPES = INTEGER + ("double", "string", "boolean", "dateTime")


def cast(ptype, v, where):
    """A value as its parameter's declared type; a lossy cast is refused."""
    if ptype == "double":
        if isinstance(v, bool):
            raise SpecError(f"{where}: {v!r} is not a double")
        try:
            x = float(v)
        except (TypeError, ValueError):
            raise SpecError(f"{where}: {v!r} is not a double") from None
        if not math.isfinite(x):
            raise SpecError(f"{where}: {v!r} is not finite")
        return x
    if ptype in INTEGER:
        if isinstance(v, bool):
            raise SpecError(f"{where}: {v!r} is not an integer")
        if isinstance(v, str):
            try:
                v = float(v) if any(c in v for c in ".eE") else int(v)
            except ValueError:
                raise SpecError(f"{where}: {v!r} is not an integer") from None
        if isinstance(v, float):
            if not v.is_integer():
                raise SpecError(f"{where}: {v} is not an integer (an integer parameter takes "
                                f"a discrete distribution)")
            v = int(v)
        if not isinstance(v, int) or (ptype != "integer" and ptype != "int" and v < 0):
            raise SpecError(f"{where}: {v!r} is not a valid {ptype}")
        return v
    if ptype == "boolean":
        if isinstance(v, bool):
            return v
        if str(v).lower() in ("true", "false"):
            return str(v).lower() == "true"
        raise SpecError(f"{where}: {v!r} is not a boolean")
    return str(v)


def _attr(el, name, where):
    v = el.get(name)
    if v is None:
        raise SpecError(f"{where}: {el.tag} needs {name}")
    return v


def _float(el, name, where):
    v = _attr(el, name, where)
    try:
        return float(v)
    except ValueError:
        raise SpecError(f"{where}: {el.tag}.{name} {v!r} is not a number "
                        f"(parameter references are not resolved here)") from None


def _range(el, where, required=False):
    r = el.find("Range")
    if r is None:
        if required:
            raise SpecError(f"{where}: {el.tag} needs a Range")
        return None
    return [_float(r, "lowerLimit", where), _float(r, "upperLimit", where)]


def _read(path):
    path = Path(path)
    try:
        data = path.read_bytes()
    except OSError as e:
        raise SpecError(f"{path}: {e.strerror}") from None
    try:
        root = ET.fromstring(data)
    except ET.ParseError as e:
        raise SpecError(f"{path}: not XML ({e})") from None
    if root.tag != "OpenSCENARIO":
        raise SpecError(f"{path}: not OpenSCENARIO (root {root.tag})")
    return root, hashlib.sha256(data).hexdigest()


KNOB = "scensim.knob."


class Scenario:
    """A scenario file: `parameters` {name: (type, default)}, `properties` (FileHeader),
    `category`, `cell_attributes`, `knobs` {knob: parameter} (FileHeader `scensim.knob.<name>
    = param:<parameter>`: the world knob that parameter's value is applied to), `entities`,
    `sha256`."""

    def __init__(self, path):
        self.path = Path(path)
        root, self.sha256 = _read(self.path)
        self.parameters = {}
        decl = root.find("ParameterDeclarations")
        for p in (decl if decl is not None else []):
            name, ptype = p.get("name"), p.get("parameterType")
            if not name or ptype not in TYPES:
                raise SpecError(f"{path}: ParameterDeclaration {name!r} has parameterType "
                                f"{ptype!r} (one of {', '.join(TYPES)})")
            self.parameters[name] = (ptype, p.get("value"))
        header = root.find("FileHeader")
        self.properties = {}
        if header is not None:
            from .bindings import PREFIX, BindingError, internal
            for prop in header.findall("Properties/Property"):
                name, value = prop.get("name"), prop.get("value")
                if name and name.startswith(PREFIX):
                    # issue 131: param:<name> written, $<name> read below
                    try:
                        value = internal(name, value, str(path))
                    except BindingError as e:
                        raise SpecError(str(e)) from None
                self.properties[name] = value
        self.category = self.properties.get("scensim.category")
        attrs = self.properties.get("scensim.cell_attributes") or ""
        self.cell_attributes = [a.strip() for a in attrs.split(",") if a.strip()]
        self.entities = [o.get("name") for o in root.findall("Entities/ScenarioObject")
                         if o.get("name")]
        self.knobs = {}
        # a knob whose value changes over the run (092 K9): {knob: (coordinate, lane, points)}
        self.knob_profiles = {}
        from . import profiles as P
        for k, v in self.properties.items():
            if not k or not k.startswith(KNOB):
                continue
            knob, v = k[len(KNOB):], (v or "").strip()
            if knob and P.is_profile(v):
                try:
                    prof = P.parse(v, f"{path}: FileHeader {k}")
                except P.ProfileError as e:
                    raise SpecError(str(e)) from None
                bad = [p for p in P.parameters(prof[2]) if p not in self.parameters]
                if bad:
                    raise SpecError(f"{path}: FileHeader {k}: param:{bad[0]} is not a declared "
                                    "parameter")
                self.knob_profiles[knob] = prof
                continue
            if not knob or not v.startswith("$") or v[1:] not in self.parameters:
                raise SpecError(f"{path}: FileHeader {k} = {v!r}: a knob is bound to a declared "
                                "parameter, as param:<name>, or to a profile, `time: <x> <value>; "
                                "...` or `s(<lane>): ...` (scenario-description.md section 3)")
            self.knobs[knob] = v[1:]
        # scensim.anchor.<parameter> = <anchor>.<attribute>[(<arg>)] (092 K9b): that parameter
        # takes the world's anchor value before SSv2 starts
        from . import anchors as A
        self.anchor_bindings = {}
        for k, v in self.properties.items():
            if not k or not k.startswith(A.BIND):
                continue
            param = k[len(A.BIND):]
            where = f"{path}: FileHeader {k}"
            if param not in self.parameters:
                raise SpecError(f"{where}: {param} is not a declared parameter")
            try:
                ref, _attr, arg = A.parse_binding(v, where)
            except A.AnchorError as e:
                raise SpecError(str(e)) from None
            for r in (ref, arg):
                if r and r.startswith("$") and r[1:] not in self.parameters:
                    raise SpecError(f"{where}: param:{r[1:]} is not a declared parameter")
            self.anchor_bindings[param] = v.strip()
        # scensim.occluder.<name> = <lane anchor>:<entity> (093 D2): an occluder anchor of
        # that entity's box where its Init puts it
        self.occluders = self._occluders(root, path)
        self.is_distribution = root.find("ParameterValueDistribution") is not None

    def _occluders(self, root, path):
        out = {}
        for k, v in self.properties.items():
            if not k or not k.startswith(OCCLUDER):
                continue
            name, where = k[len(OCCLUDER):], f"{path}: FileHeader {k}"
            lane, sep, entity = (v or "").strip().partition(":")
            if not (name and sep and lane.strip() and entity.strip()):
                raise SpecError(f"{where} = {v!r}: <lane anchor>:<entity>")
            lane, entity = lane.strip(), entity.strip()
            obj = next((o for o in root.findall("Entities/ScenarioObject")
                        if o.get("name") == entity), None)
            if obj is None:
                raise SpecError(f"{where}: no entity {entity!r} in the scenario")
            box = next((b for b in (obj.find(t + "/BoundingBox") for t in
                                    ("Vehicle", "MiscObject", "Pedestrian")) if b is not None),
                       None)
            if box is None:
                raise SpecError(f"{where}: entity {entity} needs an inline BoundingBox (a "
                                "catalog entity's is not read yet)")
            c, d = box.find("Center"), box.find("Dimensions")
            center = [_float(c, a, where) for a in ("x", "y", "z")]
            dims = [_float(d, a, where) for a in ("length", "width", "height")]
            init = [pa for pr in root.findall("Storyboard/Init/Actions/Private")
                    if pr.get("entityRef") == entity for pa in pr.findall("PrivateAction")]
            lp = next((x for pa in init
                       for x in pa.findall("TeleportAction/Position/LanePosition")), None)
            if lp is None:
                raise SpecError(f"{where}: entity {entity} has no Init TeleportAction to a "
                                "LanePosition, which places its box on the lane")
            for pa in init:
                for t in pa.findall("LongitudinalAction/SpeedAction/SpeedActionTarget/"
                                    "AbsoluteTargetSpeed"):
                    if self._number(t.get("value"), where) != 0.0:
                        raise SpecError(f"{where}: entity {entity}: its Init moves it (an "
                                        f"AbsoluteTargetSpeed of {t.get('value')}); an occluder "
                                        "stands still")
            off_text = (lp.get("offset") or "0").strip()
            offset_param = off_text[1:] if off_text.startswith("$") else None
            offset = self._number(off_text, where)
            h = 0.0
            o = lp.find("Orientation")
            if o is not None:
                if (o.get("type") or "relative") != "relative":
                    raise SpecError(f"{where}: entity {entity}: a relative Orientation (to the "
                                    f"lane), not {o.get('type')!r}")
                h = self._number(o.get("h") or "0", where)
            out[name] = {"kind": "occluder", "lane": lane, "entity": entity, "center": center,
                         "dimensions": dims, "offset": offset, "offset_param": offset_param,
                         "h": h}
        return out

    def _number(self, text, where):
        """A literal number, or a declared parameter's value."""
        text = (text or "").strip()
        if text.startswith("$"):
            p = self.parameters.get(text[1:])
            if p is None:
                raise SpecError(f"{where}: {text} is not a declared parameter")
            text = p[1]
        try:
            return float(text)
        except (TypeError, ValueError):
            raise SpecError(f"{where}: {text!r} is not a number") from None

    def cell_source(self, attribute, derived_ok=()):
        """Where a cell attribute's value comes from: ("knob", parameter), ("parameter", name),
        ("fixed", value) (FileHeader scensim.cell.<attribute>: the scenario itself fixes it),
        ("derived", name) (a derived value whose expression reads only parameters and such
        derived values, transitively: `derived_ok`; section 7), or None: then it would only
        label the cell, and is refused."""
        if attribute in self.knobs:
            return ("knob", self.knobs[attribute])
        if attribute in self.parameters:
            return ("parameter", attribute)
        fixed = self.properties.get("scensim.cell." + attribute)
        if fixed is not None:
            return ("fixed", fixed)
        if attribute in derived_ok:
            return ("derived", attribute)
        return None

    def derived_ok(self, expressions, fixed=()):
        """Of `expressions` {derived name: the names its expression reads}, those whose names
        are all declared parameters (a bound knob is one) or such derived values, transitively:
        what a cell may be computed from (section 7). A derived value that reads a latent
        variable (drawn but not a parameter), or one that does, is not. `fixed`: other names
        a cell may read, the world's anchor attributes (anchor.<name>.<attribute>)."""
        ok, changed = set(), True
        while changed:
            changed = False
            for name, reads in expressions.items():
                if name not in ok and all(r in self.parameters or r in ok or r in fixed
                                          for r in reads):
                    ok.add(name)
                    changed = True
        return ok

    def cell_problems(self, derived_ok=()):
        """A cell attribute that is neither a bound knob, a declared parameter nor fixed by the
        scenario: it would label a condition the world never set (093 D7)."""
        return [f"cell attribute {a!r} is neither a bound knob (scensim.knob.{a}), a declared "
                f"parameter nor fixed (scensim.cell.{a}): it would only label the cell"
                for a in self.cell_attributes if self.cell_source(a, derived_ok) is None]

    def cell_of(self, values, derived=None, derived_ok=()):
        """The cell computed from a record's values (each parameter's value, else its declared
        default) and derived values, through the bindings."""
        out = {}
        for a in self.cell_attributes:
            src = self.cell_source(a, derived_ok)
            if src is None:
                raise SpecError(f"{self.path.name}: {self.cell_problems(derived_ok)[0]}")
            kind, ref = src
            if kind == "fixed":
                out[a] = ref
            elif kind == "derived":
                out[a] = (derived or {})[ref]
            else:
                v = values.get(ref, self.parameters[ref][1])
                out[a] = self.cast(ref, v) if not isinstance(v, (int, float, bool)) else v
        return out

    def fixed_cell(self):
        """Cell values the scenario fixes: FileHeader `scensim.cell.<attribute>`."""
        return {a: self.properties["scensim.cell." + a] for a in self.cell_attributes
                if "scensim.cell." + a in self.properties}

    def cast(self, name, v):
        return cast(self.parameters[name][0], v, f"{self.path.name}: {name}")


class Distribution:
    """A ParameterValueDistribution file: `scenario` (the ScenarioFile, relative to this
    file), `stochastic` (bool), `runs` (numberOfTestRuns), `seed` (randomSeed or None),
    `plugins` in order, `sha256`."""

    def __init__(self, path):
        self.path = Path(path)
        root, self.sha256 = _read(self.path)
        pvd = root.find("ParameterValueDistribution")
        if pvd is None:
            raise SpecError(f"{path}: no ParameterValueDistribution")
        sf = pvd.find("ScenarioFile")
        if sf is None or not sf.get("filepath"):
            raise SpecError(f"{path}: ParameterValueDistribution needs ScenarioFile filepath")
        self.scenario = Scenario(self.path.parent / sf.get("filepath"))
        if self.scenario.is_distribution:
            raise SpecError(f"{path}: its ScenarioFile is another distribution file")
        det, sto = pvd.find("Deterministic"), pvd.find("Stochastic")
        if (det is None) == (sto is None):
            raise SpecError(f"{path}: exactly one of Deterministic and Stochastic")
        self.stochastic = sto is not None
        self.runs, self.seed = None, None
        self.plugins = []
        self._models = {}
        if self.stochastic:
            self.runs = int(_attr(sto, "numberOfTestRuns", str(path)))
            seed = sto.get("randomSeed")
            if seed is not None:
                s = float(seed)
                if not (s >= 0 and s.is_integer()):
                    raise SpecError(f"{path}: randomSeed {seed} is not an integer >= 0")
                self.seed = int(s)
            self._stochastic(sto)
        else:
            self._deterministic(det)
        self._check_names()

    def _param(self, name, where):
        if name not in self.scenario.parameters \
                and name not in self.scenario.cell_attributes:
            raise SpecError(f"{where}: {name} is not a parameter of {self.scenario.path.name} "
                            f"nor one of its cell attributes")
        return name

    def _typed(self, name, v, where):
        return self.scenario.cast(name, v) if name in self.scenario.parameters else v

    def _user(self, el, name, where):
        content = (el.text or "").strip()
        key = (el.get("type"), content)
        if key in self._models:  # one model named under several of its parameters
            return None
        p = plugins.load(_attr(el, "type", where), content, base_dir=self.path.parent,
                         parameter=name, scenario=self.scenario)
        self._models[key] = p
        return p

    def _stochastic(self, sto):
        independent = Independent({})
        for sd in sto.findall("StochasticDistribution"):
            name = _attr(sd, "parameterName", str(self.path))
            where = f"{self.path}: {name}"
            self._param(name, where)
            kids = list(sd)
            if len(kids) != 1:
                raise SpecError(f"{where}: StochasticDistribution holds one distribution")
            el = kids[0]
            if el.tag == "UserDefinedDistribution":
                p = self._user(el, name, where)
                if p is not None:
                    self.plugins.append(p)
                continue
            if not self.plugins or self.plugins[-1] is not independent:
                if independent in self.plugins:
                    independent = Independent({})
                self.plugins.append(independent)
            independent.add(name, self._standard(el, name, where))

    def _standard(self, el, name, where):
        t = el.tag
        if t == "NormalDistribution":
            return dist.Normal(_float(el, "expectedValue", where),
                               math.sqrt(_float(el, "variance", where)), where, _range(el, where))
        if t == "LogNormalDistribution":
            return dist.LogNormal(_float(el, "expectedValue", where),
                                  math.sqrt(_float(el, "variance", where)), where,
                                  _range(el, where))
        if t == "UniformDistribution":
            lo, hi = _range(el, where, required=True)
            return dist.Uniform(lo, hi, where)
        if t == "PoissonDistribution":
            return dist.Poisson(_float(el, "expectedValue", where), where, _range(el, where))
        if t == "Histogram":
            bins = []
            for b in el.findall("Bin"):
                lo, hi = _range(b, where, required=True)
                bins.append([lo, hi, _float(b, "weight", where)])
            return dist.Histogram(bins, where)
        if t == "ProbabilityDistributionSet":
            weights = {}
            for e in el.findall("Element"):
                v = self._typed(name, _attr(e, "value", where), where)
                weights[v] = weights.get(v, 0.0) + _float(e, "weight", where)
            return dist.Categorical(weights, where)
        raise SpecError(f"{where}: {t} is not a stochastic distribution")

    def _deterministic(self, det):
        for d in det:
            if d.tag == "DeterministicSingleParameterDistribution":
                name = _attr(d, "parameterName", str(self.path))
                where = f"{self.path}: {name}"
                self._param(name, where)
                kids = list(d)
                if len(kids) != 1:
                    raise SpecError(f"{where}: one distribution per parameter")
                el = kids[0]
                if el.tag == "UserDefinedDistribution":
                    p = self._user(el, name, where)
                    if p is not None:
                        if not p.deterministic:
                            raise SpecError(f"{where}: {p.name} draws at random; it belongs "
                                            f"under Stochastic")
                        self.plugins.append(p)
                    continue
                self.plugins.append(Rows(self._single(el, name, where)))
            elif d.tag == "DeterministicMultiParameterDistribution":
                where = f"{self.path}: ValueSetDistribution"
                vsd = d.find("ValueSetDistribution")
                if vsd is None:
                    raise SpecError(f"{where}: DeterministicMultiParameterDistribution holds "
                                    f"a ValueSetDistribution")
                rows = []
                for s in vsd.findall("ParameterValueSet"):
                    row = {}
                    for a in s.findall("ParameterAssignment"):
                        n = self._param(_attr(a, "parameterRef", where), where)
                        row[n] = self._typed(n, _attr(a, "value", where), where)
                    rows.append(row)
                if not rows or len({tuple(sorted(r)) for r in rows}) != 1:
                    raise SpecError(f"{where}: every ParameterValueSet assigns the same "
                                    f"parameters")
                self.plugins.append(Rows(rows))
            else:
                raise SpecError(f"{self.path}: {d.tag} is not a deterministic distribution")

    def _single(self, el, name, where):
        if el.tag == "DistributionSet":
            vals = [self._typed(name, _attr(e, "value", where), where)
                    for e in el.findall("Element")]
            if not vals:
                raise SpecError(f"{where}: DistributionSet is empty")
            return [{name: v} for v in vals]
        if el.tag == "DistributionRange":
            step = _float(el, "stepWidth", where)
            lo, hi = _range(el, where, required=True)
            if not step > 0 or hi < lo:
                raise SpecError(f"{where}: DistributionRange needs stepWidth > 0 and "
                                f"lowerLimit <= upperLimit")
            n = int(math.floor((hi - lo) / step + 1e-9)) + 1
            return [{name: self._typed(name, round(lo + i * step, 12), where)}
                    for i in range(n)]
        raise SpecError(f"{where}: {el.tag} is not a deterministic distribution")

    def _check_names(self):
        seen = {}
        for p in self.plugins:
            for n in getattr(p, "names", ()):
                if n in seen and seen[n] is not p:
                    raise SpecError(f"{self.path}: {n} is given by two distributions")
                seen[n] = p


class Rows(plugins.Plugin):
    """Deterministic rows of the standard elements."""
    name = "deterministic"
    deterministic = True

    def __init__(self, rows):
        self._rows = rows
        self.names = tuple(rows[0])

    def rows(self):
        return self._rows
