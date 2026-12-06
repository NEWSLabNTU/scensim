"""The claim spec and the system under test (testing framework step 2, the spec part;
docs/design/testing-framework.md sections 2.2 and 2.4).

A claim spec (YAML) names what is claimed and how it is tested, all of it fixed before the
first run:

    id: walker_night_p05            # the claim's directory name under the claims root
    scenario: <xosc>
    requirements: [no_contact, ttc_min]   # names, {name, args} or formulas, as a suite's
    p0: 0.05                        # the failure probability claimed not exceeded
    alpha: 0.05                     # default
    critical_cells: []              # each {name, ...}: m cells, each tested at alpha/(m+1)
    test: zero_failure | mixture
    budget: <runs>                  # the mixture e-process's; required there
    harness_cap: 0.02               # default; harness errors above it void the claim
    reason_table: {version: 2}      # scensim.error_classes' table the claim classes with
    run_seed: <int>
    scales: {<requirement>: <positive number>}   # the exchangeability gate's
    system: {pilot, car, world, simulator, scensim}

`retry` is refused (a retried error is not a sample). `open_claim` writes the spec's
`spec.json` and its sha256 under the claim's directory; `load_opened` refuses a spec.json that
no longer has that sha256. A run whose system under test (`system_under_test`) differs from
the spec's is refused (`check_system`), naming what differs.
"""
import hashlib
import json
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

TESTS = ("zero_failure", "mixture")
SYSTEM_KEYS = ("pilot", "car", "world", "simulator", "scensim")
SPEC_FILE = "spec.json"
SHA_FILE = "spec.sha256"
EGO = "ego"
UNKNOWN_VERSION = "simulator version unknown"
_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


class ClaimRefused(Exception):
    pass


@dataclass
class ClaimSpec:
    id: str
    scenario: str
    requirements: list
    p0: float
    alpha: float = 0.05
    critical_cells: list = field(default_factory=list)
    test: str = "zero_failure"
    budget: "int | None" = None
    harness_cap: float = 0.02
    reason_table: dict = field(default_factory=dict)
    run_seed: int = 0
    system: dict = field(default_factory=dict)
    scales: dict = field(default_factory=dict)


_FIELDS = tuple(ClaimSpec.__dataclass_fields__)
_REQUIRED = ("id", "scenario", "requirements", "p0", "test", "reason_table", "run_seed",
             "system")


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def problems(spec: dict) -> list:
    """Every problem with a claim spec (a dict as read from its YAML), [] when there is none."""
    if not isinstance(spec, dict):
        return ["a claim spec is a mapping"]
    out = []
    if "retry" in spec:
        out.append("retry: refused in a claim (a retried error replaces an outcome, so the runs "
                   "are no longer a sample; testing-framework.md section 2.4)")
    for k in sorted(set(spec) - set(_FIELDS) - {"retry"}):
        out.append(f"{k}: not a claim spec key (keys: {', '.join(_FIELDS)})")
    for k in _REQUIRED:
        if k not in spec:
            out.append(f"{k}: missing")
    if "id" in spec and not (isinstance(spec["id"], str) and _ID.match(spec["id"])):
        out.append(f"id: {spec['id']!r} is not a name (letters, digits, _ . -)")
    if "scenario" in spec and not (isinstance(spec["scenario"], str) and spec["scenario"]):
        out.append("scenario: expected a path")
    if "requirements" in spec and not (isinstance(spec["requirements"], list)
                                       and spec["requirements"]
                                       and all(isinstance(r, (str, dict))
                                               for r in spec["requirements"])):
        out.append("requirements: expected a non-empty list of requirements, each a name, a "
                   "name with args or a formula (as a suite's)")
    for k in ("p0", "alpha"):
        if k in spec and not (_num(spec[k]) and 0 < spec[k] < 1):
            out.append(f"{k}: {spec[k]!r} is not in (0, 1)")
    if "harness_cap" in spec and not (_num(spec["harness_cap"]) and 0 <= spec["harness_cap"] < 1):
        out.append(f"harness_cap: {spec['harness_cap']!r} is not in [0, 1)")
    test = spec.get("test", "zero_failure")
    if test not in TESTS:
        out.append(f"test {test!r} is not one of {', '.join(TESTS)}")
    budget = spec.get("budget")
    if budget is not None and not (_int(budget) and budget > 0):
        out.append(f"budget: {budget!r} is not a positive number of runs")
    if test == "mixture" and budget is None:
        out.append("test mixture needs a budget (the runs after which it stops not shown), "
                   "declared before the first run")
    cells = spec.get("critical_cells", [])
    if not (isinstance(cells, list) and all(isinstance(c, dict) for c in cells)):
        out.append("critical_cells: expected a list of cells (mappings)")
    if "reason_table" in spec and not (isinstance(spec["reason_table"], dict)
                                       and _int(spec["reason_table"].get("version"))):
        out.append("reason_table: expected {version: <int>} (scensim.error_classes' table)")
    if "run_seed" in spec and not _int(spec["run_seed"]):
        out.append(f"run_seed: {spec['run_seed']!r} is not an integer")
    scales = spec.get("scales", {})
    if not isinstance(scales, dict) or not all(_num(v) and v > 0 for v in scales.values()):
        out.append("scales: expected {requirement: positive number}")
    system = spec.get("system")
    if "system" in spec:
        if not isinstance(system, dict):
            out.append("system: expected {" + ", ".join(SYSTEM_KEYS) + "}")
        else:
            for k in SYSTEM_KEYS:
                if k not in system:
                    out.append(f"system.{k}: missing (the system under test names all of "
                               f"{', '.join(SYSTEM_KEYS)})")
            for k in sorted(set(system) - set(SYSTEM_KEYS)):
                out.append(f"system.{k}: not a part of the system under test")
            sim = system.get("simulator")
            if "simulator" in system and not (isinstance(sim, dict) and sim.get("name")
                                              and sim.get("version")):
                out.append(f"system.simulator: {sim!r}: {UNKNOWN_VERSION} (a claim names the "
                           "simulator and its version: two builds are two systems)")
    return out


def _spec(doc: dict, where) -> ClaimSpec:
    bad = problems(doc)
    if bad:
        raise ClaimRefused(f"{where}: " + "; ".join(bad))
    return ClaimSpec(**{k: doc[k] for k in _FIELDS if k in doc})


def load_spec(path) -> ClaimSpec:
    """The claim spec at `path` (YAML), refused with every problem it has."""
    path = Path(path)
    return _spec(yaml.safe_load(path.read_text()) or {}, path)


def _canonical(spec: ClaimSpec) -> bytes:
    return (json.dumps(asdict(spec), indent=2, sort_keys=True) + "\n").encode()


def open_claim(spec: ClaimSpec, claims_dir: Path) -> Path:
    """`claims_dir/<id>/` with the spec frozen in it (spec.json and its sha256); an id already
    opened is refused."""
    bad = problems(asdict(spec))
    if bad:
        raise ClaimRefused(f"claim {spec.id}: " + "; ".join(bad))
    d = Path(claims_dir) / spec.id
    if d.exists():
        raise ClaimRefused(f"claim {spec.id}: already opened ({d}); a new claim takes a new id")
    d.mkdir(parents=True)
    data = _canonical(spec)
    (d / SPEC_FILE).write_bytes(data)
    (d / SHA_FILE).write_text(hashlib.sha256(data).hexdigest() + "\n")
    return d


def load_opened(claim_dir) -> ClaimSpec:
    """An opened claim's spec, refused when spec.json no longer has the sha256 it was opened
    with (a spec is frozen at opening)."""
    d = Path(claim_dir)
    data = (d / SPEC_FILE).read_bytes()
    want = (d / SHA_FILE).read_text().strip()
    got = hashlib.sha256(data).hexdigest()
    if got != want:
        raise ClaimRefused(f"{d / SPEC_FILE}: its sha256 {got} is not the {want} it was opened "
                           "with; an opened spec is frozen (open a new claim instead)")
    return _spec(json.loads(data), d / SPEC_FILE)


def system_under_test(result: dict, sample: dict) -> dict:
    """What a run ran, as a claim names it: the ego's pilot (kind, its overlays' commits, the
    Autoware fix overlay or stock packages (issue 236), its control component), the car (spec_hash), the world (its hash), the simulator (name and
    version) and the scensim commit."""
    prov = result.get("provenance") or {}
    pilot = (result.get("pilots") or {}).get(EGO) or {}
    sim = prov.get("simulator")
    version = ((prov.get("carla") or {}).get("version") if sim == "carla"
               else (prov.get("isaac") or {}).get("version") if sim == "isaac" else None)
    return {
        "pilot": {"kind": pilot.get("kind"),
                  "overlays": (prov.get("overlays") or {}).get(EGO),
                  "autoware_overlay": (prov.get("autoware_overlay") or {}).get(EGO),
                  "component": (prov.get("components") or {}).get(EGO)},
        "car": ((sample or {}).get("car") or {}).get("spec_hash"),
        "world": ((sample or {}).get("world") or {}).get("hash"),
        "simulator": {"name": sim, "version": version},
        "scensim": prov.get("swb"),
    }


def same_system(a: dict, b: dict) -> list:
    """The parts of the system under test in which `a` and `b` differ, [] when none."""
    return [k for k in SYSTEM_KEYS if (a or {}).get(k) != (b or {}).get(k)]


def check_system(spec: ClaimSpec, result: dict, sample: dict) -> dict:
    """A run's system under test, refused (naming each part, the claim's and the run's) when it
    is not the claim's: such a run is not counted (testing-framework.md section 2.2)."""
    sut = system_under_test(result, sample)
    if not sut["simulator"].get("version"):
        raise ClaimRefused(f"claim {spec.id}: the run's {UNKNOWN_VERSION} "
                           f"({sut['simulator'].get('name')!r}); it is not counted")
    # roadmap 096 C: a part the stack did not start, which no describe: command said anything
    # of, is not a system a claim can name (the user's decision, 2026-12-02)
    ext = (result.get("provenance") or {}).get("external") or {}
    undescribed = sorted(e for e, x in ext.items() if not (x or {}).get("described"))
    if undescribed:
        raise ClaimRefused(f"claim {spec.id}: the run's {', '.join(undescribed)} ran outside the "
                           f"stack and is undescribed ({(ext[undescribed[0]] or {}).get('why')}): "
                           f"the claim cannot say what it ran; it is not counted")
    diff = same_system(spec.system, sut)
    if diff:
        raise ClaimRefused(f"claim {spec.id}: the run's system under test is not the claim's: "
                           + "; ".join(f"{k} {sut.get(k)!r}, the claim's {spec.system.get(k)!r}"
                                       for k in diff))
    return sut
