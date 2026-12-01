"""Optional entities on seats (roadmap 092, K8 gap 3; scenario-description.md section 2a, item
3): an entity whose own Properties carry `scensim.present = $<boolean parameter>` is, where the
parameter is false, an entity SSv2 never adds. The run's copy of the scenario keeps its
ScenarioObject (removing it is a parse error in SSv2: "No such name of entity") and drops only
its Init Privates, so no Init TeleportAction adds it; SSv2 then reads it as a never-added entity.
Where every such parameter is true the copy is the source byte for byte.

The subset checker (scensim_sampler.subset) refuses the forms this does not model: a literal or
non-boolean value, the ego, no Init teleport, an Add or Delete on it, an Init position relative
to it.
"""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

PRESENT = "scensim.present"
KINDS = ("Vehicle", "Pedestrian", "MiscObject")
FALSE = ("false", "0")


class PresentError(ValueError):
    pass


def optional_entities(root):
    """{entity: parameter name} of every ScenarioObject with `scensim.present = $<name>`."""
    out = {}
    for obj in root.findall("Entities/ScenarioObject"):
        for kind in KINDS:
            for p in obj.findall(f"{kind}/Properties/Property"):
                if p.get("name") == PRESENT:
                    value = (p.get("value") or "").strip()
                    if not value.startswith("$"):
                        raise PresentError(f"{obj.get('name')}: {PRESENT} = {value!r} is not a "
                                           "$<parameter>")
                    out[obj.get("name")] = value[1:]
    return out


def absent(root, parameters):
    """The optional entities whose parameter is false: the run's value, else the declared one."""
    declared = {pd.get("name"): pd.get("value")
                for pd in root.findall("ParameterDeclarations/ParameterDeclaration")}
    out = []
    for name, param in optional_entities(root).items():
        if param in (parameters or {}):
            value = parameters[param]
        elif param in declared:
            value = declared[param]
        else:
            raise PresentError(f"{name}: {PRESENT} reads ${param}, which is not declared")
        if str(value).strip().lower() in FALSE:
            out.append(name)
    return out


def drop_init(data: bytes, names) -> bytes:
    """`data` without the Init Privates of `names`, every other byte kept."""
    text = data.decode("utf-8")
    start = text.find("<Init>")
    end = text.find("</Init>", start)
    if start < 0 or end < 0:
        raise PresentError("no <Init>...</Init> to drop an entity's Privates from")
    init = text[start:end]
    for name in names:
        pat = re.compile(r"[ \t]*<Private\s+entityRef\s*=\s*([\"'])" + re.escape(name)
                         + r"\1\s*>.*?</Private>[ \t]*\r?\n?", re.S)
        init = pat.sub("", init)
    out = (text[:start] + init + text[end:]).encode("utf-8")
    root = ET.fromstring(out)
    left = [pr.get("entityRef") for pr in root.findall("Storyboard/Init/Actions/Private")
            if pr.get("entityRef") in names]
    if left:
        raise PresentError(f"an Init Private of {', '.join(left)} is not where it was looked "
                           "for (a self-closing or nested Private)")
    return out


def resolve(source, parameters):
    """(the scenario's bytes for a run with `parameters`, the entities absent in it)."""
    data = Path(source).read_bytes()
    root = ET.fromstring(data)
    names = absent(root, parameters)
    if not names:
        return data, []
    return drop_init(data, names), names


def for_run(copy, parameters, scenario_file):
    """(copy, the file SSv2 runs) for a run: where an optional entity is absent, the run's copy
    with its Init Privates dropped, and SSv2 runs that copy (as it runs a layout's copy);
    otherwise both unchanged."""
    applied = apply(copy, parameters)
    if applied is copy:
        return copy, scenario_file
    return applied, Path(applied["path"])


def apply(copy, parameters):
    """The run's copy (layouts.keep_source's or write_copy's `copy`) with the absent entities'
    Init Privates dropped, `copy["absent"]` naming them; unchanged where none is absent."""
    from scensim import layouts   # noqa: PLC0415
    path = Path(copy["path"])
    data, names = resolve(path, parameters)
    if not names:
        return copy
    path.write_bytes(data)
    return dict(copy, sha256=layouts.sha256(data), absent=names)
