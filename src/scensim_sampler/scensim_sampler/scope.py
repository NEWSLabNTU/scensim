"""A storyboardElementRef resolved as SSv2 resolves it (scensim #194).

SSv2's interpreter (openscenario_interpreter: scope.cpp, scope.hpp, syntax/storyboard_element.hpp
at the pinned fork) gives every storyboard element a frame named after it, holding its children
as variables (sibling names are unique). A StoryboardElementStateCondition resolves its ref in
the frame of the element whose trigger holds it: an Event's StartTrigger in the Event, an Act's
triggers in the Act, the Storyboard's StopTrigger in the Storyboard (a frame named "Storyboard",
below an outermost frame that holds no storyboard element).

- A bare name (`find<T>(Name)`): breadth first through the frame's variables and its unnamed
  inner frames (an element with an empty name), then the same from the enclosing frame, out to
  the outermost. One match at a level is taken; more is "Ambiguous reference to"; none at all is
  "No such variable named ... of type StoryboardElement".
- `a::b::name` (`lookupFrame`, `resolvePrefix`): frames named `a` among the enclosing frame's
  inner frames (else, depth first, among its unnamed inner frames' inner frames); none: one frame
  further out; at the outermost frame, that frame itself. Several: "There are multiple
  StoryboardElements that can be referenced by the name". The rest resolves in the frame found.
- `::a::...` (absolute): from the outermost frame.
- The lookup is `find<StoryboardElement>`: the nearest element of that name, whatever its kind.

The elements are any objects with `kind`, `name`, `children` and `parent` (the storyboard's root
of kind "storyboard", parent None): scensim_batch's Nodes, or `tree`'s from the XML, so the
checker and the batch read one rule.
"""
import xml.etree.ElementTree as ET

KINDS = {"Story": "story", "Act": "act", "ManeuverGroup": "maneuverGroup",
         "Maneuver": "maneuver", "Event": "event", "Action": "action"}
CHILDREN = {"Storyboard": "Story", "Story": "Act", "Act": "ManeuverGroup",
            "ManeuverGroup": "Maneuver", "Maneuver": "Event", "Event": "Action"}


class ScopeError(ValueError):
    pass


class _Outermost:
    """SSv2's outermost frame: the storyboard's frame is its one named inner frame."""

    name, kind, parent = "", "outermost", None

    def __init__(self, storyboard):
        self.children = [storyboard]


class Element:
    def __init__(self, kind, name, children=(), el=None):
        self.kind, self.name, self.el = kind, name, el
        self.children = list(children)
        self.parent = None
        for ch in self.children:
            ch.parent = self


def tree(storyboard_el):
    """`(root, {xml element: Element})` for a Storyboard element."""
    by_el = {}

    def make(el):
        kids = [make(c) for c in el.findall(CHILDREN[el.tag])] if el.tag in CHILDREN else []
        x = Element(KINDS.get(el.tag, "storyboard"), el.get("name", ""), kids, el)
        by_el[el] = x
        return x

    return make(storyboard_el), by_el


def _frame_name(x):
    return "Storyboard" if x.kind == "storyboard" else (x.name or "")


def _top(x):
    while x.parent is not None:
        x = x.parent
    return x


class _Frames:
    def __init__(self, frame):
        self.root = _top(frame)
        self.outermost = _Outermost(self.root)

    def outer(self, f):
        if f is self.outermost:
            return None
        return self.outermost if f is self.root else f.parent

    def find(self, f, name):
        """SSv2's find<StoryboardElement>(Name), from frame `f` outward."""
        while f is not None:
            level = [f]
            while level:
                hits = [c for g in level for c in g.children
                        if c.kind not in ("storyboard", "outermost") and c.name == name]
                if len(hits) == 1:
                    return hits[0]
                if hits:
                    raise ScopeError(f"Ambiguous reference to {name!r}")
                level = [c for g in level for c in g.children if not _frame_name(c)]
            f = self.outer(f)
        raise ScopeError(f'No such variable named "{name}" of type StoryboardElement')

    def resolve_prefix(self, f, prefix):
        out = [c for c in f.children if _frame_name(c) == prefix]
        if not out:
            for c in f.children:
                if not _frame_name(c):
                    out += self.resolve_prefix(c, prefix)
        return out

    def find_prefixed(self, f, prefixes, name, shown):
        if not prefixes:
            return self.find(f, name)
        found = self.resolve_prefix(f, prefixes[0])
        if not found:
            raise ScopeError(f'No such variable named "{shown}" of type StoryboardElement')
        if len(found) > 1:
            raise ScopeError(f"Ambiguous reference to {shown!r}")
        return self.find_prefixed(found[0], prefixes[1:], name, shown)

    def lookup_frame(self, f, prefix, shown):
        while f is not self.outermost:
            outer = self.outer(f)
            sib = self.resolve_prefix(outer, prefix)
            if len(sib) == 1:
                return sib[0]
            if sib:
                raise ScopeError("There are multiple StoryboardElements that can be referenced "
                                 f"by the name {shown!r}.")
            f = outer
        return f


def resolve(ref, frame):
    """The element `ref` names, from `frame` (the element whose trigger holds the condition),
    as SSv2 resolves it; ScopeError with SSv2's words where SSv2 refuses it."""
    parts = str(ref).split("::")
    absolute = len(parts) > 1 and parts[0] == ""
    if absolute:
        parts = parts[1:]
    *prefixes, name = parts
    fr = _Frames(frame)
    if absolute:
        return fr.find_prefixed(fr.outermost, prefixes, name, ref)
    if not prefixes:
        return fr.find(frame, name)
    return fr.find_prefixed(fr.lookup_frame(frame, prefixes[0], ref), prefixes[1:], name, ref)


def references(storyboard_el):
    """`[(where, ref, frame Element)]`: each StoryboardElementStateCondition under the
    Storyboard, with the element it resolves in (an Event, an Act or the Storyboard)."""
    root, by_el = tree(storyboard_el)
    out = []

    def walk(el, path, frame):
        for trig in (t for t in el if t.tag in ("StartTrigger", "StopTrigger")):
            for c in trig.iter("StoryboardElementStateCondition"):
                out.append((f"{path}/{trig.tag}", c.get("storyboardElementRef"), frame))
        tag = CHILDREN.get(el.tag)
        for ch in (el.findall(tag) if tag else []):
            walk(ch, f"{path}/{ch.tag}[@name='{ch.get('name')}']", by_el[ch])

    walk(storyboard_el, "/Storyboard", root)
    return out


def check(storyboard_el):
    """`[(where, ref, SSv2's message)]` for each ref SSv2 refuses."""
    bad = []
    for where, ref, frame in references(storyboard_el):
        try:
            resolve(ref, frame)
        except ScopeError as e:
            bad.append((where, ref, str(e)))
    return bad


if __name__ == "__main__":     # a quick look: python3 -m scensim_sampler.scope <xosc>
    import sys
    sb = ET.parse(sys.argv[1]).getroot().find("Storyboard")
    for where, ref, why in check(sb):
        print(f"{where}: {ref!r}: {why}")
