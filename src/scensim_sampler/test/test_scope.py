"""scensim #194: a StoryboardElementStateCondition's storyboardElementRef resolves as SSv2 resolves
it (openscenario_interpreter scope.cpp / scope.hpp at the pinned fork): in the frame of the element
whose trigger holds it, then outward, never into a sibling's named frame. pytest-free: the Isaac
lane runs this suite without pytest (scripts/test_isaac_lane.py)."""
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scensim_sampler import scope  # noqa: E402

TRUE = ('<StartTrigger><ConditionGroup><Condition name="t" delay="0" conditionEdge="none">'
        '<ByValueCondition><SimulationTimeCondition value="0" rule="greaterThan"/>'
        '</ByValueCondition></Condition></ConditionGroup></StartTrigger>')


def watch(ref, kind="maneuver", state="completeState"):
    return ('<StartTrigger><ConditionGroup><Condition name="w" delay="0" conditionEdge="none">'
            f'<ByValueCondition><StoryboardElementStateCondition storyboardElementType="{kind}" '
            f'storyboardElementRef="{ref}" state="{state}"/></ByValueCondition></Condition>'
            '</ConditionGroup></StartTrigger>')


def event(name, trigger=TRUE):
    return (f'<Event name="{name}" priority="parallel"><Action name="{name}_a"><UserDefinedAction>'
            f'<CustomCommandAction type=":"/></UserDefinedAction></Action>{trigger}</Event>')


def group(name, maneuvers):
    body = "".join(f'<Maneuver name="{m}">{"".join(evs)}</Maneuver>' for m, evs in maneuvers)
    return (f'<ManeuverGroup name="{name}" maximumExecutionCount="1">'
            f'<Actors selectTriggeringEntities="false"/>{body}</ManeuverGroup>')


def storyboard(groups, act_name="a", story_name="s", act_trigger=TRUE):
    return ET.fromstring(
        f'<Storyboard><Init><Actions/></Init><Story name="{story_name}"><Act name="{act_name}">'
        f'{"".join(groups)}{act_trigger}</Act></Story><StopTrigger/></Storyboard>')


def frame_of(root, event_name):
    """The element a condition in `event_name`'s StartTrigger resolves in: that Event."""
    tree, by_el = scope.tree(root)
    el = root.find(f".//Event[@name='{event_name}']")
    return by_el[el]


def resolve(root, event_name, ref):
    return scope.resolve(ref, frame_of(root, event_name))


def refused(fn, words):
    try:
        fn()
    except scope.ScopeError as e:
        assert words in str(e), (words, str(e))
        return
    raise AssertionError(f"not refused ({words})")


# --- issue 190's r2 case: a maneuver of a sibling ManeuverGroup --------------------------------

def test_a_bare_name_in_a_sibling_groups_frame_is_not_visible():
    root = storyboard([group("rep", [("m1", [event("e1")])]),
                       group("watch", [("w", [event("we", watch("m1"))])])])
    refused(lambda: resolve(root, "we", "m1"),
            'No such variable named "m1" of type StoryboardElement')


def test_a_prefix_reaches_into_the_sibling_group():
    root = storyboard([group("rep", [("m1", [event("e1")])]),
                       group("watch", [("w", [event("we", watch("rep::m1"))])])])
    x = resolve(root, "we", "rep::m1")
    assert (x.kind, x.name, x.parent.name) == ("maneuver", "m1", "rep")


# --- the outward walk ----------------------------------------------------------------------------

def test_a_bare_name_resolves_outward_from_the_referring_event():
    root = storyboard([group("g1", [("m", [event("e1"), event("e2", watch("e1", "event"))])]),
                       group("g2", [("m2", [event("e3", watch("g1", "maneuverGroup"))])])])
    assert resolve(root, "e2", "e1").name == "e1"            # its maneuver's events
    x = resolve(root, "e3", "g1")                            # the act's maneuver groups
    assert (x.kind, x.name) == ("maneuverGroup", "g1")
    assert resolve(root, "e3", "a").kind == "act"            # the story's acts
    assert resolve(root, "e3", "s").kind == "story"          # the storyboard's stories


def test_the_nearest_frame_wins():
    # m is both g1's maneuver (an outer frame of e1) and g2's: from e1, g1's
    root = storyboard([group("g1", [("m", [event("e1", watch("m"))])]),
                       group("g2", [("m", [event("e2")])])])
    assert resolve(root, "e1", "m").parent.name == "g1"


def test_an_absolute_name_starts_from_the_outermost_frame():
    root = storyboard([group("g1", [("m", [event("e1", watch("::Storyboard::s::a::g2::m"))])]),
                       group("g2", [("m", [event("e2")])])])
    assert resolve(root, "e1", "::Storyboard::s::a::g2::m").parent.name == "g2"


# --- SSv2's errors ---------------------------------------------------------------------------------

def test_two_matches_in_unnamed_frames_are_ambiguous():
    # two unnamed groups (unnamed frames, searched breadth first) each hold maneuver m
    root = storyboard([group("", [("m", [event("e1")])]), group("", [("m", [event("e2")])])],
                      act_trigger=watch("m"))
    tree, by_el = scope.tree(root)
    act = by_el[root.find(".//Act")]
    refused(lambda: scope.resolve("m", act), "Ambiguous reference to")


def test_an_unknown_prefix_is_no_such_variable():
    root = storyboard([group("g1", [("m", [event("e1", watch("nope::m"))])])])
    refused(lambda: resolve(root, "e1", "nope::m"), "No such variable named")


# --- the kind is not part of the lookup (SSv2: find<StoryboardElement>) ---------------------------

def test_the_nearest_element_of_that_name_is_taken_whatever_its_kind():
    root = storyboard([group("g1", [("x", [event("e1")])]),
                       group("g2", [("m2", [event("x", watch("x", "maneuver"))])])])
    # from event x's own frame: its maneuver m2's events include x itself
    assert resolve(root, "x", "x").kind == "event"


# --- the checker names what SSv2 refuses ----------------------------------------------------------

def test_the_checker_refuses_the_sibling_reference_in_ssv2s_words():
    from scensim_sampler import subset
    sb = storyboard([group("rep", [("m1", [event("e1")])]),
                     group("watch", [("w", [event("we", watch("m1"))])])])
    xosc = ('<OpenSCENARIO><FileHeader revMajor="1" revMinor="3" date="2026-12-07T00:00:00" '
            'author="t" description="t"/><ParameterDeclarations/><CatalogLocations/>'
            '<RoadNetwork/><Entities/>' + ET.tostring(sb, encoding="unicode") + '</OpenSCENARIO>')
    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "sibling.xosc"
        p.write_text(xosc)
        v = subset.check(p)
    assert not v.compiles, v.line()
    assert 'No such variable named "m1"' in v.line(), v.line()


# --- the corpus: CS4's fault watches the cut-in action, as written for SSv2 ----------------------

def test_cs4s_fault_watches_the_cut_in_action():
    # a bare "cut_in" from the fault event is the nearest element of that name: the cut_in
    # ManeuverGroup (it starts with the act), not the lane change; the qualified name is the action
    xosc = Path(__file__).resolve().parents[1] / "examples/cases/cs4_lidar_dropout_cutin.xosc"
    sb = ET.parse(xosc).getroot().find("Storyboard")
    [(where, ref, frame)] = scope.references(sb)
    x = scope.resolve(ref, frame)
    assert (x.kind, x.name, x.parent.kind) == ("action", "cut_in", "event"), (ref, x.kind)
