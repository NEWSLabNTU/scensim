"""scensim #194: the batch resolves a StoryboardElementStateCondition's storyboardElementRef as SSv2
does (scensim_sampler.scope, openscenario_interpreter scope.cpp): from the element whose trigger
holds the condition, outward, never into a sibling's named frame; what SSv2's preprocessor
refuses, the compile refuses in SSv2's words."""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_storyboard import NIGHT, case, event, speed, story, time_trigger, torch  # noqa: E402


def state_trigger(ref, kind, state):
    return ('<StartTrigger><ConditionGroup><Condition name="s" delay="0" '
            'conditionEdge="none"><ByValueCondition><StoryboardElementStateCondition '
            f'storyboardElementType="{kind}" storyboardElementRef="{ref}" '
            f'state="{state}"/></ByValueCondition></Condition></ConditionGroup></StartTrigger>')


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Refs(unittest.TestCase):
    def compile(self, p):
        from scensim_batch import compile as C
        from test_core import StraightWorld
        return C.compile_scenario(p, [{"values": {}}], StraightWorld(), provides=NIGHT)

    def test_an_action_of_a_sibling_event_is_not_visible_by_its_bare_name(self):
        # from e2's frame SSv2 sees e2's actions, its maneuver's events, ... never e1's actions
        from scensim_batch.compile import CompileError
        p = case(story(event("e1", speed(7.0), time_trigger(0.5)),
                       event("e2", speed(9.0), state_trigger("e1_a", "action", "startTransition"))))
        with self.assertRaisesRegex(CompileError,
                                    'No such variable named "e1_a" of type StoryboardElement'):
            self.compile(p)

    def test_the_same_action_through_its_events_prefix_runs(self):
        from test_core import DT, Accel, PointMass, StraightWorld, cmds
        from sim_vehicle_ecu import batch as ecu_batch
        from scensim_batch import core
        p = case(story(event("e1", speed(7.0), time_trigger(0.5)),
                       event("e2", speed(9.0),
                             state_trigger("e1::e1_a", "action", "startTransition"))))
        c = self.compile(p)
        c.y[:, c.index("ego")] = 3.5
        comp = ecu_batch.load_batch(Accel, {}, {}, [1])
        run = core.BatchRun(c, StraightWorld(), PointMass(c.n), comp, route_length=2000.0)
        run.reset()
        sb = run.storyboard
        for _ in range(30):
            run.step(cmds(1, 0.0), DT)
        self.assertEqual(int(sb.count[id(sb.by_name("event", "e2"))][0]), 1)

    def test_the_nearest_element_is_watched_whatever_its_kind(self):
        # SSv2 looks the name up as a StoryboardElement (find<StoryboardElement>): e2's own
        # maneuver m is found from e2's frame even though the condition says "event"
        from test_core import DT, Accel, PointMass, StraightWorld, cmds
        from sim_vehicle_ecu import batch as ecu_batch
        from scensim_batch import core
        p = case(story(event("e1", speed(7.0), time_trigger(0.5)),
                       event("e2", speed(9.0), state_trigger("m", "event", "runningState"))))
        c = self.compile(p)
        c.y[:, c.index("ego")] = 3.5
        comp = ecu_batch.load_batch(Accel, {}, {}, [1])
        run = core.BatchRun(c, StraightWorld(), PointMass(c.n), comp, route_length=2000.0)
        run.reset()
        sb = run.storyboard
        for _ in range(5):
            run.step(cmds(1, 0.0), DT)
        # the maneuver runs from the act's start, so e2 starts at once
        self.assertEqual(int(sb.count[id(sb.by_name("event", "e2"))][0]), 1)


if __name__ == "__main__":
    unittest.main()
