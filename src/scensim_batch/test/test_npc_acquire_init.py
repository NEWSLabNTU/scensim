"""AcquirePositionAction in Init on a default vehicle (roadmap 092, after K2.3's story form).

SSv2 (scenario_simulator_v2 bacd9865) runs Init's actions before the story's first tick, in
each Private's order; an AcquirePositionAction there is the same action as in the story
(acquire_position_action.hpp 42-46, vehicle_entity.cpp 178-200): it completes at once, a goal on
no lanelet is the semantic error "Goal of the vehicle entity should be on lane.", and the vehicle
routes to it by lanelet2's shortest path without lane changes. So the Init form must behave as
the story form started on the first tick: the cases here are test_npc_acquire_position's, moved
into Init.
"""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE))

import test_npc_acquire_position as story_form  # noqa: E402
from test_npc_acquire_position import (  # noqa: E402
    CATALOGS, DEMO, OFF_LANE, demo_use, scenario, shortest, torch)



def acquire(gx, gy, h):
    return ('<PrivateAction><RoutingAction><AcquirePositionAction><Position>'
            f'<WorldPosition x="{gx}" y="{gy}" z="0" h="{h}" p="0" r="0" /></Position>'
            '</AcquirePositionAction></RoutingAction></PrivateAction>')


def init_scenario(start, goal, goal_param=False):
    """test_npc_acquire_position.scenario with the AcquirePositionAction moved from the story
    into the npc's Init Private, after its teleport and its speed."""
    text = scenario(start, goal, goal_param=goal_param)
    gx, gy = ("$gx", "$gy") if goal_param else (goal[0], goal[1])
    story = ('<Action name="npc_route">' + acquire(gx, gy, goal[2]) + '</Action>')
    assert text.count(story) == 1
    text = text.replace(story, "")
    anchor = "</SpeedAction></LongitudinalAction></PrivateAction></Private>"
    assert text.count(anchor) == 1
    return text.replace(anchor, anchor.replace("</Private>", acquire(gx, gy, goal[2])
                                               + "</Private>"))


class InitFormSubset(unittest.TestCase):
    def check(self, text):
        from scensim_sampler import subset
        p = Path(tempfile.mkdtemp()) / "init_acquire.xosc"
        p.write_text(text)
        return subset.check(p)

    def test_i5_the_subset_runs_it_on_a_default_vehicle(self):
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        v = self.check(init_scenario(start, goal))
        self.assertFalse(any("AcquirePositionAction" in c for c in v.to_dict()["conditions"]),
                         v.to_dict()["conditions"])

    def test_i6_assign_route_in_init_is_no_longer_pending(self):
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        text = init_scenario(start, goal).replace(
            acquire(goal[0], goal[1], goal[2]),
            '<PrivateAction><RoutingAction><AssignRouteAction><Route name="r" closed="false">'
            f'<Waypoint routeStrategy="shortest"><Position><WorldPosition x="{start[0]}" '
            f'y="{start[1]}" z="0" h="{start[2]}" /></Position></Waypoint>'
            f'<Waypoint routeStrategy="shortest"><Position><WorldPosition x="{goal[0]}" '
            f'y="{goal[1]}" z="0" h="{goal[2]}" /></Position></Waypoint></Route>'
            '</AssignRouteAction></RoutingAction></PrivateAction>')
        v = self.check(text)
        self.assertFalse(any("AssignRouteAction" in c for c in v.to_dict()["conditions"]))


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class AcquirePositionInInit(story_form.AcquirePositionOnADefaultVehicle):
    """The story form's fixture (Town01, lanelet2's oracle, run_npc), Init's cases."""

    # the story form's own cases run in their own module, not again here
    test_t1_i1s_lead_turns_onto_the_main_road = None
    test_t2_a_long_route_keeps_its_plan_through_a_replan = None
    test_t3_a_goal_on_the_default_path_changes_nothing = None
    test_t4_a_goal_unreachable_without_a_lane_change = None
    test_t5_a_goal_off_every_lanelet_ends_its_slot = None
    test_t6_it_does_not_stop_at_the_goal = None
    test_t7_the_action_completes_on_its_start_tick = None
    test_t8_off_a_lanelet_at_the_start_no_waypoint = None
    test_t9_every_pair_routes_as_lanelet2 = None
    test_t10_the_demos_uses_turn_where_lanelet2_turns = None

    def test_i1_a_goal_on_the_default_path_changes_nothing(self):
        """i4's oncoming car, goal on its start lanelet: every pose bit-identical to the same
        scenario without the action (the story form's T3, in Init)."""
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        run, with_goal = self.run_npc(init_scenario(start, goal), 15.0)
        _, without = self.run_npc(scenario(start, None), 15.0)
        self.assertEqual(with_goal, without)
        self.assertEqual(run.storyboard.errors, {})

    def test_i2_a_goal_off_every_lanelet_ends_its_slot_on_the_first_tick(self):
        """SSv2 throws in Init, before the story: the slot ends on its first step, outcome
        error, naming SSv2's message; the other slot runs."""
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        values = [{"values": {"gx": goal[0], "gy": goal[1]}},
                  {"values": {"gx": OFF_LANE[0], "gy": OFF_LANE[1]}}]
        run, _ = self.run_npc(init_scenario(start, goal, goal_param=True), 0.05, n=2,
                              values=values)
        self.assertEqual(run.outcome(), ["running", "error"])
        self.assertIn("Goal of the vehicle entity should be on lane", run.storyboard.errors[1])

    def test_i3_a_junction_turn_drives_lanelet2s_route_as_the_story_forms(self):
        """i1's lead: lanelet2's route turns off the straight-first followers, and the vehicle
        drives it, as the story form does (part A of AssignRouteAction: the plan is kept
        through the route replanning, scensim_batch.route_planner)."""
        start, goal = demo_use(DEMO / "incidents" / "town01_i1_lead_brake.xosc", "i1_start",
                               "i1_lead")
        s_lane = self.world.lanelet_pose(*start)[0]
        g_lane = self.world.lanelet_pose(*goal)[0]
        want = shortest(self.oracle, s_lane, g_lane)
        run, frames = self.run_npc(init_scenario(start, goal), 40.0)
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual(self.lanes_driven(frames, want)[:len(want)], want)

    def test_i4_a_teleport_after_it_in_the_same_private_is_refused(self):
        """SSv2 applies a Private's Init actions in document order, so a teleport after the
        AcquirePositionAction re-places the vehicle after its route was asked for. Not
        modelled: compile refuses that order by name (139, 2026-12-01)."""
        from scensim_batch import compile as C
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        text = init_scenario(start, goal)
        tele = ('<PrivateAction><TeleportAction><Position><WorldPosition '
                f'x="{start[0]}" y="{start[1]}" z="0" h="{start[2]}" p="0" r="0" />'
                '</Position></TeleportAction></PrivateAction>')
        a = acquire(goal[0], goal[1], goal[2])
        text = text.replace(a + "</Private>", a + tele + "</Private>")
        p = Path(tempfile.mkdtemp()) / "teleport_after.xosc"
        p.write_text(text)
        with self.assertRaisesRegex(C.CompileError,
                                    "TeleportAction after the Init AcquirePositionAction of 'npc'"):
            C.compile_scenario(p, [{}], self.world, catalogs=CATALOGS)

    def test_i4b_a_teleport_in_a_later_init_private_is_refused_too(self):
        """Init's order is the document's across Privates as well: a second Private of the
        npc teleporting it after its AcquirePositionAction is refused the same way."""
        from scensim_batch import compile as C
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        text = init_scenario(start, goal)
        tele = ('<Private entityRef="npc"><PrivateAction><TeleportAction><Position>'
                f'<WorldPosition x="{start[0]}" y="{start[1]}" z="0" h="{start[2]}" p="0" '
                'r="0" /></Position></TeleportAction></PrivateAction></Private>')
        at = text.index("</Actions></Init>")
        p = Path(tempfile.mkdtemp()) / "teleport_later.xosc"
        p.write_text(text[:at] + tele + text[at:])
        with self.assertRaisesRegex(C.CompileError,
                                    "TeleportAction after the Init AcquirePositionAction of 'npc'"):
            C.compile_scenario(p, [{}], self.world, catalogs=CATALOGS)

    def test_i7_a_masked_reset_reruns_it_for_the_reset_slots_only(self):
        """Slot 0's goal is on the default path, slot 1's off every lanelet: slot 1 ends on its
        first step. A reset of slot 1 alone runs Init's action again for it (it ends again,
        once more at its first step) and leaves slot 0 running as it was."""
        from test_npc_acquire_position import EGO, cmds
        from scensim_batch import compile as C, core, playback
        from sim_vehicle_ecu import batch as ecu_batch
        start, goal = demo_use(DEMO / "incidents" / "town01_i4_blocked_lane.xosc",
                               "i4_oncoming_start", "i4_oncoming_a")
        p = Path(tempfile.mkdtemp()) / "reset.xosc"
        p.write_text(init_scenario(start, goal, goal_param=True))
        values = [{"values": {"gx": goal[0], "gy": goal[1]}},
                  {"values": {"gx": OFF_LANE[0], "gy": OFF_LANE[1]}}]
        c = C.compile_scenario(p, values, self.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1, 1])
        run = core.BatchRun(c, self.world, playback.TruthPlayback([EGO], n=2), comp,
                            start_frames=19, step_time=0.05)
        run.reset()
        run.step(cmds(2), 0.05)
        self.assertEqual(run.outcome(), ["running", "error"])
        for _ in range(20):
            run.step(cmds(2), 0.05)
        t0 = float(run.ctx.t[0])
        run.reset(mask=[False, True])
        self.assertEqual(run.outcome()[0], "running")
        run.step(cmds(2), 0.05)
        self.assertEqual(run.outcome(), ["running", "error"])
        self.assertIn("Goal of the vehicle entity should be on lane", run.storyboard.errors[1])
        self.assertGreater(float(run.ctx.t[0]), t0)
        self.assertLess(float(run.ctx.t[1]), t0)


if __name__ == "__main__":
    unittest.main()
