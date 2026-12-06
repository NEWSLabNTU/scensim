"""AssignRouteAction on a default vehicle (roadmap 092 K2.3, part B): SSv2's assign_route_action.cpp
starts each actor's RoutePlanner on the route's waypoints (vehicle_entity.cpp 202-215: off every
lanelet, a no-op), each waypoint matched at start (a WorldPosition at 1.0 m, no box, crosswalks
excluded; none: "...could not be approximated to the proper Lane..."; a LanePosition as given).
The vehicle then drives what SSv2's RoutePlanner drives (part A; ssv2_ref.drive_lanelets is the
reference). Town01, i1's lead: 33476 -> 37233 -> 9379, where the defaults go 37014."""
import unittest

import ssv2_ref
import test_npc_acquire_position as acq
from test_npc_acquire_position import DEMO, OFF_LANE, demo_use

I1 = (DEMO / "incidents" / "town01_i1_lead_brake.xosc", "i1_start", "i1_lead")


def world_wp(p):
    return (f'<Waypoint routeStrategy="shortest"><Position><WorldPosition x="{p[0]}" '
            f'y="{p[1]}" z="0" h="{p[2]}" p="0" r="0" /></Position></Waypoint>')


def lane_wp(lane, s):
    return (f'<Waypoint routeStrategy="shortest"><Position><LanePosition roadId="" '
            f'laneId="{lane}" s="{s}" offset="0" /></Position></Waypoint>')


def assign(waypoints):
    return ('<Action name="npc_route"><PrivateAction><RoutingAction><AssignRouteAction>'
            '<Route name="r" closed="false">' + "".join(waypoints) + '</Route>'
            '</AssignRouteAction></RoutingAction></PrivateAction></Action>')


def scenario(start, waypoints, init=False):
    """acq.scenario's npc with an AssignRouteAction instead of the AcquirePositionAction: in the
    story's event (at 0.5 s, with its speed) or, `init`, in its Init."""
    text = acq.scenario(start, (0.0, 0.0, 0.0))
    a = text.index('<Action name="npc_route">')
    b = text.index("</Action>", a) + len("</Action>")
    if not init:
        return text[:a] + assign(waypoints) + text[b:]
    text = text[:a] + text[b:]
    ra = assign(waypoints)
    ra = ra[ra.index("<PrivateAction>"):ra.rindex("</PrivateAction>") + len("</PrivateAction>")]
    return text.replace("</SpeedAction></LongitudinalAction></PrivateAction></Private>",
                        "</SpeedAction></LongitudinalAction></PrivateAction>" + ra + "</Private>",
                        1)


@unittest.skipIf(acq.torch is None, "torch or sim_vehicle_ecu is not importable here")
class AssignRouteOnADefaultVehicle(unittest.TestCase):
    """The AcquirePosition suite's world, oracle and runner (borrowed, not inherited: its
    cases are its own)."""
    setUpClass = classmethod(acq.AcquirePositionOnADefaultVehicle.setUpClass.__func__)
    setUp = acq.AcquirePositionOnADefaultVehicle.setUp
    run_npc = acq.AcquirePositionOnADefaultVehicle.run_npc
    lanes_driven = acq.AcquirePositionOnADefaultVehicle.lanes_driven

    def run_assign(self, start, waypoints, seconds, init=False):
        return self.run_npc(scenario(start, waypoints, init=init), seconds)

    def want(self, start, waypoints_lane_s, distance=120.0):
        lp = self.world.lanelet_pose(*start)
        ref = ssv2_ref.RoutePlannerRef()
        ref.set_waypoints(waypoints_lane_s)
        return ssv2_ref.drive_lanelets(self.world, ref, (lp[0], lp[1]), distance)

    def test_b1_two_world_waypoints_turn_where_ssv2_turns(self):
        start, goal = demo_use(*I1)
        g = self.world.lanelet_pose(*goal)
        # 60 % along the turn: past where the junction's lanelets overlap, so the 1.0 m match
        # (SSv2's, as the batch's) is the turn's own lanelet
        mid = self.world._pose(37233, 0.6 * self.world.length(37233), 0.0)
        m = self.world.lanelet_pose(*mid, matching_distance=1.0)
        self.assertEqual(m[0], 37233)
        want = self.want(start, [(m[0], m[1]), (g[0], g[1])])
        self.assertEqual(want[:3], [33476, 37233, 9379])
        run, frames = self.run_assign(start, [world_wp(mid), world_wp(goal)], 40.0)
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual(self.lanes_driven(frames, want)[:3], want[:3])

    def test_b2_lane_position_waypoints_as_given(self):
        start, goal = demo_use(*I1)
        g = self.world.lanelet_pose(*goal)
        want = self.want(start, [(37233, 1.0), (g[0], 5.0)])
        run, frames = self.run_assign(start, [lane_wp(37233, 1.0), lane_wp(g[0], 5.0)], 40.0)
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual(self.lanes_driven(frames, want)[:3], want[:3])

    def test_b3_the_init_form_drives_the_same(self):
        start, goal = demo_use(*I1)
        g = self.world.lanelet_pose(*goal)
        want = self.want(start, [(37233, 1.0), (g[0], 5.0)])
        run, frames = self.run_assign(start, [lane_wp(37233, 1.0), lane_wp(g[0], 5.0)], 40.0,
                                      init=True)
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual(self.lanes_driven(frames, want)[:3], want[:3])

    def test_b4_a_world_waypoint_off_every_lane_ends_its_slot(self):
        start, goal = demo_use(*I1)
        run, _ = self.run_assign(start, [world_wp(OFF_LANE), world_wp(goal)], 1.0)
        self.assertEqual(run.outcome(), ["error"])
        self.assertIn("could not be approximated to the proper Lane", run.storyboard.errors[0])

    def test_b5_a_vehicle_off_every_lanelet_gets_no_route(self):
        _, goal = demo_use(*I1)
        run, frames = self.run_assign(OFF_LANE, [world_wp(goal), world_wp(goal)], 1.0)
        self.assertEqual(run.storyboard.errors, {})
        self.assertEqual({f[0][4] for f in frames}, {0.0})

    def test_b6_a_route_needs_two_waypoints(self):
        from scensim_batch import compile as C
        start, goal = demo_use(*I1)
        import tempfile
        from pathlib import Path
        p = Path(tempfile.mkdtemp()) / "one.xosc"
        p.write_text(scenario(start, [world_wp(goal)]))
        with self.assertRaisesRegex(C.CompileError, "2 or more Waypoints"):
            C.compile_scenario(p, [{}], self.world, catalogs=acq.CATALOGS)


class TheRow(unittest.TestCase):
    def test_assign_route_is_implemented_not_pending(self):
        from scensim_batch import storyboard as S
        from scensim_sampler import subset
        self.assertIn("AssignRouteAction", S.IMPLEMENTED)
        self.assertNotIn("AssignRouteAction", subset.EXECUTOR_PENDING)
