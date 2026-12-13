"""A continuous RelativeTargetSpeed on a default vehicle (092 K2.3; #67's port 2, 243's
ranking): SSv2 at scensim's pin, f8f3a1a43.

- SpeedAction::start (speed_action.cpp 79-109) hands the target, the shape and the constraint to
  EntityBase::requestSpeedChange with `continuous`.
- A step (STEP transition, or a time within DBL_EPSILON, entity_base.cpp 400-447 and 344-397):
  requestSpeedChange(relative, continuous) appends the continuous LINEAR_VELOCITY job (513-553),
  which does not set target_speed_ now, then setLinearVelocity(the reference's speed + delta).
- The job, each POST_UPDATE: target_speed_ = the reference's speed in other_status_ (the frame's
  start) + delta; it never ends while the reference exists.
- SpeedAction::accomplished (48-109): endsImmediately (a step) is checked first, so a step's
  action completes on its start tick while the job runs on.
- JobList::append (job_list.cpp 22-32): a later LINEAR_VELOCITY job, the next SpeedAction's,
  inactivates it; its cleanup does nothing.

Ported here: the step with speedTargetValueType delta, the form every continuous
RelativeTargetSpeed in this repository's scenarios takes (town01_truck_pass,
town01_motorbike_body). A linear shape and a factor stay pending, by name."""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
    from test_core import DT, Accel, PointMass, StraightWorld, cmds
except ImportError:
    torch = None

from test_storyboard import NIGHT, case, event, speed, story, time_trigger  # noqa: E402

EGO_ACCEL = 1.0     # the point-mass ego speeds up from 22 m/s, so the reference's speed moves
DELTA = -2.0


def relative(value=DELTA, shape="step", dim="time", dyn="0", kind="delta", continuous="true",
             ref="ego"):
    return (f'<PrivateAction><LongitudinalAction><SpeedAction><SpeedActionDynamics '
            f'dynamicsShape="{shape}" value="{dyn}" dynamicsDimension="{dim}"/>'
            f'<SpeedActionTarget><RelativeTargetSpeed entityRef="{ref}" value="{value}" '
            f'speedTargetValueType="{kind}" continuous="{continuous}"/></SpeedActionTarget>'
            f'</SpeedAction></LongitudinalAction></PrivateAction>')


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class ContinuousRelativeTargetSpeed(unittest.TestCase):
    def build(self, path, n=2):
        from scensim_batch import compile as C, core
        c = C.compile_scenario(path, [{}] * n, StraightWorld(), provides=NIGHT)
        c.y[:, c.index("ego")] = 3.5     # beside the lead: the point mass never hits it
        comp = ecu_batch.load_batch(Accel, {}, {}, [1] * n)
        run = core.BatchRun(c, StraightWorld(), PointMass(c.n), comp, route_length=2000.0)
        return c, run

    def run_of(self, path, steps, n=2):
        """(compiled, run, ego v [steps+1, N], lead v [steps+1, N], lead target [steps, N]);
        row 0 is the reset's observation."""
        c, run = self.build(path, n)
        ego, lead = c.index("ego"), c.index("lead")
        obs = run.reset()
        ev, lv, tg = [obs["v"][:, ego].clone()], [obs["v"][:, lead].clone()], []
        for _ in range(steps):
            obs = run.step(cmds(n, EGO_ACCEL), DT)
            ev.append(obs["v"][:, ego].clone())
            lv.append(obs["v"][:, lead].clone())
            tg.append(run.vehicles.target[:, 0].clone())
        return c, run, torch.stack(ev), torch.stack(lv), torch.stack(tg)

    def test_a_step_compiles_where_it_was_pending(self):
        from scensim_batch import compile as C
        p = case(story(event("rel", relative(), time_trigger(1.0))))
        C.compile_scenario(p, [{}], StraightWorld(), provides=NIGHT)

    def test_a_step_completes_on_its_start_tick(self):
        """endsImmediately is checked first: the event completes on the tick it starts (t > 1,
        the first tick past 1 s), not on any speed reached."""
        from scensim_batch.storyboard import COMPLETE
        p = case(story(event("rel", relative(), time_trigger(1.0))))
        c, run = self.build(p)
        run.reset()
        ev = run.storyboard.by_name("event", "rel")
        done_at = None
        for k in range(1, int(3.0 / DT)):
            run.step(cmds(c.n, EGO_ACCEL), DT)
            if done_at is None and bool((run.storyboard.state[id(ev)] == COMPLETE).all()):
                done_at = float(run.ctx.t[0])
        self.assertIsNotNone(done_at, "the event never completed")
        self.assertLessEqual(done_at, 1.0 + 2 * DT + 1e-9)

    def test_the_target_follows_the_reference_every_frame_after(self):
        """The job's POST_UPDATE sets target_speed_ from the reference's speed at the frame's
        start (other_status_): after step k the lead's target is the ego's speed after step
        k - 1, plus delta, frame after frame, while the action is long complete."""
        p = case(story(event("rel", relative(), time_trigger(1.0))))
        _, _, ev, _, tg = self.run_of(p, int(6.0 / DT))
        first = int(1.5 / DT)              # well after the start tick (t > 1)
        for k in range(first, tg.shape[0]):
            want = ev[k] + DELTA           # tg[k] is after step k + 1; ev[k] after step k
            self.assertTrue(bool((tg[k] == want).all()), (k, tg[k], want))

    def test_the_lead_follows_the_reference_as_it_speeds_up(self):
        """The ego gains 20 m/s over 20 s; the lead, driven toward the ego's speed + delta,
        ends near it, well above its own start."""
        p = case(story(event("rel", relative(), time_trigger(1.0))))
        _, _, ev, lv, _ = self.run_of(p, int(20.0 / DT))
        self.assertTrue(bool(((lv[-1] - (ev[-1] + DELTA)).abs() < 0.5).all()), (lv[-1], ev[-1]))
        self.assertGreater(float(lv[-1].min()), 22.0 + 15.0)

    def test_a_later_speed_action_ends_it(self):
        """JobList::append: the next SpeedAction's LINEAR_VELOCITY job inactivates the
        continuous one; the lead then holds the new target while the ego keeps speeding up."""
        p = case(story(event("rel", relative(), time_trigger(1.0)),
                       event("abs", speed(15.0), time_trigger(3.0))))
        _, _, ev, lv, tg = self.run_of(p, int(8.0 / DT))
        late = int(5.0 / DT)
        self.assertTrue(bool((tg[late:] == 15.0).all()), tg[late:, 0])
        self.assertTrue(bool((lv[late:] == 15.0).all()), lv[late:, 0])
        self.assertGreater(float(ev[-1].min()), 29.0)

    def test_a_non_continuous_relative_after_it_ends_it_too(self):
        """A non-continuous relative SpeedAction appends its own LINEAR_VELOCITY job: the
        continuous one stops following, and the lead falls behind the ego's speed + delta."""
        p = case(story(event("rel", relative(), time_trigger(1.0)),
                       event("abs", relative(value=-6.0, continuous="false"),
                             time_trigger(3.0))))
        _, _, ev, lv, tg = self.run_of(p, int(10.0 / DT))
        late = int(6.0 / DT)
        follows = tg[late:] == ev[late:-1] + DELTA
        self.assertFalse(bool(follows.any()), tg[late:, 0])
        self.assertLess(float(lv[-1].max()), float(ev[-1].min()) - 5.0)

    def test_a_non_continuous_relative_already_reached_leaves_it_running(self):
        """requestSpeedChange(relative, non-continuous) returns before appending a job when
        the target is reached: with the ego cruising, the lead holds exactly the ego's speed
        + delta, so a non-continuous delta of the same value appends nothing, and the
        continuous job still follows the ego once it speeds up."""
        p = case(story(event("rel", relative(), time_trigger(1.0)),
                       event("same", relative(continuous="false"), time_trigger(3.0))))
        c, run = self.build(p)
        ego = c.index("ego")
        run.reset()
        for k in range(int(8.0 / DT)):
            obs = run.step(cmds(c.n, 0.0 if k < int(4.0 / DT) else EGO_ACCEL), DT)
        prev = obs["v"][:, ego].clone()
        run.step(cmds(c.n, EGO_ACCEL), DT)
        self.assertTrue(bool((run.vehicles.target[:, 0] == prev + DELTA).all()),
                        (run.vehicles.target[:, 0], prev))

    def test_what_is_not_ported_is_refused_by_name(self):
        from scensim_batch import compile as C
        for action, what in (
                (relative(shape="linear", dim="rate", dyn="2"),
                 "a continuous RelativeTargetSpeed with dynamicsShape linear"),
                (relative(shape="linear", dim="time", dyn="2"),
                 "a continuous RelativeTargetSpeed with dynamicsShape linear"),
                (relative(value="0.5", kind="factor"),
                 "a continuous RelativeTargetSpeed with speedTargetValueType factor")):
            with self.subTest(what=what):
                p = case(story(event("rel", action, time_trigger(1.0))))
                with self.assertRaisesRegex(C.CompileError, what):
                    C.compile_scenario(p, [{}], StraightWorld(), provides=NIGHT)


if __name__ == "__main__":
    unittest.main()
