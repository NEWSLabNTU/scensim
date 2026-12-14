"""A default pedestrian's speed state under SSv2's SpeedAction jobs (scensim issue 299; roadmap
092), for both trajectory engines.

SSv2 (scenario_simulator_v2 at the fork's pin, f8f3a1a43) hands a non-step SpeedAction on an
AbsoluteTargetSpeed to the entity with `continuous = true` (openscenario_interpreter
syntax/speed_action.cpp 118-148); cubic and sinusoidal are LINEAR (DynamicsShape's
`default: return {}`, dynamics_shape.hpp 91-101). EntityBase (traffic_simulator
entity/entity_base.cpp):
- requestSpeedChangeWithConstantAcceleration (219-268): LINEAR sets the status acceleration to
  the rate (setLinearAcceleration), then AUTO: accelerating (speed <= target, isAccelerating)
  sets the acceleration limit to |rate|, else (speed >= target) the deceleration limit, and
  appends a LINEAR_ACCELERATION job; JobList::append inactivates the active job of that type,
  whose cleanup (resetDynamicConstraints) runs at once, after the set (job_list.cpp 22-32);
- the job, at POST_UPDATE, ends once the speed passes the target and resets every constraint to
  the entity's defaults: a pedestrian's 1.0 / 1.0 / 1.0 / 1.0, max_speed 50
  (pedestrian_entity.cpp 114-123, the message's max_speed);
- requestSpeedChangeWithTimeConstraint (270-342): a change over a time of at most epsilon is a
  step, a LINEAR one the constant acceleration (target - speed) / time;
- requestSpeedChange(target, continuous) (473-511) sets target_speed_ and keeps it.
Before any reset a pedestrian's constraints are the message's (follow_trajectory
DEFAULT_CONSTRAINTS). Its FollowTrajectory reads the target speed and the constraints every tick
(follow_polyline_trajectory_action.cpp 57-100, pedestrian_entity.cpp 296-300): the engines
refresh a row from here where `read` (a non-step SpeedAction ran on that pedestrian since its
reset). A step SpeedAction sets a running trajectory's speed and target directly (issue 315,
trajectories.py's set_speed).
"""
import math

import torch

from . import follow_trajectory as fta

KEYS = ("max_acceleration", "max_acceleration_rate", "max_deceleration", "max_deceleration_rate",
        "max_speed")
MSG_DEFAULTS = {k: float(fta.DEFAULT_CONSTRAINTS[k]) for k in KEYS}
PED_DEFAULTS = {"max_acceleration": 1.0, "max_acceleration_rate": 1.0, "max_deceleration": 1.0,
                "max_deceleration_rate": 1.0, "max_speed": 50.0}
UP, DOWN = 1, 2


class PedestrianJobs:
    """Per slot (N) and pedestrian (P): the constraints [5, N, P] (KEYS' order), the status
    acceleration a linear change set (consumed by the next trajectory's start), the
    LINEAR_ACCELERATION job (0 none, UP, DOWN) and its target, and `read`."""

    def __init__(self, n, p, device=None):
        f64 = dict(dtype=torch.float64, device=device)
        self.msg = torch.tensor([MSG_DEFAULTS[k] for k in KEYS], **f64)
        self.ped = torch.tensor([PED_DEFAULTS[k] for k in KEYS], **f64)
        self.cons = self.msg[:, None, None].repeat(1, n, p)
        self.accel = torch.zeros(n, p, **f64)
        self.job = torch.zeros(n, p, dtype=torch.int64, device=device)
        self.job_target = torch.zeros(n, p, **f64)
        self.read = torch.zeros(n, p, dtype=torch.bool, device=device)

    def reset(self, mask):
        m = mask[:, None].expand_as(self.accel)
        self.cons = torch.where(m[None], self.msg[:, None, None], self.cons)
        self.accel = torch.where(m, torch.zeros_like(self.accel), self.accel)
        self.job = torch.where(m, torch.zeros_like(self.job), self.job)
        self.read = self.read & ~m

    def linear(self, go, j, rate, target, v):
        """A linear change of pedestrian j where `go` [N]: `rate` [N] the signed acceleration
        (setLinearAcceleration), `target` [N], `v` [N] its speed now."""
        self.accel[:, j] = torch.where(go, rate, self.accel[:, j])
        up = go & (v <= target)
        down = go & ~up & (v >= target)
        c = self.cons[:, :, j]
        c[0] = torch.where(up, rate.abs(), c[0])
        c[2] = torch.where(down, rate.abs(), c[2])
        had = (up | down) & (self.job[:, j] != 0)
        c = torch.where(had[None], self.ped[:, None], c)
        self.cons[:, :, j] = c
        self.job[:, j] = torch.where(up, torch.full_like(self.job[:, j], UP), torch.where(
            down, torch.full_like(self.job[:, j], DOWN), self.job[:, j]))
        self.job_target[:, j] = torch.where(up | down, target, self.job_target[:, j])
        self.read[:, j] = self.read[:, j] | go

    def post_update(self, v, live):
        """POST_UPDATE: `v` [N, P] each pedestrian's speed after the update; `live` [N], or
        [N, P] where some pedestrians skip it (issue 308: stopped at the end of its lanelets)."""
        lv = live[:, None] if live.dim() == 1 else live
        done = lv & (((self.job == UP) & (v >= self.job_target)) |
                                ((self.job == DOWN) & (v <= self.job_target)))
        self.cons = torch.where(done[None], self.ped[:, None, None], self.cons)
        self.job = torch.where(done, torch.zeros_like(self.job), self.job)

    def take_accel(self, k, j):
        """The status acceleration a trajectory of pedestrian j starts with in slot k, then 0."""
        a = float(self.accel[k, j])
        self.accel[k, j] = 0.0
        return a

    def constraints(self, k, j):
        return {key: float(self.cons[q, k, j]) for q, key in enumerate(KEYS)}

    @staticmethod
    def sets(rates):
        """Every constraint set a linear change at one of `rates` can give, for the torch rows'
        loop bounds: the defaults, and the rate as either limit on either."""
        out = [dict(MSG_DEFAULTS), dict(PED_DEFAULTS)]
        for r in {abs(float(x)) for x in rates if math.isfinite(float(x))}:
            for base in (MSG_DEFAULTS, PED_DEFAULTS):
                for key in ("max_acceleration", "max_deceleration"):
                    d = dict(base)
                    d[key] = r
                    out.append(d)
        return out
