"""The batch's FollowTrajectoryAction at run time (roadmap 092 K2.3), and SSv2's default
pedestrians: one scalar follow_trajectory.FollowTrajectory per slot and actor, stepped in each
entity update (BatchRun._observe), the way SSv2's behaviour tree runs FollowPolylineTrajectory
in the entity's update after the storyboard started it.

Around the action, SSv2's behaviour where it is ported, and refused by name where it is not,
ending only the slot it happens in (outcome "error", Storyboard.errors naming it):

- a default vehicle drives SSv2's default behaviour (npc.DefaultVehicles) until its action
  starts; while it runs, the action's pose replaces the route model's. Once it ends, SSv2's
  FollowLane takes over on the route the request set from the trajectory (traffic_simulator
  vehicle_entity.cpp 241-254) at the entity's target speed: not ported, so the vehicle holds
  its last pose at speed 0 while its target speed is 0 (as k23's tracker), and its slot ends in
  an error as soon as its target speed is anything else;
- a default pedestrian, outside its action, runs SSv2's FollowLane (pedestrian
  follow_lane_action.cpp 170-196: it admits request NONE): off every lanelet it stops and holds
  (`stopEntity`), on one it walks the lane at its target speed: not ported, so its slot ends in
  an error. On or off is SSv2's lanelet match of its pose, crosswalks included;
- an error SSv2 itself raises in the action (an arrival time it cannot keep, a controller
  error) ends the slot the same way, with SSv2's message: SSv2 ends the scenario with it;
- an action starts from the entity's SSv2 status time (scensim issue 225), which is not always
  the simulation time: startNpcLogic stamps it (0.0, BatchRun's reset), a held pedestrian
  (stopEntity) keeps it, and an action moves it a step per update and leaves it where it
  ended. A default vehicle's lane following writes the current time each step
  (action_node.cpp 432), so its action starts from the start time; one off every lanelet is
  held by stopEntity from startNpcLogic on (npc.DefaultVehicles.held, scensim issue 51), so its
  action starts from 0.0, as a held pedestrian's. Not covered: a vehicle whose trajectory ended
  and which starts another (SSv2 keeps the last action's time off every lanelet).

Scalar Python per slot and actor: correct first; a torch form is its own item. A run with a
pedestrian or a FollowTrajectoryAction therefore reads its slots on the host each step (a
device run's lazy steps sync there); a run with neither does nothing here. A vertex's z is 0
(the batch is 2D, as LaneletWorld).
"""
import math

import torch

from . import follow_trajectory as fta

ROUTE_NOT_PORTED = ("lane following on the FollowTrajectoryAction's route (SSv2 drives a vehicle "
                    "on at its target speed once its trajectory ends; not ported)")
PEDESTRIAN_NOT_PORTED = ("a pedestrian's lane following (SSv2 walks a pedestrian on a lanelet "
                         "along it at its target speed outside a FollowTrajectoryAction; not "
                         "ported)")


def _clamped_constraints(performance):
    """A vehicle's dynamic constraints: its controller's (the defaults, for SSv2's default
    vehicle) clamped to its Performance (behavior_tree_plugin vehicle/behavior_tree.cpp
    107-138)."""
    out = dict(fta.DEFAULT_CONSTRAINTS)
    if performance:
        for k, v in out.items():
            out[k] = min(max(v, 0.0), performance.get(k, math.inf))
    return out


class Trajectories:
    def __init__(self, run):
        self.run = run
        c = run.c
        self.peds = c.of_role("pedestrian")
        self.active = {}      # (slot, entity) -> (FollowTrajectory, owner action)
        self.finished = {}    # (slot, entity) -> (FollowTrajectory, owner action): holding
        n, p = c.n, len(self.peds)
        z = torch.zeros(n, p, dtype=torch.float64)
        self.px, self.py, self.pyaw, self.pv = z.clone(), z.clone(), z.clone(), z.clone()
        self.ptarget = torch.full((n, p), math.nan, dtype=torch.float64)
        self.ptime = z.clone()    # each pedestrian's SSv2 status time (issue 225)
        self.dt = None        # the step, from the first entity update (an action starts after it)
        world = run.world
        self._lanelets = all(hasattr(world, q) for q in ("nearby", "lanelet_pose", "lanelets",
                                                         "length"))

    # --- the run's hooks ------------------------------------------------------------------

    def reset(self, mask):
        c = self.run.c
        for key in [key for key in list(self.active) + list(self.finished) if bool(mask[key[0]])]:
            self.active.pop(key, None)
            self.finished.pop(key, None)
        if not self.peds:
            return
        cols = torch.tensor(self.peds, dtype=torch.int64)
        m = mask[:, None].expand_as(self.px)
        self.px = torch.where(m, c.x[:, cols], self.px)
        self.py = torch.where(m, c.y[:, cols], self.py)
        self.pyaw = torch.where(m, c.yaw[:, cols], self.pyaw)
        self.pv = torch.where(m, c.speed[:, cols], self.pv)
        self.ptime = torch.where(m, torch.zeros_like(self.ptime), self.ptime)   # startNpcLogic
        set_ = c.speed_set[:, cols] if c.speed_set is not None else torch.zeros_like(m)
        self.ptarget = torch.where(m, torch.where(set_, c.speed[:, cols],
                                                  torch.full_like(self.pv, math.nan)),
                                   self.ptarget)

    def update(self, out, dt):
        """The entity update's part for the actions and the pedestrians, on `out` (x, y, yaw,
        v [N, E]) after SSv2's default vehicles moved; `dt` the step."""
        run = self.run
        self.dt = dt
        if not (self.peds or self.active or self.finished):
            return      # nothing here: no host work, so a device run's lazy steps stay sync-free
        live = self._live()
        fresh = set()       # done in this update: the evaluation that completes it comes after
        for key, (f, owner) in list(self.active.items()):
            k, i = key
            if not live[k]:
                continue
            try:
                x, y, _, yaw = f.step()
            except fta.TrajectoryError as e:
                self._error(k, f"{run.c.entities[i].name}: {e}")
                continue
            self._write(out, k, i, x, y, yaw, f.status.speed)
            if i in self.peds:
                self.ptime[k, self.peds.index(i)] = f.status.time
            if f.done:
                del self.active[key]
                self.finished[key] = (f, owner)
                fresh.add(key)
        for key, (f, _) in list(self.finished.items()):
            k, i = key
            if not live[k] or not bool(run.present[k, i]):
                continue        # a deleted entity is neither held nor lane-followed
            x, y, _, yaw = f.pose()
            self._write(out, k, i, x, y, yaw, 0.0)
            # SSv2 evaluates, then updates (issue 234): the trajectory done in this update is
            # completed by the evaluation after it, which may delete the entity; lane following
            # is refused only in an update after that evaluation, on an entity still present
            if key in fresh:
                continue
            if run.c.entities[i].role == "default":
                d = run.defaults.index(i)
                if float(run.vehicles.target[k, d]) != 0.0:     # NaN (no target) too
                    self._error(k, f"{run.c.entities[i].name}: {ROUTE_NOT_PORTED}")
        for j, i in enumerate(self.peds):
            for k in range(run.c.n):
                if not live[k] or (k, i) in self.active or (k, i) in self.finished:
                    continue
                x, y, yaw = float(self.px[k, j]), float(self.py[k, j]), float(self.pyaw[k, j])
                if self._on_lanelet(x, y, yaw):
                    self._error(k, f"{run.c.entities[i].name}: {PEDESTRIAN_NOT_PORTED}")
                    continue
                self._write(out, k, i, x, y, yaw, 0.0)       # stopEntity: it holds

    # --- the actions' -----------------------------------------------------------------------

    def set_speed(self, go, entities, speed):
        for i in entities:
            j = self.peds.index(i)
            self.pv[:, j] = torch.where(go, speed, self.pv[:, j])
            self.ptarget[:, j] = torch.where(go, speed, self.ptarget[:, j])

    def start(self, k, i, vertices, timing, closed, t, owner):
        run = self.run
        ent = run.c.entities[i]
        obs = run.obs
        x, y, yaw = (float(obs[q][k, i]) for q in ("x", "y", "yaw"))
        if ent.role == "default":
            d = run.defaults.index(i)
            speed = float(run.vehicles.v[k, d])
            target = float(run.vehicles.target[k, d])
            constraints = _clamped_constraints(ent.performance)
            # its lane following wrote the current time; held off every lanelet, nothing
            # wrote it since startNpcLogic (issue 51)
            held = bool(run.vehicles.held[k, d]) and (k, i) not in self.finished
            status_time = 0.0 if held else None
        else:
            j = self.peds.index(i)
            speed, target = float(self.pv[k, j]), float(self.ptarget[k, j])
            constraints = None          # the controller's defaults, unclamped
            status_time = float(self.ptime[k, j])
        kind = "vehicle" if ent.kind == "vehicle" else ent.kind
        distance = fta.lanelet_distance(run.world, kind) if self._lanelets else None
        f = fta.FollowTrajectory(
            kind=kind, pose=[x, y, 0.0, yaw], speed=speed, vertices=vertices, timing=timing,
            constraints=constraints, target_speed=None if math.isnan(target) else target,
            start_time=t, step_time=self.dt, closed=closed, distance=distance,
            status_time=status_time)
        self.finished.pop((k, i), None)
        self.active[(k, i)] = (f, owner)

    def done(self, k, i, owner):
        e = self.finished.get((k, i))
        return e is not None and e[1] is owner

    def cancel(self, k, i, owner):
        e = self.active.get((k, i))
        if e is not None and e[1] is owner:
            del self.active[(k, i)]
            self.finished[(k, i)] = e

    # --- helpers ------------------------------------------------------------------------------

    def _live(self):
        sb = self.run.storyboard
        return [True] * self.run.c.n if sb is None else (sb.outcome == 0).tolist()

    def _write(self, out, k, i, x, y, yaw, v):
        out["x"][k, i], out["y"][k, i], out["yaw"][k, i], out["v"][k, i] = x, y, yaw, v
        if i in self.peds:
            j = self.peds.index(i)
            self.px[k, j], self.py[k, j], self.pyaw[k, j] = x, y, yaw

    def _on_lanelet(self, x, y, yaw):
        if not self._lanelets:
            return False
        w = self.run.world
        return w.lanelet_pose(x, y, yaw, lanes=w.nearby(x, y, include_crosswalk=True)) is not None

    def _error(self, k, why):
        sb = self.run.storyboard
        mask = torch.zeros(self.run.c.n, dtype=torch.bool)
        mask[k] = True
        sb.end_slot(mask, "error", why)
        for key in [key for key in list(self.active) + list(self.finished) if key[0] == k]:
            self.active.pop(key, None)
            self.finished.pop(key, None)
