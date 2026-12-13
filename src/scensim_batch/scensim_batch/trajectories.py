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
- a default pedestrian, outside its action (before one, and after one ended, from the update
  after the evaluation that completes it), runs SSv2's FollowLane (pedestrian
  follow_lane_action.cpp 170-196: it admits request NONE): off every lanelet it stops and holds
  (`stopEntity`), on one it walks the lane (scensim issue 308, `ped_lane`: matched once, then
  moved along its lanelets; its speed, status acceleration and status time carry into a
  trajectory that starts after). On or off is SSv2's lanelet match of its pose, crosswalks
  included. The scalar engine runs it; the torch engines still end the slot on a pedestrian on
  a lanelet (PEDESTRIAN_NOT_PORTED) until their rows run it (issue 308's torch half). A
  pedestrian not added yet, or deleted, has no behaviour (issue 307);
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

Three engines run them (`Trajectories`, BatchRun's `trajectories`), with the same results:
"scalar" (the default: follow_trajectory.FollowTrajectory per slot and actor, on the host),
"torch" (follow_trajectory_torch.Rows, one row per slot and entity, its loops left early,
each leave a host read; faster from N = 16 on the CPU) and "torch_sync_free" (no host read in
a step: every loop runs to its bound, an action starts on the device; slower on the CPU, for a
device run). On a world with lanelets the torch engines take SSv2's distance along the
lanelets in torch (lanelet_distance_torch, bit for bit the scalar port's), and the sync-free
one starts an action on the device there too. A held pedestrian's lanelet match is taken at its slot's
reset, where its pose is set (it moves only in an action). On the torch engines an error found
on a lazy step is set on the device then (the slot ends there) and written at the next check,
naming the step and the time it happened at. A run without an action and without a
pedestrian does nothing here. A vertex's z is 0 (the batch is 2D, as LaneletWorld).
"""
import math

import torch

from . import follow_trajectory as fta
from . import follow_trajectory_torch as ftt
from . import lanelet_distance_torch as ldt
from . import ped_lane
from . import ped_speed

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


class TorchTrajectories:
    """The torch engine: the actions' rows and the pedestrians' holds, per slot (N) and entity
    (E). `sync_free`: its loops never leave early (an early leave is a host read), and an action
    starts on the device. On a world with lanelets the distances are along them, in torch
    (lanelet_distance_torch.LaneletDistance)."""

    NONE, ACTIVE, FINISHED = 0, 1, 2

    def __init__(self, run, sync_free=False):
        self.run = run
        self.sync_free = sync_free
        self.engine = "torch_sync_free" if sync_free else "torch"
        c = run.c
        self.peds = c.of_role("pedestrian")
        n, p, e = c.n, len(self.peds), len(c.entities)
        self.n, self.e = n, e
        dev = c.x.device
        z = torch.zeros(n, p, dtype=torch.float64, device=dev)
        self.px, self.py, self.pyaw, self.pv = z.clone(), z.clone(), z.clone(), z.clone()
        self.ptarget = torch.full((n, p), math.nan, dtype=torch.float64, device=dev)
        self.ptime = z.clone()    # each pedestrian's SSv2 status time (issue 225)
        self.pon = torch.zeros(n, p, dtype=torch.bool, device=dev)   # on a lanelet, at reset
        self.fon = torch.zeros(n, p, dtype=torch.bool, device=dev)   # and where its action ended
        self.pcols = torch.tensor(self.peds, dtype=torch.int64, device=dev)
        # a non-step SpeedAction's state per pedestrian (issue 299); `linear`: the pedestrians
        # one ever ran on (the host knows: the action starts on the host), whose trajectories
        # take it; `bound_sets`: the constraint sets the rows' loop bounds must cover
        self.jobs = ped_speed.PedestrianJobs(n, p, dev)
        self.linear = set()
        self.bound_sets = []
        self.dt = None        # the step, from the first entity update (an action starts after it)
        world = run.world
        self._lanelets = all(hasattr(world, q) for q in ("nearby", "lanelet_pose", "lanelets",
                                                         "length"))
        # the actions: one row per (slot, entity), made at the first start
        self.rows = None
        self.started = False        # the host knows: no action ever started, no work
        self.state = torch.zeros(n, e, dtype=torch.int64, device=dev)
        self.owner = torch.full((n, e), -1, dtype=torch.int64, device=dev)
        self.seq = torch.zeros(n, e, dtype=torch.int64, device=dev)      # the start order
        self.fkey = torch.zeros(n, e, dtype=torch.int64, device=dev)     # the finish order
        self._seq = 0
        self._cancels = 0
        self._owners = {}
        self._distance = None
        if self._lanelets:
            self._distance = ldt.LaneletDistance(world, n * e, device=dev)
            cw = torch.tensor([en.kind in ("pedestrian", "misc_object") for en in c.entities],
                              device=dev)
            self._distance.crosswalk = cw.repeat(n)          # row k * e + i: entity i's kind
        # an action starts on the device in a run that asked for no host read
        sb = run.storyboard
        if sb is not None:
            for x in sb.nodes:
                if x.action is not None and hasattr(x.action, "start_on_device"):
                    x.action.host = not sync_free
            sb.host_nodes = [x for x in sb.nodes if x.action is not None and x.action.host]
        self.default = torch.zeros(e, dtype=torch.bool, device=dev)
        self.default[[i for i, en in enumerate(c.entities) if en.role == "default"]] = True
        self.names = [en.name for en in c.entities]

    # --- the run's hooks ------------------------------------------------------------------

    def reset(self, mask):
        c = self.run.c
        self.state = torch.where(mask[:, None], torch.zeros_like(self.state), self.state)
        if self.sync_free:
            self._geometry()
        if not self.peds:
            return
        self.jobs.reset(mask)
        cols = self.pcols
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
        if self._lanelets:      # a held pedestrian stays where its reset put it
            on = self.pon.clone()
            for k in torch.nonzero(mask).flatten().tolist():
                for j in range(len(self.peds)):
                    on[k, j] = self._on_lanelet(float(self.px[k, j]), float(self.py[k, j]),
                                                float(self.pyaw[k, j]))
            self.pon = on

    def update(self, out, dt):
        """The entity update's part for the actions and the pedestrians, on `out` (x, y, yaw,
        v [N, E]) after SSv2's default vehicles moved; `dt` the step."""
        run = self.run
        self.dt = dt
        if not (self.peds or self.started):
            return      # nothing here: no host work, so a device run's lazy steps stay sync-free
        n, e = self.n, self.e
        sb = run.storyboard
        live = (sb.outcome == 0) if sb is not None else torch.ones(n, dtype=torch.bool,
                                                                   device=self.state.device)
        lv = live[:, None].expand(n, e)
        fresh = torch.zeros_like(lv)
        when = (run.clock + dt) - run.clock0, run._ticks
        if self.rows is not None:
            rows = self.rows
            act = (self.state == self.ACTIVE) & lv
            if self.linear:
                self._refresh(act)
            rows.step(act.reshape(-1), distance=self._distance,
                      eager=not (self.sync_free and run._lazy()))
            bad = act & (rows.error != 0).reshape(n, e)
            ok = act & ~bad
            x, y, yaw = (getattr(rows, q).reshape(n, e) for q in ("x", "y", "yaw"))
            self._write(out, ok, x, y, yaw, rows.speed.reshape(n, e))
            if self.peds:
                self.ptime = torch.where(ok[:, self.pcols], rows.time.reshape(n, e)[:, self.pcols],
                                         self.ptime)
            self._fail_rows(bad, when)
            fresh = ok & rows.done.reshape(n, e)
            self.state = torch.where(fresh, torch.full_like(self.state, self.FINISHED),
                                     self.state)
            self.fkey = torch.where(fresh, run._ticks * 2 * 2 ** 20 + self.seq, self.fkey)
            fin = (self.state == self.FINISHED) & lv & run.present
            self._write(out, fin, x, y, yaw, torch.zeros_like(x))
            # SSv2 evaluates, then updates (issue 234): the trajectory done in this update is
            # completed by the evaluation after it, which may delete the entity; lane following
            # is refused only in an update after that evaluation, on an entity still present
            if self.peds and self._lanelets:
                self._finished_on_lanelet(fresh, x, y, yaw, run._lazy())
                cols = self.pcols
                self._fail_first_ped(fin[:, cols] & ~fresh[:, cols] & self.fon, when)
            if run.defaults:
                target = torch.full((n, e), math.nan, dtype=torch.float64, device=x.device)
                target[:, run.defaults] = run.vehicles.target
                moving = ~(target == 0.0)                  # NaN (no target) too
                self._fail_first(fin & ~fresh & self.default & moving, self.fkey,
                                 lambda i: ROUTE_NOT_PORTED, when)
        if self.peds:
            cols = self.pcols
            idle = (self.state[:, cols] == self.NONE) & live[:, None]
            # not added yet, or deleted: SSv2 runs no behaviour for it (issue 307)
            self._fail_first_ped(idle & self.pon & run.present[:, cols], when)
            hold = idle & ~self.pon                        # stopEntity: it holds
            for q, src in (("x", self.px), ("y", self.py), ("yaw", self.pyaw)):
                out[q][:, cols] = torch.where(hold, src, out[q][:, cols])
            out["v"][:, cols] = torch.where(hold, torch.zeros_like(self.px), out["v"][:, cols])
            if self.linear:     # POST_UPDATE: the LINEAR_ACCELERATION jobs
                self.jobs.post_update(out["v"][:, cols], live)

    def _finished_on_lanelet(self, fresh, x, y, yaw, lazy):
        """`fon` for the pedestrians whose action finished in this update: on a lanelet where it
        ended (crosswalks included, as `_on_lanelet`), in torch (lanelet_distance_torch.match).
        Eager, only when one finished (a host read the eager engine makes anyway); sync-free
        and lazy, every update (no host read)."""
        cols = self.pcols
        new = fresh[:, cols]
        if not (self.sync_free and lazy) and not bool(new.any()):
            return
        px, py, pyaw = x[:, cols].reshape(-1), y[:, cols].reshape(-1), yaw[:, cols].reshape(-1)
        cw = torch.ones_like(px, dtype=torch.bool)
        hit = ldt.match(self._distance.geometry, px, py, pyaw, cw)[0].reshape(new.shape)
        self.fon = torch.where(new, hit, self.fon)

    def _geometry(self):
        """Each device-started action's vertices as the host has them now (a reset may move a
        sampled one): Rows bounds the vertices a step can pass from them (at a reset, which
        reads the host anyway, so a lazy step's start reads nothing)."""
        sb = self.run.storyboard
        if sb is None:
            return
        for x in sb.nodes:
            a = x.action
            if a is None or getattr(a, "host", True) or not hasattr(a, "vertices"):
                continue
            cols = [(torch.as_tensor(vx).reshape(-1).tolist(), torch.as_tensor(vy).reshape(-1)
                     .tolist()) for vx, vy, _ in a.vertices]
            n = max(len(cx) for cx, _ in cols)
            a.geometry = [[(cx[k % len(cx)], cy[k % len(cy)]) for cx, cy in cols]
                          for k in range(n)]

    def check(self):
        """At BatchRun's check: a loop of an action that ran past its bound."""
        if self.rows is not None and bool(self.rows.overflow):
            raise RuntimeError(
                "FollowTrajectoryAction: a loop of SSv2's controller ran past the bound the batch "
                "set for it (follow_trajectory_torch.Rows); rerun from the same seed with "
                "sync_every=1 to name the slot")

    # --- the actions' -----------------------------------------------------------------------

    def set_speed(self, go, entities, speed):
        for i in entities:
            j = self.peds.index(i)
            self.pv[:, j] = torch.where(go, speed, self.pv[:, j])
            self.ptarget[:, j] = torch.where(go, speed, self.ptarget[:, j])

    def linear_speed(self, go, entities, rate, target, speed):
        """A linear SpeedAction on pedestrians where `go` [N] (ped_speed): `rate` [N] the
        signed acceleration, `target` [N], `speed` {entity: [N]} each one's speed now. A
        running trajectory takes the status acceleration at once, its constraints and target
        from the next update."""
        for i in entities:
            j = self.peds.index(i)
            self.jobs.linear(go, j, rate, target, speed[i])
            self.ptarget[:, j] = torch.where(go, target, self.ptarget[:, j])
            self.linear.add(j)
            if self.rows is not None:
                a = self.rows.accel.view(self.n, self.e)
                a[:, i] = torch.where(go & (self.state[:, i] == self.ACTIVE), rate, a[:, i])
                self.jobs.accel[:, j] = torch.where(go & (self.state[:, i] == self.ACTIVE),
                                                    torch.zeros_like(rate),
                                                    self.jobs.accel[:, j])

    def add_bounds(self, sets):
        """Constraint sets a pedestrian's row may take (ped_speed.PedestrianJobs.sets): the
        rows' loop bounds cover each."""
        new = [d for d in sets if d not in self.bound_sets]
        self.bound_sets += new
        if self.rows is not None:
            for d in new:
                self.rows._bounds(d, 0.0, None, None, None, False)

    def _rows(self):
        if self.rows is None:
            self.rows = ftt.Rows(self.n * self.e, step_time=self.dt, device=self.state.device)
            for d in self.bound_sets:
                self.rows._bounds(d, 0.0, None, None, None, False)
        return self.rows

    def _refresh(self, act):
        """A trajectory reads its pedestrian's constraints and target every tick (issue 299),
        where a non-step SpeedAction ran on it."""
        rows = self.rows
        n, e = self.n, self.e
        for j in self.linear:
            i = self.peds[j]
            m = act[:, i] & self.jobs.read[:, j]
            cons = rows.cons.view(5, n, e)
            cons[:, :, i] = torch.where(m[None], self.jobs.cons[:, :, j], cons[:, :, i])
            ts = rows.target_speed.view(n, e)
            ts[:, i] = torch.where(m, self.ptarget[:, j], ts[:, i])

    def start(self, k, i, vertices, timing, closed, t, owner):
        run = self.run
        ent = run.c.entities[i]
        obs = run.obs
        x, y, yaw = (float(obs[q][k, i]) for q in ("x", "y", "yaw"))
        accel = 0.0
        if ent.role == "default":
            d = run.defaults.index(i)
            speed = float(run.vehicles.v[k, d])
            target = float(run.vehicles.target[k, d])
            constraints = _clamped_constraints(ent.performance)
            # its lane following wrote the current time; held off every lanelet, nothing
            # wrote it since startNpcLogic (issue 51)
            held = bool(run.vehicles.held[k, d]) and int(self.state[k, i]) != self.FINISHED
            status_time = 0.0 if held else None
        else:
            j = self.peds.index(i)
            speed, target = float(self.pv[k, j]), float(self.ptarget[k, j])
            constraints = None          # the controller's defaults, unclamped
            if j in self.linear:        # a non-step SpeedAction's (issue 299)
                constraints = self.jobs.constraints(k, j)
                accel = self.jobs.take_accel(k, j)
            status_time = float(self.ptime[k, j])
        kind = "vehicle" if ent.kind == "vehicle" else ent.kind
        self._rows()
        r = k * self.e + i
        leg = fta.lanelet_distance(run.world, kind) if self._lanelets else None
        self.rows.set(r, kind=kind, pose=[x, y, 0.0, yaw], speed=speed, vertices=vertices,
                      timing=timing, constraints=constraints,
                      target_speed=None if math.isnan(target) else target, start_time=t,
                      closed=closed, status_time=status_time, leg=leg, accel=accel)
        self.state[k, i] = self.ACTIVE
        self.owner[k, i] = self._owner_id(owner)
        self.seq[k, i] = self._seq
        self._seq += 1
        self.started = True

    def start_masked(self, go, entities, vertices, timing, closed, t, owner):
        """`start` in the slots of `go` [N], on the device: nothing is read on the host (the
        legs along the lanelets in torch on a world with them). `vertices`: (x [N], y [N],
        time [N] or None) each; `t` [N] the scenario time."""
        run = self.run
        self._rows()
        slots = torch.arange(self.n, device=self.state.device)
        obs = run.obs
        verts = [(x, y, None if tt is None else tt) for x, y, tt in vertices]
        for i in entities:
            ent = run.c.entities[i]
            pose = (obs["x"][:, i], obs["y"][:, i], obs["yaw"][:, i])
            if ent.role == "default":
                d = run.defaults.index(i)
                speed, target = run.vehicles.v[:, d], run.vehicles.target[:, d]
                constraints = _clamped_constraints(ent.performance)
                held = run.vehicles.held[:, d] & (self.state[:, i] != self.FINISHED)
                status = torch.where(held, torch.zeros_like(t), torch.full_like(t, math.nan))
            accel = bounds = None
            if ent.role != "default":
                j = self.peds.index(i)
                speed, target = self.pv[:, j], self.ptarget[:, j]
                constraints = None
                status = self.ptime[:, j]
                if j in self.linear:    # a non-step SpeedAction's (issue 299)
                    constraints = {key: self.jobs.cons[q, :, j]
                                   for q, key in enumerate(ped_speed.KEYS)}
                    accel = torch.where(go, self.jobs.accel[:, j], torch.zeros_like(t))
                    self.jobs.accel[:, j] = torch.where(go, torch.zeros_like(t),
                                                        self.jobs.accel[:, j])
                    bounds = [dict(ped_speed.MSG_DEFAULTS)] + self.bound_sets
            self.rows.set_masked(slots * self.e + i, go, pose, speed, verts, timing, constraints,
                                 target, t, closed, status,
                                 geometry=getattr(owner, "geometry", None),
                                 distance=self._distance, accel=accel, bounds=bounds)
            self.state[:, i] = torch.where(go, torch.full_like(self.state[:, i], self.ACTIVE),
                                           self.state[:, i])
            self.owner[:, i] = torch.where(go, torch.full_like(self.owner[:, i],
                                                               self._owner_id(owner)),
                                           self.owner[:, i])
            self.seq[:, i] = torch.where(go, torch.full_like(self.seq[:, i], self._seq),
                                         self.seq[:, i])
            self._seq += 1
        self.started = True

    def done(self, entities, owner):
        """[N]: the slots where every entity's action of `owner` is done (SSv2's completeState
        tick)."""
        oid = self._owner_id(owner)
        cols = torch.tensor(entities, dtype=torch.int64, device=self.state.device)
        return ((self.state[:, cols] == self.FINISHED) & (self.owner[:, cols] == oid)).all(1)

    def cancel(self, mask, entities, owner):
        """`owner`'s actions in the slots of `mask` stop where they are (an action stopped)."""
        oid = self._owner_id(owner)
        for i in entities:
            m = mask & (self.state[:, i] == self.ACTIVE) & (self.owner[:, i] == oid)
            self.state[:, i] = torch.where(m, torch.full_like(self.state[:, i], self.FINISHED),
                                           self.state[:, i])
            key = (self.run._ticks * 2 + 1) * 2 ** 20 + self._cancels
            self.fkey[:, i] = torch.where(m, torch.full_like(self.fkey[:, i], key),
                                          self.fkey[:, i])
            self._cancels += 1

    # --- helpers ------------------------------------------------------------------------------

    def _owner_id(self, owner):
        return self._owners.setdefault(id(owner), len(self._owners))

    def _write(self, out, mask, x, y, yaw, v):
        for q, src in (("x", x), ("y", y), ("yaw", yaw), ("v", v)):
            out[q] = torch.where(mask, src, out[q])
        if self.peds:
            cols = self.pcols
            m = mask[:, cols]
            self.px = torch.where(m, x[:, cols], self.px)
            self.py = torch.where(m, y[:, cols], self.py)
            self.pyaw = torch.where(m, yaw[:, cols], self.pyaw)

    def _on_lanelet(self, x, y, yaw):
        if not self._lanelets:
            return False
        w = self.run.world
        return w.lanelet_pose(x, y, yaw, lanes=w.nearby(x, y, include_crosswalk=True)) is not None

    def _clear(self, slots):
        self.state = torch.where(slots[:, None], torch.zeros_like(self.state), self.state)

    def _first(self, mask, key):
        """Per slot: whether any entity of `mask`, and the first one by `key`."""
        big = torch.iinfo(torch.int64).max
        k = torch.where(mask, key, torch.full_like(key, big))
        return mask.any(1), k.argmin(1)

    def _fail(self, slots, why):
        sb = self.run.storyboard
        if sb is None:
            return
        sb.fail(slots, why)
        self._clear(slots)

    def _fail_rows(self, bad, when):
        """The rows' errors (SSv2's, in makeUpdatedStatus): each slot's first, by start order."""
        slots, first = self._first(bad, self.seq)
        rows, e = self.rows, self.e
        r = torch.arange(self.n, device=bad.device) * e + first
        code, vals = rows.error[r].clone(), rows.error_values[r].clone()
        cons = rows.cons[:, r].clone()
        t, tick = when[0].clone(), when[1]
        names, dt = self.names, rows.dt
        first = first.clone()

        def why(k):
            text = ftt._text(int(code[k]), vals[k].tolist(), dt, cons[:, k].tolist())
            return f"{names[int(first[k])]}: {text}" + _at(float(t[k]), tick)
        self._fail(slots, why)

    def _fail_first(self, mask, key, text, when):
        slots, first = self._first(mask, key)
        t, tick, names, first = when[0].clone(), when[1], self.names, first.clone()

        def why(k):
            i = int(first[k])
            return f"{names[i]}: {text(i)}" + _at(float(t[k]), tick)
        self._fail(slots, why)

    def _fail_first_ped(self, mask, when):
        j = torch.arange(len(self.peds), device=mask.device).expand_as(mask)
        slots, first = self._first(mask, j)
        t, tick, names, peds, first = when[0].clone(), when[1], self.names, self.peds, \
            first.clone()

        def why(k):
            name = names[peds[int(first[k])]]
            return f"{name}: {PEDESTRIAN_NOT_PORTED}" + _at(float(t[k]), tick)
        self._fail(slots, why)


# The engines' cost a step on the CPU (ft_straight.xosc, a car and a walker on
# FollowTrajectoryAction, 2026-12-10, this host's 32 cores shared): scalar 8.5, 23, 39, 82, 174
# and 573 ms at N = 2, 8, 16, 32, 64 and 256; torch 22, 25, 29, 41, 54 and 151 ms;
# torch_sync_free, lazy (every loop to its bound), 1.6, 4.7 and 15.7 s at N = 2, 64 and 256.
# The default stays the scalar engine at every N: torch is faster from N = 16, but its
# vectorised atan2, sin and cos differ from libm's in the last bit, so a default chosen by N
# would make a slot's result depend on the batch it runs in. A run asks for an engine.
DEFAULT_ENGINE = "scalar"


def Trajectories(run, engine=None):
    """The FollowTrajectoryAction and pedestrian engine of `run`: "scalar" (the scalar port per
    slot and actor, on the host; the default), "torch" (follow_trajectory_torch, its loops left
    early, a host read each; faster from N = 16 on the CPU), "torch_sync_free" (no host read in
    a step: every loop runs to its bound, and on a world without lanelets an action starts on
    the device; slower than both on the CPU, its GPU timing pending, #283)."""
    engine = engine or DEFAULT_ENGINE
    if engine == "scalar":
        return ScalarTrajectories(run)
    if engine in ("torch", "torch_sync_free"):
        return TorchTrajectories(run, sync_free=engine == "torch_sync_free")
    raise ValueError(f"trajectories engine {engine!r}: scalar, torch or torch_sync_free")


def _at(t, tick):
    """Where an error happened: the slot's scenario time and the run's step (a lazy step's
    error is written at the next check, after it)."""
    return f" (at t={t:.3f} s, step {tick})"


class ScalarTrajectories:
    """The scalar engine: one follow_trajectory.FollowTrajectory per slot and actor, on the host
    (the default where the torch engine does not win; see `Trajectories`)."""
    engine = "scalar"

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
        self.jobs = ped_speed.PedestrianJobs(n, p)      # issue 299, as TorchTrajectories
        self.linear = set()
        # (slot, entity) -> ped_lane.LanePose, or None off every lanelet: a pedestrian outside
        # its action, matched once (after a reset or its add, and where its action ended) and
        # then moved along its lanelets (issue 308); absent: not matched yet
        self.lanes = {}
        self.dt = None        # the step, from the first entity update (an action starts after it)
        world = run.world
        self._lanelets = all(hasattr(world, q) for q in ("nearby", "lanelet_pose", "lanelets",
                                                         "length"))

    # --- the run's hooks ------------------------------------------------------------------

    def reset(self, mask):
        c = self.run.c
        for key in [key for key in list(self.active) + list(self.finished) + list(self.lanes)
                    if bool(mask[key[0]])]:
            self.active.pop(key, None)
            self.finished.pop(key, None)
            self.lanes.pop(key, None)
        if not self.peds:
            return
        self.jobs.reset(mask)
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
            j = self.peds.index(i) if i in self.peds else None
            if j in self.linear and bool(self.jobs.read[k, j]):
                # it reads its constraints and target every tick (issue 299)
                f.constraints = self.jobs.constraints(k, j)
                tgt = float(self.ptarget[k, j])
                f.target_speed = None if math.isnan(tgt) else tgt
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
        now = ((run.clock + dt) - run.clock0) if self.peds else None
        stopped = torch.zeros(run.c.n, len(self.peds), dtype=torch.bool)
        for j, i in enumerate(self.peds):
            for k in range(run.c.n):
                key = (k, i)
                if not live[k] or key in self.active or key in fresh:
                    continue
                if not bool(run.present[k, i]):
                    # not added yet, or deleted: SSv2 runs no behaviour for it (issue 307)
                    self.lanes.pop(key, None)
                    x, y, yaw = (float(q[k, j]) for q in (self.px, self.py, self.pyaw))
                    self._write(out, k, i, x, y, yaw, 0.0)
                    continue
                if key in self.finished and key not in self.lanes:
                    # its action ended: the trajectory's state is the entity's (issue 308)
                    f = self.finished[key][0]
                    self.pv[k, j] = f.status.speed
                    self.jobs.accel[k, j] = f.status.accel
                    self.ptime[k, j] = f.status.time
                x, y, yaw = (float(q[k, j]) for q in (self.px, self.py, self.pyaw))
                if key not in self.lanes:
                    self.lanes[key] = (ped_lane.match(run.world, x, y, yaw) if self._lanelets
                                       else None)
                lp = self.lanes[key]
                if lp is None:
                    self._write(out, k, i, x, y, yaw, 0.0)       # stopEntity: it holds
                    continue
                tgt = float(self.ptarget[k, j])
                r = ped_lane.step(run.world, lp, float(self.pv[k, j]), float(self.jobs.accel[k, j]),
                                  None if math.isnan(tgt) else tgt, self.jobs.constraints(k, j), dt)
                self.lanes[key] = r.pose
                self._write(out, k, i, r.x, r.y, r.yaw, r.v)
                self.pv[k, j] = r.v
                self.jobs.accel[k, j] = r.a
                self.ptime[k, j] = float(now[k])        # current + dt (action_node.cpp 432)
                stopped[k, j] = r.stopped
        if self.linear:         # POST_UPDATE: the LINEAR_ACCELERATION jobs (skipped where
            # isAtEndOfLanelets stopped it, pedestrian_entity.cpp 304-308)
            cols = torch.tensor(self.peds, dtype=torch.int64)
            lv = torch.tensor(live, dtype=torch.bool)[:, None] & ~stopped
            self.jobs.post_update(out["v"][:, cols], lv)

    # --- the actions' -----------------------------------------------------------------------

    def set_speed(self, go, entities, speed):
        for i in entities:
            j = self.peds.index(i)
            self.pv[:, j] = torch.where(go, speed, self.pv[:, j])
            self.ptarget[:, j] = torch.where(go, speed, self.ptarget[:, j])

    def linear_speed(self, go, entities, rate, target, speed):
        """TorchTrajectories.linear_speed, on the host."""
        for i in entities:
            j = self.peds.index(i)
            self.jobs.linear(go, j, rate, target, speed[i])
            self.ptarget[:, j] = torch.where(go, target, self.ptarget[:, j])
            self.linear.add(j)
            for k in torch.nonzero(go).flatten().tolist():
                e = self.active.get((k, i))
                if e is not None:
                    e[0].status.accel = float(rate[k])
                    self.jobs.accel[k, j] = 0.0

    def add_bounds(self, sets):
        pass            # the scalar port's loops have no bound

    def start(self, k, i, vertices, timing, closed, t, owner):
        run = self.run
        ent = run.c.entities[i]
        obs = run.obs
        x, y, yaw = (float(obs[q][k, i]) for q in ("x", "y", "yaw"))
        accel = 0.0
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
            if j in self.linear:        # a non-step SpeedAction's (issue 299)
                constraints = self.jobs.constraints(k, j)
            # the status acceleration: a linear change's (issue 299) or its lane following's
            # (issue 308)
            accel = self.jobs.take_accel(k, j)
            status_time = float(self.ptime[k, j])
            self.lanes.pop((k, i), None)
        kind = "vehicle" if ent.kind == "vehicle" else ent.kind
        distance = fta.lanelet_distance(run.world, kind) if self._lanelets else None
        f = fta.FollowTrajectory(
            kind=kind, pose=[x, y, 0.0, yaw], speed=speed, vertices=vertices, timing=timing,
            constraints=constraints, target_speed=None if math.isnan(target) else target,
            start_time=t, step_time=self.dt, closed=closed, distance=distance,
            status_time=status_time)
        if accel:
            f.status.accel = accel
        self.finished.pop((k, i), None)
        self.active[(k, i)] = (f, owner)

    def done(self, entities, owner):
        """[N]: the slots where every entity's action of `owner` is done (one host read)."""
        out = torch.zeros(self.run.c.n, dtype=torch.bool)
        for k in range(self.run.c.n):
            out[k] = all(self._done(k, i, owner) for i in entities)
        return out

    def _done(self, k, i, owner):
        e = self.finished.get((k, i))
        return e is not None and e[1] is owner

    def cancel(self, mask, entities, owner):
        for k in torch.nonzero(mask).flatten().tolist():
            for i in entities:
                e = self.active.get((k, i))
                if e is not None and e[1] is owner:
                    del self.active[(k, i)]
                    self.finished[(k, i)] = e

    def check(self):
        pass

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
