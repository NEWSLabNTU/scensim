# Copyright 2015 TIER IV, Inc. All rights reserved.
# Copyright 2026 NEWSLabNTU (this translation).
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""SSv2's FollowTrajectoryAction in torch, over B rows (roadmap 092 K2.3): the scalar port
(follow_trajectory.py) is the reference, method for method, and this form holds it on the CPU
(test_follow_trajectory_torch.py). A row is one (slot, actor); its trajectory, status and
controller state are tensors, so a step reads nothing on the host.

How the scalar port's control flow becomes tensor work:

- every branch is computed for every row and selected with a mask (torch.where);
- each loop whose length depends on the data (brake until immobile, accelerate to zero, the
  recursion after a discarded vertex) runs a fixed number of passes, bounded on the host when a
  row is set (`Rows.set`) from its limits, speeds and vertices; a row still looping after its
  bound sets `overflow`, which the caller raises at its next check. An eager step (`eager=True`)
  leaves a loop as soon as no row is in it, which is a host read and changes no result;
- the candidates of an acceleration search run side by side ([B, C]); SSv2's choice among them
  is not an order (its comparison is not transitive), so it is folded column by column in
  SSv2's order;
- an error SSv2 raises becomes the row's `error` code and the numbers its message names
  (`error_values`); `message(r)` writes it, as the scalar port does, on the host. Where several
  candidates or passes would raise, the scalar port raises the first one it evaluates; so does
  this form. A row with an error stops changing.

The vertices of a row are a ring ([B, V]) with a head index and a count: the scalar port's
`std::rotate` and pop are a head move. The distance from the entity to a vertex is the
`distance` provider's (Euclidean in torch by default; lanelet_distance_torch.LaneletDistance the
lanelet distance; `HostDistance` runs a host function per row); the distance between two
vertices never changes and is computed once: on the host with the scalar port's function
(`leg`, `set`), or on the device with the provider's (`set_masked`).
"""
import functools
import math
import sys

import torch

from . import follow_trajectory as fta

F64 = torch.float64
EPS = fta.EPSILON
LEPS = fta.LOCAL_EPSILON
DBL_MAX = sys.float_info.max

# error codes: SSv2's messages, in follow_trajectory.py's words
E_COORD, E_MOTION_STATE, E_FEW, E_VERTEX, E_LIMIT, E_LATE, E_VELOCITY, E_DESIRED, \
    E_STEP, E_IMMOBILE = range(1, 11)
C_PENULTIMATE, C_ANALYTICAL, C_ROUND_NAN, C_SIZE_T, C_CONTRADICTORY, C_INCORRECT, \
    C_NO_ZERO, C_DOUBLE, C_UNTIMED_NONE, C_TIMED_NONE, C_ACCURACY = range(11, 22)
# the controller's own errors (ControllerError): desired_velocity prefixes them
CONTROLLER = {C_PENULTIMATE, C_ROUND_NAN, C_SIZE_T, C_CONTRADICTORY, C_INCORRECT, C_NO_ZERO,
              C_DOUBLE, C_UNTIMED_NONE, C_TIMED_NONE, C_ACCURACY}
NV = 8      # numbers an error keeps
CTRL = 8    # and the controller's description: with_braking, target speed (the rest is the row's)


@functools.lru_cache(maxsize=4096)
def _constant(bits, device):
    """The F64 scalar of a float's hex form (so -0.0 is not 0.0, and nan is one key), filled on
    the device once: torch.as_tensor of a Python number copies it there at each call, a sync on
    CUDA (issue 283). Shared: never written in place."""
    return torch.full((), float.fromhex(bits), dtype=F64, device=device)


def _on_device(v, device):
    """`v` (a tensor or a Python number) as an F64 tensor on `device`, without a sync."""
    return v.to(F64) if torch.is_tensor(v) else _constant(float(v).hex(), device)


def _ctrl_str(dt, wb, cons, target):
    """FollowWaypointController.__str__."""
    return (f"FollowWaypointController: step_time: {dt:.16f}, with_braking: {int(wb)}, "
            f"max_speed: {cons[4]:.16f}, max_acceleration: {cons[0]:.16f}, max_deceleration: "
            f"{cons[2]:.16f}, max_acceleration_rate: {cons[1]:.16f}, max_deceleration_rate: "
            f"{cons[3]:.16f}, target_speed: {target:.16f}. ")


def _text(code, v, dt, cons):
    """The scalar port's message for an error `code` with numbers `v` (NV of them, then the
    controller's with_braking and target speed)."""
    wb, target = v[NV] != 0.0, v[NV + 1]
    ctrl = _ctrl_str(dt, wb, cons, target)
    t = {
        E_COORD: lambda: "coordinate value contains NaN or infinity",
        E_MOTION_STATE: lambda: "acceleration or velocity contains NaN or infinity",
        E_FEW: lambda: ("Trajectory must have at least 2 waypoints: previous and target. Case "
                        "with single target waypoint is not supported."),
        E_VERTEX: lambda: "waypoint position contains NaN or infinity",
        E_LIMIT: lambda: "acceleration limit is NaN or infinity",
        E_LATE: lambda: ("Vehicle failed to reach the trajectory waypoint at the specified time. "
                         f"The specified time is {v[0]}; current time {v[1]}; distance {v[2]}."),
        E_VELOCITY: lambda: "desired velocity contains NaN or infinity",
        E_DESIRED: lambda: "desired motion contains NaN or infinity",
        E_STEP: lambda: (f"Vehicle at time {v[0]}s (remaining time is {v[1]}s), has completed a "
                         "trajectory to the nearest waypoint with specified time equal to "
                         f"{v[2]}s at a distance equal to {v[3]} from that waypoint which is "
                         f"greater than this step distance: {v[4]}"),
        E_IMMOBILE: lambda: ("Vehicle is immobile and only final waypoint left, but distance to "
                             f"final waypoint is {v[0]} m, which exceeds the threshold of "
                             f"{fta.REMAINING_DISTANCE_TOLERANCE} m."),
        C_PENULTIMATE: lambda: ("The speed in the penultimate step for last waypoint is different "
                                f"from zero, speed: {v[0]}, acceleration: {v[1]}, remaining_time: "
                                f"{v[2]}, remaining_distance: {v[3]}. {ctrl}"),
        C_ANALYTICAL: lambda: ("An analytical calculation of acceleration is not available for a "
                               f"time step greater than 4 ({dt * 4}s) in the case of braking and "
                               f"greater than 3 ({dt * 3}s) without braking."),
        C_ROUND_NAN: lambda: (f"Value remaining_time_source ({v[0]}) is NaN or inf - it cannot "
                              "be rounded."),
        C_SIZE_T: lambda: "Exceeded the range of the variable type <std::size_t>.",
        C_CONTRADICTORY: lambda: (f"Contradictory acceleration limits: local_max_acceleration "
                                  f"({v[0]}) < local_min_acceleration ({v[1]}) => difference: "
                                  f"{v[0] - v[1]} for acceleration: {v[2]} and speed: {v[3]}. "
                                  f"Target speed: {target}. {ctrl}"),
        C_INCORRECT: lambda: (f"Incorrect acceleration limits [{v[0]}, {v[1]}] for acceleration: "
                              f"{v[2]} and speed: {v[3]} -> min_speed: {v[4]} max_speed: {v[5]}. "
                              f"{ctrl}"),
        C_NO_ZERO: lambda: ("It is not the braking time, but there is no time to achieve "
                            "acceleration equal to 0.0 - the trajectory does not meet the "
                            "constraint of having an acceleration equal to 0.0 on arrival at the "
                            f"followed waypoint, speed: {v[0]}, acceleration: {v[1]}, "
                            f"remaining_time: {v[2]}, remaining_distance: {v[3]} "
                            f"step_acceleration: {v[4]}. {ctrl}"),
        C_DOUBLE: lambda: "Exceeded the range of the variable type <double>.",
        C_UNTIMED_NONE: lambda: (f"No acceleration found, speed: {v[0]}, acceleration: {v[1]}, "
                                 f"remaining_time: no specified, remaining_distance: {v[2]}. "
                                 f"{ctrl}"),
        C_TIMED_NONE: lambda: (f"No acceleration found, speed: {v[0]}, acceleration: {v[1]}, "
                               f"remaining_time: {v[2]}, remaining_time_source {v[3]}, "
                               f"remaining_distance: {v[4]}. {ctrl}"),
        C_ACCURACY: lambda: ("It is not possible to stop with the expected accuracy of the "
                             "distance from the waypoint - the trajectory does not meet the "
                             "constraints. Check if the specified time is not too short for "
                             "the constraints involved."),
    }[code]()
    if code in CONTROLLER:
        t = f"controller operation problem encountered. {t}"
    return t


class _Err:
    """The first error of each lane: its code and numbers ([..., NV + 2])."""

    def __init__(self, shape, like):
        self.code = torch.zeros(shape, dtype=torch.int64, device=like.device)
        self.vals = torch.zeros(*shape, NV + 2, dtype=F64, device=like.device)

    def put(self, cond, code, vals, wb=None, target=None):
        """Lanes of `cond` with no error yet take `code` and `vals` (each broadcast to the
        lanes); returns the lanes that took it."""
        take = cond & (self.code == 0)
        self.code = torch.where(take, torch.full_like(self.code, code), self.code)
        cols = list(vals) + [0.0] * (NV - len(vals))
        cols.append(wb.to(F64) if wb is not None else 0.0)
        cols.append(target if target is not None else 0.0)
        shape = self.code.shape
        v = torch.stack([_on_device(c, self.code.device).expand(shape) for c in cols], -1)
        self.vals = torch.where(take[..., None], v, self.vals)
        return take

    @property
    def any(self):
        return self.code != 0


class _Controller:
    """FollowWaypointController over lanes: the row's limits broadcast to the lanes' shape,
    `wb` (with_braking) and `target` (target speed) per lane."""

    def __init__(self, rows, cons, wb, target, eager):
        self.rows = rows
        self.dt = rows.dt
        self.A, self.Ja, self.D, self.Jd, self.maxv = cons
        self.wb, self.target = wb, target
        self.eager = eager

    def expand(self, *shape_extra):
        """The controller for lanes [B, *shape_extra]: every per-row tensor gains the axes."""
        def ex(t):
            return t.reshape(t.shape + (1,) * len(shape_extra))
        c = _Controller.__new__(_Controller)
        c.rows, c.dt, c.eager = self.rows, self.dt, self.eager
        limits = (self.A, self.Ja, self.D, self.Jd, self.maxv)
        c.A, c.Ja, c.D, c.Jd, c.maxv = (ex(t) for t in limits)
        c.wb, c.target = ex(self.wb), ex(self.target)
        return c

    def err_ctx(self):
        return dict(wb=self.wb, target=self.target)

    # --- follow_waypoint_controller.cpp ---------------------------------------------------

    def jerk(self, v, target, rate):
        """acceleration_with_jerk_constraint."""
        dt = self.dt
        delta = target - v
        jm = rate.abs()
        x = torch.sqrt(2 * delta.abs() / jm) / dt
        steps = torch.clamp(torch.floor(x + 0.5), min=1.0)       # max(1, std::round(x)), x >= 0
        base = delta / (steps * dt)
        sign = torch.where(delta >= 0.0, torch.ones_like(delta), -torch.ones_like(delta))
        return base + sign * jm * dt * (steps - 1.0) / 2.0

    def limits(self, a, v, live, err, put=True):
        """acceleration_limits: (lo, hi); an error into `err` for the lanes of `live`; returns
        lo, hi and the lanes that erred."""
        dt = self.dt
        mz = self.jerk(v, torch.zeros_like(v), self.Jd)
        mt = self.jerk(v, self.target, self.Ja)
        lo = torch.maximum(torch.maximum(mz, -self.D), a - self.Jd * dt)
        hi = torch.minimum(torch.minimum(mt, self.A), a + self.Ja * dt)
        c5 = hi + LEPS < lo - LEPS
        min_s = v + lo * dt
        max_s = v + hi * dt
        bound = torch.minimum(max_s, self.target) + LEPS
        c6 = ~c5 & ((max_s < -LEPS) | (max_s > bound) | (min_s < -LEPS) | (min_s > bound))
        bad = live & (c5 | c6)
        if put:
            err.put(live & c5, C_CONTRADICTORY, (hi, lo, a, v), **self.err_ctx())
            err.put(live & c6, C_INCORRECT, (lo, hi, a, v, min_s, max_s), **self.err_ctx())
        return lo, hi, bad

    def clamp(self, cand, a, v, live, err, lim=None):
        """clamp_acceleration; returns the value, the lanes on its limits branch and the lanes
        that erred."""
        dt = self.dt
        c1 = v + (a + self.Ja * dt) * dt < 0.0
        c2 = ~c1 & (v + (a - self.Jd * dt) * dt > self.target)
        other = ~c1 & ~c2
        if lim is None:
            lo, hi, bad = self.limits(a, v, live & other, err)
        else:
            lo, hi, bad = lim
            bad = bad & other
        out = torch.minimum(torch.maximum(cand, lo), hi)
        out = torch.where(c1, torch.minimum(self.jerk(v, torch.zeros_like(v), self.Ja), self.A),
                          out)
        out = torch.where(c2, torch.maximum(self.jerk(v, self.target, self.Jd), -self.D), out)
        return out, other, live & bad

    def brake_step(self, p, live, err):
        """_brake_step on the lanes of `live`; returns the lanes that erred."""
        a, v = p.accel, p.speed
        lo, hi, bad = self.limits(a, v, live, err, put=False)    # errors put below
        clamped, other, _ = self.clamp(a, a, v, live, err, lim=(lo, hi, bad))
        eq = clamped == a
        bad = live & bad & (other | eq)
        self._put_limit_errors(a, v, lo, hi, bad, err)
        p.step(torch.where(eq, lo, clamped), self.dt, live & ~bad)
        return bad

    def _put_limit_errors(self, a, v, lo, hi, bad, err):
        dt = self.dt
        c5 = hi + LEPS < lo - LEPS
        err.put(bad & c5, C_CONTRADICTORY, (hi, lo, a, v), **self.err_ctx())
        err.put(bad & ~c5, C_INCORRECT, (lo, hi, a, v, v + lo * dt, v + hi * dt),
                **self.err_ctx())

    def round_time(self, x, live, err):
        """round_time_to_full_steps_with_tolerance."""
        dt = self.dt
        tol = fta.STEP_TIME_TOLERANCE
        nonfinite = live & ~torch.isfinite(x)
        err.put(nonfinite, C_ROUND_NAN, (x,), **self.err_ctx())
        big = live & ~nonfinite & (x >= fta.SIZE_T_MAX * dt)
        err.put(big, C_SIZE_T, (), **self.err_ctx())
        xs = torch.where(torch.isfinite(x), x, torch.zeros_like(x))
        steps = torch.floor(torch.clamp(xs / dt, min=0.0))
        remaining = steps * dt
        up = (xs / dt) - (remaining / dt) > 1.0 - tol
        out = torch.where(up, remaining + dt + tol, remaining + tol)
        return out, nonfinite | big

    def analytical(self, rt, rd, a, v, live, err):
        """analytical_acceleration_for_last_steps."""
        dt = self.dt
        wb = self.wb
        two = rt <= dt * 2.0
        three = ~two & (rt <= dt * 3.0)
        four = ~two & ~three & (rt <= dt * 4.0) & wb
        zero_ok = two & (~wb | (v.abs() < LEPS))
        err.put(live & two & ~zero_ok, C_PENULTIMATE, (v, a, rt, rd), **self.err_ctx())
        err.put(live & ~two & ~three & ~four, C_ANALYTICAL, (), **self.err_ctx())
        num3 = 2.0 / 3.0 * (rd - 2.0 * v * dt)
        num4 = 2.0 * (rd - v * dt)
        cand = torch.where(two, torch.zeros_like(v),
                           torch.where(three, torch.where(wb, -v / dt, num3 / self.rows.dt2),
                                       num4 / self.rows.dt2))
        go = live & (zero_ok | three | four)
        out, _, _ = self.clamp(cand, a, v, go, err)
        return out

    def predicted_stop(self, cand, rd, v, a, live, err):
        """predicted_stop_without_considering_time for lanes [B, C]; returns (traveled, valid)."""
        p = _Predicted(v, a)
        p.step(cand, self.dt, live)
        go = live.clone()
        valid = live.clone()
        limit = rd + fta.PREDICTED_DISTANCE_TOLERANCE
        for k in range(self.rows.S):
            go = go & ~p.immobile()
            over = go & (p.traveled > limit)
            valid = valid & ~over
            go = go & ~over
            bad = self.brake_step(p, go, err)
            valid = valid & ~bad
            go = go & ~bad
            if self.eager and k % 8 == 7 and not bool(go.any()):
                break
        go = go & ~p.immobile()
        self.rows._overflow(go)
        return p, valid & ~go

    def untimed(self, rd, v, a, lo, hi, live, err):
        """getAcceleration(remaining_distance, ...) over its 31 candidates."""
        n = fta.NUMBER_OF_ACCELERATION_CANDIDATES
        cx = self.expand(n + 1)
        step = (hi - lo) / n
        i = torch.arange(n + 1, dtype=F64, device=v.device)
        cand = lo[:, None] + i * step[:, None]
        lerr = _Err(cand.shape, cand)
        lanes = live[:, None].expand_as(cand)
        p, valid = cx.predicted_stop(cand, rd[:, None], v[:, None], a[:, None], lanes, lerr)
        first_err = _first(lerr, lanes)
        min_dd = torch.full_like(v, -DBL_MAX)
        best = torch.zeros_like(v)
        found = torch.zeros_like(live)
        stopped = torch.zeros_like(live)      # a candidate raised: the ones after it never run
        for j in range(n + 1):
            stopped = stopped | lerr.any[:, j]
            ok = valid[:, j] & ~stopped
            dd = rd - p.traveled[:, j]
            cb, bb = dd >= 0, min_dd >= 0
            update = (cb & bb & (dd < min_dd)) | (cb & ~bb) | (~cb & ~bb & (dd.abs() <
                                                                            min_dd.abs()))
            update = update & ok
            min_dd = torch.where(update, dd, min_dd)
            best = torch.where(update, cand[:, j], best)
            found = found | update
        _take_first(err, first_err, live)
        err.put(live & ~found, C_UNTIMED_NONE, (v, a, rd), **self.err_ctx())
        return best

    def arrival(self, cand, rt, rd, v, a, live, err):
        """predicted_waypoint_arrival_state for lanes [B, C]: (speed, accel, traveled, time)
        and the lanes with one (the others: std::nullopt)."""
        dt = self.dt
        p0 = _Predicted(v, a)
        early = rt < dt
        p = _Predicted(v, a)
        go = live & ~early
        acc, _, bad = self.clamp(cand, p.accel, p.speed, go, err)
        go = go & ~bad
        p.step(acc, dt, go)
        result = _Predicted(v, a)            # the returned state
        result.copy_from(p0, live & early)
        has = live & early
        bc = p.copy()
        ok, gone = self.brake_until_immobility(bc, rt, go & self.wb, err)
        go = go & ~gone                  # erred
        fail = go & self.wb & ~ok
        go = go & ~fail
        ret = go & self.wb & ok & ((bc.time - rt).abs() <= dt)
        result.copy_from(bc, ret)
        has = has | ret
        go = go & ~ret
        for k in range(self.rows.Z):
            moving = go & (p.accel.abs() > 0.0)
            late = moving & (p.time >= rt)
            err.put(late, C_NO_ZERO, (p.speed, p.accel, rt, rd, cand), **self.err_ctx())
            go = go & ~late
            moving = moving & ~late
            acc, _, bad = self.clamp(torch.zeros_like(p.accel), p.accel, p.speed, moving, err)
            go = go & ~bad
            p.step(acc, dt, moving & ~bad)
            if self.eager and k % 8 == 7 and not bool((go & (p.accel.abs() > 0.0)).any()):
                break
        self.rows._overflow(go & (p.accel.abs() > 0.0))
        go = go & ~(p.accel.abs() > 0.0)
        go = go & ~(p.speed.abs() <= LEPS)
        const = p.speed
        ok, gone = self.brake_until_immobility(p, rt, go & self.wb, err)
        go = go & ~gone
        go = go & ~(self.wb & ~ok)
        ret = go & self.wb & ((p.time - rt).abs() <= dt)
        result.copy_from(p, ret)
        has = has | ret
        go = go & ~ret
        csd = rd - p.traveled
        huge = go & (csd >= DBL_MAX * const)
        err.put(huge, C_DOUBLE, (), **self.err_ctx())
        go = go & ~huge
        safe = torch.where(go, const, torch.ones_like(const))
        cst = csd / safe
        rtime, bad = self.round_time(cst, go, err)
        go = go & ~bad
        final = _Predicted(p.speed, p.accel)
        final.traveled = rtime * const + p.traveled
        final.time = rtime + p.time
        result.copy_from(final, go)
        has = has | go
        return result, has

    def brake_until_immobility(self, p, rt, live, err):
        """The lambda of predicted_waypoint_arrival_state: (ok, erred) per lane; p advanced."""
        go = live.clone()
        ok = torch.zeros_like(live)
        erred = torch.zeros_like(live)
        for k in range(self.rows.S):
            imm = go & p.immobile()
            ok = ok | imm
            go = go & ~imm
            out = go & (p.time >= rt)
            go = go & ~out
            bad = self.brake_step(p, go, err)
            erred = erred | bad
            go = go & ~bad
            if self.eager and k % 8 == 7 and not bool(go.any()):
                break
        imm = go & p.immobile()
        ok = ok | imm
        go = go & ~imm
        self.rows._overflow(go)
        return ok, erred

    def timed(self, rts, rt, rd, v, a, lo, hi, live, err):
        """getAcceleration's search over lo, 0, hi and the 29 between."""
        dt = self.dt
        n = fta.NUMBER_OF_ACCELERATION_CANDIDATES
        step = (hi - lo) / n
        i = torch.arange(1, n, dtype=F64, device=v.device)
        cand = torch.cat([lo[:, None], torch.zeros_like(lo)[:, None], hi[:, None],
                          lo[:, None] + i * step[:, None]], 1)
        valid = torch.cat([torch.ones_like(live)[:, None], ((lo < 0.0) & (hi > 0.0))[:, None],
                           torch.ones_like(live)[:, None],
                           (step > LEPS)[:, None].expand(-1, n - 1)], 1)
        lanes = live[:, None] & valid
        cx = self.expand(cand.shape[1])
        lerr = _Err(cand.shape, cand)
        res, has = cx.arrival(cand, rt[:, None], rd[:, None], v[:, None], a[:, None], lanes,
                              lerr)
        first_err = _first(lerr, lanes)
        bt = torch.full_like(v, DBL_MAX)
        bd = torch.full_like(v, DBL_MAX)
        best = torch.zeros_like(v)
        found = torch.zeros_like(live)
        stopped = torch.zeros_like(live)
        for j in range(cand.shape[1]):
            stopped = stopped | lerr.any[:, j]
            ok = has[:, j] & ~stopped
            td = rt - res.time[:, j]
            dd = rd - res.traveled[:, j]
            same = (td - bt).abs() < LEPS
            tb = ~same & (td.abs() < bt.abs())
            db = (dd >= 0) & ((dd.abs() < bd.abs()) | (bd < 0))
            better = ok & (tb | (same & db))
            bt = torch.where(better, td, bt)
            bd = torch.where(better, dd, bd)
            best = torch.where(better, cand[:, j], best)
            found = found | better
        _take_first(err, first_err, live)
        live = live & ~first_err.any
        err.put(live & ~found, C_TIMED_NONE, (v, a, rt, rts, rd), **self.err_ctx())
        live = live & found
        out = best
        out = torch.where(bt <= -dt + fta.STEP_TIME_TOLERANCE, hi, out)
        lo_case = ~(bt <= -dt + fta.STEP_TIME_TOLERANCE) & (bt >= dt - fta.STEP_TIME_TOLERANCE)
        out = torch.where(lo_case, lo, out)
        acc_err = (live & ~(bt <= -dt + fta.STEP_TIME_TOLERANCE) & ~lo_case
                   & (bt.abs() < dt) & (bd > fta.PREDICTED_DISTANCE_TOLERANCE))
        err.put(acc_err, C_ACCURACY, (), **self.err_ctx())
        return out

    def acceleration(self, rts, rd, v, a, live, err):
        """getAcceleration(remaining_time_source, remaining_distance, ...) per row."""
        dt = self.dt
        max_a = a + self.Ja * dt
        b1 = v + max_a * dt < 0.0
        min_a = a - self.Jd * dt
        b2 = ~b1 & (v + min_a * dt > self.target)
        rest = live & ~b1 & ~b2
        lo, hi, bad = self.limits(a, v, rest, err)
        rest = rest & ~bad
        b3 = rest & ((v + lo * dt * 0.5) * dt > rd)
        b4 = rest & ~b3 & ((lo - hi).abs() < LEPS)
        b5 = rest & ~b3 & ~b4 & ~torch.isfinite(rts)
        out = torch.where(b1, max_a, torch.where(b2, min_a, lo))
        if self.rows.may_untimed:       # the host knows no row can be untimed: none is
            u = self.untimed(rd, v, a, lo, hi, b5, err)
            out = torch.where(b5, u, out)
        timed = rest & ~b3 & ~b4 & ~b5
        rt, bad = self.round_time(rts, timed, err)
        timed = timed & ~bad
        last = (self.wb & (rt <= dt * 4)) | (rt <= dt * 3)
        an = self.analytical(rt, rd, a, v, timed & last, err)
        out = torch.where(timed & last, an, out)
        if self.rows.may_timed:
            s = self.timed(rts, rt, rd, v, a, lo, hi, timed & ~last, err)
            out = torch.where(timed & ~last, s, out)
        return out


def _first(lerr, lanes):
    """Each row's first erring lane (in column order) as a row _Err."""
    b = lanes.shape[0]
    e = _Err((b,), lanes)
    code = torch.where(lanes, lerr.code, torch.zeros_like(lerr.code))
    has = code != 0
    c = has.shape[1]
    idx = torch.arange(c, device=has.device).expand_as(has)
    first = torch.where(has, idx, torch.full_like(idx, c)).min(1).values
    pick = torch.clamp(first, max=c - 1)
    any_ = first < c
    e.code = torch.where(any_, code.gather(1, pick[:, None])[:, 0], torch.zeros_like(e.code))
    e.vals = lerr.vals.gather(1, pick[:, None, None].expand(-1, 1, NV + 2))[:, 0]
    return e


def _take_first(err, first, live):
    """The row errors of `first` into `err`, for the rows of `live` with none yet."""
    take = live & first.any & (err.code == 0)
    err.code = torch.where(take, first.code, err.code)
    err.vals = torch.where(take[:, None], first.vals, err.vals)


class _Predicted:
    """PredictedEntityStatus over lanes."""

    def __init__(self, speed, accel):
        self.speed = speed.clone()
        self.accel = accel.clone()
        self.traveled = torch.zeros_like(self.speed)
        self.time = torch.zeros_like(self.speed)

    def copy(self):
        p = _Predicted(self.speed, self.accel)
        p.traveled, p.time = self.traveled.clone(), self.time.clone()
        return p

    def copy_from(self, other, mask):
        def shaped(t):
            return t.expand_as(mask) if t.shape != mask.shape else t
        self.speed = torch.where(mask, shaped(other.speed), shaped(self.speed))
        self.accel = torch.where(mask, shaped(other.accel), shaped(self.accel))
        self.traveled = torch.where(mask, shaped(other.traveled), shaped(self.traveled))
        self.time = torch.where(mask, shaped(other.time), shaped(self.time))

    def step(self, acc, dt, mask):
        cur = self.speed
        des = cur + acc * dt
        if mask.shape != cur.shape:
            cur = cur.expand_as(mask)
            des = des.expand_as(mask)
            self.accel = self.accel.expand_as(mask)
            self.traveled = self.traveled.expand_as(mask)
            self.time = self.time.expand_as(mask)
        self.speed = torch.where(mask, des, cur)
        self.accel = torch.where(mask, (des - cur) / dt, self.accel)
        self.traveled = torch.where(mask, self.traveled + (cur + des) * 0.5 * dt, self.traveled)
        self.time = torch.where(mask, self.time + dt, self.time)

    def immobile(self):
        return (self.speed.abs() < LEPS) & (self.accel.abs() < LEPS)


def hypot3(x, y, z):
    """follow_trajectory.hypot3 (libstdc++'s std::hypot of three) in torch."""
    x, y, z = x.abs(), y.abs(), z.abs()
    a = torch.where(x < y, torch.where(y < z, z, y), torch.where(x < z, z, x))
    nz = a != 0.0
    s = torch.where(nz, a, torch.ones_like(a))
    r = a * torch.sqrt((x / s) * (x / s) + (y / s) * (y / s) + (z / s) * (z / s))
    return torch.where(nz, r, torch.zeros_like(r))


def _norm(v):
    return hypot3(v[..., 0], v[..., 1], v[..., 2])


class EuclideanDistance:
    """math::geometry::hypot(from, to) in torch (hypot3)."""

    def __call__(self, pos, verts, rows=None):
        d = verts - pos[:, None, :]
        return hypot3(d[..., 0], d[..., 1], d[..., 2])


class HostDistance:
    """A host distance function per row (the lanelet distance, until its torch form): reads
    the rows' positions on the host, each step (a host sync)."""

    def __init__(self, functions):
        self.functions = functions

    def __call__(self, pos, verts, rows):
        p = pos.tolist()
        v = verts.tolist()
        live = rows.tolist()
        out = [[0.0] * len(v[0]) for _ in v]
        for r, go in enumerate(live):
            if go:
                f = self.functions[r]
                out[r] = [f(tuple(p[r]), tuple(q)) for q in v[r]]
        return torch.tensor(out, dtype=F64, device=pos.device)


class Rows:
    """B FollowTrajectoryActions (follow_trajectory.FollowTrajectory each): `set` one on the
    host, `step` them all in torch."""

    def __init__(self, b, step_time, device=None):
        self.b = b
        self.dt = float(step_time)
        self.dt2 = self.dt ** 2
        self.device = device
        self.V = 2
        z = lambda dtype=F64: torch.zeros(b, dtype=dtype, device=device)   # noqa: E731
        self.x, self.y, self.z, self.yaw, self.pitch = z(), z(), z(), z(), z()
        self.speed, self.accel, self.time, self.base_time = z(), z(), z(), z()
        self.cons = torch.zeros(5, b, dtype=F64, device=device)   # A, Ja, D, Jd, max_speed
        self.target_speed = z()                                    # NaN: the current speed
        self.closed = z(torch.bool)
        self.head, self.count, self.length = (z(torch.int64), z(torch.int64),
                                              torch.ones(b, dtype=torch.int64, device=device))
        self.vx = torch.zeros(b, self.V, dtype=F64, device=device)
        self.vy, self.vz, self.vt, self.leg = (self.vx.clone(), self.vx.clone(),
                                               self.vx.clone(), self.vx.clone())
        self.finished = z(torch.bool)      # makeUpdatedStatus returned nullopt
        self.since = z(torch.int64)
        self.done = z(torch.bool)          # the storyboard's completeState tick (COMPLETION_STEPS)
        self.error = z(torch.int64)
        self.error_values = torch.zeros(b, NV + 2, dtype=F64, device=device)
        self.overflow = torch.zeros((), dtype=torch.bool, device=device)
        # the loop bounds, on the host: the most any row set needs
        self.R, self.S, self.Z = 1, 1, 1
        self._worst = {}
        # whether some row set may step with no timed vertex ahead, or with one: the host
        # skips the other search when none may (each is the bulk of a step's work)
        self.may_untimed = self.may_timed = False
        self._euclid = EuclideanDistance()

    # --- the host's ---------------------------------------------------------------------------

    def set(self, r, kind, pose, speed, vertices, timing, constraints, target_speed, start_time,
            step_time=None, closed=False, distance=None, on_lanelet=None, pitch=0.0,
            status_time=None, leg=None, accel=0.0):
        """Row r becomes FollowTrajectory(...)'s state (its arguments; `leg` the distance
        between two vertices, the scalar port's `distance`, Euclidean by default; `accel` the
        status acceleration it starts with, a pedestrian's after a linear SpeedAction, issue
        299). A scalar
        port's `distance` and `on_lanelet` are not taken: the distance to a vertex is `step`'s
        provider, and a row is off every lanelet (as Trajectories builds its actions)."""
        if step_time is not None and abs(float(step_time) - self.dt) > 1e-12:
            raise ValueError(f"step time {step_time}, the rows' is {self.dt}")
        if timing not in ("relative", "absolute"):
            raise ValueError(f"timing {timing!r}")
        if on_lanelet is not None:
            raise ValueError("on_lanelet: not ported to the rows (a row is off every lanelet)")
        cons = dict(constraints) if constraints else dict(fta.DEFAULT_CONSTRAINTS)
        cons.pop("from", None)
        x, y, z, yaw = (float(q) for q in pose)
        nan = math.nan
        verts = [(x, y, z, nan)] + [(float(v[0]), float(v[1]), float(v[2]),
                                     nan if v[3] is None else float(v[3])) for v in vertices]
        n = len(verts)
        if n > self.V:
            self._grow(n)
        leg = leg or fta.euclidean
        legs = [leg(verts[j][:3], verts[(j + 1) % n][:3]) for j in range(n)]
        self.x[r], self.y[r], self.z[r], self.yaw[r], self.pitch[r] = x, y, z, yaw, float(pitch)
        self.speed[r], self.accel[r] = float(speed), float(accel)
        self.time[r] = float(start_time if status_time is None else status_time)
        self.base_time[r] = float(start_time) if timing == "relative" else nan
        keys = ("max_acceleration", "max_acceleration_rate", "max_deceleration",
                "max_deceleration_rate", "max_speed")
        for q, key in enumerate(keys):
            self.cons[q, r] = float(cons[key])
        self.target_speed[r] = nan if target_speed is None else float(target_speed)
        self.closed[r] = bool(closed)
        self.head[r], self.count[r], self.length[r] = 0, n, n
        pad = self.V - n
        self.vx[r] = torch.tensor([v[0] for v in verts] + [0.0] * pad, dtype=F64)
        self.vy[r] = torch.tensor([v[1] for v in verts] + [0.0] * pad, dtype=F64)
        self.vz[r] = torch.tensor([v[2] for v in verts] + [0.0] * pad, dtype=F64)
        self.vt[r] = torch.tensor([v[3] for v in verts] + [nan] * pad, dtype=F64)
        self.leg[r] = torch.tensor(legs + [0.0] * pad, dtype=F64)
        self.finished[r], self.since[r], self.done[r] = False, 0, False
        self.error[r] = 0
        self.error_values[r] = 0.0
        self._bounds(cons, float(speed), target_speed, verts, legs, bool(closed))
        self._searches([v[3] for v in verts[1:]], bool(closed))

    def set_masked(self, rows, go, pose, speed, vertices, timing, constraints, target_speed,
                   start_time, closed, status_time, geometry=None, distance=None, accel=None,
                   bounds=None):
        """`set` on the device, for the rows `rows` [N] (one per slot) where `go` [N]: what
        varies per slot is a tensor (pose: x, y, yaw [N]; speed, target_speed (NaN: the
        current speed), start_time, status_time [N]; vertices: (x [N], y [N], time [N] or
        None) each); constraints a dict (or None), timing and closed one each. The legs are
        `distance`'s (its `pairs`, the lanelet distance in torch), else Euclidean (hypot3, bit
        for bit the scalar port's). Nothing is read on the host: the
        loop bounds come from the constraints, and the vertices a step can pass from
        `geometry` (each slot's [(x, y)] as the host had them at the last reset; None: every
        vertex). A constraint may be a tensor [N] (a pedestrian's, issue 299); `bounds` then
        lists the constraint sets (floats) the loop bounds cover, by default the constraints.
        `accel` [N]: the status acceleration each row starts with (None: 0)."""
        if timing not in ("relative", "absolute"):
            raise ValueError(f"timing {timing!r}")
        cons = dict(constraints) if constraints else dict(fta.DEFAULT_CONSTRAINTS)
        cons.pop("from", None)
        n = len(vertices) + 1
        if n > self.V:
            self._grow(n)
        x, y, yaw = pose
        f = lambda t: torch.as_tensor(t, dtype=F64, device=x.device).expand_as(x)   # noqa: E731
        nan = torch.full_like(x, math.nan)
        vx = [x] + [f(v[0]) for v in vertices]
        vy = [y] + [f(v[1]) for v in vertices]
        vt = [nan] + [nan if v[2] is None else f(v[2]) for v in vertices]
        zero = torch.zeros_like(x)
        vz = [zero] * n
        if distance is not None:
            a = torch.stack([torch.stack([vx[j], vy[j], vz[j]], -1) for j in range(n)], 1)
            b = torch.stack([torch.stack([vx[(j + 1) % n], vy[(j + 1) % n], vz[j]], -1)
                             for j in range(n)], 1)
            cw = distance.crosswalk.to(x.device)[rows][:, None].expand(-1, n)
            legs = list(distance.pairs(a, b, cw).unbind(1))
        else:
            legs = [hypot3(vx[(j + 1) % n] - vx[j], vy[(j + 1) % n] - vy[j], vz[0])
                    for j in range(n)]
        pad = self.V - n

        def put(name, value):
            t = getattr(self, name)
            t[rows] = torch.where(go, value, t[rows])

        def put_v(name, cols, fill):
            t = getattr(self, name)
            new = torch.stack(cols + [torch.full_like(x, fill)] * pad, 1)
            t[rows] = torch.where(go[:, None], new, t[rows])

        put("x", x), put("y", y), put("z", zero), put("yaw", yaw), put("pitch", zero)
        put("speed", f(speed)), put("accel", zero if accel is None else f(accel))
        st = f(start_time)
        put("time", torch.where(torch.isnan(f(status_time)), st, f(status_time)))
        put("base_time", st if timing == "relative" else nan)
        keys = ("max_acceleration", "max_acceleration_rate", "max_deceleration",
                "max_deceleration_rate", "max_speed")
        c = self.cons[:, rows]
        for q, key in enumerate(keys):
            v = cons[key]
            c[q] = torch.where(go, f(v) if torch.is_tensor(v) else torch.full_like(x, float(v)),
                               c[q])
        self.cons[:, rows] = c
        put("target_speed", f(target_speed))
        put("closed", torch.full_like(go, bool(closed)))
        lengths = torch.full_like(self.head[rows], n)
        put("head", torch.zeros_like(lengths)), put("count", lengths), put("length", lengths)
        put_v("vx", vx, 0.0), put_v("vy", vy, 0.0), put_v("vz", vz, 0.0)
        put_v("vt", vt, math.nan), put_v("leg", legs, 0.0)
        put("finished", torch.zeros_like(go)), put("since", torch.zeros_like(lengths))
        put("done", torch.zeros_like(go)), put("error", torch.zeros_like(lengths))
        self.error_values[rows] = torch.where(go[:, None], torch.zeros_like(
            self.error_values[rows]), self.error_values[rows])
        for bc in bounds or (cons,):
            self._bounds(bc, 0.0, None, None, None, bool(closed),
                         count=None if geometry else n)
            for g in geometry or ():
                # the start vertex is where the entity is: its leg may be anything, so it
                # counts as one more vertex passed
                pts = [(q[0], q[1], 0.0) for q in g]
                m = len(pts)
                gl = [fta.euclidean(pts[j], pts[(j + 1) % m]) for j in range(m)]
                self._bounds_r(self._top(bc, 0.0, None), pts, gl, bool(closed), None, extra=1)
        self._searches([None if v[2] is None else 0.0 for v in vertices], bool(closed))

    def _searches(self, times, closed):
        """`times`: the vertices' (None or NaN untimed). A row steps untimed once no timed
        vertex is ahead: with no timed vertex, an untimed last one, or a closed ring (its start
        vertex, untimed, comes round); timed while one is."""
        timed = [t is not None and not (isinstance(t, float) and math.isnan(t)) for t in times]
        self.may_timed = self.may_timed or any(timed)
        self.may_untimed = self.may_untimed or closed or not timed or not timed[-1]

    def _grow(self, n):
        extra = n - self.V
        pad = lambda t, value: torch.cat(   # noqa: E731
            [t, torch.full((self.b, extra), value, dtype=t.dtype, device=t.device)], 1)
        self.vx, self.vy, self.vz = pad(self.vx, 0.0), pad(self.vy, 0.0), pad(self.vz, 0.0)
        self.vt, self.leg = pad(self.vt, math.nan), pad(self.leg, 0.0)
        self.V = n

    def _bounds(self, cons, speed, target_speed, verts, legs, closed, count=None):
        """The loop bounds this row needs, from the scalar controller run on its worst case
        (from its top speed at full acceleration), doubled with a margin; `overflow` says when
        a row needed more."""
        dt = self.dt
        top = self._top(cons, speed, target_speed)
        key = (tuple(sorted(cons.items())), top)
        if key not in self._worst:
            self._worst[key] = self._worst_brake(cons, top)
        self.S = max(self.S, 2 * self._worst[key] + 16)
        rate = min(cons["max_acceleration_rate"], cons["max_deceleration_rate"])
        z = int(math.ceil((cons["max_acceleration"] + cons["max_deceleration"]) / (rate * dt)))
        self.Z = max(self.Z, 2 * z + 8)
        if verts is not None or count is not None:
            self._bounds_r(top, verts, legs, closed, count)

    def _top(self, cons, speed, target_speed):
        return max(cons["max_speed"], speed, target_speed or 0.0) + cons["max_acceleration"] * \
            self.dt

    def _worst_brake(self, cons, top):
        """The brake steps the scalar controller takes from `top` at either limit of the
        acceleration, the most of them."""
        dt = self.dt
        worst = 0
        for target in (top, 0.0):
            for accel in (cons["max_acceleration"], -cons["max_deceleration"]):
                c = fta.FollowWaypointController(cons, dt, True, target)
                p = fta.Predicted(top, accel)
                k = 0
                try:
                    while not p.is_immobile(LEPS) and k < 100000:
                        c._brake_step(p)
                        k += 1
                except fta.TrajectoryError:
                    pass
                worst = max(worst, k)
        return worst

    def _bounds_r(self, top, verts, legs, closed, count, extra=0):
        dt = self.dt
        if verts is None:       # the vertices unknown on the host: each may be passed in one
            self.R = max(self.R, count + 1)
            return
        # the vertices one step can pass: a window of the polyline no longer than two steps at
        # top speed, plus the one the entity is on, the vertex it reaches and two for margin
        reach = 2.0 * top * dt + 1e-6
        n = len(verts)
        most = 0
        for j in range(n):
            total, c = 0.0, 0
            for q in range(n if closed else n - 1 - j):
                total += legs[(j + q) % n]
                if total > reach:
                    break
                c += 1
            most = max(most, c)
        self.R = max(self.R, min(most + 3 + extra, n + 1 + extra))

    def status(self, r):
        return {q: float(getattr(self, q)[r]) for q in ("x", "y", "z", "yaw", "pitch", "speed",
                                                        "accel", "time")}

    def message(self, r):
        """The scalar port's message for row r's error, or None."""
        code = int(self.error[r])
        if code == 0:
            return None
        v = self.error_values[r].tolist()
        cons = self.cons[:, r].tolist()
        return _text(code, v, self.dt, cons)

    def _overflow(self, rows_or_lanes):
        self.overflow = self.overflow | rows_or_lanes.any()

    # --- the step -----------------------------------------------------------------------------

    def _vertex(self, j):
        """Vertex j of each row's ring (j an int or a [B] tensor): x, y, z, time, leg to j+1."""
        if torch.is_tensor(j):
            j = j.expand(self.b)
        idx = ((self.head + j) % self.length)[:, None]
        cols = (self.vx, self.vy, self.vz, self.vt, self.leg)
        return tuple(t.gather(1, idx)[:, 0] for t in cols)

    def step(self, mask, distance=None, eager=None):
        """One step (FollowTrajectory.step) of the rows of `mask` [B] that have no error; the
        rows past their nullopt count to `done`. `distance(pos [B, 3], verts [B, K, 3], rows)`:
        the entity's distance to each vertex (Euclidean by default). `eager`: may leave a loop
        early (a host read); None: only on the CPU."""
        if eager is None:
            eager = self.x.device.type == "cpu"
        distance = distance or self._euclid
        mask = mask & (self.error == 0)
        hold = mask & self.finished
        self.since = torch.where(hold, self.since + 1, self.since)
        self.done = self.done | (hold & (self.since >= fta.COMPLETION_STEPS))
        run = mask & ~self.finished
        self._make_updated_status(run, distance, eager)

    def _make_updated_status(self, run, distance, eager):
        dt = self.dt
        es = {q: getattr(self, q).clone() for q in ("x", "y", "z", "yaw", "pitch", "speed",
                                                    "accel", "time")}
        pos = torch.stack([es["x"], es["y"], es["z"]], 1)
        err = _Err((self.b,), es["x"])
        new = dict(es)
        updated = torch.zeros_like(run)
        nullopt = torch.zeros_like(run)
        pending = run.clone()
        cons = tuple(self.cons[q] for q in range(5))
        A, Ja, D, Jd, maxv = cons
        imm = (es["speed"].abs() < LEPS) & (es["accel"].abs() < LEPS)
        thr = fta.REMAINING_DISTANCE_TOLERANCE
        for _ in range(self.R):
            if eager and not bool(pending.any()):
                break
            m = self.count
            final = m == 2
            p0x, p0y, p0z, _, _ = self._vertex(0)
            tx, ty, tz, tt, _ = self._vertex(1)
            # the nearest timed vertex: the first with a time after the previous one
            j = torch.arange(1, self.V, device=m.device)
            jx = ((self.head[:, None] + j) % self.length[:, None])
            timed = torch.isfinite(self.vt.gather(1, jx)) & (j < m[:, None])
            nti = torch.where(timed, j.expand_as(timed), m[:, None].expand_as(timed)).min(1).values
            if self.V == 1:
                nti = m.clone()
            ntf = nti >= m - 1
            d = distance(pos, torch.stack([torch.stack([p0x, p0y, p0z], 1),
                                           torch.stack([tx, ty, tz], 1)], 1), pending)
            d0, d1 = d[:, 0], d[:, 1]
            # distance_to_timed_or_final_waypoint: to the target, then leg by leg
            upto = torch.where(nti != m, nti, m - 1)
            acc_d = d1.clone()
            for q in range(1, self.V - 1):
                _, _, _, _, lg = self._vertex(q)
                acc_d = torch.where(q < upto, acc_d + lg, acc_d)
            _, _, _, ntime, _ = self._vertex(torch.clamp(nti, max=self.V - 1))
            ntime = torch.where(nti != m, ntime, torch.full_like(ntime, math.nan))
            rt_t = self._remaining(tt, es["time"])
            rt_n = self._remaining(ntime, es["time"])
            # desired_velocity
            untimed = ~torch.isfinite(rt_n)
            tspeed = torch.where(torch.isfinite(self.target_speed), self.target_speed,
                                 es["speed"])
            ctrl_target = torch.where(untimed, tspeed, maxv)
            ctrl = _Controller(self, cons, ntf, ctrl_target, eager)
            need = pending & (~final | ~(imm & (d1 <= thr)))
            need = need & ~(final & imm & (d1 > thr) & (d1 < d0)) & ~(final & (d1 <= thr))
            cerr = _Err((self.b,), es["x"])
            acc = ctrl.acceleration(rt_n, acc_d, es["speed"], es["accel"], need, cerr)
            des_speed = es["speed"] + acc * dt
            nv = self._velocity_from_speed(es, tx, ty, tz, des_speed)
            bad = ~(torch.isfinite(acc) & torch.isfinite(des_speed) & torch.isfinite(nv).all(1))
            cerr.put(need & bad, E_DESIRED, ())
            # intermediate
            disp = self._displacement(es, nv)
            tsd = _norm(disp)
            reach = (tsd >= d1) | (d1 < LEPS)
            inter = pending & ~final
            ut = ~torch.isfinite(rt_t)
            short = ~ut & _definitely_less(rt_t, dt / 2.0)
            discard = inter & ~cerr.any & (ut | short) & reach
            e9 = inter & ~cerr.any & short & ~reach
            cerr.put(e9, E_STEP, (es["time"], rt_t, tt, d1, tsd))
            upd_inter = inter & ~cerr.any & ~discard
            # final
            fin = pending & final
            a_case = fin & imm & (d1 <= thr)
            a_null = a_case & (~torch.isfinite(rt_t) | _definitely_less(rt_t, dt / 2.0))
            a_zero = a_case & ~a_null
            e10 = fin & ~a_case & imm & (d1 > thr) & (d1 < d0)
            cerr.put(e10, E_IMMOBILE, (d1,))
            c_brake = fin & ~a_case & ~e10 & (d1 <= thr)
            d_des = fin & ~a_case & ~e10 & ~(d1 <= thr) & ~cerr.any
            # the velocity each updating row moves with
            zero = torch.zeros_like(nv)
            bv = self._brake_velocity(es, cons)
            vel = torch.where(a_zero[:, None], zero, torch.where(c_brake[:, None], bv, nv))
            upd = (upd_inter | a_zero | c_brake | d_des) & ~cerr.any
            # update_entity_status: validate, then the velocity
            self._validate(es, pos, upd, cerr, m, p0x, p0y, p0z, tx, ty, tz, A, Ja, D, Jd, nti,
                           ntime, rt_n, acc_d)
            vbad = upd & ~cerr.any & ~torch.isfinite(vel).all(1)
            cerr.put(vbad, E_VELOCITY, ())
            upd = upd & ~cerr.any
            st = self._updated(es, vel, p0x, p0y, p0z, tx, ty, tz)
            for q in new:
                new[q] = torch.where(upd, st[q], new[q])
            updated = updated | upd
            nullopt = nullopt | (a_null & ~cerr.any)
            _take_first(err, cerr, pending)
            # discard_previous_waypoint_and_recurse
            discard = discard & ~cerr.any
            rebase = discard & torch.isfinite(self.base_time) & torch.isfinite(tt)
            self.base_time = torch.where(rebase, es["time"], self.base_time)
            nxt = self.head + 1
            self.head = torch.where(discard, torch.where(self.closed, nxt % self.length, nxt),
                                    self.head)
            self.count = torch.where(discard & ~self.closed, self.count - 1, self.count)
            pending = discard
        self._overflow(pending)
        for q in new:
            setattr(self, q, torch.where(updated, new[q], getattr(self, q)))
        self.finished = self.finished | nullopt
        self.error = torch.where(err.any, err.code, self.error)
        self.error_values = torch.where(err.any[:, None], err.vals, self.error_values)

    def _remaining(self, vtime, time):
        """remaining_time_to_waypoint."""
        base = torch.where(torch.isfinite(self.base_time), self.base_time,
                           torch.zeros_like(self.base_time))
        rem = base + vtime - time
        rem = torch.where(rem != 0.0, rem, torch.full_like(rem, EPS))
        return torch.where(torch.isfinite(vtime), rem, torch.full_like(rem, math.nan))

    def _velocity_from_speed(self, es, tx, ty, tz, speed):
        dx, dy = tx - es["x"], ty - es["y"]
        pitch = torch.atan2(tz - es["z"], torch.hypot(dy, dx))
        yaw = torch.atan2(dy, dx)
        cp = torch.cos(pitch)
        return torch.stack([cp * torch.cos(yaw) * speed, cp * torch.sin(yaw) * speed,
                            torch.sin(pitch) * speed], 1)

    def _displacement(self, es, vel):
        """step_displacement_vector."""
        cur = es["speed"].abs()
        des = _norm(vel)
        big = des > EPS
        safe = torch.where(big, des, torch.ones_like(des))
        cp = torch.cos(es["pitch"])
        fallback = torch.stack([cp * torch.cos(es["yaw"]) * 1.0, cp * torch.sin(es["yaw"]) * 1.0,
                                torch.sin(es["pitch"]) * 1.0], 1)
        direction = torch.where(big[:, None], vel / safe[:, None], fallback)
        f = (cur + des) * 0.5 * self.dt
        return direction * f[:, None]

    def _brake_velocity(self, es, cons):
        """constrained_brake_velocity."""
        A, Ja, D, Jd, maxv = cons
        c = _Controller(self, cons, torch.ones_like(self.closed), torch.zeros_like(es["speed"]),
                        False)
        dec = torch.maximum(c.jerk(es["speed"], torch.zeros_like(es["speed"]), Jd), -D)
        mag = es["speed"] + dec * self.dt
        cp = torch.cos(es["pitch"])
        return torch.stack([cp * torch.cos(es["yaw"]) * mag, cp * torch.sin(es["yaw"]) * mag,
                            torch.sin(es["pitch"]) * mag], 1)

    def _validate(self, es, pos, live, err, m, p0x, p0y, p0z, tx, ty, tz, A, Ja, D, Jd, nti,
                  ntime, rt_n, acc_d):
        dt = self.dt
        err.put(live & ~torch.isfinite(pos).all(1), E_COORD, ())
        err.put(live & ~(torch.isfinite(es["accel"]) & torch.isfinite(es["speed"])),
                E_MOTION_STATE, ())
        err.put(live & (m < 2), E_FEW, ())
        vfin = torch.isfinite(torch.stack([p0x, p0y, p0z, tx, ty, tz], 1)).all(1)
        err.put(live & ~vfin, E_VERTEX, ())
        max_a = torch.minimum(es["accel"] + Ja * dt, A)
        min_a = torch.maximum(es["accel"] - Jd * dt, -D)
        err.put(live & ~(torch.isfinite(max_a) & torch.isfinite(min_a)), E_LIMIT, ())
        late = live & (nti != m) & torch.isfinite(rt_n) & (rt_n < -dt)
        err.put(late, E_LATE, (ntime, es["time"], acc_d))

    def _updated(self, es, vel, p0x, p0y, p0z, tx, ty, tz):
        d = self._displacement(es, vel)
        vx, vy, vz = tx - p0x, ty - p0y, tz - p0z
        n = hypot3(vx, vy, vz)
        turn = n > EPS
        yaw = torch.where(turn, torch.atan2(vy, vx), es["yaw"])
        pitch = torch.where(turn, torch.atan2(vz, torch.hypot(vx, vy)), es["pitch"])
        speed = _norm(vel)
        return {"x": es["x"] + d[:, 0], "y": es["y"] + d[:, 1], "z": es["z"] + d[:, 2],
                "yaw": yaw, "pitch": pitch, "speed": speed,
                "accel": (speed - es["speed"]) / self.dt, "time": es["time"] + self.dt}


def _definitely_less(a, b):
    """is_definitely_less_than."""
    return (b - a) > EPS * torch.maximum(a.abs(), _on_device(abs(b), a.device))
