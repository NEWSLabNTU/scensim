"""The batch ego's pose from its own sensors (issue 204): #202's PoseFilter in torch, one filter
per slot, all slots in one step.

scensim_agent.adapters.pose_filter (243's, at #218's lockstep rule) is the reference, and
test_batch_pose_filter holds this to it frame by frame (float64, 1e-12). It is the same small
extended Kalman filter on base_link's (x, y, yaw), fed what the car's receiver and vehicle
interface give: the velocity report (v, v_lat, yaw rate), the GNSS fix of the antenna
(gnss_link), the receiver's heading (gnss_link's yaw). The same rules, each in the scalar's own
arithmetic order:

- the start: the first fix with a heading within 0.2 s of it, else the antenna's own track
  once it has covered 2 m above 1 m/s (its direction, turned round when reversing);
- a fix more than 3 m from the predicted antenna starts the filter again (a teleport, a reset);
- no fix for 1 s: no pose;
- Q of 0.05^2 m^2 and 0.01^2 rad^2 per second; a fix's variance at least 1e-8, a heading's
  1e-10.

The batch's inputs come in stamp order, one frame at a time, so the scalar filter's replay of
late arrivals is not needed (with inputs in order it never replays). Under lockstep frame k's
pose folds in the velocity reports stamped up to k and the fixes and headings stamped before k,
in stamp order, and at one stamp velocity, heading, fix: `frame()` applies the previous frame's
held fix and heading, then this frame's velocity, estimates at this frame's stamp, and holds
this frame's fix and heading for the next. Stamps are integer ns, seconds only for dt.

Every step is tensor work on the filter's device: masks, never a branch on a value, so a step
never waits for the GPU.
"""
import math
from dataclasses import dataclass

import torch

NS = 1_000_000_000
HEADING_PAIR_NS = 200_000_000        # a heading this close to a fix starts the filter with it
TRACK_NS = 3 * NS                    # the antenna track a start from motion looks back over
NONE = -1                            # an absent stamp


@dataclass
class Estimate:
    """One frame's pose per slot; `valid` False where there is none (not started, or no fix
    for fix_stale_s), and the other fields are then meaningless."""
    valid: torch.Tensor
    x: torch.Tensor
    y: torch.Tensor
    z: torch.Tensor
    yaw: torch.Tensor
    v: torch.Tensor
    sigma_xy: torch.Tensor
    sigma_yaw: torch.Tensor
    fix_stamp_ns: torch.Tensor       # the newest fix folded in, NONE if none
    heading_stamp_ns: torch.Tensor   # the newest heading folded in, NONE if none


def _wrap(a):
    """(a + pi) % (2 pi) - pi with Python's float %: fmod, then the divisor's sign."""
    m = torch.fmod(a + math.pi, 2 * math.pi)
    m = torch.where(m < 0, m + 2 * math.pi, m)
    return m - math.pi


class BatchPoseFilter:
    def __init__(self, n, lever=(0.0, 0.0, 0.0), mount_yaw=0.0, fix_stale_s=1.0,
                 q_xy=0.05 ** 2, q_yaw=0.01 ** 2, motion_init_m=2.0, motion_init_speed=1.0,
                 jump_m=3.0, track_len=64, dtype=torch.float64, device="cpu"):
        self.n, self.dtype, self.device = int(n), dtype, torch.device(device)
        self.lx, self.ly, self.lz = (float(v) for v in lever)
        self.mount_yaw = float(mount_yaw)
        self.fix_stale_ns = int(round(float(fix_stale_s) * NS))
        self.q_xy, self.q_yaw = float(q_xy), float(q_yaw)
        self.motion_init_m, self.motion_init_speed = float(motion_init_m), float(motion_init_speed)
        self.jump_m = float(jump_m)
        self.track_len = int(track_len)    # >= the fixes in TRACK_NS (31 at 10 Hz)
        self.reset(torch.ones(self.n, dtype=torch.bool, device=self.device))

    # -- state -------------------------------------------------------------------------------
    def _f(self, *shape):
        return torch.zeros(*shape, dtype=self.dtype, device=self.device)

    def _i(self, *shape, fill=NONE):
        return torch.full(shape, fill, dtype=torch.int64, device=self.device)

    def reset(self, mask):
        """Forget the pose of the slots in `mask` (a new episode): their next fix and heading
        start it again."""
        n = self.n
        if not hasattr(self, "X"):
            self.t = self._i(n)
            self.X, self.P, self.u, self.z = self._f(n, 3), self._f(n, 3, 3), self._f(n, 3), self._f(n)
            self.init = torch.zeros(n, dtype=torch.bool, device=self.device)
            self.h_t, self.h_yaw, self.h_var = self._i(n), self._f(n), self._f(n)
            self.last_fix = self._i(n)
            self.restarts = self._i(n, fill=0)
            self.tr_t = self._i(n, self.track_len)
            self.tr_x, self.tr_y = self._f(n, self.track_len), self._f(n, self.track_len)
            self.tr_n = self._i(n, fill=0)
            # the fix and heading measured on the last frame, held for this one (#218)
            self.hold_h = torch.zeros(n, dtype=torch.bool, device=self.device)
            self.hold_ht, self.hold_hyaw, self.hold_hvar = self._i(n), self._f(n), self._f(n)
            self.hold_f = torch.zeros(n, dtype=torch.bool, device=self.device)
            self.hold_ft = self._i(n)
            self.hold_fx, self.hold_fy, self.hold_fz, self.hold_fvar = (self._f(n) for _ in range(4))
        m = mask.to(self.device)
        for name in ("t", "h_t", "last_fix", "hold_ht", "hold_ft"):
            getattr(self, name).masked_fill_(m, NONE)
        for name in ("X", "P", "u"):
            v = getattr(self, name)
            v[m] = 0.0
        for name in ("z", "h_yaw", "h_var", "hold_hyaw", "hold_hvar", "hold_fx", "hold_fy",
                     "hold_fz", "hold_fvar"):
            getattr(self, name).masked_fill_(m, 0.0)
        for name in ("init", "hold_h", "hold_f"):
            getattr(self, name).masked_fill_(m, False)
        self.restarts.masked_fill_(m, 0)
        self.tr_n.masked_fill_(m, 0)
        self.tr_t[m] = NONE

    # -- the step ----------------------------------------------------------------------------
    def frame(self, t_ns, v, v_lat, yaw_rate, heading=None, fix=None):
        """Frame t_ns's pose per slot (#218): the previous frame's held heading and fix, then
        this frame's velocity report, then the estimate at t_ns. `heading` (mask, yaw, var) and
        `fix` (mask, x, y, z, var) are this frame's receiver, stamped t_ns: held for the next
        frame."""
        t = t_ns.to(self.device, torch.int64)
        self._heading(self.hold_h, self.hold_ht, self.hold_hyaw, self.hold_hvar)
        self._fix(self.hold_f, self.hold_ft, self.hold_fx, self.hold_fy, self.hold_fz,
                  self.hold_fvar)
        everyone = torch.ones(self.n, dtype=torch.bool, device=self.device)
        self._advance(everyone, t)
        self.u = torch.stack([v, v_lat, yaw_rate], -1).to(self.device, self.dtype)
        e = self.estimate(t)
        self.hold_h = torch.zeros_like(self.hold_h) if heading is None else heading[0].to(
            self.device, torch.bool)
        if heading is not None:
            self.hold_ht = t.clone()
            self.hold_hyaw = heading[1].to(self.device, self.dtype)
            self.hold_hvar = torch.clamp(heading[2].to(self.device, self.dtype), min=1e-10)
        self.hold_f = torch.zeros_like(self.hold_f) if fix is None else fix[0].to(
            self.device, torch.bool)
        if fix is not None:
            self.hold_ft = t.clone()
            self.hold_fx, self.hold_fy, self.hold_fz = (a.to(self.device, self.dtype)
                                                         for a in fix[1:4])
            self.hold_fvar = torch.clamp(fix[4].to(self.device, self.dtype), min=1e-8)
        return e

    def estimate(self, t):
        """The pose at t per slot, predicted from the state's time (the state is not changed)."""
        valid = self.init & (self.last_fix != NONE) & (t - self.last_fix <= self.fix_stale_ns)
        X, P = self._predicted(self.init & (self.t != NONE) & (t > self.t), t)
        return Estimate(valid, X[:, 0], X[:, 1], self.z, X[:, 2], self.u[:, 0],
                        torch.sqrt(torch.maximum(P[:, 0, 0], P[:, 1, 1])), torch.sqrt(P[:, 2, 2]),
                        self.last_fix.clone(), self.h_t.clone())

    # -- the filter --------------------------------------------------------------------------
    def _advance(self, m, t):
        """_apply's opening: predict the slots in m to t when t is later, then t := max."""
        go = m & (self.t != NONE) & (t > self.t)
        X, P = self._predicted(go & self.init, t)
        self.X, self.P = X, P
        self.t = torch.where(m & ((self.t == NONE) | (t > self.t)), t, self.t)

    def _predicted(self, m, t):
        """_predict on the slots in m (initialised, t later than theirs): X and P at t."""
        dt = torch.where(m, (t - self.t).to(self.dtype) / NS, torch.zeros_like(self.z))
        v, vl, w = self.u[:, 0], self.u[:, 1], self.u[:, 2]
        x, y, yaw = self.X[:, 0], self.X[:, 1], self.X[:, 2]
        c, sn = torch.cos(yaw), torch.sin(yaw)
        X = torch.stack([x + (v * c - vl * sn) * dt, y + (v * sn + vl * c) * dt,
                         _wrap(yaw + w * dt)], -1)
        f02, f12 = (-v * sn - vl * c) * dt, (v * c - vl * sn) * dt
        P = self.P
        r0 = P[:, 0, :] + f02[:, None] * P[:, 2, :]
        r1 = P[:, 1, :] + f12[:, None] * P[:, 2, :]
        r2 = P[:, 2, :]
        rows = torch.stack([r0, r1, r2], 1)                      # [n, 3, 3]
        P2 = torch.stack([rows[:, :, 0] + rows[:, :, 2] * f02[:, None],
                          rows[:, :, 1] + rows[:, :, 2] * f12[:, None],
                          rows[:, :, 2]], -1)
        P2 = P2.clone()
        P2[:, 0, 0] = P2[:, 0, 0] + self.q_xy * dt
        P2[:, 1, 1] = P2[:, 1, 1] + self.q_xy * dt
        P2[:, 2, 2] = P2[:, 2, 2] + self.q_yaw * dt
        X = torch.where(m[:, None], X, self.X)
        P2 = torch.where(m[:, None, None], P2, self.P)
        return X, P2

    def _heading(self, m, t, yaw_in, var):
        """A heading event on the slots in m."""
        self._advance(m, t)
        yaw = _wrap(yaw_in - self.mount_yaw)
        self.h_t = torch.where(m, t, self.h_t)
        self.h_yaw = torch.where(m, yaw, self.h_yaw)
        self.h_var = torch.where(m, var, self.h_var)
        self._update_heading(m & self.init, yaw, var)

    def _update_heading(self, m, yaw, var):
        r = _wrap(yaw - self.X[:, 2])
        P = self.P
        S = P[:, 2, 2] + var
        K = P[:, :, 2] / S[:, None]
        X = self.X + K * r[:, None]
        X = torch.stack([X[:, 0], X[:, 1], _wrap(X[:, 2])], -1)
        P2 = P - K[:, :, None] * P[:, 2, None, :]
        self.X = torch.where(m[:, None], X, self.X)
        self.P = torch.where(m[:, None, None], P2, self.P)

    def _antenna(self, X):
        c, sn = torch.cos(X[:, 2]), torch.sin(X[:, 2])
        return X[:, 0] + c * self.lx - sn * self.ly, X[:, 1] + sn * self.lx + c * self.ly

    def _start(self, m, t, ax, ay, az, yaw, var_xy, var_yaw):
        c, sn = torch.cos(yaw), torch.sin(yaw)
        X = torch.stack([ax - (c * self.lx - sn * self.ly), ay - (sn * self.lx + c * self.ly),
                         yaw], -1)
        P = torch.zeros_like(self.P)
        P[:, 0, 0], P[:, 1, 1], P[:, 2, 2] = var_xy, var_xy, var_yaw
        self.X = torch.where(m[:, None], X, self.X)
        self.P = torch.where(m[:, None, None], P, self.P)
        self.z = torch.where(m, az - self.lz, self.z)
        self.init = self.init | m
        self.tr_n = torch.where(m, torch.zeros_like(self.tr_n), self.tr_n)
        self.tr_t = torch.where(m[:, None], torch.full_like(self.tr_t, NONE), self.tr_t)
        self.last_fix = torch.where(m, t, self.last_fix)

    def _fix(self, m, t, ax, ay, az, var):
        """A fix event on the slots in m (_on_fix)."""
        self._advance(m, t)
        # a jump: the filter starts again
        px, py = self._antenna(self.X)
        jump = m & self.init & (torch.hypot(ax - px, ay - py) > self.jump_m)
        self.init = self.init & ~jump
        self.restarts = self.restarts + jump.to(torch.int64)
        self.tr_n = torch.where(jump, torch.zeros_like(self.tr_n), self.tr_n)
        self.tr_t = torch.where(jump[:, None], torch.full_like(self.tr_t, NONE), self.tr_t)
        cold = m & ~self.init
        upd = m & self.init
        # the INS start: a heading within HEADING_PAIR_NS of the fix
        ins = cold & (self.h_t != NONE) & ((t - self.h_t).abs() <= HEADING_PAIR_NS)
        # the motion start: the antenna's own track over TRACK_NS
        track = cold & ~ins
        keep = (self.tr_t != NONE) & ((t[:, None] - self.tr_t) <= TRACK_NS)
        tr_t = torch.where(track[:, None] & ~keep, torch.full_like(self.tr_t, NONE), self.tr_t)
        slot = torch.remainder(self.tr_n, self.track_len)
        onehot = torch.nn.functional.one_hot(slot, self.track_len).bool() & track[:, None]
        tr_t = torch.where(onehot, t[:, None], tr_t)
        self.tr_x = torch.where(onehot, ax[:, None], self.tr_x)
        self.tr_y = torch.where(onehot, ay[:, None], self.tr_y)
        self.tr_t = tr_t
        self.tr_n = self.tr_n + track.to(torch.int64)
        big = torch.iinfo(torch.int64).max
        first = torch.where(tr_t != NONE, tr_t, torch.full_like(tr_t, big)).argmin(1, keepdim=True)
        x0, y0 = self.tr_x.gather(1, first)[:, 0], self.tr_y.gather(1, first)[:, 0]
        dist = torch.hypot(ax - x0, ay - y0)
        moving = track & (self.u[:, 0].abs() >= self.motion_init_speed) & \
            (dist >= self.motion_init_m)
        myaw = torch.atan2(ay - y0, ax - x0)
        myaw = torch.where(self.u[:, 0] < 0, _wrap(myaw + math.pi), myaw)
        spread = torch.atan2(2 * torch.sqrt(var), dist)
        # the update, on the slots already started
        self._update_fix(upd, ax, ay, az, var, t)
        self._start(ins, t, ax, ay, az, self.h_yaw, var, self.h_var)
        self._start(moving, t, ax, ay, az, myaw, var, spread ** 2)

    def _update_fix(self, m, ax, ay, az, var, t):
        lx, ly = self.lx, self.ly
        c, sn = torch.cos(self.X[:, 2]), torch.sin(self.X[:, 2])
        px, py = self._antenna(self.X)
        one, zero = torch.ones_like(c), torch.zeros_like(c)
        H = torch.stack([torch.stack([one, zero, -sn * lx - c * ly], -1),
                         torch.stack([zero, one, c * lx - sn * ly], -1)], 1)   # [n, 2, 3]
        r0, r1 = ax - px, ay - py
        P = self.P

        def sum3(a, b):       # sum(a[k] * b[k] for k in range(3)), Python's order
            return a[..., 0] * b[..., 0] + a[..., 1] * b[..., 1] + a[..., 2] * b[..., 2]

        PH = torch.stack([torch.stack([sum3(P[:, i, :], H[:, j, :]) for j in range(2)], -1)
                          for i in range(3)], 1)                                # [n, 3, 2]
        S = [[sum3(H[:, i, :], PH[:, :, j]) + (var if i == j else 0.0) for j in range(2)]
             for i in range(2)]
        det = S[0][0] * S[1][1] - S[0][1] * S[1][0]
        Si = [[S[1][1] / det, -S[0][1] / det], [-S[1][0] / det, S[0][0] / det]]
        K = [[PH[:, i, 0] * Si[0][j] + PH[:, i, 1] * Si[1][j] for j in range(2)]
             for i in range(3)]
        X = torch.stack([self.X[:, i] + K[i][0] * r0 + K[i][1] * r1 for i in range(3)], -1)
        X = torch.stack([X[:, 0], X[:, 1], _wrap(X[:, 2])], -1)
        KH = [[K[i][0] * H[:, 0, j] + K[i][1] * H[:, 1, j] for j in range(3)] for i in range(3)]
        P2 = torch.stack([torch.stack(
            [P[:, i, j] - (KH[i][0] * P[:, 0, j] + KH[i][1] * P[:, 1, j] + KH[i][2] * P[:, 2, j])
             for j in range(3)], -1) for i in range(3)], 1)
        self.X = torch.where(m[:, None], X, self.X)
        self.P = torch.where(m[:, None, None], P2, self.P)
        self.z = torch.where(m, az - self.lz, self.z)
        self.last_fix = torch.where(m, t, self.last_fix)
