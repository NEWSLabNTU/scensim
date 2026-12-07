"""The lead tracker (scensim #227): leadbrake's lead terms from the lidar's gap over frames, as a real
stack would derive them, never from the lead's state. The user chose an alpha-beta-gamma tracker
(2026-12-07).

- **The gap.** A constant-acceleration target, state (g, g', g'') per slot, tracked by the
  filter's steady state: fixed gains, the fixed point of the Kalman filter's Riccati recursion
  for measurement noise `sigma_meas` (the lidar's: its range noise, else a floor for column
  sampling) and white jerk `sigma_jerk`. That is the alpha-beta-gamma tracker whose gains
  Kalata's tracking index gives, computed here rather than from his closed form.
- **The terms.** closing = v - lead_v = -g'; lead_a = g'' + the ego's own acceleration, which a
  steady-state constant-velocity filter takes from its sensed speed (the velocity report, #204).
- **Track life.** The first hit starts a track (g, 0, 0). A slot with no hit predicts (coasts)
  for up to `coast_s`, then drops its track. With no track the terms are the free road (133,
  2026-12-07): gap = `free_range` (the lidar's range), closing 0, lead_a 0, with no flag, which
  keeps stock's observation shape. Each slot counts its frames with no track, so a run that saw
  many shows it.

All slots at once, in torch, deterministic; no host sync in `step`.
"""
from dataclasses import dataclass

import torch


def _steady_gain(F, Q, H, r, iters=10000, tol=1e-14):
    """The steady-state Kalman gain and posterior covariance of (F, Q, H, r), by iterating the
    Riccati recursion to its fixed point (float64)."""
    n = F.shape[0]
    P = torch.eye(n, dtype=torch.float64)
    eye = torch.eye(n, dtype=torch.float64)
    for _ in range(iters):
        Pp = F @ P @ F.T + Q
        K = Pp @ H.T / (H @ Pp @ H.T + r)
        Pn = (eye - K @ H) @ Pp
        if float((Pn - P).abs().max()) < tol:
            P = Pn
            break
        P = Pn
    Pp = F @ P @ F.T + Q
    K = Pp @ H.T / (H @ Pp @ H.T + r)
    return K.flatten(), (eye - K @ H) @ Pp


@dataclass
class LeadTerms:
    gap: torch.Tensor
    closing: torch.Tensor          # v - lead_v
    lead_a: torch.Tensor
    tracked: torch.Tensor          # bool: a track (measured or coasting)
    no_track_frames: torch.Tensor  # per slot, since its reset


class LeadTracker:
    def __init__(self, n, dt, sigma_meas, sigma_jerk, free_range, coast_s=0.5,
                 sigma_speed=0.01, dtype=torch.float32, device="cpu"):
        self.n, self.dt, self.free_range, self.coast_s = int(n), float(dt), float(free_range), \
            float(coast_s)
        self.dtype, self.device = dtype, torch.device(device)
        d = self.dt
        f64 = torch.float64
        F = torch.tensor([[1, d, d * d / 2], [0, 1, d], [0, 0, 1]], dtype=f64)
        Q = float(sigma_jerk) ** 2 * torch.tensor(
            [[d ** 5 / 20, d ** 4 / 8, d ** 3 / 6], [d ** 4 / 8, d ** 3 / 3, d ** 2 / 2],
             [d ** 3 / 6, d ** 2 / 2, d]], dtype=f64)
        H = torch.tensor([[1.0, 0.0, 0.0]], dtype=f64)
        self.gain, self.covariance = _steady_gain(F, Q, H, float(sigma_meas) ** 2)
        # the ego's speed: constant velocity (v, a), white jerk
        Fv = torch.tensor([[1, d], [0, 1]], dtype=f64)
        Qv = float(sigma_jerk) ** 2 * torch.tensor([[d ** 3 / 3, d ** 2 / 2], [d ** 2 / 2, d]],
                                                   dtype=f64)
        self.speed_gain, _ = _steady_gain(Fv, Qv, torch.tensor([[1.0, 0.0]], dtype=f64),
                                          float(sigma_speed) ** 2)
        self._F = F.to(dtype=dtype, device=self.device)
        self._Fv = Fv.to(dtype=dtype, device=self.device)
        self._K = self.gain.to(dtype=dtype, device=self.device)
        self._Kv = self.speed_gain.to(dtype=dtype, device=self.device)
        self.x = torch.zeros(self.n, 3, dtype=dtype, device=self.device)
        self.xv = torch.zeros(self.n, 2, dtype=dtype, device=self.device)
        self.has = torch.zeros(self.n, dtype=torch.bool, device=self.device)
        self.has_v = torch.zeros(self.n, dtype=torch.bool, device=self.device)
        self.miss = torch.zeros(self.n, dtype=torch.int64, device=self.device)
        self.no_track = torch.zeros(self.n, dtype=torch.int64, device=self.device)
        self.max_miss = int(self.coast_s / self.dt + 1e-9)

    def reset(self, mask=None):
        m = (torch.ones(self.n, dtype=torch.bool, device=self.device) if mask is None
             else torch.as_tensor(mask, dtype=torch.bool, device=self.device))
        self.has = self.has & ~m
        self.has_v = self.has_v & ~m
        self.miss = torch.where(m, torch.zeros_like(self.miss), self.miss)
        self.no_track = torch.where(m, torch.zeros_like(self.no_track), self.no_track)
        self.x = torch.where(m[:, None], torch.zeros_like(self.x), self.x)
        self.xv = torch.where(m[:, None], torch.zeros_like(self.xv), self.xv)

    def step(self, gap, ego_v):
        """One frame: `gap` [N] the lidar's gap (inf for no hit), `ego_v` [N] the ego's sensed
        speed. Returns LeadTerms."""
        g = torch.as_tensor(gap, dtype=self.dtype, device=self.device)
        v = torch.as_tensor(ego_v, dtype=self.dtype, device=self.device)
        # the ego's speed: start, else predict and correct
        pv = self.xv @ self._Fv.T
        pv = pv + self._Kv[None, :] * (v - pv[:, 0])[:, None]
        self.xv = torch.where(self.has_v[:, None], pv,
                              torch.stack([v, torch.zeros_like(v)], -1))
        self.has_v = torch.ones_like(self.has_v)
        # the gap
        hit = torch.isfinite(g) & (g < self.free_range)
        g0 = torch.where(hit, g, torch.zeros_like(g))
        pred = self.x @ self._F.T
        corrected = pred + self._K[None, :] * (g0 - pred[:, 0])[:, None]
        start = torch.stack([g0, torch.zeros_like(g0), torch.zeros_like(g0)], -1)
        new = torch.where((hit & self.has)[:, None], corrected,
                          torch.where((hit & ~self.has)[:, None], start, pred))
        self.miss = torch.where(hit, torch.zeros_like(self.miss), self.miss + self.has.long())
        self.has = (self.has | hit) & (self.miss <= self.max_miss)
        self.x = torch.where(self.has[:, None], new, torch.zeros_like(new))
        self.no_track = self.no_track + (~self.has).long()
        free = torch.full_like(g, self.free_range)
        zero = torch.zeros_like(g)
        return LeadTerms(gap=torch.where(self.has, self.x[:, 0], free),
                         closing=torch.where(self.has, -self.x[:, 1], zero),
                         lead_a=torch.where(self.has, self.x[:, 2] + self.xv[:, 1], zero),
                         tracked=self.has.clone(), no_track_frames=self.no_track.clone())
