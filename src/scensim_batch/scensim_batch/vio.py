"""The MuSHR's sensed state (issue 226): what its RealSense D435i gives a policy, per slot.

The drift task's policy observes the car's position, roll/pitch/yaw, body velocity and body
angular rate. On the real car those came "primarily by onboard Visual-Inertial-Odometry"
(WheeledLab, arXiv 2502.07380, section 4.1), from the D435i's camera and IMU (the car's spec,
sim_vehicle_spec mushr_nano: d435i_color, d435i_imu). Here:

- the VIO: position, roll/pitch/yaw and body velocity, a sample at the camera's rate, held
  until the next;
- the gyro: the body angular rate, a sample at the IMU's rate (above the control rate, so fresh
  every step).

A sample is the truth at its frame plus white noise. The noise levels default to the stock drift
task's observation corruption (what its policy trained on). WheeledLab states no VIO error, so
there is no drift or latency yet: a measurement would add them, named in the record. A sample is
taken on the first frame of a slot and whenever floor(t / period) advances, t being the slot's
time in its episode. The noise is counter-based, as the GNSS receiver's (scensim_batch.gnss): a
hash of (the slot's seed, the sample's index, the component), so a slot draws the same alone or
in any batch, and a replay draws the same.
"""
import torch

from . import seeding
from .gnss import NS, _normal

SOURCES = ("vio", "truth_debug")
# the drift task's observation corruption (tasks/drift.py OBS_NOISE: stock's BlindObsCfg)
SIGMAS = {"pos": 0.1, "euler": 0.1, "lin_vel": 0.5, "ang_vel": 0.4}
VIO_STREAM, GYRO_STREAM = 1000, 2000     # the components' stream ids (the GNSS uses 0-3)
STATE_STREAM = 0x76696F20                # "vio ": the slots' keys (scensim_batch.seeding)
STATE_TRUTH = "the drift task observes the car's true state (state_source truth_debug)"
STATE_ISSUE = 226


def rates(vehicle="mushr_nano"):
    """(the VIO's rate, the gyro's rate), Hz: the D435i's camera and IMU in the car's spec."""
    from pathlib import Path

    from sim_vehicle_spec import spec as S
    p = Path(S.__file__).resolve().parents[1] / "vehicles" / f"{vehicle}.yaml"
    s = S.sensors(S.load(p))
    return float(s["d435i_color"]["rate_hz"]), float(s["d435i_imu"]["rate_hz"])


def observation_marks(project, state_source=None):
    """(the source, the run's debug marks): `vio` by default; `truth_debug` only in a project
    whose settings say purpose: debug, marked `ego_state_truth_debug`."""
    from scensim_batch import ego_pose
    source = state_source or "vio"
    if source not in SOURCES:
        raise ValueError(f"state_source {source!r}: one of {', '.join(SOURCES)}")
    if source == "vio":
        return source, []
    ego_pose.require_debug(project, STATE_TRUTH, STATE_ISSUE)
    return source, ["ego_state_truth_debug"]


class HeldSensor:
    """D components per slot, sampled at `rate_hz` and held; `sigmas` [D] their noise."""

    def __init__(self, seeds, rate_hz, sigmas, stream, dtype=torch.float64, device=None):
        self.device = seeds.device if device is None else torch.device(device)
        self.seeds = seeds.to(self.device, torch.int64)
        self.n = len(self.seeds)
        self.period_ns = int(round(NS / float(rate_hz)))
        self.sigmas = [float(s) for s in sigmas]
        self.stream = int(stream)
        self.dtype = dtype
        self.last = torch.full((self.n,), -1, dtype=torch.int64, device=self.device)
        self.held = torch.zeros(self.n, len(self.sigmas), dtype=dtype, device=self.device)

    def reset(self, mask, seeds=None):
        """The masked slots start over (their next frame samples); `seeds`: their new seeds."""
        mask = mask.to(self.device, torch.bool)
        self.last = torch.where(mask, torch.full_like(self.last, -1), self.last)
        if seeds is not None:
            self.seeds = torch.where(mask, seeds.to(self.device, torch.int64), self.seeds)

    def measure(self, t_ns, truth):
        """The held reading [N, D] on frame `t_ns` [N] (each slot's time in its episode)."""
        t = t_ns.to(self.device, torch.int64)
        k = torch.div(t, self.period_ns, rounding_mode="floor")
        new = k != self.last
        x = truth.to(self.device, self.dtype)
        cols = [x[:, j] + (s * _normal(self.seeds, k, self.stream + j, self.dtype) if s else 0.0)
                for j, s in enumerate(self.sigmas)]
        sample = torch.stack(cols, -1)
        self.held = torch.where(new[:, None], sample, self.held)
        self.last = torch.where(new, k, self.last)
        return self.held


class SensedState:
    """The drift task's observation terms (pos, euler, lin_vel, ang_vel) through the D435i, per
    env: the VIO for the first three, the gyro for the last. Each episode draws its own noise: a
    slot's key is (seed, slot, episode), fold-v1 (scensim_batch.seeding, issue 227), as the Model
    3's GNSS (tasks/leadbrake.SensedEgo)."""

    def __init__(self, n, seed=0, sigmas=None, vehicle="mushr_nano", device=None):
        s = dict(SIGMAS if sigmas is None else sigmas)
        vio_hz, gyro_hz = rates(vehicle)
        self.seed = seeding.check_seed(seed)
        self.slot = torch.arange(n, dtype=torch.int64)
        self.episode = torch.zeros(n, dtype=torch.int64)
        seeds = self._seeds()
        self.vio = HeldSensor(seeds, vio_hz, [s["pos"]] * 3 + [s["euler"]] * 3
                              + [s["lin_vel"]] * 3, VIO_STREAM, device=device)
        self.gyro = HeldSensor(seeds, gyro_hz, [s["ang_vel"]] * 3, GYRO_STREAM, device=device)

    def _seeds(self):
        return seeding.slot_key(self.seed, self.slot, self.episode, STATE_STREAM)

    def reset(self, mask):
        mask = mask.to("cpu", torch.bool)
        self.episode = self.episode + mask.to(torch.int64)
        seeds = self._seeds()
        self.vio.reset(mask, seeds)
        self.gyro.reset(mask, seeds)

    def __call__(self, t_ns, pos, euler, lin_vel, ang_vel):
        """The observed (pos, euler, lin_vel, ang_vel) [N, 3] each, in the inputs' dtype and
        device, on frame `t_ns` [N]."""
        dev, dt = pos.device, pos.dtype
        v = self.vio.measure(t_ns, torch.cat([pos, euler, lin_vel], -1).to(torch.float64))
        g = self.gyro.measure(t_ns, ang_vel.to(torch.float64))
        out = v.to(dev, dt)
        return out[:, 0:3], out[:, 3:6], out[:, 6:9], g.to(dev, dt)

