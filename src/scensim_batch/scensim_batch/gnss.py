"""The batch ego's GNSS receiver (issue 204): what the bridges' receiver gives, per slot.

A fix of the antenna's (gnss_link's) map position and the receiver's dual-antenna heading
(gnss_link's yaw), at the spec's gnss rate (10 Hz: the frames whose stamp is a multiple of
100 ms), each heading with its fix's stamp. The bridges' defaults: 0.02 m horizontal and 0.04 m
vertical white noise per fix, 0.2 deg on the heading, a bias of 0 m drawn once per receiver. The
velocity report is the car's own state, noise-free, as both bridges report it.

The noise is a counter-based draw, a hash of (the slot's seed, the fix's index, the component),
never a shared stream: a replay of a record draws the same noise, a slot draws the same alone
or in any batch, and it needs no state, so a reset slot simply starts at its seed again. The
fix's index is its stamp over the period, so the draw does not depend on which frames ran.
"""
import math
from dataclasses import dataclass

import torch

NS = 1_000_000_000
_M64 = (1 << 64) - 1


@dataclass
class Reading:
    fix: torch.Tensor        # bool [N]: a fix (and a heading) on this frame
    heading: torch.Tensor    # bool [N]: the same mask
    x: torch.Tensor          # the antenna's map position
    y: torch.Tensor
    z: torch.Tensor
    yaw: torch.Tensor        # gnss_link's yaw
    var_xy: torch.Tensor     # the fix's horizontal variance, as the receiver reports it
    var_yaw: torch.Tensor


def _splitmix(x):
    """splitmix64 on int64 tensors (two's complement wrap-around is the uint64 arithmetic)."""
    x = x + _signed(0x9E3779B97F4A7C15)
    x = (x ^ _lsr(x, 30)) * _signed(0xBF58476D1CE4E5B9)
    x = (x ^ _lsr(x, 27)) * _signed(0x94D049BB133111EB)
    return x ^ _lsr(x, 31)


def _signed(u):
    return u - (1 << 64) if u >= 1 << 63 else u


def _lsr(x, k):
    """A logical right shift of int64 (torch's >> is arithmetic)."""
    return (x >> k) & ((1 << (64 - k)) - 1)


def _uniform(seed, index, stream, dtype):
    """A uniform in (0, 1) per element from (seed, index, stream): 53 bits of a hash."""
    h = _splitmix(_splitmix(_splitmix(seed) ^ index) ^ stream)
    return (_lsr(h, 11).to(dtype) + 0.5) / float(1 << 53)


def _normal(seed, index, stream, dtype):
    """A standard normal from two uniforms (Box-Muller)."""
    u1 = _uniform(seed, index, 2 * stream, dtype)
    u2 = _uniform(seed, index, 2 * stream + 1, dtype)
    return torch.sqrt(-2.0 * torch.log(u1)) * torch.cos(2.0 * math.pi * u2)


class GnssModel:
    def __init__(self, seeds, lever=(0.0, 0.0, 0.0), mount_yaw=0.0, rate_hz=10.0,
                 sigma_xy=0.02, sigma_z=0.04, sigma_heading_deg=0.2, bias_m=0.0,
                 dtype=torch.float64, device=None):
        self.device = seeds.device if device is None else torch.device(device)
        self.seeds = seeds.to(self.device, torch.int64)
        self.lx, self.ly, self.lz = (float(v) for v in lever)
        self.mount_yaw = float(mount_yaw)
        self.period_ns = int(round(NS / float(rate_hz)))
        self.sigma_xy, self.sigma_z = float(sigma_xy), float(sigma_z)
        self.sigma_yaw = math.radians(float(sigma_heading_deg))
        self.dtype = dtype
        # the receiver's bias: one horizontal offset per receiver (index -1: never a fix's)
        if bias_m:
            ang = 2.0 * math.pi * _uniform(self.seeds, torch.full_like(self.seeds, -1), 7, dtype)
            self.bias = torch.stack([torch.cos(ang), torch.sin(ang)], -1) * float(bias_m)
        else:
            self.bias = torch.zeros(len(self.seeds), 2, dtype=dtype, device=self.device)

    def measure(self, t_ns, x, y, z, yaw):
        """The receiver on frame t_ns, for base_link at (x, y, z, yaw) per slot."""
        t = t_ns.to(self.device, torch.int64)
        on = torch.remainder(t, self.period_ns) == 0
        k = torch.div(t, self.period_ns, rounding_mode="floor")
        c, s = torch.cos(yaw), torch.sin(yaw)
        n = lambda stream: _normal(self.seeds, k, stream, self.dtype)   # noqa: E731
        ax = x + c * self.lx - s * self.ly + self.bias[:, 0] + self.sigma_xy * n(0)
        ay = y + s * self.lx + c * self.ly + self.bias[:, 1] + self.sigma_xy * n(1)
        az = z + self.lz + self.sigma_z * n(2)
        hyaw = yaw + self.mount_yaw + self.sigma_yaw * n(3)
        hyaw = torch.remainder(hyaw + math.pi, 2 * math.pi) - math.pi
        full = lambda v: torch.full_like(x, v)   # noqa: E731
        return Reading(on, on.clone(), ax, ay, az, hyaw, full(self.sigma_xy ** 2),
                       full(self.sigma_yaw ** 2))


def mount(vehicle):
    """base_link -> gnss_link from the vehicle's spec (sim_vehicle_spec): the lever (x, y, z)
    and the yaw, as the bridges' TF gives them."""
    from pathlib import Path

    from sim_vehicle_spec import spec as S
    p = Path(S.__file__).resolve().parents[1] / "vehicles" / f"{vehicle}.yaml"
    if not p.is_file():
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("sim_vehicle_spec")) / "vehicles" / f"{vehicle}.yaml"
    sp = S.load(p)
    g = [s for s in S.sensors(sp).values() if s.get("type") == "gnss"]
    if len(g) != 1:
        raise ValueError(f"{vehicle}: {len(g)} gnss sensors in its spec, the batch needs one")
    (tx, ty, tz), (w, qx, qy, qz) = g[0]["base_link"]
    yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return (tx, ty, tz), yaw
