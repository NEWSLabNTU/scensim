"""scensim's own stateful test component (#132): a speed loop behind VESC-shaped commands, for the
batch's device-residency and held-command tests. It stands where the roboracer project's VESC
stood (that project left scensim for NEWSLabNTU/2026-roboracer-twin) and exercises the same
vectorised path, small:

- batched state, one row per car: the latched command, its age, the loop's integral, the tire
  angle, a flag for a bad command;
- a per-step update of tensors alone (`step_batch`): `xp.where`, arithmetic and bounds, no
  `any`, no index list, no Python value read from a tensor, so nothing is brought to the host;
- a host check (`check`) that BatchRun runs only at its checks, which raises what a step could
  only flag;
- a command timeout: a car whose last command is older than TIMEOUT s stops driving, as a
  VESC does, so a held command must age (BatchRun.before_physics).

It is no model of a car's drive unit; its numbers are only plausible for a 1/10-scale car."""
from sim_vehicle_ecu.signals import MOTOR_MODES

CAR = {"geometry": {"wheel_radius": 0.055, "max_steer_angle": 0.36}}
PARAMS = {"erpm_per_mps": 4614.0, "kp": 2.0, "ki": 8.0, "torque_max": 1.5,
          "servo_gain": -1.2135, "servo_offset": 0.5304, "servo_rate": 4.0}
TIMEOUT = 0.5   # s
SPEED = MOTOR_MODES.index("speed")


class SpeedLoopBatch:
    commands, truth = "vesc", ()
    array_api = ("numpy", "torch")

    def __init__(self, vehicle, params, seeds, xp=None):
        from sim_vehicle_ecu import xp as xpmod
        self.xp = xp = xp or xpmod.namespace("numpy")
        self.p = dict(PARAMS, **(params or {}))
        g = (vehicle or CAR)["geometry"]
        self.radius, self.max_steer = float(g["wheel_radius"]), float(g["max_steer_angle"])
        self.n = n = len(seeds)
        self.target = xp.zeros(n, xp.float64)       # m/s, from the last valid command's ERPM
        self.servo = xp.full(n, self.p["servo_offset"], xp.float64)
        self.age = xp.full(n, TIMEOUT + 1.0, xp.float64)   # none yet: timed out
        self.integral = xp.zeros(n, xp.float64)
        self.tire_angle = xp.zeros(n, xp.float64)
        self.torque = xp.zeros(n, xp.float64)
        self.bad = xp.zeros(n, xp.bool)

    def reset_batch(self, mask):
        xp = self.xp
        m = xp.asarray(mask, xp.bool)
        self.target = xp.where(m, 0.0, self.target)
        self.servo = xp.where(m, self.p["servo_offset"], self.servo)
        self.age = xp.where(m, TIMEOUT + 1.0, self.age)
        self.integral = xp.where(m, 0.0, self.integral)
        self.tire_angle = xp.where(m, 0.0, self.tire_angle)
        self.torque = xp.where(m, 0.0, self.torque)
        self.bad = xp.where(m, False, self.bad)

    def check(self):
        """At BatchRun's checks only: a bad command a step flagged."""
        xp = self.xp
        bad = xp.to_host(self.bad)
        if bad.any():
            raise RuntimeError(f"speed_loop: a non-finite command in car {int(bad.argmax())}")

    def step_batch(self, c, s, dt):
        xp, p = self.xp, self.p
        valid = xp.asarray(c["valid"], xp.bool)
        value = xp.asarray(c["value"], xp.float64)
        servo = xp.asarray(c["servo"], xp.float64)
        speed_mode = xp.asarray(c["motor"], xp.int64) == SPEED
        finite = xp.isfinite(value) & xp.isfinite(servo)
        self.bad = self.bad | (valid & ~finite)
        take = valid & finite & speed_mode
        self.target = xp.where(take, value / p["erpm_per_mps"], self.target)
        self.servo = xp.where(take, servo, self.servo)
        self.age = xp.where(take, xp.asarray(c["age"], xp.float64), self.age + dt)
        live = self.age <= TIMEOUT
        sv = xp.asarray(s["valid"], xp.bool)
        w = xp.asarray(s["wheel_speeds"], xp.float64)
        v = xp.where(sv, (w[:, 2] + w[:, 3]) * 0.5 * self.radius, 0.0)
        err = xp.where(live, self.target - v, 0.0)
        self.integral = xp.where(live, self.integral + err * dt, 0.0)
        t = _bound(xp, p["kp"] * err + p["ki"] * self.integral, p["torque_max"])
        self.torque = xp.where(live, t, 0.0)
        want = _bound(xp, (self.servo - p["servo_offset"]) / p["servo_gain"], self.max_steer)
        self.tire_angle = self.tire_angle + _bound(xp, want - self.tire_angle,
                                                   p["servo_rate"] * dt)
        zero = xp.zeros(self.n, xp.float64)
        half = self.torque * 0.5
        drive = xp.zeros((self.n, 4), xp.float64)
        brake = xp.zeros((self.n, 4), xp.float64)
        drive[:, 2] = drive[:, 3] = xp.where(half > 0, half, zero)
        brake[:, 2] = brake[:, 3] = xp.where(half < 0, -half, zero)
        return {"drive": drive, "brake": brake, "tire_angle": self.tire_angle}


def _bound(xp, a, lim):
    """a within [-lim, lim]."""
    return xp.minimum(xp.maximum(a, -lim), lim)


class SpeedLoop:
    batch = SpeedLoopBatch
