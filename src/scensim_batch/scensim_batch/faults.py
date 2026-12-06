"""Sensor faults in the batch (scensim #198, docs/design/sensor-faults.md section 4).

The batch has no sensor streams: a batched policy reads the slot's observation, the world's
true geometry, so a fault masks what the policy may see. Per faulted sensor and slot a window
(onset, end] of sim time, in integer nanoseconds as seats stamps its measurements: onset the
time of the tick that started the action, end onset + duration. A reading stamped t inside it
is held back, as seats' gate holds back the measurements stamped in (onset_sim_ns,
end_sim_ns] (sim_vehicle_interfaces Fault.srv): `obs["sensor_ok"][sensor]` is False for the
observations stamped there, and an `ecu.*` fault clears the ECU's channel for its readings.

A policy declares the sensors it perceives through (`sensors`); one bound to a run whose
scenario faults an ego sensor it does not declare is refused by name (`check_policy`), or the
fault would change nothing. The reports (`velocity`, `steering`) and the ECU's channels are
not a policy's to perceive and need no declaration."""
import torch

# the ECU's own sensors (sim_vehicle_ecu: wheels FL, FR, RL, RR; the IMU): (key, column)
ECU_CHANNELS = {"ecu.wheel_speed.fl": ("wheels", 0), "ecu.wheel_speed.fr": ("wheels", 1),
                "ecu.wheel_speed.rl": ("wheels", 2), "ecu.wheel_speed.rr": ("wheels", 3),
                "ecu.imu": ("imu", None)}
# the vehicle's reports: faulted on seats (VelocityReport, SteeringReport), no policy's input
REPORTS = ("velocity", "steering")
NEVER = -1          # an onset and end no stamp is in: (-1, -1] is empty


class PolicySensorError(ValueError):
    pass


def _ns(t):
    return torch.round(t * 1e9).to(torch.int64)


class SlotFaults:
    """Each faulted sensor's window per slot: onset and end [N] int64 ns."""

    def __init__(self, n, sensors, device=None):
        self.sensors = tuple(sensors)
        self.onset = {s: torch.full((n,), NEVER, dtype=torch.int64, device=device)
                      for s in self.sensors}
        self.end = {s: v.clone() for s, v in self.onset.items()}

    def start(self, sensor, go, t, duration):
        """The fault on `sensor` from now (`t` [N], s) for `duration` [N] s, in the slots of
        `go`; a second one on the sensor replaces the first."""
        on = _ns(t)
        self.onset[sensor] = torch.where(go, on, self.onset[sensor])
        self.end[sensor] = torch.where(go, on + _ns(duration.to(t.device, t.dtype)),
                                       self.end[sensor])

    def reset(self, mask):
        for s in self.sensors:
            self.onset[s] = torch.where(mask, torch.full_like(self.onset[s], NEVER),
                                        self.onset[s])
            self.end[s] = torch.where(mask, torch.full_like(self.end[s], NEVER), self.end[s])

    def ok(self, sensor, t):
        """[N] bool: a reading of `sensor` stamped `t` [N] (s) is there."""
        ns = _ns(t)
        return ~((self.onset[sensor] < ns) & (ns <= self.end[sensor]))

    def observed(self, t):
        """`obs["sensor_ok"]`: {sensor: [N] bool} for the sensors a policy may perceive."""
        return {s: self.ok(s, t) for s in self.sensors if s not in ECU_CHANNELS}

    def ecu(self, t):
        """(valid_wheels [N, 4], valid_imu [N]) for the ECU readings stamped `t`, or None when
        the scenario faults no ECU channel."""
        ecu = [s for s in self.sensors if s in ECU_CHANNELS]
        if not ecu:
            return None
        n = t.shape[0]
        wheels = torch.ones(n, 4, dtype=torch.bool, device=t.device)
        imu = torch.ones(n, dtype=torch.bool, device=t.device)
        for s in ecu:
            key, col = ECU_CHANNELS[s]
            ok = self.ok(s, t)
            if key == "wheels":
                wheels[:, col] = wheels[:, col] & ok
            else:
                imu = imu & ok
        return wheels, imu


def check_policy(run, name, sensors):
    """Refuse, by name, a policy `name` declaring `sensors` on a run whose scenario faults an
    ego sensor it does not perceive through (the fault would change nothing)."""
    faults = getattr(run, "faults", None)
    if faults is None:
        return
    declared = tuple(sensors)
    for s in faults.sensors:
        if s in REPORTS or s in ECU_CHANNELS or s in declared:
            continue
        raise PolicySensorError(
            f"{name}: the scenario faults the ego's {s!r}, and {name} perceives through "
            f"{', '.join(declared) or 'no sensor'} only, so the fault would change nothing; "
            f"accepted without a declaration: {', '.join(REPORTS)}, "
            f"{', '.join(ECU_CHANNELS)}")
