"""Sensor and actuator faults in the batch (scensim #198, docs/design/sensor-faults.md section 4;
scensim #196, docs/design/actuator-faults.md section 3).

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
not a policy's to perceive and need no declaration.

An actuator fault (#196) acts in the ECU component, as on Isaac: per (kind, target) and slot a
window (onset, end], and at each step `core.before_physics` hands the component's `step_batch`
the slots' sim_vehicle_ecu ActuatorFaults (its batch faults dict) for the step applied at
ctx.t + dt, the time it steps to, as aib's gate counts its ECU steps: the window covers
round(duration / dt) steps, the first after the tick that started the action. A step no slot's
window holds gets no dict at all (`faults=` left out), so a component that takes none runs a
scenario until its fault, which is refused by name at the start instead (`check_component`).
`affected` counts each window's steps per slot. Two windows on one wheel or field at once take
the smaller factor (seats refuses the second on an overlapping target).

The point mass engine (`pointmass.py`) sums the four wheels' drive and brake torque, so a
`brake_loss` on an axle or a wheel there acts as a loss of that share of the whole car's
braking, on no wheel in particular; the articulation and PhysX engines keep it per wheel."""
import inspect

import torch

# the ECU's own sensors (sim_vehicle_ecu: wheels FL, FR, RL, RR; the IMU): (key, column)
ECU_CHANNELS = {"ecu.wheel_speed.fl": ("wheels", 0), "ecu.wheel_speed.fr": ("wheels", 1),
                "ecu.wheel_speed.rl": ("wheels", 2), "ecu.wheel_speed.rr": ("wheels", 3),
                "ecu.imu": ("imu", None)}
# the vehicle's reports: faulted on seats (VelocityReport, SteeringReport), no policy's input
REPORTS = ("velocity", "steering")
NEVER = -1          # an onset and end no stamp is in: (-1, -1] is empty
# an actuator target's wheels (FL, FR, RL, RR columns), seats' targets (scensim_sampler.fault_line)
BRAKE_WHEELS = {"brake": (0, 1, 2, 3), "brake.front": (0, 1), "brake.rear": (2, 3),
                "brake.fl": (0,), "brake.fr": (1,), "brake.rl": (2,), "brake.rr": (3,)}


class PolicySensorError(ValueError):
    pass


def _ns(t):
    return torch.round(t * 1e9).to(torch.int64)


class SlotFaults:
    """Each faulted sensor's window per slot: onset and end [N] int64 ns; each actuator fault's,
    by (kind, target), with its value [N] and the steps it covered, `affected` [N]."""

    def __init__(self, n, sensors, actuators=(), device=None):
        self.sensors = tuple(sensors)
        self.actuators = tuple(actuators)
        self.onset = {s: torch.full((n,), NEVER, dtype=torch.int64, device=device)
                      for s in self.sensors + self.actuators}
        self.end = {s: v.clone() for s, v in self.onset.items()}
        self.value = {a: torch.full((n,), float("nan"), dtype=torch.float64, device=device)
                      for a in self.actuators}
        self.affected = {a: torch.zeros(n, dtype=torch.int64, device=device)
                         for a in self.actuators}

    def start(self, sensor, go, t, duration):
        """The fault on `sensor` from now (`t` [N], s) for `duration` [N] s, in the slots of
        `go`; a second one on the sensor replaces the first."""
        on = _ns(t)
        self.onset[sensor] = torch.where(go, on, self.onset[sensor])
        self.end[sensor] = torch.where(go, on + _ns(duration.to(t.device, t.dtype)),
                                       self.end[sensor])

    def start_actuator(self, kind, target, go, t, duration, value):
        """The actuator fault `kind` on `target` from now (`t` [N], s) for `duration` [N] s,
        with `value` [N] (None: a kind without one), in the slots of `go`; a second one on the
        same kind and target replaces the first."""
        key = (kind, target)
        self.start(key, go, t, duration)
        if value is not None:
            v = value.to(self.value[key].device, torch.float64)
            self.value[key] = torch.where(go, v, self.value[key])

    def reset(self, mask):
        for s in self.sensors + self.actuators:
            self.onset[s] = torch.where(mask, torch.full_like(self.onset[s], NEVER),
                                        self.onset[s])
            self.end[s] = torch.where(mask, torch.full_like(self.end[s], NEVER), self.end[s])
        for a in self.actuators:
            self.affected[a] = torch.where(mask, torch.zeros_like(self.affected[a]),
                                           self.affected[a])

    def actuator_faults(self, at, live=None):
        """sim_vehicle_ecu's batch faults dict for the step applied at `at` [N] (s), each
        window counting it in `affected`, or None when no slot's window holds it. `live` [N]
        bool: the slots still running; a slot whose storyboard has ended keeps its clock where
        it ended, maybe inside a window, and gets no fault and no count from then on (#254)."""
        if not self.actuators:
            return None
        ns = _ns(at)
        held = {a: (self.onset[a] < ns) & (ns <= self.end[a]) for a in self.actuators}
        if live is not None:
            held = {a: m & live for a, m in held.items()}
        if not bool(torch.stack(list(held.values())).any()):    # one host sync a step
            return None
        n, dev = ns.shape[0], ns.device
        ones = torch.ones(n, dtype=torch.float64, device=dev)
        out = {"drive_factor": ones.clone(),
               "drive_hold": torch.zeros(n, dtype=torch.bool, device=dev),
               "brake_factor": torch.ones(n, 4, dtype=torch.float64, device=dev),
               "steer_hold": torch.zeros(n, dtype=torch.bool, device=dev),
               "steer_rate_factor": ones.clone()}
        for (kind, target), m in held.items():
            self.affected[(kind, target)] = self.affected[(kind, target)] + m.to(torch.int64)
            v = self.value[(kind, target)]
            if kind == "drive_loss":
                out["drive_factor"] = torch.where(m, torch.minimum(out["drive_factor"], v),
                                                  out["drive_factor"])
            elif kind == "drive_stuck":
                out["drive_hold"] = out["drive_hold"] | m
            elif kind == "brake_loss":
                for w in BRAKE_WHEELS[target]:
                    b = out["brake_factor"][:, w]
                    out["brake_factor"][:, w] = torch.where(m, torch.minimum(b, v), b)
            elif kind == "steer_stuck":
                out["steer_hold"] = out["steer_hold"] | m
            elif kind == "steer_assist_loss":
                out["steer_rate_factor"] = torch.where(
                    m, torch.minimum(out["steer_rate_factor"], v), out["steer_rate_factor"])
            else:
                raise ValueError(f"actuator fault kind {kind!r}: the batch has drive_loss, "
                                 "drive_stuck, brake_loss, steer_stuck, steer_assist_loss")
        return out

    def ok(self, sensor, t, live=None):
        """[N] bool: a reading of `sensor` stamped `t` [N] (s) is there. `live` [N] bool: the
        slots still running; an ended slot's sensors read ok whatever its frozen clock (#254)."""
        ns = _ns(t)
        held = (self.onset[sensor] < ns) & (ns <= self.end[sensor])
        return ~(held & live) if live is not None else ~held

    def observed(self, t, live=None):
        """`obs["sensor_ok"]`: {sensor: [N] bool} for the sensors a policy may perceive."""
        return {s: self.ok(s, t, live) for s in self.sensors if s not in ECU_CHANNELS}

    def ecu(self, t, live=None):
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
            ok = self.ok(s, t, live)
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


def check_component(component, actuators):
    """Refuse, by name, a component that takes no actuator faults (no `faults` argument to its
    `step_batch`, or, for a LoopBatch, to its slots' `step`) on a run whose scenario has one."""
    if not actuators:
        return

    def takes(f):
        try:
            ps = inspect.signature(f).parameters.values()
        except (TypeError, ValueError):
            return True
        return any(p.name == "faults" or p.kind is p.VAR_KEYWORD for p in ps)
    inner = getattr(component, "components", None)
    ok = takes(component.step_batch) and (not inner or takes(inner[0].step))
    if not ok:
        name = getattr(component, "loop_of", None) or type(component).__name__
        kinds = ", ".join(f"{k} on {t}" for k, t in actuators)
        raise ValueError(f"the scenario has the actuator fault(s) {kinds}, and the component "
                         f"{name} takes no actuator faults (no faults= in its step_batch or "
                         "step; sim_vehicle_ecu's ev and ideal take them)")
