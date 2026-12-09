#!/usr/bin/env python3
"""A car's step responses on CARLA, controlled directly (roadmap 051 K0 and K3; issue 171).

    scripts/carla_step_response.py [--host localhost] [--port 2000]
        [--blueprint vehicle.tesla.model3] [--physics carla_physics.yaml] --out result.json

What the car does on CARLA's own controls, with no Autoware and no vehicle bridge. K3 used it
for CARLA before and after the spec's physics; issue 171 uses it for the bodies it measures
(the Model 3, `vehicle.nissan.micra`, `vehicle.carlamotors.european_hgv`), checked against
their specs' published values:

- throttle steps 0.3 / 0.6 / 1.0 from rest, 8 s each: speed at 1, 2, 4, 8 s, peak
  acceleration (0.25 s window);
- brake steps 0.3 / 0.6 / 1.0 from 10 m/s: mean deceleration, stopping distance and time;
- steering 0.05 / 0.1 / 0.15 at 5 m/s, 2 s each: steady yaw rate and the curvature it gives.

It takes CARLA over synchronous (0.05 s, 16 substeps of 3.125 ms, as the world server runs
it), so nothing else may drive this CARLA meanwhile; it restores the settings and destroys
its car at the end. `--physics` applies a carla_physics.yaml first (a 0.9.16 file, or a
`carla: "1.0"` one with a CARLA 1.0 client), and is refused for another blueprint than the
file's `blueprint`.

What it cannot measure is command lag. CARLA's vehicle has none: the spec's `command_lags`
are applied by acb_bridge on its command path (`pedal_lag.rs`), not here, so a lag read off
CARLA would only return the spec's own values (issue 171; the user's ruling, 2026-12-10).

`carla` is imported only where a server is spoken to, so the reductions are testable without
it (scripts/test_carla_step_response.py).
"""

import argparse
import json
import math
import sys
from pathlib import Path

DT = 0.05
STRAIGHT_M = 160.0


def speed(v):
    return math.hypot(v.x, v.y)


def straight_spawn(world):
    """A spawn point with STRAIGHT_M of lane ahead turning less than 2 degrees, no fork."""
    m = world.get_map()
    for sp in m.get_spawn_points():
        wp = m.get_waypoint(sp.location)
        yaw0, ok, run = wp.transform.rotation.yaw, True, 0.0
        while run < STRAIGHT_M:
            nxt = wp.next(5.0)
            if len(nxt) != 1:
                ok = False
                break
            wp = nxt[0]
            run += 5.0
            if abs((wp.transform.rotation.yaw - yaw0 + 180) % 360 - 180) > 2.0:
                ok = False
                break
        if ok:
            return sp
    raise SystemExit("no straight spawn point")


class Rig:
    def __init__(self, world, bp, start, physics):
        self.world, self.start = world, start
        start.location.z += 0.3
        self.car = world.spawn_actor(bp, start)
        if physics:
            apply_physics(self.car, physics)
        self.tick(20)
        if physics:
            try:
                check_physics(self.car, physics)
            except SystemExit:
                self.car.destroy()
                raise

    def tick(self, n=1):
        for _ in range(n):
            self.world.tick()

    def reset(self):
        import carla
        self.car.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        self.car.set_target_velocity(carla.Vector3D())
        self.car.set_target_angular_velocity(carla.Vector3D())
        self.car.set_transform(self.start)
        self.tick(40)
        self.car.apply_control(carla.VehicleControl(brake=1.0))
        self.tick(20)

    def run(self, control_of, seconds):
        """[(t, speed, yaw_rate_deg_s, x, y)] while `control_of(t, v)` drives."""
        out, t = [], 0.0
        while t < seconds:
            v = speed(self.car.get_velocity())
            self.car.apply_control(control_of(t, v))
            self.tick()
            t += DT
            tf = self.car.get_transform()
            out.append((round(t, 3), v, self.car.get_angular_velocity().z, tf.location.x,
                        tf.location.y))
        return out


SPEC_SRC = Path(__file__).resolve().parent.parent / "src" / "sim_vehicle_spec"


def carla_physics_module():
    if str(SPEC_SRC) not in sys.path:
        sys.path.insert(0, str(SPEC_SRC))
    from sim_vehicle_spec import carla_physics
    return carla_physics


def check_blueprint(doc, blueprint):
    """A carla_physics.yaml names the body it is for (`blueprint`): refused on another."""
    if doc.get("blueprint") != blueprint:
        raise SystemExit(f"the physics file is for {doc.get('blueprint')}, the run is on "
                         f"{blueprint}: pass --blueprint {doc.get('blueprint')}, or that body's "
                         "own carla_physics.yaml")


def apply_physics(car, path):
    """sim_vehicle_spec's carla_physics.yaml, applied (read back after a tick)."""
    carla_physics = carla_physics_module()
    carla_physics.apply(car, carla_physics.load(path))


def check_physics(car, path):
    """After a tick: CARLA applies physics at the next one, and a read-back before it
    returns the old."""
    carla_physics = carla_physics_module()
    off = carla_physics.differences(car, carla_physics.load(path))
    if off:
        raise SystemExit(f"{path} did not take: {off}")


def at(trace, t):
    return min(trace, key=lambda r: abs(r[0] - t))[1]


def peak_accel(trace, window=0.25):
    n = max(1, int(round(window / DT)))
    return max((trace[i + n][1] - trace[i][1]) / (n * DT) for i in range(len(trace) - n))


def stop_summary(trace, p0, v0):
    """A brake step's trace from speed `v0` at (x, y) `p0`: when and where it stopped (the first
    sample under 0.05 m/s, else the last, `stopped` false) and its mean deceleration."""
    stop = next((r for r in trace if r[1] < 0.05), None)
    stopped = stop is not None
    stop = stop or trace[-1]
    return {"v0": round(v0, 3), "stopped": stopped, "stop_time": stop[0],
            "stop_distance": round(math.hypot(stop[3] - p0[0], stop[4] - p0[1]), 3),
            "mean_decel": round(v0 / stop[0], 3) if stopped and stop[0] > 0 else None}


def coast_decel(trace):
    """The mean deceleration over a coasting trace, m/s^2."""
    return (trace[0][1] - trace[-1][1]) / (trace[-1][0] - trace[0][0])


def steady_turn(trace):
    """A steering step's second half: mean speed, yaw rate (deg/s, either sign: CARLA's is
    left-handed) and the curvature they give."""
    tail = trace[len(trace) // 2:]
    v = sum(r[1] for r in tail) / len(tail)
    yaw = sum(r[2] for r in tail) / len(tail)
    return {"speed": round(v, 3), "yaw_rate_deg_s": round(abs(yaw), 3),
            "curvature": round(abs(math.radians(yaw)) / v, 4) if v > 0.5 else None}


def throttle_steps(rig):
    import carla
    out = {}
    for th in (0.3, 0.6, 1.0):
        rig.reset()
        tr = rig.run(lambda t, v: carla.VehicleControl(throttle=th), 8.0)
        out[str(th)] = {f"v_{s}s": round(at(tr, s), 3) for s in (1, 2, 4, 8)}
        out[str(th)]["peak_accel"] = round(peak_accel(tr), 3)
    return out


def brake_steps(rig):
    import carla
    out = {}
    for br in (0.3, 0.6, 1.0):
        rig.reset()
        rig.run(lambda t, v: carla.VehicleControl(throttle=1.0), 0.0)
        tr = []
        # Up to 10 m/s, then the brake step until standing.
        while True:
            tr = rig.run(lambda t, v: carla.VehicleControl(throttle=1.0), DT)
            if tr[-1][1] >= 10.0:
                break
        v0 = speed(rig.car.get_velocity())
        p0 = rig.car.get_transform().location
        tr = rig.run(lambda t, v: carla.VehicleControl(brake=br), 15.0)
        out[str(br)] = stop_summary(tr, (p0.x, p0.y), v0)
    return out


def to_speed(rig, target):
    """Full throttle to `target` m/s: [(t, v, ...)], the time it took."""
    import carla
    tr, t = [], 0.0
    while t < 30.0:
        (row,) = rig.run(lambda t, v: carla.VehicleControl(throttle=1.0), DT)
        t += DT
        tr.append((round(t, 3), *row[1:]))
        if row[1] >= target:
            break
    return tr


def benchmarks(rig):
    """What aib's Isaac steptest measures on the same car: 0-100 km/h, 100-0 km/h at full
    brake, the coasting deceleration at about 90 km/h."""
    import carla
    rig.reset()
    tr = to_speed(rig, 100 / 3.6)
    launch = next((r[0] for r in tr if r[1] >= 100 / 3.6), None)
    v0 = speed(rig.car.get_velocity())
    p0 = rig.car.get_transform().location
    stop = stop_summary(rig.run(lambda t, v: carla.VehicleControl(brake=1.0), 12.0),
                        (p0.x, p0.y), v0)
    rig.reset()
    to_speed(rig, 25.0)
    coast = coast_decel(rig.run(lambda t, v: carla.VehicleControl(), 3.0))
    return {"0-100 km/h s": launch, "100-0 km/h m": round(stop["stop_distance"], 2),
            "100-0 stopped": stop["stopped"], "100-0 from m/s": round(v0, 2),
            "coast decel at 25 m/s": round(coast, 3)}


def steering(rig):
    import carla
    out = {}
    for st in (0.05, 0.1, 0.15):
        rig.reset()

        def hold5(t, v, steer=0.0):
            # 5 m/s either way: throttle below, brake above (any car's coasting drag)
            err = 5.0 - v
            th = max(0.0, min(1.0, 0.4 * err + 0.15)) if err > -0.1 else 0.0
            br = max(0.0, min(1.0, -0.3 * err)) if err < -0.2 else 0.0
            return carla.VehicleControl(throttle=th, brake=br, steer=steer)

        rig.run(hold5, 4.0)
        out[str(st)] = steady_turn(rig.run(lambda t, v: hold5(t, v, st), 2.0))
    return out


def parser():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--blueprint", default="vehicle.tesla.model3")
    ap.add_argument("--physics")
    ap.add_argument("--out", required=True)
    return ap


def main():
    args = parser().parse_args()
    if args.physics:
        check_blueprint(carla_physics_module().load(args.physics), args.blueprint)
    import carla
    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    old = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, DT
    s.substepping, s.max_substep_delta_time, s.max_substeps = True, 0.003125, 16
    world.apply_settings(s)
    rig = None
    try:
        bp = world.get_blueprint_library().find(args.blueprint)
        bp.set_attribute("role_name", "step_response")
        rig = Rig(world, bp, straight_spawn(world), args.physics)
        pc = rig.car.get_physics_control()
        result = {
            "blueprint": args.blueprint,
            "physics": args.physics,
            "mass": pc.mass,
            "throttle": throttle_steps(rig),
            "brake": brake_steps(rig),
            "steering": steering(rig),
            "benchmarks": benchmarks(rig),
        }
    finally:
        if rig is not None:
            rig.car.destroy()
        world.apply_settings(old)
    with open(args.out, "w") as f:
        json.dump(result, f, indent=1)
    print(json.dumps(result, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
