#!/usr/bin/env python3
"""A body's step responses on CARLA, controlled directly (roadmap 051 K0 and K3; #171).

    scripts/carla_step_response.py [--port 2010] [--blueprint vehicle.tesla.model3]
        [--physics carla_physics.yaml] [--release 0.9.16|1.0]
        [--stop-from 100 --stop-from 60mph] [--launch-to 100 --launch-to 35mph] [--top-speed]
        [--drive-only] --out result.json

CARLA's own response to its own controls, with no Autoware and no acb: the braking and launch
a spec's CARLA physics is fitted to (051 K3: tire_friction_scale, engine_moi), and CARLA's
native lag, the floor under any lag the command path adds (#171's effective lag is measured
through acb's path by scripts/carla_lag_step.py, against this):

- throttle steps 0.3 / 0.6 / 1.0 from rest, 8 s each: speed at 1, 2, 4, 8 s, peak
  acceleration (0.25 s window);
- brake steps 0.3 / 0.6 / 1.0 from 10 m/s: mean deceleration, stopping distance and time;
- steering 0.05 / 0.1 / 0.15 at 5 m/s, 2 s each: steady yaw rate and the curvature it gives;
- native lag: a full brake step at 10 m/s and a full throttle step at 5 m/s, each fitted as a
  dead time plus a first-order lag on CARLA's acceleration per frame (scripts/step_fit.py);
- `drive` (#171 C1-C7), each on a lane the car keeps by steering (pure pursuit on the map's
  waypoints), speeds in km/h or with an `mph` suffix:
  - `--stop-from V`: the car is set to V along its heading, held there 2 s (the wheels spin up),
    set to V again, then braked fully to a stop: distance, time, mean and peak deceleration
    (0.25 s window);
  - `--launch-to V`: full throttle from rest, the time to V (interpolated between frames);
  - `--top-speed`: the same launch held up to 120 s, stopping once the speed has settled
    (under 0.05 m/s^2 over the last 5 s). Unsettled (the lane or the time ran out), it reports
    the highest speed reached, `settled: false`, and a drag-law extrapolation
    (a = c0 + c2 v^2 fitted on the second half) labelled `v_extrapolated`. The grade over the
    last 5 s is reported beside it, since "on the flat" is the map's.
  `--drive-only` skips the sections above.

It takes CARLA over synchronous (0.05 s, 16 substeps of 3.125 ms, as the world server runs
it), so nothing else may drive this CARLA meanwhile; it restores the settings and destroys
its car at the end. `--physics` applies a carla_physics.yaml first (K3), `--release 1.0` with
CARLA 1.0's physics fields. Restored for #171 from 051 K3's (deleted in 4325885f).
"""

import argparse
import json
import math
import sys
from pathlib import Path

import carla

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_fit  # noqa: E402

DT = 0.05
STRAIGHT_M = 160.0


def speed(v):
    return math.hypot(v.x, v.y)


def straight_spawn(world):
    """A spawn point with STRAIGHT_M of lane ahead turning less than 2 degrees."""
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
    def __init__(self, world, bp, start, physics, release="0.9.16"):
        self.world, self.start, self.release = world, start, release
        start.location.z += 0.3
        self.car = world.spawn_actor(bp, start)
        if physics:
            apply_physics(self.car, physics, release)
        self.tick(20)
        self.map = world.get_map()
        pc = self.car.get_physics_control()
        w = pc.wheels   # 0.9.x: positions in world cm; front left, front right, rear left, rear right
        self.wheel_base = math.hypot(w[0].position.x - w[2].position.x,
                                     w[0].position.y - w[2].position.y) / 100.0
        self.max_steer = w[0].max_steer_angle
        if physics:
            try:
                check_physics(self.car, physics, release)
            except SystemExit:
                self.car.destroy()
                raise

    def tick(self, n=1):
        for _ in range(n):
            self.world.tick()

    def reset(self):
        self.car.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        self.car.set_target_velocity(carla.Vector3D())
        self.car.set_target_angular_velocity(carla.Vector3D())
        self.car.set_transform(self.start)
        self.tick(40)
        self.car.apply_control(carla.VehicleControl(brake=1.0))
        self.tick(20)

    def lane_steer(self):
        """The steer that keeps the car on its lane: pure pursuit on a waypoint 8 m, or one
        second, ahead (at a fork, the branch nearest the car's heading)."""
        tf = self.car.get_transform()
        v = speed(self.car.get_velocity())
        wp = self.map.get_waypoint(tf.location)
        nxt = wp.next(max(8.0, v))
        if not nxt:
            return 0.0
        yaw = tf.rotation.yaw
        tgt = min(nxt, key=lambda w: abs((w.transform.rotation.yaw - yaw + 180) % 360 - 180))
        loc = tgt.transform.location
        return pursuit_steer(yaw, (tf.location.x, tf.location.y), (loc.x, loc.y),
                             self.wheel_base, self.max_steer)

    def run(self, control_of, seconds, keep_lane=False):
        """[(t, speed, yaw_rate_deg_s, x, y, accel_along)] while `control_of(t, v)` drives;
        accel_along: CARLA's acceleration along the car's heading, m/s^2. `keep_lane` steers
        to the lane over whatever steer the control holds."""
        out, t = [], 0.0
        while t < seconds:
            v = speed(self.car.get_velocity())
            c = control_of(t, v)
            if keep_lane:
                c.steer = self.lane_steer()
            self.car.apply_control(c)
            self.tick()
            t += DT
            tf = self.car.get_transform()
            a, f = self.car.get_acceleration(), tf.get_forward_vector()
            out.append((round(t, 3), v, self.car.get_angular_velocity().z, tf.location.x,
                        tf.location.y, a.x * f.x + a.y * f.y))
        return out


def apply_physics(car, path, release="0.9.16"):
    """sim_vehicle_spec's carla_physics.yaml (carla_physics_1.0.yaml for 1.0), applied."""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src/sim_vehicle_spec"))
    from sim_vehicle_spec import carla_physics

    doc = carla_physics.load(path)
    (carla_physics.apply_1_0 if release == "1.0" else carla_physics.apply)(car, doc)


def check_physics(car, path, release="0.9.16"):
    """After a tick: CARLA applies physics at the next one, and a read-back before it
    returns the old."""
    from sim_vehicle_spec import carla_physics

    diff = carla_physics.differences_1_0 if release == "1.0" else carla_physics.differences
    off = diff(car, carla_physics.load(path))
    if off:
        raise SystemExit(f"{path} did not take: {off}")


def at(trace, t):
    return min(trace, key=lambda r: abs(r[0] - t))[1]


def peak_accel(trace, window=0.25):
    n = max(1, int(round(window / DT)))
    return max((trace[i + n][1] - trace[i][1]) / (n * DT) for i in range(len(trace) - n))


def time_to(trace, target):
    """The time a trace first reaches `target` m/s, interpolated between frames; None if never."""
    for i, r in enumerate(trace):
        if r[1] >= target:
            if i == 0:
                return r[0]
            t0, v0 = trace[i - 1][0], trace[i - 1][1]
            return t0 + (r[0] - t0) * (target - v0) / (r[1] - v0)
    return None


def top_speed(trace, window=5.0, settle=0.05):
    """{v_max, settled, accel_tail[, v_extrapolated]} of a full-throttle trace."""
    t_end = trace[-1][0]
    tail = [r for r in trace if r[0] >= t_end - window]
    span = tail[-1][0] - tail[0][0]
    accel_tail = (tail[-1][1] - tail[0][1]) / span if span > 0 else 0.0
    out = {"v_max": round(max(r[1] for r in trace), 3), "accel_tail": round(accel_tail, 4),
           "settled": span >= window - 2 * DT and abs(accel_tail) < settle}
    if not out["settled"]:
        half = trace[len(trace) // 2:]
        pts = [(half[i][1], (half[i + 1][1] - half[i - 1][1]) / (half[i + 1][0] - half[i - 1][0]))
               for i in range(1, len(half) - 1)]
        n = len(pts)
        if n >= 3:
            xs = [v * v for v, _ in pts]
            ys = [a for _, a in pts]
            mx, my = sum(xs) / n, sum(ys) / n
            sxx = sum((x - mx) ** 2 for x in xs)
            c2 = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx > 0 else 0.0
            c0 = my - c2 * mx
            out["v_extrapolated"] = (round(math.sqrt(-c0 / c2), 3)
                                     if c2 < 0 < c0 else None)
    return out


def stop_metrics(trace, p0, v0, window=0.25):
    """A full-brake trace from speed v0 at position p0 (x, y): distance, time, mean and peak
    deceleration (the largest speed drop over `window` s)."""
    stop = next((r for r in trace if r[1] < 0.05), trace[-1])
    k = trace.index(stop) + 1
    n = max(1, int(round(window / DT)))
    seg = [(0.0, v0)] + [(r[0], r[1]) for r in trace[:k]]
    peak = max(((seg[i][1] - seg[i + n][1]) / (seg[i + n][0] - seg[i][0])
                for i in range(len(seg) - n)), default=None)
    return {"v0": round(v0, 3), "stop_time": stop[0],
            "stop_distance": round(math.hypot(stop[3] - p0[0], stop[4] - p0[1]), 3),
            "mean_decel": v0 / stop[0] if stop[0] > 0 else None,
            "peak_decel": round(peak, 3) if peak is not None else None}


def pursuit_steer(yaw_deg, pos, target, wheel_base, max_steer_deg):
    """Pure pursuit in CARLA's frame (left-handed: +y right of +x, +yaw and +steer turn right):
    the steer, -1 to 1, that puts the car on an arc through `target`."""
    dx, dy = target[0] - pos[0], target[1] - pos[1]
    ld = math.hypot(dx, dy)
    if ld < 1e-6:
        return 0.0
    alpha = (math.atan2(dy, dx) - math.radians(yaw_deg) + math.pi) % (2 * math.pi) - math.pi
    delta = math.degrees(math.atan2(2.0 * wheel_base * math.sin(alpha), ld))
    return max(-1.0, min(1.0, delta / max_steer_deg))


def throttle_steps(rig):
    out = {}
    for th in (0.3, 0.6, 1.0):
        rig.reset()
        tr = rig.run(lambda t, v: carla.VehicleControl(throttle=th), 8.0)
        out[str(th)] = {f"v_{s}s": round(at(tr, s), 3) for s in (1, 2, 4, 8)}
        out[str(th)]["peak_accel"] = round(peak_accel(tr), 3)
    return out


def brake_steps(rig):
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
        stop = next((r for r in tr if r[1] < 0.05), tr[-1])
        out[str(br)] = {
            "v0": round(v0, 3),
            "stop_time": stop[0],
            "stop_distance": round(math.hypot(stop[3] - p0.x, stop[4] - p0.y), 3),
            "mean_decel": round(v0 / stop[0], 3) if stop[0] > 0 else None,
        }
    return out


def to_speed(rig, target):
    """Full throttle to `target` m/s: [(t, v, ...)], the time it took."""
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
    rig.reset()
    tr = to_speed(rig, 100 / 3.6)
    launch = next((r[0] for r in tr if r[1] >= 100 / 3.6), None)
    v0 = speed(rig.car.get_velocity())
    p0 = rig.car.get_transform().location
    br = rig.run(lambda t, v: carla.VehicleControl(brake=1.0), 12.0)
    stop = next((r for r in br if r[1] < 0.05), br[-1])
    rig.reset()
    to_speed(rig, 25.0)
    co = rig.run(lambda t, v: carla.VehicleControl(), 3.0)
    coast = (co[0][1] - co[-1][1]) / (co[-1][0] - co[0][0])
    return {"0-100 km/h s": launch, "100-0 km/h m": round(math.hypot(stop[3] - p0.x,
                                                                     stop[4] - p0.y), 2),
            "100-0 from m/s": round(v0, 2), "coast decel at 25 m/s": round(coast, 3)}


def hold_at(v0):
    def hold(t, v):
        err = v0 - v
        return carla.VehicleControl(throttle=max(0.0, min(1.0, 0.4 * err + 0.5)),
                                    brake=max(0.0, min(1.0, -0.3 * err)) if err < -0.3 else 0.0)
    return hold


def stop_from(rig, v0):
    """C1, C4, C5: full brake from v0 m/s on a kept lane."""
    rig.reset()

    def set_speed():
        f = rig.car.get_transform().get_forward_vector()
        rig.car.set_target_velocity(carla.Vector3D(f.x * v0, f.y * v0, 0.0))

    set_speed()
    rig.run(hold_at(v0), 2.0, keep_lane=True)
    set_speed()
    rig.tick()
    p0 = rig.car.get_transform().location
    v_start = speed(rig.car.get_velocity())
    tr = rig.run(lambda t, v: carla.VehicleControl(brake=1.0), 20.0, keep_lane=True)
    out = stop_metrics(tr, (p0.x, p0.y), v_start)
    out["mean_decel"] = round(out["mean_decel"], 3) if out["mean_decel"] else None
    out["v_target"] = round(v0, 3)
    return out


def launch(rig, targets, top, max_time=120.0):
    """C2, C3, C6, C7: full throttle from rest on a kept lane: the time to each target and,
    with `top`, the top speed (until settled or max_time)."""
    rig.reset()
    goal = max(targets) if targets else 0.0
    tr, zs, t = [], [], 0.0
    while t < max_time:
        chunk = rig.run(lambda t, v: carla.VehicleControl(throttle=1.0), 1.0, keep_lane=True)
        tr += [(round(t + r[0], 3), *r[1:]) for r in chunk]
        t = tr[-1][0]
        loc = rig.car.get_transform().location
        zs.append((t, loc.x, loc.y, loc.z))
        if not top and tr[-1][1] >= goal:
            break
        if top and t >= 10.0 and top_speed(tr)["settled"]:
            break
    out = {"time_to": {f"{v:.3f} m/s": (round(time_to(tr, v), 3) if time_to(tr, v) else None)
                       for v in targets}}
    if top:
        out["top_speed"] = top_speed(tr)
        a = next((z for z in zs if z[0] >= t - 5.0), zs[0])
        run = math.hypot(zs[-1][1] - a[1], zs[-1][2] - a[2])
        out["top_speed"]["grade_last_5s"] = round((zs[-1][3] - a[3]) / run, 4) if run > 1 else None
        out["top_speed"]["seconds"] = t
    return out


def drive(rig, stops, launches, top):
    out = {"stop_from": {f"{v:.3f} m/s": stop_from(rig, v) for v in stops}}
    if launches or top:
        out["launch"] = launch(rig, launches, top)
    return out


def native_lag(rig):
    """CARLA's own response to a pedal step: full brake at 10 m/s, full throttle at 5 m/s, each
    fitted on the acceleration along the heading (step_fit). The step falls on a frame
    boundary 1 s into a steady hold."""
    out = {}
    for name, v0, pedal in (("brake", 10.0, dict(brake=1.0)), ("throttle", 5.0, dict(throttle=1.0))):
        rig.reset()
        while speed(rig.car.get_velocity()) < v0:
            rig.run(lambda t, v: carla.VehicleControl(throttle=1.0), DT)

        def hold(t, v, v0=v0):
            err = v0 - v
            return carla.VehicleControl(throttle=max(0.0, min(1.0, 0.4 * err + 0.15)),
                                        brake=max(0.0, min(1.0, -0.3 * err)) if err < -0.2 else 0.0)

        steady = rig.run(hold, 1.0)
        t0 = steady[-1][0]
        tr = rig.run(lambda t, v: carla.VehicleControl(**pedal), 1.5)
        rows = steady + [(t0 + r[0], *r[1:]) for r in tr]
        f = step_fit.fit([r[0] for r in rows], [r[5] for r in rows], t0=t0)
        out[name] = {**{k: round(v, 4) for k, v in f.as_dict().items()}, "v0": v0}
    return out


def steering(rig):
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
        tr = rig.run(lambda t, v: hold5(t, v, st), 2.0)
        tail = tr[len(tr) // 2:]
        v = sum(r[1] for r in tail) / len(tail)
        yaw = sum(r[2] for r in tail) / len(tail)  # deg/s, CARLA's (left-handed) sign
        out[str(st)] = {"speed": round(v, 3), "yaw_rate_deg_s": round(abs(yaw), 3),
                        "curvature": round(abs(math.radians(yaw)) / v, 4) if v > 0.5 else None}
    return out


def speed_arg(text):
    """A speed in km/h, or in mph with an `mph` suffix, as m/s."""
    return float(text[:-3]) * 0.44704 if text.endswith("mph") else float(text) / 3.6


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2010)
    ap.add_argument("--blueprint", default="vehicle.tesla.model3")
    ap.add_argument("--physics")
    ap.add_argument("--release", choices=("0.9.16", "1.0"), default="0.9.16",
                    help="which CARLA the physics file is for (carla_physics_1.0.yaml: 1.0)")
    ap.add_argument("--stop-from", type=speed_arg, action="append", default=[],
                    help="km/h, or e.g. 60mph: a full stop from it (repeat for more)")
    ap.add_argument("--launch-to", type=speed_arg, action="append", default=[],
                    help="km/h, or e.g. 35mph: the time to it at full throttle (repeat)")
    ap.add_argument("--top-speed", action="store_true", help="the top speed on the lane")
    ap.add_argument("--drive-only", action="store_true",
                    help="only the drive measures, not the step sections")
    ap.add_argument("--out", required=True)
    return ap.parse_args(argv)


def main():
    args = parse_args()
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
        rig = Rig(world, bp, straight_spawn(world), args.physics, args.release)
        pc = rig.car.get_physics_control()
        result = {
            "blueprint": args.blueprint,
            "physics": args.physics,
            "release": args.release,
            "mass": pc.mass,
            "wheel_base": round(rig.wheel_base, 3),
            "max_steer_angle_deg": rig.max_steer,
        }
        if not args.drive_only:
            result.update({
                "throttle": throttle_steps(rig),
                "brake": brake_steps(rig),
                "steering": steering(rig),
                "benchmarks": benchmarks(rig),
                "native_lag": native_lag(rig),
            })
        if args.stop_from or args.launch_to or args.top_speed:
            result["drive"] = drive(rig, args.stop_from, args.launch_to, args.top_speed)
    finally:
        if rig is not None:
            rig.car.destroy()
        world.apply_settings(old)
    json.dump(result, open(args.out, "w"), indent=1)
    print(json.dumps(result, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
