#!/usr/bin/env python3
"""A body's effective lag on CARLA through acb's command path (#171).

    scripts/carla_lag_step.py [--port 2000] [--vehicle-name hero] [--tick-period 0]
        [--steps brake,throttle] --out result.json

The command path the RL game sees: an Autoware Control on /control/command/control_cmd, acb's
pedal map and pedal lag (the spec's command_lags), then CARLA. This script owns CARLA's ticks
(synchronous, 0.05 s, 16 substeps, as the world server runs it) and publishes one Control per
tick, so nothing else may tick CARLA or publish that topic meanwhile (stop vehicle_cmd_gate,
or run acb_bridge alone: acb's acb_bridge.launch.xml with carla_physics applied).

Steps, each from a steady hold, the step on a frame boundary:
- brake: -3.0 m/s^2 at 10 m/s;
- throttle: +1.5 m/s^2 at 5 m/s.
Each is fitted on CARLA's acceleration along the heading per frame (scripts/step_fit.py): the
dead time and time constant of the whole path, frame and transport delay included.

Every record carries acb_bridge's use_sim_time (`ros2 param get`) and the real-time factor the
ticks ran at (sim seconds per wall second): acb's pedal lag advances on the node's ROS clock, so
on wall time its lag in sim time scales with that factor. `--tick-period S` paces the ticks to S
wall seconds each (0: as fast as CARLA goes), to show it.
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import carla
import rclpy
from autoware_control_msgs.msg import Control

sys.path.insert(0, str(Path(__file__).resolve().parent))
import step_fit  # noqa: E402

DT = 0.05
STEPS = {"brake": (10.0, -3.0), "throttle": (5.0, 1.5)}   # name: (speed held, request m/s^2)


def acb_use_sim_time(node_name="/acb_bridge"):
    """acb_bridge's use_sim_time as `ros2 param get` prints it ("True"/"False"), or the error."""
    p = subprocess.run(["ros2", "param", "get", node_name, "use_sim_time"],
                       capture_output=True, text=True, timeout=30)
    out = (p.stdout or p.stderr).strip()
    return out.split()[-1] if p.returncode == 0 and out else f"unknown: {out[:120]}"


class CommandPath:
    def __init__(self, world, car, node, pub, tick_period):
        self.world, self.car, self.node, self.pub = world, car, node, pub
        self.tick_period = tick_period
        self.sim = 0.0
        self.wall0 = time.monotonic()
        self.sim0 = None

    def step(self, accel, velocity):
        """Publish one Control, tick once; (sim t, speed, accel along heading)."""
        msg = Control()
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.longitudinal.acceleration = float(accel)
        msg.longitudinal.velocity = float(velocity)
        msg.longitudinal.is_defined_acceleration = True
        self.pub.publish(msg)
        rclpy.spin_once(self.node, timeout_sec=0.0)
        start = time.monotonic()
        frame = self.world.tick()
        if self.tick_period > 0:
            time.sleep(max(0.0, self.tick_period - (time.monotonic() - start)))
        ts = self.world.get_snapshot().timestamp.elapsed_seconds
        if self.sim0 is None:
            self.sim0 = ts
        self.sim = ts
        v = self.car.get_velocity()
        a, f = self.car.get_acceleration(), self.car.get_transform().get_forward_vector()
        return ts, math.hypot(v.x, v.y), a.x * f.x + a.y * f.y, frame

    def rtf(self):
        wall = time.monotonic() - self.wall0
        return (self.sim - (self.sim0 or 0.0)) / wall if wall > 0 else None


def run_step(p, name):
    v0, request = STEPS[name]
    # up to v0 at +1.5 m/s^2 (or down to it), then hold it with 0 m/s^2 for 2 s
    for _ in range(int(60 / DT)):
        _, v, _, _ = p.step(1.5 if p.car.get_velocity().length() < v0 else -1.0, v0)
        if abs(v - v0) < 0.1:
            break
    rows = []
    for _ in range(int(2.0 / DT)):
        rows.append(p.step(0.0, v0))
    t0 = rows[-1][0]
    target = 0.0 if request < 0 else 30.0
    for _ in range(int(2.0 / DT)):
        rows.append(p.step(request, target))
    f = step_fit.fit([r[0] for r in rows], [r[2] for r in rows], t0=t0)
    return {**{k: round(x, 4) for k, x in f.as_dict().items()}, "v0": v0, "request": request,
            "t0": round(t0, 4), "frames": [(round(r[0] - t0, 4), round(r[2], 4)) for r in rows]}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--vehicle-name", default="hero", help="the role_name acb_bridge drives")
    ap.add_argument("--tick-period", type=float, default=0.0,
                    help="wall seconds per tick (0: as fast as CARLA goes)")
    ap.add_argument("--steps", default="brake,throttle")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    client = carla.Client(a.host, a.port)
    client.set_timeout(30.0)
    world = client.get_world()
    car = next((v for v in world.get_actors().filter("vehicle.*")
                if v.attributes.get("role_name") == a.vehicle_name), None)
    if car is None:
        raise SystemExit(f"no vehicle with role_name {a.vehicle_name!r}: start acb_bridge first")
    rclpy.init()
    node = rclpy.create_node("carla_lag_step")
    pub = node.create_publisher(Control, "/control/command/control_cmd", 10)
    old = world.get_settings()
    s = world.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, DT
    s.substepping, s.max_substep_delta_time, s.max_substeps = True, DT / 16, 16
    world.apply_settings(s)
    result = {"blueprint": car.type_id, "use_sim_time": acb_use_sim_time(),
              "tick_period": a.tick_period, "steps": {}}
    try:
        p = CommandPath(world, car, node, pub, a.tick_period)
        for name in a.steps.split(","):
            result["steps"][name] = run_step(p, name)
        result["real_time_factor"] = round(p.rtf(), 3)
    finally:
        world.apply_settings(old)
        node.destroy_node()
        rclpy.shutdown()
    Path(a.out).write_text(json.dumps(result, indent=1))
    print(json.dumps({k: v for k, v in result.items() if k != "steps"} |
                     {n: {k: x for k, x in r.items() if k != "frames"}
                      for n, r in result["steps"].items()}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
