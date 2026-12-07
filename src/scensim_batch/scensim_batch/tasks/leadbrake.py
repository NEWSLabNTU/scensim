"""094 P4, ours: the lead car brakes ahead (CS2's family, straight, dry, day), stock's task
(WheeledLab isaaclab-3.0 bench/p4_leadbrake, fef6385) through K2's environment. The episode
is a compiled scenario (its project, env.project_dir: leadbrake.xosc, drawn per reset by
leadbrake_dist.xosc's joint model at stock's distribution), the lead SSv2's default vehicle on
the batched behaviour, braking by the storyboard at its record's onset and rate.

The road is the world here: one straight lanelet (id 1), `LANE_LENGTH` long and 3.5 m wide, on
x from 0 at y = 0, as stock's each env's +x axis; the ego starts EGO_S along it, so stock's route
of ROUTE metres ends at EGO_S + ROUTE."""
from pathlib import Path

# stock's (mdp.py), named; positions here are along lanelet 1
ROUTE = 300.0              # m, from the ego's start
LANE_HALF = 1.75           # m: the lane is 3.5 m wide
OFF_ROAD = 3.0             # m from the lane's centre
SPEED_LIMIT = 15.0         # m/s
SAFE_GAP = (2.0, 8.0)      # m: the safe stop behind a stopped lead
RANGES = {"lead_speed": (8.0, 14.0), "headway": (1.0, 3.0), "decel": (3.0, 7.0),
          "onset": (40.0, 120.0)}
# ours: the ego's start along the lanelet (leadbrake.xosc), the lanelet's length (ROUTE and the
# lead's longest stop, 14 m/s from 120 m + 3 s x 14 m/s ahead at 3 m/s^2, inside it), and the
# Model 3's box about its origin (sim_vehicle_spec's catalog entry: stock's lead's footprint)
EGO_S = 5.0
LANE_LENGTH = 400.0
FRONT, REAR = 3.812, 0.98
WIDTH = 1.9                # m: the Model 3's box's width (route_box's corner only)
BEHIND = 1000.0            # m: leadbrake.xosc's onset is a distance from (-BEHIND, 0)


def route_box(a_drive, step_s, v0_max=None):
    """Engine A's route box (issue 113): (x0, x1, half_width) m about a slot's origin, all its car
    can reach in an episode. The car's fastest is v0_max (stock's fastest start, the lead's) plus
    full drive (`a_drive`, m/s^2) over the route: v^2 = v0^2 + 2 a ROUTE. It is past its bounds
    for at most one policy step (`step_s`) before the off-road or route-done reset: that far at
    its fastest, the corner of its box (spun any way) further. Along x, from its start back by
    that much (it never reverses: the ECU row's speed is never below 0) to its route's end on."""
    v0 = RANGES["lead_speed"][1] if v0_max is None else v0_max
    v_max = (v0 * v0 + 2.0 * a_drive * ROUTE) ** 0.5
    over = v_max * step_s
    corner = (FRONT ** 2 + (WIDTH / 2) ** 2) ** 0.5
    return (EGO_S - over - corner, EGO_S + ROUTE + over + corner, OFF_ROAD + over + corner)


def project(project_dir):
    """The task's project directory (`env.project_dir`; the lead-brake project is
    2026-scensim-testing-studies' scenarios/projects/leadbrake_rl, scensim #134): its
    scenarios/leadbrake.xosc and leadbrake_dist.xosc. There is no default: unset is an error."""
    if not project_dir:
        raise ValueError("project_dir is required: pass env.project_dir=<the project's "
                         "directory> to train_rl.py")
    p = Path(project_dir).expanduser()
    if not (p / "scenarios" / "leadbrake_dist.xosc").is_file():
        raise ValueError(f"project_dir {p}: no scenarios/leadbrake_dist.xosc (the lead-brake "
                         "project's distribution)")
    return p


def straight_world():
    """The task's world: lanelet 1, straight along +x from 0, LANE_LENGTH long, 3.5 m wide, at a
    speed limit SSv2's default vehicle never reaches here (the lead cruises at its record's)."""
    from ..world_lanelet import LaneletWorld
    return LaneletWorld.from_polylines({1: [[0.0, 0.0], [LANE_LENGTH, 0.0]]}, width=2 * LANE_HALF,
                                       speed_limit=30.0)


def episode_from_record(values):
    """Stock's draws (lead_speed, headway, decel, onset) back from a record's values: the joint
    model's derived positions inverted (models/leadbrake_episode.yaml)."""
    v = float(values["lead_speed"])
    return {"lead_speed": v,
            "headway": (float(values["lead_s"]) - EGO_S - FRONT - REAR) / v,
            "decel": float(values["decel"]),
            "onset": float(values["onset_d"]) - BEHIND - EGO_S - REAR}


KEYS = ("lead_speed", "headway", "decel", "onset")      # stock's samples, its order


def record_from_episode(ep, k=0):
    """A start-pool record of one of stock's episodes (its four samples): the values the
    distribution's model derives from them (models/leadbrake_episode.yaml), the latents named,
    an id of its values. The inverse of episode_from_record."""
    import hashlib
    import json
    v, h, d, on = (float(ep[k_]) for k_ in KEYS)
    values = {"lead_speed": v, "decel": d, "ego_speed": v,
              "lead_s": EGO_S + h * v + FRONT + REAR, "onset_d": BEHIND + EGO_S + on + REAR}
    rid = hashlib.sha256(json.dumps([k, values], sort_keys=True).encode()).hexdigest()
    return {"record": k + 1, "id": rid, "values": values, "latent": {"headway": h, "onset": on},
            "derived": ["ego_speed", "lead_s", "onset_d"], "replayed": "stock evaluator",
            "stock": {x: ep[x] for x in ("success", "end_reason") if x in ep}}


def records_from_samples(path):
    """Stock's evaluator's --samples-out file (WheeledLab isaaclab-3.0 9810846: its episodes in
    env order) as start-pool records, in that order."""
    import json
    doc = json.loads(Path(path).read_text())
    if list(doc.get("keys", [])) != list(KEYS):
        raise ValueError(f"{path}: keys {doc.get('keys')}, not stock's {list(KEYS)}")
    return [record_from_episode(ep, k) for k, ep in enumerate(doc["episodes"])], doc


# --- the task, through K2's environment ---------------------------------------------------------
# Isaac Lab is imported by the environment's module; this file's constants and world serve the
# tests without it (test_leadbrake)

BRAKE_DAMPING = 6000.0     # N m s/rad: stock's, the spin joints' damping while braking
SPEC = "tesla_model3"
BODY_NAME = "carla-0.9.16"                   # the spec's body stock's car copies
BODY = f"articulation_{BODY_NAME}.yaml"      # its generated articulation file


# issue 204: the policy observes the ego through its sensors; the lead's terms are its true
# state until the batch has a sensed lead (issue 227), so the task is a debug run until then
LEAD_TRUTH = ("the leadbrake task observes the lead's true gap, closing speed and acceleration "
              "(the batch has no sensed lead yet)")
LEAD_ISSUE = 227


def observation_marks(project_dir, pose_source):
    """Issue 204: the ego's pose source (sensors, the default, or truth_debug) and the run's
    debug marks; refused unless the project's settings say purpose: debug (the lead, #227)."""
    from scensim_batch import ego_pose
    ego_pose.require_debug(project_dir, LEAD_TRUTH, LEAD_ISSUE)
    source = ego_pose.pose_source(project_dir, pose_source or None)
    return source, ["lead_truth_debug"] + (["pilot_truth_pose"] if source == "truth_debug"
                                           else [])


class SensedEgo:
    """Issue 204: the ego's observed (y, yaw, v, yaw rate) per env, through the Model 3's GNSS
    receiver (its spec's mount) and the pose filter. Before a slot's filter starts (the first
    frame of an episode) it sees y 0 and yaw 0, the lane's centre line where every episode
    starts; the speed and yaw rate are the velocity report, as the bridges give it. Each
    episode draws its own noise: a slot's receiver seed is (seed, slot, episode)."""

    def __init__(self, n, seed=0, device=None, vehicle=SPEC):
        import torch
        from scensim_batch import gnss
        from scensim_batch.ego_pose import SensedPose
        lever, mount_yaw = gnss.mount(vehicle)
        self.seed = int(seed)
        self.slot = torch.arange(n, dtype=torch.int64)
        self.episode = torch.zeros(n, dtype=torch.int64)
        self.pose = SensedPose(self._seeds(), lever=lever, mount_yaw=mount_yaw, device=device)

    def _seeds(self):
        return (self.seed << 40) + (self.slot << 20) + self.episode

    def reset(self, mask):
        import torch
        mask = mask.to("cpu", torch.bool)
        self.episode = self.episode + mask.to(torch.int64)
        self.pose.reset(mask, self._seeds())

    def __call__(self, t_ns, x, y, yaw, v, yaw_rate):
        import torch
        dev, dt = x.device, x.dtype
        f = lambda a: a.to(self.pose.gnss.device, torch.float64)   # noqa: E731
        z = torch.zeros_like(f(x))
        e = self.pose(t_ns.to(self.pose.gnss.device, torch.int64), f(x), f(y), z, f(yaw), f(v),
                      z, f(yaw_rate))
        oy = torch.where(e.valid, e.y, z).to(dev, dt)
        oyaw = torch.where(e.valid, e.yaw, z).to(dev, dt)
        return oy, oyaw, v, yaw_rate


def aib_ego():
    """aib's ego config: the Model 3 rig engine A drives (094 P4's engine A row)."""
    return Path(__file__).resolve().parents[3] / "autoware_isaac_bridge" / "src" / "aib" / \
        "config" / "ego.yaml"


def _spec_root():
    return Path(__file__).resolve().parents[3] / "sim_vehicle_spec"


def check_trigger_geometry(scenario, world):
    """243: leadbrake.xosc's onset is the lead's distance from a point BEHIND metres behind the
    lane's start, which is its s + BEHIND only while lanelet 1 runs straight along y = 0, the
    point lies on that line and the lead keeps to the centre line. Refuse anything else, loudly,
    so the trigger cannot stop being s without an error. Returns nothing; raises ValueError."""
    import xml.etree.ElementTree as ET
    pts = world.lanelets[1]["centerline"]
    if abs(float(pts[0][0])) > 1e-12 or any(abs(float(p[1])) > 1e-12 for p in pts) or \
            any(float(b[0]) <= float(a[0]) for a, b in zip(pts, pts[1:])):
        raise ValueError("leadbrake: lanelet 1 is not straight along +x from x = 0 at y = 0: "
                         "the onset condition is not the lead's s, nor x - EGO_S the ego's")
    root = ET.parse(scenario).getroot()
    for c in root.iter("DistanceCondition"):
        wp = c.find("Position/WorldPosition")
        if wp is None or abs(float(wp.get("y", "0"))) > 1e-12 or \
                float(wp.get("x", "0")) != -BEHIND:
            raise ValueError("leadbrake: the onset's WorldPosition is not on the lane's line, "
                             f"{BEHIND} m behind its start")
    for p in root.iter("Private"):
        if p.get("entityRef") == "lead":
            for lp in p.iter("LanePosition"):
                if float(lp.get("offset", "0")) != 0.0:
                    raise ValueError("leadbrake: the lead is off the lane's centre line: the "
                                     "onset condition is not its s")


G = 9.81


def ecu_scales(doc):
    """The ECU row's acceleration scales (133), from the spec's body document: full throttle asks
    the motor's peak tractive acceleration (peak torque x gear ratio / wheel radius / mass), full
    brake the tires' friction limit (friction x g), which the ECU clamps at anyway."""
    pt, geo = doc["powertrain"], doc["geometry"]
    a_drive = float(pt["motor_peak_torque"]) * float(pt["gear_ratio"]) / \
        float(geo["wheel_radius"]) / float(doc["inertia"]["mass"])
    return a_drive, float(doc["tires"]["friction"]) * G


def ecu_command(a, v, a_drive, a_brake, steer_max, dt):
    """Stock's action [N, 2] in [-1, 1]^2 (its meaning in the joints row: drive or brake, steer)
    as the `ev` component's Autoware command [N, 3]: acceleration lon x a_drive (lon >= 0) or
    lon x a_brake (lon < 0); velocity, the speed that acceleration reaches in a policy step,
    never below 0 (at rest braking: 0, the ECU's standstill hold); tire angle steer x steer_max."""
    import torch
    lon, steer = a[:, 0], a[:, 1]
    acc = torch.where(lon >= 0, lon * a_drive, lon * a_brake)
    vel = torch.clamp(v.to(acc.dtype) + acc * dt, min=0.0)
    return torch.stack([acc, vel, steer * steer_max], -1)


def ackermann(delta, wheel_base, tread):
    """Stock's (mdp.ackermann): the left and right front wheels' angles for the bicycle angle."""
    import torch
    t = torch.tan(delta)
    left = torch.atan2(wheel_base * t, wheel_base - 0.5 * tread * t)
    right = torch.atan2(wheel_base * t, wheel_base + 0.5 * tread * t)
    return torch.where(delta.abs() < 1e-9, torch.zeros_like(delta), left), \
        torch.where(delta.abs() < 1e-9, torch.zeros_like(delta), right)
