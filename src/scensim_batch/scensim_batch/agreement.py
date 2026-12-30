"""K2.4's agreement between a seats run and a batch replay of it (roadmap 092; batch-executor.md
section 8): no simulator here, only the two runs' records.

The seats side is the run directory: its truth (gap trace: each entity's pose per SSv2 frame,
`npc_logic_started`), its storyboard log (`context.jsonl`: each element's state changes at
SSv2's time) and the replay pilot's log (`replay_pilot.jsonl`: the world frame each command
went out on). The batch side is what the runner records per batch step k: every entity's
pose, the storyboard elements' states and the outcome.

Frames are paired on scenario time: seats frame S + k (S, the frames before startNpcLogic,
`scensim.truth.start_frames`) is batch step k, both at scenario time k dt. The ego's commands
start on seats at world frame f0 (the replay pilot's first command); that frame's trace line
less S is the steps the batch ego holds before its command 0 (`hold_steps`), paired by time
(the line whose `sim_time_ns` is f0's clock), not by frame number (243).

    table = agreement.compare(seats, batch)     # per entity: max and RMS position error,
                                                # per element: first-running and complete
                                                # steps on each side; the two outcomes
"""
import json
import math
from pathlib import Path

RUNNING, COMPLETE = "runningState", "completeState"


# --- the seats side ----------------------------------------------------------------------------

def replay_log(path):
    """The replay pilot's frame lines (after its last reset)."""
    rows = []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        o = json.loads(line)
        if o.get("reset"):
            rows = []
        elif "frame" in o:          # not a speed_limit line
            rows.append(o)
    return rows


def first_command(rows):
    """The replay log line of command 0, or None when the pilot never started."""
    return next((r for r in rows if r.get("k") == 0), None)


def hold_steps(trace, start_frames, command0):
    """Batch steps the ego holds before command 0: the trace line at command 0's clock, as a
    count of lines from the first, less S. None when no line has that clock."""
    frames = sorted(trace.frames, key=lambda f: f.frame)
    ns = command0["clock_ns"]
    for f in frames:
        if f.sim_time_ns is not None and f.sim_time_ns == ns:
            return (f.frame - frames[0].frame) - start_frames
    return None


def seats_poses(trace, start_frames, steps, entities, pose="ssv2", shift=None):
    """{entity: [(x, y, yaw) | None] for k in 0..steps-1}: seats frame S + k's poses. `pose`
    {entity: "ssv2" | "sim"}, or one for all: SSv2's pose (what it drives) or the simulator's
    (what physics did: the ego's), the latter as the entity's, the truth's `origin_offset`
    taken off (issue 130), so it compares with the batch's entity poses. `shift` {entity:
    frames}: that entity's pose from frame S + k + shift (092 K10: a commanded walker moves a
    frame after the truth its model read)."""
    gg = _gap_geometry()
    frames = sorted(trace.frames, key=lambda f: f.frame)
    first = frames[0].frame
    by = {f.frame: f for f in frames}
    out = {e: [] for e in entities}
    shift = shift or {}
    for k in range(steps):
        for e in entities:
            f = by.get(first + start_frames + k + shift.get(e, 0))
            which = pose.get(e, "ssv2") if isinstance(pose, dict) else pose
            st = None if f is None else f.entities.get(e)
            p = None if st is None else (st.sim_pose if which == "sim" else st.ssv2)
            if p is not None and which == "sim":
                o = trace.entities[e].origin_offset
                p = gg.entity_pose_from_actor(gg.Pose2D(p.x, p.y, p.yaw), o.x, o.y, o.yaw)
            out[e].append(None if p is None else (p.x, p.y, p.yaw))
    return out


def ego_states(trace, start_frames, steps, ego):
    """The seats ego at frames S + k, k in 0..steps-1, for TruthPlayback (092 K10): the
    entity's pose (the simulator's body pose with the truth's `origin_offset` taken back off,
    as scensim.truth.boxes does; issue 130) and its map-frame velocity (the truth's body
    velocity less the yaw rate times the offset), as the seats attachment reads them. A frame
    without the ego holds the last state."""
    gg = _gap_geometry()
    o = trace.entities[ego].origin_offset
    frames = sorted(trace.frames, key=lambda f: f.frame)
    first = frames[0].frame
    by = {f.frame: f for f in frames}
    out, last = [], None
    for k in range(steps):
        f = by.get(first + start_frames + k)
        st = None if f is None else f.entities.get(ego)
        if st is not None:
            p = gg.entity_pose_from_actor(gg.Pose2D(st.sim_pose.x, st.sim_pose.y,
                                                    st.sim_pose.yaw), o.x, o.y, o.yaw)
            # the entity origin's velocity: the body's less w x r (r body from entity)
            wz = st.angular_velocity[2]
            rx, ry = st.sim_pose.x - p.x, st.sim_pose.y - p.y
            last = {"x": p.x, "y": p.y, "yaw": p.yaw,
                    "vx_map": st.velocity[0] + wz * ry, "vy_map": st.velocity[1] - wz * rx}
        if last is None:
            raise ValueError(f"the truth has no {ego!r} at frame {first + start_frames + k}")
        out.append(dict(last))
    return out


def run_record(run_dir):
    """The record a seats run's attachment built its models from (scensim.behaviour.seats's
    record_of): the run's sample.json, else its seed and parameters from result.json."""
    run_dir = Path(run_dir)
    p = run_dir / "sample.json"
    sc = {}
    if (run_dir / "result.json").exists():
        sc = json.loads((run_dir / "result.json").read_text()).get("scenario") or {}
    if p.is_file():
        rec = json.loads(p.read_text())
    else:
        seed = sc.get("seed")
        rec = {"seeds": {"scenario": int(seed if seed is not None else 0)}}
    rec.setdefault("values", {}).update(sc.get("parameters") or {})
    return rec


def seats_decisions(path, start_frames, first_frame):
    """{entity: [(step, event)]} from the seats attachment's decisions.jsonl (092 K12 D6): a
    decision written for truth frame f is batch step f - first - S, the step whose ego it read."""
    out = {}
    p = Path(path)
    if not p.exists():
        return out
    for line in p.read_text().splitlines():
        if line.strip():
            o = json.loads(line)
            out.setdefault(o["entity"], []).append(
                (o["frame"] - first_frame - start_frames, o["event"]))
    return out


# #74 (the user's ruling, 2026-12-05): CARLA's realized speed departs from a model's commanded
# speed while it brakes (#94, a measured limitation), and the batch's does not, so an event a
# model decides by a speed threshold can fall a step apart on the two sides. Such an event is
# accepted one step apart only when the entity's speeds agree within EVENT_SPEED_TOL at both
# steps. The value comes from the speed gap at the steps it is checked at: platoon_town01-init204's
# follower `stopped` (seats 291, batch 292), 20 r3 records on newslab-server243 (2026-12-04), gap
# 0.0058 and 0.0054 m/s (AFTER, at the seats and batch steps) and 0.0049 and 0.0046 (BEFORE),
# the same in every run. The gap while braking peaks at 0.027 m/s, but it is not checked there.
EVENT_SPEED_TOL = 0.01      # m/s
THRESHOLD_EVENTS = {"stopped"}
# a model entity's largest pose error for the row to agree (#74's Expected: 0.05 m); the ego
# and the played-back entities are not held to it
MODEL_POSE_TOL = 0.05       # m


def seats_speeds(trace, start_frames, steps, entities):
    """{entity: [speed | None for k in 0..steps-1]}: the planar speed in seats frame S + k, from
    the truth's velocity, None where the frame, the entity or its velocity is missing."""
    frames = sorted(trace.frames, key=lambda f: f.frame)
    first = frames[0].frame if frames else 0
    by = {f.frame: f for f in frames}
    out = {e: [] for e in entities}
    for k in range(steps):
        f = by.get(first + start_frames + k)
        for e in entities:
            st = None if f is None else f.entities.get(e)
            v = None if st is None else getattr(st, "velocity", None)
            out[e].append(None if v is None else math.hypot(v[0], v[1]))
    return out


def _speed(speeds, k):
    return speeds[k] if speeds is not None and 0 <= k < len(speeds) else None


def _slack(event, ks, kb, vs, vb):
    """The step slack for one event pair, or None when it is not allowed."""
    if event not in THRESHOLD_EVENTS or abs(ks - kb) != 1:
        return None
    gaps = []
    for k in (ks, kb):
        a, b = _speed(vs, k), _speed(vb, k)
        if a is None or b is None:
            return None
        gaps.append(abs(a - b))
    if max(gaps) > EVENT_SPEED_TOL:
        return None
    return {"event": event, "seats": ks, "batch": kb, "speed_gap": round(max(gaps), 4)}


def decisions_agree(seats, batch, seats_speeds=None, batch_speeds=None):
    """{entity: {seats, batch, agree, event_speed_tol, step_slack}} per model entity: the same
    events in the same order at the same steps, but for a threshold event one step apart with
    the entity's speeds within EVENT_SPEED_TOL at both steps (#74), each such pair named in
    step_slack. Without speeds no slack is taken."""
    out = {}
    for e in sorted(set(seats) | set(batch)):
        s, b = seats.get(e, []), batch.get(e, [])
        vs = (seats_speeds or {}).get(e)
        vb = (batch_speeds or {}).get(e)
        slack, agree = [], len(s) == len(b)
        if agree:
            for (ks, es), (kb, eb) in zip(s, b):
                if es != eb:
                    agree = False
                elif ks != kb:
                    sl = _slack(es, ks, kb, vs, vb)
                    if sl is None:
                        agree = False
                    else:
                        slack.append(sl)
        out[e] = {"seats": s, "batch": b, "agree": agree,
                  "event_speed_tol": EVENT_SPEED_TOL, "step_slack": slack if agree else []}
    return out


def taken_commands(trace, start_frames, steps, ego):
    """[TakenCommand | None for k in 0..steps-1]: the command the seats ego ran in the step
    that ended at frame S + k (the truth's `command`, 092 K2.4); None where the frame has none
    (no command yet, or a world server that does not report it)."""
    frames = sorted(trace.frames, key=lambda f: f.frame)
    first = frames[0].frame
    by = {f.frame: f for f in frames}
    out = []
    for k in range(steps):
        f = by.get(first + start_frames + k)
        st = None if f is None else f.entities.get(ego)
        out.append(None if st is None else getattr(st, "command", None))
    return out


def taken_before(trace, start_frames, ego):
    """[TakenCommand | None]: what the seats ego ran in the steps up to scenario time 0, the
    trace's lines 0..S (the frames before startNpcLogic and the one it began on): a batch
    pre-roll of the ego (BatchRun.reset's `preroll`), so it starts the scenario as seats did,
    its brake held by the pilot's hold or already pulling (092 K2.4)."""
    frames = sorted(trace.frames, key=lambda f: f.frame)[:start_frames + 1]
    return [None if f.entities.get(ego) is None else getattr(f.entities[ego], "command", None)
            for f in frames]


def delivery(trace, ego, step_time):
    """How the seats ego's commands reached its vehicle, over the frames that ran one:
    `delay` {frames: count}, the frames between the frame a command answered (its stamp) and
    the step it ran in, less one (0: the next step, as the batch has it); `superseded`, the
    commands that arrived with a later one and never ran (arrived above 1); `repeated`, the
    frames that ran an older command again (arrived 0)."""
    step_ns = round(step_time * 1e9)
    delay, superseded, repeated, frames = {}, 0, 0, 0
    prev_ns = None
    last_ns = None       # the previous frame's sim_time_ns: the step's start (243)
    for f in sorted(trace.frames, key=lambda f: f.frame):
        st = f.entities.get(ego)
        c = None if st is None else getattr(st, "command", None)
        start_ns, last_ns = last_ns, f.sim_time_ns
        if c is None or f.sim_time_ns is None or start_ns is None:
            continue
        frames += 1
        d = round((start_ns - c.stamp_ns) / step_ns)
        if d < 0:
            raise ValueError(
                f"frame {f.frame}: the command it ran is stamped {c.stamp_ns}, after its step "
                f"began ({start_ns}): the sender's clock is not the truth's sim_time_ns (a run "
                "on another clock_source?), so no delay can be read")
        delay[d] = delay.get(d, 0) + 1
        superseded += max(c.arrived - 1, 0)
        repeated += c.arrived == 0 and c.stamp_ns == prev_ns
        prev_ns = c.stamp_ns
    return {"frames": frames, "delay": dict(sorted(delay.items())),
            "superseded": superseded, "repeated": int(repeated)}


def context_steps(path, step_time):
    """{element path: {state: the first step k (at scenario time k dt) it entered}} from the
    storyboard log's state changes. Its `sim` is the time of the context SSv2 published, after
    the frame's update (evaluate at T, update to T + dt, publish: the interpreter's
    evaluate_storyboard), so the evaluation that made a change was a step before. Except an
    exit's: exitSuccess and exitFailure throw in the evaluate, and the handler publishes before
    any update, at the evaluation's own time (243). That is the log's last time, with an action
    starting in it."""
    rows = []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        o = json.loads(line)
        if o.get("ev") != "state" or o.get("sim") is None:
            continue
        rows.append(o)
    last = max((float(o["sim"]) for o in rows), default=None)
    exit_tick = any(float(o["sim"]) == last and o["element"].count("/") >= 5
                    and o["to"] in ("startTransition", RUNNING) for o in rows)
    out = {}
    for o in rows:
        at_exit = exit_tick and float(o["sim"]) == last
        k = round(float(o["sim"]) / step_time) - (0 if at_exit else 1)
        out.setdefault(o["element"], {}).setdefault(o["to"], k)
    return out


# --- the batch side ----------------------------------------------------------------------------

def element_paths(storyboard):
    """{path: node} of the batch storyboard's elements, as the storyboard log names them
    (story/act/group/maneuver/event[/action])."""
    out = {}

    def walk(x, prefix):
        for ch in x.children:
            path = f"{prefix}/{ch.name}" if prefix else ch.name
            out[path] = ch
            walk(ch, path)

    walk(storyboard.root, "")
    return out


class NoAgreement(ValueError):
    """A scenario the batch cannot be compared with seats on, and why."""


def the_ego(compiled) -> str:
    """The compiled scenario's ego's name. A scenario without exactly one ego is refused by name
    (issue 238): the batch runs one ego, one policy (core.BatchRun), so a scenario with none
    (bench/'s npc scenarios) has nothing to replay."""
    egos = compiled.of_role("ego")
    if len(egos) != 1:
        raise NoAgreement(f"{compiled.scenario}: {len(egos)} egos; the batch runs one ego, one "
                          "policy (core.BatchRun), so no agreement with seats (issue 238)")
    return compiled.entities[egos[0]].name


def batch_only(compiled) -> list:
    """Issue 175: the model entities a compiled scenario starts at an Init speed, which seats
    refuse (a known divergence between the batch and seats): no agreement check may use it."""
    return [compiled.entities[i].name for i in compiled.of_role("model")
            if bool(compiled.speed_set[:, i].any())]


INIT_SPEED_TOL = 0.1      # m/s: a seats start at a model entity's Init speed (issue 175)
INIT_SPEED_FRAMES = 5     # the frames after S in which a reset would show
RESET_FRACTION = 0.5      # below this share of the Init speed after S: a reset toward rest


def init_speed_check(compiled, trace, start_frames, tol=INIT_SPEED_TOL,
                     frames=INIT_SPEED_FRAMES) -> dict:
    """Issue 175 since issue 204: the batch starts a model entity at its Init speed (batch_only),
    and a seats run does too where the world server offers INITIAL_SPEED. Judged on the run's
    own truth, not the simulator's name:

    - at S, the seats speed is within `tol` of the Init speed's magnitude (the truth's speed is
      a magnitude, so a reverse Init speed is compared by its size);
    - for the `frames` after S it does not drop below RESET_FRACTION of it: a physics re-apply
      that resets the velocity toward rest refuses. The model's own acceleration or braking in
      those frames is taken (139's review); a hard brake from a low Init speed that falls below
      the fraction within them (2 m/s at 6 m/s^2) is refused as a reset, out of scope by name
      (133, 2026-12-02: a refusal leaves the run unmeasured, not wrong; the check tightens to a
      step-by-step comparison with the batch once issue 246 lands).

    `compiled.speed` and `speed_set` are per slot ([N, E]: an Init SpeedAction per slot), and
    agreement runs one slot, so `speed[0, i]` is the entity's Init speed. NoAgreement names the
    entity, both speeds and the frame. Returns {entity: {init, seats: [speed at S + k]}} ({}
    without the exception)."""
    names = batch_only(compiled)
    if not names:
        return {}
    ordered = sorted(trace.frames, key=lambda f: f.frame)
    by = {f.frame: f for f in ordered}
    first = ordered[0].frame
    out = {}
    for name in names:
        i = [e.name for e in compiled.entities].index(name)
        init = float(compiled.speed[0, i])
        size = abs(init)
        seats = []
        for k in range(frames + 1):
            f = by.get(first + start_frames + k)
            st = None if f is None else f.entities.get(name)
            at = "S" if k == 0 else f"S + {k}"
            if f is None:
                raise NoAgreement(f"{compiled.scenario}: {name}: Init speed {init} m/s (issue 175), "
                                  f"and the seats truth ends before {at}: no evidence it started so")
            if st is None or st.velocity is None:
                raise NoAgreement(f"{compiled.scenario}: {name}: Init speed {init} m/s (issue 175), "
                                  f"not in the seats truth at {at}")
            v = math.hypot(st.velocity[0], st.velocity[1])
            if k == 0 and abs(v - size) > tol:
                raise NoAgreement(f"{compiled.scenario}: {name}: Init speed {init} m/s, the seats "
                                  f"run's {v:.3f} m/s at S (tolerance {tol}): seats did not start "
                                  "it at its Init speed (issue 175), so no agreement")
            if k > 0 and v < RESET_FRACTION * size:
                raise NoAgreement(f"{compiled.scenario}: {name}: Init speed {init} m/s, the seats "
                                  f"run's {v:.3f} m/s at {at}, below {RESET_FRACTION:g} of it: a "
                                  "reset toward rest after its start (issue 175), so no agreement")
            seats.append(round(v, 4))
        out[name] = {"init": init, "seats": seats}
    return out


def event_names(compiled) -> dict:
    """{model entity: {event code: name}}: each model's own `events` table, as the seats runner
    names them (issue 164; the walker's table only for a model that has none)."""
    from scensim import behaviour
    from scensim.behaviour.walker import EVENTS
    out = {}
    for e in compiled.entities:
        if e.role == "model" and e.model:
            out[e.name] = getattr(behaviour.MODELS[e.model["model"]], "events", None) or EVENTS
    return out


class BatchRecorder:
    """What the runner records per batch step of slot `slot`: poses and element states."""

    NAMES = {0: "standbyState", 1: RUNNING, 2: COMPLETE}

    def __init__(self, run, slot=0):
        self.run, self.slot = run, slot
        self.paths = element_paths(run.storyboard) if run.storyboard is not None else {}
        self.poses = {e.name: [] for e in run.c.entities}
        self.steps = {}
        self.decisions = {}      # {model entity: [(step, event)]} (092 K10)
        self.speeds = {e.name: [] for e in run.c.entities}   # |v| per step (#74)
        self.event_names = event_names(run.c)
        self.k = 0

    def record(self, obs):
        names = [e.name for e in self.run.c.entities]
        for i, n in enumerate(names):
            self.poses[n].append((float(obs["x"][self.slot, i]), float(obs["y"][self.slot, i]),
                                  float(obs["yaw"][self.slot, i])))
            self.speeds[n].append(abs(float(obs["v"][self.slot, i])) if "v" in obs else None)
        sb = self.run.storyboard
        for path, node in self.paths.items():
            name = self.NAMES.get(int(sb.state[id(node)][self.slot]))
            if name is not None:
                self.steps.setdefault(path, {}).setdefault(name, self.k)
        if obs.get("model_events"):
            for ent, ev in obs["model_events"].items():
                e = int(ev[self.slot])
                if e:
                    names = self.event_names.get(ent, {})
                    self.decisions.setdefault(ent, []).append((self.k, names.get(e, str(e))))
        self.k += 1


# --- the wheels (issue 265 part 4) -------------------------------------------------------------

WHEEL_KEYS = ("friction_applied", "friction_layer", "load_scale", "load_n")


def batch_wheels(backend, slot=0):
    """Slot `slot`'s car's wheels now, engine A's (one car a slot): per wheel the friction it
    was given (`friction_applied`, aib's WheelFriction), the friction its slot's surface layer
    decided (`friction_layer`), the load share that was scaled by (`load_scale`, the bars' or
    the road detail's) and the suspension's load (`load_n`), the keys the Isaac world server's
    recorder writes (scensim_isaac_world #28). A key the backend cannot give is left out."""
    car = backend.cars[slot]
    wheels = getattr(backend, "wheels", None)
    layer = wheels.layers[slot] if wheels is not None else None
    out = []
    for i in range(len(car.wheel_paths)):
        w = {"friction_applied": float(car.wheel_friction.values[i])}
        if layer is not None:
            mu = layer.mu.get((car.path, i))
            if mu is not None:
                w["friction_layer"] = float(mu)
            share = layer.road if layer.road is not None else layer.bars
            w["load_scale"] = float(share.scale(car.path, i))
        if getattr(car, "contacts", None) is not None:
            w["load_n"] = float(car.contacts[i].load)
        out.append(w)
    return out


def read_record(path):
    """The rows of a seats `--record` run's state.jsonl (`path` the file or its directory)."""
    p = Path(path)
    if p.is_dir():
        p = p / "state.jsonl"
    return [json.loads(line) for line in p.read_text().splitlines() if line.strip()]


BASE_NS = 1_000_000_000_000   # every clock's origin, 1000 s (time-and-ticking.md)


def seats_wheels(rows, trace, start_frames, steps, ego):
    """The seats ego's wheels at frames S + k, k in 0..steps-1, from the recorder's `rows`,
    paired on time: a row's `t` is the world server's clock at the end of the step it was
    captured after (World.step: `sim_time + substeps * dt`), and a truth frame's
    `sim_time_ns` is that same clock's StepReply (its nanos plus BASE_NS), so a row pairs with
    the frame whose time is its own, to the millisecond the row keeps. Never by position: that
    would hide a timing drift. A frame with no row (the recorder captures only rendered
    frames, and drops what its queue cannot take) is None. `pose_residual_m`, the largest
    distance between a paired row's body position and the truth's `sim_pose`, is a check on
    the pairing, not a part of it: over a centimetre, the two do not describe one instant.
    {wheels: [[wheel row] | None], paired, pose_residual_m}."""
    frames = sorted(trace.frames, key=lambda f: f.frame)
    first = frames[0].frame
    by = {f.frame: f for f in frames}
    by_ms = {round(r["t"] * 1000): r for r in rows}
    out, residual, paired = [], 0.0, 0
    for k in range(steps):
        f = by.get(first + start_frames + k)
        if f is not None and getattr(f, "sim_time_ns", None) is None:
            raise ValueError(f"truth frame {f.frame} has no sim_time_ns (schema 2): the "
                             "record's rows cannot be paired on time")
        r = None if f is None else by_ms.get(round((f.sim_time_ns - BASE_NS) / 1e6))
        out.append(None if r is None else r["wheels"])
        st = None if f is None else f.entities.get(ego)
        if r is not None and st is not None:
            paired += 1
            residual = max(residual, math.hypot(r["x"] - st.sim_pose.x, r["y"] - st.sim_pose.y))
    if not paired:
        raise ValueError("no recorder row has the time of a truth frame of the ego")
    return {"wheels": out, "paired": paired, "pose_residual_m": residual}


def wheel_error(seats, batch, friction_tol, load_rms_frac, static_load=None):
    """Every wheel's agreement over the steps both sides have: per wheel and key (WHEEL_KEYS)
    max and RMS of |batch - seats|, the load's RMS also as a fraction of the wheel's static
    load (`static_load`, N per wheel; default seats' load at its first frame). `agree`: every
    wheel's `friction_applied` within `friction_tol` at every step and its load's RMS within
    `load_rms_frac` of its static load; `failed` names each that is not. The tolerances are the
    caller's: there is no default."""
    pairs = [(s, b) for s, b in zip(seats, batch) if s is not None and b is not None]
    missing = sum(1 for s, b in zip(seats, batch) if s is None or b is None)
    if static_load is None and pairs:
        static_load = [w.get("load_n") for w in pairs[0][0]]
    n = len(pairs[0][0]) if pairs else 0
    rows, failed = [], []
    for i in range(n):
        row = {}
        for key in WHEEL_KEYS:
            d = [abs(b[i][key] - s[i][key]) for s, b in pairs
                 if s[i].get(key) is not None and b[i].get(key) is not None]
            if not d:
                continue
            rms = math.sqrt(sum(x * x for x in d) / len(d))
            row[key] = {"max": max(d), "rms": rms, "frames": len(d)}
            if key == "load_n" and static_load and static_load[i]:
                row[key]["rms_frac"] = rms / static_load[i]
        f = row.get("friction_applied")
        if f is not None and f["max"] > friction_tol:
            failed.append(f"wheel {i} friction_applied max {f['max']:.4f} > {friction_tol:g}")
        ld = row.get("load_n")
        if ld is not None and ld.get("rms_frac") is not None and ld["rms_frac"] > load_rms_frac:
            failed.append(f"wheel {i} load_n rms {ld['rms_frac']:.3f} of static "
                          f"> {load_rms_frac:g}")
        rows.append(row)
    return {"agree": not failed, "failed": failed, "frames": len(pairs), "missing": missing,
            "friction_tol": friction_tol, "load_rms_frac": load_rms_frac,
            "static_load_n": static_load, "wheels": rows}


# --- the comparison ----------------------------------------------------------------------------

def _gap_geometry():
    """scensim_launch's gap_geometry (its scripts on the path, as the truth reader is)."""
    import gap_geometry
    return gap_geometry


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def trajectory_error(seats, batch):
    """{entity: {frames, max_m, rms_m, max_yaw_rad, missing}} over the steps both have."""
    out = {}
    for e, b in batch.items():
        s = seats.get(e)
        if s is None:
            continue
        d2, dy, missing = [], [], 0
        for p, q in zip(s, b):
            if p is None or q is None:
                missing += 1
                continue
            d2.append((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2)
            dy.append(abs(_wrap(p[2] - q[2])))
        out[e] = {"frames": len(d2), "missing": missing,
                  "max_m": math.sqrt(max(d2)) if d2 else None,
                  "rms_m": math.sqrt(sum(d2) / len(d2)) if d2 else None,
                  "max_yaw_rad": max(dy) if dy else None}
    return out


def trigger_steps(seats, batch, states=(RUNNING, COMPLETE)):
    """{element: {state: (seats step, batch step, batch - seats)}} for the elements either side
    names; a side that never entered the state has None."""
    out = {}
    for el in sorted(set(seats) | set(batch)):
        row = {}
        for st in states:
            a, b = seats.get(el, {}).get(st), batch.get(el, {}).get(st)
            row[st] = (a, b, None if a is None or b is None else b - a)
        out[el] = row
    return out


# the testcases a judge adds to SSv2's JUnit: physical_verdict's (scensim_launch's
# physical_verdict, TESTCASE); the rest of the file is the scenario's storyboard
JUDGE_TESTCASES = ("carla_contact",)


def _junit_verdict(cases):
    """scensim.results.verdict_from's precedence on these testcases: an error, else a failure,
    else passed (None for none)."""
    if not cases:
        return None
    if any(c["errors"] for c in cases):
        return "error"
    if any(c["failures"] for c in cases):
        return "failed"
    return "passed"


def seats_storyboard(run_dir):
    """The seats run's storyboard outcome (issue 239): SSv2's JUnit without the judges'
    testcases, passed, failed or error; None without a JUnit."""
    from scensim import results
    p = Path(run_dir) / "junit.xml"
    if not p.is_file():
        return None
    cases = [c for c in results.read_junit(p)["cases"] if c["name"] not in JUDGE_TESTCASES]
    return _junit_verdict(cases) or "error"


def seats_outcome(run_dir):
    """The seats side of outcome (issue 239): its verdict (result.json), its storyboard, its
    box_gap record when that judge ran, and the judges that need the simulator, by name, with
    their verdicts (`seats_only`: compared by nobody)."""
    from scensim import judges, results
    run = Path(run_dir)
    res = run / "result.json"
    verdict = json.loads(res.read_text()).get("verdict") if res.is_file() else None
    box, only = None, {}
    for f in sorted((run / "judges").glob("*.json")):
        rec = json.loads(f.read_text())
        if f.stem == judges.BOX_GAP:
            box = rec
        else:
            only[f.stem] = rec.get("verdict")
    p = run / "junit.xml"
    if p.is_file():
        for c in results.read_junit(p)["cases"]:
            if c["name"] in JUDGE_TESTCASES:
                only[c["name"]] = _junit_verdict([c])
    return {"verdict": verdict, "storyboard": seats_storyboard(run), "box_gap": box,
            "seats_only": only}


def batch_box_gap(slot_dir):
    """box_gap on the batch's truth export of one slot episode (scensim_batch.truth:
    `slot_<k>_ep<e>/truth.jsonl`): scensim.judges.box_gap_of, the seats judge's own function."""
    from scensim import judges, truth
    gt = truth._module("gap_trace")
    return judges.box_gap_of([gt.load_trace(Path(slot_dir) / "truth.jsonl")])


def _box_gap_component(seats, batch, frame_base=None):
    """outcome.box_gap: None when the seats run was not judged by it. `frame_base`: the seats
    truth's frame number of the batch's frame 0 (its first frame + S): the batch's export counts
    from 0 at S, the seats truth absolutely, so the offset is taken on the batch's numbering
    (None without a base)."""
    if seats is None:
        return None
    sc, bc = seats.get("closest") or {}, (batch or {}).get("closest") or {}
    out = {"seats": seats.get("verdict"), "batch": None if batch is None else batch.get("verdict"),
           "gap_seats": sc.get("gap"), "gap_batch": bc.get("gap"),
           "entity": sc.get("entity") if sc.get("entity") == bc.get("entity") or not bc
           else f"{sc.get('entity')} / {bc.get('entity')}",
           "frame_offset": (bc["frame"] - (sc["frame"] - frame_base))
           if "frame" in sc and "frame" in bc and frame_base is not None else None,
           # which face of the ego each side's strike came through (#411): shown, not judged
           "strike_seats": sc.get("strike"), "strike_batch": bc.get("strike")}
    out["agree"] = None if batch is None else out["seats"] == out["batch"]
    return out


def compare_outcome(seats, batch):
    """outcome, like with like (issue 239): the storyboard against the storyboard, box_gap
    against the same measure on the batch's truth when the seats run was judged by it; the
    seats-only judges named, not compared. `agree`: every compared component agrees (None when
    one cannot be known, e.g. no batch truth)."""
    sb_seats = seats.get("storyboard", seats.get("outcome"))
    # a seats storyboard that cannot be read (no junit.xml) is unknown, not a disagreement
    story = {"seats": sb_seats, "batch": batch.get("outcome"),
             "agree": None if sb_seats is None else sb_seats == batch.get("outcome")}
    box = _box_gap_component(seats.get("box_gap"), batch.get("box_gap"), seats.get("frame_base"))
    parts = [story["agree"]] + ([box["agree"]] if box else [])
    agree = None if None in parts else all(parts)
    return {"seats_verdict": seats.get("verdict", seats.get("outcome")), "storyboard": story,
            "box_gap": box, "seats_only": seats.get("seats_only", {}), "agree": agree}


def compare(seats, batch):
    """The agreement table's row: `seats` and `batch` are {poses, steps, outcome}; seats may
    carry seats_outcome's components, batch its box_gap (issue 239)."""
    traj = trajectory_error(seats["poses"], batch["poses"])
    trig = trigger_steps(seats["steps"], batch["steps"])
    dec = ({"decisions": decisions_agree(seats.get("decisions", {}), batch.get("decisions", {}),
                                         seats.get("speeds"), batch.get("speeds"))}
           if seats.get("decisions") or batch.get("decisions") else {})
    outcome = compare_outcome(seats, batch)
    # the row's verdict (#74): the outcome, every decision, and each model entity within
    # MODEL_POSE_TOL; None while the outcome's agreement is unknown
    models_ok = all((traj.get(m) or {}).get("max_m") is not None
                    and traj[m]["max_m"] <= MODEL_POSE_TOL for m in batch.get("models", []))
    decisions_ok = all(d["agree"] for d in dec.get("decisions", {}).values())
    agree = (None if outcome["agree"] is None
             else bool(outcome["agree"] and decisions_ok and models_ok))
    return {"agree": agree, "model_pose_tol": MODEL_POSE_TOL, "outcome": outcome,
            "trajectory": traj, "triggers": trig, **dec,
            "trigger_offsets": sorted({r[2] for row in trig.values() for r in row.values()
                                       if r[2] is not None})}
