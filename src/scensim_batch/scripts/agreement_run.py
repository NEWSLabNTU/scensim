"""K2.4's batch side (roadmap 092; batch-executor.md section 8): replay one seats run in the
batch, one slot, on engine A (aib's PhysX vehicle, CPU physics) or B (the articulation), and
write the agreement table's row against the run.

    python agreement_run.py --run <seats run dir> --scenario <xosc> --world <map export .json> \\
        --map <map dir> --ego <aib ego.yaml> --commands <replay commands> [--engine A|B] \\
        [--out row.json]
    python agreement_run.py --ego-from-truth --run <seats run dir> --scenario <xosc> \\
        --world <map export .json> --map <map dir> [--out row.json]

`--ego-from-truth` (092 K10's walker agreement): the batch ego plays the seats ego's truth back
(scensim_batch.playback), so no engine runs and no Isaac starts; the comparison is of the
behaviour models (their poses, the batch applying a command a step later as K12's lockstep
channel does, and their decisions against the attachment's decisions.jsonl), SSv2's default
vehicles and the storyboard. The record is the run's sample.json, else its seed and parameters.

The seats run is a `scensim run` of the scenario with the ego as `replay_pilot` on the same
commands; its directory holds the truth (gap_trace/), the storyboard log (context.jsonl) and
`replay_pilot.jsonl`. The batch takes S from the truth (`start_frames`), holds the ego for
`hold_steps` (the commands' start, paired by time), then steps command k at step k, with the
seats ego's onboard computers (sim_vehicle_ecu's EcuComponent for the spec's powertrain, the
ego config's `ecu` overrides). Run in the Isaac Lab overlay venv, headless, with aib,
sim_vehicle_ecu, scensim_sampler and scensim_launch's scripts on the path.
"""
import argparse
import importlib.util
import json
import sys
import tempfile
from pathlib import Path

from aib import app_exit

HERE = Path(__file__).resolve().parent
END_SLACK = 5     # batch steps allowed past the seats truth's last frame


def _gap_trace():
    """scensim_launch's trace reader, from this workspace's source."""
    p = HERE.parents[1] / "scensim_launch" / "scripts" / "gap_trace.py"
    spec = importlib.util.spec_from_file_location("gap_trace", p)
    mod = importlib.util.module_from_spec(spec)
    sys.modules.setdefault("gap_trace", mod)
    spec.loader.exec_module(mod)
    return mod


def code_under_test():
    """The scensim_batch this process imported, resolved: main() puts this script's own package
    first on sys.path (HERE.parent), so a PYTHONPATH meant to choose the code compared is
    overridden without a word (092 K2.4, 2026-11-30)."""
    import scensim_batch
    return {"scensim_batch": str(Path(scensim_batch.__file__).resolve().parent)}


def announce(stream=None):
    """Name the code under test before any replay (on stderr by default)."""
    stream = sys.stderr if stream is None else stream
    print(f"agreement_run: scensim_batch from {code_under_test()['scensim_batch']}",
          file=stream, flush=True)


def start_frames(trace):
    """scensim.truth.start_frames, here without the scensim package (Isaac's Python)."""
    sys.path.insert(0, str(HERE.parents[1] / "scensim"))
    from scensim.truth import start_frames as sf
    return sf(trace)


def resolved_anchors(map_dir):
    """The map's resolved anchors (K9's anchors.resolved.json), as the seats runner reads them
    (scensim.behaviour.seats.build), for a car-follower's lane (092 K13); {} without a map
    directory or the file."""
    if not map_dir:
        return {}
    from scensim_sampler import anchors as SA
    f = Path(map_dir) / SA.RESOLVED
    return SA.load_resolved(f, map_dir=map_dir) if f.is_file() else {}


def anchors_file(a):
    """The map's anchors.resolved.json this replay was given (--map), or None: with --project,
    the compile refuses it when the project's map holds another (issue 353, two sources)."""
    if not a.map:
        return None
    from scensim_sampler import anchors as SA
    return Path(a.map) / SA.RESOLVED


def from_truth(a, run_dir, trace, S, A):
    """092 K10's agreement: BatchRun on the seats ego's truth (no engine), the models' poses
    and decisions, the storyboard and the outcome against the seats run."""
    from scensim_batch import core
    from scensim_batch.compile import compile_scenario
    from scensim_batch.playback import NoComponent, TruthPlayback
    from scensim_batch.world_lanelet import LaneletWorld
    from sim_vehicle_ecu import batch as ecu_batch

    step_time = trace.episode.step_time
    steps = len(trace.frames) - S
    world = LaneletWorld.load(a.world, map_dir=a.map or None)
    record = json.loads(Path(a.record).read_text()) if a.record else A.run_record(run_dir)
    # the ego is played back: the bindings that reach only its inputs are played back too,
    # listed in the row (issue 244)
    c = compile_scenario(a.scenario, [record], world, ego="truth", project=a.project,
                         anchors_file=anchors_file(a))
    # a model entity's Init speed (issue 175): taken where the seats truth shows that start
    try:
        init_speed = A.init_speed_check(c, trace, S)
    except A.NoAgreement as e:
        raise SystemExit(str(e)) from None
    try:
        ego_name = A.the_ego(c)
    except A.NoAgreement as e:
        raise SystemExit(str(e)) from None
    models = [c.entities[i].name for i in c.of_role("model")]
    states = A.ego_states(trace, S, steps, ego_name)
    run = core.BatchRun(c, world, TruthPlayback(states),
                        ecu_batch.load_batch(NoComponent, {}, {}, [0]), points=a.route_points,
                        allow_loop=True, start_frames=S, step_time=step_time,
                        anchors=resolved_anchors(a.map))
    run.reset()
    rec = A.BatchRecorder(run)
    rec.record(run.obs)
    # the batch's own truth: box_gap's measure on the batch's side (issue 239), and with
    # --truth-out the export for scensim.truth's closest gap per slot (092 K11b)
    from scensim_batch.truth import TruthRecorder
    truth = TruthRecorder(run, map_name=trace.episode.map, step_time=step_time)
    truth.begin(run.obs)
    end = {}
    cmd = {"valid": [True], "acceleration": [0.0], "velocity": [0.0], "gear": [2],
           "tire_angle": [0.0]}
    for _ in range(steps - 1 + END_SLACK):
        obs = run.step(cmd, step_time)
        rec.record(obs)
        truth.record(obs)
        out = run.outcome()[0]
        if out != "running":
            end["outcome"], end["step"] = out, rec.k - 1
            break
    outcome = end.get("outcome", run.outcome()[0])
    entities = [e.name for e in c.entities]
    first = min(f.frame for f in trace.frames)
    att = Path(a.attachment) if a.attachment else next(
        (p.parent for p in sorted(run_dir.rglob("decisions.jsonl"))), run_dir)
    pose = {n: ("sim" if n == ego_name or n in models else "ssv2") for n in entities}
    # the batch applies a model's command a step later, as the lockstep channel does (092 K10,
    # run 1's fix): a model entity's poses pair as the ego's, seats frame S + k at step k
    seats = {"poses": A.seats_poses(trace, S, steps, entities, pose=pose),
             "steps": A.context_steps(run_dir / "context.jsonl", step_time)
             if (run_dir / "context.jsonl").exists() else {},
             **A.seats_outcome(run_dir),
             "frame_base": first + S,      # the seats frame of the batch's frame 0
             "decisions": A.seats_decisions(att / "decisions.jsonl", S, first),
             "speeds": A.seats_speeds(trace, S, steps, entities)}   # a threshold event's (#74)
    with tempfile.TemporaryDirectory() as d:
        slots = truth.write(a.truth_out or d)
        box = A.batch_box_gap(slots[0])
    batch = {"poses": rec.poses, "steps": rec.steps, "decisions": rec.decisions,
             "speeds": rec.speeds, "models": models,
             "outcome": {"success": "passed", "failure": "failed"}.get(outcome, outcome),
             "box_gap": box}
    if a.dump:
        Path(a.dump).write_text(json.dumps({"seats": seats["poses"], "batch": batch["poses"]}))
    row = {"scenario": Path(a.scenario).name, "engine": "none (the seats ego played back)",
           "S": S, "steps": steps, "batch_end_step": end.get("step"), "models": models,
           "record": record, "played_back": c.verdict.played_back, "layouts": c.layouts[0],
           "init_speed_checked": init_speed, **A.compare(seats, batch)}
    text = json.dumps(row, indent=1)
    if a.out:
        Path(a.out).write_text(text + "\n")
    print(text, flush=True)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--world", required=True)
    ap.add_argument("--map", default="", help="the map directory the run used (its digest "
                    "checks the export, its anchors.resolved.json gives a car-follower's "
                    "lane; with --ego-from-truth it may be left out when no model needs "
                    "an anchor)")
    ap.add_argument("--ego", help="aib's ego config (engine runs)")
    ap.add_argument("--commands", help="the replay pilot's commands (engine runs)")
    ap.add_argument("--ego-from-truth", action="store_true",
                    help="play the seats ego's truth back: no engine, no Isaac (092 K10)")
    ap.add_argument("--attachment", default="",
                    help="with --ego-from-truth: the attachment's directory (its "
                         "decisions.jsonl); default the run's first that holds one")
    ap.add_argument("--record", default=None, help="the run's sample record (JSON); none: {}")
    ap.add_argument("--project", default=None,
                    help="the run's testbench: its world knobs that are prop layouts are placed "
                         "per slot, as seats placed them (issue 245); without it such a knob is "
                         "refused")
    ap.add_argument("--engine", choices=("A", "B"), default="A")
    ap.add_argument("--physics-dt", type=float, default=1 / 60,
                    help="the seats world server's physics step (scensim_isaac_world's "
                         "max_physics_dt, 1/60: the bridge steps a frame in substeps of it)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--dump", default=None, help="both sides' poses per step, as JSON")
    ap.add_argument("--truth-out", default=None,
                    help="with --ego-from-truth: write the batch's truth export here "
                         "(slot_0_ep0/), for `python3 -m scensim.truth outcomes` (092 K11b)")
    ap.add_argument("--route-points", type=int, default=121,
                    help="samples per default vehicle's 300 m route (ScensimEnvCfg.route_points)")
    ap.add_argument("--seats-record", default=None,
                    help="engine runs: the seats run's --record directory (the Isaac world "
                         "server's state.jsonl): every wheel's friction and load compared too "
                         "(issue 265 part 4); needs --friction-tol and --load-rms-frac")
    ap.add_argument("--friction-tol", type=float, default=None,
                    help="with --seats-record: each wheel's applied friction, max |batch - "
                         "seats|; no default (the run's predictions name it)")
    ap.add_argument("--load-rms-frac", type=float, default=None,
                    help="with --seats-record: each wheel's load, RMS |batch - seats| as a "
                         "fraction of its static load; no default")
    a = ap.parse_args(argv)
    tols = (a.friction_tol, a.load_rms_frac)
    if a.seats_record and None in tols:
        raise SystemExit("--seats-record needs --friction-tol and --load-rms-frac (no default: "
                         "the run's predictions name them)")
    if not a.seats_record and tols != (None, None):
        raise SystemExit("--friction-tol and --load-rms-frac compare wheels: give the seats "
                         "run's --seats-record")
    if a.seats_record and a.ego_from_truth:
        raise SystemExit("--seats-record compares engine A's wheels: not with --ego-from-truth")
    if a.truth_out and not a.ego_from_truth:
        # the batch's truth export is the played-back ego's (092 K11b); an engine run has none
        # (issue 241: its end once wrote a `truth` only --ego-from-truth defines)
        raise SystemExit("--truth-out is written only with --ego-from-truth")

    run_dir = Path(a.run)
    gt = _gap_trace()
    traces = sorted((run_dir / "gap_trace").glob("*.jsonl"))
    if len(traces) != 1:
        raise SystemExit(f"{run_dir}: {len(traces)} truth files, a run of one episode has one")
    trace = gt.load_trace(traces[0])
    S = start_frames(trace)
    if S is None:
        raise SystemExit(f"{traces[0]}: S cannot be read (no npc_logic_started, or a frame "
                         "before it dropped)")
    sys.path.insert(0, str(HERE.parent))
    from scensim_batch import agreement as A
    announce()
    if a.ego_from_truth:
        return from_truth(a, run_dir, trace, S, A)
    if not a.ego or not a.commands or not a.map:
        raise SystemExit("--ego, --commands and --map are needed unless --ego-from-truth")
    rows = A.replay_log(run_dir / "replay_pilot.jsonl")
    cmd0 = A.first_command(rows)
    if cmd0 is None:
        raise SystemExit("the replay pilot never sent command 0")
    hold = A.hold_steps(trace, S, cmd0)
    if hold is None:
        raise SystemExit(f"no truth frame at command 0's clock {cmd0['clock_ns']}")
    skipped = sum(r.get("skipped", 0) for r in rows)
    sys.path.insert(0, str(HERE.parents[1] / "scensim_agent"))
    from scensim_agent.adapters.replay_pilot import load_commands
    step_time, commands = load_commands(a.commands)
    if abs(step_time - trace.episode.step_time) > 1e-12:
        raise SystemExit(f"the commands' step {step_time} is not the run's "
                         f"{trace.episode.step_time}")
    steps = len(trace.frames) - S

    from isaaclab.app import AppLauncher
    app = AppLauncher(headless=True).app
    app_exit.guard(app)  # an escaped exception ends with 1, not with Kit's 0 (scensim issue 118)
    import torch
    from aib.rig import EgoConfig
    from scensim_batch.env import ScensimEnv, ScensimEnvCfg
    from scensim_batch.world_lanelet import LaneletWorld

    if a.engine != "A":
        raise SystemExit("engine B's environment is K2.2b's backend in ScensimEnv: not wired "
                         "into env.py yet")
    ego = EgoConfig.load(a.ego)
    rig = ego.load_rig()
    model = (rig.spec.get("powertrain") or {}).get("model", "ev")
    if model not in ("ev", "ideal"):
        raise SystemExit(f"the spec's powertrain {model!r}: the seats ego's onboard computers "
                         "have no shipped name to load in the batch")
    world = LaneletWorld.load(a.world, map_dir=a.map)
    cfg = ScensimEnvCfg()
    cfg.scenario = a.scenario
    cfg.records = [json.loads(Path(a.record).read_text()) if a.record else {}]
    cfg.world_factory = lambda: world
    cfg.rig = rig
    cfg.vehicle = rig.spec
    cfg.component = model
    cfg.component_params = dict(ego.ecu or {})
    cfg.allow_loop = True          # an agreement check, never a throughput number
    cfg.scene.num_envs = 1
    cfg.decimation = max(1, round(step_time / a.physics_dt))   # seats' substeps per frame
    cfg.sim.dt = step_time / cfg.decimation
    cfg.episode_length_s = (steps + 1) * step_time
    cfg.start_frames = S
    cfg.route_points = a.route_points
    # the seats ego's steps up to scenario time 0, as a pre-roll of the batch ego, where the
    # truth has them (092 K2.4: its brake was held by the pilot's hold before command 0)
    hold_cmd = {"accel": -3.0, "velocity": 0.0, "steer": 0.0}
    from scensim_batch.compile import compile_scenario
    try:
        ego_entity = A.the_ego(compile_scenario(a.scenario, cfg.records, world,
                                                project=a.project,
                                                anchors_file=anchors_file(a)))
    except A.NoAgreement as e:
        raise SystemExit(str(e)) from None
    before = A.taken_before(trace, S, ego_entity)
    preroll = []
    if any(c is not None for c in before):
        for t in before:
            c = hold_cmd if t is None else {"accel": t.acceleration, "velocity": t.velocity,
                                            "steer": t.tire_angle}
            preroll.append([[c["accel"], c["velocity"], c["steer"]]])
        cfg.ego_preroll = preroll
    env = ScensimEnv(cfg)
    env.reset()
    rec = A.BatchRecorder(env.run)
    rec.record(env.run.obs)
    # each step's world is recorded where the env decides its dones, before Isaac Lab resets a
    # finished slot (after env.step the slot already shows its next episode's spawn)
    end = {}
    dones = env.dones

    wheels_batch = [A.batch_wheels(env.backend, 0)] if a.seats_record else None

    def recording_dones():
        term, trunc = dones()
        rec.record(env.obs)
        if wheels_batch is not None:
            wheels_batch.append(A.batch_wheels(env.backend, 0))
        if bool(term[0]) and "outcome" not in end:
            end["outcome"], end["step"] = env.run.outcome()[0], rec.k - 1
        return term, trunc

    env.dones = recording_dones
    ego_name = env.compiled.entities[env.run.ego].name
    # what the seats ego ran, frame by frame, where the truth has it (092 K2.4): the batch
    # replays that, and the delivery (delays, superseded and repeated commands) is its own
    # column; else the commands as sent, from the hold on
    taken = A.taken_commands(trace, S, steps, ego_name)
    replay = "taken" if any(c is not None for c in taken) else "sent"
    # a few steps past the truth's last frame: SSv2 ends the run in the tick that evaluates
    # the end, before that tick's step reaches the world (a `> 30 s` time-up is evaluated a
    # step after the last frame), and the batch decides at its own step; the last command runs
    # on meanwhile, as it would on seats
    for k in range(steps - 1 + END_SLACK):
        if replay == "taken":
            # the step to frame S + k + 1 ran that frame's command (the record at k + 1)
            t = taken[min(k + 1, len(taken) - 1)]
            c = hold_cmd if t is None else {"accel": t.acceleration, "velocity": t.velocity,
                                             "steer": t.tire_angle}
        else:
            # command k - hold at step k: a negative hold (the pilot started before
            # startNpcLogic) starts the batch -hold commands in
            i = k - hold
            c = hold_cmd if i < 0 else commands[min(i, len(commands) - 1)]
        act = torch.tensor([[c["accel"], c["velocity"], c["steer"]]])
        env.step(act)
        if end:
            break
    outcome = end.get("outcome", env.run.outcome()[0])
    entities = [e.name for e in env.compiled.entities]
    seats = {"poses": A.seats_poses(trace, S, steps, entities,
                                    pose={n: ("sim" if n == ego_name else "ssv2")
                                          for n in entities}),
             "steps": A.context_steps(run_dir / "context.jsonl", step_time)
             if (run_dir / "context.jsonl").exists() else {},
             **A.seats_outcome(run_dir),
             # the seats frame of the batch's frame 0 (issue 239's offset; 139's review)
             "frame_base": min(f.frame for f in trace.frames) + S}
    # no truth export on an engine run: box_gap is named, its agreement unknown (issue 239)
    batch = {"poses": rec.poses, "steps": rec.steps,
             "outcome": {"success": "passed", "failure": "failed"}.get(outcome, outcome),
             "box_gap": None}
    if a.dump:
        Path(a.dump).write_text(json.dumps({"seats": seats["poses"], "batch": batch["poses"]}))
    row = {"scenario": Path(a.scenario).name, "engine": a.engine, "S": S, "hold_steps": hold,
           "skipped_frames": skipped, "steps": steps, "batch_end_step": end.get("step"),
           "replay": replay, "preroll_steps": len(preroll), "route_points": a.route_points,
           "delivery": A.delivery(trace, ego_name, step_time) if replay == "taken" else None,
           **A.compare(seats, batch)}
    if wheels_batch is not None:
        # every wheel, seats frame S + k against batch step k (issue 265 part 4)
        sw = A.seats_wheels(A.read_record(a.seats_record), trace, S, steps, ego_name)
        we = A.wheel_error(sw["wheels"], wheels_batch[:steps], a.friction_tol, a.load_rms_frac)
        row["wheels"] = {"record_paired": sw["paired"], "pose_residual_m": sw["pose_residual_m"],
                         **we}
        row["agree"] = None if row["agree"] is None else bool(row["agree"] and we["agree"])
        if a.dump:
            d = json.loads(Path(a.dump).read_text())
            d["wheels"] = {"seats": sw["wheels"], "batch": wheels_batch[:steps]}
            Path(a.dump).write_text(json.dumps(d))
    text = json.dumps(row, indent=1)
    if a.out:
        Path(a.out).write_text(text + "\n")
    print(text, flush=True)
    env.close()
    app.close()


if __name__ == "__main__":
    app_exit.run(main)
