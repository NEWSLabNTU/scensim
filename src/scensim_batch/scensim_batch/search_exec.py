"""A search's stage on the batch (092 K2.5; the user's ruling, 2026-12-08):
`scensim search run <dir> --on batch`, beside the seats executor (scensim.search_seats). It was
K11c's interim runner, `scripts/search_run.py`, which is retired.

    scensim search run <dir> --on batch --world <map export .json> [--project P]
        [--steps 400] [--step-time 0.05] [--walker walker] [--margin-k K] [--truth]
        [--walker-source lidar|truth_debug] [--pose-source sensors|truth_debug]
        [--aeb-predict crossing] ...
    scensim search run <dir> --on batch --world W --record ID [--record ID ...] --out DIR
    scensim search run <records.jsonl> --on batch --world W --out DIR

Every record of the stage is a slot of one BatchRun: the scenario the records name (found from
the project and checked against its sha256) compiled for the records, the ego a point mass
driven by `aeb_ttc` (scensim_batch.pointmass: neither engine A nor B, and an invented pilot),
each slot run to its end or `--steps` steps. Each slot is scored while the batch runs
(scensim_batch.score, 092 K11f): the closest gap the seats judge measures. That is
`no_contact` at scale 1, the only requirement the batch scores; any other is refused.

The outcomes go to `<dir>/<stage>.out.jsonl` in the seats executor's row (record, run_dir,
stream, host, seat, outcome), the outcome the batch's own, for `scensim-sample search next`;
the batch's files (`outcomes.jsonl`, `run.json`, and with `--truth` the truth export, scored
from the files by `scensim.truth.slot_outcomes` (092 K11b) and stopped unless the two agree,
`compare_outcomes`) go to `<dir>/<stage>.batch/`. `--record ... --out DIR` reruns records of
the search (any of its stages) into DIR instead, the stage untouched; a records file in place
of the directory (records outside a search, such as a failures file) runs into DIR too.

Run it from a pinned copy (a detached worktree or a copy at one commit) that nobody edits
while the search runs: every stage is a new process and imports the tree as it is then
(133's rule, after K11c's run spanned two commits). The system Python, scensim_batch,
sim_vehicle_ecu, scensim and scensim_launch's scripts importable; no Isaac, no GPU.
"""
import json
import sys
import time
from pathlib import Path


# 092 K11f: the most the batch's score may differ from the export's (m), every other field equal
BAR = 1e-9


def compare_outcomes(batch, export, bar=BAR):
    """Stop (SystemExit) unless the batch's rows and the export's agree: the same records in the
    same order, each score (and closest_gap, decision_margin) within `bar` m, failed, contact,
    error and the closest entity and frame identical, its sim_time within `bar` s. The message
    names the slot, the episode, both values and the bar."""
    if [r.get("record") for r in batch] != [r.get("record") for r in export]:
        raise SystemExit("092 K11f: the batch's rows and the export's name other records")
    for a, b in zip(batch, export):
        oa, ob = a["outcome"], b["outcome"]
        run = ob.get("run", "")
        try:
            k, e = run[len("slot_"):].split("_ep")
        except ValueError:
            k, e = "?", "?"
        where = f"092 K11f: the batch's score and the export's disagree at slot {k}, episode {e}"

        def stop(what, x, y, unit=""):
            raise SystemExit(f"{where} ({a.get('record')}): {what} {x!r} in the batch, {y!r} "
                             f"from the export" + (f", bar {bar!r} {unit}" if unit else ""))
        if set(oa) != set(ob):
            stop("fields", sorted(oa), sorted(ob))
        for key in ("score", "closest_gap", "decision_margin"):
            if key not in ob:
                continue
            x, y = oa[key], ob[key]
            if (x is None) != (y is None) or (x is not None and abs(x - y) > bar):
                stop(key, x, y, "m")
        for key in ("failed", "contact", "error", "run", "message"):
            if oa.get(key) != ob.get(key):
                stop(key, oa.get(key), ob.get(key))
        if "closest" in ob:
            ca, cb = oa["closest"], ob["closest"]
            for key in ("entity", "frame"):
                if ca[key] != cb[key]:
                    stop(f"closest {key}", ca[key], cb[key])
            if abs(ca["sim_time"] - cb["sim_time"]) > bar:
                stop("closest sim_time", ca["sim_time"], cb["sim_time"], "s")


def descriptors_for(records_path, given):
    """The descriptors to write (issue 254): an explore cell's (the records under
    `<out>/cells/c<i>/`) are the explore spec's, by its names; otherwise `--descriptor
    KIND:SOURCE` each, named by its source. One reading with the seats executor's."""
    from scensim import search_seats
    parsed = []
    for t in given or []:
        kind, sep, source = str(t).partition(":")
        if not sep:
            raise SystemExit(f"--descriptor {t!r}: give KIND:SOURCE (behaviour:max_decel)")
        parsed.append({"name": source, "kind": kind, "source": source})
    try:
        return search_seats.descriptors_for(Path(records_path).resolve().parent, parsed or None)
    except search_seats.SearchSeatsError as e:
        raise SystemExit(str(e)) from None


# issue 225: aeb_ttc senses the walker through the car's lidar (scensim_batch.lidar, seats'
# lidar_gap) by default; the walker's true box is a debug pilot, as seats' aeb_ttc (truth_debug).
# The ego's pose is its sensors' by default (issue 204).
WALKER_TRUTH = "aeb_ttc reads the walker's true box (--walker-source truth_debug)"
WALKER_ISSUE = 225
WALKER_SOURCES = ("lidar", "truth_debug")
# the car whose top lidar the point mass carries: seats' ego (sim_vehicle_spec)
LIDAR_CAR, LIDAR_SENSOR = "tesla_model3", "top"


def debug_marks(pose_source, walker_source="lidar"):
    """The run's debug options (scensim.results.DEBUG_OPTIONS), as seats mark theirs."""
    return ((["aeb_ttc_truth_debug"] if walker_source == "truth_debug" else [])
            + (["pilot_truth_pose"] if pose_source == "truth_debug" else []))


def lidar_spec_path():
    """sim_vehicle_spec's spec of LIDAR_CAR (the installed share's, else the workspace's)."""
    from scensim.vehicles import _spec_share
    return _spec_share() / "vehicles" / f"{LIDAR_CAR}.yaml"


def record_seeds(records):
    """Each record's scenario seed (`seeds.scenario`), checked (scensim_batch.seeding): a record
    without one is refused by its index, never given its slot's (issue 227)."""
    from scensim_batch import seeding
    out = []
    for i, x in enumerate(records):
        s = (x.get("seeds") or {}).get("scenario")
        if s is None:
            raise ValueError(f"record {i}: no seed (seeds.scenario)")
        try:
            out.append(seeding.check_seed(s))
        except ValueError as e:
            raise ValueError(f"record {i}: {e}") from None
    return out


class SensedEgo:
    """issue 204: the ego's pose from its sensors, AebTtc's `ego_pose`: the GNSS receiver and
    the pose filter per slot, a frame per call at the run's step (the first call is t = 0). The
    point mass has no car spec: its antenna is at its reference point (lever 0), the receiver
    the bridges' defaults; each slot's noise is drawn from its record's scenario seed."""

    def __init__(self, run, records, step_time):
        import torch
        from scensim_batch.ego_pose import SensedPose
        from scensim_batch.seeding import slot_key
        from scensim_batch.tasks.leadbrake import GNSS_STREAM
        seeds = torch.stack([slot_key(s, 0, 0, GNSS_STREAM) for s in record_seeds(records)])
        self.run, self.ego = run, run.ego
        self.step_ns = int(round(step_time * 1e9))
        self.k = 0
        self.pose = SensedPose(seeds)

    def __call__(self, obs):
        import torch
        f = lambda k: torch.as_tensor(obs[k][:, self.ego]).detach().cpu().to(  # noqa: E731
            torch.float64)
        x, y, yaw, v = f("x"), f("y"), f("yaw"), f("v")
        t = torch.full(x.shape, self.k * self.step_ns, dtype=torch.int64)
        self.k += 1
        z = torch.zeros_like(x)      # the point mass: no height, no side slip, no yaw rate
        e = self.pose(t, x, y, z, yaw, v, z, z)
        return (e.x.numpy(), e.y.numpy(), e.yaw.numpy(), e.valid.numpy())


def surrogate_system(world_path=None, walker_source="lidar", aeb_predict=None):
    """The surrogate's system under test by the claim's keys (issue 254): aeb_ttc on the point
    mass, no car spec, the world export's sha256, the batch and this checkout's commit."""
    import hashlib
    import subprocess
    from scensim_batch.pointmass import DECEL, TTC
    try:
        commit = subprocess.run(["git", "-C", str(Path(__file__).resolve().parent), "rev-parse",
                                 "HEAD"], capture_output=True, text=True,
                                timeout=10).stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        commit = None
    world = (hashlib.sha256(Path(world_path).read_bytes()).hexdigest()
             if world_path else None)
    component = {"vehicle": "point mass (scensim_batch.pointmass)", "ttc_s": TTC, "decel": DECEL}
    if aeb_predict:   # scensim #354
        component["predict"] = aeb_predict
    if walker_source == "lidar":
        spec = lidar_spec_path()
        component["lidar"] = {"car": LIDAR_CAR, "sensor": LIDAR_SENSOR,
                              "spec_sha256": hashlib.sha256(spec.read_bytes()).hexdigest()}
    kind = f"aeb_ttc ({walker_source}" + (f", predict {aeb_predict})" if aeb_predict else ")")
    return {"pilot": {"kind": kind, "overlays": None,
                      "autoware_overlay": None, "component": component},
            "car": None, "world": world,
            "simulator": {"name": "scensim_batch", "version": commit}, "scensim": commit}


def run(records, scenario, world, out, steps=400, step_time=0.05, walker="walker",
        margin_k=None, anchors=None, ttc_length=None, corridor=None, truth=False,
        descriptors=None, world_path=None, project=None, pose_source=None,
        walker_source="lidar", aeb_predict=None):
    from sim_vehicle_ecu import batch as ecu_batch
    from scensim import truth as T
    from scensim_batch import core
    from scensim_batch.compile import compile_scenario
    from scensim_batch.pointmass import Accel, AebTtc, PointMass
    from scensim_batch.score import ClosestGap
    from scensim_batch.truth import TruthRecorder

    from scensim import search_seats
    from scensim_batch import ego_pose
    walker_source = walker_source or "lidar"
    if walker_source not in WALKER_SOURCES:
        raise SystemExit(f"walker_source {walker_source!r}: one of {', '.join(WALKER_SOURCES)}")
    try:   # issue 227: every record names its seed
        seeds = record_seeds(records)
    except ValueError as e:
        raise SystemExit(str(e)) from None
    try:   # issue 225: the walker's true box only in a debug run; the ego on its sensors (204)
        if walker_source == "truth_debug":
            ego_pose.require_debug(project, WALKER_TRUTH, WALKER_ISSUE)
        pose_source = ego_pose.pose_source(project, pose_source)
    except ValueError as e:
        raise SystemExit(str(e)) from None
    descriptors = search_seats.check_descriptors(descriptors or [])
    behaviours = [d for d in descriptors if d["kind"] == "behaviour"]
    if behaviours and not truth:
        raise SystemExit(f"descriptor {behaviours[0]['name']} ({behaviours[0]['source']}) is "
                         f"measured on the truth export: add --truth (issue 254)")
    if any(d["source"] == "min_ttc" for d in behaviours) and not world_path:
        raise SystemExit("descriptor min_ttc needs the map: the world export (--world)")
    t0 = time.time()
    # the point mass has no camera (scensim #53): the light and the time of day
    # (subset.CAMERA_INPUTS) reach no input of it, so their bindings are played back and named
    # in run.json
    c = compile_scenario(scenario, records, world, camera=False)
    names = [e.name for e in c.entities]
    if walker not in names:
        raise SystemExit(f"{scenario}: no entity {walker!r} (entities: {', '.join(names)})")
    comp = ecu_batch.load_batch(Accel, {}, {}, list(range(c.n)))
    # anchors: the map's resolved anchors, a car-follower's lane (092 K13 step v)
    r = core.BatchRun(c, world, PointMass(c.n), comp, step_time=step_time, anchors=anchors)
    r.reset()
    gap = None
    if walker_source == "lidar":       # issue 225: seats' aeb_ttc's evidence, the lidar gap
        from scensim_batch import lidar as L
        from scensim_batch.seeding import slot_key
        keys = [int(slot_key(s, 0, 0, L.STREAM)) for s in seeds]   # a record's, in any batch
        gap = L.CorridorGap(r, L.LidarSpec.from_vehicle(lidar_spec_path(), LIDAR_SENSOR),
                            seeds=keys, predict=aeb_predict)
    pilot = AebTtc(r, names.index(walker), ego_pose=(
        SensedEgo(r, records, step_time) if pose_source == "sensors" else None), gap=gap,
        predict=aeb_predict)
    # outcome.json names the scenario as the records do (the search spec's written path), so a
    # run's files do not depend on where this checkout is
    paths = {(x.get("scenario") or {}).get("path") for x in records}
    label = paths.pop() if len(paths) == 1 and None not in paths else str(scenario)
    score = ClosestGap(r)
    score.begin(r.obs)
    rec = None
    if truth:
        rec = TruthRecorder(r, step_time=step_time, start_unix=0.0, scenario=label)
        rec.begin(r.obs)
    lane = None
    if ttc_length and corridor is not None:   # the target's lane anchor: its centreline
        ent = c.entities[names.index(walker)]
        name = ((ent.model or {}).get("params") or [{}])[0].get("lane")
        if name not in (anchors or {}):
            raise SystemExit(f"--corridor: {walker!r} holds no lane anchor of --anchors")
        lane = anchors[name]
    ttc = (Ttc(names.index("ego"), names.index(walker), ttc_length, c.n, corridor, lane)
           if ttc_length else None)
    if ttc:
        ttc.add(r.obs)
    k = 0
    for k in range(1, steps + 1):
        obs = r.step(pilot(r.obs), step_time)
        score.record(obs)
        if rec is not None:
            rec.record(obs)
        if ttc:
            ttc.add(obs)
        if all(o != "running" for o in r.outcome()):
            break
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    # each slot's walker decision, the model's own record (092 K11e): what the sloped score
    # reads, in memory here, and beside the truth and the record in an export, so it is
    # recomputable from the saved files
    mrecs = r.models.records().get(walker)
    decisions = None
    if mrecs is not None and all("threshold_logit" in m for m in mrecs):   # the walker's
        decisions = [{"entity": walker, "threshold_logit": m["threshold_logit"],
                      "decision": m["decision"]} for m in mrecs]
    rows = score.rows()
    if margin_k is not None:
        if decisions is None:
            raise SystemExit(f"margin_k: {walker!r} keeps no decision records (the sloped "
                             "score is the gap-acceptance walker's)")
        for x in rows:
            o = x["outcome"]
            if o.get("error"):
                continue
            k_slot = int(o["run"][len("slot_"):].split("_ep")[0])
            sloped = T.slope(o["score"], c.records[k_slot], decisions[k_slot], margin_k,
                             where=o["run"])
            x["outcome"] = {**sloped, **{q: o[q] for q in o if q != "score"}}
    if rec is not None:
        rec.write(out / "truth")
        for k_slot, d in enumerate(decisions or []):
            (out / "truth" / f"slot_{k_slot}_ep0" / "decision.json").write_text(
                json.dumps(d, sort_keys=True) + "\n")
        exported = T.slot_outcomes(out / "truth", margin_k=margin_k)
        # which face of the ego a failure's boxes met through (#411), a label only: read from
        # the export, which has the poses, before the two are held equal
        if [x.get("record") for x in rows] == [x.get("record") for x in exported]:
            for a, b in zip(rows, exported):
                if "strike" in b["outcome"] and "strike" not in a["outcome"]:
                    a["outcome"]["strike"] = b["outcome"]["strike"]
        compare_outcomes(rows, exported)
    # issue 254: what explore reads, after the export's audit (its fields are the batch's)
    system = surrogate_system(world_path, walker_source, aeb_predict)
    values = {x.get("id"): x.get("values") or {} for x in records}
    gt = T._module("gap_trace") if descriptors else None
    for x in rows:
        o = x["outcome"]
        o["system"] = system
        o["debug"] = debug_marks(pose_source, walker_source)   # issues 204, 225, as a seat's
        o["walker_source"] = walker_source
        if aeb_predict:
            o["aeb_predict"] = aeb_predict   # scensim #354
        o["pose_source"] = {"ego": pose_source}
        if descriptors:
            slot = out / "truth" / o["run"]
            try:   # a batch slot's truth is one episode's truth.jsonl (T.slot_outcome)
                traces = [gt.load_trace(slot / "truth.jsonl")]
            except (OSError, ValueError):
                traces = []
            o["descriptors"] = search_seats.descriptors_of(
                slot, {"values": values.get(x.get("record"))}, bool(o.get("error")),
                descriptors, map_dir=world_path, traces=traces)
    if ttc and corridor is not None:   # 092 K13 step v: off M's line is invalid, not judged
        for i, x in enumerate(rows):
            lat = ttc.max_lateral[i]
            x["outcome"]["max_lateral"] = lat
            if lat > corridor:
                x["outcome"].update(error=True, failed=False, invalid=(
                    f"the ego left {walker}'s line: max |lateral| {lat:.3f} m > {corridor} m"))
    (out / "outcomes.jsonl").write_text("".join(json.dumps(x, sort_keys=True) + "\n"
                                                for x in rows))
    ends = r.outcome()
    from scensim_batch.seeding import SCHEME
    summary = {"slots": c.n, "steps": k, "step_time": step_time,
               # issue 227: each slot's seed is its record's (outcomes.jsonl), keyed as
               "seed_scheme": SCHEME,
               "ego": "point mass (scensim_batch.pointmass), aeb_ttc", "runner": "scensim search run --on batch",
               "score": ("closest gap" if margin_k is None else
                         f"sloped: closest gap + {margin_k} m per logit of decision margin"),
               "scored": "in the batch" + (", the export agreeing" if truth else ""),
               "outcomes": {o: ends.count(o) for o in sorted(set(ends))},
               "debug": debug_marks(pose_source, walker_source),
               "pose_source": {"ego": pose_source}, "walker_source": walker_source,
               "failed": sum(1 for x in rows if x["outcome"].get("failed")),
               "errors": sum(1 for x in rows if x["outcome"].get("error")),
               "seconds": round(time.time() - t0, 1),
               # scensim #53: the bindings the camera-less point mass plays back, by name
               "played_back": list(c.verdict.played_back if c.verdict is not None else [])}
    if ttc:   # 092 K13 step v: a secondary output, not the failure
        mins = ttc.minimum()
        (out / "ttc.jsonl").write_text("".join(json.dumps({"slot": i, "min_ttc": v}) + "\n"
                                               for i, v in enumerate(mins)))
        summary["min_ttc_under_1s"] = sum(1 for v in mins if v is not None and v < 1.0)
        if corridor is not None:
            summary["invalid"] = sum(1 for x in rows if x["outcome"].get("invalid"))
            summary["failed"] = sum(1 for x in rows if x["outcome"].get("failed"))
            summary["errors"] = sum(1 for x in rows if x["outcome"].get("error"))
            valid = [x for x in rows if not x["outcome"].get("error")]
            if valid:   # 092 K13 step v: the smallest closest gap, a secondary output
                low = min(valid, key=lambda x: x["outcome"]["score"])
                summary["min_closest_gap"] = {"gap": low["outcome"]["score"],
                                              "record": low.get("record")}
            (out / "outcomes.jsonl").write_text("".join(json.dumps(x, sort_keys=True) + "\n"
                                                        for x in rows))
    (out / "run.json").write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")
    return summary


class Ttc:
    """092 K13 step v's secondary output: each slot's minimum time to collision of the ego
    behind `target` on one lane, (centre distance - length) / closing speed while closing; the
    two boxes share their length and centre offset (the case's cars). None: never closing.
    With `corridor` (m) and `lane` (a resolved lane anchor), also each slot's largest |lateral|
    of the ego from the target's line, the difference of their signed offsets from the lane's
    centreline (the target's own heading swings a few degrees as it corrects toward the
    centreline, which across its heading at tens of metres reads as metres), and the TTC only
    while that is within the corridor (133's guard)."""

    def __init__(self, ego, target, length, n, corridor=None, lane=None):
        import numpy as np
        self.e, self.t, self.length = ego, target, float(length)
        self.corridor = corridor
        self.best = [None] * n
        self.max_lateral = [0.0] * n
        if lane is not None:
            x, y = np.asarray(lane["x"], float), np.asarray(lane["y"], float)
            keep = np.r_[True, np.hypot(np.diff(x), np.diff(y)) > 1e-9]
            self.ax, self.ay = x[keep][:-1], y[keep][:-1]
            self.dx, self.dy = np.diff(x[keep]), np.diff(y[keep])
            self.l2 = self.dx ** 2 + self.dy ** 2

    def offset(self, px, py):
        """Signed offsets [N] of points from the lane's centreline (left positive)."""
        import numpy as np
        px, py = np.asarray(px, float)[:, None], np.asarray(py, float)[:, None]
        tt = np.clip(((px - self.ax) * self.dx + (py - self.ay) * self.dy) / self.l2, 0.0, 1.0)
        qx, qy = self.ax + tt * self.dx, self.ay + tt * self.dy
        d = np.hypot(px - qx, py - qy)
        k = np.argmin(d, axis=1)
        r = np.arange(len(k))
        side = np.sign(self.dx[k] * (py[r, 0] - self.ay[k]) - self.dy[k] * (px[r, 0] - self.ax[k]))
        return side * d[r, k]

    def add(self, obs):
        import math
        x, y, v = obs["x"], obs["y"], obs["v"]
        lats = None
        if self.corridor is not None:
            col = lambda a, j: a[:, j].detach().cpu().numpy()   # noqa: E731
            lats = abs(self.offset(col(x, self.e), col(y, self.e))
                       - self.offset(col(x, self.t), col(y, self.t)))
        for i in range(len(self.best)):
            dx, dy = float(x[i, self.e] - x[i, self.t]), float(y[i, self.e] - y[i, self.t])
            lat = float(lats[i]) if lats is not None else 0.0
            self.max_lateral[i] = max(self.max_lateral[i], lat)
            if self.corridor is not None and lat > self.corridor:
                continue
            gap = math.hypot(dx, dy) - self.length
            closing = float(v[i, self.e] - v[i, self.t])
            if closing > 1e-9:
                tt = max(gap, 0.0) / closing
                if self.best[i] is None or tt < self.best[i]:
                    self.best[i] = tt

    def minimum(self):
        return list(self.best)


STAGE_ONLY = ("--out without --record: a stage's outcomes go beside it "
              "(<dir>/<stage>.out.jsonl); --out is where --record's rerun goes")


class Refused(ValueError):
    pass


def _records_by_id(d, ids):
    """The records of the search directory `d` named `ids`, from any of its stages, in order."""
    from scensim import search_seats
    search_seats.current_stage(d)   # a search directory, or refused by name
    state = json.loads((Path(d) / "state.json").read_text())
    found = {}
    for g in state.get("generations") or []:
        for x in (Path(d) / g["records"]).read_text().splitlines():
            if x.strip():
                r = json.loads(x)
                found.setdefault(r["id"], r)
    missing = [i for i in ids if i not in found]
    if missing:
        raise Refused(f"{d}: no record {', '.join(missing)} in any stage")
    return [found[i] for i in ids]


def scenario_of(records, project, d=None):
    """The scenario file every record names, checked against its sha256: found from
    `project`, else beside the spec of the search directory `d` (the path is as the spec
    wrote it)."""
    from scensim import sampled
    named = {((r.get("scenario") or {}).get("path"), (r.get("scenario") or {}).get("sha256"))
             for r in records}
    if len(named) != 1:
        raise Refused(f"the records name {len(named)} scenarios; a batch compiles one")
    bases = [Path(project)]
    if d is not None:
        spec = json.loads((Path(d) / "state.json").read_text()).get("spec")
        if spec:
            bases.append((Path(d) / spec).resolve().parent)
    first = None
    for base in bases:
        try:
            return sampled.replay_scenario(records[0], base)
        except sampled.SampleRefused as e:
            if "has changed" in str(e):
                raise Refused(str(e)) from None
            first = first or e
    raise Refused(str(first))


def check_requirements(names):
    """The batch scores the closest gap, no_contact at scale 1: any other is refused."""
    if list(names or ["no_contact"]) != ["no_contact"]:
        raise Refused(f"--requirement {' '.join(names)}: the batch scores no_contact alone (the "
                      f"closest gap, scale 1); the gate over other requirements is the seats'")


def run_stage(d, project, world_path, descriptors=(), host=None, records_ids=None,
              out_dir=None, **kw):
    """Run the stage of the search directory `d` on the batch (or, with `records_ids`, those
    records of it into `out_dir`; or, `d` a records file, its records into `out_dir`); the
    path of the outcomes written. `kw`: run()'s settings."""
    import os
    import socket
    from scensim import search_seats
    from scensim_batch.world_lanelet import LaneletWorld
    d = Path(d)
    if d.is_file():   # records outside a search (a failures file): into --out
        if out_dir is None:
            raise Refused(f"{d}: a records file, not a search directory; give --out DIR")
        records = [json.loads(x) for x in d.read_text().splitlines() if x.strip()]
        if records_ids:
            have = {r["id"]: r for r in records}
            missing = [i for i in records_ids if i not in have]
            if missing:
                raise Refused(f"{d}: no record {', '.join(missing)}")
            records = [have[i] for i in records_ids]
        stage, batch_dir = None, Path(out_dir)
    elif records_ids:
        if out_dir is None:
            raise Refused("--record needs --out DIR: a rerun is not the stage's outcomes")
        records, stage = _records_by_id(d, records_ids), None
        batch_dir = Path(out_dir)
    else:
        if out_dir is not None:
            raise Refused(STAGE_ONLY)
        stage, records = search_seats.current_stage(d)
        out = d / f"{stage}.out.jsonl"
        if out.exists():
            raise Refused(f"{out}: the stage has its outcomes; step the search "
                          f"(scensim-sample search next {d} --outcomes {out})")
        batch_dir = d / f"{stage}.batch"
    if batch_dir.exists() and any(batch_dir.iterdir()):
        raise Refused(f"{batch_dir}: not empty (a run stopped half way: remove it, then run "
                      f"again)")
    descriptors = search_seats.descriptors_for(d.parent if d.is_file() else d,
                                               list(descriptors) or None)
    scenario = scenario_of(records, project, None if d.is_file() else d)
    world = LaneletWorld.load(world_path)
    try:
        run(records, scenario, world, batch_dir, descriptors=descriptors, world_path=world_path,
            project=str(project), **kw)
    except SystemExit as e:   # run()'s refusals, by name
        if isinstance(e.code, str):
            raise Refused(e.code) from None
        raise
    if stage is None:
        return batch_dir / "outcomes.jsonl"
    host = host or socket.gethostname()
    truth = (batch_dir / "truth").is_dir()
    lines = []
    for x in [json.loads(v) for v in (batch_dir / "outcomes.jsonl").read_text().splitlines()
              if v.strip()]:
        rd = batch_dir / "truth" / x["outcome"]["run"] if truth else batch_dir
        lines.append({"record": x["record"], "run_dir": str(rd.resolve()),
                      "stream": search_seats.STREAM, "host": host, "seat": None,
                      "outcome": x["outcome"]})
    tmp = out.with_name(out.name + ".tmp")
    tmp.write_text("".join(json.dumps(x, sort_keys=True) + "\n" for x in lines))
    os.replace(tmp, out)
    return out


SEATS_OPTIONS = ("testbench", "seat", "logs", "map_dir")


def main_stage(args, out=None) -> int:
    """`scensim search run <dir> --on batch ...` (search_seats.main's parsed `args`)."""
    out = out or sys.stdout
    try:
        for name in SEATS_OPTIONS:
            if getattr(args, name, None) is not None:
                flag = "--" + name.replace("_", "-")
                raise Refused(f"{flag} is the seats': the batch runs no stack"
                              + (" (its map is --world)" if name == "map_dir" else ""))
        check_requirements(args.requirement)
        if args.world is None:
            raise Refused("--on batch needs --world, the map export (.json)")
        kw = {k: getattr(args, k) for k in ("anchors", "steps", "step_time", "walker",
                                            "margin_k", "ttc_length", "corridor", "truth",
                                            "walker_source", "pose_source", "aeb_predict")
              if getattr(args, k) not in (None, False)}
        if "anchors" in kw:
            kw["anchors"] = json.loads(Path(kw["anchors"]).read_text())["anchors"]
        path = run_stage(args.dir, Path(args.project or "."), args.world,
                         descriptors=args.descriptor or (), records_ids=args.record,
                         out_dir=args.out, **kw)
    except (Refused, ValueError) as e:
        sys.stderr.write(f"scensim search: refused: {e}\n")
        return 3
    out.write(f"outcomes {path}\n")
    return 0
