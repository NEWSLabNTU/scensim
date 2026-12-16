"""A pilot in lockstep (scensim #201 part a): its commands frame-synchronous with the tick.

With ``pilots.<entity>.lockstep: true`` (CARLA, the ``simple`` kind, ``lifetime: run``):

- the world server's tick gate is on (the stack's, as for an attachment in lockstep);
- acb follows it: for each frame it waits, up to ``ACB_CONTROL_WAIT_MS``, for the control the
  pilot stamped with that frame, applies it synchronously, then answers the gate, which holds
  the next tick until then (acb_bridge's ``tick_gate``, ``pilot_lockstep.rs``);
- the pilot computes once per frame on the frame's inputs, waiting up to
  ``PILOT_INPUT_WAIT_MS`` for them, and stamps its command with the frame's stamp, named by
  acb's velocity report, whatever the pose source
  (scensim_agent's simple_pilot, ``lockstep``).

The waits are ordered, each inside the next: the pilot's input wait < acb's control wait <
the gate's ``tick_gate_timeout_ms``. Otherwise a late input became a gate miss before acb
could count its own, blaming the wrong hop. The gate waits once per SSv2 step, so lockstep
needs one CARLA tick per step (a substep's tick would go ahead unanswered).

Each side writes a JSON line per frame into the run's directory (``ACB_LOG``, ``PILOT_LOG``);
``summary`` reads them into the result's ``pilots.<entity>.lockstep``, and any miss makes the
run an error run of kind ``pilot_lag``.
"""
import json
import math
from pathlib import Path

PILOT_INPUT_WAIT_MS = 300.0
ACB_CONTROL_WAIT_MS = 600.0
GATE_TIMEOUT_MS_DEFAULT = 1000.0      # scensim_carla_world's tick_gate_timeout_ms default
# the server's own defaults for a key its file leaves out (scensim_core config.rs): no
# carla_tick_seconds is `substeps` ticks
WORLD_DEFAULTS = {"substeps": 2, "carla_tick_seconds": None,
                  "tick_gate_timeout_ms": GATE_TIMEOUT_MS_DEFAULT}
# the installed scensim_carla_world.yaml's, for when no file can be found (scensim not
# installed: the server would read that file); test_lockstep holds them to the file
SHIPPED = {**WORLD_DEFAULTS, "carla_tick_seconds": 0.05}
ACB_LOG = "lockstep-acb-{entity}.jsonl"
PILOT_LOG = "lockstep-pilot-{entity}.jsonl"


def world_settings(project: Path, world: dict, share=None) -> dict:
    """The CARLA world server's settings lockstep depends on: ``substeps``,
    ``carla_tick_seconds``, ``tick_gate_timeout_ms``, from the testbench's
    ``world.world_config_file``, else the installed ``scensim_carla_world.yaml`` (``share``,
    found by ament when None). A key the file leaves out is the server's default
    (``WORLD_DEFAULTS``: no tick is ``substeps``); with no file found, the shipped file's
    values (``SHIPPED``)."""
    out = dict(WORLD_DEFAULTS)
    path = None
    if (world or {}).get("world_config_file"):
        path = Path(world["world_config_file"])
        if not path.is_absolute():
            path = Path(project) / path
    else:
        if share is None:
            try:
                from ament_index_python.packages import get_package_share_directory
                share = get_package_share_directory("scensim_carla_world")
            except Exception:
                share = None
        if share is not None:
            path = Path(share) / "config" / "scensim_carla_world.yaml"
    if path is None or not path.is_file():
        return dict(SHIPPED)
    try:
        import yaml
        doc = yaml.safe_load(path.read_text()) or {}
    except Exception:
        doc = {}
    if isinstance(doc, dict):
        for k in out:
            if isinstance(doc.get(k), (int, float)) and not isinstance(doc.get(k), bool):
                out[k] = float(doc[k])
    return out


def ticks_per_step(frame_rate: float, settings: dict) -> int:
    """The world server's CARLA ticks per SSv2 step (scensim_core config.rs
    ``ticks_per_frame``): round(step / carla_tick_seconds), at least 1, when the tick is set
    and positive, else ``substeps`` (absent, null or 0, as the server reads it)."""
    step = 1.0 / float(frame_rate)
    tick = float(settings.get("carla_tick_seconds") or 0.0)
    if tick > 0:
        return max(1, int(round(step / tick)))
    return max(1, int(settings.get("substeps") or 1))


def order_problem(settings: dict):
    """The waits out of order, as text, or None."""
    gate = float(settings["tick_gate_timeout_ms"])
    if not PILOT_INPUT_WAIT_MS < ACB_CONTROL_WAIT_MS < gate:
        return (f"the pilot's input wait {PILOT_INPUT_WAIT_MS:g} ms < acb's control wait "
                f"{ACB_CONTROL_WAIT_MS:g} ms < the gate's tick_gate_timeout_ms {gate:g} ms "
                "does not hold")
    return None


def _lines(path: Path) -> list:
    out = []
    try:
        text = Path(path).read_text()
    except OSError:
        return out
    for line in text.splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            continue
    return out


def _pct(values, q):
    if not values:
        return None
    v = sorted(values)
    return round(v[min(len(v) - 1, max(0, math.ceil(q * len(v)) - 1))], 3)


def summary(run_dir: Path, entity: str):
    """``{frames, misses, not_started, input_misses, command_late, wait_ms: {p50, p95, max}}``
    from the two logs, or None when acb wrote none. ``not_started``: frames acb answered before
    the pilot's first control (it joins the gate when its vehicle session starts), not misses.
    ``command_late``: held goals that took effect after the frame the storyboard's start named
    (scensim #201 item 3)."""
    acb = _lines(Path(run_dir) / ACB_LOG.format(entity=entity))
    pilot = _lines(Path(run_dir) / PILOT_LOG.format(entity=entity))
    if not acb:
        return None
    waits = [float(r.get("wait_ms", 0.0)) for r in acb]
    return {"frames": len(acb),
            "misses": sum(1 for r in acb if r.get("miss")),
            "not_started": sum(1 for r in acb if r.get("not_started")),
            "input_misses": sum(1 for r in pilot if r.get("late")),
            "command_late": sum(1 for r in pilot if r.get("command_late")),
            "wait_ms": {"p50": _pct(waits, 0.5), "p95": _pct(waits, 0.95),
                        "max": round(max(waits), 3)}}


def lag_message(entity: str, block, initialized: bool = True):
    """A run's ``pilot_lag`` error message for this pilot's block, or None when it kept step:
    every frame's control applied before the frame was answered, on that frame's inputs. No
    block is lag only once SSv2 initialized (``initialized``): a run that died before then
    keeps its own error kind."""
    if block is None and not initialized:
        return None
    if block is None:
        return (f"lockstep: {entity}: acb wrote no frame log, so no frame was answered in "
                "lockstep")
    if block["misses"] or block["input_misses"]:
        return (f"lockstep: {entity}: {block['misses']} of {block['frames']} frames without "
                f"their control within {ACB_CONTROL_WAIT_MS:g} ms, {block['input_misses']} "
                f"computed on late inputs (waits p95 {block['wait_ms'].get('p95')} ms)")
    return None
