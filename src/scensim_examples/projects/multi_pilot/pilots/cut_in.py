"""cut_in: a pilot of kind `command`, a small agent on the scensim_agent SDK.

scensim starts it per run (``lifetime: run``) as

    python3 <project>/pilots/cut_in.py --relay <url> --entity cut_in --seed <n> --run-dir <dir>

It drives the scenario's ``cut_in`` car as the SDK's simple pilot does, on the car's own
sensors: its pose from the GNSS fix, the receiver's heading and the velocity report, its
route on the lanelet map. It adds one policy of its own: when the scenario gives it its goal,
it waits at the stop line until the ego comes within ``trigger_m`` of it, then turns into the
ego's road just ahead of it.

It knows where the ego is the way a car with a V2V radio would: from the pose the ego's own
agent reports through the relay (for an Autoware ego, Autoware's localisation estimate), never
from the simulator. The trigger distance is ``--trigger-m`` (default 40 m) plus a jitter of up
to 5 m drawn from the run's seed, so a suite's repetitions differ and each one can be repeated
exactly. What it chose is written to ``<run dir>/logs/pilot-cut_in/cut_in.json`` (kept with
the logs: ``logging.keep``).
"""
import json
import math
import os
import random
import sys
import time
from pathlib import Path

import scensim_agent
from scensim_agent import protocol as P
from scensim_agent.adapters.simple_pilot import SimplePilotAgent

JITTER_M = 5.0
ASK_EVERY_S = 0.2   # how often it asks the relay where the ego is (simulation time)


class CutIn(SimplePilotAgent):
    """The simple pilot, holding its goal until the ego says it is close enough."""

    name = "cut_in"

    def __init__(self, config=None):
        config = dict(config or {})
        config.setdefault("max_speed_kmh", 25.0)
        super().__init__(config)
        self.ego_entity = str(self.config.get("ego_entity", "ego"))
        if self.ego_entity == self.entity and ("ego_entity" in self.config
                                               or self.config.get("world") != "fake"):
            raise ValueError(f"cut_in: ego_entity {self.ego_entity!r} is this pilot's own "
                             "entity: give --entity (its car) and ego_entity (the ego's)")
        rng = random.Random(self.seed)
        self.trigger_m = (float(self.config.get("trigger_m", 40.0))
                          + rng.uniform(-JITTER_M, JITTER_M))
        self.pending = None   # (goal, waypoints) held until the ego is close
        self.ego_source = None   # the relay (a Commander); set on first use
        self._asked_at = None
        self._write({"triggered": False})

    # -- the policy ------------------------------------------------------------------------
    def _write(self, what: dict):
        if not self.run_dir:
            return
        try:
            out = {"entity": self.entity, "seed": self.seed, "trigger_m": self.trigger_m, **what}
            d = Path(self.run_dir, "logs", f"pilot-{self.entity}")
            d.mkdir(parents=True, exist_ok=True)
            (d / "cut_in.json").write_text(json.dumps(out, indent=1) + "\n")
        except OSError as e:
            self.log.warning(f"cannot write cut_in.json in {self.run_dir}: {e}")

    def _v2v(self):
        if self.ego_source is None:
            from scensim_agent.commander import Commander
            relay = (self.config.get("relay") or os.environ.get("SCENSIM_RELAY")
                     or scensim_agent.DEFAULT_RELAY)
            self.ego_source = Commander(relay, name=f"{self.entity}-v2v", timeout=2.0)
        return self.ego_source

    def ego_pose(self):
        """The pose the ego's agent last reported through the relay, or None."""
        try:
            reply = self._v2v().query(self.ego_entity)
        except Exception as e:   # the relay away for a moment: ask again next time
            self.log.debug(f"no ego pose from the relay: {e}")
            return None
        return ((reply or {}).get("state") or {}).get("pose")

    def ego_distance(self):
        """Metres from this car (its own estimate) to the ego (the ego's report), or None."""
        me, ego = self.world.state(), self.ego_pose()
        if me is None or ego is None:
            return None
        return math.hypot(ego["x"] - me.x, ego["y"] - me.y)

    def _go(self, why: str):
        goal, waypoints = self.pending
        self.pending = None
        self.log.info(f"cut in: {why}")
        self._write({"triggered": True, "why": why, "t_wall": time.time()})
        super().on_goal(goal, waypoints)

    def _tick(self, now):
        if self.pending is not None and (self._asked_at is None
                                         or now - self._asked_at >= ASK_EVERY_S - 1e-9):
            self._asked_at = now
            d = self.ego_distance()
            if d is not None and d <= self.trigger_m:
                self._go(f"the ego reported itself {d:.1f} m away "
                         f"(trigger {self.trigger_m:.1f} m)")
        super()._tick(now)

    # -- hooks -----------------------------------------------------------------------------
    def on_reset(self, ep):
        self.pending = None
        self._asked_at = None
        super().on_reset(ep)

    def on_goal(self, goal, waypoints):
        self.plan(goal, waypoints)   # refuse an unreachable goal now, not at the trigger
        with self._ctl:
            self.pending = (goal, list(waypoints))
            self.mode = "hold"
        self.report(P.DRIVING, detail=f"waiting for the ego within {self.trigger_m:.0f} m")
        self.log.info(f"goal ({goal['x']:.1f}, {goal['y']:.1f}) held until the ego is within"
                      f" {self.trigger_m:.1f} m")

    def on_stop(self):
        self.pending = None
        super().on_stop()

    def close(self):
        if self.ego_source is not None and hasattr(self.ego_source, "close"):
            self.ego_source.close()
        super().close()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    # --trigger-m is this pilot's own; the rest are the SDK's (--relay, --entity, --seed,
    # --run-dir, --config, --log-level). --relay is also where it asks after the ego.
    trigger = None
    if "--trigger-m" in argv:
        i = argv.index("--trigger-m")
        trigger = float(argv[i + 1])
        del argv[i:i + 2]
    relay = argv[argv.index("--relay") + 1] if "--relay" in argv else None

    class Configured(CutIn):
        def __init__(self, config=None):
            config = dict(config or {})
            if trigger is not None:
                config["trigger_m"] = trigger
            if relay is not None:
                config.setdefault("relay", relay)
            super().__init__(config)

    Configured.__name__ = "CutIn"
    return scensim_agent.main(Configured, argv)


if __name__ == "__main__":
    sys.exit(main())
