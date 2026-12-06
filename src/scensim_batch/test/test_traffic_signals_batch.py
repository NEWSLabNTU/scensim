"""092 K2.3 signals, the torch form: every slot's stop flags, per light, held to the scalar
reference (traffic_signals.SignalState, Controller, TrafficSignals) slot by slot."""
import random
import unittest

from scensim_batch import traffic_signals as T

try:
    import torch
except ImportError:                 # torch absent: the lane's other suites still run
    torch = None

EXPORT = {"light_ways": [10, 11, 12, 13],
          "traffic_lights": {"100": {"lights": [10, 11], "stop_line": None, "bulbs": []},
                             "101": {"lights": [12], "stop_line": None, "bulbs": []},
                             "102": {"lights": [13], "stop_line": None, "bulbs": []}}}
LIGHTS = EXPORT["light_ways"]


def controllers():
    """A fresh scalar description: R cycles, C follows R with a delay, F is free with an
    unbounded last phase and two states of one light that add up."""
    def c(name, phases, delay=float("nan"), reference=""):
        return T.Controller(name, [T.Phase(n, d, s) for n, d, s in phases], delay, reference)
    return [
        c("R", [("go", 2.0, [("100", "green")]), ("amber", 0.5, [("100", "amber")]),
                ("stop", 1.5, [("100", "red"), ("101 v2i", "red")])]),
        c("C", [("stop", 2.5, [("101", "red")]), ("go", 1.5, [("101", "green")])], 0.7, "R"),
        c("F", [("a", 1.0, [("13", "green left"), ("13", "red")]), ("b", float("inf"), [("13", "green")])]),
    ]


def scalar_stop(state):
    return [state.requires_stop(light) for light in LIGHTS]


@unittest.skipIf(torch is None, "torch is not importable here")
class Batch(unittest.TestCase):
    def check(self, n, steps, dt, start, events):
        """`start[k]`: the tick slot k's episode starts (its clock 0); `events[(tick, k)]`:
        ("jump", controller, phase) or ("set", id, state), run after that tick's evaluate."""
        refs = []
        for _ in range(n):
            st = T.SignalState(EXPORT)
            refs.append((st, T.TrafficSignals(controllers(), st)))
        b = T.BatchSignals(controllers(), EXPORT, n)
        self.assertEqual(b.lights, LIGHTS)
        for tick in range(steps):
            live = [tick >= start[k] for k in range(n)]
            now = [(tick - start[k]) * dt if live[k] else 0.0 for k in range(n)]
            mask = torch.tensor(live)
            b.reset(torch.tensor([tick == start[k] for k in range(n)]))
            b.evaluate(torch.tensor(now, dtype=torch.float64), mask)
            for k in range(n):
                if live[k]:
                    refs[k][1].evaluate(now[k])
            for (et, k), ev in events.items():
                if et != tick or not live[k]:
                    continue
                go = torch.zeros(n, dtype=torch.bool)
                go[k] = True
                if ev[0] == "jump":
                    b.jump(ev[1], ev[2], torch.tensor(now, dtype=torch.float64), go)
                    refs[k][1].jump(ev[1], ev[2], now[k])
                else:
                    b.set(ev[1], ev[2], go)
                    refs[k][0].set(T.TrafficSignalState(ev[1], ev[2]).id, ev[2])
            got = b.stop.tolist()
            for k in range(n):
                if live[k]:
                    self.assertEqual(got[k], scalar_stop(refs[k][0]), f"tick {tick} slot {k}")

    def test_cycles_match_the_scalar_slot_by_slot(self):
        # slots start at different ticks, so their controllers are out of phase
        self.check(n=4, steps=200, dt=0.05, start=[0, 3, 17, 40], events={})

    def test_jumps_and_state_actions_per_slot(self):
        rnd = random.Random(7)
        events = {}
        for _ in range(30):
            tick, k = rnd.randrange(200), rnd.randrange(4)
            events[(tick, k)] = rnd.choice([
                ("jump", "R", rnd.choice(["go", "amber", "stop"])),
                ("jump", "C", rnd.choice(["stop", "go"])),
                ("jump", "F", rnd.choice(["a", "b"])),
                ("set", rnd.choice(["100", "12", "13"]), rnd.choice(["red", "green", "amber, left"])),
            ])
        self.check(n=4, steps=200, dt=0.05, start=[0, 1, 9, 33], events=events)

    def test_arrow_states_keep_ssv2s_stop_rule(self):
        # the flag is requires_stop of the state's bulbs: a red circle with a green arrow stops,
        # a red arrow alone does not; an add of an arrow to a red light keeps it stopping
        b = T.BatchSignals(controllers(), EXPORT, 3)
        go = torch.tensor([True, False, False])
        b.set("12", "red, green left", go)
        b.set("12", "red left", torch.tensor([False, True, False]))
        b.set("12", "red right, yellow up", torch.tensor([False, False, True]))
        self.assertEqual(b.stop[:, LIGHTS.index(12)].tolist(), [True, False, False])

    def test_reset_restarts_a_slot_alone(self):
        b = T.BatchSignals(controllers(), EXPORT, 2)
        b.reset(torch.tensor([True, True]))
        b.evaluate(torch.tensor([0.0, 0.0], dtype=torch.float64), torch.tensor([True, True]))
        b.set("12", "red", torch.tensor([True, True]))
        b.reset(torch.tensor([True, False]))
        self.assertEqual(b.stop[:, LIGHTS.index(12)].tolist(), [False, True])

    def test_an_unknown_phase_or_controller_is_refused_at_compile(self):
        b = T.BatchSignals(controllers(), EXPORT, 1)
        with self.assertRaisesRegex(T.SignalSyntaxError, '"nope" is not declared in TrafficSignalController "R"'):
            b.jump_index("R", "nope")
        # SSv2's scope lookup fails at the action's start; the batch refuses it when compiled
        with self.assertRaisesRegex(T.SignalSyntaxError, "no TrafficSignalController named 'Q'"):
            b.jump_index("Q", "go")


if __name__ == "__main__":
    unittest.main()
