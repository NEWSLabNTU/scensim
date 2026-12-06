"""092 K2.3 signals, the scalar state model: SSv2's traffic light (traffic_simulator
traffic_lights/traffic_light.{hpp,cpp}, traffic_lights_base.cpp, utils/traffic_lights.cpp at the
pin f8f3a1a4), ported. No torch, no lanelet2."""
import unittest

from scensim_batch import traffic_signals as T

RED = ("red", "solidOn", "circle")


class Bulbs(unittest.TestCase):
    def test_defaults_are_green_solid_on_circle(self):
        self.assertEqual(T.parse_bulb("red"), (T.RED, T.SOLID_ON, T.CIRCLE))
        self.assertEqual(T.parse_bulb("flashing"), (T.GREEN, T.FLASHING, T.CIRCLE))
        self.assertEqual(T.parse_bulb("left"), (T.GREEN, T.SOLID_ON, T.LEFT))
        self.assertEqual(T.parse_bulb("yellow flashing circle"), (T.YELLOW, T.FLASHING, T.CIRCLE))

    def test_aliases(self):
        self.assertEqual(T.parse_bulb("amber"), T.parse_bulb("yellow"))
        self.assertEqual(T.parse_bulb("Red"), T.parse_bulb("red"))
        self.assertEqual(T.parse_bulb("Blank"), T.parse_bulb("solidOff"))
        self.assertEqual(T.parse_bulb("none"), T.parse_bulb("solidOff"))
        self.assertEqual(T.parse_bulb("straight"), T.parse_bulb("up"))

    def test_unknown_alone_is_the_colour(self):
        # the colour group comes first in SSv2's pattern, so a lone "unknown" is a colour
        self.assertEqual(T.parse_bulb("unknown"), (T.UNKNOWN_COLOR, T.SOLID_ON, T.CIRCLE))

    def test_a_bad_bulb_is_ssv2s_syntax_error(self):
        with self.assertRaisesRegex(T.SignalSyntaxError, 'Invalid traffic light state "purple" given'):
            T.parse_bulb("purple")


class States(unittest.TestCase):
    def test_a_state_is_a_set_of_bulbs(self):
        self.assertEqual(T.parse_state("red, green left"),
                         frozenset({T.parse_bulb("red"), T.parse_bulb("green left")}))
        self.assertEqual(T.parse_state("red,red"), frozenset({T.parse_bulb("red")}))
        self.assertEqual(T.parse_state(""), frozenset())

    def test_a_one_character_state_does_not_split(self):
        # set()'s split pattern needs two word characters to start a head
        with self.assertRaisesRegex(T.SignalSyntaxError, 'Invalid traffic light state "x" given'):
            T.parse_state("x")

    def test_ssv2s_own_stop_cases(self):
        """traffic_simulator test_traffic_lights_internal_common.cpp 161-175."""
        self.assertFalse(T.requires_stop(T.parse_state("green")))
        self.assertTrue(T.requires_stop(T.parse_state("yellow")))
        self.assertFalse(T.requires_stop(T.parse_state("yellow flashing circle")))
        self.assertTrue(T.requires_stop(T.parse_state("red")))

    def test_arrows_off_and_empty_do_not_stop(self):
        for s in ("red left", "red solidOff", "", "green, red flashing"):
            self.assertFalse(T.requires_stop(T.parse_state(s)), s)
        self.assertTrue(T.requires_stop(T.parse_state("green left, amber")))


EXPORT = {"light_ways": [10, 11, 12],
          "traffic_lights": {"100": {"lights": [10, 11], "stop_line": None, "bulbs": []},
                             "101": {"lights": [12], "stop_line": None, "bulbs": []}}}


class Lights(unittest.TestCase):
    def test_an_element_id_sets_all_its_lights(self):
        s = T.SignalState(EXPORT)
        s.set(100, "red")
        self.assertTrue(s.requires_stop(10) and s.requires_stop(11))
        self.assertFalse(s.requires_stop(12))

    def test_set_clears_then_adds_and_add_combines(self):
        s = T.SignalState(EXPORT)
        s.set(10, "red")
        s.set(10, "green")
        self.assertEqual(s.bulbs(10), T.parse_state("green"))
        s.add(10, "red left")
        self.assertEqual(s.bulbs(10), T.parse_state("green, red left"))
        s.clear(10)
        self.assertEqual(s.bulbs(10), frozenset())

    def test_any_other_id_is_ssv2s_error(self):
        with self.assertRaisesRegex(ValueError, "Given lanelet ID 999 is neither a traffic light ID "
                                                "not a traffic relation ID."):
            T.SignalState(EXPORT).set(999, "red")

    def test_a_light_never_set_has_no_bulbs(self):
        self.assertEqual(T.SignalState(EXPORT).bulbs(12), frozenset())
        self.assertFalse(T.SignalState(EXPORT).requires_stop(12))


def ctrl(name, phases, delay=float("nan"), reference=""):
    return T.Controller(name, [T.Phase(n, d, states) for n, d, states in phases], delay, reference)


def run(signals, state, times, light=10):
    """The light's bulbs after each evaluate."""
    out = []
    for t in times:
        signals.evaluate(t)
        out.append(state.bulbs(light))
    return out


class Controllers(unittest.TestCase):
    """openscenario_interpreter syntax/traffic_signal_controller.cpp, phase.cpp,
    traffic_signals.cpp, traffic_signal_controller_action.cpp."""

    def test_phases_advance_on_duration_and_a_cycle_ends_with_one_evaluate_without_a_phase(self):
        st = T.SignalState(EXPORT)
        sig = T.TrafficSignals([ctrl("C", [("A", 2.0, [("10", "red")]), ("B", 1.0, [("10", "green")])])], st)
        red, green, none = T.parse_state("red"), T.parse_state("green"), frozenset()
        got = run(sig, st, [0.0, 0.5, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.5])
        # 0: the first evaluate enters A; 2.0: duration <= elapsed (2.0 <= 2.0), B; 3.0: past the
        # last phase, no phase (B's states cleared); 3.5: A again; 5.5: B (A began at 3.5)
        self.assertEqual(got, [red, red, red, green, green, none, red, red, green])

    def test_a_phase_without_duration_never_ends(self):
        st = T.SignalState(EXPORT)
        sig = T.TrafficSignals([ctrl("C", [("A", float("inf"), [("10", "red")])])], st)
        self.assertEqual(run(sig, st, [0.0, 1e6]), [T.parse_state("red")] * 2)

    def test_entering_a_phase_clears_the_last_ones_states_then_adds_its_own(self):
        st = T.SignalState(EXPORT)
        sig = T.TrafficSignals([ctrl("C", [("A", 1.0, [("10", "red"), ("11", "red")]),
                                           ("B", 1.0, [("10", "green"), ("10", "red left")])])], st)
        sig.evaluate(0.0)
        sig.evaluate(1.0)
        self.assertEqual(st.bulbs(10), T.parse_state("green, red left"))   # two states of one id add
        self.assertEqual(st.bulbs(11), frozenset())                        # A's other light cleared

    def test_a_referenced_controller_starts_delay_after_strictly(self):
        st = T.SignalState(EXPORT)
        c1 = ctrl("C1", [("A", 2.0, [("11", "red")]), ("B", 2.0, [("11", "green")])])
        c2 = ctrl("C2", [("A", 2.0, [("10", "red")]), ("B", 2.0, [("10", "green")])], 1.0, "C1")
        sig = T.TrafficSignals([c1, c2], st)
        got = run(sig, st, [0.0, 0.5, 1.0, 1.5, 2.0])
        # C1 begins at 0 and sets C2's begin to 1.0; C2 begins at the first evaluate after 1.0
        self.assertEqual(got, [frozenset()] * 3 + [T.parse_state("red")] * 2)

    def test_jump_to_the_first_phase_notifies_the_followers(self):
        st = T.SignalState(EXPORT)
        c1 = ctrl("C1", [("A", 5.0, [("11", "red")]), ("B", 5.0, [("11", "green")])])
        c2 = ctrl("C2", [("A", 5.0, [("10", "red")]), ("B", 5.0, [("10", "green")])], 0.5, "C1")
        sig = T.TrafficSignals([c1, c2], st)
        sig.evaluate(0.0)            # C1 begins: C2 at 0.5
        sig.evaluate(1.0)            # C2 begins
        sig.jump("C1", "A", 2.0)     # back to the first phase: C2's begin is 2.5 again
        sig.evaluate(2.4)
        self.assertEqual(st.bulbs(10), T.parse_state("red"))   # C2 still in its A (began at 1.0)
        sig.jump("C2", "B", 2.4)
        sig.evaluate(3.0)            # 2.5 < 3.0: C2 back to its first phase
        self.assertEqual(st.bulbs(10), T.parse_state("red"))

    def test_jump_to_an_undeclared_phase_is_ssv2s_error(self):
        sig = T.TrafficSignals([ctrl("C", [("A", 1.0, [])])], T.SignalState(EXPORT))
        with self.assertRaisesRegex(T.SignalSyntaxError, '"Z" is not declared in TrafficSignalController "C"'):
            sig.jump("C", "Z", 0.0)

    def test_construction_errors_are_ssv2s(self):
        with self.assertRaisesRegex(T.SignalSyntaxError, 'TrafficSignalController "C": delay must not be a negative'):
            ctrl("C", [], -1.0, "R")
        with self.assertRaisesRegex(T.SignalSyntaxError, "If delay is set, reference is required"):
            ctrl("C", [], 1.0, "")
        with self.assertRaisesRegex(T.SignalSyntaxError, "If reference is set, delay is required"):
            ctrl("C", [], float("nan"), "R")
        with self.assertRaisesRegex(T.SignalSyntaxError, "R is not declared in the TrafficSignals."):
            T.TrafficSignals([ctrl("C", [], 1.0, "R")], T.SignalState(EXPORT))


class CycleTime(unittest.TestCase):
    """cycleTime() sums into an int (std::accumulate(..., 0, ...)): every partial sum truncated.
    SSv2 compares a referenced pair on it at load (traffic_signals.cpp 46-63)."""

    def test_the_sum_truncates_each_partial_sum(self):
        self.assertEqual(ctrl("C", [("A", 2.5, []), ("B", 2.5, [])]).cycle_time(), 4)
        self.assertEqual(ctrl("C", [("A", 2.3, []), ("B", 2.3, [])]).cycle_time(), 4)
        self.assertEqual(ctrl("C", [("A", 5.0, [])]).cycle_time(), 5)

    def test_cycles_ssv2_calls_equal_are_accepted(self):
        T.TrafficSignals([ctrl("R", [("A", 2.5, []), ("B", 2.5, [])]),
                          ctrl("C", [("A", 2.3, []), ("B", 2.3, [])], 1.0, "R")], T.SignalState(EXPORT))

    def test_cycles_ssv2_calls_different_are_refused(self):
        with self.assertRaisesRegex(T.SignalSemanticError, r"The cycle time of C\(4 sec\) and R\(5 sec\) is different"):
            T.TrafficSignals([ctrl("R", [("A", 5.0, [])]),
                              ctrl("C", [("A", 2.5, []), ("B", 2.5, [])], 1.0, "R")], T.SignalState(EXPORT))

    def test_an_unbounded_phase_in_a_referenced_pair_is_refused_by_name(self):
        # int(inf) is undefined behaviour in C++: the batch refuses what SSv2 cannot define
        with self.assertRaisesRegex(T.SignalSemanticError, "unbounded"):
            T.TrafficSignals([ctrl("R", [("A", float("inf"), [])]),
                              ctrl("C", [("A", 1.0, [])], 1.0, "R")], T.SignalState(EXPORT))


class Channels(unittest.TestCase):
    """TrafficSignalState's trafficSignalId: '<id>' or '<id> <channel>[_detected]'. Only the
    conventional ground truth reaches an NPC."""

    def test_only_conventional_ground_truth_changes_the_state(self):
        st = T.SignalState(EXPORT)
        for tid in ("10 v2i", "10 conventional_detected", "10 v2i_detected"):
            T.TrafficSignalState(tid, "red").apply(st)
            self.assertEqual(st.bulbs(10), frozenset(), tid)
        T.TrafficSignalState("10 conventional", "red").apply(st)
        self.assertEqual(st.bulbs(10), T.parse_state("red"))

    def test_unknown_is_refused_in_ground_truth_only(self):
        with self.assertRaisesRegex(ValueError, "contains 'unknown' which is not allowed"):
            T.TrafficSignalState("10", "unknown")
        T.TrafficSignalState("10 conventional_detected", "unknown")

    def test_bad_ids_are_ssv2s_errors(self):
        with self.assertRaisesRegex(ValueError, "Invalid traffic signal ID 'x10'"):
            T.TrafficSignalState("x10", "red")
        with self.assertRaisesRegex(ValueError, "Invalid traffic signal channel type 'radio'"):
            T.TrafficSignalState("10 radio", "red")
        with self.assertRaisesRegex(ValueError, "has invalid format"):
            T.TrafficSignalState("10 v2i x", "red")


if __name__ == "__main__":
    unittest.main()
