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


if __name__ == "__main__":
    unittest.main()
