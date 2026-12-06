"""scensim #198 PR 7: `scensim.fault` in the batch (docs/design/sensor-faults.md section 4,
sensor-faults-plan.md B1-B4). CS4 compiles; its fault is a per-slot mask on what the policy may
see (`obs["sensor_ok"]`), over the observations stamped in (onset, onset + duration] as seats
holds back the measurements stamped there; a policy declares the sensors it perceives through;
an `ecu.*` fault clears the ECU's per-channel valid for the same stamps."""
import re
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "scensim_sampler"))
sys.path.insert(0, str(HERE.parents[1] / "sim_vehicle_ecu"))
sys.path.insert(0, str(HERE))

try:
    import numpy as np
    import torch
    from sim_vehicle_ecu import batch as ecu_batch
    from test_core import DT, PointMass, StraightWorld, Accel, cmds
except ImportError:
    torch = None

CS4 = HERE.parents[1] / "scensim_sampler" / "examples" / "cases" / "cs4_lidar_dropout_cutin.xosc"
NIGHT = ("world knob illumination=night",)


def cs4(line=None):
    """CS4, its fault line replaced by `line` when given."""
    if line is None:
        return CS4
    text = CS4.read_text()
    text, k = re.subn(r"(<CustomCommandAction type=\"scensim.fault\">)[^<]*(<)",
                      lambda m: m.group(1) + line + m.group(2), text)
    assert k == 1
    p = Path(tempfile.mkdtemp()) / "cs4.xosc"
    p.write_text(text)
    return p


def compiled(path=CS4, recs=({"values": {}},)):
    from scensim_batch import compile as C
    return C.compile_scenario(path, list(recs), StraightWorld(), provides=NIGHT)


@unittest.skipIf(torch is None, "no torch or no sim_vehicle_ecu")
class Compiles(unittest.TestCase):
    """B1: CS4 compiles; its line is seats' (scensim_sampler.fault_line), resolved per slot."""

    def test_cs4_compiles_to_a_fault_on_the_egos_top(self):
        from scensim_batch.storyboard import SensorFaultAction
        c = compiled(recs=({"values": {}}, {"values": {"fault_duration": 0.8}}))
        act = c.storyboard.by_name("action", "fault").action
        self.assertIsInstance(act, SensorFaultAction)
        self.assertEqual(act.sensor, "top")
        self.assertEqual(act.duration.tolist(), [1.5, 0.8])
        self.assertEqual(c.storyboard.fault_sensors(), ("top",))

    def test_a_sensor_that_differs_between_slots_is_refused_by_name(self):
        from scensim_batch.storyboard import StoryboardError
        with self.assertRaisesRegex(StoryboardError, r"sensor=\$fault_sensor.*'top'.*'imu'"):
            compiled(recs=({"values": {}}, {"values": {"fault_sensor": "imu"}}))

    def test_a_fault_on_another_entity_than_the_ego_is_refused_by_name(self):
        from scensim_batch.storyboard import StoryboardError
        with self.assertRaisesRegex(StoryboardError, r"entity=cutter.*the ego"):
            compiled(cs4("sensor_dropout entity=cutter sensor=top duration=1"))

    def test_a_line_seats_refuses_is_refused_in_its_words(self):
        from scensim_batch.storyboard import StoryboardError
        with self.assertRaisesRegex(StoryboardError, "sensor_dropout needs duration="):
            compiled(cs4("sensor_dropout entity=ego sensor=top"))
        with self.assertRaisesRegex(StoryboardError, "duration=-1.0: a positive number"):
            compiled(cs4("sensor_dropout entity=ego sensor=top duration=$fault_duration"),
                     ({"values": {"fault_duration": -1.0}},))

    def test_an_unknown_ecu_channel_is_refused_naming_the_known_ones(self):
        from scensim_batch.storyboard import StoryboardError
        with self.assertRaisesRegex(StoryboardError, r"ecu.wheel_speed.xx.*ecu.wheel_speed.fl.*"
                                                     r"ecu.imu"):
            compiled(cs4("sensor_dropout entity=ego sensor=ecu.wheel_speed.xx duration=1"))


if __name__ == "__main__":
    unittest.main()
