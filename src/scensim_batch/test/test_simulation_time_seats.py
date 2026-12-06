"""The batch's scenario time is SSv2's, bit for bit, at the seats run's S (issue 195).

A regression guard, not a fix: written after issue 195 found no batch fault. It passed on the
code it was written against.

SSv2's SimulationTimeCondition reads getCurrentScenarioTime() = A(S + k) - A(S), with A the
frame step summed in a double from the node's start (SimulationClock::update) and S the frames
before startNpcLogic. BatchRun's ctx.t is the same sum (core.py: a0 from start_frames, then
clock + dt per step). A time trigger on an exact multiple of the step therefore agrees only at
the seats run's own S: between S = 1 and S = 19, `t > v` decides differently at 68 of the 1200
step boundaries of the first minute.

The reference is issue 190's r5 run (243, 2026-12-06): k23_repeat_group on SSv2's own
simple_sensor_simulator, S = 1. Its context stamps are below. A context line is stamped a step
after the evaluation that made it; the exit's line is not (issue 224: exitSuccess throws in the
evaluate and the handler publishes with no update). So r5's line i carries scenario time
A(i + 2) - A(1), the evaluation of step i + 1; the last regular line, 4.049999999999994, shows
time_up still in standbyState (step 80 evaluated 3.999999999999994, not > 4), and the exit's line
repeats 4.049999999999994 with time_up running: SSv2 fired at step 81. Issue 195's "a frame
earlier on SSv2" read that exit line a step back, and ran the batch at S = 19."""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from test_speed_profile_executor import CATALOGS, DT, torch  # noqa: E402
from test_follow_trajectory import town01_world  # noqa: E402
from test_follow_trajectory_executor import cmds  # noqa: E402
from test_repeat_group import EGO, XOSC  # noqa: E402

R5_START_FRAMES = 1
# r5's context stamps, its lines 0 to 80 (line 81, the exit's, repeats line 80's): the scenario
# time of evaluation steps 1 to 81
R5_TIMES = [
    0.05, 0.10000000000000002, 0.15000000000000002, 0.2, 0.25, 0.3, 0.35, 0.39999999999999997,
    0.44999999999999996, 0.49999999999999994, 0.5499999999999999, 0.6, 0.65,
    0.7000000000000001, 0.7500000000000001, 0.8000000000000002, 0.8500000000000002,
    0.9000000000000002, 0.9500000000000002, 1.0000000000000002, 1.0500000000000003,
    1.1000000000000003, 1.1500000000000004, 1.2000000000000004, 1.2500000000000004,
    1.3000000000000005, 1.3500000000000005, 1.4000000000000006, 1.4500000000000006,
    1.5000000000000007, 1.5500000000000007, 1.6000000000000008, 1.6500000000000008,
    1.7000000000000008, 1.7500000000000009, 1.800000000000001, 1.850000000000001,
    1.900000000000001, 1.9500000000000008, 2.000000000000001, 2.0500000000000007,
    2.1000000000000005, 2.1500000000000004, 2.2, 2.25, 2.3, 2.3499999999999996,
    2.3999999999999995, 2.4499999999999993, 2.499999999999999, 2.549999999999999,
    2.5999999999999988, 2.6499999999999986, 2.6999999999999984, 2.7499999999999982,
    2.799999999999998, 2.849999999999998, 2.8999999999999977, 2.9499999999999975,
    2.9999999999999973, 3.049999999999997, 3.099999999999997, 3.149999999999997,
    3.1999999999999966, 3.2499999999999964, 3.2999999999999963, 3.349999999999996,
    3.399999999999996, 3.4499999999999957, 3.4999999999999956, 3.5499999999999954,
    3.599999999999995, 3.649999999999995, 3.699999999999995, 3.7499999999999947,
    3.7999999999999945, 3.8499999999999943, 3.899999999999994, 3.949999999999994,
    3.999999999999994, 4.049999999999994]
R5_TIME_UP_STEP = 81      # time_up's `SimulationTimeCondition value="4" rule="greaterThan"`


@unittest.skipIf(torch is None, "torch or sim_vehicle_ecu is not importable here")
class AtTheSeatsRunsS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world, cls.why = town01_world()
        if cls.world is None:
            return
        from scensim_batch import compile as C, core, playback
        from scensim_batch.storyboard import RUNNING
        from sim_vehicle_ecu import batch as ecu_batch
        c = C.compile_scenario(XOSC, [{}], cls.world, catalogs=CATALOGS)
        comp = ecu_batch.load_batch(playback.NoComponent, {}, {}, [1])
        run = core.BatchRun(c, cls.world, playback.TruthPlayback([EGO], n=1), comp,
                            start_frames=R5_START_FRAMES, step_time=DT)
        run.reset()
        sb = run.storyboard
        time_up = sb.by_name("event", "time_up")
        cls.times, cls.time_up_step = [], None
        for k in range(1, len(R5_TIMES) + 1):
            run.step(cmds(1), DT)
            cls.times.append(float(run.ctx.t[0]))
            if cls.time_up_step is None and int(sb.state[id(time_up)][0]) >= RUNNING:
                cls.time_up_step = k

    def setUp(self):
        if self.world is None:
            self.skipTest(self.why)

    def test_each_steps_time_is_ssv2s_bit_for_bit(self):
        self.assertEqual([t.hex() for t in self.times], [t.hex() for t in R5_TIMES])

    def test_a_trigger_on_the_boundary_fires_on_ssv2s_step(self):
        self.assertEqual(self.time_up_step, R5_TIME_UP_STEP)


if __name__ == "__main__":
    unittest.main()
