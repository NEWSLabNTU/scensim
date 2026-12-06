"""The simple pilot's pose filter (issue 202): the car's pose from its own sensors, the GNSS fix
(the antenna's position, RTK-like noise), the receiver's heading (dual antenna) and the car's
velocity report, never the truth. Pure Python; the truth here is the test's own synthetic car."""

import math
import random

import pytest

from scensim_agent.adapters.pose_filter import PoseFilter

LEVER = (0.797, 0.0, 1.80)   # base_link -> gnss_link, the Model 3's antenna (issue 195)
SIGMA_XY, SIGMA_YAW = 0.02, math.radians(0.2)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Car:
    """A unicycle at base_link, stepped at 100 Hz: speed and yaw rate as functions of time."""

    def __init__(self, x=10.0, y=-5.0, yaw=0.3, speed=lambda t: 0.0, rate=lambda t: 0.0):
        self.x, self.y, self.yaw, self.t = x, y, yaw, 0.0
        self.speed, self.rate = speed, rate

    def step(self, dt):
        v, w = self.speed(self.t), self.rate(self.t)
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw = wrap(self.yaw + w * dt)
        self.t += dt

    def antenna(self, lever=LEVER):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * lever[0] - s * lever[1], self.y + s * lever[0] + c * lever[1],
                lever[2])


def run(car, seconds, f=None, seed=7, heading=True, fix_delay=0.0, noise=True, start=0.0):
    """Drive `car`, feeding `f` velocity at 30 Hz and fix + heading at 10 Hz, as the bridges do;
    the (truth, estimate) pairs at each 30 Hz step. `fix_delay`: a fix reaches the filter that
    long after its stamp (the stamp stays the measurement's)."""
    rng = random.Random(seed)
    f = f or PoseFilter(lever=LEVER)
    out, pending = [], []
    k = 0
    while car.t < seconds - 1e-9:
        car.step(0.01)
        k += 1
        t = start + round(car.t, 6)
        if k % 10 == 0:   # 10 Hz: the receiver
            ax, ay, az = car.antenna()
            ex, ey = (rng.gauss(0, SIGMA_XY), rng.gauss(0, SIGMA_XY)) if noise else (0.0, 0.0)
            eyaw = rng.gauss(0, SIGMA_YAW) if noise else 0.0
            pending.append((t + fix_delay, t, (ax + ex, ay + ey, az), wrap(car.yaw + eyaw)))
        for item in [p for p in pending if p[0] <= t + 1e-9]:
            pending.remove(item)
            _, stamp, pos, yaw = item
            if heading:
                f.heading(stamp, yaw, SIGMA_YAW ** 2)
            f.fix(stamp, *pos, SIGMA_XY ** 2)
        if k % 3 == 0 or k == 1:   # ~30 Hz: the velocity report
            f.velocity(t, car.speed(car.t), 0.0, car.rate(car.t))
            out.append(((car.x, car.y, car.yaw), f.estimate(t)))
    for _, stamp, pos, yaw in pending:   # the fixes still on their way arrive at the end
        if heading:
            f.heading(stamp, yaw, SIGMA_YAW ** 2)
        f.fix(stamp, *pos, SIGMA_XY ** 2)
    return f, out


def errors(pairs):
    pos = [math.hypot(e.x - x, e.y - y) for (x, y, _), e in pairs if e is not None]
    yaw = [abs(wrap(e.yaw - a)) for (_, _, a), e in pairs if e is not None]
    return pos, yaw


def p95(xs):
    xs = sorted(xs)
    return xs[int(0.95 * (len(xs) - 1))]


def test_a_still_car_starts_from_the_fix_and_the_receivers_heading():
    f, out = run(Car(), 2.0)
    assert f.init_source == "ins"
    e = out[-1][1]
    assert math.hypot(e.x - 10.0, e.y + 5.0) < 0.03
    assert abs(wrap(e.yaw - 0.3)) < 0.005
    assert e.v == 0.0


def test_the_lever_moves_the_antenna_back_to_base_link():
    car = Car(x=3.0, y=4.0, yaw=math.pi / 2)
    _, out = run(car, 0.5, noise=False)
    e = out[-1][1]
    # the antenna sits 0.797 m ahead (+y here); base_link is 0.797 m behind it
    assert (round(e.x, 6), round(e.y, 6)) == (3.0, 4.0)
    assert abs(e.z - 0.0) < 1e-9


def test_no_estimate_before_the_first_fix():
    f = PoseFilter(lever=LEVER)
    f.velocity(0.0, 0.0, 0.0, 0.0)
    f.heading(0.0, 0.1, SIGMA_YAW ** 2)
    assert f.estimate(0.0) is None and not f.initialized


def test_a_drive_with_a_turn_stays_within_the_bound():
    car = Car(speed=lambda t: min(8.0, 2.0 * t),
              rate=lambda t: 0.3 if 10.0 <= t < 10.0 + math.pi / 2 / 0.3 else 0.0)
    _, out = run(car, 25.0)
    pos, yaw = errors(out[10:])
    assert p95(pos) < 0.05 and max(pos) < 0.10, (p95(pos), max(pos))
    assert p95(yaw) < 0.005 and max(yaw) < 0.01, (p95(yaw), max(yaw))


def test_without_a_heading_it_starts_from_motion_only():
    still, _ = run(Car(), 3.0, heading=False)
    assert not still.initialized and still.estimate(3.0) is None
    car = Car(yaw=-1.2, speed=lambda t: 5.0)
    f, out = run(car, 3.0, heading=False)
    assert f.init_source == "motion"
    first = next(i for i, (_, e) in enumerate(out) if e is not None)
    assert first * (1 / 30) >= 2.0 / 5.0 - 0.05   # not before 2 m of travel
    pos, yaw = errors(out[first:])
    assert max(yaw) < 0.05 and pos[-1] < 0.05


def test_a_late_fix_is_fused_at_its_own_stamp():
    car = lambda: Car(speed=lambda t: 6.0, rate=lambda t: 0.1)   # noqa: E731
    on_time, a = run(car(), 5.0, seed=3)
    late, b = run(car(), 5.0, seed=3, fix_delay=0.15)
    assert late.replays > 0
    ea, eb = on_time.estimate(5.0), late.estimate(5.0)
    assert math.hypot(ea.x - eb.x, ea.y - eb.y) < 1e-6 and abs(ea.yaw - eb.yaw) < 1e-9


def test_a_fix_older_than_the_history_is_dropped():
    f, _ = run(Car(), 2.0, noise=False)
    before = f.estimate(2.0)
    f.fix(0.5, 100.0, 100.0, 0.0, SIGMA_XY ** 2)
    after = f.estimate(2.0)
    assert (after.x, after.y) == (before.x, before.y)
    assert f.dropped == 1


def test_no_fix_for_a_second_means_no_pose():
    f, _ = run(Car(), 2.0)
    for k in range(1, 40):
        f.velocity(2.0 + k / 30, 0.0, 0.0, 0.0)
    assert f.estimate(2.0 + 0.99) is not None
    assert f.estimate(2.0 + 1.01) is None


def test_the_same_inputs_give_the_same_pose():
    a = run(Car(speed=lambda t: 4.0), 3.0, seed=11)[1][-1][1]
    b = run(Car(speed=lambda t: 4.0), 3.0, seed=11)[1][-1][1]
    assert (a.x, a.y, a.yaw) == (b.x, b.y, b.yaw)


def test_lateral_speed_moves_the_car_sideways():
    f = PoseFilter(lever=(0.0, 0.0, 0.0))
    f.heading(0.0, 0.0, SIGMA_YAW ** 2)
    f.fix(0.0, 0.0, 0.0, 0.0, SIGMA_XY ** 2)
    f.velocity(0.0, 0.0, 1.0, 0.0)
    e = f.estimate(0.5)
    assert e.y == pytest.approx(0.5, abs=1e-6) and e.x == pytest.approx(0.0, abs=1e-6)


def test_a_teleport_starts_the_filter_again():
    f, _ = run(Car(), 2.0, noise=False)
    assert f.restarts == 0
    car = Car(x=200.0, y=40.0, yaw=-2.0)
    f, out = run(car, 1.0, f=f, noise=False, start=2.0)
    assert f.restarts == 1 and f.init_source == "ins"
    e = out[-1][1]
    assert math.hypot(e.x - 200.0, e.y - 40.0) < 1e-6 and abs(wrap(e.yaw + 2.0)) < 1e-9


def test_reset_forgets_the_pose():
    f, _ = run(Car(), 1.0)
    f.reset()
    assert not f.initialized and f.estimate(1.0) is None


# --- #218: under lockstep a frame's pose is the same whatever order its inputs arrived in ----

FRAME = 0.05   # s: the simulator's frame (20 Hz); the receiver every second frame (10 Hz)


def recorded_stream(seconds=4.0, seed=21):
    """A recorded sensor stream of a drive with a turn: [(stamp, kind, args)], the velocity
    report every frame, a fix and a heading every second frame, stamped with their frame."""
    rng = random.Random(seed)
    car = Car(speed=lambda t: min(6.0, 3.0 * t), rate=lambda t: 0.25 if t > 1.5 else 0.0)
    out = []
    for k in range(1, int(round(seconds / FRAME)) + 1):
        for _ in range(5):
            car.step(0.01)
        t = round(k * FRAME, 6)
        if k % 2 == 0:
            ax, ay, az = car.antenna()
            out.append((t, "heading", (wrap(car.yaw + rng.gauss(0, SIGMA_YAW)), SIGMA_YAW ** 2)))
            out.append((t, "fix", (ax + rng.gauss(0, SIGMA_XY), ay + rng.gauss(0, SIGMA_XY), az,
                                   SIGMA_XY ** 2)))
        out.append((t, "velocity", (car.speed(car.t), 0.0, car.rate(car.t))))
    return out


def replay(stream, receiver_first):
    """Deliver the stream frame by frame and compute each frame once its velocity report is in
    (lockstep). receiver_first: the frame's fix and heading arrive before its velocity report;
    else after the frame was computed (the next frame sees them). The per-frame poses."""
    f = PoseFilter(lever=LEVER)
    frames = {}
    for t, kind, args in stream:
        frames.setdefault(t, []).append((kind, args))
    out = []
    for t in sorted(frames):
        measured = [(k, a) for k, a in frames[t] if k != "velocity"]
        velocity = [a for k, a in frames[t] if k == "velocity"]
        if receiver_first:
            for kind, args in measured:
                getattr(f, kind)(t, *args)
        for args in velocity:
            f.velocity(t, *args)
        e = f.estimate_frame(t)
        out.append(None if e is None else (e.x, e.y, e.z, e.yaw, e.v, e.fix_stamp,
                                           e.heading_stamp))
        if not receiver_first:
            for kind, args in measured:
                getattr(f, kind)(t, *args)
    return out


def test_a_recorded_stream_replayed_in_two_arrival_orders_gives_identical_frames():
    stream = recorded_stream()
    a, b = replay(stream, receiver_first=True), replay(stream, receiver_first=False)
    assert sum(x is not None for x in a) > 60
    assert a == b                                   # bit-identical, frame by frame


def test_a_frames_pose_folds_in_only_the_receiver_stamped_before_it():
    stream = recorded_stream()
    for t, e in zip(sorted({s for s, _, _ in stream}), replay(stream, receiver_first=True)):
        if e is not None:
            assert e[5] < t and e[6] < t            # fix_stamp, heading_stamp
            assert t - e[5] <= 2 * FRAME + 1e-9     # and the newest of those


def test_the_frame_estimate_of_the_same_stream_twice_is_identical():
    stream = recorded_stream(seed=5)
    assert replay(stream, True) == replay(stream, True)
