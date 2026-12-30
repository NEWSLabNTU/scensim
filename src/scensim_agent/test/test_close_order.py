"""scensim #401: an agent's ROS side closes in vehicle_agent's order (077 G72): the executor,
then its spin thread joined, then the node, then the context the agent started. A spin thread
left running into the interpreter's finalization takes the GIL back inside rclpy and aborts the
process (replay_pilot's core: PyEval_RestoreThread -> pthread_exit -> std::terminate).

The spin threads here linger after `spin()` has returned, as a thread woken out of its wait
does before it gets the GIL back: close() must return only once they are gone, and a spin
thread that does not end costs a join's timeout, never a hang."""

import _dds_domain

DOMAIN = _dds_domain.take()   # a domain of this run's own, on localhost (issue 155)

import logging  # noqa: E402
import threading  # noqa: E402

import pytest  # noqa: E402

LOG = logging.getLogger("test_close_order")


# --- the shared steps, without ROS ----------------------------------------------------------

class FakeExecutor:
    def __init__(self, calls):
        self.calls, self.stop = calls, threading.Event()

    def spin(self):
        self.stop.wait(30)

    def shutdown(self, timeout_sec=None):
        self.calls.append(("executor.shutdown", timeout_sec))
        self.stop.set()
        return True


class FakeNode:
    def __init__(self, calls):
        self.calls = calls

    def destroy_node(self):
        self.calls.append(("destroy_node",))


def test_spin_steps_in_vehicle_agents_order():
    from scensim_agent import closing
    calls = []
    ex, node = FakeExecutor(calls), FakeNode(calls)
    spinner = closing.start_spinner(ex)
    steps = closing.spin_steps(ex, spinner, node,
                               shutdown=lambda: calls.append(("rclpy shutdown",)))
    assert [n for n, _ in steps] == ["executor.shutdown", "spin thread", "destroy_node",
                                     "rclpy shutdown"]
    assert closing.close_in_order(steps, log=LOG)
    assert not spinner.is_alive()
    assert calls == [("executor.shutdown", closing.JOIN_TIMEOUT), ("destroy_node",),
                     ("rclpy shutdown",)]


def test_no_context_shutdown_for_a_context_it_did_not_start():
    from scensim_agent import closing
    calls = []
    ex, node = FakeExecutor(calls), FakeNode(calls)
    steps = closing.spin_steps(ex, closing.start_spinner(ex), node)
    assert [n for n, _ in steps] == ["executor.shutdown", "spin thread", "destroy_node"]


def test_vehicle_agent_uses_the_shared_order_and_budget():
    from scensim_agent import closing
    va = pytest.importorskip("scensim_agent.adapters.vehicle_agent")
    assert va.close_in_order is closing.close_in_order
    assert (va.CLOSE_BUDGET, va.JOIN_TIMEOUT) == (closing.CLOSE_BUDGET, closing.JOIN_TIMEOUT)


# --- each site, on a live rclpy context -------------------------------------------------------

rclpy = pytest.importorskip("rclpy")
from rclpy.executors import Executor  # noqa: E402


@pytest.fixture
def lingering(monkeypatch):
    """Every executor's spin() lingers after it returns until `release` is set (or for `hold`
    seconds): the window in which replay_pilot's process aborted."""
    state = {"hold": 0.3, "release": threading.Event()}
    original = Executor.spin

    def spin(self):   # named spin: the thread is "Thread-N (spin)"
        original(self)
        state["release"].wait(state["hold"])

    monkeypatch.setattr(Executor, "spin", spin)
    yield state
    state["release"].set()


def spin_threads(before):
    return [t for t in threading.enumerate()
            if t.name.endswith("(spin)") and t not in before and t.is_alive()]


def fresh_context(owned):
    """`owned`: no context up, so the site starts (and owns) one; else the test's."""
    if owned:
        rclpy.try_shutdown()
    elif not rclpy.ok():
        from scensim_agent import ros
        ros.init()   # rclpy's signal handlers off (issue 156)


def replay_vehicle():
    pytest.importorskip("autoware_control_msgs")
    from scensim_agent.adapters import replay_pilot as R
    cfg = {**R.DEFAULTS, "use_sim_time": False, "odom_topic": "/test_close_order/odom"}
    return R.RosVehicle(cfg, "ego", 0.05, lambda *a: None, LOG)


def simple_pilot(aeb=None):
    pytest.importorskip("autoware_control_msgs")
    from scensim_agent.adapters.simple_pilot import SimplePilotAgent
    cfg = {"pose_source": "truth_debug", "odom_topic": "/test_close_order/odom",
           "use_sim_time": False, "pose_timeout": 1.0}
    if aeb is not None:
        cfg["aeb_ttc"] = aeb
    return SimplePilotAgent(cfg)


def simple_pilot_truth():
    pytest.importorskip("scensim_interfaces")
    return simple_pilot({"source": "truth_debug", "target_speed": 5.0,
                         "truth_domain": DOMAIN})


def ros_node():
    import scensim_agent
    from scensim_agent import ros

    class Agent(ros.RosNode, scensim_agent.Agent):
        pass
    a = Agent()
    a.start_node("test_close_order")
    return a


SITES = {"replay_pilot": replay_vehicle, "simple_pilot": simple_pilot,
         "simple_pilot truth": simple_pilot_truth, "ros.RosNode": ros_node}


@pytest.mark.parametrize("site", list(SITES))
def test_close_returns_after_the_spin_threads_are_gone(site, lingering):
    fresh_context(owned=True)
    before = set(threading.enumerate())
    obj = SITES[site]()
    spinning = spin_threads(before)
    assert spinning, "no spin thread started"
    obj.close()
    assert not [t for t in spinning if t.is_alive()], f"{site}: close() left its spin thread"
    assert not rclpy.ok(), f"{site}: the context it started is still up"


@pytest.mark.parametrize("site", list(SITES))
def test_a_spin_thread_that_does_not_end_costs_a_join_not_a_hang(site, lingering):
    from scensim_agent import closing
    lingering["hold"] = 60.0
    fresh_context(owned=True)
    before = set(threading.enumerate())
    obj = SITES[site]()
    spinning = spin_threads(before)
    done = threading.Event()
    threading.Thread(target=lambda: (obj.close(), done.set()), daemon=True).start()
    # liveness only (issue 237): it returns while the spin thread still lingers
    assert done.wait(10 * closing.CLOSE_BUDGET), f"{site}: close() hung on its spin thread"
    assert [t for t in spinning if t.is_alive()]
    lingering["release"].set()


@pytest.mark.parametrize("site", ["replay_pilot", "simple_pilot", "ros.RosNode"])
def test_a_context_it_did_not_start_stays_up(site, lingering):
    fresh_context(owned=False)
    try:
        SITES[site]().close()
        assert rclpy.ok()
    finally:
        rclpy.try_shutdown()


def test_the_truth_context_is_shut_down():
    pytest.importorskip("autoware_control_msgs")
    pytest.importorskip("scensim_interfaces")
    fresh_context(owned=False)
    try:
        a = simple_pilot_truth()
        ctx = a.world._truth_ctx[0]
        a.close()
        assert not ctx.ok()
    finally:
        rclpy.try_shutdown()
