"""How an agent closes its ROS side (077 G72, scensim #401): the executor, then its spin thread
joined, then the node, then the context the agent started, run in order within a budget.

A spin thread left running into the interpreter's finalization takes the GIL back inside
rclpy (pybind11's `gil_scoped_release`), CPython ends it with `pthread_exit`, the forced unwind
meets C++ and the process aborts: "terminate called without an active exception" (vehicle_agent,
077 G72), replay_pilot's core at the end of a run (#401). `Executor.shutdown()` waits for the
callbacks in progress, not for `spin()` to return, so the thread is joined as well.

No rclpy import here: the steps take the executor, the thread, the node and a shutdown callable.
"""

import threading

CLOSE_BUDGET = 3.0  # s for the whole close, well under play_launch's 2 s + 5 s to SIGKILL
JOIN_TIMEOUT = 1.0  # s per thread join: a stuck thread costs this, never a hang


def start_spinner(executor) -> threading.Thread:
    """`executor.spin()` on a daemon thread, started; keep it for `spin_steps`."""
    t = threading.Thread(target=executor.spin, daemon=True)
    t.start()
    return t


def spin_steps(executor, spinner, node, shutdown=None, timeout=JOIN_TIMEOUT):
    """The steps (`(name, fn)`, for `close_in_order`) that close one executor: shut it down,
    join its spin thread, destroy the node, then `shutdown` (the context's), only when given:
    a context the caller did not start is not the caller's to end."""
    steps = [("executor.shutdown", lambda: executor.shutdown(timeout_sec=timeout)),
             ("spin thread", lambda: spinner.join(timeout=timeout)),
             ("destroy_node", node.destroy_node)]
    if shutdown is not None:
        steps.append(("rclpy shutdown", shutdown))
    return steps


def close_in_order(steps, budget=CLOSE_BUDGET, log=None) -> bool:
    """Run ``steps`` (``(name, fn)``) in order on a thread, within ``budget`` seconds in all.
    False, naming the step it was in, when the budget ran out: the caller then leaves at once
    (os._exit) rather than wait on a stuck rclpy call."""
    at = {"step": None}

    def run():
        for name, fn in steps:
            at["step"] = name
            try:
                fn()
            except Exception as e:  # a step that fails must not stop the ones after it
                if log is not None:
                    log.warning(f"close: {name} failed: {e}")
        at["step"] = None

    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(timeout=budget)
    if t.is_alive():
        if log is not None:
            log.error(f"close: still in {at['step']} after {budget:g} s; exiting without it")
        return False
    return True
