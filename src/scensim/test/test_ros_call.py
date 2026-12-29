"""A bridge service call that fails keeps what the CLI printed (scensim #392): its stdout and
stderr, the timeout, how long it ran, and how far `ros2 service call` got, in the error text
and in the run's record."""
import sys

from scensim import run

REC = {"domains": {"scenario": 9}}


def _py(code):
    return [sys.executable, "-c", code]


def test_a_timed_out_call_says_how_far_the_cli_got_and_keeps_its_output():
    run.ros_call_failures.clear()
    out, err = run._ros_call(REC, _py(
        "import sys, time\n"
        "print('waiting for service to become available...', flush=True)\n"
        "print('starting', file=sys.stderr, flush=True)\n"
        "time.sleep(30)\n"), timeout=1.5)
    assert out == ""
    assert "timed out after 1.5 s" in err
    assert "the service never became available" in err
    (f,) = run.ros_call_failures
    assert f["timeout_s"] == 1.5 and f["timed_out"] is True and f["exit"] is None
    assert 1.4 <= f["elapsed_s"] < 10
    assert "waiting for service to become available" in f["stdout"]
    assert f["stderr"].strip() == "starting"
    assert f["argv"][0] == sys.executable and f["domain"] == 9


def test_a_request_sent_but_unanswered_is_named_as_such():
    run.ros_call_failures.clear()
    _, err = run._ros_call(REC, _py(
        "import time\n"
        "print('waiting for service to become available...', flush=True)\n"
        "print('requester: making request: x', flush=True)\n"
        "time.sleep(30)\n"), timeout=1.5)
    assert "the request was sent and not answered" in err


def test_a_cli_that_printed_nothing_is_named_as_such():
    run.ros_call_failures.clear()
    _, err = run._ros_call(REC, _py("import time; time.sleep(30)"), timeout=1.0)
    assert "printed nothing" in err
    assert run.ros_call_failures[0]["stdout"] == ""


def test_a_failing_exit_is_recorded_too():
    run.ros_call_failures.clear()
    out, err = run._ros_call(REC, _py(
        "import sys; print('partial'); print('boom', file=sys.stderr); sys.exit(3)"))
    assert out == "partial\n"
    assert "exit 3" in err and "boom" in err
    (f,) = run.ros_call_failures
    assert f["exit"] == 3 and f["timed_out"] is False and f["stderr"].strip() == "boom"


def test_a_good_call_records_nothing_and_returns_its_output():
    run.ros_call_failures.clear()
    assert run._ros_call(REC, _py("print('response: ok')")) == ("response: ok\n", "")
    assert run.ros_call_failures == []


def test_output_kept_in_the_record_is_bounded():
    run.ros_call_failures.clear()
    run._ros_call(REC, _py("import sys; print('x' * 100000); sys.exit(1)"))
    assert len(run.ros_call_failures[0]["stdout"]) <= run.ROS_CALL_KEEP + 100


def test_the_timeline_event_carries_the_failure():
    failure = {"argv": ["ros2", "service", "call", run.SET_RUN_SEED], "domain": 9,
               "timeout_s": 20.0, "elapsed_s": 20.0, "timed_out": True, "exit": None,
               "stdout": "waiting for service to become available...\n", "stderr": "",
               "stage": "the service never became available"}
    (e,) = run.ros_call_events([failure], t_wall=5.0)
    assert e["event"] == "ros_call.failed" and e["t_wall"] == 5.0
    assert e["service"] == run.SET_RUN_SEED
    assert e["stdout"].startswith("waiting") and e["timeout_s"] == 20.0


def test_output_printed_without_a_flush_is_kept_on_a_timeout():
    """`ros2 service call` prints "waiting for service..." without flushing; piped, a killed CLI
    would lose it. The call runs unbuffered, so what it printed is kept."""
    run.ros_call_failures.clear()
    _, err = run._ros_call(REC, _py(
        "import time\n"
        "print('waiting for service to become available...')\n"
        "time.sleep(30)\n"), timeout=1.5)
    assert "the service never became available" in err
    assert "waiting for service" in run.ros_call_failures[0]["stdout"]
