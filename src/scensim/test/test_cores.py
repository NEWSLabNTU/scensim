"""A crashed process's core and ROS log go into the run's records, capped (issue 381)."""
import json
import os
import resource
import subprocess
import sys
import time
from collections import namedtuple

from scensim import cores

UID = os.getuid()
BOOT = "2f3c1e6a-0b9d-4a52-9d6e-1c2b3a4d5e6f"
GB = 1_000_000_000
Usage = namedtuple("Usage", "total used free")
SOFT_LIMIT = "import resource; print(resource.getrlimit(resource.RLIMIT_CORE)[0])"


def _core(d, pid, t, size=1024, exe="_opt_ros_humble_lib_rclcpp_components_component_container_mt",
          uid=UID):
    # apport's name: core.<exe path, '/' as '_'>.<uid>.<boot id>.<pid>.<time>
    p = d / f"core.{exe}.{uid}.{BOOT}.{pid}.{int(t)}"
    p.write_bytes(b"\0" * size)
    os.utime(p, (t, t))
    return p


def _plenty(_):
    return Usage(4000 * GB, 0, 1000 * GB)


def test_a_core_from_the_run_and_its_ros_log_are_kept(tmp_path):
    apport, ros, run = tmp_path / "apport", tmp_path / "ros", tmp_path / "run"
    for d in (apport, ros, run):
        d.mkdir()
    t0 = time.time() - 100
    _core(apport, 4242, t0 - 50)                   # before the run: not this run's
    src = _core(apport, 4711, t0 + 40, size=4096)
    (ros / "component_node_4711_1798344389.log").write_text("bl2 route\n")
    (ros / "component_node_4712_1798344389.log").write_text("another process\n")
    rec = cores.collect(run, t0, t0 + 90, directory=apport, ros_log_dirs=[ros], free=_plenty)
    (entry,) = rec
    assert entry["pid"] == 4711 and entry["size"] == 4096 and entry["source"] == str(src)
    assert entry["kept"] == src.name
    assert (run / "cores" / src.name).read_bytes() == src.read_bytes()
    assert src.exists()   # copied, not moved
    assert entry["ros_logs"] == ["component_node_4711_1798344389.log"]
    assert (run / "cores" / "ros-4711" / "component_node_4711_1798344389.log").read_text() == \
        "bl2 route\n"
    assert json.loads((run / "cores" / "cores.json").read_text()) == rec


def test_at_most_max_cores_a_run_the_rest_listed_as_skipped(tmp_path):
    apport, run = tmp_path / "apport", tmp_path / "run"
    apport.mkdir()
    run.mkdir()
    t0 = time.time() - 100
    made = [_core(apport, 100 + i, t0 + 10 + i) for i in range(4)]
    rec = cores.collect(run, t0, t0 + 90, directory=apport, ros_log_dirs=[], max_cores=2,
                        free=_plenty)
    assert [e.get("kept") for e in rec] == [made[0].name, made[1].name, None, None]
    assert all("2 cores" in e["skipped"] for e in rec[2:])
    assert sorted(p.name for p in (run / "cores").glob("core.*")) == sorted(
        p.name for p in made[:2])


def test_a_core_is_not_copied_when_it_would_leave_too_little_disk(tmp_path):
    apport, run = tmp_path / "apport", tmp_path / "run"
    apport.mkdir()
    run.mkdir()
    t0 = time.time() - 100
    src = _core(apport, 4711, t0 + 40, size=2048)
    (entry,) = cores.collect(run, t0, t0 + 90, directory=apport, ros_log_dirs=[],
                             min_free_gb=20.0, free=lambda _: Usage(100 * GB, 0, 20 * GB + 1000))
    assert "kept" not in entry and "20" in entry["skipped"] and "free" in entry["skipped"]
    assert not (run / "cores" / src.name).exists()
    assert (run / "cores" / "cores.json").is_file()


def test_another_users_core_and_a_run_without_cores_leave_nothing(tmp_path):
    apport, run = tmp_path / "apport", tmp_path / "run"
    apport.mkdir()
    run.mkdir()
    t0 = time.time() - 100
    _core(apport, 4711, t0 + 40, uid=UID + 1)
    (apport / "not-a-core.txt").write_text("x")
    assert cores.collect(run, t0, t0 + 90, directory=apport, ros_log_dirs=[], free=_plenty) == []
    assert not (run / "cores").exists()


def test_zero_max_cores_keeps_none_but_still_lists_and_keeps_the_logs(tmp_path):
    apport, ros, run = tmp_path / "apport", tmp_path / "ros", tmp_path / "run"
    for d in (apport, ros, run):
        d.mkdir()
    t0 = time.time() - 100
    _core(apport, 4711, t0 + 40)
    (ros / "component_node_4711_1.log").write_text("x\n")
    (entry,) = cores.collect(run, t0, t0 + 90, directory=apport, ros_log_dirs=[ros],
                             max_cores=0, free=_plenty)
    assert "kept" not in entry and entry["ros_logs"] == ["component_node_4711_1.log"]


def test_the_limits_are_host_settings():
    from scensim import config
    assert cores.limits(config.DEFAULTS) == (cores.MAX_CORES, cores.MIN_FREE_GB) == (2, 20.0)
    assert cores.limits({"cores": {"max": 3, "min_free_gb": 50}}) == (3, 50.0)
    assert cores.limits(None) == (2, 20.0)


def test_core_dir_follows_the_kernels_pattern():
    assert cores.core_dir("|/usr/share/apport/apport -p%p -s%s -c%c -d%d -P%P -u%u -g%g -- %E"
                          ) == cores.APPORT_DIR
    assert cores.core_dir("|/usr/lib/systemd/systemd-coredump %P %u %g %s %t %c %h") is None
    assert cores.core_dir("core") is None


def test_a_started_child_may_dump_core():
    """start_process's children run with the soft core limit raised to the hard one."""
    soft, hard = resource.getrlimit(resource.RLIMIT_CORE)
    try:
        resource.setrlimit(resource.RLIMIT_CORE, (0, hard))
        out = subprocess.run([sys.executable, "-c", SOFT_LIMIT], preexec_fn=cores.raise_core_limit,
                             capture_output=True, text=True, check=True)
        assert int(out.stdout) == hard
    finally:
        resource.setrlimit(resource.RLIMIT_CORE, (soft, hard))


def test_start_process_raises_the_core_limit(tmp_path):
    from scensim import stack
    soft, hard = resource.getrlimit(resource.RLIMIT_CORE)
    try:
        resource.setrlimit(resource.RLIMIT_CORE, (0, hard))
        log = tmp_path / "console.log"
        for die in (False, True):
            p = stack.start_process(
                [sys.executable, "-c", SOFT_LIMIT],
                dict(os.environ), log, die_with_parent=die)
            assert p.wait(timeout=30) == 0
        assert log.read_text().split() == [str(hard), str(hard)]
    finally:
        resource.setrlimit(resource.RLIMIT_CORE, (soft, hard))
