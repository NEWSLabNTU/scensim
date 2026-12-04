"""scripts/domain_lock.py (#138): a test lane that needs a fixed ROS domain (the zenoh lane's,
10) holds a flock on /tmp/scensim-locks/ros-domain-<n>.lock while it runs. A second run, in a
gate or a bare `just test`, waits for it and then fails naming the holder; it never shares the
domain."""
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import domain_lock  # noqa: E402


def test_the_lock_names_its_holder_and_is_released(tmp_path):
    with domain_lock.domain_lock(10, root=tmp_path, timeout=1):
        text = (tmp_path / "ros-domain-10.lock").read_text()
        assert text.startswith("domain 10 held by ") and "pid " in text
    with domain_lock.domain_lock(10, root=tmp_path, timeout=1):
        pass


def test_a_second_holder_waits_then_fails_naming_the_first(tmp_path):
    code = ("import sys, time; sys.path.insert(0, sys.argv[1]); import domain_lock; "
            "cm = domain_lock.domain_lock(10, root=sys.argv[2], timeout=1); cm.__enter__(); "
            "print('held', flush=True); time.sleep(30)")
    holder = subprocess.Popen([sys.executable, "-c", code, str(ROOT), str(tmp_path)],
                              stdout=subprocess.PIPE, text=True)
    try:
        assert holder.stdout.readline().strip() == "held"
        t0 = time.monotonic()
        with pytest.raises(domain_lock.DomainTaken, match=rf"domain 10 held by .*pid {holder.pid}"):
            with domain_lock.domain_lock(10, root=tmp_path, timeout=1.5):
                pass
        assert time.monotonic() - t0 >= 1.4
    finally:
        holder.kill()
        holder.wait()
    with domain_lock.domain_lock(10, root=tmp_path, timeout=1):
        pass


def test_the_zenoh_lane_holds_its_domain():
    src = (ROOT / "test_zenoh_lane.py").read_text()
    assert "domain_lock.domain_lock(DOMAIN" in src
