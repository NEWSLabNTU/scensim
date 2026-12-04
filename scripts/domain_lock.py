"""A fixed ROS domain held for a test lane's duration (#138).

A lane that cannot pick its own domain (the zenoh lane's is 10: a router and pilots set up for
it) must not share it with another run on the host, in a gate or a bare `just test`: two runs
in one domain see each other's topics and daemons. `domain_lock(n)` holds an exclusive flock
on /tmp/scensim-locks/ros-domain-<n>.lock (one file for every user here; the kernel releases it
when the holder ends, however it ends). A second holder waits up to `timeout` seconds for it,
then raises DomainTaken naming the first.

    with domain_lock(10):
        ...  # the lane
"""
import contextlib
import fcntl
import os
import socket
import time
from pathlib import Path

ROOT = Path("/tmp/scensim-locks")


class DomainTaken(RuntimeError):
    pass


@contextlib.contextmanager
def domain_lock(domain, root=ROOT, timeout=600.0):
    root = Path(root)
    if not root.is_dir():
        root.mkdir(parents=True, exist_ok=True)
        with contextlib.suppress(OSError):
            root.chmod(0o1777)
    path = root / f"ros-domain-{domain}.lock"
    old = os.umask(0)
    try:
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o666)
    finally:
        os.umask(old)
    try:
        deadline = time.monotonic() + timeout
        while True:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    holder = path.read_text().strip() or "an unnamed holder"
                    raise DomainTaken(f"ROS {holder}, still after {timeout:g} s ({path}; "
                                      "one run per fixed domain on a host, #138)") from None
                time.sleep(0.5)
        os.ftruncate(fd, 0)
        os.pwrite(fd, (f"domain {domain} held by {os.environ.get('USER', '?')} pid "
                       f"{os.getpid()} on {socket.gethostname()} since "
                       f"{time.strftime('%Y-%m-%dT%H:%M:%S%z')}\n").encode(), 0)
        yield path
    finally:
        os.close(fd)
