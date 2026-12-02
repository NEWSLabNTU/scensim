"""Tests for scripts/stack_up.bash's ego detection (roadmap 096, item E): an ego is up when an
agent has registered it with the relay, whatever launched it, and a stack is never restarted to
add an ego.

rtss laptop's two-host run (2026-12-02, scensim v0.2.1): the acb half ran under `ros2 launch`,
so `stack_on_port` found no play_launch on the ego's web port; stack_up stopped the
`ego_launch:=none` stack and started `just run` with its own ego, a second Autoware cut off from
the zenoh graph.

No ROS and no hardware: the stack is a process whose command line reads as its play_launch's
(as test_ego_used.py's), the relay a local TCP server speaking the relay's JSON lines, the SSv2
port a listening socket, and `just` a stub on PATH that records its calls and succeeds.

    python3 -m pytest scripts/test_stack_up.py
"""

import json
import os
import signal
import socket
import socketserver
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path

LIB = Path(__file__).resolve().parent / "stack_up.bash"
BASE = 59200  # a web port base no stack here uses: ego +2, stack +4
MAP = "/tmp/scensim-test-map"


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def relay(port, registered):
    """A relay on 127.0.0.1:`port` answering every query with `registered`; its server."""

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            for line in self.rfile:
                m = json.loads(line)
                if m.get("type") == "query":
                    reply = {"type": "reply", "id": m.get("id"), "v": 1,
                             "registered": registered}
                    self.wfile.write((json.dumps(reply) + "\n").encode())
                    self.wfile.flush()

    socketserver.ThreadingTCPServer.allow_reuse_address = True
    srv = socketserver.ThreadingTCPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


class StackUp(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.calls = self.dir / "just.calls"
        bin_ = self.dir / "bin"
        bin_.mkdir()
        (bin_ / "just").write_text(f'#!/bin/bash\necho "$*" >> "{self.calls}"\nexit 0\n')
        (bin_ / "just").chmod(0o755)
        self.path = f"{bin_}:{os.environ['PATH']}"
        self.procs, self.servers, self.socks = [], [], []
        self.ssv2, self.agent = free_port(), free_port()
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("127.0.0.1", self.ssv2))
        s.listen()
        self.socks.append(s)

    def tearDown(self):
        for p in self.procs:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            p.wait()
        for srv in self.servers:
            srv.shutdown()
            srv.server_close()
        for s in self.socks:
            s.close()
        self.tmp.cleanup()

    def stack(self, port, *args):
        """a process whose command line is `... play_launch launch --web-addr ... <args>`"""
        p = subprocess.Popen(["bash", "-c", "sleep 300; :", "play_launch", "play_launch",
                              "launch", "--web-addr", f"127.0.0.1:{port}", *args, "end"],
                             start_new_session=True)
        self.procs.append(p)
        time.sleep(0.05)
        return p

    def ego_less_stack(self):
        return self.stack(BASE + 4, "scensim_launch", "carla.launch.xml", "sim:=carla",
                          f"map_path:={MAP}", "ego_launch:=none")

    def relay(self, registered):
        self.servers.append(relay(self.agent, registered))

    def up(self, timeout=60):
        env = dict(os.environ, PATH=self.path, SCENSIM_WEB_PORT=str(BASE),
                   SSV2_PORT=str(self.ssv2), AGENT_PORT=str(self.agent),
                   SCENSIM_LOG_ROOT=str(self.dir / "logs"), SIM_UP_EGO="1",
                   EGO_READY_TIMEOUT="5")
        r = subprocess.run(["bash", "-c", f'here="{self.dir}"; say() {{ echo "$*"; }}; '
                           f'source "{LIB}"; stack_up carla "{MAP}"'],
                           capture_output=True, text=True, env=env, timeout=timeout)
        calls = self.calls.read_text().splitlines() if self.calls.exists() else []
        return r.returncode, r.stdout + r.stderr, calls

    def runs(self, calls):
        return [c for c in calls if c.startswith("run ")]

    def test_a_registered_ego_is_the_ego_whatever_started_it(self):
        """rtss laptop's case: the acb half under `ros2 launch` (no play_launch on +2), its
        agent registered: the stack is kept and no ego is started."""
        st = self.ego_less_stack()
        self.relay(True)
        rc, out, calls = self.up()
        self.assertEqual(rc, 0, out)
        self.assertEqual(self.runs(calls), [], out)
        self.assertIsNone(st.poll(), "the stack was stopped")
        self.assertIn("registered", out)

    def test_no_ego_registered_is_refused_not_restarted(self):
        """No agent registered and no separate ego stack: refused, naming what it looked for;
        the stack is not stopped and nothing is started (it could be a second ego)."""
        st = self.ego_less_stack()
        self.relay(False)
        rc, out, calls = self.up()
        self.assertNotEqual(rc, 0, out)
        self.assertEqual(self.runs(calls), [], out)
        self.assertIsNone(st.poll(), "the stack was stopped")
        self.assertIn(str(self.agent), out)
        self.assertIn("not registered", out)

    def test_a_relay_that_does_not_answer_is_refused(self):
        st = self.ego_less_stack()
        rc, out, calls = self.up()
        self.assertNotEqual(rc, 0, out)
        self.assertEqual(self.runs(calls), [], out)
        self.assertIsNone(st.poll(), "the stack was stopped")
        self.assertIn("relay", out)

    def test_a_separate_ego_stack_on_its_port_is_still_the_ego(self):
        """The developer path's separate ego (`just ego-av`, web +2) is kept as before."""
        st = self.ego_less_stack()
        self.stack(BASE + 2, "ego_av.launch.xml")
        self.relay(True)
        rc, out, calls = self.up()
        self.assertEqual(rc, 0, out)
        self.assertEqual(self.runs(calls), [], out)
        self.assertIsNone(st.poll())


if __name__ == "__main__":
    unittest.main()
