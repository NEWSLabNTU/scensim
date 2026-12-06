"""The tests do not see the host's CARLA (#182): the autouse `carla_serving` fixture must not
probe a real port. A CARLA listening on the host's localhost:2000 (a run beside the gate) made
16 tests' stacks refuse a carla_basic pilot for want of that CARLA's Python client."""
import socket
import threading

from scensim import simulator, stack

REPLY = bytes([0x94, 0x01, 0x01, 0xc0, 0xa6]) + b"0.9.16"   # msgpack-rpc [1, 1, nil, "0.9.16"]


class FakeCarla:
    """Answers CARLA's version request with 0.9.16 on an ephemeral localhost port."""

    def __init__(self):
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(8)
        self.port = self.sock.getsockname()[1]
        self.stop = False
        self.t = threading.Thread(target=self.serve, daemon=True)
        self.t.start()

    def serve(self):
        self.sock.settimeout(0.2)
        while not self.stop:
            try:
                c, _ = self.sock.accept()
            except OSError:
                continue
            with c:
                try:
                    c.recv(256)
                    c.sendall(REPLY)
                except OSError:
                    pass

    def close(self):
        self.stop = True
        self.t.join(timeout=2)
        self.sock.close()


def test_the_fake_answers_like_carla():
    f = FakeCarla()
    try:
        assert simulator.probe("127.0.0.1", f.port) == (simulator.CARLA, "0.9.16")
    finally:
        f.close()


def test_a_stack_in_the_tests_does_not_probe_the_hosts_carla():
    """With a CARLA answering 0.9.16 where the host settings point, a stack planned under the
    fixture still sees no CARLA version: nothing on the host decides a test."""
    f = FakeCarla()
    try:
        # as stack.plan calls it (stack.py: `probe or simmod.probe`), and with no probe given
        for rec in (stack.CARLA_DECIDE({"host": "127.0.0.1", "port": f.port}, None,
                                       simulator.probe),
                    stack.CARLA_DECIDE({"host": "127.0.0.1", "port": f.port})):
            assert rec["version"] is None and rec["version_from"] is None
    finally:
        f.close()
