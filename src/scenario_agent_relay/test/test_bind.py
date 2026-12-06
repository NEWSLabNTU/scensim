"""The relay's agent port binds loopback unless agent_host opens it, and says so when it does
(scensim #179): the agent protocol has no authentication."""
import logging
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from scenario_agent_relay.server import AgentServer, exposure_warning

PKG = Path(__file__).resolve().parents[1]


def test_the_server_binds_loopback_by_default():
    s = AgentServer(port=0)
    s.start()
    try:
        assert s._listener.getsockname()[0] == "127.0.0.1"
    finally:
        s.stop()


def test_the_node_and_the_launch_default_to_loopback():
    src = (PKG / "scenario_agent_relay" / "relay_node.py").read_text()
    assert re.search(r'declare_parameter\("agent_host", "127\.0\.0\.1"\)', src)
    root = ET.parse(PKG / "launch" / "relay.launch.xml").getroot()
    arg = next(a for a in root.iter("arg") if a.get("name") == "agent_host")
    assert arg.get("default") == "127.0.0.1"


def test_the_warning_only_off_loopback():
    for host in ("127.0.0.1", "localhost", "::1"):
        assert exposure_warning(host, 5560) is None, host
    for host in ("0.0.0.0", "10.4.0.5", "::", "myhost"):
        w = exposure_warning(host, 5560)
        assert w and w.startswith(f"relay.bind {host}:5560: ") and "without authentication" in w, host


def test_a_server_beyond_loopback_warns():
    # its own handler: another test's logging setup may stop records reaching pytest's caplog
    seen = []

    class Keep(logging.Handler):
        def emit(self, record):
            seen.append(record.getMessage())

    log = logging.getLogger("test_bind")
    log.addHandler(Keep(level=logging.WARNING))
    log.setLevel(logging.WARNING)
    s = AgentServer(host="0.0.0.0", port=0, logger=log)
    s.start()
    s.stop()
    assert any(m.startswith("relay.bind 0.0.0.0:") for m in seen), seen


def test_an_empty_host_is_loopback_not_every_interface():
    # a launch passes an empty argument through; Python's bind("") would take every interface
    for host in ("", "  ", None):
        s = AgentServer(host=host, port=0)
        s.start()
        try:
            assert s._listener.getsockname()[0] == "127.0.0.1", repr(host)
        finally:
            s.stop()
