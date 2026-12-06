"""scensim #179: the relay's agent port binds loopback unless relay.bind opens it, and the ego's
acb dials the CARLA world server's sensor-release sockets where the world server binds them."""
import importlib.util
import os
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, "..", "launch")
SPEC = importlib.util.spec_from_file_location("stack_launch", os.path.join(LAUNCH, "stack.launch.py"))
stack = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(stack)


def read(name):
    with open(os.path.join(LAUNCH, name)) as f:
        return f.read()


def test_stack_launch_takes_relay_bind_from_the_argument_or_RELAY_BIND():
    src = read("stack.launch.py")
    assert 'arg("relay_bind", default_value=_env("RELAY_BIND", "")' in src
    assert '"agent_host": get("relay_bind") or "127.0.0.1"' in src  # never empty: bind("") is every interface


def test_simulation_launch_hands_the_relay_its_bind_loopback_by_default():
    root = ET.fromstring(read("simulation.launch.xml"))
    arg = next(a for a in root.findall("arg") if a.get("name") == "agent_host")
    assert arg.get("default") == "$(env RELAY_BIND 127.0.0.1)"
    relay = next(i for i in root.iter("include") if "scenario_agent_relay" in i.get("file"))
    passed = {a.get("name"): a.get("value") for a in relay.findall("arg")}
    assert passed["agent_host"] == "$(var agent_host)"


def test_the_release_endpoints_follow_the_world_bind():
    """Gotcha A: the world server moves its release sockets to a non-loopback bind; the same
    host's acb must dial them there, not on 127.0.0.1."""
    for bind in ("", "127.0.0.1", "0.0.0.0"):
        assert stack.release_endpoints(bind, "5555") == ("tcp://127.0.0.1:5556", "tcp://127.0.0.1:5557"), bind
    assert stack.release_endpoints("10.4.0.5", "5655") == ("tcp://10.4.0.5:5656", "tcp://10.4.0.5:5657")
    src = read("stack.launch.py")
    assert 'f"tcp://127.0.0.1:{int(ssv2_port) + 1}"' not in src
    assert 'f"tcp://127.0.0.1:{int(ssv2_port) + 2}"' not in src
