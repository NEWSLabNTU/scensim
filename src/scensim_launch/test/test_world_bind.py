"""The CARLA world server's bind host, world.bind (issue 261): one setting, default 127.0.0.1;
the bridge the stack starts beside the world server dials the bind host, or loopback when the
bind is loopback or every interface."""
import importlib.util
import os

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, "..", "launch")
SPEC = importlib.util.spec_from_file_location("stack_launch", os.path.join(LAUNCH, "stack.launch.py"))
stack = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(stack)


def read(name):
    with open(os.path.join(LAUNCH, name)) as f:
        return f.read()


def test_the_bridge_dials_loopback_unless_bound_to_one_address():
    for bind in ("", "127.0.0.1", "localhost", "0.0.0.0", "*", "::"):
        assert stack.world_connect_host(bind) == "127.0.0.1", bind
    assert stack.world_connect_host("192.168.71.1") == "192.168.71.1"
    assert stack.world_connect_host(" 192.168.71.1 ") == "192.168.71.1"


def test_stack_launch_takes_world_bind_from_the_argument_or_WORLD_BIND():
    src = read("stack.launch.py")
    assert 'arg("world_bind", default_value=_env("WORLD_BIND", "")' in src
    # the CARLA world server gets it, and the bridge's endpoint follows it
    assert '"world_bind": world_bind' in src
    assert 'f"tcp://{world_connect_host(world_bind)}:{port}"' in src


def test_carla_simulation_launch_passes_world_bind_and_dials_its_host():
    src = read("carla_simulation.launch.xml")
    assert '<arg name="world_bind" default="$(env WORLD_BIND 127.0.0.1)"' in src
    assert '<arg name="world_bind" value="$(var world_bind)"/>' in src
    assert "tcp://127.0.0.1:$(var world_port)" not in src


# --- the Isaac world server (#86): the same setting, through scensim_isaac_world's world_bind


def isaac_branch(src):
    start = src.index('elif sim == "isaac":')
    return src[start:src.index('elif sim == "carla":', start)]


def test_stack_launch_passes_world_bind_to_the_isaac_world_server_and_dials_it():
    isaac = isaac_branch(read("stack.launch.py"))
    assert '"world_bind": world_bind' in isaac
    assert 'f"tcp://{world_connect_host(world_bind)}:{port}"' in isaac
    assert 'f"tcp://127.0.0.1:{port}"' not in isaac


def test_isaac_simulation_launch_dials_the_bind_host():
    src = read("isaac_simulation.launch.xml")
    assert '<arg name="world_bind" default="$(env WORLD_BIND 127.0.0.1)"' in src
    assert "tcp://127.0.0.1:$(var isaac_port)" not in src
    assert "'$(var world_bind)'" in src and ":$(var isaac_port)" in src
