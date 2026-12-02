"""`just run`'s vehicle_physics (carla.launch.xml): spec, the default, is the spec car's
generated carla_physics.yaml, so the vehicle agents' cars of the ego's model run it too."""
import importlib.util
import os
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, "..", "launch")

spec = importlib.util.spec_from_file_location("stack_launch_physics",
                                              os.path.join(LAUNCH, "stack.launch.py"))
stack = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stack)


def share_with(tmp_path, *cars):
    for car in cars:
        d = tmp_path / "generated" / car
        d.mkdir(parents=True)
        (d / "carla_physics.yaml").write_text("{}\n")
    return str(tmp_path)


def test_carla_launch_defaults_to_the_spec():
    root = ET.parse(os.path.join(LAUNCH, "carla.launch.xml")).getroot()
    args = {a.get("name"): a.get("default") for a in root.iter("arg")}
    assert args["vehicle_physics"] == "spec"


def test_spec_is_the_model_s_generated_file(tmp_path):
    share = share_with(tmp_path, "tesla_model3", "drift_mustang")
    assert stack.spec_physics("spec", "", "", share) == \
        os.path.join(share, "generated", "tesla_model3", "carla_physics.yaml")
    assert stack.spec_physics("spec", "drift_mustang", "", share) == \
        os.path.join(share, "generated", "drift_mustang", "carla_physics.yaml")


def test_a_path_and_none_are_kept(tmp_path):
    assert stack.spec_physics("none", "", "", str(tmp_path)) == "none"
    assert stack.spec_physics("/p.yaml", "", "/h.yaml", str(tmp_path)) == "/p.yaml"


def test_spec_refuses_a_car_it_does_not_have(tmp_path):
    share = share_with(tmp_path, "tesla_model3")
    with pytest.raises(RuntimeError, match="no car 'my_lincoln'"):
        stack.spec_physics("spec", "my_lincoln", "", share)
    with pytest.raises(RuntimeError, match="spec_hash_file"):
        stack.spec_physics("spec", "", "/elsewhere/spec_hash.yaml", share)


def test_a_carla_pilot_verifies_the_spec_physics_the_world_server_applies():
    """Issue 247: a CARLA pilot whose world server applies the spec's physics is told that
    file in verify mode (acb then drives with the spec's maps and reads the physics back); with
    vehicle_physics none it is told nothing, and acb runs the blueprint's own."""
    path = "/x/share/sim_vehicle_spec/generated/tesla_model3/carla_physics.yaml"
    assert stack.carla_pilot_physics({"vehicle_physics": path}) == {
        "carla_physics": path, "carla_physics_mode": "verify"}
    assert stack.carla_pilot_physics({"vehicle_physics": "none"}) == {}
    assert stack.carla_pilot_physics({}) == {}


def test_the_stacks_ego_and_its_pilots_both_take_it():
    """The stack's own ego (the preset) and its other pilots (common) get the same physics
    arguments: one function, used at both places."""
    import inspect
    assert inspect.getsource(stack._stack).count("carla_pilot_physics(sim_args)") == 2
