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
# Issue 247: `just ego-av` beside `just run`. The world server puts the spec's physics on the
# ego (vehicle_physics spec, above), so ego-av must hand acb the same file: with carla_physics
# none acb drove the spec car on the blueprint's pedal maps, and the ego overshot Autoware's
# 4.17 m/s to 7.05 m/s under a -1.0 m/s^2 command.
WS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))


def ego_av_launch_args(tmp_path, *args):
    return recipe_launch_args(tmp_path, "ego-av", *args)


def recipe_launch_args(tmp_path, recipe, *args):
    """The launch arguments `just <recipe> <args>` hands play_launch, through a stub play_launch
    (no CARLA: --no-deps skips _require-carla; no Autoware: an empty AUTOWARE_SETUP)."""
    import shutil
    import subprocess
    if shutil.which("just") is None or not os.path.isfile(os.path.join(WS, "install", "setup.bash")):
        pytest.skip("needs just and a built workspace")
    stub = tmp_path / "bin"
    stub.mkdir(parents=True)
    out = tmp_path / "argv"
    (stub / "play_launch").write_text(f'#!/bin/sh\nprintf "%s\\n" "$@" > "{out}"\n')
    (stub / "play_launch").chmod(0o755)
    setup = tmp_path / "autoware_setup.bash"
    setup.write_text("")
    env = dict(os.environ, AUTOWARE_SETUP=str(setup), SCENSIM_LOG_ROOT=str(tmp_path / "logs"),
               PATH=f"{stub}{os.pathsep}{os.environ.get('PATH', '')}")
    # the recipe sets its own domains; this suite's test domains (_dds_domain, 60-99) are past
    # the recipes' 0-57 check (scensim_check_domains)
    for var in ("ROS_DOMAIN_ID", "EGO_ROS_DOMAIN_ID", "SCENARIO_ROS_DOMAIN_ID", "BG_ROS_DOMAIN_ID"):
        env.pop(var, None)
    p = subprocess.run(["just", "--no-deps", "-f", os.path.join(WS, "justfile"), recipe,
                        "autoware_overlay:=false",
                        # Autoware's data directory an empty one: the recipe checks the cached
                        # engines there (#114), and the host's ~/autoware_data is not this test's
                        f"data_path:={tmp_path / 'autoware_data'}", *args],
                       env=env, cwd=WS, capture_output=True, text=True, timeout=120)
    assert p.returncode == 0, p.stdout + p.stderr
    argv = out.read_text().splitlines()
    return dict(a.split(":=", 1) for a in argv if ":=" in a)


def spec_file():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("sim_vehicle_spec"), "generated",
                        "tesla_model3", "carla_physics.yaml")


def test_ego_av_hands_acb_the_spec_physics_by_default(tmp_path):
    args = ego_av_launch_args(tmp_path)
    assert args["carla_physics"] == spec_file()
    assert args["carla_physics_mode"] == "verify"


def test_ego_av_vehicle_physics_none_keeps_the_blueprint(tmp_path):
    assert ego_av_launch_args(tmp_path, "vehicle_physics:=none")["carla_physics"] == "none"


def test_ego_av_an_explicit_carla_physics_wins(tmp_path):
    args = ego_av_launch_args(tmp_path, "carla_physics:=/elsewhere/carla_physics.yaml")
    assert args["carla_physics"] == "/elsewhere/carla_physics.yaml"
    assert ego_av_launch_args(tmp_path / "b", "carla_physics:=none")["carla_physics"] == "none"


# Issue 259: `just bg-av` beside `just run`. The world server puts the spec's physics on the
# background AV's car too, and since issue 247 part 2 acb refuses a hero on the spec's physics
# when told none: bg-av must hand acb the stack's physics, as ego-av does.
def bg_av_launch_args(tmp_path, *args):
    return recipe_launch_args(tmp_path, "bg-av", *args)


def test_bg_av_hands_acb_the_spec_physics_by_default(tmp_path):
    assert bg_av_launch_args(tmp_path)["carla_physics"] == spec_file()


def test_bg_av_vehicle_physics_none_keeps_the_blueprint(tmp_path):
    assert bg_av_launch_args(tmp_path, "vehicle_physics:=none")["carla_physics"] == "none"


def test_bg_av_an_explicit_carla_physics_wins(tmp_path):
    args = bg_av_launch_args(tmp_path, "carla_physics:=/elsewhere/carla_physics.yaml")
    assert args["carla_physics"] == "/elsewhere/carla_physics.yaml"
    assert bg_av_launch_args(tmp_path / "b", "carla_physics:=none")["carla_physics"] == "none"


def test_bg_av_a_physics_file_given_is_handed_on(tmp_path):
    f = tmp_path / "mine.yaml"
    f.write_text("")
    assert bg_av_launch_args(tmp_path, f"vehicle_physics:={f}")["carla_physics"] == str(f)
