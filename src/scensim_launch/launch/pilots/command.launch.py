"""The command pilot (docs/design/projects-and-pilots.md, "Pilots"): the user's program is
the driver and its own agent: it registers the entity with the relay itself (scensim_agent's SDK).

    play_launch launch scensim_launch command.launch.py entity:=cut_in \\
        relay:=tcp://localhost:5560 run:='python3 -m my_policies.cut_in --policy push' \\
        [seed:=1002] [run_dir:=<dir>] [vehicle_side:=false] [respawn:=true]

It runs `run` (shell words, not a shell) with `--relay R --entity E --seed S` appended, and
`--run-dir D` when run_dir is given. No ROS vehicle side unless vehicle_side:=true
(vehicle_side.launch.xml: CARLA's acb_bridge in this domain; on Isaac the world server's rig),
for a program that drives Autoware's vehicle interface. With a vehicle side the program is also
given what simple.launch.py gives simple_pilot (scensim #230): robot_state_publisher with the
car's description (its TF, the GNSS antenna's lever among it; publish_description:=false drops
it) and `--config F`, a JSON file with map_path, sim, vehicle and use_sim_time, so a program on
the car's own sensors can localise and route; it comes after the user's words, so a run that
names its own --config keeps it, and the agent merges both in order (scensim #386). map_path is
then required. respawn:=true (the default) starts the
program again when it ends, as the stack's other pilots are.
"""
import importlib.util
import json
import os
import shlex
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))

CONTRACT = {
    "entity": ("ego", "the scenario entity this pilot drives"),
    "relay": ("tcp://localhost:5560", "the agent relay, tcp://host:port"),
    "map_path": ("", "the map directory (the vehicle side's)"),
    "vehicle": ("tesla_model3", "the car: its spec name (the vehicle side's)"),
    "seed": ("0", "the run's seed, given as --seed"),
    "run_dir": ("", "the run's directory, given as --run-dir; empty: not given"),
    "sim": ("carla", "carla | isaac (the vehicle side's)"),
    "use_sim_time": ("true", "use simulation time (the vehicle side's)"),
    "carla_host": ("localhost", "CARLA's RPC host (the vehicle side)"),
    "carla_port": ("2000", "CARLA's RPC port (the vehicle side)"),
    "release_notify_endpoint": ("tcp://127.0.0.1:5556", "scensim_carla_world's release PUB socket"),
    "release_ack_endpoint": ("tcp://127.0.0.1:5557", "scensim_carla_world's release PULL socket"),
}
EXTRA = {
    "run": ("", "the program and its arguments, as shell words"),
    "vehicle_side": ("false", "true: start the simulator's ROS vehicle side too"),
    "respawn": ("true", "start the program again when it ends"),
    "publish_description": ("true", "with a vehicle side: robot_state_publisher with the car's "
                                    "description"),
    "description": ("", "with a vehicle side: a URDF of the car to publish; empty: the car's "
                        "Autoware description, as simple.launch.py"),
}


def _simple():
    """simple.launch.py beside this file: its description_node (one rule for both kinds)."""
    spec = importlib.util.spec_from_file_location("scensim_pilot_simple",
                                                  os.path.join(HERE, "simple.launch.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def agent_config(values):
    """What a command pilot with a vehicle side is given as --config (scensim #230)."""
    return {"map_path": values["map_path"], "sim": values["sim"], "vehicle": values["vehicle"],
            "use_sim_time": values["use_sim_time"] == "true"}


def argv(values):
    """The user's words, then what every command pilot is given."""
    words = shlex.split(values["run"] or "")
    if not words:
        raise RuntimeError("pilot command: run:= the program to run (shell words)")
    words += ["--relay", values["relay"], "--entity", values["entity"], "--seed", values["seed"]]
    if values["run_dir"]:
        words += ["--run-dir", values["run_dir"]]
    return words


def _pilot(context):
    values = {k: LaunchConfiguration(k).perform(context) for k in (*CONTRACT, *EXTRA)}
    actions = []
    cmd = argv(values)
    if values["vehicle_side"] == "true":
        if not values["map_path"]:
            raise RuntimeError("pilot command: with vehicle_side:=true, map_path:= the map "
                               "directory (its program is given it to route on)")
        passed = {**context.launch_configurations, "sim": values["sim"]}
        actions.append(IncludeLaunchDescription(AnyLaunchDescriptionSource(
            os.path.join(HERE, "vehicle_side.launch.xml")),
            # every argument given here reaches the vehicle side (as simple.launch.py)
            launch_arguments=list(passed.items())))
        if values["publish_description"] == "true":
            actions.append(_simple().description_node(values, passed))
        folder = values["run_dir"] or tempfile.mkdtemp(
            prefix=f"scensim-command-{values['entity']}-")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"command-{values['entity']}.json")
        with open(path, "w") as f:
            json.dump(agent_config(values), f, indent=2)
        cmd += ["--config", path]
    respawn = values["respawn"] == "true"
    actions.append(ExecuteProcess(cmd=cmd, name=f"command_{values['entity']}",
                                  output="screen", respawn=respawn,
                                  respawn_delay=3.0 if respawn else 0.0))
    return actions


def generate_launch_description():
    dds = os.environ.get("CYCLONEDDS_URI") or (
        "file://" + os.path.join(get_package_share_directory("scensim_launch"), "config",
                                 "cyclonedds-localhost.xml"))
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d, description=t)
         for k, (d, t) in {**CONTRACT, **EXTRA}.items()]
        + [SetEnvironmentVariable("CYCLONEDDS_URI", dds),
           SetEnvironmentVariable("RMW_IMPLEMENTATION",
                                  os.environ.get("RMW_IMPLEMENTATION") or "rmw_cyclonedds_cpp"),
           OpaqueFunction(function=_pilot)])
