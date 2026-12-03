"""Roadmap 096 item A (issue 248): a pilot's RMW and domain. `rmw: zenoh | cyclone` and
`domain: <n>` on a pilot (project settings), the host's `zenoh: {router, runtime}`, the pilot's
set applied last by the env scripts, a lock per router and domain. The scenario side stays
Cyclone."""
import os
import subprocess as sp
import sys

import pytest

from scensim import config, project, seat, stack
from test_overlays import host_file
from test_stack import make as make_stack, where  # noqa: F401 (a fixture)

ROUTER = "tcp/localhost:7447"
RUNTIME = "(net: (worker_threads: 8))"


def pilot_findings(pilot: dict, sim="carla") -> list:
    settings = {"simulator": sim, "assets": [], "pilots": {"ego": pilot}}
    return [f.what for f in project.check_schema(settings) if "pilots.ego" in f.what]


# --- testbench.yaml: the keys and what stays refused -------------------------------------------

def test_rmw_and_domain_are_pilot_keys():
    assert pilot_findings({"kind": "autoware", "rmw": "zenoh", "domain": 10}) == []
    assert pilot_findings({"kind": "simple", "rmw": "cyclone", "domain": 57}) == []
    assert pilot_findings({"kind": "launch", "launch": "x.launch.xml", "rmw": "zenoh"}) == []


def test_an_rmw_other_than_the_two_is_refused_by_name():
    [w] = pilot_findings({"kind": "autoware", "rmw": "fastrtps"})
    assert "rmw fastrtps" in w and "cyclone or zenoh" in w


def test_zenoh_is_refused_on_isaac():
    """Issue 252: Isaac's rig publishes the ego's car on the stack's Cyclone profile."""
    [w] = pilot_findings({"kind": "autoware", "rmw": "zenoh"}, sim="isaac")
    assert "rmw zenoh" in w and "Isaac" in w and "252" in w
    assert pilot_findings({"kind": "autoware", "rmw": "cyclone"}, sim="isaac") == []


@pytest.mark.parametrize("domain", [-1, 233, "10", True, 1.5])
def test_a_domain_is_a_ros_domain(domain):
    [w] = pilot_findings({"kind": "simple", "rmw": "zenoh", "domain": domain})
    assert "is not a ROS domain" in w


def test_a_cyclone_domain_is_at_most_57():
    [w] = pilot_findings({"kind": "simple", "domain": 58})
    assert "at most 57" in w
    assert pilot_findings({"kind": "simple", "rmw": "zenoh", "domain": 58}) == []


@pytest.mark.parametrize("name", ["CYCLONEDDS_URI", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID"])
def test_the_middleware_is_not_a_pilot_arg(name):
    [w] = pilot_findings({"kind": "autoware", "args": {name: "x"}})
    assert f"args.{name}" in w and "rmw:" in w


def test_zenoh_needs_rmw_zenoh_cpp_installed():
    from scensim import tools
    settings = {"pilots": {"ego": {"kind": "autoware", "rmw": "zenoh"},
                           "lead": {"kind": "carla_basic"}}}
    [f] = tools.zenoh_findings(settings, installed_fn=lambda: False)
    assert "rmw_zenoh_cpp is not installed" in f.what and "pilots.ego" in f.what
    assert f.refused and "ros-humble-rmw-zenoh-cpp" in f.fix
    assert tools.zenoh_findings(settings, installed_fn=lambda: True) == []
    assert tools.zenoh_findings({"pilots": {"ego": {"kind": "autoware"}}},
                                installed_fn=lambda: False) == []


def test_the_host_names_its_zenoh_router():
    assert config.DEFAULTS["zenoh"] == {"router": "", "runtime": ""}


# --- domains -------------------------------------------------------------------------------------

def test_a_fixed_domain_is_the_pilots_and_the_rest_take_the_seats():
    s = seat.table(config.DEFAULTS)[0]
    bound = stack.assign_domains([
        stack.Bound("ego", "ego", {"kind": "autoware", "rmw": "zenoh", "domain": 10}),
        stack.Bound("lead", "lead", {"kind": "carla_basic"})], s, "carla",
        seats=seat.table(config.DEFAULTS))
    assert {b.entity: b.domain for b in bound} == {"ego": 10, "lead": s.pilot_domains[0]}


def test_a_fixed_cyclone_domain_inside_a_seats_range_is_refused():
    table = seat.table(config.DEFAULTS)
    taken = table[1].pilot_domains[2]
    with pytest.raises(stack.StackRefused, match=f"domain {taken}.*seat 1"):
        stack.assign_domains([stack.Bound("ego", "ego", {"kind": "simple", "domain": taken})],
                             table[0], "carla", seats=table)
    # outside every seat's (the default table: 1-56), it is the pilot's
    [b] = stack.assign_domains([stack.Bound("ego", "ego", {"kind": "simple", "domain": 57})],
                               table[0], "carla", seats=table)
    assert b.domain == 57
    # zenoh does not share Cyclone's graph: any domain
    [b] = stack.assign_domains([stack.Bound("ego", "ego", {"kind": "simple", "rmw": "zenoh",
                                                           "domain": taken})],
                               table[0], "carla", seats=table)
    assert b.domain == taken


# --- the pilot's environment ---------------------------------------------------------------------

REC = {"env": {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "CYCLONEDDS_URI": "file:///stack.xml"}}


def test_a_zenoh_pilots_set():
    p = {"entity": "ego", "rmw": "zenoh", "domain": 10,
         "zenoh": {"router": ROUTER, "runtime": RUNTIME}}
    assert stack.pilot_dds(REC, p) == {
        "RMW_IMPLEMENTATION": "rmw_zenoh_cpp", "ROS_DOMAIN_ID": "10", "CYCLONEDDS_URI": "",
        "ZENOH_CONFIG_OVERRIDE": f'connect/endpoints=["{ROUTER}"]', "ZENOH_RUNTIME": RUNTIME}
    env = stack.ros_env(dict(REC), 10, p)
    assert env["RMW_IMPLEMENTATION"] == "rmw_zenoh_cpp" and "CYCLONEDDS_URI" not in env
    assert env["ZENOH_RUNTIME"] == RUNTIME and env["ROS_DOMAIN_ID"] == "10"


def test_a_cyclone_pilots_set_is_the_stacks():
    p = {"entity": "lead", "rmw": "cyclone", "domain": 19}
    assert stack.pilot_dds(REC, p) == {
        "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp", "ROS_DOMAIN_ID": "19",
        "CYCLONEDDS_URI": "file:///stack.xml", "ZENOH_CONFIG_OVERRIDE": "", "ZENOH_RUNTIME": ""}
    env = stack.ros_env(dict(REC), 19, p)
    assert env["CYCLONEDDS_URI"] == "file:///stack.xml" and "ZENOH_RUNTIME" not in env


def _fake_ws(tmp_path):
    ws = tmp_path / "ws"
    (ws / "scripts").mkdir(parents=True)
    (ws / "install").mkdir()
    (ws / "install" / "setup.bash").write_text("export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n")
    (ws / "scripts" / "autoware_overlay.bash").write_text("scensim_autoware_overlay_source() { :; }\n")
    (ws / "scripts" / "autoware_tensorrt.bash").write_text("scensim_tensorrt_source() { :; }\n")
    return ws


SHOW = ["bash", "-c", "echo $RMW_IMPLEMENTATION $ROS_DOMAIN_ID ${CYCLONEDDS_URI:-none} "
        "${ZENOH_CONFIG_OVERRIDE:-none}"]


def test_the_env_scripts_apply_the_pilots_set_last(tmp_path):
    """Autoware's setup.bash (here a fake one) and a pilot's workspace set Cyclone; the pilot's
    zenoh set, given as arguments, is what its command sees."""
    ws = _fake_ws(tmp_path)
    setup = tmp_path / "aw.bash"
    setup.write_text("export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///aw.xml "
                     "ROS_DOMAIN_ID=0\n")
    over = tmp_path / "over.bash"
    over.write_text("export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=3\n")
    p = {"entity": "ego", "rmw": "zenoh", "domain": 10, "zenoh": {"router": ROUTER, "runtime": ""}}
    dds = stack.dds_flags(stack.pilot_dds(REC, p))
    base = dict(os.environ, RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
                CYCLONEDDS_URI="file:///stack.xml", ROS_DOMAIN_ID="18")
    out = sp.run(["bash", str(stack.AUTOWARE_ENV), str(ws), str(setup), "", "false", "", "",
                  "--overlay", str(over), *dds, "--", *SHOW],
                 capture_output=True, text=True, env=base).stdout.split()
    assert out == ["rmw_zenoh_cpp", "10", "none", f'connect/endpoints=["{ROUTER}"]']
    out = sp.run(["bash", str(stack.OVERLAY_ENV), "--overlay", str(over), *dds, "--", *SHOW],
                 capture_output=True, text=True, env=base).stdout.split()
    assert out == ["rmw_zenoh_cpp", "10", "none", f'connect/endpoints=["{ROUTER}"]']


def test_the_env_scripts_take_only_the_middlewares_variables(tmp_path):
    p = sp.run(["bash", str(stack.OVERLAY_ENV), "--dds", "LD_PRELOAD=/x.so", "--", "true"],
               capture_output=True, text=True)
    assert p.returncode != 0 and "LD_PRELOAD" in p.stderr


def test_pilot_argv_gives_the_env_scripts_the_pilots_set(tmp_path):
    rec = dict(REC, pilots_dir="/p", pilot_contract={}, launcher="play_launch",
               autoware_env=None)
    p = {"entity": "ego", "kind": "launch", "rmw": "zenoh", "domain": 10,
         "zenoh": {"router": ROUTER, "runtime": ""}, "overlays": [{"path": "/ws/setup.bash"}]}
    argv = stack.pilot_argv(rec, p, {"entity": "ego", "kind": "launch", "domain": 10,
                                     "launch": "x.launch.xml"}, tmp_path)
    assert argv[:2] == ["bash", str(stack.OVERLAY_ENV)]
    cut = argv.index("--")
    assert "RMW_IMPLEMENTATION=rmw_zenoh_cpp" in argv[:cut]
    assert "ROS_DOMAIN_ID=10" in argv[:cut]


# --- the stack: stack.json, the host's router, the lock ------------------------------------------

ZENOH_TB = ("ego: {kind: autoware, vehicle: tesla_model3}",
            "ego: {kind: autoware, vehicle: tesla_model3, rmw: zenoh, domain: 10}")


def _zenoh_project(where, maps_hub):  # noqa: F811  imported pytest fixture
    d = make_stack(where, maps_hub=maps_hub)
    text = (d / "testbench.yaml").read_text()
    assert ZENOH_TB[0] in text
    (d / "testbench.yaml").write_text(text.replace(*ZENOH_TB))
    return d


def test_stack_json_records_each_pilots_rmw_domain_and_router(where, maps_hub, monkeypatch):  # noqa: F811  imported pytest fixture
    from scensim import tools
    monkeypatch.setattr(tools, "zenoh_installed", lambda: True)
    host_file(where, zenoh={"router": ROUTER, "runtime": RUNTIME})
    d = _zenoh_project(where, maps_hub)
    p = stack.plan(project_arg=str(d))
    ego = next(x for x in p.record["pilots"] if x["entity"] == "ego")
    assert (ego["rmw"], ego["domain"]) == ("zenoh", 10)
    assert ego["zenoh"] == {"router": ROUTER, "runtime": RUNTIME}
    lead = next(x for x in p.record["pilots"] if x["entity"] == "lead")
    assert lead["rmw"] == "cyclone" and "zenoh" not in lead
    assert p.record["domains"]["pilots"]["ego"] == 10
    # the scenario side stays Cyclone
    assert p.env["RMW_IMPLEMENTATION"] == "rmw_cyclonedds_cpp"


def test_a_zenoh_pilot_without_the_hosts_router_is_refused(where, maps_hub, monkeypatch):  # noqa: F811  imported pytest fixture
    from scensim import tools
    monkeypatch.setattr(tools, "zenoh_installed", lambda: True)
    d = _zenoh_project(where, maps_hub)
    with pytest.raises(stack.StackRefused, match="zenoh.router"):
        stack.plan(project_arg=str(d))


def test_the_router_lock_refuses_a_second_stack_on_its_domain(tmp_path):
    a = seat.acquire_router(ROUTER, 10, project="/one", lock_dir=tmp_path)
    assert (tmp_path / "zenoh-tcp_localhost_7447-10.lock").is_file()
    with pytest.raises(seat.RouterTaken, match=r"zenoh router tcp/localhost:7447, domain 10.*"
                                               r"project /one"):
        seat.acquire_router(ROUTER, 10, project="/two", lock_dir=tmp_path)
    b = seat.acquire_router(ROUTER, 11, project="/two", lock_dir=tmp_path)   # another domain
    a.release()
    seat.acquire_router(ROUTER, 10, project="/two", lock_dir=tmp_path).release()
    b.release()


def test_the_keeper_holds_the_router_lock(where, maps_hub, monkeypatch):  # noqa: F811  imported pytest fixture
    """A stack whose zenoh pilot's router and domain another stack holds stops, naming it."""
    from scensim import tools
    monkeypatch.setattr(tools, "zenoh_installed", lambda: True)
    host_file(where, zenoh={"router": ROUTER, "runtime": ""})
    d = _zenoh_project(where, maps_hub)
    p = stack.plan(project_arg=str(d))
    path = stack.write_plan(p)
    held = seat.acquire_router(ROUTER, 10, project="/elsewhere", lock_dir=p.seat.lock_dir)
    try:
        assert stack.keep(path.parent, once=True, pilot_command=lambda *a: None) == 3
        rec = stack.read_json(path)
        assert rec["state"] == stack.STOPPED and "/elsewhere" in rec["error"]
    finally:
        held.release()


# --- what reads it: `scensim seat env <entity>`, the run's record ----------------------------------

def _running(where, maps_hub, monkeypatch):  # noqa: F811  imported pytest fixture
    """A planned zenoh stack, linked as its seat's current one (the keeper's link)."""
    from scensim import tools
    monkeypatch.setattr(tools, "zenoh_installed", lambda: True)
    host_file(where, zenoh={"router": ROUTER, "runtime": RUNTIME})
    d = _zenoh_project(where, maps_hub)
    p = stack.plan(project_arg=str(d))
    stack.link_current(stack.write_plan(p).parent, p.record)
    return d, p


def test_seat_env_of_an_entity_is_its_pilots_middleware(where, maps_hub, monkeypatch, capsys):  # noqa: F811  imported pytest fixture
    d, p = _running(where, maps_hub, monkeypatch)
    assert seat.main(["--project", str(d), "env", "ego"]) == 0
    line = capsys.readouterr().out.strip()
    assert line.startswith("export ")
    assert "RMW_IMPLEMENTATION=rmw_zenoh_cpp" in line and "ROS_DOMAIN_ID=10" in line
    assert ROUTER in line and "ZENOH_RUNTIME=" in line and line.endswith("unset CYCLONEDDS_URI")
    lead = next(x for x in p.record["pilots"] if x["entity"] == "lead")
    assert seat.main(["--project", str(d), "env", "lead"]) == 0
    line = capsys.readouterr().out.strip()
    assert f"ROS_DOMAIN_ID={lead['domain']}" in line and "rmw_cyclonedds_cpp" in line
    assert "CYCLONEDDS_URI=file://" in line and "unset ZENOH_CONFIG_OVERRIDE ZENOH_RUNTIME" in line


def test_seat_env_of_an_entity_without_a_stack_is_refused(where, maps_hub, capsys):  # noqa: F811  imported pytest fixture
    d = make_stack(where, maps_hub=maps_hub)
    assert seat.main(["--project", str(d), "env", "ego"]) != 0
    assert "no stack of this project on seat 2" in capsys.readouterr().err


def test_seat_env_of_an_unknown_entity_is_refused(where, maps_hub, monkeypatch, capsys):  # noqa: F811  imported pytest fixture
    d, _ = _running(where, maps_hub, monkeypatch)
    assert seat.main(["--project", str(d), "env", "nobody"]) != 0
    err = capsys.readouterr().err
    assert "nobody" in err and "ego" in err and "lead" in err


def test_a_run_records_each_pilots_middleware():
    z = {"entity": "ego", "rmw": "zenoh", "domain": 10, "zenoh": {"router": ROUTER, "runtime": ""}}
    assert stack.pilot_middleware(z) == {"rmw": "zenoh", "domain": 10, "zenoh_router": ROUTER}
    assert stack.pilot_middleware({"entity": "lead", "rmw": "cyclone", "domain": 19}) == {
        "rmw": "cyclone", "domain": 19}
    # a stack from before 096 A ran every pilot on Cyclone
    assert stack.pilot_middleware({"entity": "lead", "domain": 19})["rmw"] == "cyclone"


if __name__ == "__main__":
    sys.exit(pytest.main([__file__]))
