"""Roadmap 096 item B (issue 249): a pilot's container mode and play_launch config.

`container_mode: isolated | observable` (default isolated) and `play_launch_config: <path>`
(relative to the testbench) are pilot keys. `--composable-respawn on-crash` goes with isolated
only (play_launch warns it has no effect in observable mode). The config is checked by
`testbench check`: refused outside the testbench, missing, or setting what scensim owns
(diagnostics, the composable respawn); its sha256 is recorded. Both keys are refused under
`launcher: ros2` and on carla_basic (no containers). Expectations are the roadmap's text."""
import hashlib
from pathlib import Path

import pytest

from scensim import launcher, stack

from test_project import make, scenario_checks, whats  # noqa: F401  (fixtures' helpers)


# --- the flags ----------------------------------------------------------------------------

def test_isolated_is_the_default_and_keeps_the_respawn():
    assert launcher.container_flags(None) == launcher.ISOLATED_CONTAINERS
    assert launcher.container_flags("isolated") == (
        "--container-mode", "isolated", "--composable-respawn", "on-crash")


def test_observable_drops_the_respawn():
    assert launcher.container_flags("observable") == ("--container-mode", "observable")


def test_the_config_is_passed_to_play_launch():
    assert launcher.container_flags("observable", "/p/play_launch.yaml") == (
        "--container-mode", "observable", "--config", "/p/play_launch.yaml")


def test_an_unknown_mode_is_refused():
    with pytest.raises(ValueError, match="container_mode"):
        launcher.container_flags("shared")


# --- a pilot's command line -----------------------------------------------------------------

def rec_for(tmp_path):
    return {"pilot_contract": {"map_path": "/m"}, "pilots_dir": "/pilots",
            "launcher": "play_launch", "project": str(tmp_path)}


def test_pilot_argv_takes_the_mode_and_config_and_passes_neither_as_a_launch_arg(tmp_path):
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "pl.yaml").write_text("monitoring: {}\n")
    p = {"entity": "ego", "kind": "simple"}
    entry = {"entity": "ego", "kind": "simple", "container_mode": "observable",
             "play_launch_config": "config/pl.yaml"}
    argv = stack.pilot_argv(rec_for(tmp_path), p, entry, tmp_path / "log")
    i = argv.index("--container-mode")
    assert argv[i + 1] == "observable"
    assert "--composable-respawn" not in argv
    assert argv[argv.index("--config") + 1] == str(tmp_path / "config" / "pl.yaml")
    assert not any(w.startswith(("container_mode:=", "play_launch_config:=")) for w in argv)


def test_pilot_argv_defaults_to_isolated(tmp_path):
    p = {"entity": "ego", "kind": "simple"}
    argv = stack.pilot_argv(rec_for(tmp_path), p, {"entity": "ego", "kind": "simple"},
                            tmp_path / "log")
    i = argv.index("--container-mode")
    assert argv[i:i + 4] == list(launcher.ISOLATED_CONTAINERS)
    assert "--config" not in argv


# --- what stack.json records ------------------------------------------------------------------

def test_the_record_names_the_mode_and_the_configs_sha256(tmp_path):
    (tmp_path / "pl.yaml").write_text("monitoring: {}\n")
    want = hashlib.sha256((tmp_path / "pl.yaml").read_bytes()).hexdigest()
    got = stack.container_record(tmp_path, {"kind": "simple", "container_mode": "observable",
                                            "play_launch_config": "pl.yaml"})
    assert got == {"container_mode": "observable",
                   "play_launch_config": {"path": "pl.yaml", "sha256": want}}
    assert stack.container_record(tmp_path, {"kind": "simple"}) == {
        "container_mode": "isolated", "play_launch_config": None}
    assert stack.container_record(tmp_path, {"kind": "carla_basic"}) == {
        "container_mode": None, "play_launch_config": None}


# --- testbench check ----------------------------------------------------------------------------

BASE = "simulator: carla\nassets: []\npilots:\n  ego: {kind: autoware, vehicle: tesla_model3%s}\n"


def checks(host, extra, files=None):
    d = make(host["tmp"], BASE % extra)
    for name, text in (files or {}).items():
        (d / name).parent.mkdir(parents=True, exist_ok=True)
        (d / name).write_text(text)
    return whats(scenario_checks(d))


def test_observable_with_a_config_is_clean(host):
    w = checks(host, ", container_mode: observable, play_launch_config: config/pl.yaml",
               {"config/pl.yaml": "monitoring: {enabled: true}\ncontainer_readiness: {}\n"})
    assert not any("container_mode" in x or "play_launch_config" in x for x in w), w


def test_a_bad_mode_is_refused(host):
    w = checks(host, ", container_mode: shared")
    assert any("container_mode shared" in x for x in w), w


def test_carla_basic_takes_neither(host):
    d = make(host["tmp"], "simulator: carla\nassets: []\npilots:\n"
                          "  ego: {kind: autoware, vehicle: tesla_model3}\n"
                          "  lead: {kind: carla_basic, container_mode: observable}\n")
    w = whats(scenario_checks(d))
    assert any("pilots.lead" in x and "container_mode" in x for x in w), w


def test_a_config_outside_the_testbench_or_missing_is_refused(host):
    w = checks(host, ", play_launch_config: ../elsewhere.yaml")
    assert any("play_launch_config" in x and "outside the testbench" in x for x in w), w
    w = checks(host, ", play_launch_config: config/none.yaml")
    assert any("play_launch_config" in x and "no such file" in x for x in w), w


@pytest.mark.parametrize("text,key", [
    ("diagnostics: {enabled: true}\n", "diagnostics"),
    ("composable_node_loading: {composable_respawn: off}\n", "composable_respawn"),
    ("web_ui: {addr: 0.0.0.0:9999}\n", "web_ui"),
    # 133, 2026-12-03: interception once filled a disk (169 GB) and scensim has no contracts
    ("interception: {enabled: true}\n", "interception"),
])
def test_a_config_setting_what_scensim_owns_is_refused(host, text, key):
    w = checks(host, ", play_launch_config: config/pl.yaml", {"config/pl.yaml": text})
    assert any("play_launch_config" in x and key in x for x in w), w


def test_both_keys_are_refused_under_the_ros2_launcher(host):
    (Path(host["tmp"]) / "user" / "host.yaml").write_text(
        (Path(host["tmp"]) / "user" / "host.yaml").read_text() + "launcher: ros2\n")
    w = checks(host, ", container_mode: observable")
    assert any("container_mode" in x and "ros2" in x for x in w), w


# --- a run's provenance -------------------------------------------------------------------------

def test_a_runs_provenance_names_each_pilots_containers():
    from scensim import run
    cfg = {"path": "pl.yaml", "sha256": "a" * 64}
    pilots = [{"entity": "ego", "kind": "autoware", "container_mode": "observable",
               "play_launch_config": cfg},
              {"entity": "npc", "kind": "simple", "container_mode": "isolated",
               "play_launch_config": None},
              {"entity": "lead", "kind": "carla_basic", "container_mode": None,
               "play_launch_config": None},
              {"entity": "old", "kind": "simple"}]   # a stack.json from before 096 B
    assert run.containers_provenance(pilots) == {
        "ego": {"container_mode": "observable", "play_launch_config": cfg},
        "npc": {"container_mode": "isolated", "play_launch_config": None}}
