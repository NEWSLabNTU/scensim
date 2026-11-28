"""092 E1b row 2: simple.launch.py passes truth_domain into an aeb_ttc truth_debug config only."""
import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


def launch():
    spec = importlib.util.spec_from_file_location(
        "simple_launch", os.path.join(HERE, "..", "launch", "pilots", "simple.launch.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def values(tmp_path, source, truth_domain):
    cfg = tmp_path / "c.yaml"
    cfg.write_text(f"aeb_ttc: {{source: {source}}}\n" if source else "max_speed_kmh: 30\n")
    return {"config": str(cfg), "map_path": "/m", "sim": "carla", "vehicle": "tesla_model3",
            "odom_topic": "", "max_speed_kmh": "", "route": "", "spec": "", "run_dir": "",
            "truth_domain": truth_domain, "use_sim_time": "true"}


def test_truth_debug_gets_the_domain(tmp_path):
    c = launch().agent_config(values(tmp_path, "truth_debug", "7"))
    assert c["aeb_ttc"]["truth_domain"] == 7


@pytest.mark.parametrize("source", [None, "lidar"])
def test_any_other_config_refuses_it(tmp_path, source):
    with pytest.raises(RuntimeError, match="truth_domain"):
        launch().agent_config(values(tmp_path, source, "7"))


def test_no_domain_no_change(tmp_path):
    c = launch().agent_config(values(tmp_path, "lidar", ""))
    assert "truth_domain" not in c["aeb_ttc"]
